#include "mapterhorn_coverage.h"

#include "../net.h"
#include <curl/curl.h>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <iterator>
#include <limits>
#include <memory>
#include <mutex>
#include <numbers>
#include <string>
#include <thread>
#include <unordered_map>
#include <system_error>
#include <utility>

namespace arnis::elevation::providers
{
namespace
{
using Point = std::pair<double, double>;
using Ring = std::vector<Point>;
using Polygon = std::vector<Ring>;
using Features = std::vector<std::pair<bool, Polygon>>;
constexpr std::uint8_t MAX_ZOOM = 14;
constexpr std::size_t MAX_TILES = 16;
constexpr auto MAX_AGE = std::chrono::hours(24 * 30);

struct Reader
{
	const std::vector<std::uint8_t> &data;
	std::size_t pos{};
	bool varint(std::uint64_t &v)
	{
		v = 0;
		for (unsigned shift = 0; shift < 70; shift += 7) {
			if (pos >= data.size())
				return false;
			const auto b = data[pos++];
			if (shift == 63 && (b & 0xfe))
				return false;
			v |= std::uint64_t(b & 0x7f) << shift;
			if (!(b & 0x80))
				return true;
		}
		return false;
	}
	bool key(std::uint64_t &field, std::uint64_t &wire)
	{
		if (pos == data.size())
			return false;
		std::uint64_t k{};
		if (!varint(k)) {
			pos = data.size() + 1;
			return false;
		}
		field = k >> 3;
		wire = k & 7;
		return field != 0;
	}
	bool bytes(const std::uint8_t *&p, std::size_t &n)
	{
		std::uint64_t length{};
		if (!varint(length) || length > data.size() - pos)
			return false;
		n = static_cast<std::size_t>(length);
		p = data.data() + pos;
		pos += n;
		return true;
	}
	bool skip(std::uint64_t wire)
	{
		std::uint64_t ignored{};
		const std::uint8_t *p{};
		std::size_t n{};
		switch (wire) {
		case 0:
			return varint(ignored);
		case 1:
			n = 8;
			break;
		case 2:
			return bytes(p, n);
		case 5:
			n = 4;
			break;
		default:
			return false;
		}
		if (n > data.size() - pos)
			return false;
		pos += n;
		return true;
	}
};

bool read_varints(const std::uint8_t *p, std::size_t n, std::vector<std::uint64_t> &out)
{
	std::vector<std::uint8_t> bytes(p, p + n);
	Reader r{bytes};
	while (r.pos < bytes.size()) {
		std::uint64_t v{};
		if (!r.varint(v))
			return false;
		out.push_back(v);
	}
	return true;
}

bool string_value(const std::uint8_t *p, std::size_t n, std::string &out)
{
	std::vector<std::uint8_t> bytes(p, p + n);
	Reader r{bytes};
	while (r.pos < bytes.size()) {
		std::uint64_t f{}, w{};
		if (!r.key(f, w))
			return r.pos == bytes.size();
		if (f == 1 && w == 2) {
			const std::uint8_t *s{};
			std::size_t len{};
			if (!r.bytes(s, len))
				return false;
			out.assign(reinterpret_cast<const char *>(s), len);
		} else if (!r.skip(w)) {
			return false;
		}
	}
	return true;
}

bool decode_rings(const std::vector<std::uint64_t> &commands, std::vector<Ring> &rings)
{
	const auto zigzag = [](std::uint64_t v) {
		return static_cast<std::int64_t>(v >> 1) ^ -static_cast<std::int64_t>(v & 1);
	};
	std::int64_t x = 0, y = 0;
	Ring ring;
	std::size_t i = 0;
	while (i < commands.size()) {
		const auto command = commands[i++];
		const auto id = command & 7;
		const auto count = command >> 3;
		if ((id == 1 || id == 2) && count <= commands.size()) {
			if (id == 1 && ring.size() >= 3) {
				rings.push_back(std::move(ring));
				ring.clear();
			} else if (id == 1) {
				ring.clear();
			}
			for (std::uint64_t k = 0; k < count; ++k) {
				if (i + 1 >= commands.size())
					return false;
				x += zigzag(commands[i++]);
				y += zigzag(commands[i++]);
				ring.emplace_back(static_cast<double>(x), static_cast<double>(y));
			}
		} else if (id == 7) {
			if (ring.size() >= 3)
				rings.push_back(std::move(ring));
			ring.clear();
		} else {
			return false;
		}
	}
	if (ring.size() >= 3)
		rings.push_back(std::move(ring));
	return true;
}

std::vector<Polygon> group_rings(std::vector<Ring> rings)
{
	const auto area = [](const Ring &r) {
		double a = 0;
		for (std::size_t i = 0; i < r.size(); ++i) {
			const auto &[x0, y0] = r[i];
			const auto &[x1, y1] = r[(i + 1) % r.size()];
			a += x0 * y1 - x1 * y0;
		}
		return a;
	};
	std::vector<Polygon> out;
	for (auto &ring : rings) {
		const double a = area(ring);
		if (a > 0 || out.empty())
			out.push_back({std::move(ring)});
		else if (a < 0)
			out.back().push_back(std::move(ring));
	}
	return out;
}

bool parse_layer(const std::uint8_t *p, std::size_t n, Features &out)
{
	std::vector<std::uint8_t> data(p, p + n);
	Reader r{data};
	std::string name;
	std::vector<std::vector<std::uint8_t>> features, values;
	std::vector<std::string> keys;
	double extent = 4096;
	while (r.pos < data.size()) {
		std::uint64_t f{}, w{};
		if (!r.key(f, w))
			return r.pos == data.size();
		if ((f == 1 || f == 3 || f == 4 || f == 2) && w == 2) {
			const std::uint8_t *v{};
			std::size_t len{};
			if (!r.bytes(v, len))
				return false;
			if (f == 1)
				name.assign(reinterpret_cast<const char *>(v), len);
			else if (f == 2)
				features.emplace_back(v, v + len);
			else if (f == 3)
				keys.emplace_back(reinterpret_cast<const char *>(v), len);
			else
				values.emplace_back(v, v + len);
		} else if (f == 5 && w == 0) {
			std::uint64_t v{};
			if (!r.varint(v))
				return false;
			extent = static_cast<double>(v);
		} else if (!r.skip(w)) {
			return false;
		}
	}
	if (name != "coverage" || extent <= 0)
		return true;
	for (const auto &feature : features) {
		std::vector<std::uint8_t> fb = feature;
		Reader fr{fb};
		std::vector<std::uint64_t> tags, geometry;
		std::uint64_t type = 0;
		while (fr.pos < fb.size()) {
			std::uint64_t f{}, w{};
			if (!fr.key(f, w))
				return fr.pos == fb.size();
			if (f == 2 && w == 2) {
				const std::uint8_t *v{};
				std::size_t len{};
				if (!fr.bytes(v, len) || !read_varints(v, len, tags))
					return false;
			} else if (f == 2 && w == 0) {
				std::uint64_t v{};
				if (!fr.varint(v))
					return false;
				tags.push_back(v);
			} else if (f == 3 && w == 0) {
				if (!fr.varint(type))
					return false;
			} else if (f == 4 && (w == 0 || w == 2)) {
				if (w == 0) {
					std::uint64_t v{};
					if (!fr.varint(v))
						return false;
					geometry.push_back(v);
				} else {
					const std::uint8_t *v{};
					std::size_t len{};
					if (!fr.bytes(v, len) || !read_varints(v, len, geometry))
						return false;
				}
			} else if (!fr.skip(w))
				return false;
		}
		std::string source;
		for (std::size_t i = 0; i + 1 < tags.size(); i += 2)
			if (tags[i] < keys.size() && keys[tags[i]] == "source" &&
					tags[i + 1] < values.size()) {
				if (!string_value(values[tags[i + 1]].data(), values[tags[i + 1]].size(),
							source))
					return false;
				break;
			}
		if (type != 3 || source.empty())
			continue;
		std::vector<Ring> rings;
		if (!decode_rings(geometry, rings))
			return false;
		for (auto &polygon : group_rings(std::move(rings))) {
			for (auto &ring : polygon)
				for (auto &[x, y] : ring) {
					x /= extent;
					y /= extent;
				}
			out.emplace_back(source == "glo30", std::move(polygon));
		}
	}
	return true;
}

bool parse_tile(const std::vector<std::uint8_t> &bytes, Features &out)
{
	Reader r{bytes};
	while (r.pos < bytes.size()) {
		std::uint64_t f{}, w{};
		if (!r.key(f, w))
			return r.pos == bytes.size();
		if (f == 3 && w == 2) {
			const std::uint8_t *p{};
			std::size_t n{};
			if (!r.bytes(p, n) || !parse_layer(p, n, out))
				return false;
		} else if (!r.skip(w)) {
			return false;
		}
	}
	return true;
}

std::size_t write_bytes(char *ptr, std::size_t size, std::size_t count, void *ctx)
{
	const auto n = size * count;
	auto &out = *static_cast<std::vector<std::uint8_t> *>(ctx);
	out.insert(out.end(), reinterpret_cast<std::uint8_t *>(ptr),
			reinterpret_cast<std::uint8_t *>(ptr) + n);
	return n;
}

bool load_or_fetch(const std::filesystem::path &path, const std::string &url,
		std::vector<std::uint8_t> &out)
{
	static std::mutex gates_mutex;
	static std::unordered_map<std::string, std::weak_ptr<std::mutex>> gates;
	std::shared_ptr<std::mutex> gate;
	{
		std::lock_guard lock(gates_mutex);
		auto &slot = gates[path.lexically_normal().string()];
		gate = slot.lock();
		if (!gate) {
			gate = std::make_shared<std::mutex>();
			slot = gate;
		}
	}
	std::lock_guard cache_lock(*gate);
	std::error_code ec;
	if (std::filesystem::is_regular_file(path, ec)) {
		const auto age = std::filesystem::file_time_type::clock::now() -
						 std::filesystem::last_write_time(path, ec);
		if (!ec && (arnis::net::offline() || age < MAX_AGE)) {
			std::ifstream in(path, std::ios::binary);
			out.assign(std::istreambuf_iterator<char>(in), {});
			Features parsed;
			if (in.eof() && parse_tile(out, parsed))
				return true;
			out.clear();
		}
	}
	if (arnis::net::offline())
		return false;
	static std::atomic_uint64_t temp_id{0};
	for (int attempt = 0; attempt < 2; ++attempt) {
		CURL *curl = curl_easy_init();
		if (!curl)
			return false;
		out.clear();
		curl_easy_setopt(curl, CURLOPT_URL, url.c_str());
		curl_easy_setopt(curl, CURLOPT_FOLLOWLOCATION, 1L);
		curl_easy_setopt(curl, CURLOPT_CONNECTTIMEOUT, 5L);
		curl_easy_setopt(curl, CURLOPT_TIMEOUT, 10L);
		curl_easy_setopt(
				curl, CURLOPT_USERAGENT, "Arnis-Cpp (+https://github.com/louis-e/arnis)");
		curl_easy_setopt(curl, CURLOPT_WRITEFUNCTION, write_bytes);
		curl_easy_setopt(curl, CURLOPT_WRITEDATA, &out);
		auto permit = arnis::net::request_permit("Mapterhorn source coverage");
		const auto result = curl_easy_perform(curl);
		long status = 0;
		curl_easy_getinfo(curl, CURLINFO_RESPONSE_CODE, &status);
		curl_easy_cleanup(curl);
		Features parsed;
		if (result == CURLE_OK && status >= 200 && status < 300 &&
				parse_tile(out, parsed)) {
			std::filesystem::create_directories(path.parent_path(), ec);
			auto tmp = path;
			tmp += ".tmp" +
				   std::to_string(temp_id.fetch_add(1, std::memory_order_relaxed));
			{
				std::ofstream file(tmp, std::ios::binary | std::ios::trunc);
				file.write(reinterpret_cast<const char *>(out.data()),
						static_cast<std::streamsize>(out.size()));
			}
			std::filesystem::rename(tmp, path, ec);
			if (ec) {
				std::filesystem::remove(tmp, ec);
				ec.clear();
			}
			return true;
		}
		out.clear();
		if (attempt == 0)
			std::this_thread::sleep_for(std::chrono::milliseconds(250));
	}
	// An expired cache remains useful during a temporary outage.
	std::ifstream in(path, std::ios::binary);
	if (!in)
		return false;
	out.assign(std::istreambuf_iterator<char>(in), {});
	Features parsed;
	return in.eof() && parse_tile(out, parsed);
}

double merc_y(double lat)
{
	lat = std::clamp(lat, -85.0511287798066, 85.0511287798066);
	return (1.0 - std::asinh(std::tan(lat * std::numbers::pi / 180.0)) /
						   std::numbers::pi) *
		   0.5;
}

void fill_row(const std::vector<Polygon> &polygons, const std::vector<double> &xs,
		double y, std::vector<double> &crossings, std::vector<std::uint8_t> &row,
		bool value)
{
	for (const auto &polygon : polygons) {
		crossings.clear();
		for (const auto &ring : polygon)
			for (std::size_t i = 0; i < ring.size(); ++i) {
				const auto [x0, y0] = ring[i];
				const auto [x1, y1] = ring[(i + 1) % ring.size()];
				if ((y0 <= y) != (y1 <= y))
					crossings.push_back(x0 + (y - y0) / (y1 - y0) * (x1 - x0));
			}
		std::sort(crossings.begin(), crossings.end());
		for (std::size_t i = 0; i + 1 < crossings.size(); i += 2) {
			const auto first =
					std::lower_bound(xs.begin(), xs.end(), crossings[i]) - xs.begin();
			const auto last =
					std::lower_bound(xs.begin(), xs.end(), crossings[i + 1]) - xs.begin();
			std::fill(row.begin() + first, row.begin() + last, value ? 1 : 0);
		}
	}
}
}

void mark_mapterhorn_surface_model(const GeoBBox &bbox,
		const std::filesystem::path &cache_root, SourcePixels &source, std::size_t width,
		std::size_t height)
{
	if (width < 2 || height < 2 || source.height() != height)
		return;
	const double min_lat = bbox.min_lat, max_lat = bbox.max_lat;
	const double min_lon = bbox.min_lon, max_lon = bbox.max_lon;
	if (!(max_lat > min_lat && max_lon > min_lon))
		return;
	std::uint8_t zoom = MAX_ZOOM;
	std::uint32_t x0{}, x1{}, y0{}, y1{};
	auto tile_range = [&] {
		const std::uint32_t n = 1u << zoom;
		auto tx = [n](double lon) {
			return static_cast<std::uint32_t>(std::clamp(
					std::floor((lon + 180.0) / 360.0 * n), 0.0, double(n - 1)));
		};
		auto ty = [n](double lat) {
			return static_cast<std::uint32_t>(
					std::clamp(std::floor(merc_y(lat) * n), 0.0, double(n - 1)));
		};
		x0 = tx(min_lon);
		x1 = tx(max_lon);
		y0 = ty(max_lat);
		y1 = ty(min_lat);
	};
	for (;;) {
		tile_range();
		if (std::size_t(x1 - x0 + 1) * (y1 - y0 + 1) <= MAX_TILES || zoom == 0)
			break;
		--zoom;
	}
	const double n = std::ldexp(1.0, zoom);
	struct TileKey
	{
		std::uint32_t x, y;
	};
	std::vector<TileKey> keys;
	for (std::uint32_t x = x0; x <= x1; ++x)
		for (std::uint32_t y = y0; y <= y1; ++y)
			keys.push_back({x, y});
	std::vector<Features> tile_features(keys.size());
	std::atomic_size_t next{0};
	std::atomic_bool failed{false};
	auto worker = [&] {
		for (;;) {
			const auto k = next.fetch_add(1, std::memory_order_relaxed);
			if (k >= keys.size() || failed.load(std::memory_order_relaxed))
				return;
			const auto [x, y] = keys[k];
			const auto path =
					cache_root / "mapterhorn_coverage" /
					("coverage_z" + std::to_string(zoom) + "_x" + std::to_string(x) +
							"_y" + std::to_string(y) + ".mvt");
			const auto url = "https://single-archive-tiles.mapterhorn.com/coverage/" +
							 std::to_string(zoom) + "/" + std::to_string(x) + "/" +
							 std::to_string(y) + ".mvt";
			std::vector<std::uint8_t> bytes;
			if (!load_or_fetch(path, url, bytes) ||
					!parse_tile(bytes, tile_features[k])) {
				failed.store(true, std::memory_order_relaxed);
				return;
			}
		}
	};
	std::vector<std::thread> workers;
	const auto worker_count = std::min<std::size_t>(4, keys.size());
	for (std::size_t i = 1; i < worker_count; ++i)
		workers.emplace_back(worker);
	worker();
	for (auto &thread : workers)
		thread.join();
	if (failed.load(std::memory_order_relaxed))
		return;
	std::vector<Polygon> surface, terrain;
	for (std::size_t k = 0; k < keys.size(); ++k) {
		const auto [x, y] = keys[k];
		for (auto &[is_surface, polygon] : tile_features[k]) {
			for (auto &ring : polygon)
				for (auto &[px, py] : ring) {
					px = (x + px) / n;
					py = (y + py) / n;
				}
			(is_surface ? surface : terrain).push_back(std::move(polygon));
		}
	}
	const double lat_span = max_lat - min_lat, lon_span = max_lon - min_lon;
	const double lat_m = lat_span * 111195.0 / (height - 1);
	const double lon_m = lon_span * 111195.0 *
						 std::cos((min_lat + max_lat) * 0.5 * std::numbers::pi / 180.0) /
						 (width - 1);
	const double cell_m = (lat_m + lon_m) * 0.5;
	const auto step = std::max<std::size_t>(
			std::clamp<std::size_t>(static_cast<std::size_t>(std::max(1.0,
											std::round(8.0 / std::max(cell_m, 1e-6)))),
					1, 8),
			(std::max(width, height) + 2047) / 2048);
	const auto [cols, rows] = SourcePixels::lattice_dims(width, height, step);
	std::vector<double> xs(cols), ys(rows);
	for (std::size_t i = 0; i < cols; ++i) {
		const auto gx = std::min(i * step, width - 1);
		const double lon = min_lon + double(gx) / (width - 1) * lon_span;
		xs[i] = (lon + 180.0) / 360.0;
	}
	for (std::size_t j = 0; j < rows; ++j) {
		const auto gz = std::min(j * step, height - 1);
		const double lat = max_lat - double(gz) / (height - 1) * lat_span;
		ys[j] = merc_y(lat);
	}
	std::vector<std::uint8_t> mask(cols * rows, 0), row(cols, 0);
	std::vector<double> crossings;
	std::size_t count = 0;
	for (std::size_t j = 0; j < rows; ++j) {
		std::fill(row.begin(), row.end(), 0);
		fill_row(surface, xs, ys[j], crossings, row, true);
		fill_row(terrain, xs, ys[j], crossings, row, false);
		std::copy(row.begin(), row.end(), mask.begin() + j * cols);
		count += std::count(row.begin(), row.end(), std::uint8_t(1));
	}
	if (count)
		std::clog << "Mapterhorn coverage: GLO-30 under "
				  << std::lround(100.0 * count / mask.size())
				  << "% of the area, terrain models under the rest\n";
	source.mark_surface_model(width, step, mask, 30.0f);
}
}
