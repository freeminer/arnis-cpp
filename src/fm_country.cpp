#include "fm_country.h"

#include "assets_root.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iterator>
#include <iostream>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

namespace arnis::fm_country
{
namespace
{
struct Point
{
	double lon;
	double lat;
};

struct Country
{
	std::string code;
	std::vector<std::vector<Point>> rings;
	double min_lon{std::numeric_limits<double>::max()};
	double min_lat{std::numeric_limits<double>::max()};
	double max_lon{std::numeric_limits<double>::lowest()};
	double max_lat{std::numeric_limits<double>::lowest()};
};

std::uint16_t read_u16(const std::vector<std::uint8_t> &bytes, std::size_t &at)
{
	if (at + 2 > bytes.size())
		throw std::runtime_error("truncated country borders");
	const auto value = static_cast<std::uint16_t>(bytes[at]) |
					   static_cast<std::uint16_t>(bytes[at + 1] << 8);
	at += 2;
	return value;
}

std::int16_t read_i16(const std::vector<std::uint8_t> &bytes, std::size_t &at)
{
	return static_cast<std::int16_t>(read_u16(bytes, at));
}

std::vector<Country> load()
{
	std::ifstream input(assets::path("borders/countries_110m.bin"), std::ios::binary);
	if (!input)
		return {};
	std::vector<std::uint8_t> bytes((std::istreambuf_iterator<char>(input)), {});
	try {
		if (bytes.size() < 6 ||
				std::string_view(reinterpret_cast<const char *>(bytes.data()), 4) !=
						"CTRY")
			throw std::runtime_error("bad country-border magic");
		std::size_t at = 4;
		const auto count = read_u16(bytes, at);
		std::vector<Country> countries;
		countries.reserve(count);
		for (std::uint16_t i = 0; i < count; ++i) {
			if (at + 2 > bytes.size())
				throw std::runtime_error("truncated country code");
			Country country;
			country.code.assign(reinterpret_cast<const char *>(bytes.data() + at), 2);
			at += 2;
			const auto ring_count = read_u16(bytes, at);
			country.rings.reserve(ring_count);
			for (std::uint16_t r = 0; r < ring_count; ++r) {
				const auto points = read_u16(bytes, at);
				if (points > (bytes.size() - at) / 4)
					throw std::runtime_error("truncated country ring");
				std::vector<Point> ring;
				ring.reserve(points);
				for (std::uint16_t p = 0; p < points; ++p) {
					const double lon = read_i16(bytes, at) / 100.0;
					const double lat = read_i16(bytes, at) / 100.0;
					ring.push_back({lon, lat});
					country.min_lon = std::min(country.min_lon, lon);
					country.min_lat = std::min(country.min_lat, lat);
					country.max_lon = std::max(country.max_lon, lon);
					country.max_lat = std::max(country.max_lat, lat);
				}
				country.rings.push_back(std::move(ring));
			}
			countries.push_back(std::move(country));
		}
		if (at != bytes.size())
			throw std::runtime_error("trailing country-border data");
		return countries;
	} catch (const std::exception &error) {
		std::cerr << "Warning: bundled country borders do not read (" << error.what()
				  << ")\n";
		return {};
	}
}

const std::vector<Country> &countries()
{
	static const auto value = load();
	return value;
}

bool inside(const std::vector<Point> &ring, double lon, double lat)
{
	if (ring.size() < 3)
		return false;
	bool hit = false;
	std::size_t j = ring.size() - 1;
	for (std::size_t i = 0; i < ring.size(); ++i) {
		const auto &a = ring[i];
		const auto &b = ring[j];
		if ((a.lat > lat) != (b.lat > lat) &&
				lon < (b.lon - a.lon) * (lat - a.lat) / (b.lat - a.lat) + a.lon)
			hit = !hit;
		j = i;
	}
	return hit;
}
} // namespace

std::optional<std::string_view> country_at(double latitude, double longitude)
{
	const auto &data = countries();
	for (const auto &country : data) {
		if (longitude < country.min_lon || longitude > country.max_lon ||
				latitude < country.min_lat || latitude > country.max_lat)
			continue;
		if (std::any_of(country.rings.begin(), country.rings.end(),
					[&](const auto &ring) { return inside(ring, longitude, latitude); }))
			return country.code;
	}

	constexpr double nearest_reach = 1.5;
	constexpr double pi = 3.14159265358979323846;
	const double east_west_scale = std::max(0.1, std::cos(latitude * pi / 180.0));
	double nearest = nearest_reach;
	const Country *best = nullptr;
	for (const auto &country : data)
		for (const auto &ring : country.rings)
			for (const auto &point : ring) {
				const double distance = std::hypot(
						(point.lon - longitude) * east_west_scale, point.lat - latitude);
				if (distance <= nearest_reach && (!best || distance < nearest)) {
					nearest = distance;
					best = &country;
				}
			}
	return best ? std::optional<std::string_view>(best->code) : std::nullopt;
}

} // namespace arnis::fm_country
