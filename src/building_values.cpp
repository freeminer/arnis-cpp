#include "building_values.h"

#include "../../arnis_world_editor.h"
#include "bresenham.h"
#include "colors.h"
#include "strict_parse.h"
#include "element_processing/subprocessor/interior/uses.h"
#include "survey/roofs.h"
#include "cache_root.h"
#include "fm_tile_mirror.h"
#include "net.h"
#include "coordinate_system/geographic/llbbox.h"
#include "models_3d/index.h"
#include "overture/pmtiles.h"
#include "retrieve_data.h"
#include "../../../../util/hashing.h"

#include <nlohmann/json.hpp>
#include <curl/curl.h>

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cctype>
#include <charconv>
#include <fstream>
#include <iostream>
#include <mutex>
#include <limits>
#include <map>
#include <set>
#include <string_view>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <zlib.h>
#if defined(_WIN32)
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#elif !defined(__EMSCRIPTEN__)
#include <fcntl.h>
#include <sys/file.h>
#include <unistd.h>
#endif

namespace arnis::building_values
{
std::filesystem::path entries_cache_root()
{
	const char *dev = std::getenv("ARNIS_BUILDING_ENTRIES_AT");
	return cache::base_directory() /
		   (dev && *dev ? "building_entries_dev" : "building_entries");
}

namespace
{
using Json = nlohmann::json;
using Point = std::pair<double, double>;
constexpr std::string_view MARKER = "arnis:values";
constexpr std::string_view NO_SHOP = "arnis:no_shop";
constexpr std::string_view WINDOW_SURROUND = "arnis:window_surround";
constexpr std::string_view BALCONIES = "arnis:balconies";
constexpr std::string_view ENTRIES_URL =
		"https://raw.githubusercontent.com/louis-e/arnis/building-entries-data/building_entries.json";
constexpr std::string_view ENTRIES_HOME =
		"https://raw.githubusercontent.com/louis-e/arnis/building-entries-data/";
constexpr std::string_view ENTRIES_SQUARE_HOME =
		"https://tiles.arnisproject.com/entries/v1/";
constexpr std::size_t MAX_ENTRIES_BYTES = 32 * 1024 * 1024;
constexpr std::size_t MAX_ENTRY_SQUARE_BYTES = 8 * 1024 * 1024;
constexpr std::size_t MAX_ENTRY_AREA_BYTES = 32 * MAX_ENTRY_SQUARE_BYTES;
constexpr auto ENTRIES_FRESH_FOR = std::chrono::hours(24);
constexpr auto ENTRIES_RETRY_AFTER = std::chrono::hours(6);
constexpr auto ENTRY_SQUARE_REQUEST_GAP = std::chrono::milliseconds(300);
constexpr auto ENTRY_SQUARE_REQUEST_TIMEOUT = std::chrono::seconds(10);
constexpr std::size_t MAX_ENTRY_RELIEF_UNPACKED = 8 * 1024 * 1024;
constexpr std::size_t MAX_ENTRY_RELIEF_OWNED = 2'000'000;

std::size_t max_entry_manifest_bytes(const std::filesystem::path &path)
{
	return path.filename() == "area-v1.json" ? MAX_ENTRY_AREA_BYTES : MAX_ENTRIES_BYTES;
}

struct HttpBody
{
	std::vector<char> bytes;
	std::size_t cap = MAX_ENTRIES_BYTES;
	bool too_large = false;
	bool too_slow = false;
	std::chrono::milliseconds rate_grace{};
	double minimum_bytes_per_second = 0.0;
	std::chrono::steady_clock::time_point started = std::chrono::steady_clock::now();
};

struct HttpHeaders
{
	std::string etag;
	HttpBody *body = nullptr;
};

class EntrySquaresLock
{
#if defined(_WIN32)
	HANDLE handle_ = INVALID_HANDLE_VALUE;
	OVERLAPPED overlap_{};
#elif !defined(__EMSCRIPTEN__)
	int fd_ = -1;
#endif

public:
	EntrySquaresLock(const std::filesystem::path &path, std::chrono::milliseconds timeout)
	{
#if defined(_WIN32)
		handle_ = CreateFileW(path.c_str(), GENERIC_READ | GENERIC_WRITE,
				FILE_SHARE_READ | FILE_SHARE_WRITE, nullptr, OPEN_ALWAYS,
				FILE_ATTRIBUTE_NORMAL, nullptr);
		if (handle_ == INVALID_HANDLE_VALUE)
			return;
		const auto deadline = std::chrono::steady_clock::now() + timeout;
		for (;;) {
			if (LockFileEx(handle_, LOCKFILE_EXCLUSIVE_LOCK | LOCKFILE_FAIL_IMMEDIATELY,
						0, MAXDWORD, MAXDWORD, &overlap_))
				return;
			if (GetLastError() != ERROR_LOCK_VIOLATION ||
					std::chrono::steady_clock::now() >= deadline)
				break;
			std::this_thread::sleep_for(std::chrono::milliseconds(50));
		}
		CloseHandle(handle_);
		handle_ = INVALID_HANDLE_VALUE;
#elif !defined(__EMSCRIPTEN__)
		fd_ = ::open(path.c_str(), O_CREAT | O_RDWR, 0666);
		if (fd_ < 0)
			return;
		const auto deadline = std::chrono::steady_clock::now() + timeout;
		for (;;) {
			if (::flock(fd_, LOCK_EX | LOCK_NB) == 0)
				return;
			if ((errno != EWOULDBLOCK && errno != EAGAIN) ||
					std::chrono::steady_clock::now() >= deadline)
				break;
			std::this_thread::sleep_for(std::chrono::milliseconds(50));
		}
		::close(fd_);
		fd_ = -1;
#else
		(void)path;
		(void)timeout;
#endif
	}

	~EntrySquaresLock()
	{
#if defined(_WIN32)
		if (handle_ != INVALID_HANDLE_VALUE) {
			UnlockFileEx(handle_, 0, MAXDWORD, MAXDWORD, &overlap_);
			CloseHandle(handle_);
		}
#elif !defined(__EMSCRIPTEN__)
		if (fd_ >= 0) {
			::flock(fd_, LOCK_UN);
			::close(fd_);
		}
#endif
	}

	bool held() const
	{
#if defined(_WIN32)
		return handle_ != INVALID_HANDLE_VALUE;
#elif !defined(__EMSCRIPTEN__)
		return fd_ >= 0;
#else
		return true;
#endif
	}
};

// Match Rust's `Turns::across(cache_root()/"pace")`: keep requests to the
// building-entry host 300 ms apart across processes as well as within a run.
std::optional<std::chrono::steady_clock::time_point> &entry_square_last_finished()
{
	static std::optional<std::chrono::steady_clock::time_point> finished;
	return finished;
}

bool pace_entry_square_request(const std::filesystem::path &cache,
		std::chrono::steady_clock::time_point deadline)
{
	auto &previous_finished = entry_square_last_finished();
	if (previous_finished) {
		const auto local_start = *previous_finished + ENTRY_SQUARE_REQUEST_GAP;
		if (local_start > deadline)
			return false;
		std::this_thread::sleep_until(local_start);
	}
	const auto pace_path = cache / "pace";
	std::error_code ec;
	std::filesystem::create_directories(pace_path.parent_path(), ec);
	if (!ec) {
		const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(
				deadline - std::chrono::steady_clock::now());
		if (remaining <= std::chrono::milliseconds::zero())
			return false;
		EntrySquaresLock lock(pace_path, remaining);
		if (lock.held()) {
			std::uint64_t last_ms = 0;
			{
				std::ifstream input(pace_path);
				input >> last_ms;
			}
			const auto now_ms = [] {
				return static_cast<std::uint64_t>(
						std::chrono::duration_cast<std::chrono::milliseconds>(
								std::chrono::system_clock::now().time_since_epoch())
								.count());
			};
			const auto now = now_ms();
			const auto wait_ms = std::min<std::uint64_t>(
					last_ms + ENTRY_SQUARE_REQUEST_GAP.count() > now
							? last_ms + ENTRY_SQUARE_REQUEST_GAP.count() - now
							: 0,
					ENTRY_SQUARE_REQUEST_GAP.count());
			const auto wait = std::chrono::milliseconds(wait_ms);
			if (std::chrono::steady_clock::now() + wait > deadline)
				return false;
			std::this_thread::sleep_for(wait);
			{
				std::ofstream output(pace_path, std::ios::trunc);
				if (output)
					output << now_ms();
			}
		}
	}
	return std::chrono::steady_clock::now() < deadline;
}

std::size_t capture_http_headers(
		char *data, std::size_t size, std::size_t count, void *context)
{
	const auto length = size * count;
	std::string_view line(data, length);
	if (line == "\r\n" || line == "\n") {
		auto *headers = static_cast<HttpHeaders *>(context);
		if (headers->body)
			headers->body->started = std::chrono::steady_clock::now();
	}
	const auto colon = line.find(':');
	if (colon != std::string_view::npos) {
		std::string name(line.substr(0, colon));
		std::transform(name.begin(), name.end(), name.begin(),
				[](unsigned char c) { return static_cast<char>(std::tolower(c)); });
		if (name == "etag") {
			auto value = line.substr(colon + 1);
			while (!value.empty() &&
					std::isspace(static_cast<unsigned char>(value.front())))
				value.remove_prefix(1);
			while (!value.empty() &&
					std::isspace(static_cast<unsigned char>(value.back())))
				value.remove_suffix(1);
			static_cast<HttpHeaders *>(context)->etag.assign(value);
		}
	}
	return length;
}

std::size_t append_http_body(
		char *data, std::size_t size, std::size_t count, void *context)
{
	auto &body = *static_cast<HttpBody *>(context);
	const auto length = size * count;
	if (length > body.cap - std::min(body.cap, body.bytes.size())) {
		body.too_large = true;
		return 0;
	}
	body.bytes.insert(body.bytes.end(), data, data + length);
	if (body.minimum_bytes_per_second > 0.0) {
		const auto elapsed = std::chrono::steady_clock::now() - body.started;
		const auto past_grace = elapsed - body.rate_grace;
		const auto required = std::chrono::duration<double>(past_grace).count() *
							  body.minimum_bytes_per_second;
		if (required > 0.0 && static_cast<double>(body.bytes.size()) < required) {
			body.too_slow = true;
			return 0;
		}
	}
	return length;
}

bool valid_entries_list(const std::vector<char> &bytes)
{
	if (bytes.empty() || bytes.size() > MAX_ENTRY_AREA_BYTES)
		return false;
	const auto document = Json::parse(bytes.begin(), bytes.end(), nullptr, false);
	if (!document.is_object() || !document.contains("format") ||
			!document["format"].is_number_integer() ||
			document["format"].get<std::int64_t>() != 1 ||
			!document.contains("entries") || !document["entries"].is_array())
		return false;
	return document["entries"].size() <= 100'000;
}

std::optional<std::uint64_t> entry_square_timestamp(std::string_view value)
{
	if (value.size() < 20 || value.back() != 'Z' || value[4] != '-' || value[7] != '-' ||
			value[10] != 'T' || value[13] != ':' || value[16] != ':')
		return std::nullopt;
	const auto digits = [&](std::size_t first,
								std::size_t last) -> std::optional<std::uint64_t> {
		unsigned result = 0;
		const auto begin = value.data() + first;
		const auto end = value.data() + last;
		const auto parsed = std::from_chars(begin, end, result);
		return parsed.ec == std::errc{} && parsed.ptr == end
					   ? std::optional<std::uint64_t>(result)
					   : std::nullopt;
	};
	const auto year = digits(0, 4), month = digits(5, 7), day = digits(8, 10);
	const auto hour = digits(11, 13), minute = digits(14, 16), second = digits(17, 19);
	if (!year || !month || !day || !hour || !minute || !second || *year < 1970 ||
			*month < 1 || *month > 12 || *day < 1 || *day > 31 || *hour > 23 ||
			*minute > 59 || *second > 60)
		return std::nullopt;
	if (value.size() > 20 &&
			(value[19] != '.' || value.size() == 21 ||
					!std::all_of(value.begin() + 20, value.end() - 1,
							[](unsigned char c) { return std::isdigit(c) != 0; })))
		return std::nullopt;
	const auto adjusted_year = *month <= 2 ? *year - 1 : *year;
	const auto adjusted_month = *month <= 2 ? *month + 9 : *month - 3;
	const auto days = 365 * adjusted_year + adjusted_year / 4 - adjusted_year / 100 +
					  adjusted_year / 400 + (153 * adjusted_month + 2) / 5 + *day - 1 -
					  719'468;
	return days * 86'400 + *hour * 3'600 + *minute * 60 + *second;
}

bool timely_entry_square(const std::vector<char> &bytes)
{
	const auto document = Json::parse(bytes.begin(), bytes.end(), nullptr, false);
	if (!document.is_object() || !document.contains("as_of") ||
			!document["as_of"].is_string())
		return false;
	const auto stamp = entry_square_timestamp(document["as_of"].get<std::string>());
	if (!stamp)
		return false;
	const auto now =
			static_cast<std::uint64_t>(std::chrono::duration_cast<std::chrono::seconds>(
					std::chrono::system_clock::now().time_since_epoch())
											   .count());
	return *stamp <= now + 24 * 60 * 60;
}

bool valid_entry_square_note(const Json &note)
{
	if (!note.is_object() || !note.contains("version") ||
			(!note["version"].is_number_unsigned() &&
					!note["version"].is_number_integer()))
		return false;
	const auto version =
			note["version"].is_number_unsigned()
					? note["version"].get<std::uint64_t>()
					: (note["version"].get<std::int64_t>() < 0
									  ? std::uint64_t{0}
									  : static_cast<std::uint64_t>(
												note["version"].get<std::int64_t>()));
	if (version != 1)
		return false;
	if (note.contains("etag") && !note["etag"].is_string())
		return false;
	if (note.contains("tried_at")) {
		const auto &tried_at = note["tried_at"];
		if (!tried_at.is_number_unsigned() &&
				(!tried_at.is_number_integer() || tried_at.get<std::int64_t>() < 0))
			return false;
	}
	for (const auto key : {"failed", "none"})
		if (note.contains(key) && !note[key].is_boolean())
			return false;
	return !note.contains("refused") || note["refused"].is_string();
}

bool entry_square_note_due(const Json &note)
{
	if (!valid_entry_square_note(note))
		return true;
	const auto now =
			static_cast<std::uint64_t>(std::chrono::duration_cast<std::chrono::seconds>(
					std::chrono::system_clock::now().time_since_epoch())
											   .count());
	std::uint64_t tried_at = 0;
	if (note.contains("tried_at")) {
		if (note["tried_at"].is_number_unsigned())
			tried_at = note["tried_at"].get<std::uint64_t>();
		else
			tried_at = static_cast<std::uint64_t>(note["tried_at"].get<std::int64_t>());
	}
	const auto wait =
			note.value("failed", false) ? ENTRIES_RETRY_AFTER : ENTRIES_FRESH_FOR;
	const auto wait_seconds = static_cast<std::uint64_t>(
			std::chrono::duration_cast<std::chrono::seconds>(wait).count());
	return now < tried_at || now - tried_at >= wait_seconds;
}

std::string entries_square_home();
std::optional<std::pair<std::string, std::uint64_t>> parse_osm(const Json &value);

bool entry_has_readable_payload(const Json &entry, std::string_view manifest_home = {})
{
	if (!entry.is_object())
		return false;
	const auto anchor = entry.value("anchor", Json{});
	if (!anchor.is_object() || !anchor.value("lat", Json{}).is_number() ||
			!anchor.value("lon", Json{}).is_number())
		return false;
	const double entry_lat = anchor["lat"].get<double>();
	const double entry_lon = anchor["lon"].get<double>();
	if (!std::isfinite(entry_lat) || !std::isfinite(entry_lon) ||
			std::abs(entry_lat) > 90.0 || std::abs(entry_lon) > 180.0)
		return false;
	const auto home =
			manifest_home.empty() ? entries_square_home() : std::string(manifest_home);
	const auto listed_file = [&](const Json &value, std::string_view suffix,
									 std::uint64_t max_bytes) {
		if (!value.is_object() || !value.value("sha256", Json{}).is_string() ||
				!value.value("bytes", Json{}).is_number_unsigned() ||
				!value.value("url", Json{}).is_string())
			return false;
		const auto sha = value["sha256"].get<std::string>();
		const auto bytes = value["bytes"].get<std::uint64_t>();
		return sha.size() == 64 &&
			   std::all_of(sha.begin(), sha.end(),
					   [](unsigned char c) {
						   return (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f');
					   }) &&
			   bytes > 0 && bytes <= max_bytes &&
			   value["url"].get<std::string>() ==
					   home + "files/" + sha + std::string(suffix);
	};
	const auto drawing = entry.find("drawing");
	if (drawing != entry.end() && drawing->is_object() &&
			drawing->value("level", Json{}).is_number_unsigned() &&
			drawing->value("level", Json{}).get<std::uint64_t>() <= 1 &&
			drawing->value("turn", Json{}).is_number() &&
			std::isfinite(drawing->value("turn", 0.0)) &&
			std::abs(drawing->value("turn", 0.0)) <= 360.0 &&
			listed_file(*drawing, ".schem", 8ULL * 1024 * 1024) &&
			drawing->value("size", Json{}).is_array() &&
			drawing->value("size", Json{}).size() == 3 &&
			drawing->value("origin", Json{}).is_array() &&
			drawing->value("origin", Json{}).size() == 3) {
		constexpr std::array<std::int64_t, 3> maximum{512, 384, 512};
		bool fits = true;
		for (std::size_t axis = 0; axis < 3; ++axis) {
			const auto &size = (*drawing)["size"][axis];
			const auto &origin = (*drawing)["origin"][axis];
			const auto positive = [](const Json &value) -> std::optional<std::uint64_t> {
				if (value.is_number_unsigned())
					return value.get<std::uint64_t>();
				if (value.is_number_integer()) {
					const auto number = value.get<std::int64_t>();
					if (number >= 0)
						return static_cast<std::uint64_t>(number);
				}
				return std::nullopt;
			};
			const auto dimension = positive(size);
			const auto offset = positive(origin);
			if (!dimension || !offset) {
				fits = false;
				break;
			}
			fits &= *dimension >= 1 && *dimension <= maximum[axis] &&
					*offset < *dimension && (axis != 1 || *offset <= 8);
		}
		if (fits)
			return true;
	}
	const auto relief = entry.find("relief");
	if (relief != entry.end() && relief->is_object() &&
			relief->value("level", Json{}).is_number_unsigned() &&
			relief->value("level", Json{}).get<std::uint64_t>() <= 1) {
		const auto variant_ok = [&](const Json &variant) {
			if (!listed_file(variant, ".relief", 1024ULL * 1024))
				return false;
			const auto columns = variant.find("columns");
			return columns == variant.end() || columns->is_null() ||
				   (columns->is_number_unsigned() && columns->get<std::uint64_t>() > 0 &&
						   columns->get<std::uint64_t>() <= 256);
		};
		bool variants_ok = false;
		std::size_t variant_count = 0;
		bool all_column_counts = true;
		std::unordered_set<std::uint64_t> widths;
		const auto variants = relief->find("variants");
		if (variants == relief->end() || variants->is_null()) {
			variants_ok = variant_ok(*relief);
			variant_count = variants_ok ? 1 : 0;
		} else if (variants->is_array() && !variants->empty() && variants->size() <= 64) {
			variants_ok = true;
			variant_count = variants->size();
			for (const auto &variant : *variants) {
				if (!variant_ok(variant)) {
					variants_ok = false;
					break;
				}
				const auto columns = variant.value("columns", Json{});
				if (!columns.is_number_unsigned() ||
						!widths.insert(columns.get<std::uint64_t>()).second)
					all_column_counts = false;
			}
		}
		bool span_ok = true;
		const auto span = relief->find("span");
		if (span != relief->end() && !span->is_null()) {
			span_ok = span->is_array() && span->size() == 2 && (*span)[0].is_number() &&
					  (*span)[1].is_number();
			if (span_ok) {
				const double a = (*span)[0].get<double>();
				const double b = (*span)[1].get<double>();
				span_ok = std::isfinite(a) && std::isfinite(b) && a < b && a >= -1.0 &&
						  b - a <= 1000.0;
			}
		}
		span_ok &= variant_count <= 1 ||
				   (span != relief->end() && !span->is_null() && all_column_counts);
		const auto front = relief->value("front", Json{});
		bool front_ok = front.is_array() && front.size() >= 2 && front.size() <= 32;
		std::vector<std::pair<double, double>> points;
		if (front_ok) {
			for (const auto &point : front) {
				if (!point.is_array() || point.size() != 2 || !point[0].is_number() ||
						!point[1].is_number()) {
					front_ok = false;
					break;
				}
				const double lat = point[0].get<double>();
				const double lon = point[1].get<double>();
				if (!std::isfinite(lat) || !std::isfinite(lon) || std::abs(lat) > 90 ||
						std::abs(lon) > 180) {
					front_ok = false;
					break;
				}
				points.emplace_back(lat, lon);
			}
		}
		const auto anchor = entry.value("anchor", Json{});
		front_ok &= anchor.is_object() && anchor.value("lat", Json{}).is_number() &&
					anchor.value("lon", Json{}).is_number();
		if (front_ok) {
			const double anchor_lat = anchor["lat"].get<double>();
			const double anchor_lon = anchor["lon"].get<double>();
			front_ok = std::isfinite(anchor_lat) && std::isfinite(anchor_lon) &&
					   std::abs(anchor_lat) <= 90.0 && std::abs(anchor_lon) <= 180.0;
		}
		if (front_ok) {
			const auto metres = [](const auto &a, const auto &b) {
				constexpr double k = 111320.0;
				return std::hypot((a.first - b.first) * k,
						(a.second - b.second) * k *
								std::cos(a.first * 3.14159265358979323846 / 180.0));
			};
			const Point centre{anchor["lat"].get<double>(), anchor["lon"].get<double>()};
			double chain = 0.0;
			for (std::size_t i = 0; i < points.size(); ++i) {
				front_ok &= std::abs(points[i].first) <= 85.0 &&
							metres(points[i], centre) <= 500.0;
				if (i > 0) {
					const double length = metres(points[i - 1], points[i]);
					front_ok &= length > 0.0;
					chain += length;
				}
			}
			front_ok &= chain <= 1100.0;
		}
		if (variants_ok && span_ok && front_ok)
			return true;
	}
	const auto replaces = entry.find("replaces");
	const auto values = entry.find("values");
	if (replaces == entry.end() || !replaces->is_array() || values == entry.end() ||
			!values->is_array() || values->size() > 64)
		return false;
	std::unordered_set<std::string> keys;
	for (const auto &key : *replaces) {
		if (!key.is_object() || !key.value("type", Json{}).is_string() ||
				!key.value("id", Json{}).is_number_unsigned())
			continue;
		const auto kind = key["type"].get<std::string>();
		const auto id = key["id"].get<std::uint64_t>();
		if ((kind == "way" || kind == "relation") && id > 0) {
			const auto number = std::to_string(id);
			keys.insert(kind + "/" + number);
			keys.insert((kind == "way" ? "w/" : "r/") + number);
		}
	}
	for (const auto &value : *values) {
		if (!value.is_object())
			continue;
		const auto osm = value.find("osm");
		if (osm == value.end())
			continue;
		const auto key = parse_osm(*osm);
		if (!key || !keys.contains(key->first + "/" + std::to_string(key->second)))
			continue;
		const auto point = value.find("anchor");
		if (point != value.end() && point->is_array() && point->size() == 2 &&
				(*point)[0].is_number() && (*point)[1].is_number()) {
			const double lat = (*point)[0].get<double>();
			const double lon = (*point)[1].get<double>();
			if (!std::isfinite(lat) || !std::isfinite(lon) || std::abs(lat) > 90.0 ||
					std::abs(lon) > 180.0)
				continue;
		}
		return true;
	}
	return false;
}

bool valid_entries_home(std::string_view text)
{
	CURLU *url = curl_url();
	if (!url)
		return false;
	const std::string owned(text);
	const bool parsed = curl_url_set(url, CURLUPART_URL, owned.c_str(), 0) == CURLUE_OK;
	char *scheme = nullptr, *host = nullptr, *user = nullptr, *password = nullptr;
	char *query = nullptr, *fragment = nullptr, *path = nullptr;
	const bool fields = parsed &&
						curl_url_get(url, CURLUPART_SCHEME, &scheme, 0) == CURLUE_OK &&
						curl_url_get(url, CURLUPART_HOST, &host, 0) == CURLUE_OK &&
						curl_url_get(url, CURLUPART_PATH, &path, 0) == CURLUE_OK;
	const std::string_view scheme_view = scheme ? scheme : "";
	const std::string_view host_view = host ? host : "";
	const bool local = host_view == "localhost" || host_view == "127.0.0.1";
	const bool valid = fields &&
					   (scheme_view == "https" || (local && scheme_view == "http")) &&
					   host_view.size() > 0 && path && path[0] == '/' &&
					   curl_url_get(url, CURLUPART_USER, &user, 0) != CURLUE_OK &&
					   curl_url_get(url, CURLUPART_PASSWORD, &password, 0) != CURLUE_OK &&
					   curl_url_get(url, CURLUPART_QUERY, &query, 0) != CURLUE_OK &&
					   curl_url_get(url, CURLUPART_FRAGMENT, &fragment, 0) != CURLUE_OK;
	for (char *part : {scheme, host, user, password, query, fragment, path})
		if (part)
			curl_free(part);
	curl_url_cleanup(url);
	return valid;
}

bool valid_credit_url(std::string_view text)
{
	CURLU *url = curl_url();
	if (!url)
		return false;
	const std::string owned(text);
	const bool parsed = curl_url_set(url, CURLUPART_URL, owned.c_str(), 0) == CURLUE_OK;
	char *scheme = nullptr, *host = nullptr;
	const bool valid =
			parsed && curl_url_get(url, CURLUPART_SCHEME, &scheme, 0) == CURLUE_OK &&
			curl_url_get(url, CURLUPART_HOST, &host, 0) == CURLUE_OK &&
			(std::string_view(scheme) == "http" || std::string_view(scheme) == "https") &&
			host && *host;
	if (scheme)
		curl_free(scheme);
	if (host)
		curl_free(host);
	curl_url_cleanup(url);
	return valid;
}

std::string entry_credits(const Json &entry)
{
	const auto credits = entry.find("credits");
	if (credits == entry.end() || !credits->is_array() || credits->size() > 16)
		return {};
	std::string result;
	for (const auto &credit : *credits) {
		if (!credit.is_object() || !credit.value("text", Json{}).is_string())
			continue;
		const auto &raw_text = credit["text"].get_ref<const std::string &>();
		const auto first = raw_text.find_first_not_of(" \t\r\n\f\v");
		if (first == std::string::npos)
			continue;
		const auto last = raw_text.find_last_not_of(" \t\r\n\f\v");
		const auto text = models_3d::catalogue::shown_credit(
				std::string_view(raw_text).substr(first, last - first + 1));
		if (text.empty())
			continue;
		std::string item = text;
		const auto url = credit.find("url");
		if (url != credit.end() && !url->is_null()) {
			if (!url->is_string() || !valid_credit_url(url->get<std::string>()))
				continue;
			item += " " + models_3d::catalogue::shown(url->get<std::string>());
		}
		if (!result.empty())
			result += "; ";
		result += item;
	}
	return result;
}

std::string normalized_entries_home(std::string home)
{
	if (!home.ends_with('/'))
		home.push_back('/');
	return valid_entries_home(home) ? home : std::string{};
}

std::string entries_square_home()
{
	if (const char *dev = std::getenv("ARNIS_BUILDING_ENTRIES_AT"); dev && *dev) {
		if (auto home = normalized_entries_home(dev); !home.empty())
			return home;
	}
	return std::string(ENTRIES_SQUARE_HOME);
}

std::string entries_manifest_home(const std::filesystem::path &path)
{
	std::string home = path.filename() == "area-v1.json" ? entries_square_home()
														 : std::string(ENTRIES_HOME);
	if (const char *dev = std::getenv("ARNIS_BUILDING_ENTRIES_AT"); dev && *dev) {
		if (auto candidate = normalized_entries_home(dev); !candidate.empty())
			home = std::move(candidate);
	}
	return home;
}

// Match the structural bounds of models_3d::entries::relief::Relief::read
// before a cached/downloaded relief can be treated as usable. Keeping this
// check at the cache boundary also prevents a malformed gzip bomb from being
// retained and retried by every building-generation pass.
bool valid_entry_relief(const std::vector<char> &gzip, std::size_t *eave_out = nullptr,
		Json *document_out = nullptr)
{
	try {
		if (gzip.size() < 18 || gzip.size() > 1024 * 1024 ||
				static_cast<unsigned char>(gzip[0]) != 0x1f ||
				static_cast<unsigned char>(gzip[1]) != 0x8b)
			return false;
		z_stream stream{};
		stream.next_in = reinterpret_cast<Bytef *>(const_cast<char *>(gzip.data()));
		stream.avail_in = static_cast<uInt>(gzip.size());
		if (inflateInit2(&stream, 15 + 16) != Z_OK)
			return false;
		std::vector<char> raw;
		std::array<char, 16 * 1024> chunk{};
		int status = Z_OK;
		while (status == Z_OK) {
			stream.next_out = reinterpret_cast<Bytef *>(chunk.data());
			stream.avail_out = static_cast<uInt>(chunk.size());
			status = inflate(&stream, Z_NO_FLUSH);
			const auto produced = chunk.size() - stream.avail_out;
			if (produced > MAX_ENTRY_RELIEF_UNPACKED -
								   std::min(raw.size(), MAX_ENTRY_RELIEF_UNPACKED)) {
				status = Z_MEM_ERROR;
				break;
			}
			raw.insert(raw.end(), chunk.data(), chunk.data() + produced);
		}
		const bool decoded = status == Z_STREAM_END && stream.avail_in == 0;
		inflateEnd(&stream);
		if (!decoded || raw.empty() || raw.size() > MAX_ENTRY_RELIEF_UNPACKED)
			return false;
		const auto doc = Json::parse(raw.begin(), raw.end(), nullptr, false);
		if (!doc.is_object() || !doc.contains("relief") ||
				!doc["relief"].is_number_unsigned() ||
				doc["relief"].get<unsigned>() != 1 || !doc.contains("columns") ||
				!doc["columns"].is_number_unsigned() || !doc.contains("rows") ||
				!doc["rows"].is_number_unsigned() || !doc.contains("layers") ||
				!doc["layers"].is_array() || doc["layers"].size() != 2 ||
				!doc.contains("margin") || !doc["margin"].is_number_unsigned() ||
				!doc.contains("eave") || !doc["eave"].is_number_unsigned() ||
				!doc.contains("top") || !doc["top"].is_number_unsigned() ||
				!doc.contains("front_m") || !doc["front_m"].is_number() ||
				!doc.contains("along_m") || !doc["along_m"].is_array() ||
				!doc.contains("plane") || !doc["plane"].is_array() ||
				!doc.contains("jog") || !doc["jog"].is_array() ||
				!doc.contains("palette") || !doc["palette"].is_array() ||
				doc["palette"].empty() || doc["palette"].size() > 256 ||
				!doc.contains("cells") || !doc["cells"].is_array() ||
				!doc.contains("wall") || !doc["wall"].is_string() ||
				!doc.contains("flat") || !doc["flat"].is_boolean())
			return false;
		const auto columns = doc["columns"].get<std::size_t>();
		const auto rows = doc["rows"].get<std::size_t>();
		const auto margin = doc["margin"].get<std::size_t>();
		const auto eave = doc["eave"].get<std::size_t>();
		const auto top = doc["top"].get<std::size_t>();
		if (columns == 0 || columns > 256 || rows == 0 || rows > 384 || margin > 4 ||
				eave == 0 || eave > rows || top > rows)
			return false;
		const auto dmin = doc["layers"][0], dmax = doc["layers"][1];
		if (!dmin.is_number_integer() || !dmax.is_number_integer())
			return false;
		const int low = dmin.get<int>(), high = dmax.get<int>();
		if (low < -8 || high > 12 || low > 0 || high < 0 || low > high)
			return false;
		const double front = doc["front_m"].get<double>();
		if (!std::isfinite(front) || front < 1.0 || front > 1000.0 ||
				doc["along_m"].size() != columns || doc["plane"].size() != columns ||
				doc["jog"].size() != columns)
			return false;
		double previous = -std::numeric_limits<double>::infinity();
		for (const auto &place : doc["along_m"]) {
			if (!place.is_number())
				return false;
			const double value = place.get<double>();
			if (!std::isfinite(value) || value < -1.0 || value > front + 1.0 ||
					value < previous)
				return false;
			previous = value;
		}
		for (const auto *key : {"plane", "jog"})
			for (const auto &value : doc[key])
				if (!value.is_number_integer() || std::abs(value.get<int>()) > 8)
					return false;
		for (const auto &state : doc["palette"])
			if (!state.is_string() || state.get_ref<const std::string &>().empty() ||
					state.get_ref<const std::string &>().size() > 256)
				return false;
		if (doc.contains("band") && !doc["band"].is_null()) {
			const auto &band = doc["band"];
			if (!band.is_array() || band.size() != 2 || !band[0].is_string() ||
					!band[1].is_number_unsigned() || band[1].get<unsigned>() < 2 ||
					band[1].get<unsigned>() > 64)
				return false;
		}
		const std::size_t layers = static_cast<std::size_t>(high - low + 1);
		const std::size_t strip = columns + 2 * margin;
		if (strip > std::numeric_limits<std::size_t>::max() / rows ||
				strip * rows > std::numeric_limits<std::size_t>::max() / layers)
			return false;
		const std::size_t volume = strip * rows * layers;
		const auto runs_valid = [&](const Json &runs, std::size_t expected,
										std::size_t &owned) {
			if (!runs.is_array() || runs.size() % 2 != 0 || runs.size() / 2 > expected)
				return false;
			std::size_t count = 0;
			for (std::size_t i = 0; i < runs.size(); i += 2) {
				if (!runs[i].is_number_unsigned() || !runs[i + 1].is_number_unsigned())
					return false;
				const auto n = runs[i].get<std::uint64_t>();
				const auto state = runs[i + 1].get<std::uint64_t>();
				if (n == 0 || state > doc["palette"].size() || n > expected - count)
					return false;
				count += static_cast<std::size_t>(n);
				if (state && (n > MAX_ENTRY_RELIEF_OWNED -
											 std::min(owned, MAX_ENTRY_RELIEF_OWNED)))
					return false;
				if (state)
					owned += static_cast<std::size_t>(n);
			}
			return count == expected;
		};
		std::size_t owned = 0;
		if (!runs_valid(doc["cells"], volume, owned))
			return false;
		if (doc.contains("parts")) {
			if (!doc["parts"].is_array() || doc["parts"].size() > 16)
				return false;
			for (const auto &part : doc["parts"]) {
				if (!part.is_object() || !part.contains("u0") ||
						!part["u0"].is_number_integer() || !part.contains("y0") ||
						!part["y0"].is_number_integer() || !part.contains("d_front") ||
						!part["d_front"].is_number_integer() || !part.contains("size") ||
						!part["size"].is_array() || part["size"].size() != 3 ||
						!part.contains("cells"))
					return false;
				std::array<std::size_t, 3> size{};
				for (std::size_t i = 0; i < size.size(); ++i) {
					if (!part["size"][i].is_number_unsigned())
						return false;
					size[i] = part["size"][i].get<std::size_t>();
				}
				if (size[0] == 0 || size[0] > 64 || size[1] == 0 || size[1] > 256 ||
						size[2] == 0 || size[2] > 64)
					return false;
				const auto u0 = part["u0"].get<int>(), y0 = part["y0"].get<int>();
				const auto dfront = part["d_front"].get<int>();
				if (u0 < -static_cast<int>(margin) ||
						u0 + static_cast<int>(size[0]) >
								static_cast<int>(columns + margin) ||
						y0 < 0 || y0 + static_cast<int>(size[1]) > 512 || dfront < -8 ||
						dfront > 12 || dfront - static_cast<int>(size[2]) + 1 < -16)
					return false;
				if (size[0] > MAX_ENTRY_RELIEF_OWNED / size[1] ||
						size[0] * size[1] > MAX_ENTRY_RELIEF_OWNED / size[2])
					return false;
				const auto part_volume = size[0] * size[1] * size[2];
				if (part_volume >
						MAX_ENTRY_RELIEF_OWNED - std::min(owned, MAX_ENTRY_RELIEF_OWNED))
					return false;
				owned += part_volume;
				std::size_t unused_owned = 0;
				if (!runs_valid(part["cells"], part_volume, unused_owned))
					return false;
			}
		}
		if (eave_out)
			*eave_out = eave;
		if (document_out)
			*document_out = doc;
		return true;
	} catch (...) {
		return false;
	}
}

std::vector<std::uint16_t> expand_entry_relief_runs(const Json &runs, std::size_t volume)
{
	std::vector<std::uint16_t> cells;
	cells.reserve(volume);
	for (std::size_t i = 0; i < runs.size(); i += 2) {
		const auto count = runs[i].get<std::size_t>();
		const auto state = runs[i + 1].get<std::uint16_t>();
		cells.insert(cells.end(), count, state);
	}
	return cells;
}

std::optional<std::string> entries_list_time(const std::filesystem::path &path)
{
	std::error_code ec;
	const auto size = std::filesystem::file_size(path, ec);
	if (ec || size == 0 || size > MAX_ENTRIES_BYTES)
		return std::nullopt;
	std::ifstream input(path, std::ios::binary);
	if (!input)
		return std::nullopt;
	std::vector<char> bytes(static_cast<std::size_t>(size));
	input.read(bytes.data(), static_cast<std::streamsize>(bytes.size()));
	if (!input || !valid_entries_list(bytes))
		return std::nullopt;
	const auto document = Json::parse(bytes.begin(), bytes.end(), nullptr, false);
	if (!document.contains("as_of") || !document["as_of"].is_string())
		return std::nullopt;
	return document["as_of"].get<std::string>();
}

bool write_entries_cache(
		const std::filesystem::path &path, const std::vector<char> &bytes)
{
	std::error_code ec;
	std::filesystem::create_directories(path.parent_path(), ec);
	if (ec)
		return false;
	auto temporary = path;
	temporary +=
			"." +
			std::to_string(std::hash<std::thread::id>{}(std::this_thread::get_id())) +
			"." +
			std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()) +
			".tmp";
	{
		std::ofstream output(temporary, std::ios::binary | std::ios::trunc);
		if (!output)
			return false;
		output.write(bytes.data(), static_cast<std::streamsize>(bytes.size()));
		if (!output)
			return false;
	}
	std::filesystem::rename(temporary, path, ec);
	if (!ec)
		return true;
	std::filesystem::remove(temporary, ec);
	return false;
}

struct PinnedEntrySquare
{
	bool none = true;
	std::vector<char> bytes;
};

std::filesystem::path entry_square_pin_path(const std::filesystem::path &directory,
		std::uint8_t zoom, std::uint32_t x, std::uint32_t y)
{
	return directory / (std::to_string(zoom) + "_" + std::to_string(x) + "_" +
							   std::to_string(y) + ".json");
}

std::optional<PinnedEntrySquare> read_entry_square_pin(
		const std::filesystem::path &directory, std::uint8_t zoom, std::uint32_t x,
		std::uint32_t y)
{
	const auto path = entry_square_pin_path(directory, zoom, x, y);
	std::error_code ec;
	if (!std::filesystem::exists(path, ec) || ec)
		return std::nullopt;
	const auto end = path.parent_path() / (path.stem().string() + ".end");
	const auto started = std::chrono::steady_clock::now();
	std::string outcome;
	for (;;) {
		std::ifstream marker(end, std::ios::binary);
		if (marker) {
			std::getline(marker, outcome);
			if (outcome == "done")
				break;
			if (outcome == "stale")
				return PinnedEntrySquare{};
		}
		if (std::chrono::steady_clock::now() - started >= std::chrono::seconds(30)) {
			// Rust marks a pin stale after the bounded wait. Publish the marker
			// atomically so other pieces do not each spend another 30 seconds on it.
			const auto unique =
					std::to_string(
							std::hash<std::thread::id>{}(std::this_thread::get_id())) +
					"." +
					std::to_string(
							std::chrono::steady_clock::now().time_since_epoch().count());
			auto temporary = end;
			temporary += "." + unique + ".tmp";
			{
				std::ofstream stale(temporary, std::ios::binary | std::ios::trunc);
				if (stale)
					stale << "stale\n";
			}
			std::error_code stale_error;
			std::filesystem::create_hard_link(temporary, end, stale_error);
			std::error_code remove_error;
			std::filesystem::remove(temporary, remove_error);
			if (!stale_error)
				return PinnedEntrySquare{};
			// Another reader may have completed the pin while this one expired.
			std::ifstream completed(end, std::ios::binary);
			if (!completed)
				return PinnedEntrySquare{};
			std::getline(completed, outcome);
			if (outcome == "done")
				break;
			return PinnedEntrySquare{};
		}
		std::this_thread::sleep_for(std::chrono::milliseconds(10));
	}
	std::error_code size_error;
	const auto size = std::filesystem::file_size(path, size_error);
	if (size_error || size == 0 || size > MAX_ENTRY_SQUARE_BYTES)
		return PinnedEntrySquare{};
	std::ifstream input(path, std::ios::binary);
	if (!input)
		return PinnedEntrySquare{};
	std::vector<char> bytes(static_cast<std::size_t>(size));
	input.read(bytes.data(), static_cast<std::streamsize>(bytes.size()));
	if (!input)
		return PinnedEntrySquare{};
	if (bytes.size() == 4 && std::string_view(bytes.data(), bytes.size()) == "none")
		return PinnedEntrySquare{};
	if (!valid_entries_list(bytes) || !timely_entry_square(bytes))
		return PinnedEntrySquare{};
	return PinnedEntrySquare{false, std::move(bytes)};
}

std::optional<PinnedEntrySquare> pin_entry_square(const std::filesystem::path &directory,
		std::uint8_t zoom, std::uint32_t x, std::uint32_t y,
		const std::vector<char> *bytes)
{
	std::error_code ec;
	std::filesystem::create_directories(directory, ec);
	if (ec)
		return std::nullopt;
	const auto path = entry_square_pin_path(directory, zoom, x, y);
	const auto unique =
			std::to_string(std::hash<std::thread::id>{}(std::this_thread::get_id())) +
			"." +
			std::to_string(std::chrono::steady_clock::now().time_since_epoch().count());
	auto temporary = path;
	temporary += "." + unique + ".tmp";
	{
		std::ofstream output(temporary, std::ios::binary | std::ios::trunc);
		if (!output)
			return std::nullopt;
		if (bytes && !bytes->empty())
			output.write(bytes->data(), static_cast<std::streamsize>(bytes->size()));
		else
			output.write("none", 4);
		if (!output) {
			output.close();
			std::filesystem::remove(temporary, ec);
			return std::nullopt;
		}
	}
	ec.clear();
	std::filesystem::create_hard_link(temporary, path, ec);
	const bool linked = !ec;
	if (!linked && ec != std::errc::file_exists) {
		ec.clear();
		std::filesystem::copy_file(
				temporary, path, std::filesystem::copy_options::none, ec);
	}
	const bool created = linked || !ec;
	std::filesystem::remove(temporary, ec);
	if (created) {
		// A link created by this call is whole before it becomes visible. Mark it
		// complete with another no-replace link so other pieces never read a
		// writer's in-progress file.
		auto marker_temp = path;
		marker_temp += "." + unique + ".end.tmp";
		{
			std::ofstream marker(marker_temp, std::ios::binary | std::ios::trunc);
			if (marker)
				marker << "done\n";
		}
		auto marker_path = path;
		marker_path.replace_extension(".end");
		std::error_code marker_error;
		std::filesystem::create_hard_link(marker_temp, marker_path, marker_error);
		std::filesystem::remove(marker_temp, marker_error);
	}
	return read_entry_square_pin(directory, zoom, x, y);
}

std::optional<std::vector<char>> fetch_entries_list(const std::string &url)
{
	try {
		auto permit = net::request_permit("building entries list");
		CURL *curl = curl_easy_init();
		if (!curl)
			return std::nullopt;
		HttpBody body;
		curl_easy_setopt(curl, CURLOPT_URL, url.c_str());
		curl_easy_setopt(curl, CURLOPT_FOLLOWLOCATION, 0L);
		curl_easy_setopt(curl, CURLOPT_CONNECTTIMEOUT, 3L);
		curl_easy_setopt(curl, CURLOPT_TIMEOUT, 5L);
		curl_easy_setopt(curl, CURLOPT_NOSIGNAL, 1L);
		const auto user_agent = retrieve_data::osm_user_agent();
		curl_easy_setopt(curl, CURLOPT_USERAGENT, user_agent.c_str());
		curl_easy_setopt(curl, CURLOPT_ACCEPT_ENCODING, "identity");
		curl_easy_setopt(curl, CURLOPT_WRITEFUNCTION, append_http_body);
		curl_easy_setopt(curl, CURLOPT_WRITEDATA, &body);
		const auto result = curl_easy_perform(curl);
		long status = 0;
		char *effective_url = nullptr;
		curl_easy_getinfo(curl, CURLINFO_RESPONSE_CODE, &status);
		curl_easy_getinfo(curl, CURLINFO_EFFECTIVE_URL, &effective_url);
		const std::string_view final_url = effective_url ? effective_url : "";
		const bool allowed =
				final_url.starts_with(
						"https://raw.githubusercontent.com/louis-e/arnis/") ||
				final_url.starts_with("https://") && url.starts_with("https://") &&
						final_url == url ||
				(final_url.starts_with("http://localhost/") ||
						final_url.starts_with("http://127.0.0.1/")) &&
						final_url == url;
		curl_easy_cleanup(curl);
		if (result != CURLE_OK || body.too_large || status < 200 || status >= 300 ||
				!allowed || !valid_entries_list(body.bytes))
			return std::nullopt;
		return std::move(body.bytes);
	} catch (const std::exception &) {
		return std::nullopt;
	}
}

std::filesystem::path entries_list_path(const std::filesystem::path &seed_path,
		const geographic::LLBBox *area = nullptr,
		const std::filesystem::path *pinned_dir = nullptr,
		bool pin_unknown_squares = true)
{
	if (const char *held = std::getenv("ARNIS_BUILDING_ENTRIES"); held && *held)
		return std::filesystem::path(held);
	static std::mutex refresh_mutex;
	const std::lock_guard lock(refresh_mutex);
	const auto cache = entries_cache_root();
	const auto pinned =
			pinned_dir ? *pinned_dir / "area-v1.json" : std::filesystem::path{};
	const auto empty_area_list = [&]() {
		const auto aggregate = pinned_dir ? pinned : cache / "area-v1.json";
		const std::string text =
				R"({"format":1,"as_of":"1970-01-01T00:00:00Z","entries":[]})";
		const std::vector<char> bytes(text.begin(), text.end());
		return write_entries_cache(aggregate, bytes) ? aggregate : seed_path;
	};
	// Rust's current feed is sharded by zoom-8 Web Mercator squares. Read only
	// nearby squares (including a 1 km anchor margin), retaining the last good
	// square on request/validation failure. Calls without geographic bounds keep
	// the legacy single-file behavior for library clients.
	if (area) {
		constexpr std::uint8_t zoom = 8;
		constexpr std::size_t max_squares = 32;
		constexpr auto entry_request_deadline = std::chrono::seconds(5);
		constexpr auto entry_request_per_square = std::chrono::milliseconds(500);
		constexpr double m_per_lat = 110574.0, m_per_lon = 111320.0;
		const auto &lo = area->min();
		const auto &hi = area->max();
		const double south = std::max(-90.0, lo.lat() - 1000.0 / m_per_lat);
		const double north = std::min(90.0, hi.lat() + 1000.0 / m_per_lat);
		const double cosine =
				std::cos(std::min(85.06, std::max(std::abs(south), std::abs(north))) *
						 3.14159265358979323846 / 180.0);
		const double dlon = 1000.0 / (m_per_lon * std::max(cosine, 0.086));
		const geographic::LLBBox widened(south, std::max(-180.0, lo.lng() - dlon), north,
				std::min(180.0, hi.lng() + dlon));
		const auto [x0, x1, y0, y1] = overture::pmtiles::tile_range(widened, zoom);
		const auto count = (std::uint64_t(x1) - x0 + 1) * (std::uint64_t(y1) - y0 + 1);
		if (count <= max_squares) {
			Json merged{{"format", 1}, {"as_of", ""}, {"entries", Json::array()}};
			std::unordered_set<std::string> ids, replaced;
			std::size_t bytes_kept = 0;
			bool read_any = false;
			bool refresh_lock_attempted = false;
			bool refresh_lock_held = false;
			bool stop_refreshing = false;
			std::unique_ptr<EntrySquaresLock> refresh_lock;
			std::optional<std::chrono::steady_clock::time_point> refresh_deadline;
			for (std::uint32_t x = x0; x <= x1 && !stop_refreshing; ++x) {
				for (std::uint32_t y = y0; y <= y1 && !stop_refreshing; ++y) {
					const auto square = cache / "squares" / std::to_string(zoom) /
										std::to_string(x) / (std::to_string(y) + ".json");
					const auto note = square.parent_path() /
									  (square.stem().string() + ".note.json");
					Json note_doc = Json::object();
					bool valid_note = false;
					{
						std::ifstream input(note, std::ios::binary);
						if (input)
							note_doc = Json::parse(input, nullptr, false);
						valid_note = valid_entry_square_note(note_doc);
						if (!valid_note)
							note_doc = Json::object();
					}
					bool noted_none = note_doc.value("none", false);
					auto old_etag = note_doc.value("refused", std::string{}).empty()
											? note_doc.value("etag", std::string{})
											: note_doc.value("refused", std::string{});
					std::vector<char> raw;
					const auto read_cached = [&]() {
						std::error_code size_error;
						const auto size = std::filesystem::file_size(square, size_error);
						if (size_error || size == 0 || size > MAX_ENTRY_SQUARE_BYTES)
							return false;
						std::ifstream in(square, std::ios::binary);
						if (!in)
							return false;
						raw.resize(static_cast<std::size_t>(size));
						in.read(raw.data(), static_cast<std::streamsize>(raw.size()));
						return bool(in) && valid_entries_list(raw) &&
							   timely_entry_square(raw);
					};
					bool have_square = !noted_none && read_cached();
					bool pinned_square = false;
					if (pinned_dir) {
						if (const auto pinned =
										read_entry_square_pin(*pinned_dir, zoom, x, y)) {
							pinned_square = true;
							have_square = !pinned->none;
							raw = pinned->bytes;
						}
					}
					bool retry_allowed = entry_square_note_due(note_doc);
					bool needs_refresh =
							!pinned_square && retry_allowed && !net::offline();
					if (needs_refresh && !refresh_lock_attempted) {
						refresh_lock_attempted = true;
						const auto lock_dir = cache / "squares";
						std::error_code lock_dir_error;
						std::filesystem::create_directories(lock_dir, lock_dir_error);
						if (!lock_dir_error) {
							std::size_t due_squares = 0;
							if (!net::offline()) {
								for (std::uint32_t due_x = x0; due_x <= x1; ++due_x) {
									for (std::uint32_t due_y = y0; due_y <= y1; ++due_y) {
										if (pinned_dir) {
											std::error_code pin_error;
											if (std::filesystem::exists(
														entry_square_pin_path(*pinned_dir,
																zoom, due_x, due_y),
														pin_error) &&
													!pin_error)
												continue;
										}
										const auto due_square =
												cache / "squares" / std::to_string(zoom) /
												std::to_string(due_x) /
												(std::to_string(due_y) + ".json");
										const auto due_note =
												due_square.parent_path() /
												(due_square.stem().string() +
														".note.json");
										Json due_doc = Json::object();
										{
											std::ifstream due_input(
													due_note, std::ios::binary);
											if (due_input)
												due_doc = Json::parse(
														due_input, nullptr, false);
										}
										if (entry_square_note_due(due_doc))
											++due_squares;
									}
								}
							}
							refresh_lock = std::make_unique<EntrySquaresLock>(
									lock_dir / "asking.lock",
									entry_request_deadline +
											entry_request_per_square *
													static_cast<int>(max_squares));
							refresh_lock_held = refresh_lock->held();
							if (refresh_lock_held) {
								refresh_deadline = std::chrono::steady_clock::now() +
												   entry_request_deadline +
												   entry_request_per_square *
														   static_cast<int>(due_squares);
								// A process may have completed this square while this
								// caller waited for the shared asking lock.
								std::ifstream latest_note(note, std::ios::binary);
								Json latest_doc = Json::object();
								if (latest_note)
									latest_doc = Json::parse(latest_note, nullptr, false);
								valid_note = valid_entry_square_note(latest_doc);
								if (valid_note) {
									note_doc = std::move(latest_doc);
									noted_none = note_doc.value("none", false);
									old_etag = note_doc.value("refused", std::string{})
															   .empty()
													   ? note_doc.value(
																 "etag", std::string{})
													   : note_doc.value("refused",
																 std::string{});
								} else {
									note_doc = Json::object();
									noted_none = false;
									old_etag.clear();
								}
								raw.clear();
								have_square = !noted_none && read_cached();
								retry_allowed = entry_square_note_due(note_doc);
								needs_refresh = retry_allowed;
							}
						}
					}
					if (needs_refresh && refresh_lock_held) {
						// Rust lets a run start each due square only within its shared
						// deadline; a slow request must not serially stall every square
						// in a large generation area.
						if (!refresh_deadline)
							continue;
						const auto remaining =
								std::chrono::duration_cast<std::chrono::milliseconds>(
										*refresh_deadline -
										std::chrono::steady_clock::now());
						if (remaining <= std::chrono::milliseconds::zero())
							continue;
						const std::string url = entries_square_home() + "squares/" +
												std::to_string(zoom) + "/" +
												std::to_string(x) + "/" +
												std::to_string(y) + ".json";
						bool request_ok = false;
						bool host_failure = true;
						try {
							auto permit = net::request_permit_within(
									remaining, "building entry square");
							if (!permit)
								continue;
							if (!pace_entry_square_request(cache, *refresh_deadline))
								continue;
							if (std::chrono::steady_clock::now() >= *refresh_deadline)
								continue;
							struct SquareResponse
							{
								CURLcode code = CURLE_FAILED_INIT;
								long status = 0;
								bool same = false;
								HttpBody body;
								std::string etag;
							};
							auto request_square = [&](const std::string &target) {
								SquareResponse response;
								response.body.cap = MAX_ENTRY_SQUARE_BYTES;
								response.body.rate_grace = std::chrono::seconds(10);
								response.body.minimum_bytes_per_second = 512.0 * 1024.0;
								HttpHeaders headers;
								headers.body = &response.body;
								curl_slist *request_headers = nullptr;
								if (!old_etag.empty() && have_square) {
									const auto conditional = "If-None-Match: " + old_etag;
									request_headers = curl_slist_append(
											request_headers, conditional.c_str());
								}
								CURL *curl = curl_easy_init();
								if (!curl) {
									curl_slist_free_all(request_headers);
									return response;
								}
								curl_easy_setopt(curl, CURLOPT_URL, target.c_str());
								curl_easy_setopt(curl, CURLOPT_FOLLOWLOCATION, 0L);
								if (request_headers)
									curl_easy_setopt(
											curl, CURLOPT_HTTPHEADER, request_headers);
								curl_easy_setopt(curl, CURLOPT_CONNECTTIMEOUT,
										ENTRY_SQUARE_REQUEST_TIMEOUT.count());
								curl_easy_setopt(curl, CURLOPT_TIMEOUT,
										ENTRY_SQUARE_REQUEST_TIMEOUT.count());
								curl_easy_setopt(curl, CURLOPT_NOSIGNAL, 1L);
								const auto user_agent = retrieve_data::osm_user_agent();
								curl_easy_setopt(
										curl, CURLOPT_USERAGENT, user_agent.c_str());
								curl_easy_setopt(
										curl, CURLOPT_ACCEPT_ENCODING, "identity");
								curl_easy_setopt(
										curl, CURLOPT_WRITEFUNCTION, append_http_body);
								curl_easy_setopt(curl, CURLOPT_WRITEDATA, &response.body);
								curl_easy_setopt(curl, CURLOPT_HEADERFUNCTION,
										capture_http_headers);
								curl_easy_setopt(curl, CURLOPT_HEADERDATA, &headers);
								response.code = curl_easy_perform(curl);
								char *effective = nullptr;
								curl_easy_getinfo(
										curl, CURLINFO_RESPONSE_CODE, &response.status);
								curl_easy_getinfo(
										curl, CURLINFO_EFFECTIVE_URL, &effective);
								response.same = effective && target == effective;
								response.etag = std::move(headers.etag);
								curl_easy_cleanup(curl);
								curl_slist_free_all(request_headers);
								return response;
							};
							std::string target = tile_mirror::route(url);
							auto response = request_square(target);
							if (response.code != CURLE_OK || response.status < 200 ||
									response.status >= 300) {
								const auto why = net::failure_kind(response.code,
										response.code == CURLE_OK ? response.status : 0);
								const std::optional<long> status =
										response.code == CURLE_OK
												? std::optional<long>(response.status)
												: std::nullopt;
								if (tile_mirror::failed(target, status, why)) {
									target = tile_mirror::route(url);
									response = request_square(target);
								}
							}
							const auto request = response.code;
							const auto status = response.status;
							auto &body = response.body;
							const bool same = response.same;
							HttpHeaders headers;
							headers.body = &body;
							host_failure =
									request != CURLE_OK
											? !body.too_large || body.too_slow
											: !same || (status != 200 && status != 304 &&
															   status != 404);
							headers.etag = std::move(response.etag);
							if (request == CURLE_OK && status == 304 && same &&
									have_square) {
								request_ok = true;
							} else if (request == CURLE_OK && status == 404 && same) {
								std::error_code remove_error;
								std::filesystem::remove(square, remove_error);
								raw.clear();
								have_square = false;
								request_ok = true;
								note_doc["none"] = true;
								note_doc["etag"] = "";
								note_doc["refused"] = "";
							} else if (request == CURLE_OK && !body.too_large &&
									   status == 200 && same &&
									   valid_entries_list(body.bytes) &&
									   timely_entry_square(body.bytes)) {
								const auto as_of = [](const std::vector<char> &bytes) {
									const auto document = Json::parse(
											bytes.begin(), bytes.end(), nullptr, false);
									if (!document.is_object() ||
											!document.contains("as_of") ||
											!document["as_of"].is_string())
										return std::optional<std::uint64_t>{};
									return entry_square_timestamp(
											document["as_of"].get<std::string>());
								};
								const auto incoming_time = as_of(body.bytes);
								const auto cached_time = as_of(raw);
								const bool older = have_square && incoming_time &&
												   cached_time &&
												   *incoming_time < *cached_time;
								if (older) {
									note_doc["refused"] = headers.etag;
								} else if (write_entries_cache(square, body.bytes)) {
									raw = std::move(body.bytes);
									have_square = true;
									request_ok = true;
									note_doc["none"] = false;
									note_doc["etag"] = headers.etag;
									note_doc["refused"] = "";
								}
							}
							if (request_ok && status == 304 && !headers.etag.empty())
								note_doc["etag"] = headers.etag;
						} catch (const std::exception &) {
							// Use a valid cached square if the network is unavailable.
						}
						entry_square_last_finished() = std::chrono::steady_clock::now();
						note_doc["version"] = 1;
						note_doc["failed"] = !request_ok;
						note_doc["tried_at"] =
								std::chrono::duration_cast<std::chrono::seconds>(
										std::chrono::system_clock::now()
												.time_since_epoch())
										.count();
						const auto note_text = note_doc.dump();
						const std::vector<char> note_bytes(
								note_text.begin(), note_text.end());
						write_entries_cache(note, note_bytes);
						stop_refreshing = host_failure;
					}
					// Rust's coordinator (Pins::Start) pins only answers it already
					// knows. Worker pieces (Pins::Piece) also pin an unavailable square
					// as empty, so every piece makes the same omission decision.
					if (pinned_dir && !pinned_square &&
							(noted_none || have_square || pin_unknown_squares)) {
						const auto pinned = pin_entry_square(
								*pinned_dir, zoom, x, y, have_square ? &raw : nullptr);
						if (pinned) {
							have_square = !pinned->none;
							raw = pinned->bytes;
						}
					}
					if (!have_square)
						continue;
					read_any = true;
					bytes_kept += raw.size();
					if (bytes_kept > MAX_ENTRY_AREA_BYTES)
						break;
					const auto square_doc =
							Json::parse(raw.begin(), raw.end(), nullptr, false);
					if (!square_doc.is_object() || !square_doc["entries"].is_array())
						continue;
					if (square_doc["as_of"].is_string() &&
							(square_doc["as_of"].get<std::string>() >
									merged["as_of"].get<std::string>()))
						merged["as_of"] = square_doc["as_of"];
					for (const auto &entry : square_doc["entries"]) {
						if (!entry.is_object() || !entry["id"].is_string())
							continue;
						const auto &level = entry["level"];
						const bool supported_level =
								level.is_number_unsigned()
										? level.get<std::uint64_t>() <= 1
										: level.is_number_integer() &&
												  level.get<std::int64_t>() >= 0 &&
												  level.get<std::int64_t>() <= 1;
						if (!supported_level || !entry["replaces"].is_array() ||
								entry["replaces"].empty() ||
								entry["replaces"].size() > 64)
							continue;
						const auto id = entry["id"].get<std::string>();
						if (id.empty() || id.size() > 64 ||
								!std::all_of(id.begin(), id.end(), [](unsigned char c) {
									return c >= 0x21 && c <= 0x7e;
								}))
							continue;
						std::vector<std::string> keys;
						bool collision = false, malformed = false;
						for (const auto &key : entry["replaces"]) {
							if (!key.is_object() || !key["type"].is_string() ||
									!key["id"].is_number_unsigned() ||
									key["id"].get<std::uint64_t>() == 0) {
								malformed = true;
								break;
							}
							const auto kind = key["type"].get<std::string>();
							if (kind != "way" && kind != "relation") {
								malformed = true;
								break;
							}
							const auto name =
									kind + "/" +
									std::to_string(key["id"].get<std::uint64_t>());
							if (replaced.contains(name))
								collision = true;
							if (std::find(keys.begin(), keys.end(), name) == keys.end())
								keys.push_back(name);
						}
						if (malformed)
							continue;
						const auto anchor = entry.find("anchor");
						if (anchor == entry.end() || !anchor->is_object() ||
								!(*anchor).value("lat", Json{}).is_number() ||
								!(*anchor).value("lon", Json{}).is_number())
							continue;
						const double lat = (*anchor)["lat"].get<double>();
						const double lon = (*anchor)["lon"].get<double>();
						if (!std::isfinite(lat) || !std::isfinite(lon) ||
								std::abs(lat) > 90.0 || std::abs(lon) > 180.0)
							continue;
						if (!entry_has_readable_payload(entry))
							continue;
						if (!ids.insert(id).second || merged["entries"].size() >= 100'000)
							continue;
						if (!collision) {
							replaced.insert(keys.begin(), keys.end());
							merged["entries"].push_back(entry);
						}
					}
				}
				if (bytes_kept > MAX_ENTRY_AREA_BYTES)
					break;
			}
			if (read_any && bytes_kept <= MAX_ENTRY_AREA_BYTES) {
				const auto aggregate = pinned_dir ? pinned : cache / "area-v1.json";
				const auto text = merged.dump();
				const std::vector<char> bytes(text.begin(), text.end());
				if (bytes.size() <= MAX_ENTRY_AREA_BYTES &&
						write_entries_cache(aggregate, bytes))
					return aggregate;
			}
		}
		return empty_area_list();
	}
	const auto path = cache / "list.json";
	const auto note = cache / "list.asked";
	const auto seed_time = entries_list_time(seed_path);
	const auto is_current_enough = [&](const std::filesystem::path &candidate) {
		const auto candidate_time = entries_list_time(candidate);
		return candidate_time && (!seed_time || *candidate_time >= *seed_time);
	};
	std::error_code ec;
	if (std::filesystem::is_regular_file(path, ec) && !ec) {
		const auto modified = std::filesystem::last_write_time(path, ec);
		if (!ec) {
			const auto age = decltype(modified)::clock::now() - modified;
			if (age >= decltype(age)::zero() && age < ENTRIES_FRESH_FOR &&
					is_current_enough(path))
				return path;
		}
	}
	if (!net::offline()) {
		bool retry = true;
		const auto note_time = std::filesystem::last_write_time(note, ec);
		if (!ec) {
			const auto age = decltype(note_time)::clock::now() - note_time;
			retry = age < decltype(age)::zero() || age >= ENTRIES_RETRY_AFTER;
		}
		if (retry) {
			const char *dev = std::getenv("ARNIS_BUILDING_ENTRIES_AT");
			std::string base = dev && *dev ? dev : std::string(ENTRIES_URL);
			std::string url = base;
			if (dev && *dev && !url.ends_with("building_entries.json")) {
				if (!url.ends_with('/'))
					url.push_back('/');
				url += "building_entries.json";
			}
			if (const auto bytes = fetch_entries_list(url)) {
				if (write_entries_cache(path, *bytes) && is_current_enough(path))
					return path;
			}
			std::filesystem::create_directories(cache, ec);
			if (!ec) {
				std::ofstream attempted(note, std::ios::binary | std::ios::trunc);
				attempted << "failed\n";
			}
		}
	}
	if (std::filesystem::is_regular_file(path, ec) && !ec && is_current_enough(path))
		return path;
	return seed_path;
}

struct Outline
{
	std::size_t index{};
	std::string kind;
	std::uint64_t id{};
	std::vector<std::vector<Point>> rings;
	std::vector<std::vector<Point>> holes;
	Point min{std::numeric_limits<double>::max(), std::numeric_limits<double>::max()};
	Point max{
			std::numeric_limits<double>::lowest(), std::numeric_limits<double>::lowest()};
	double area{};

	bool contains(Point p) const
	{
		if (p.first < min.first || p.first > max.first || p.second < min.second ||
				p.second > max.second)
			return false;
		const auto in_ring = [&](const auto &ring) {
			bool inside = false;
			if (ring.size() < 3)
				return false;
			for (std::size_t i = 0, j = ring.size() - 1; i < ring.size(); j = i++) {
				const auto &[xi, zi] = ring[i];
				const auto &[xj, zj] = ring[j];
				if ((zi > p.second) != (zj > p.second) &&
						p.first < (xj - xi) * (p.second - zi) / (zj - zi) + xi)
					inside = !inside;
			}
			return inside;
		};
		return std::any_of(rings.begin(), rings.end(), in_ring) &&
			   std::none_of(holes.begin(), holes.end(), in_ring);
	}
};

std::optional<std::pair<std::string, std::uint64_t>> parse_osm(const Json &value)
{
	if (!value.is_string())
		return std::nullopt;
	const auto text = value.get<std::string>();
	const auto slash = text.find('/');
	if (slash == std::string::npos)
		return std::nullopt;
	auto kind = text.substr(0, slash);
	if (kind == "w")
		kind = "way";
	if (kind == "r")
		kind = "relation";
	if (kind != "way" && kind != "relation")
		return std::nullopt;
	std::uint64_t parsed_id = 0;
	const auto id_text = std::string_view(text).substr(slash + 1);
	const auto [end, error] =
			std::from_chars(id_text.data(), id_text.data() + id_text.size(), parsed_id);
	if (error != std::errc{} || end != id_text.data() + id_text.size())
		return std::nullopt;
	return std::pair{kind, parsed_id};
}

std::optional<double> number(const Json &obj, const char *key)
{
	if (!obj.is_object())
		return std::nullopt;
	const auto it = obj.find(key);
	if (it == obj.end() || !it->is_number())
		return std::nullopt;
	const double value = it->get<double>();
	return std::isfinite(value) ? std::optional<double>(value) : std::nullopt;
}

std::optional<std::string> string(const Json &obj, const char *key)
{
	if (!obj.is_object())
		return std::nullopt;
	const auto it = obj.find(key);
	if (it == obj.end() || !it->is_string())
		return std::nullopt;
	return it->get<std::string>();
}

std::string normalized_word(std::string value)
{
	const auto first = value.find_first_not_of(" \t\r\n");
	if (first == std::string::npos)
		return {};
	const auto last = value.find_last_not_of(" \t\r\n");
	value = value.substr(first, last - first + 1);
	std::transform(value.begin(), value.end(), value.begin(),
			[](unsigned char c) { return static_cast<char>(std::tolower(c)); });
	return value;
}

tags_t &mutable_tags(ProcessedElement &element)
{
	if (element.is_way())
		return element.as_way().tags;
	if (element.is_relation())
		return element.as_relation().tags;
	return std::get<ProcessedNode>(element).tags.mutable_view();
}

Point node_point(const ProcessedNode &node)
{
	return {double(node.x) + 0.5, double(node.z) + 0.5};
}

std::vector<Point> ring_points(const std::vector<ProcessedNode> &nodes)
{
	std::vector<Point> out;
	out.reserve(nodes.size());
	for (const auto &node : nodes)
		out.push_back(node_point(node));
	return out;
}

double ring_area(const std::vector<Point> &ring)
{
	double sum = 0;
	for (std::size_t i = 1; i < ring.size(); ++i)
		sum += ring[i - 1].first * ring[i].second - ring[i].first * ring[i - 1].second;
	return std::abs(sum) * 0.5;
}

std::vector<Outline> collect_outlines(
		const std::vector<ProcessedElement> &elements, WorldEditor &editor, double scale)
{
	std::vector<Outline> out;
	for (std::size_t i = 0; i < elements.size(); ++i) {
		const auto &element = elements[i];
		const auto &tags = element.tags();
		const auto building = tags.find("building");
		if (building == tags.end() || building->second == "no" ||
				tags.contains("building:part"))
			continue;
		Outline outline;
		outline.index = i;
		outline.kind = element.is_way() ? "way" : element.is_relation() ? "relation" : "";
		if (outline.kind.empty())
			continue;
		outline.id = element.id();
		if (element.is_way()) {
			const auto &nodes = element.as_way().nodes;
			if (nodes.size() < 4 || nodes.front().id != nodes.back().id)
				continue;
			outline.rings.push_back(ring_points(nodes));
		} else {
			const auto &relation = element.as_relation();
			for (const auto &member : relation.members)
				if (member.role == ProcessedMemberRole::Outer && member.way &&
						member.way->nodes.size() >= 4)
					outline.rings.push_back(ring_points(member.way->nodes));
				else if (member.role == ProcessedMemberRole::Inner && member.way &&
						 member.way->nodes.size() >= 4)
					outline.holes.push_back(ring_points(member.way->nodes));
		}
		if (outline.rings.empty())
			continue;
		for (const auto &ring : outline.rings) {
			outline.area += ring_area(ring);
			for (const auto &[x, z] : ring) {
				outline.min.first = std::min(outline.min.first, x);
				outline.min.second = std::min(outline.min.second, z);
				outline.max.first = std::max(outline.max.first, x);
				outline.max.second = std::max(outline.max.second, z);
			}
		}
		for (const auto &hole : outline.holes)
			outline.area -= ring_area(hole);
		const double scale_sq = scale * scale;
		outline.area = scale_sq > 0 ? outline.area / scale_sq : outline.area;
		out.push_back(std::move(outline));
	}
	(void)editor;
	return out;
}

std::optional<Point> element_center(const ProcessedElement &element)
{
	if (element.is_node())
		return node_point(std::get<ProcessedNode>(element));
	double x = 0;
	double z = 0;
	std::size_t count = 0;
	const auto add = [&](const ProcessedWay &way) {
		for (const auto &node : way.nodes) {
			const auto point = node_point(node);
			x += point.first;
			z += point.second;
			++count;
		}
	};
	if (element.is_way())
		add(element.as_way());
	else if (element.is_relation()) {
		for (const auto &member : element.as_relation().members)
			if (member.way)
				add(*member.way);
	}
	if (count == 0)
		return std::nullopt;
	return Point{x / count, z / count};
}

void leave_out_parts(const Json &record, std::vector<ProcessedElement> &elements,
		const Outline &outline,
		const std::vector<std::pair<std::string, std::uint64_t>> &replacements)
{
	const auto list = record.find("leave_out");
	if (list == record.end() || !list->is_array())
		return;
	std::unordered_set<std::string> named;
	std::size_t count = 0;
	for (const auto &value : *list) {
		if (count++ == 64)
			break;
		if (auto key = parse_osm(value))
			named.insert(key->first + "/" + std::to_string(key->second));
	}
	if (named.empty())
		return;
	for (std::size_t i = 0; i < elements.size(); ++i) {
		if (i == outline.index || (!elements[i].is_way() && !elements[i].is_relation()))
			continue;
		const auto &tags = elements[i].tags();
		const auto building = tags.find("building");
		const bool part = tags.contains("building:part") ||
						  (building != tags.end() && building->second == "roof");
		if (!part)
			continue;
		const auto kind = elements[i].kind();
		const auto key = kind + "/" + std::to_string(elements[i].id());
		if (!named.contains(key))
			continue;
		const bool replaced =
				std::find(replacements.begin(), replacements.end(),
						std::pair{kind, elements[i].id()}) != replacements.end();
		const auto center = element_center(elements[i]);
		if (replaced || (center && outline.contains(*center)))
			mutable_tags(elements[i]).clear();
	}
}

bool has_walled_part(
		const std::vector<ProcessedElement> &elements, const Outline &outline)
{
	for (const auto &element : elements) {
		if (!element.is_way())
			continue;
		const auto &tags = element.tags();
		const auto part = tags.find("building:part");
		if (!tags.contains("building:walls") || part == tags.end() ||
				part->second == "no")
			continue;
		if (const auto center = element_center(element);
				center && outline.contains(*center))
			return true;
	}
	return false;
}

bool has_street_shop(
		const std::vector<ProcessedElement> &elements, const Outline &outline)
{
	for (const auto &element : elements) {
		const auto &tags = element.tags();
		const auto use = interior_uses::use_from_tags(tags);
		if (!use || !use->is_street_tenant())
			continue;
		if (const auto level = tags.find("level"); level != tags.end()) {
			const auto parsed = interior_uses::parse_level(level->second);
			if (parsed && *parsed != 0)
				continue;
		}
		if (const auto center = element_center(element);
				center && outline.contains(*center))
			return true;
	}
	return false;
}

void copy_building_tags(const tags_t &source, tags_t &destination, const Json &record,
		const std::vector<std::string_view> &written)
{
	const auto ignored = record.find("ignore");
	if (ignored != record.end() && ignored->is_array()) {
		static const std::unordered_set<std::string> allowed{"height", "building:height",
				"building:levels", "roof:levels", "roof:height", "min_height",
				"roof:shape", "roof:orientation", "roof:direction", "building:colour",
				"colour", "building:cladding", "material", "roof:material", "roof:colour",
				"building:material", "building:facade:material", "facade:material",
				"building:walls"};
		for (const auto &key : *ignored)
			if (key.is_string() && allowed.contains(key.get<std::string>()))
				destination.erase(key.get<std::string>());
	}
	for (const auto key : written) {
		if (const auto it = source.find(std::string(key)); it != source.end())
			destination[std::string(key)] = it->second;
	}
}

std::string material_word(std::string word)
{
	word = normalized_word(std::move(word));
	static const std::unordered_map<std::string, std::string> aliases{
			{"stone_ashlar", "stone"}, {"stone_rubble", "stone"}, {"timber", "wood"},
			{"wood_painted", "wood"}, {"timber_frame", "timber_framing"},
			{"metal_panel", "metal"}, {"corrugated", "metal"}, {"glass_curtain", "glass"},
			{"roof_glass", "glass"}, {"tile_cladding", "tiles"}, {"shingle", "wood"},
			{"iron_wrought", "iron"}, {"roof_clay_tile", "roof_tiles"},
			{"roof_slate", "slate"}, {"roof_metal_seam", "metal"},
			{"roof_copper", "copper"}, {"roof_zinc", "zinc"},
			{"roof_bitumen", "tar_paper"}, {"roof_gravel", "gravel"},
			{"roof_thatch", "thatch"}, {"roof_green", "grass"},
			{"roof_shingle", "asphalt_shingle"}, {"roof_concrete_tile", "concrete"},
			{"roof_solar", "solar_panels"}};
	if (const auto it = aliases.find(word); it != aliases.end())
		return it->second;
	return word;
}

bool stage_map_key(std::string_view key)
{
	return key != "building:levels" && key != "roof:shape" && key != "roof:orientation" &&
		   key != "roof:levels" && key != "shop" && key != NO_SHOP &&
		   key != WINDOW_SURROUND && key != BALCONIES;
}

bool known_wall_material(std::string_view material)
{
	static const std::unordered_set<std::string_view> values{"brick", "bricks",
			"redbrick", "stone", "naturalstone", "hard", "limestone", "sandstone",
			"marble", "granite", "slate", "concrete", "reinforcedconcrete", "cementblock",
			"cement", "breezeblock", "concreteblock", "concreteblocks", "block",
			"concretemasonryunit", "plaster", "stucco", "render", "rendering",
			"limerender", "plastered", "wood", "timberframe", "timberframing",
			"timberplanks", "halftimber", "halftimbered", "loghouse", "logs", "bamboo",
			"reed", "thatch", "straw", "metal", "steel", "iron", "aluminium", "aluminum",
			"corrugatedsteel", "corrugatediron", "corrugatedmetal", "tin", "sheetmetal",
			"metalsheet", "metalplates", "copper", "oxidisedcopper", "oxidizedcopper",
			"patina", "verdigris", "glass", "mirror", "solarpanels", "tiles", "tile",
			"rooftiles", "ceramictiles", "ceramic", "terracotta", "mud", "adobe", "earth",
			"clay", "rammedearth", "cob", "loam", "asbestos", "asbestoscement",
			"fibrecement", "fibercement", "vinyl", "siding", "vinylsiding",
			"weatherboard", "weatherboarding", "clapboard", "panel", "panels",
			"panelling", "paneling", "panelhouse", "prefab", "prefabricated", "plastic",
			"light", "mixed", "masonry", "pebbledash"};
	std::string key;
	for (const unsigned char c : material)
		if (std::isalnum(c))
			key.push_back(static_cast<char>(std::tolower(c)));
	return values.contains(key);
}

bool known_roof_material(std::string_view material)
{
	static const std::unordered_set<std::string_view> values{"glass", "glazing",
			"acrylicglass", "mirror", "tile", "tiles", "rooftile", "rooftiles", "ceramic",
			"ceramictiles", "cementtile", "claytile", "claytiles", "terracotta", "slate",
			"slates", "metal", "steel", "aluminium", "aluminum", "corrugatedsteel",
			"corrugatediron", "corrugatedmetal", "corrugatedironsheets", "corrugated",
			"cgi", "tin", "ironsheet", "ironsheets", "sheetmetal", "metalsheet",
			"metalplates", "zinc", "zink", "lead", "copper", "concrete",
			"reinforcedconcrete", "rcc", "concerte", "cement", "concreteslab", "wood",
			"timber", "shingle", "shingles", "woodshingle", "woodshingles", "thatch",
			"straw", "reed", "reeds", "palmleaves", "asphalt", "bitumen", "tar",
			"tarpaper", "rolledasphalt", "rolledroofing", "asphaltshingle",
			"asphaltshingles", "roofingfelt", "stone", "gravel", "grass", "green",
			"vegetation", "greenroof", "sod", "eternit", "asbestos", "fibrecement",
			"fibercement"};
	std::string key;
	for (const unsigned char c : material)
		if (std::isalnum(c))
			key.push_back(static_cast<char>(std::tolower(c)));
	return values.contains(key);
}

bool wall_material_tags_open(const tags_t &tags)
{
	static constexpr std::array<std::string_view, 6> keys{"building:material",
			"building:facade:material", "facade:material", "building:walls",
			"building:cladding", "material"};
	return std::none_of(keys.begin(), keys.end(),
			[&](std::string_view key) { return tags.contains(std::string(key)); });
}

std::optional<std::uint32_t> unsigned_integer(const Json &object, const char *key)
{
	if (!object.is_object())
		return std::nullopt;
	const auto it = object.find(key);
	if (it == object.end() || (!it->is_number_unsigned() && !it->is_number_integer()))
		return std::nullopt;
	std::uint64_t value = 0;
	if (it->is_number_unsigned()) {
		value = it->get<std::uint64_t>();
	} else {
		const auto signed_value = it->get<std::int64_t>();
		if (signed_value < 0)
			return std::nullopt;
		value = static_cast<std::uint64_t>(signed_value);
	}
	if (value > std::numeric_limits<std::uint32_t>::max())
		return std::nullopt;
	return static_cast<std::uint32_t>(value);
}

void put_if_open(tags_t &tags, std::vector<std::string_view> &written,
		std::string_view key, std::string value, bool map_stage, bool all_stages = false,
		bool eave_levels = false)
{
	if ((!all_stages && map_stage != stage_map_key(key) &&
				!(map_stage && eave_levels && key == "building:levels")) ||
			tags.contains(std::string(key)))
		return;
	tags[std::string(key)] = std::move(value);
	written.push_back(key);
}

std::vector<std::string_view> apply_record(const Json &record, tags_t &tags,
		bool map_stage, bool part_walls = false, bool street_shop = false,
		bool all_stages = false)
{
	std::vector<std::string_view> written;
	const bool street_source =
			string(record, "source") == std::optional<std::string>("street");
	static const std::unordered_set<std::string> ignorable{"height", "building:height",
			"building:levels", "roof:levels", "roof:height", "min_height", "roof:shape",
			"roof:orientation", "roof:direction", "building:colour", "colour",
			"building:cladding", "material", "roof:material", "roof:colour",
			"building:material", "building:facade:material", "facade:material",
			"building:walls"};
	if (map_stage || all_stages) {
		if (const auto it = record.find("ignore"); it != record.end() && it->is_array())
			for (const auto &key : *it)
				if (key.is_string() && ignorable.contains(key.get<std::string>()))
					tags.erase(key.get<std::string>());
	}
	const auto open = [&](const char *key) { return !tags.contains(key); };
	const auto eave = number(record, "eave_m");
	const bool has_eave = eave && *eave >= 2.0 && *eave <= 1000.0;
	if (has_eave && open("height") && open("building:height")) {
		double height = *eave;
		const auto roof = record.find("roof");
		const auto mapped_shape = tags.find("roof:shape");
		const auto own_shape =
				roof != record.end() ? string(*roof, "shape") : std::nullopt;
		const auto shape = mapped_shape != tags.end()
								   ? std::optional<std::string>(mapped_shape->second)
								   : own_shape;
		const bool pitched = shape && normalized_word(*shape) != "flat";
		if (pitched) {
			if (const auto roof_height = tags.find("roof:height");
					roof_height != tags.end()) {
				std::string raw = roof_height->second;
				const auto first = raw.find_first_not_of(" \t\r\n");
				const auto last = raw.find_last_not_of(" \t\r\n");
				raw = first == std::string::npos ? std::string{}
												 : raw.substr(first, last - first + 1);
				if (!raw.empty() && raw.back() == 'm')
					raw.pop_back();
				const auto trim = raw.find_first_not_of(" \t\r\n");
				if (trim != std::string::npos)
					raw.erase(0, trim);
				if (const auto parsed = strict_parse::f64(raw);
						parsed && *parsed >= 2.0 && *parsed <= 1000.0)
					height += *parsed;
			}
		}
		put_if_open(tags, written, "height", std::to_string(std::round(height * 10) / 10),
				map_stage, all_stages);
	}
	if (const auto type = string(record, "building");
			type && tags.contains("building") && tags.at("building") == "yes") {
		const auto normalized = normalized_word(*type);
		static const std::unordered_set<std::string> building_types{"apartments", "house",
				"detached", "semidetached_house", "residential", "commercial", "office",
				"industrial", "warehouse", "school", "kindergarten", "college",
				"university", "hospital", "church", "cathedral", "mosque", "synagogue",
				"temple", "chapel", "religious", "hotel", "civic", "public", "government",
				"retail", "supermarket", "kiosk", "shop", "garage", "garages", "carport",
				"shed", "farm", "farm_auxiliary", "barn", "stable", "cowshed", "sty",
				"sheepfold", "greenhouse", "glasshouse", "hangar", "storage_tank",
				"tower", "clock_tower", "transformer_tower", "bungalow", "terrace",
				"manufacture", "factory", "castle", "ruins", "fort", "bunker", "hut",
				"cabin", "villa", "dormitory", "storage"};
		if (building_types.contains(normalized) && (map_stage || all_stages)) {
			tags["building"] = normalized;
			written.push_back("building");
		}
	}
	if (const auto levels = unsigned_integer(record, "levels");
			levels && *levels >= 1 && open("building:levels") &&
			(!map_stage || has_eave || all_stages))
		put_if_open(tags, written, "building:levels", std::to_string(*levels), map_stage,
				all_stages, has_eave);
	const auto roof_it = record.find("roof");
	const Json roof =
			roof_it != record.end() && roof_it->is_object() ? *roof_it : Json::object();
	if (const auto shape = string(roof, "shape"); shape) {
		const auto normalized = normalized_word(*shape);
		static const std::unordered_set<std::string> shapes{"flat", "gabled", "gable",
				"pitched", "saltbox", "double_saltbox", "quadruple_saltbox", "gabled_row",
				"hipped", "hip", "side_hipped", "mansard", "gambrel", "half-hipped",
				"half_hipped", "side_half-hipped", "round", "barrel", "vault", "vaulted",
				"skillion", "shed", "lean_to", "monopitch", "pyramidal", "pyramid",
				"dome", "spherical", "cone", "conical", "circular", "spire", "onion"};
		if ((shapes.contains(normalized) || normalized == "flat") &&
				!(street_source && normalized == "flat") &&
				!tags.contains(survey::roofs::SHAPE_HINT))
			put_if_open(tags, written, "roof:shape", normalized, map_stage, all_stages);
	}
	const auto own_shape = string(roof, "shape");
	const bool street_flat =
			street_source && own_shape && normalized_word(*own_shape) == "flat";
	if (const auto orientation = string(roof, "orientation"); orientation) {
		const auto normalized = normalized_word(*orientation);
		const auto shape = own_shape ? normalized_word(*own_shape) : std::string{};
		const auto mapped_shape = tags.find("roof:shape");
		const bool shape_holds = mapped_shape != tags.end() && !shape.empty() &&
								 normalized_word(mapped_shape->second) == shape;
		if ((normalized == "along" || normalized == "across") && shape_holds &&
				open("roof:orientation") && open("roof:direction") &&
				open(survey::roofs::DIRECTION_HINT))
			put_if_open(
					tags, written, "roof:orientation", normalized, map_stage, all_stages);
	}
	if (const auto levels = unsigned_integer(record, "roof_levels");
			levels && !(street_source && (*levels == 0 || street_flat)))
		put_if_open(tags, written, "roof:levels", std::to_string(*levels), map_stage,
				all_stages);
	const auto wall_it = record.find("wall");
	if (wall_it != record.end() && wall_it->is_object()) {
		if (auto cls = string(*wall_it, "cls"); cls && !part_walls) {
			const auto word = material_word(*cls);
			if (wall_material_tags_open(tags) && known_wall_material(word))
				put_if_open(
						tags, written, "building:material", word, map_stage, all_stages);
		}
		if (auto rgb = string(*wall_it, "rgb");
				rgb && !part_walls && !tags.contains("building:colour") &&
				!tags.contains("building:facade:colour") && !tags.contains("colour") &&
				color_text_to_rgb_tuple(*rgb))
			put_if_open(tags, written, "building:colour", *rgb, map_stage, all_stages);
	}
	const auto roof_material = roof.find("material");
	if (roof_material != roof.end() && roof_material->is_object()) {
		if (auto cls = string(*roof_material, "cls")) {
			const auto word = material_word(*cls);
			if (known_roof_material(word))
				put_if_open(tags, written, "roof:material", word, map_stage, all_stages);
		}
		if (auto rgb = string(*roof_material, "rgb");
				rgb && color_text_to_rgb_tuple(*rgb))
			put_if_open(tags, written, "roof:colour", *rgb, map_stage, all_stages);
	}
	if (const auto shop = record.find("shop");
			shop != record.end() && shop->is_boolean()) {
		const auto building = tags.find("building");
		const auto typed = building == tags.end() ? std::optional<interior_uses::Use>{}
												  : interior_uses::use_from_building_type(
															building->second, tags);
		const bool shop_type =
				typed && (typed->kind == interior_uses::UseKind::Shop ||
								 typed->kind == interior_uses::UseKind::Supermarket);
		const auto amenity = tags.find("amenity");
		const bool tagged_shop =
				(tags.contains("shop") && tags.at("shop") != "no") ||
				(amenity != tags.end() &&
						(amenity->second == "restaurant" || amenity->second == "cafe" ||
								amenity->second == "bar" || amenity->second == "pub" ||
								amenity->second == "fast_food" ||
								amenity->second == "bank" ||
								amenity->second == "pharmacy"));
		if (shop->get<bool>()) {
			if (open("shop") && !interior_uses::use_from_tags(tags) &&
					(!typed || typed->hosts_tenants()))
				put_if_open(tags, written, "shop", "yes", map_stage, all_stages);
		} else if (open("shop") && !tagged_shop && !shop_type && !street_shop) {
			put_if_open(tags, written, NO_SHOP, "yes", map_stage, all_stages);
		}
	}
	auto year = number(record, "year");
	if (!year)
		year = number(record, "decade");
	if (year && *year >= 1000 && *year <= 9999 && open("start_date") &&
			open("construction_date") && open("year_of_construction"))
		put_if_open(tags, written, "start_date",
				number(record, "decade") == year ? std::to_string(int(*year)) + "s"
												 : std::to_string(int(*year)),
				map_stage, all_stages);
	for (const auto &[key, valid] : std::array{
				 std::pair{WINDOW_SURROUND,
						 std::array<std::string_view, 3>{"none", "frames", "shutters"}},
				 std::pair{BALCONIES,
						 std::array<std::string_view, 3>{"none", "some", "all"}}}) {
		if (const auto value = string(record, std::string(key).c_str()); value) {
			const auto normalized = normalized_word(*value);
			if (std::find(valid.begin(), valid.end(), normalized) != valid.end())
				put_if_open(tags, written, key, normalized, map_stage, all_stages);
		}
	}
	return written;
}
} // namespace

std::vector<EntryDrawing> entry_drawings_in(const osm_parser::RawOsmDocument &data,
		const std::filesystem::path &entries_seed, std::optional<double> rotation,
		const geographic::LLBBox *area, const std::filesystem::path *pinned_dir,
		bool pin_unknown_squares)
{
	std::vector<EntryDrawing> result;
	const auto path =
			entries_list_path(entries_seed, area, pinned_dir, pin_unknown_squares);
	std::error_code ec;
	const auto size = std::filesystem::file_size(path, ec);
	if (ec || size == 0 || size > max_entry_manifest_bytes(path))
		return result;
	std::ifstream input(path, std::ios::binary);
	if (!input)
		return result;
	Json root;
	try {
		input >> root;
	} catch (...) {
		return result;
	}
	if (!root.is_object() || root.value("format", 0) != 1 || !root.contains("entries") ||
			!root["entries"].is_array() || root["entries"].size() > 100'000)
		return result;

	std::unordered_set<std::string> present;
	present.reserve(data.ways.size() + data.relations.size());
	for (const auto &way : data.ways)
		present.insert("way/" + std::to_string(way.id));
	for (const auto &relation : data.relations)
		present.insert("relation/" + std::to_string(relation.id));

	constexpr std::array<std::int64_t, 3> max_size{512, 384, 512};
	constexpr std::int64_t max_cellar = 8;
	constexpr double turn_tolerance = 3.0;
	const auto home = entries_manifest_home(path);
	const auto as_i64 = [](const Json &value) -> std::optional<std::int64_t> {
		if (!value.is_number_integer())
			return std::nullopt;
		if (value.is_number_unsigned()) {
			const auto n = value.get<std::uint64_t>();
			if (n > static_cast<std::uint64_t>(std::numeric_limits<std::int64_t>::max()))
				return std::nullopt;
			return static_cast<std::int64_t>(n);
		}
		return value.get<std::int64_t>();
	};
	std::unordered_set<std::string> seen_entries;
	std::unordered_set<std::string> claimed_replacements;
	for (const auto &entry : root["entries"]) {
		if (!entry.is_object() || !entry.contains("level") ||
				!entry["level"].is_number_unsigned() ||
				entry["level"].get<std::uint64_t>() > 1 || !entry.contains("id") ||
				!entry["id"].is_string() || !entry.contains("replaces") ||
				!entry["replaces"].is_array() || entry["replaces"].empty() ||
				entry["replaces"].size() > 64 || !entry.contains("anchor") ||
				!entry["anchor"].is_object() || !entry["anchor"].contains("lat") ||
				!entry["anchor"]["lat"].is_number() || !entry["anchor"].contains("lon") ||
				!entry["anchor"]["lon"].is_number() ||
				!entry_has_readable_payload(entry, home))
			continue;
		const auto entry_id = entry["id"].get<std::string>();
		if (entry_id.empty() || entry_id.size() > 64 ||
				!std::all_of(entry_id.begin(), entry_id.end(),
						[](unsigned char c) { return c >= 0x21 && c <= 0x7e; }) ||
				seen_entries.contains(entry_id))
			continue;
		bool is_present = false;
		bool malformed_replacement = false;
		std::vector<std::string> replacements;
		std::vector<std::pair<std::string, std::uint64_t>> replacement_ids;
		for (const auto &replacement : entry["replaces"]) {
			if (!replacement.is_object() || !replacement.contains("type") ||
					!replacement["type"].is_string() || !replacement.contains("id") ||
					!replacement["id"].is_number_unsigned() ||
					replacement["id"].get<std::uint64_t>() == 0) {
				malformed_replacement = true;
				continue;
			}
			const auto kind = replacement["type"].get<std::string>();
			if (kind != "way" && kind != "relation") {
				malformed_replacement = true;
				continue;
			}
			const auto key =
					kind + "/" + std::to_string(replacement["id"].get<std::uint64_t>());
			if (std::find(replacements.begin(), replacements.end(), key) !=
					replacements.end())
				continue;
			replacements.push_back(key);
			replacement_ids.emplace_back(kind, replacement["id"].get<std::uint64_t>());
			is_present |= present.contains(key);
		}
		if (malformed_replacement || !is_present || replacements.empty() ||
				std::any_of(replacements.begin(), replacements.end(),
						[&](const std::string &key) {
							return claimed_replacements.contains(key);
						}))
			continue;
		const double lat = entry["anchor"]["lat"].get<double>();
		const double lon = entry["anchor"]["lon"].get<double>();
		if (!std::isfinite(lat) || !std::isfinite(lon) || std::abs(lat) > 90.0 ||
				std::abs(lon) > 180.0)
			continue;
		// entry_has_readable_payload validates the complete entry's usable
		// drawing, relief, or values payload. Preserve Rust's first-entry-wins
		// replacement selection even when this particular pass has no drawing.
		if (!seen_entries.insert(entry_id).second)
			continue;
		claimed_replacements.insert(replacements.begin(), replacements.end());
		const auto &drawing = entry["drawing"];
		if (!drawing.contains("level") || !drawing["level"].is_number_unsigned() ||
				drawing["level"].get<std::uint64_t>() > 1 || !drawing.contains("turn") ||
				!drawing["turn"].is_number() || !drawing.contains("sha256") ||
				!drawing["sha256"].is_string() || !drawing.contains("bytes") ||
				!drawing["bytes"].is_number_unsigned() || !drawing.contains("url") ||
				!drawing["url"].is_string() || !drawing.contains("size") ||
				!drawing["size"].is_array() || drawing["size"].size() != 3 ||
				!drawing.contains("origin") || !drawing["origin"].is_array() ||
				drawing["origin"].size() != 3)
			continue;
		const auto sha256 = drawing["sha256"].get<std::string>();
		const bool valid_sha =
				sha256.size() == 64 &&
				std::all_of(sha256.begin(), sha256.end(), [](unsigned char c) {
					return (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f');
				});
		const auto bytes = drawing["bytes"].get<std::uint64_t>();
		if (!valid_sha || bytes == 0 || bytes > 8ULL * 1024 * 1024 ||
				drawing["url"].get<std::string>() != home + "files/" + sha256 + ".schem")
			continue;
		const double turn = drawing["turn"].get<double>();
		if (!std::isfinite(turn) || std::abs(turn) > 360.0)
			continue;
		const bool turns_freely = drawing.value("turns", std::string{}) == "any";
		if (rotation && !turns_freely) {
			const double quarters = std::round((*rotation - turn) / 90.0);
			if (std::abs(*rotation - turn - quarters * 90.0) > turn_tolerance)
				continue;
		}
		std::array<std::int64_t, 3> dimensions{}, origin{};
		bool valid = true;
		for (std::size_t axis = 0; axis < 3; ++axis) {
			const auto &d = drawing["size"][axis];
			const auto &o = drawing["origin"][axis];
			const auto dimension = as_i64(d);
			const auto offset = as_i64(o);
			if (!dimension || !offset) {
				valid = false;
				break;
			}
			dimensions[axis] = *dimension;
			origin[axis] = *offset;
			if (dimensions[axis] < 1 || dimensions[axis] > max_size[axis] ||
					origin[axis] < 0 || origin[axis] >= dimensions[axis]) {
				valid = false;
				break;
			}
		}
		if (!valid || origin[1] > max_cellar)
			continue;
		EntryDrawing model;
		model.id = entry_id;
		const auto listed_name = entry.find("name");
		model.name =
				listed_name != entry.end() && listed_name->is_string()
						? models_3d::catalogue::shown(listed_name->get<std::string>())
						: entry_id;
		if (model.name.empty())
			model.name = entry_id;
		model.credits = entry_credits(entry);
		model.replaces = std::move(replacement_ids);
		model.lat = lat;
		model.lon = lon;
		model.turn = turn;
		model.turns_freely = turns_freely;
		model.levelled = drawing.contains("levelled") &&
						 drawing["levelled"].is_boolean() &&
						 drawing["levelled"].get<bool>();
		if (drawing.contains("blocks") && drawing["blocks"].is_array() &&
				drawing["blocks"].size() <= 1024) {
			for (const auto &block : drawing["blocks"])
				if (block.is_string())
					model.blocks.push_back(block.get<std::string>());
		}
		for (std::size_t axis = 0; axis < 3; ++axis) {
			model.size[axis] = static_cast<std::int32_t>(dimensions[axis]);
			model.origin[axis] = static_cast<std::int32_t>(origin[axis]);
		}
		model.url = drawing["url"].get<std::string>();
		model.sha256 = sha256;
		model.bytes = bytes;
		result.push_back(std::move(model));
	}
	return result;
}

std::vector<EntryDrawing> entry_drawings_in(const std::vector<ProcessedElement> &elements,
		const std::filesystem::path &entries_seed, std::optional<double> rotation,
		const geographic::LLBBox *area, const std::filesystem::path *pinned_dir,
		bool pin_unknown_squares)
{
	// The manifest matcher only needs the OSM identity set. Reuse its strict
	// validation for callers that already own projected/processed elements.
	osm_parser::RawOsmDocument identities;
	for (const auto &element : elements) {
		if (element.is_way()) {
			osm_parser::RawWay way;
			way.id = element.id();
			identities.ways.push_back(std::move(way));
		} else if (element.is_relation()) {
			osm_parser::RawRelation relation;
			relation.id = element.id();
			identities.relations.push_back(std::move(relation));
		}
	}
	return entry_drawings_in(
			identities, entries_seed, rotation, area, pinned_dir, pin_unknown_squares);
}

std::vector<EntryRelief> entry_reliefs_in(const std::vector<ProcessedElement> &elements,
		const std::filesystem::path &entries_seed, const geographic::LLBBox *area,
		const std::filesystem::path *pinned_dir, bool pin_unknown_squares)
{
	std::vector<EntryRelief> result;
	const auto path =
			entries_list_path(entries_seed, area, pinned_dir, pin_unknown_squares);
	std::error_code ec;
	const auto length = std::filesystem::file_size(path, ec);
	if (ec || length == 0 || length > max_entry_manifest_bytes(path))
		return result;
	std::ifstream input(path, std::ios::binary);
	if (!input)
		return result;
	Json root;
	try {
		input >> root;
	} catch (...) {
		return result;
	}
	if (!root.is_object() || root.value("format", 0) != 1 || !root.contains("entries") ||
			!root["entries"].is_array() || root["entries"].size() > 100'000)
		return result;
	std::unordered_set<std::string> present;
	present.reserve(elements.size());
	for (const auto &element : elements)
		if (element.is_way() || element.is_relation())
			present.insert(
					std::string(element.kind()) + "/" + std::to_string(element.id()));
	const auto home = entries_manifest_home(path);
	std::unordered_set<std::string> claimed_entries, claimed_replacements;
	for (const auto &entry : root["entries"]) {
		if (!entry.is_object() || !entry.contains("level") ||
				!entry["level"].is_number_unsigned() ||
				entry["level"].get<unsigned>() > 1 || !entry.contains("id") ||
				!entry["id"].is_string() || !entry.contains("replaces") ||
				!entry["replaces"].is_array() || entry["replaces"].empty() ||
				entry["replaces"].size() > 64 || !entry.contains("anchor") ||
				!entry["anchor"].is_object() || !entry["anchor"].contains("lat") ||
				!entry["anchor"]["lat"].is_number() || !entry["anchor"].contains("lon") ||
				!entry["anchor"]["lon"].is_number() ||
				!entry_has_readable_payload(entry, home))
			continue;
		const auto id = entry["id"].get<std::string>();
		if (id.empty() || id.size() > 64 || claimed_entries.contains(id) ||
				!std::all_of(id.begin(), id.end(),
						[](unsigned char c) { return c >= 0x21 && c <= 0x7e; }))
			continue;
		EntryRelief out;
		out.id = id;
		const auto listed_name = entry.find("name");
		out.name = listed_name != entry.end() && listed_name->is_string()
						   ? models_3d::catalogue::shown(listed_name->get<std::string>())
						   : id;
		if (out.name.empty())
			out.name = id;
		out.credits = entry_credits(entry);
		const double lat = entry["anchor"]["lat"].get<double>();
		const double lon = entry["anchor"]["lon"].get<double>();
		if (!std::isfinite(lat) || !std::isfinite(lon) || std::abs(lat) > 90.0 ||
				std::abs(lon) > 180.0)
			continue;
		out.lat = lat;
		out.lon = lon;
		bool malformed = false, in_area = false;
		std::vector<std::string> replacement_keys;
		for (const auto &replacement : entry["replaces"]) {
			if (!replacement.is_object() || !replacement.contains("type") ||
					!replacement["type"].is_string() || !replacement.contains("id") ||
					!replacement["id"].is_number_unsigned() ||
					replacement["id"].get<std::uint64_t>() == 0) {
				malformed = true;
				break;
			}
			const auto kind = replacement["type"].get<std::string>();
			const auto osm_id = replacement["id"].get<std::uint64_t>();
			if (kind != "way" && kind != "relation") {
				malformed = true;
				break;
			}
			const auto key = kind + "/" + std::to_string(osm_id);
			if (std::find(replacement_keys.begin(), replacement_keys.end(), key) !=
					replacement_keys.end())
				continue;
			replacement_keys.push_back(key);
			out.replaces.emplace_back(kind, osm_id);
			in_area |= present.contains(key);
		}
		if (malformed || !in_area || out.replaces.empty() ||
				std::any_of(replacement_keys.begin(), replacement_keys.end(),
						[&](const std::string &key) {
							return claimed_replacements.contains(key);
						}))
			continue;
		// Match Entries::read: a valid earlier entry owns its replacements
		// even if this pass has no usable relief for it.
		claimed_entries.insert(id);
		claimed_replacements.insert(replacement_keys.begin(), replacement_keys.end());
		// An entry without a relief only claims its replacements above. The read
		// only key access must not be used for a missing key: without assertions
		// it returns an invalid reference.
		const auto relief_found = entry.find("relief");
		if (relief_found == entry.end())
			continue;
		const auto &relief = *relief_found;
		if (!relief.contains("level") || !relief["level"].is_number_unsigned() ||
				relief["level"].get<unsigned>() > 1)
			continue;
		const auto parse_variant =
				[&](const Json &value) -> std::optional<EntryReliefVariant> {
			if (!value.is_object() || !value.contains("sha256") ||
					!value["sha256"].is_string() || !value.contains("bytes") ||
					!value["bytes"].is_number_unsigned() || !value.contains("url") ||
					!value["url"].is_string())
				return std::nullopt;
			EntryReliefVariant variant;
			variant.sha256 = value["sha256"].get<std::string>();
			variant.bytes = value["bytes"].get<std::uint64_t>();
			variant.url = value["url"].get<std::string>();
			if (variant.sha256.size() != 64 || variant.bytes == 0 ||
					variant.bytes > 1024 * 1024 ||
					!std::all_of(variant.sha256.begin(), variant.sha256.end(),
							[](unsigned char c) {
								return (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f');
							}) ||
					variant.url != home + "files/" + variant.sha256 + ".relief")
				return std::nullopt;
			if (value.contains("columns") && !value["columns"].is_null()) {
				if (!value["columns"].is_number_unsigned())
					return std::nullopt;
				const auto columns = value["columns"].get<std::uint64_t>();
				if (columns == 0 || columns > 256)
					return std::nullopt;
				variant.columns = static_cast<std::size_t>(columns);
			}
			return variant;
		};
		if (relief.contains("variants") && !relief["variants"].is_null()) {
			if (!relief["variants"].is_array() || relief["variants"].empty() ||
					relief["variants"].size() > 64)
				continue;
			for (const auto &value : relief["variants"]) {
				auto variant = parse_variant(value);
				if (!variant) {
					malformed = true;
					break;
				}
				out.variants.push_back(std::move(*variant));
			}
		} else if (auto variant = parse_variant(relief)) {
			out.variants.push_back(std::move(*variant));
		} else {
			continue;
		}
		if (malformed)
			continue;
		std::set<std::size_t> widths;
		for (const auto &variant : out.variants)
			if (!variant.columns || !widths.insert(*variant.columns).second)
				if (out.variants.size() > 1) {
					malformed = true;
					break;
				}
		if (malformed)
			continue;
		if (relief.contains("span") && !relief["span"].is_null()) {
			if (!relief["span"].is_array() || relief["span"].size() != 2 ||
					!relief["span"][0].is_number() || !relief["span"][1].is_number())
				continue;
			const double a = relief["span"][0].get<double>();
			const double b = relief["span"][1].get<double>();
			if (!std::isfinite(a) || !std::isfinite(b) || !(a < b) || a < -1.0 ||
					b - a > 1000.0)
				continue;
			out.span = std::pair{a, b};
		}
		if (out.variants.size() > 1 && !out.span)
			continue;
		if (!relief.contains("front") || !relief["front"].is_array() ||
				relief["front"].size() < 2 || relief["front"].size() > 32)
			continue;
		bool front_valid = true;
		for (const auto &point : relief["front"]) {
			if (!point.is_array() || point.size() != 2 || !point[0].is_number() ||
					!point[1].is_number()) {
				front_valid = false;
				break;
			}
			const double point_lat = point[0].get<double>();
			const double point_lon = point[1].get<double>();
			if (!std::isfinite(point_lat) || !std::isfinite(point_lon) ||
					std::abs(point_lat) > 90.0 || std::abs(point_lon) > 180.0) {
				front_valid = false;
				break;
			}
			out.front.emplace_back(point_lat, point_lon);
		}
		if (!front_valid)
			continue;
		constexpr double earth_m = 111320.0;
		const auto distance = [=](const auto &a, const auto &b) {
			const double dy = (a.first - b.first) * earth_m;
			const double dx = (a.second - b.second) * earth_m *
							  std::cos(a.first * 3.14159265358979323846 / 180.0);
			return std::hypot(dx, dy);
		};
		double chain = 0.0;
		for (std::size_t i = 1; i < out.front.size(); ++i) {
			if (out.front[i] == out.front[i - 1])
				front_valid = false;
			chain += distance(out.front[i - 1], out.front[i]);
		}
		if (!front_valid || chain > 1100.0 ||
				std::any_of(out.front.begin(), out.front.end(), [&](const auto &point) {
					return std::abs(point.first) > 85.0 ||
						   distance(point, std::pair{lat, lon}) > 500.0;
				}))
			continue;
		result.push_back(std::move(out));
	}
	return result;
}

double entry_relief_off_grid(Point a, Point b)
{
	const double dx = std::abs(b.first - a.first);
	const double dz = std::abs(b.second - a.second);
	return std::atan2(std::min(dx, dz), std::max(dx, dz)) *
		   (180.0 / 3.14159265358979323846);
}

std::size_t entry_relief_wall_columns(
		const std::vector<Point> &front, std::pair<double, double> span)
{
	if (front.size() < 2 || !std::isfinite(span.first) || !std::isfinite(span.second) ||
			span.first > span.second ||
			std::any_of(front.begin(), front.end(), [](const Point &p) {
				return !std::isfinite(p.first) || !std::isfinite(p.second) ||
					   std::abs(p.first) >= 1e7 || std::abs(p.second) >= 1e7;
			}))
		return 0;
	const Point left = front.front(), right = front.back();
	const double dx = right.first - left.first, dz = right.second - left.second;
	const double length = std::hypot(dx, dz);
	if (length < 1e-6)
		return 0;
	double chain_length = 0.0;
	for (std::size_t i = 1; i < front.size(); ++i)
		chain_length += std::hypot(front[i].first - front[i - 1].first,
				front[i].second - front[i - 1].second);
	if (chain_length > 1100.0)
		return 0;
	const bool along_x = std::abs(dx) >= std::abs(dz);
	const double ex = dx / length, ez = dz / length;
	std::unordered_set<int> columns;
	for (std::size_t i = 0; i + 1 < front.size(); ++i) {
		const Point p = front[i], q = front[i + 1];
		const double pc = along_x ? p.first : p.second;
		const double qc = along_x ? q.first : q.second;
		const double pw = along_x ? p.second : p.first;
		const double qw = along_x ? q.second : q.first;
		const double lo = std::min(pc, qc), hi = std::max(pc, qc);
		if (hi - lo < 1e-6)
			continue;
		const auto first = static_cast<std::int64_t>(std::floor(lo));
		const auto last = static_cast<std::int64_t>(std::ceil(hi));
		for (auto c = first; c < last; ++c) {
			if (!(lo <= static_cast<double>(c) + .5 && static_cast<double>(c) + .5 < hi))
				continue;
			const double w =
					pw + (static_cast<double>(c) + .5 - pc) / (qc - pc) * (qw - pw);
			const double x = along_x ? static_cast<double>(c) + .5 : w;
			const double z = along_x ? w : static_cast<double>(c) + .5;
			const double s = (x - left.first) * ex + (z - left.second) * ez;
			if (span.first - 1e-3 <= s && s <= span.second + 1e-3)
				columns.insert(static_cast<int>(c));
		}
	}
	return columns.size();
}

namespace
{
constexpr std::size_t RELIEF_MAX_SKIP = 9;
constexpr double RELIEF_OPENING_COST = 2.5;
constexpr double RELIEF_MAX_SHIFT_M = 7.0;
constexpr double RELIEF_SNAP_DEG = 3.0;

struct ReliefFacts
{
	std::vector<std::size_t> signature, run_length, run_id;
	std::vector<std::vector<bool>> open;
	std::vector<bool> any_open;
	std::unordered_set<std::uint16_t> backing;
};

std::string_view relief_name(const EntryReliefData &r, std::uint16_t cell)
{
	if (cell == 0 || cell > r.palette.size())
		return "air";
	std::string_view name = r.palette[cell - 1];
	if (name.starts_with("minecraft:"))
		name.remove_prefix(10);
	return name;
}

bool relief_air(const EntryReliefData &r, std::uint16_t cell)
{
	return cell == 0 || relief_name(r, cell) == "air";
}

bool relief_full(const EntryReliefData &r, std::uint16_t cell)
{
	const auto name = relief_name(r, cell);
	if (name == "air")
		return false;
	static constexpr std::string_view words[] = {"glass", "pane", "door", "bars", "fence",
			"stairs", "slab", "_wall", "trapdoor", "lantern", "torch", "button", "rod",
			"chain", "carpet", "sign", "banner", "pot", "flower", "leaves"};
	return std::none_of(std::begin(words), std::end(words),
			[&](auto word) { return name.find(word) != std::string_view::npos; });
}

bool relief_has(std::string_view name, std::string_view word)
{
	return name.find(word) != std::string_view::npos;
}

ReliefFacts relief_facts(const EntryReliefData &r)
{
	ReliefFacts facts;
	facts.signature.resize(r.columns);
	facts.run_length.resize(r.columns);
	facts.run_id.resize(r.columns);
	facts.open.assign(r.columns, std::vector<bool>(r.rows));
	facts.any_open.resize(r.columns);
	std::map<std::vector<std::uint16_t>, std::size_t> signatures;
	for (std::size_t u = 0; u < r.columns; ++u) {
		std::vector<std::uint16_t> key;
		for (std::size_t y = 0; y < r.rows; ++y)
			for (int d = r.d_min; d <= r.d_max; ++d) {
				const auto cell = r.at(u + r.margin, y, d);
				key.push_back(relief_air(r, cell) ? 0 : cell);
			}
		const auto [it, inserted] = signatures.emplace(key, signatures.size());
		(void)inserted;
		facts.signature[u] = it->second;
	}
	for (std::size_t first = 0, id = 0; first < r.columns; ++id) {
		std::size_t last = first;
		while (last + 1 < r.columns &&
				facts.signature[last + 1] == facts.signature[first])
			++last;
		for (std::size_t i = first; i <= last; ++i) {
			facts.run_length[i] = last - first + 1;
			facts.run_id[i] = id;
		}
		first = last + 1;
	}
	for (std::size_t u = 0; u < r.columns; ++u) {
		std::size_t top = 0;
		for (std::size_t y = 0; y < r.rows; ++y)
			if (!relief_air(r, r.at(u + r.margin, y, 0)))
				top = y;
		for (std::size_t y = 0; y < top; ++y) {
			const auto cell = r.at(u + r.margin, y, 0);
			const auto name = relief_name(r, cell);
			facts.open[u][y] = relief_air(r, cell) || relief_has(name, "glass") ||
							   relief_has(name, "pane") || relief_has(name, "door") ||
							   relief_has(name, "bars") || relief_has(name, "fence") ||
							   relief_has(name, "trapdoor");
			facts.any_open[u] = facts.any_open[u] || facts.open[u][y];
		}
	}
	for (std::size_t a = 0; a < r.strip(); ++a)
		for (std::size_t y = 0; y < r.rows; ++y)
			for (int layer = r.d_min + 1; layer <= r.d_max; ++layer) {
				const auto face = r.at(a, y, layer);
				const auto behind = r.at(a, y, layer - 1);
				if (relief_has(relief_name(r, face), "glass") && relief_full(r, behind))
					facts.backing.insert(behind);
			}
	return facts;
}

struct ReliefSegment
{
	std::vector<int> columns;
	std::vector<double> along, line_offset;
	std::vector<int> base;
	std::vector<std::optional<int>> wall;
};

struct ReliefPiece
{
	std::vector<int> columns;
	std::vector<double> along, lateral;
};

int relief_sign(double x)
{
	return x < 0.0 ? -1 : 1;
}

std::optional<ReliefPiece> relief_piece(
		const std::vector<Point> &front, std::size_t i, bool along_x, int direction)
{
	const auto left = front.front(), right = front.back();
	const double total = std::hypot(right.first - left.first, right.second - left.second);
	const auto p = front[i], q = front[i + 1];
	if (total < 1e-6 || std::hypot(q.first - p.first, q.second - p.second) < 1e-6)
		return std::nullopt;
	const double ex = (right.first - left.first) / total;
	const double ez = (right.second - left.second) / total;
	const auto split = [along_x](Point a) {
		return along_x ? a : Point{a.second, a.first};
	};
	const auto [pc, pw] = split(p);
	const auto [qc, qw] = split(q);
	const double lo = std::min(pc, qc), hi = std::max(pc, qc);
	ReliefPiece out;
	for (int c = static_cast<int>(std::floor(lo)); c < static_cast<int>(std::ceil(hi));
			++c)
		if (lo <= c + .5 && c + .5 < hi)
			out.columns.push_back(c);
	if (direction < 0)
		std::reverse(out.columns.begin(), out.columns.end());
	if (out.columns.empty() || std::abs(qc - pc) < 1e-6)
		return out;
	for (int c : out.columns) {
		const double lateral = pw + (c + .5 - pc) / (qc - pc) * (qw - pw);
		const double x = along_x ? c + .5 : lateral;
		const double z = along_x ? lateral : c + .5;
		out.lateral.push_back(lateral);
		out.along.push_back((x - left.first) * ex + (z - left.second) * ez);
	}
	return out;
}

bool relief_in_span(const EntryReliefData &r, double s)
{
	return r.span.first - 1e-3 <= s && s <= r.span.second + 1e-3;
}

std::size_t relief_count_columns(
		const std::vector<ReliefSegment> &segments, const EntryReliefData &r)
{
	std::set<int> columns;
	for (const auto &seg : segments)
		for (std::size_t i = 0; i < seg.columns.size(); ++i)
			if (relief_in_span(r, seg.along[i]))
				columns.insert(seg.columns[i]);
	return columns.size();
}

std::optional<std::vector<std::pair<std::size_t, int>>> relief_lay_segment(
		const EntryReliefData &r, const ReliefFacts &facts, const ReliefSegment &seg,
		const std::vector<std::size_t> &keep, const std::vector<std::size_t> &indices)
{
	const std::size_t big_n = keep.size(), n = indices.size();
	if (big_n == 0 || n == 0)
		return std::nullopt;
	std::vector<int> ground, jog;
	std::vector<double> along;
	for (const auto j : keep) {
		ground.push_back(seg.base[j]);
		along.push_back(seg.along[j]);
	}
	for (const auto u : indices)
		jog.push_back(r.jog[u]);
	if (big_n == 1)
		return std::vector<std::pair<std::size_t, int>>{
				{indices[n / 2], ground[0] + jog[n / 2]}};
	const int slope =
			(ground.back() - ground.front() > 0) - (ground.back() - ground.front() < 0);
	struct State
	{
		std::size_t index;
		int e;
		double cost;
		std::size_t previous;
	};
	std::vector<std::vector<State>> layers(big_n);
	for (int e : {-1, 0, 1})
		layers[0].push_back(
				{0, e, .4 * std::abs(e), std::numeric_limits<std::size_t>::max()});
	auto skip_cost = [&](std::size_t begin, std::size_t end) {
		if (begin == end)
			return 0.0;
		const auto m = end - begin, first = indices[begin];
		bool same_run = true;
		for (std::size_t k = begin; k < end; ++k)
			same_run &= facts.run_id[indices[k]] == facts.run_id[first];
		if (same_run && m < facts.run_length[first]) {
			const auto left = facts.run_length[first] - m;
			if (facts.any_open[first])
				return left >= 2 ? RELIEF_OPENING_COST * m : 8.0;
			return left >= 2 ? .3 * m : .8 * m;
		}
		std::size_t lost = 0;
		for (std::size_t k = begin; k < end; ++k)
			lost += facts.any_open[indices[k]];
		double mismatch = 0.0;
		for (int i = 0; i < 2; ++i) {
			const std::array<std::pair<std::int64_t, std::int64_t>, 2> pairs{
					{{std::int64_t(begin) - 1 - i, std::int64_t(end) - 1 - i},
							{std::int64_t(begin) + i, std::int64_t(end) + i}}};
			for (const auto &[p, q] : pairs) {
				if (p >= 0 && q >= 0 && p < std::int64_t(n) && q < std::int64_t(n))
					mismatch += facts.signature[indices[std::size_t(p)]] !=
								facts.signature[indices[std::size_t(q)]];
				else
					mismatch += .5;
			}
		}
		const double gone = RELIEF_OPENING_COST * lost;
		return mismatch == 0.0 ? 1.0 + .6 * double(m) + gone
							   : 12.0 + double(m) + 2.0 * mismatch + gone;
	};
	auto step_cost = [&](std::size_t ua, std::size_t ub, int dt) {
		if (dt == 0)
			return 0.0;
		std::size_t torn = 0, either = 0;
		for (std::size_t y = 0; y < r.rows; ++y) {
			const bool a = facts.open[ua][y], b = facts.open[ub][y];
			torn += a && b;
			either += a || b;
		}
		return double(torn) + (std::abs(dt) >= 2 ? .6 + .5 * either : 0.0);
	};
	for (std::size_t j = 0; j + 1 < big_n; ++j) {
		const bool last = j + 2 == big_n;
		std::map<std::pair<std::size_t, int>, State> next;
		for (std::size_t si = 0; si < layers[j].size(); ++si) {
			const auto &state = layers[j][si];
			const auto hi =
					last ? n - 1 : std::min(n - 1, state.index + 1 + RELIEF_MAX_SKIP);
			for (std::size_t i2 = state.index; i2 <= hi; ++i2) {
				if (i2 < state.index || (i2 == state.index && n >= big_n))
					continue;
				if (!last && std::abs(r.along_m[indices[i2]] - along[j + 1]) >
									 RELIEF_MAX_SHIFT_M)
					continue;
				double column_cost =
						i2 == state.index
								? (facts.run_length[indices[state.index]] >= 2 ? .5 : 6.0)
								: skip_cost(state.index + 1, i2);
				if (last && i2 - state.index - 1 > RELIEF_MAX_SKIP)
					column_cost += 50.0;
				const double shift = r.along_m[indices[i2]] - along[j + 1];
				column_cost += .06 * shift * shift;
				for (int e2 : {-1, 0, 1}) {
					int dt = (ground[j + 1] + e2) - (ground[j] + state.e);
					if (std::abs(dt) > 2 || (dt * slope < 0 && e2 != state.e) ||
							(slope == 0 && e2 != state.e))
						continue;
					dt += jog[i2] - jog[state.index];
					const double cost = state.cost + column_cost + .4 * std::abs(e2) +
										step_cost(indices[state.index], indices[i2], dt);
					const auto key = std::pair{i2, e2};
					auto found = next.find(key);
					if (found == next.end() || cost < found->second.cost)
						next[key] = {i2, e2, cost, si};
				}
			}
		}
		for (const auto &[key, state] : next) {
			(void)key;
			layers[j + 1].push_back(state);
		}
		if (layers[j + 1].empty())
			return std::nullopt;
	}
	std::size_t best = layers.back().size();
	for (std::size_t i = 0; i < layers.back().size(); ++i)
		if (layers.back()[i].index == n - 1 &&
				(best == layers.back().size() ||
						layers.back()[i].cost < layers.back()[best].cost))
			best = i;
	if (best == layers.back().size())
		return std::nullopt;
	std::vector<std::pair<std::size_t, int>> out(big_n);
	std::size_t state_index = best;
	for (std::size_t j = big_n; j-- > 0;) {
		const auto &state = layers[j][state_index];
		out[j] = {
				indices[state.index], ground[j] + state.e + r.jog[indices[state.index]]};
		state_index = state.previous;
	}
	return out;
}
} // namespace

std::optional<EntryReliefPlan> plan_entry_relief(
		std::shared_ptr<const EntryReliefData> relief, const std::vector<Point> &front,
		const std::vector<std::pair<int, int>> &front_nodes,
		const std::vector<std::pair<int, int>> &ring, std::string *error)
{
	const auto fail = [&](std::string message) -> std::optional<EntryReliefPlan> {
		if (error)
			*error = std::move(message);
		return std::nullopt;
	};
	if (!relief || front.size() < 2 || front.size() != front_nodes.size())
		return fail("its front is not on the building's outline");
	const auto left = front.front(), right = front.back();
	const double ex = right.first - left.first, ez = right.second - left.second;
	const double length = std::hypot(ex, ez);
	if (length < 1.0)
		return fail("its front is not on the building's outline");
	if (std::abs(length - relief->front_m) > .1 * relief->front_m)
		return fail("its front length differs by more than ten percent");
	if (ring.size() < 4 || ring.front() != ring.back())
		return fail("its front is not on the building's outline");
	const std::size_t n = ring.size() - 1;
	std::vector<std::size_t> at;
	for (const auto &point : front_nodes) {
		std::optional<std::pair<int, std::size_t>> closest;
		for (std::size_t i = 0; i < n; ++i) {
			const int gap = std::max(std::abs(ring[i].first - point.first),
					std::abs(ring[i].second - point.second));
			if (gap <= 1 && (!closest || std::pair{gap, i} < *closest))
				closest = std::pair{gap, i};
		}
		if (!closest)
			return fail("its front is not on the building's outline");
		at.push_back(closest->second);
	}
	auto walk = [&](std::size_t step) -> std::optional<std::vector<std::size_t>> {
		std::vector<std::size_t> path{at.front()};
		std::size_t next = 1, index = at.front();
		while (next < at.size()) {
			if (path.size() > n)
				return std::nullopt;
			index = (index + step) % n;
			path.push_back(index);
			while (next < at.size() && at[next] == index)
				++next;
		}
		return path;
	};
	auto path = walk(1);
	auto reverse_path = walk(n - 1);
	if (!path && !reverse_path)
		return fail("its front is not on the building's outline");
	if (path && reverse_path) {
		const auto plen = path->size(), rlen = reverse_path->size();
		if (rlen < plen)
			path = std::move(reverse_path);
	} else if (!path)
		path = std::move(reverse_path);
	const double dx = ex / length, dz = ez / length;
	Point outward{-dz, dx};
	Point centre{};
	for (std::size_t i = 0; i < n; ++i) {
		centre.first += double(ring[i].first) / n;
		centre.second += double(ring[i].second) / n;
	}
	const Point midpoint{
			(left.first + right.first) / 2.0, (left.second + right.second) / 2.0};
	if (outward.first * (centre.first - midpoint.first) +
					outward.second * (centre.second - midpoint.second) >
			0) {
		outward.first = -outward.first;
		outward.second = -outward.second;
	}
	if (-dx * outward.first + dz * outward.second <= 0)
		return fail("its front's ends are not in order");
	EntryReliefPlan result;
	result.relief = std::move(relief);
	result.along_x = std::abs(dx) >= std::abs(dz);
	result.dir = relief_sign(result.along_x ? dx : dz);
	result.out = relief_sign(result.along_x ? outward.second : outward.first);
	result.turns =
			result.along_x ? (result.dir > 0 ? 0u : 2u) : (result.dir > 0 ? 1u : 3u);
	const auto &r = *result.relief;
	auto wall_of = [&](std::pair<int, int> a, std::pair<int, int> b) {
		std::map<int, int> wall;
		for (const auto &[x, unused_y, z] :
				bresenham::bresenham_line(a.first, 0, a.second, b.first, 0, b.second)) {
			(void)unused_y;
			const int c = result.along_x ? x : z, w = result.along_x ? z : x;
			const int t = result.out * w;
			auto [it, inserted] = wall.emplace(c, t);
			if (!inserted)
				it->second = std::max(it->second, t);
		}
		return wall;
	};
	const bool snap = entry_relief_off_grid(left, right) > RELIEF_SNAP_DEG;
	std::vector<ReliefSegment> segments;
	for (std::size_t i = 0; i + 1 < front.size(); ++i) {
		auto piece = relief_piece(front, i, result.along_x, result.dir);
		if (!piece || piece->columns.empty())
			continue;
		const auto wall = wall_of(front_nodes[i], front_nodes[i + 1]);
		std::vector<int> line;
		for (double w : piece->lateral)
			line.push_back(result.out * static_cast<int>(std::floor(w)));
		std::vector<int> offsets;
		for (std::size_t j = 0; j < piece->columns.size(); ++j)
			if (auto it = wall.find(piece->columns[j]); it != wall.end())
				offsets.push_back(line[j] - it->second);
		std::sort(offsets.begin(), offsets.end());
		ReliefSegment seg;
		seg.columns = std::move(piece->columns);
		seg.along = std::move(piece->along);
		seg.line_offset = std::move(piece->lateral);
		for (std::size_t j = 0; j < seg.columns.size(); ++j) {
			auto it = wall.find(seg.columns[j]);
			seg.wall.push_back(
					it == wall.end() ? std::nullopt : std::optional<int>(it->second));
			seg.base.push_back(snap && it != wall.end() && !offsets.empty()
									   ? it->second + offsets[offsets.size() / 2]
									   : line[j]);
		}
		segments.push_back(std::move(seg));
	}
	const auto count = relief_count_columns(segments, r);
	result.wall_columns = count;
	if (count > r.columns)
		return fail("its relief is narrower than its wall");
	const bool exact = count == r.columns;
	std::map<int, std::pair<std::size_t, int>> owner;
	for (std::size_t si = 0; si < segments.size(); ++si)
		for (std::size_t j = 0; j < segments[si].columns.size(); ++j) {
			auto &s = segments[si];
			if (!relief_in_span(r, s.along[j]))
				continue;
			auto it = owner.find(s.columns[j]);
			if (it == owner.end() || s.base[j] > it->second.second)
				owner[s.columns[j]] = {si, s.base[j]};
		}
	std::vector<std::vector<std::size_t>> keeps(segments.size());
	for (std::size_t si = 0; si < segments.size(); ++si)
		for (std::size_t j = 0; j < segments[si].columns.size(); ++j)
			if (auto it = owner.find(segments[si].columns[j]);
					it != owner.end() && it->second.first == si)
				keeps[si].push_back(j);
	std::vector<std::tuple<double, std::size_t, std::size_t>> ordered;
	for (std::size_t si = 0; si < keeps.size(); ++si)
		for (auto j : keeps[si])
			ordered.emplace_back(segments[si].along[j], si, j);
	std::sort(ordered.begin(), ordered.end());
	std::map<std::pair<std::size_t, std::size_t>, std::size_t> rank;
	for (std::size_t i = 0; i < ordered.size(); ++i)
		rank[{std::get<1>(ordered[i]), std::get<2>(ordered[i])}] = i;
	std::vector<std::optional<std::size_t>> shares(r.columns);
	for (std::size_t u = 0; u < r.columns; ++u) {
		if (ordered.empty())
			break;
		auto nearest = std::min_element(
				ordered.begin(), ordered.end(), [&](const auto &a, const auto &b) {
					return std::abs(std::get<0>(a) - r.along_m[u]) <
						   std::abs(std::get<0>(b) - r.along_m[u]);
				});
		shares[u] = std::get<1>(*nearest);
	}
	const auto facts = relief_facts(r);
	std::map<int, std::tuple<double, std::optional<int>, std::size_t>> line_info;
	for (std::size_t si = 0; si < keeps.size(); ++si) {
		const auto &keep = keeps[si];
		if (keep.empty())
			continue;
		std::vector<std::size_t> indices;
		if (exact) {
			for (auto j : keep)
				indices.push_back(rank[{si, j}]);
		} else {
			for (std::size_t u = 0; u < r.columns; ++u)
				if (shares[u] == si)
					indices.push_back(u);
			if (indices.empty()) {
				const double middle = (segments[si].along[keep.front()] +
											  segments[si].along[keep.back()]) /
									  2.0;
				indices.push_back(std::min_element(r.along_m.begin(), r.along_m.end(),
										  [&](double a, double b) {
											  return std::abs(a - middle) <
													 std::abs(b - middle);
										  }) -
								  r.along_m.begin());
			}
		}
		auto laid = relief_lay_segment(r, facts, segments[si], keep, indices);
		if (!laid)
			return fail("no way to fit relief columns to its wall");
		for (std::size_t j = 0; j < keep.size(); ++j) {
			const auto segment_index = keep[j];
			line_info[segments[si].columns[segment_index]] = {
					segments[si].line_offset[segment_index],
					segments[si].wall[segment_index], si};
			result.shown.push_back({segments[si].columns[segment_index], (*laid)[j].first,
					(*laid)[j].second});
		}
	}
	std::sort(
			result.shown.begin(), result.shown.end(), [&](const auto &a, const auto &b) {
				return a.c * result.dir < b.c * result.dir;
			});
	// Adjacent openings can expose the backing on the proud face. When a one-block
	// jog reduces that exposed join without crossing the generated outline, match Rust.
	const auto has_opening = [&](const auto &a, const auto &b) {
		if (std::abs(a.c - b.c) != 1)
			return false;
		for (std::size_t y = 0; y < r.rows; ++y)
			if (facts.open[a.u][y] && facts.open[b.u][y])
				return true;
		return false;
	};
	const auto shows = [&](const auto &a, const auto &b) {
		const auto &p = a.t > b.t ? a : b;
		const auto &q = a.t > b.t ? b : a;
		const int step = p.t - q.t;
		if (step == 0 || std::abs(a.c - b.c) != 1)
			return std::size_t{0};
		const auto ap = p.u + r.margin, aq = q.u + r.margin;
		std::size_t count = 0;
		for (std::size_t y = 0; y < r.rows; ++y) {
			bool exposed = false;
			for (int d = 1; d <= -r.d_min; ++d) {
				const int far_layer = step - d;
				const auto q_cell =
						far_layer > r.d_max ? std::uint16_t{0} : r.at(aq, y, far_layer);
				const auto q_name = relief_name(r, q_cell);
				if (relief_full(r, q_cell) || relief_has(q_name, "glass"))
					break;
				const auto p_cell = r.at(ap, y, -d);
				if (facts.backing.contains(p_cell)) {
					exposed = true;
					break;
				}
				if (relief_full(r, p_cell))
					break;
			}
			count += exposed;
		}
		return count;
	};
	const auto unmoved = result.shown;
	for (std::size_t i = 0; i + 1 < result.shown.size(); ++i) {
		const auto a = unmoved[i], b = unmoved[i + 1];
		const auto piece = [&](const auto &s) -> std::optional<std::size_t> {
			const auto it = line_info.find(s.c);
			return it == line_info.end()
						   ? std::nullopt
						   : std::optional<std::size_t>(std::get<2>(it->second));
		};
		if (std::abs(a.t - b.t) != 2 || piece(a) == piece(b) ||
				b.t - a.t == r.plane[b.u] - r.plane[a.u] || r.jog[a.u] != r.jog[b.u] ||
				!has_opening(a, b) || result.shown[i].t != a.t ||
				result.shown[i + 1].t != b.t)
			continue;
		const std::size_t p = i + std::size_t(a.t < b.t);
		const auto rank = [&](std::size_t k, int d) {
			const auto it = line_info.find(result.shown[k].c);
			const double w = it == line_info.end() ? 0.0 : std::get<0>(it->second);
			const auto wall = it == line_info.end() ? std::optional<int>{}
													: std::get<1>(it->second);
			const int t = result.shown[k].t + d - r.jog[result.shown[k].u];
			return std::pair{
					wall && t > *wall, std::abs(double(result.out * t) + 0.5 - w)};
		};
		const std::pair<std::size_t, int> ways[]{{p, -1}, {2 * i + 1 - p, 1}};
		const auto [k, d] =
				rank(ways[0].first, ways[0].second) <= rank(ways[1].first, ways[1].second)
						? ways[0]
						: ways[1];
		auto moved = result.shown[k];
		moved.t += d;
		const std::size_t other = k == i ? (i == 0 ? result.shown.size() : i - 1) : i + 1;
		const bool splits = other < result.shown.size() &&
							std::abs(result.shown[other].t - moved.t) >= 2 &&
							has_opening(result.shown[other], moved);
		const auto around = [&](const auto &s) {
			std::size_t total = 0;
			if (k > 0)
				total += shows(s, result.shown[k - 1]);
			if (k + 1 < result.shown.size())
				total += shows(s, result.shown[k + 1]);
			return total;
		};
		if (!rank(k, d).first && !splits && around(moved) < around(result.shown[k]))
			result.shown[k] = moved;
	}
	if (result.shown.empty())
		return fail("no column of it lies on its wall");
	std::set<std::size_t> used;
	for (const auto &s : result.shown)
		used.insert(s.u);
	result.shown_columns = used.size();
	result.exact = exact && used.size() == r.columns && result.shown.size() == r.columns;
	for (std::size_t i = 1; i < result.shown.size(); ++i) {
		const int dt = std::abs(result.shown[i].t - result.shown[i - 1].t);
		if (dt) {
			++result.steps;
			result.steps_of_two += dt >= 2;
		}
	}
	// Close the vertical seams at stepped wall sections. Keep this in the
	// geometry plan so every generation tile computes the same authored cells.
	const auto world_cell = [&](int c, int t) {
		const int depth = result.out * t;
		return result.along_x ? std::pair{c, depth} : std::pair{depth, c};
	};
	constexpr int max_step = 8;
	constexpr std::size_t wrap_min = 5;
	for (std::size_t i = 0; i + 1 < result.shown.size(); ++i) {
		const auto a = result.shown[i], b = result.shown[i + 1];
		const int height = std::abs(b.t - a.t);
		const bool drawn = b.t - a.t == r.plane[b.u] - r.plane[a.u];
		if (height == 0 || std::abs(b.c - a.c) != 1 || height > max_step || drawn)
			continue;
		const auto p = a.t > b.t ? a : b;
		const auto q = a.t > b.t ? b : a;
		const auto ap = p.u + r.margin, aq = q.u + r.margin;
		const unsigned side = (q.c - p.c) * result.dir > 0 ? 3u : 1u;
		const auto face = [&](std::size_t y) { return r.at(ap, y, 0); };
		std::vector<bool> walk_through(r.rows);
		bool clear = true;
		std::size_t top = 0;
		for (std::size_t y = 0; y < r.rows; ++y) {
			bool blocked = false, door = false;
			for (int layer = r.d_min; layer <= 0; ++layer) {
				const auto cell = r.at(ap, y, layer);
				const auto name = relief_name(r, cell);
				blocked |= relief_full(r, cell) || relief_has(name, "glass") ||
						   relief_has(name, "pane") || relief_has(name, "bars");
				door |= relief_has(name, "door") && !relief_has(name, "trapdoor");
			}
			clear &= !blocked;
			walk_through[y] = clear || door;
			if (!relief_air(r, face(y)))
				top = y + 1;
		}
		const auto seen = [&](std::size_t y) {
			int count = 0;
			for (int depth = 0; depth <= -r.d_min; ++depth) {
				if (relief_full(r, r.at(aq, y, -depth)))
					break;
				++count;
			}
			return count;
		};
		const auto own_recess = [&](std::size_t y) {
			int count = 0;
			for (int depth = 0; depth <= -r.d_min; ++depth) {
				const auto cell = r.at(ap, y, -depth);
				const auto name = relief_name(r, cell);
				if (relief_air(r, cell) || relief_full(r, cell) ||
						relief_has(name, "glass"))
					break;
				++count;
			}
			return count;
		};
		int deepest = height;
		for (std::size_t y = 0; y < top; ++y)
			deepest = std::max(deepest, height + seen(y) - 1);
		deepest = std::min(deepest, -r.d_min);
		for (int depth = 1; depth <= deepest; ++depth) {
			const auto [x, z] = world_cell(p.c, p.t - depth);
			const auto row_top = depth > 1 ? std::min(top, std::size_t(r.eave)) : top;
			for (std::size_t y = 0; y < row_top; ++y) {
				const auto cell = face(y), other_face = r.at(aq, y, 0);
				const int seen_depth = seen(y);
				const bool open = depth < height || depth - height < seen_depth;
				if ((depth > height && !open) || depth < own_recess(y))
					continue;
				if (relief_full(r, cell)) {
					result.closures.push_back(
							{x, z, static_cast<int>(y), cell, 0, false});
					continue;
				}
				if (walk_through[y])
					continue;
				if (!open && depth < 2)
					continue;
				std::optional<std::uint16_t> setback;
				int setback_depth = 0;
				for (int layer = -1; layer >= r.d_min; --layer) {
					const auto back = r.at(ap, y, layer);
					if (!relief_air(r, back)) {
						setback = back;
						setback_depth = -layer;
						break;
					}
				}
				const bool behind = setback && depth > setback_depth;
				std::optional<std::uint16_t> pane;
				for (const auto candidate : {std::optional<std::uint16_t>(cell),
							 std::optional<std::uint16_t>(other_face), setback})
					if (candidate && relief_has(relief_name(r, *candidate), "glass") &&
							!behind) {
						pane = candidate;
						break;
					}
				result.closures.push_back({x, z, static_cast<int>(y), pane.value_or(0), 0,
						!pane.has_value()});
			}
		}
		// Carry long continuous sills, heads, and trim around the step, but do
		// not wrap the face's full blocks, windows, or doors.
		for (int layer = 0; layer <= r.d_max; ++layer)
			for (std::size_t y = 0; y < r.rows; ++y) {
				const auto cell = r.at(ap, y, layer), other = r.at(aq, y, layer);
				if (relief_air(r, cell) || relief_air(r, other))
					continue;
				std::size_t run = 1;
				for (std::size_t u = ap; u > 0 && !relief_air(r, r.at(u - 1, y, layer));)
					++run, --u;
				for (std::size_t u = ap + 1;
						u < r.strip() && !relief_air(r, r.at(u, y, layer)); ++u)
					++run;
				if (run < wrap_min)
					continue;
				const auto name = relief_name(r, cell);
				if (layer == 0 && (relief_full(r, cell) || relief_has(name, "glass") ||
										  relief_has(name, "door")))
					continue;
				const unsigned extra =
						relief_has(name, "stairs") || relief_has(name, "trapdoor") ? side
																				   : 0u;
				for (int t = q.t + layer + 1; t <= p.t + layer; ++t) {
					const auto [x, z] = world_cell(q.c, t);
					result.closures.push_back(
							{x, z, static_cast<int>(y), cell, extra, false});
				}
			}
	}
	const auto first = result.shown.front(), last = result.shown.back();
	for (std::size_t k = 1; k <= r.margin; ++k) {
		if (first.u == 0)
			result.margins.emplace_back(
					first.c - result.dir * int(k), first.t, r.margin - k);
		if (last.u + 1 == r.columns)
			result.margins.emplace_back(
					last.c + result.dir * int(k), last.t, r.margin + r.columns - 1 + k);
	}
	for (std::size_t i = 0; i + 1 < path->size(); ++i) {
		const auto a = ring[(*path)[i]], b = ring[(*path)[i + 1]];
		for (const auto &[x, unused_y, z] :
				bresenham::bresenham_line(a.first, 0, a.second, b.first, 0, b.second)) {
			(void)unused_y;
			const int c = result.along_x ? x : z;
			if (c >= std::min(first.c, last.c) - int(r.margin) &&
					c <= std::max(first.c, last.c) + int(r.margin))
				result.plain_cells.emplace_back(x, z);
		}
	}
	if (snap)
		for (std::size_t i = 1; i < ring.size(); ++i)
			for (const auto &[x, unused_y, z] :
					bresenham::bresenham_line(ring[i - 1].first, 0, ring[i - 1].second,
							ring[i].first, 0, ring[i].second)) {
				(void)unused_y;
				if (std::find(result.plain_cells.begin(), result.plain_cells.end(),
							std::pair{x, z}) == result.plain_cells.end())
					result.protected_sides.emplace_back(x, z);
			}
	for (const auto &part : r.parts) {
		const int middle = part.u0 + int(part.size[0] / 2);
		auto near = std::min_element(result.shown.begin(), result.shown.end(),
				[&](const auto &a, const auto &b) {
					return std::abs(int(a.u) - middle) < std::abs(int(b.u) - middle);
				});
		result.raised_parts.emplace_back(near->c, near->t);
	}
	return result;
}

std::vector<std::pair<int, int>> EntryReliefPlan::columns() const
{
	std::vector<std::pair<int, int>> result;
	if (!relief)
		return result;
	const auto world_cell = [&](int c, int t) {
		const int depth = out * t;
		return along_x ? std::pair{c, depth} : std::pair{depth, c};
	};
	for (const auto &column : shown)
		for (int d = relief->d_min; d <= relief->d_max; ++d)
			result.push_back(world_cell(column.c, column.t + d));
	for (const auto &[c, t, unused_index] : margins) {
		(void)unused_index;
		for (int d = std::max(1, relief->d_min); d <= relief->d_max; ++d)
			result.push_back(world_cell(c, t + d));
	}
	for (std::size_t i = 0; i < raised_parts.size() && i < relief->parts.size(); ++i) {
		const auto &[c, t] = raised_parts[i];
		const auto &part = relief->parts[i];
		const int middle = part.u0 + int(part.size[0] / 2);
		for (std::size_t iu = 0; iu < part.size[0]; ++iu) {
			const int world_c = c + dir * (part.u0 + int(iu) - middle);
			for (std::size_t depth = 0; depth < part.size[2]; ++depth) {
				bool occupied = false;
				for (std::size_t y = 0; y < part.size[1]; ++y)
					occupied |= part.at(iu, y, depth) != 0;
				if (occupied)
					result.push_back(world_cell(
							world_c, t + part.d_front - int(part.size[2] - 1 - depth)));
			}
		}
	}
	std::sort(result.begin(), result.end());
	result.erase(std::unique(result.begin(), result.end()), result.end());
	return result;
}

std::optional<int> entry_relief_eave(const std::filesystem::path &file)
{
	const auto relief = read_entry_relief(file);
	return relief ? std::optional<int>(relief->eave) : std::nullopt;
}

std::shared_ptr<const EntryReliefData> read_entry_relief(
		const std::filesystem::path &file)
{
	std::ifstream input(file, std::ios::binary);
	if (!input)
		return {};
	std::vector<char> gzip(
			(std::istreambuf_iterator<char>(input)), std::istreambuf_iterator<char>());
	std::size_t eave = 0;
	Json doc;
	if (!valid_entry_relief(gzip, &eave, &doc) ||
			eave > static_cast<std::size_t>(std::numeric_limits<int>::max()))
		return {};
	try {
		auto relief = std::make_shared<EntryReliefData>();
		relief->columns = doc["columns"].get<std::size_t>();
		relief->rows = doc["rows"].get<std::size_t>();
		relief->margin = doc["margin"].get<std::size_t>();
		relief->d_min = doc["layers"][0].get<int>();
		relief->d_max = doc["layers"][1].get<int>();
		relief->eave = static_cast<int>(eave);
		relief->top = doc["top"].get<int>();
		relief->front_m = doc["front_m"].get<double>();
		relief->span = {doc["along_m"][0].get<double>() - 0.5,
				doc["along_m"][relief->columns - 1].get<double>() + 0.5};
		for (const auto &value : doc["along_m"])
			relief->along_m.push_back(value.get<double>());
		for (const auto &value : doc["plane"])
			relief->plane.push_back(value.get<int>());
		for (const auto &value : doc["jog"])
			relief->jog.push_back(value.get<int>());
		for (const auto &value : doc["palette"])
			relief->palette.push_back(value.get<std::string>());
		relief->wall = doc["wall"].get<std::string>();
		relief->flat = doc.value("flat", false);
		if (doc.contains("band") && doc["band"].is_array())
			relief->band = std::pair{doc["band"][0].get<std::string>(),
					static_cast<int>(doc["band"][1].get<unsigned>())};
		const auto volume = relief->strip() * relief->rows * relief->layers();
		relief->cells = expand_entry_relief_runs(doc["cells"], volume);
		if (doc.contains("parts")) {
			for (const auto &value : doc["parts"]) {
				EntryReliefPart part;
				part.u0 = value["u0"].get<int>();
				part.y0 = value["y0"].get<int>();
				part.d_front = value["d_front"].get<int>();
				for (std::size_t i = 0; i < 3; ++i)
					part.size[i] = value["size"][i].get<std::size_t>();
				part.cells = expand_entry_relief_runs(
						value["cells"], part.size[0] * part.size[1] * part.size[2]);
				relief->parts.push_back(std::move(part));
			}
		}
		return relief;
	} catch (...) {
		return {};
	}
}

bool entry_relief_on_ring(const std::vector<std::pair<int, int>> &front,
		const std::vector<std::pair<int, int>> &ring)
{
	if (front.size() < 2 || ring.size() < 4 || ring.front() != ring.back())
		return false;
	const std::size_t n = ring.size() - 1;
	std::vector<std::size_t> at;
	at.reserve(front.size());
	for (const auto &point : front) {
		std::optional<std::pair<int, std::size_t>> closest;
		for (std::size_t i = 0; i < n; ++i) {
			const int gap = std::max(std::abs(ring[i].first - point.first),
					std::abs(ring[i].second - point.second));
			if (gap <= 1 && (!closest || std::pair{gap, i} < *closest))
				closest = std::pair{gap, i};
		}
		if (!closest)
			return false;
		at.push_back(closest->second);
	}
	const auto holds_walk = [&](std::size_t step) {
		std::size_t next = 1, index = at.front(), visited = 0;
		while (next < at.size()) {
			if (++visited > n)
				return false;
			index = (index + step) % n;
			while (next < at.size() && at[next] == index)
				++next;
		}
		return true;
	};
	return holds_walk(1) || holds_walk(n - 1);
}

std::optional<std::filesystem::path> fetch_entry_drawing(
		const EntryDrawing &drawing, std::string *error)
{
	const auto fail = [&](std::string message) -> std::optional<std::filesystem::path> {
		if (error)
			*error = std::move(message);
		return std::nullopt;
	};
	if (drawing.sha256.size() != 64 || drawing.bytes == 0 ||
			drawing.bytes > 8ULL * 1024 * 1024)
		return fail("entry drawing manifest has invalid checksum or size");
	const auto cache = entries_cache_root();
	const auto path = cache / (drawing.sha256 + ".schem");
	const auto matches = [&](const std::vector<char> &bytes) {
		if (bytes.size() != drawing.bytes || bytes.size() < 18 ||
				static_cast<unsigned char>(bytes[0]) != 0x1f ||
				static_cast<unsigned char>(bytes[1]) != 0x8b)
			return false;
		const std::string_view contents(bytes.data(), bytes.size());
		const auto digest = hashing::sha256(contents);
		constexpr char hex[] = "0123456789abcdef";
		std::string actual;
		actual.reserve(digest.size() * 2);
		for (const unsigned char byte : digest) {
			actual.push_back(hex[byte >> 4]);
			actual.push_back(hex[byte & 15]);
		}
		return actual == drawing.sha256;
	};
	std::error_code ec;
	const auto cached_size = std::filesystem::file_size(path, ec);
	if (!ec && cached_size == drawing.bytes) {
		std::ifstream input(path, std::ios::binary);
		std::vector<char> bytes(static_cast<std::size_t>(cached_size));
		input.read(bytes.data(), static_cast<std::streamsize>(bytes.size()));
		if (input && matches(bytes)) {
			if (error)
				error->clear();
			return path;
		}
		std::filesystem::remove(path, ec);
	}
	if (net::offline())
		return fail("entry drawing is not cached and this run is offline");
	auto permit = net::request_permit("building entry drawing");
	CURL *curl = curl_easy_init();
	if (!curl)
		return fail("could not create the entry drawing request");
	HttpBody body;
	body.cap = static_cast<std::size_t>(drawing.bytes);
	const auto target = tile_mirror::route(drawing.url);
	curl_easy_setopt(curl, CURLOPT_URL, target.c_str());
	curl_easy_setopt(curl, CURLOPT_FOLLOWLOCATION, 0L);
	curl_easy_setopt(curl, CURLOPT_CONNECTTIMEOUT, 5L);
	curl_easy_setopt(curl, CURLOPT_TIMEOUT, 60L);
	curl_easy_setopt(curl, CURLOPT_NOSIGNAL, 1L);
	const auto user_agent = retrieve_data::osm_user_agent();
	curl_easy_setopt(curl, CURLOPT_USERAGENT, user_agent.c_str());
	curl_easy_setopt(curl, CURLOPT_ACCEPT_ENCODING, "identity");
	curl_easy_setopt(curl, CURLOPT_WRITEFUNCTION, append_http_body);
	curl_easy_setopt(curl, CURLOPT_WRITEDATA, &body);
	const auto request = curl_easy_perform(curl);
	long status = 0;
	char *effective_url = nullptr;
	curl_easy_getinfo(curl, CURLINFO_RESPONSE_CODE, &status);
	curl_easy_getinfo(curl, CURLINFO_EFFECTIVE_URL, &effective_url);
	const bool same_url = effective_url && target == effective_url;
	curl_easy_cleanup(curl);
	if (request != CURLE_OK || body.too_large || status < 200 || status >= 300 ||
			!same_url)
		return fail("could not fetch the listed entry drawing");
	if (!matches(body.bytes))
		return fail("fetched entry drawing does not match its listed size and SHA-256");
	if (!write_entries_cache(path, body.bytes))
		return fail("could not store the entry drawing in its cache");
	if (error)
		error->clear();
	return path;
}

std::optional<std::filesystem::path> fetch_entry_relief(
		const EntryReliefVariant &variant, std::string *error)
{
	const auto fail = [&](std::string message) -> std::optional<std::filesystem::path> {
		if (error)
			*error = std::move(message);
		return std::nullopt;
	};
	if (variant.sha256.size() != 64 || variant.bytes == 0 || variant.bytes > 1024 * 1024)
		return fail("entry relief manifest has invalid checksum or size");
	const auto cache = entries_cache_root();
	const auto path = cache / (variant.sha256 + ".relief");
	const auto matches = [&](const std::vector<char> &bytes) {
		if (bytes.size() != variant.bytes || bytes.size() < 18 ||
				static_cast<unsigned char>(bytes[0]) != 0x1f ||
				static_cast<unsigned char>(bytes[1]) != 0x8b ||
				!valid_entry_relief(bytes))
			return false;
		const auto digest = hashing::sha256(std::string_view(bytes.data(), bytes.size()));
		constexpr char hex[] = "0123456789abcdef";
		std::string actual;
		actual.reserve(digest.size() * 2);
		for (const unsigned char byte : digest) {
			actual.push_back(hex[byte >> 4]);
			actual.push_back(hex[byte & 15]);
		}
		return actual == variant.sha256;
	};
	std::error_code ec;
	const auto size = std::filesystem::file_size(path, ec);
	if (!ec && size == variant.bytes) {
		std::ifstream input(path, std::ios::binary);
		std::vector<char> bytes(static_cast<std::size_t>(size));
		input.read(bytes.data(), static_cast<std::streamsize>(bytes.size()));
		if (input && matches(bytes)) {
			if (error)
				error->clear();
			return path;
		}
		std::filesystem::remove(path, ec);
	}
	if (net::offline())
		return fail("entry relief is not cached and this run is offline");
	auto permit = net::request_permit("building entry relief");
	CURL *curl = curl_easy_init();
	if (!curl)
		return fail("could not create the entry relief request");
	HttpBody body;
	body.cap = static_cast<std::size_t>(variant.bytes);
	const auto target = tile_mirror::route(variant.url);
	curl_easy_setopt(curl, CURLOPT_URL, target.c_str());
	curl_easy_setopt(curl, CURLOPT_FOLLOWLOCATION, 0L);
	curl_easy_setopt(curl, CURLOPT_CONNECTTIMEOUT, 5L);
	curl_easy_setopt(curl, CURLOPT_TIMEOUT, 60L);
	curl_easy_setopt(curl, CURLOPT_NOSIGNAL, 1L);
	const auto user_agent = retrieve_data::osm_user_agent();
	curl_easy_setopt(curl, CURLOPT_USERAGENT, user_agent.c_str());
	curl_easy_setopt(curl, CURLOPT_ACCEPT_ENCODING, "identity");
	curl_easy_setopt(curl, CURLOPT_WRITEFUNCTION, append_http_body);
	curl_easy_setopt(curl, CURLOPT_WRITEDATA, &body);
	const auto request = curl_easy_perform(curl);
	long status = 0;
	char *effective_url = nullptr;
	curl_easy_getinfo(curl, CURLINFO_RESPONSE_CODE, &status);
	curl_easy_getinfo(curl, CURLINFO_EFFECTIVE_URL, &effective_url);
	const bool same_url = effective_url && target == effective_url;
	curl_easy_cleanup(curl);
	if (request != CURLE_OK || body.too_large || status < 200 || status >= 300 ||
			!same_url || !matches(body.bytes))
		return fail("fetched entry relief does not match its listed file");
	if (!write_entries_cache(path, body.bytes))
		return fail("could not store the entry relief in its cache");
	if (error)
		error->clear();
	return path;
}

struct Run::Record
{
	Json value;
	std::optional<std::pair<std::string, std::uint64_t>> osm;
	std::optional<Point> anchor;
	std::optional<double> area;
	std::optional<std::string> entry;
	std::vector<std::pair<std::string, std::uint64_t>> replacements;
};

Run::Run() = default;
Run::~Run() = default;
Run::Run(Run &&) noexcept = default;
Run &Run::operator=(Run &&) noexcept = default;

std::optional<Run> Run::load(const std::filesystem::path &path)
{
	std::ifstream input(path);
	if (!input) {
		std::cerr << "Warning: building values file " << path
				  << " is unreadable; generating without it\n";
		return std::nullopt;
	}
	Json root;
	try {
		input >> root;
	} catch (const std::exception &e) {
		std::cerr << "Warning: building values file " << path << " not read (" << e.what()
				  << "); generating without them\n";
		return std::nullopt;
	}
	if (!root.is_object() || !root.contains("version") ||
			!root["version"].is_number_integer() ||
			root["version"].get<std::int64_t>() > 1 ||
			root["version"].get<std::int64_t>() < 0) {
		std::cout << "  Building values file " << path
				  << " has an unsupported version; skipped\n";
		return std::nullopt;
	}
	const auto it = root.find("buildings");
	if (it == root.end() || !it->is_array() || it->empty())
		return std::nullopt;
	Run run;
	for (const auto &value : *it) {
		if (!value.is_object())
			continue;
		Record record;
		record.value = value;
		if (const auto osm = value.find("osm"); osm != value.end())
			record.osm = parse_osm(*osm);
		if (const auto anchor = value.find("anchor");
				anchor != value.end() && anchor->is_array() && anchor->size() == 2 &&
				(*anchor)[0].is_number() && (*anchor)[1].is_number()) {
			const double lat = (*anchor)[0].get<double>();
			const double lon = (*anchor)[1].get<double>();
			if (std::isfinite(lat) && std::isfinite(lon) && std::abs(lat) <= 90 &&
					std::abs(lon) <= 180)
				record.anchor = Point{lat, lon};
		}
		record.area = number(value, "area_m2");
		if (record.anchor)
			run.records_.push_back(std::move(record));
	}
	if (run.records_.empty())
		return std::nullopt;
	run.targets_.resize(run.records_.size());
	run.map_keys_.resize(run.records_.size());
	run.matched_in_map_.resize(run.records_.size());
	return run;
}

std::optional<Run> Run::load_for_elements(
		const std::optional<std::filesystem::path> &path,
		const std::filesystem::path &entries_path,
		const std::vector<ProcessedElement> &elements, bool include_entries,
		const geographic::LLBBox *area, const std::filesystem::path *pinned_dir,
		bool pin_unknown_squares)
{
	std::optional<Run> loaded;
	if (path)
		loaded = load(*path);
	Run run = loaded ? std::move(*loaded) : Run{};
	if (!include_entries)
		return run.records_.empty() ? std::nullopt : std::optional<Run>(std::move(run));
	const auto selected_entries =
			entries_list_path(entries_path, area, pinned_dir, pin_unknown_squares);
	const auto manifest_home = entries_manifest_home(selected_entries);
	std::error_code file_error;
	const auto entries_bytes = std::filesystem::file_size(selected_entries, file_error);
	if (file_error || entries_bytes > max_entry_manifest_bytes(selected_entries))
		return run.records_.empty() ? std::nullopt : std::optional<Run>(std::move(run));
	std::ifstream input(selected_entries);
	if (input) {
		Json root;
		try {
			input >> root;
		} catch (const std::exception &e) {
			std::cerr << "Warning: building entries " << selected_entries << " not read ("
					  << e.what() << "); using file values only\n";
		}
		if (root.is_object() && root.value("format", 0) == 1 &&
				root.contains("entries") && root["entries"].is_array()) {
			std::unordered_set<std::string> present;
			present.reserve(elements.size());
			for (const auto &element : elements)
				present.insert(
						std::string(element.kind()) + "/" + std::to_string(element.id()));
			std::unordered_set<std::string> claimed_replacements;
			std::unordered_set<std::string> claimed_entry_ids;
			for (const auto &entry : root["entries"]) {
				if (!entry.is_object() || !entry.contains("level") ||
						!entry["level"].is_number_unsigned() ||
						entry["level"].get<unsigned>() > 1 || !entry.contains("id") ||
						!entry["id"].is_string() || !entry.contains("replaces") ||
						!entry["replaces"].is_array() || entry["replaces"].empty() ||
						entry["replaces"].size() > 64)
					continue;
				std::vector<std::pair<std::string, std::uint64_t>> replacements;
				bool malformed_replacement = false;
				bool entry_present = false;
				const auto entry_id = entry["id"].get<std::string>();
				if (entry_id.empty() || entry_id.size() > 64 ||
						!std::all_of(entry_id.begin(), entry_id.end(),
								[](unsigned char c) { return c >= 0x21 && c <= 0x7e; }) ||
						claimed_entry_ids.contains(entry_id))
					malformed_replacement = true;
				for (const auto &replacement : entry["replaces"]) {
					if (!replacement.is_object() || !replacement.contains("type") ||
							!replacement["type"].is_string() ||
							!replacement.contains("id") ||
							!replacement["id"].is_number_unsigned() ||
							replacement["id"].get<std::uint64_t>() == 0) {
						malformed_replacement = true;
						continue;
					}
					const auto kind = replacement["type"].get<std::string>();
					if (kind != "way" && kind != "relation") {
						malformed_replacement = true;
						continue;
					}
					const auto id = replacement["id"].get<std::uint64_t>();
					if (std::find(replacements.begin(), replacements.end(),
								std::pair{kind, id}) != replacements.end()) {
						continue;
					}
					replacements.emplace_back(kind, id);
					const auto key = kind + "/" + std::to_string(id);
					entry_present |= present.contains(key);
					if (claimed_replacements.contains(key))
						malformed_replacement = true;
				}
				if (malformed_replacement || !entry_present || replacements.empty())
					continue;
				const auto anchor = entry.find("anchor");
				if (anchor == entry.end() || !anchor->is_object() ||
						!anchor->contains("lat") || !(*anchor)["lat"].is_number() ||
						!anchor->contains("lon") || !(*anchor)["lon"].is_number())
					continue;
				const double entry_lat = (*anchor)["lat"].get<double>();
				const double entry_lon = (*anchor)["lon"].get<double>();
				if (!std::isfinite(entry_lat) || !std::isfinite(entry_lon) ||
						std::abs(entry_lat) > 90 || std::abs(entry_lon) > 180)
					continue;
				const auto first_record = run.records_.size();
				if (entry.contains("values") && entry["values"].is_array()) {
					for (const auto &value : entry["values"]) {
						if (!value.is_object())
							continue;
						Json record_value = value;
						if (!record_value.contains("anchor") && anchor != entry.end() &&
								anchor->is_object() && anchor->contains("lat") &&
								anchor->contains("lon"))
							record_value["anchor"] =
									Json::array({(*anchor)["lat"], (*anchor)["lon"]});
						Record record;
						record.value = std::move(record_value);
						if (const auto osm = record.value.find("osm");
								osm != record.value.end())
							record.osm = parse_osm(*osm);
						if (const auto point = record.value.find("anchor");
								point != record.value.end() && point->is_array() &&
								point->size() == 2 && (*point)[0].is_number() &&
								(*point)[1].is_number()) {
							const double lat = (*point)[0].get<double>();
							const double lon = (*point)[1].get<double>();
							if (std::isfinite(lat) && std::isfinite(lon) &&
									std::abs(lat) <= 90 && std::abs(lon) <= 180)
								record.anchor = Point{lat, lon};
						}
						const auto point = record.value.find("anchor");
						const bool numeric_point =
								point != record.value.end() && point->is_array() &&
								point->size() == 2 && (*point)[0].is_number() &&
								(*point)[1].is_number();
						if (!record.anchor && !numeric_point) {
							record.anchor = Point{entry_lat, entry_lon};
							record.value["anchor"] = Json::array({entry_lat, entry_lon});
						}
						record.area = number(record.value, "area_m2");
						// Rust only accepts a value that names one of this entry's
						// replacement elements and has a usable anchor.
						if (!record.osm || !record.anchor)
							continue;
						if (std::find(replacements.begin(), replacements.end(),
									*record.osm) != replacements.end()) {
							record.entry = entry_id;
							record.replacements = replacements;
							run.records_.push_back(std::move(record));
						}
					}
				}
				const bool accepted = run.records_.size() != first_record ||
									  entry_has_readable_payload(entry, manifest_home);
				if (accepted)
					claimed_entry_ids.insert(entry_id);
				if (accepted)
					for (const auto &[kind, id] : replacements)
						claimed_replacements.insert(kind + "/" + std::to_string(id));
			}
		}
	}
	if (run.records_.empty())
		return std::nullopt;
	run.targets_.resize(run.records_.size());
	run.map_keys_.resize(run.records_.size());
	run.matched_in_map_.resize(run.records_.size());
	return run;
}

void Run::apply_map(
		std::vector<ProcessedElement> &elements, WorldEditor &editor, double scale)
{
	if (!editor.mg)
		return;
	scale_ = scale;
	const auto outlines = collect_outlines(elements, editor, scale);
	std::vector<bool> taken(outlines.size());
	std::vector<std::optional<std::pair<std::size_t, bool>>> matched(records_.size());
	const auto area_matches = [](const Record &record, const Outline &outline) {
		return !record.area || *record.area <= 0 ||
			   (outline.area >= *record.area / 2 && outline.area <= *record.area * 2);
	};
	// Explicit side-file records win first: exact ID with an anchor/area check,
	// then the smallest anchored outline. Building-entry records only take their
	// listed element IDs and never fall through to a neighbouring building.
	for (std::size_t r = 0; r < records_.size(); ++r) {
		const auto &record = records_[r];
		if (record.entry || !record.osm || !record.anchor)
			continue;
		const auto [lat, lon] = *record.anchor;
		const auto pos = editor.mg->ll_to_pos({lat, lon});
		const Point anchor{double(pos.X) + 0.5, double(pos.Y) + 0.5};
		for (std::size_t i = 0; i < outlines.size(); ++i) {
			const auto &outline = outlines[i];
			if (!taken[i] && outline.kind == record.osm->first &&
					outline.id == record.osm->second && outline.contains(anchor) &&
					area_matches(record, outline)) {
				taken[i] = true;
				matched[r] = std::pair{i, true};
				break;
			}
		}
	}
	for (std::size_t r = 0; r < records_.size(); ++r) {
		const auto &record = records_[r];
		if (record.entry || matched[r] || !record.anchor)
			continue;
		const auto [lat, lon] = *record.anchor;
		const auto pos = editor.mg->ll_to_pos({lat, lon});
		const Point anchor{double(pos.X) + 0.5, double(pos.Y) + 0.5};
		std::optional<std::size_t> selected;
		for (std::size_t i = 0; i < outlines.size(); ++i) {
			const auto &outline = outlines[i];
			if (!taken[i] && outline.contains(anchor) && area_matches(record, outline) &&
					(!selected || outline.area < outlines[*selected].area))
				selected = i;
		}
		if (selected) {
			taken[*selected] = true;
			matched[r] = std::pair{*selected, false};
		}
	}
	for (std::size_t r = 0; r < records_.size(); ++r) {
		const auto &record = records_[r];
		if (!record.entry || !record.osm)
			continue;
		for (std::size_t i = 0; i < outlines.size(); ++i) {
			const auto &outline = outlines[i];
			if (!taken[i] && outline.kind == record.osm->first &&
					outline.id == record.osm->second) {
				taken[i] = true;
				matched[r] = std::pair{i, true};
				break;
			}
		}
	}
	for (std::size_t r = 0; r < records_.size(); ++r) {
		const auto &record = records_[r];
		if (!matched[r])
			continue;
		const auto [selected, by_id] = *matched[r];
		const auto &outline = outlines[selected];
		matched_in_map_[r] = true;
		targets_[r] = std::pair{outline.kind, outline.id};
		const bool part_walls = has_walled_part(elements, outline);
		auto &tags = mutable_tags(elements[outline.index]);
		map_keys_[r] = apply_record(record.value, tags, true, part_walls);
		if (record.entry)
			tags[std::string(ENTRY)] = *record.entry;
		for (auto &copy : elements) {
			if (&copy == &elements[outline.index] || copy.kind() != outline.kind ||
					copy.id() != outline.id)
				continue;
			copy_building_tags(tags, mutable_tags(copy), record.value, map_keys_[r]);
		}
		leave_out_parts(record.value, elements, outline, record.replacements);
		(void)by_id;
	}
}

void Run::apply_measured(std::vector<ProcessedElement> &elements, WorldEditor &editor)
{
	if (!editor.mg)
		return;
	// Sources merged after the map stage can add tenants. Resolve shop occupancy
	// again against the final measured element set, as the Rust apply pass does.
	const auto outlines = collect_outlines(elements, editor, scale_);
	std::vector<bool> taken(outlines.size());
	for (const auto &target : targets_)
		if (target)
			for (std::size_t i = 0; i < outlines.size(); ++i)
				if (!taken[i] && outlines[i].kind == target->first &&
						outlines[i].id == target->second) {
					taken[i] = true;
					break;
				}
	const auto area_matches = [](const Record &record, const Outline &outline) {
		return !record.area || *record.area <= 0 ||
			   (outline.area >= *record.area / 2 && outline.area <= *record.area * 2);
	};
	// Sources merged after parsing may add an outline that was not available at
	// the map stage. Match only still-open records, with file records taking
	// precedence over the entry list just as in Rust's apply_quietly pass.
	for (std::size_t r = 0; r < records_.size(); ++r) {
		const auto &record = records_[r];
		if (targets_[r] || record.entry || !record.osm || !record.anchor)
			continue;
		const auto [lat, lon] = *record.anchor;
		const auto pos = editor.mg->ll_to_pos({lat, lon});
		const Point anchor{double(pos.X) + 0.5, double(pos.Y) + 0.5};
		for (std::size_t i = 0; i < outlines.size(); ++i) {
			const auto &outline = outlines[i];
			if (!taken[i] && outline.kind == record.osm->first &&
					outline.id == record.osm->second && outline.contains(anchor) &&
					area_matches(record, outline)) {
				taken[i] = true;
				targets_[r] = std::pair{outline.kind, outline.id};
				break;
			}
		}
	}
	for (std::size_t r = 0; r < records_.size(); ++r) {
		const auto &record = records_[r];
		if (targets_[r] || record.entry || !record.anchor)
			continue;
		const auto [lat, lon] = *record.anchor;
		const auto pos = editor.mg->ll_to_pos({lat, lon});
		const Point anchor{double(pos.X) + 0.5, double(pos.Y) + 0.5};
		std::optional<std::size_t> selected;
		for (std::size_t i = 0; i < outlines.size(); ++i) {
			const auto &outline = outlines[i];
			if (!taken[i] && outline.contains(anchor) && area_matches(record, outline) &&
					(!selected || outline.area < outlines[*selected].area))
				selected = i;
		}
		if (selected) {
			taken[*selected] = true;
			targets_[r] = std::pair{outlines[*selected].kind, outlines[*selected].id};
		}
	}
	for (std::size_t r = 0; r < records_.size(); ++r) {
		const auto &record = records_[r];
		if (targets_[r] || !record.entry || !record.osm)
			continue;
		for (std::size_t i = 0; i < outlines.size(); ++i) {
			const auto &outline = outlines[i];
			if (!taken[i] && outline.kind == record.osm->first &&
					outline.id == record.osm->second) {
				taken[i] = true;
				targets_[r] = std::pair{outline.kind, outline.id};
				break;
			}
		}
	}
	for (std::size_t r = 0; r < records_.size(); ++r) {
		if (!targets_[r])
			continue;
		const auto &[kind, id] = *targets_[r];
		bool street_shop = false;
		for (const auto &outline : outlines)
			if (outline.kind == kind && outline.id == id) {
				street_shop = has_street_shop(elements, outline);
				break;
			}
		for (auto &element : elements) {
			if (element.kind() != kind || element.id() != id)
				continue;
			auto &tags = mutable_tags(element);
			const auto written = apply_record(records_[r].value, tags, false, false,
					street_shop, !matched_in_map_[r]);
			if (!written.empty() || !map_keys_[r].empty()) {
				std::string marker;
				for (const auto key : map_keys_[r]) {
					if (!marker.empty())
						marker += ',';
					marker += key;
				}
				for (const auto key : written) {
					if (!marker.empty())
						marker += ',';
					marker += key;
				}
				tags[std::string(MARKER)] = std::move(marker);
			}
			if (records_[r].entry)
				tags[std::string(ENTRY)] = *records_[r].entry;
			break;
		}
	}
}
} // namespace arnis::building_values
