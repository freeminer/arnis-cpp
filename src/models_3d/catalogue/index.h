#pragma once

#include <array>
#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <string_view>
#include <unordered_map>
#include <utility>
#include <vector>

namespace arnis::models_3d::catalogue
{
inline constexpr std::uint64_t MAX_BYTES = 32ULL * 1024 * 1024;
enum class Kind : std::uint8_t
{
	Building,
	Monument,
	Worship,
	Tower
};

struct Record
{
	std::string id, title;
	double lat = 0.0, lon = 0.0;
	std::vector<std::pair<std::string, std::uint64_t>> replaced;
	std::string license, license_url, credit, page, url, sha256, updated;
	std::uint64_t bytes = 0;
	static std::optional<Record> from_api(std::string_view json);
	std::optional<std::string> fault() const;
	std::string verdict_key() const;
};

struct Facts
{
	std::array<double, 6> bounds{};
	std::vector<std::vector<std::array<double, 2>>> outline;
	Kind kind = Kind::Building;
	std::optional<std::string> fault() const;
};

struct Entry
{
	std::string id, title;
	double lat = 0.0, lon = 0.0;
	std::vector<std::pair<std::string, std::uint64_t>> replaced;
	std::array<double, 6> bounds{};
	std::vector<std::vector<std::array<double, 2>>> outline;
	std::string license_url, credit, page, url, sha256;
	std::uint64_t bytes = 0;
	Kind kind = Kind::Building;
	static Entry make(const Record &, const Facts &);
	bool asks_credit() const;
};

struct JudgedModel
{
	Record record;
	Facts facts;
};

struct JudgedList
{
	std::string as_of;
	std::uint64_t rules = 0;
	std::vector<JudgedModel> models;
	std::map<std::string, std::string> refused;
	std::vector<std::string> notes;
	static JudgedList parse(std::string_view json);
	std::vector<Entry> entries() const;
};

const char *static_kind(std::string_view kind);
std::string shown(std::string_view text, std::size_t max_chars = 120);
std::string shown_credit(std::string_view text);
const char *license_name(std::string_view url);

class Index
{
	std::unordered_map<std::string, std::vector<std::size_t>> by_element_;

public:
	std::vector<Entry> models;
	Index() = default;
	explicit Index(std::vector<Entry> entries);
	static std::optional<Index> parse(
			std::string_view json, std::string *error = nullptr);
	static Index of(const JudgedList &list);
	const std::vector<std::size_t> &models_for(
			std::string_view kind, std::uint64_t id) const;
};
} // namespace arnis::models_3d::catalogue
