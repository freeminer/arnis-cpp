#include "index.h"

#include "../../../../../../util/hashing.h"
#include <nlohmann/json.hpp>
#include <algorithm>
#include <cmath>
#include <cctype>
#include <limits>
#include <stdexcept>
#include <sstream>

namespace arnis::models_3d::catalogue
{
namespace
{
using json = nlohmann::json;
constexpr std::array<std::string_view, 2> LICENSES = {
		"https://creativecommons.org/publicdomain/zero/1.0/",
		"https://creativecommons.org/licenses/by/4.0/"};
constexpr std::string_view FILES = "https://immersivemap.dev/api/models/files/";
constexpr std::string_view PAGES = "https://immersivemap.dev/models/";

std::string hex(std::string_view bytes)
{
	constexpr char digits[] = "0123456789abcdef";
	std::string out;
	out.reserve(bytes.size() * 2);
	for (unsigned char byte : bytes) {
		out.push_back(digits[byte >> 4]);
		out.push_back(digits[byte & 15]);
	}
	return out;
}

std::string key_for_element(std::string_view kind, std::uint64_t id)
{
	return std::string(kind) + "/" + std::to_string(id);
}

std::optional<std::string> text(const json &value)
{
	if (!value.is_string())
		return std::nullopt;
	return value.get<std::string>();
}

bool finite_bounds(const std::array<double, 6> &bounds)
{
	return std::all_of(bounds.begin(), bounds.end(),
			[](double value) { return std::isfinite(value); });
}

} // namespace

std::optional<Record> Record::from_api(std::string_view raw)
{
	const auto model = json::parse(raw, nullptr, false);
	if (!model.is_object() || !model["osm"].is_array())
		return std::nullopt;
	const auto &file = model["files"]["high"];
	auto title = text(model.value("nameEn", json{}));
	if (!title)
		title = text(model.value("name", json{}));
	const auto id = text(model.value("id", json{}));
	const auto license = text(model.value("license", json{}));
	const auto license_url = text(model.value("licenseUrl", json{}));
	const auto credit = text(model.value("credit", json{}));
	const auto page = text(model.value("page", json{}));
	const auto lat = model.value("lat", std::numeric_limits<double>::quiet_NaN());
	const auto lon = model.value("lon", std::numeric_limits<double>::quiet_NaN());
	if (!id || !title || !license || !license_url || !credit || !page ||
			!std::isfinite(lat) || !std::isfinite(lon))
		return std::nullopt;
	Record out;
	out.id = *id;
	out.title = *title;
	out.lat = std::round(lat * 1e8) / 1e8;
	out.lon = std::round(lon * 1e8) / 1e8;
	out.license = *license;
	out.license_url = *license_url;
	out.credit = *credit;
	out.page = *page;
	out.url = text(file.value("url", json{})).value_or("");
	out.sha256 = text(file.value("sha256", json{})).value_or("");
	out.bytes = file.value("bytes", std::uint64_t(0));
	out.updated = text(model.value("updated", json{})).value_or("");
	for (const auto &item : model["osm"]) {
		if (!item.is_object() || !item.contains("id") ||
				!item["id"].is_number_integer() || item["id"].get<std::int64_t>() < 0)
			return std::nullopt;
		const auto kind = text(item.value("type", json{}));
		if (!kind)
			return std::nullopt;
		out.replaced.emplace_back(*kind, item["id"].get<std::uint64_t>());
	}
	return out;
}

std::optional<std::string> Record::fault() const
{
	const bool valid_hash =
			sha256.size() == 64 &&
			std::all_of(sha256.begin(), sha256.end(), [](unsigned char c) {
				return std::isdigit(c) || (c >= 'a' && c <= 'f');
			});
	if (std::find(LICENSES.begin(), LICENSES.end(), license_url) == LICENSES.end())
		return "its licence is neither CC0 1.0 nor CC BY 4.0";
	if (!valid_hash)
		return "its checksum is malformed";
	if (bytes == 0)
		return "it has no size";
	if (bytes > MAX_BYTES)
		return "its file is too large";
	if (url != std::string(FILES) + sha256 + ".glb" ||
			page.compare(0, PAGES.size(), PAGES) != 0)
		return "its file is not at the catalogue's address";
	if (!(std::abs(lat) <= 90.0 && std::abs(lon) <= 180.0))
		return "it has no place";
	if (std::any_of(replaced.begin(), replaced.end(), [](const auto &element) {
			return static_kind(element.first) == nullptr;
		}))
		return "it lists an element of no known kind";
	if (replaced.size() > 64)
		return "it lists more elements than a building has";
	return std::nullopt;
}

std::string Record::verdict_key() const
{
	std::vector<std::string> keys;
	keys.reserve(replaced.size() + 1);
	for (const auto &[kind, id] : replaced)
		keys.push_back(kind + "/" + std::to_string(id));
	std::sort(keys.begin(), keys.end());
	std::ostringstream place;
	place.setf(std::ios::fixed);
	place.precision(6);
	place << lat << ',' << lon;
	keys.push_back(place.str());
	std::string joined;
	for (const auto &key : keys) {
		if (!joined.empty())
			joined.push_back(',');
		joined += key;
	}
	const auto digest = hashing::sha256(joined);
	return sha256 + "." + hex(std::string_view(digest).substr(0, 8));
}

std::optional<std::string> Facts::fault() const
{
	if (!finite_bounds(bounds))
		return "its bounds are not a model's";
	const std::array<double, 4> spans = {bounds[3] - bounds[0], bounds[4] - bounds[1],
			bounds[5] - std::min(bounds[2], 0.0), bounds[5] - bounds[2]};
	if (std::any_of(spans.begin(), spans.end(),
				[](double span) { return !(span >= 0.0 && span <= 1024.0); }))
		return "its bounds are not a model's";
	std::size_t corners = 0;
	if (outline.size() > 32)
		return "its outline has too many corners";
	for (const auto &ring : outline) {
		corners += ring.size();
		for (const auto &point : ring) {
			if (!std::isfinite(point[0]) || !std::isfinite(point[1]) ||
					point[0] < bounds[0] - 16 || point[0] > bounds[3] + 16 ||
					point[1] < bounds[1] - 16 || point[1] > bounds[4] + 16)
				return "its outline lies outside the model";
		}
	}
	if (corners > 2000)
		return "its outline has too many corners";
	return std::nullopt;
}

Entry Entry::make(const Record &record, const Facts &facts)
{
	Entry out;
	out.id = record.id;
	out.title = record.title;
	out.lat = record.lat;
	out.lon = record.lon;
	out.replaced = record.replaced;
	out.bounds = facts.bounds;
	out.outline = facts.outline;
	out.license_url = record.license_url;
	out.credit = record.credit;
	out.page = record.page;
	out.url = record.url;
	out.sha256 = record.sha256;
	out.bytes = record.bytes;
	out.kind = facts.kind;
	return out;
}

bool Entry::asks_credit() const
{
	return license_url != LICENSES[0];
}

const char *static_kind(std::string_view kind)
{
	if (kind == "node")
		return "node";
	if (kind == "way")
		return "way";
	if (kind == "relation")
		return "relation";
	return nullptr;
}

std::string shown(std::string_view text, std::size_t max_chars)
{
	std::string out;
	out.reserve(std::min(text.size(), max_chars));
	std::size_t chars = 0;
	for (std::size_t i = 0; i < text.size();) {
		const auto first = static_cast<unsigned char>(text[i]);
		std::size_t length = first < 0x80			  ? 1
							 : (first & 0xe0) == 0xc0 ? 2
							 : (first & 0xf0) == 0xe0 ? 3
							 : (first & 0xf8) == 0xf0 ? 4
													  : 1;
		if (i + length > text.size())
			length = 1;
		std::uint32_t codepoint = first & (length == 1			? 0x7f
												  : length == 2 ? 0x1f
												  : length == 3 ? 0x0f
																: 0x07);
		bool valid_utf8 = true;
		for (std::size_t j = 1; j < length; ++j) {
			const auto byte = static_cast<unsigned char>(text[i + j]);
			if ((byte & 0xc0) != 0x80) {
				valid_utf8 = false;
				break;
			}
			codepoint = (codepoint << 6) | (byte & 0x3f);
		}
		if (!valid_utf8)
			length = 1, codepoint = first;
		const bool directional_mark = codepoint == 0x200e || codepoint == 0x200f ||
									  (codepoint >= 0x202a && codepoint <= 0x202e) ||
									  (codepoint >= 0x2066 && codepoint <= 0x2069);
		const bool control = codepoint < 0x20 || (codepoint >= 0x7f && codepoint <= 0x9f);
		if (directional_mark || control) {
			if (codepoint == '\n' && chars < max_chars) {
				out.push_back(' ');
				++chars;
			}
			i += length;
			continue;
		}
		if (chars == max_chars) {
			out += "…";
			break;
		}
		out.append(text.substr(i, length));
		++chars;
		i += length;
	}
	return out;
}

std::string shown_credit(std::string_view text)
{
	return shown(text, 300);
}

const char *license_name(std::string_view url)
{
	if (url == LICENSES[0])
		return "CC0 1.0";
	if (url == LICENSES[1])
		return "CC BY 4.0";
	return "unknown licence";
}

JudgedList JudgedList::parse(std::string_view raw)
{
	JudgedList out;
	const auto doc = json::parse(raw, nullptr, false);
	if (!doc.is_object()) {
		out.notes.emplace_back("it is not a list");
		return out;
	}
	if (!doc.contains("version") || !doc["version"].is_number_unsigned() ||
			doc["version"].get<std::uint64_t>() != 3) {
		out.notes.emplace_back("it is not catalogue list version 3");
		return out;
	}
	if (doc.contains("as_of") && doc["as_of"].is_string())
		out.as_of = doc["as_of"].get<std::string>();
	if (doc.contains("rules") && doc["rules"].is_number_unsigned())
		out.rules = doc["rules"].get<std::uint64_t>();
	if (doc.contains("models") && doc["models"].is_array()) {
		for (const auto &item : doc["models"]) {
			try {
				Record record;
				item.at("id").get_to(record.id);
				item.at("title").get_to(record.title);
				item.at("lat").get_to(record.lat);
				item.at("lon").get_to(record.lon);
				item.at("replaced").get_to(record.replaced);
				item.at("license").get_to(record.license);
				item.at("license_url").get_to(record.license_url);
				item.at("credit").get_to(record.credit);
				item.at("page").get_to(record.page);
				item.at("url").get_to(record.url);
				item.at("sha256").get_to(record.sha256);
				item.at("bytes").get_to(record.bytes);
				if (item.contains("updated"))
					item.at("updated").get_to(record.updated);
				Facts facts;
				item.at("bounds").get_to(facts.bounds);
				if (item.contains("outline"))
					item.at("outline").get_to(facts.outline);
				if (item.contains("kind") && item["kind"].is_string()) {
					const auto kind = item["kind"].get<std::string>();
					if (kind == "monument")
						facts.kind = Kind::Monument;
					else if (kind == "worship")
						facts.kind = Kind::Worship;
					else if (kind == "tower")
						facts.kind = Kind::Tower;
					else if (kind != "building")
						throw std::invalid_argument("unknown model kind");
				}
				if (const auto why = record.fault())
					throw std::invalid_argument(*why);
				if (const auto why = facts.fault())
					throw std::invalid_argument(*why);
				out.models.push_back({std::move(record), std::move(facts)});
			} catch (const std::exception &e) {
				const std::string id =
						item.is_object() && item.contains("id") && item["id"].is_string()
								? item["id"].get<std::string>()
								: "an entry";
				out.notes.push_back(shown(id) + ": " + e.what());
			}
		}
	}
	if (doc.contains("refused") && doc["refused"].is_object()) {
		for (auto it = doc["refused"].begin(); it != doc["refused"].end(); ++it)
			out.refused[it.key()] = it.value().is_string() ? it.value().get<std::string>()
														   : std::string{};
	}
	return out;
}

std::vector<Entry> JudgedList::entries() const
{
	std::vector<Entry> out;
	out.reserve(models.size());
	for (const auto &model : models)
		out.push_back(Entry::make(model.record, model.facts));
	std::sort(out.begin(), out.end(),
			[](const Entry &a, const Entry &b) { return a.id < b.id; });
	return out;
}

Index::Index(std::vector<Entry> entries) : models(std::move(entries))
{
	for (std::size_t i = 0; i < models.size(); ++i)
		for (const auto &[kind, id] : models[i].replaced)
			if (static_kind(kind))
				by_element_[key_for_element(kind, id)].push_back(i);
}

std::optional<Index> Index::parse(std::string_view raw, std::string *error)
{
	const auto doc = json::parse(raw, nullptr, false);
	if (!doc.is_object() || !doc["models"].is_array()) {
		if (error)
			*error = "catalogue list has no models array";
		return std::nullopt;
	}
	std::vector<Entry> entries;
	for (const auto &item : doc["models"]) {
		try {
			Entry entry;
			item.at("id").get_to(entry.id);
			item.at("title").get_to(entry.title);
			item.at("lat").get_to(entry.lat);
			item.at("lon").get_to(entry.lon);
			item.at("replaced").get_to(entry.replaced);
			item.at("bounds").get_to(entry.bounds);
			item.at("license_url").get_to(entry.license_url);
			item.at("credit").get_to(entry.credit);
			item.at("page").get_to(entry.page);
			item.at("url").get_to(entry.url);
			item.at("sha256").get_to(entry.sha256);
			item.at("bytes").get_to(entry.bytes);
			if (item.contains("outline"))
				item.at("outline").get_to(entry.outline);
			if (item.contains("kind")) {
				const auto kind = item.at("kind").get<std::string>();
				if (kind == "building")
					entry.kind = Kind::Building;
				else if (kind == "monument")
					entry.kind = Kind::Monument;
				else if (kind == "worship")
					entry.kind = Kind::Worship;
				else if (kind == "tower")
					entry.kind = Kind::Tower;
				else
					throw std::invalid_argument("invalid catalogue model kind");
			}
			entries.push_back(std::move(entry));
		} catch (const std::exception &e) {
			if (error)
				*error = e.what();
		}
	}

	return Index(std::move(entries));
}

Index Index::of(const JudgedList &list)
{
	return Index(list.entries());
}

const std::vector<std::size_t> &Index::models_for(
		std::string_view kind, std::uint64_t id) const
{
	static const std::vector<std::size_t> empty;
	if (!static_kind(kind))
		return empty;
	const auto found = by_element_.find(key_for_element(kind, id));
	return found == by_element_.end() ? empty : found->second;
}
} // namespace arnis::models_3d::catalogue
