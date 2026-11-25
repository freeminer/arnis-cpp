#include "prescan.h"
#include "../../landmarks.h"
#include "../../../../arnis_adapter.h"
#include "../palette.h"
#include "../../colors.h"
#include "../../block_definitions.h"
#include "../../rust_numeric.h"
#include "../../strict_parse.h"
#include "../../unicode_text.h"
#include "../../tile.h"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <utility>
namespace arnis::models_3d::wikidata
{
namespace
{
std::string tag(const ProcessedElement &e, const char *n)
{
	auto i = e.tags().find(n);
	return i == e.tags().end() ? std::string{} : i->second;
}
std::string trim(std::string value)
{
	const auto [begin, end] = unicode_text::trim_whitespace(value);
	return value.substr(begin, end - begin);
}
bool has(const std::vector<std::pair<std::string, std::uint64_t>> &v,
		const std::pair<std::string, std::uint64_t> &k)
{
	return std::find(v.begin(), v.end(), k) != v.end();
}
std::vector<std::pair<int, int>> points(const ProcessedElement &e)
{
	std::vector<std::pair<int, int>> o;
	if (e.is_node())
		o.push_back({e.as_node().x, e.as_node().z});
	else if (e.is_way())
		for (auto &n : e.as_way().nodes)
			o.push_back({n.x, n.z});
	else
		for (auto &m : e.as_relation().members)
			for (auto &n : m.way->nodes)
				o.push_back({n.x, n.z});
	return o;
}
bool direction(const std::string &s, double &o)
{
	const auto value = trim(s);
	if (value.empty())
		return false;
	if (const auto degrees = strict_parse::f64(value);
			degrees && std::isfinite(*degrees)) {
		o = std::fmod(std::fmod(*degrees, 360.0) + 360.0, 360.0);
		return true;
	}
	static const std::pair<const char *, double> v[] = {{"N", 0}, {"NORTH", 0},
			{"NE", 45}, {"E", 90}, {"EAST", 90}, {"SE", 135}, {"S", 180}, {"SOUTH", 180},
			{"SW", 225}, {"W", 270}, {"WEST", 270}, {"NW", 315}, {"NNE", 22.5},
			{"ENE", 67.5}, {"ESE", 112.5}, {"SSE", 157.5}, {"SSW", 202.5}, {"WSW", 247.5},
			{"WNW", 292.5}, {"NNW", 337.5}};
	std::string u = value;
	std::transform(u.begin(), u.end(), u.begin(), [](unsigned char c) {
		return static_cast<char>(c >= 'a' && c <= 'z' ? c - ('a' - 'A') : c);
	});
	for (auto [n, d] : v)
		if (u == n) {
			o = d;
			return true;
		}
	return false;
}
std::optional<double> meters(std::string s)
{
	const auto [begin, end] = unicode_text::trim_whitespace(s);
	std::string_view value(s.data() + begin, end - begin);
	const auto positive = [](std::optional<double> parsed) -> std::optional<double> {
		return parsed && std::isfinite(*parsed) && *parsed > 0.0 ? parsed : std::nullopt;
	};
	if (auto parsed = positive(strict_parse::f64(value)))
		return parsed;
	while (!value.empty() && (value.back() == 'm' || value.back() == 'M'))
		value.remove_suffix(1);
	const auto [number_begin, number_end] = unicode_text::trim_whitespace(value);
	value = value.substr(number_begin, number_end - number_begin);
	return positive(strict_parse::f64(value));
}
std::vector<Block> palette_for(const ProcessedElement &e)
{
	// Keep these pools in lockstep with models_3d/wikidata/placement.rs.  They
	// are intentionally broad: voxelized models have no material information
	// after STL conversion, so deterministic variation from the contextual pool
	// is preferable to a single generic stone block.
	static const std::vector<Block> tower = {STONE_BRICKS, COBBLESTONE,
			CRACKED_STONE_BRICKS, POLISHED_ANDESITE, ANDESITE, DEEPSLATE_BRICKS,
			SMOOTH_STONE, CHISELED_STONE_BRICKS};
	static const std::vector<Block> historic = {STONE_BRICKS, CRACKED_STONE_BRICKS,
			CHISELED_STONE_BRICKS, COBBLESTONE, POLISHED_BLACKSTONE_BRICKS,
			MOSSY_STONE_BRICKS, MOSSY_COBBLESTONE, COBBLED_DEEPSLATE, ANDESITE,
			DEEPSLATE_BRICKS};
	static const std::vector<Block> religious = {STONE_BRICKS, CHISELED_STONE_BRICKS,
			QUARTZ_BLOCK, WHITE_CONCRETE, SANDSTONE, SMOOTH_SANDSTONE, POLISHED_DIORITE,
			END_STONE_BRICKS};
	static const std::vector<Block> statue = {
			STONE, SMOOTH_STONE, ANDESITE, POLISHED_ANDESITE, DIORITE, POLISHED_DIORITE};
	static const std::vector<Block> residential = {BRICK, STONE_BRICKS, OAK_PLANKS,
			MUD_BRICKS, SANDSTONE, TERRACOTTA, BROWN_TERRACOTTA};
	static const std::vector<Block> industrial = {GRAY_CONCRETE, LIGHT_GRAY_CONCRETE,
			STONE, SMOOTH_STONE, POLISHED_ANDESITE, DEEPSLATE_BRICKS};
	static const std::vector<Block> lighthouse = {
			WHITE_CONCRETE, QUARTZ_BLOCK, SMOOTH_QUARTZ, POLISHED_DIORITE};
	static const std::vector<Block> fallback = {
			STONE_BRICKS, ANDESITE, POLISHED_ANDESITE, COBBLESTONE, SMOOTH_STONE};
	// Rust selects the first present explicit-colour key, then parses only that
	// value. An invalid `building:colour` therefore does not fall through to a
	// later `colour`/`color` tag; it proceeds to the material/category fallback.
	std::optional<std::string> explicit_color;
	for (const char *key : {"building:colour", "colour", "color"}) {
		const auto it = e.tags().find(key);
		if (it != e.tags().end()) {
			explicit_color = it->second;
			break;
		}
	}
	if (explicit_color)
		if (auto c = color_text_to_rgb_tuple(*explicit_color))
			return closest_blocks(*c, 5);
	const auto material = tag(e, "building:material");
	const auto lower = [&] {
		std::string v = material;
		std::transform(v.begin(), v.end(), v.begin(), [](unsigned char c) {
			return static_cast<char>(c >= 'A' && c <= 'Z' ? c + ('a' - 'A') : c);
		});
		return v;
	}();
	if (lower == "brick")
		return closest_blocks(RGBTuple{151, 98, 83}, 5);
	if (lower == "stone")
		return closest_blocks(RGBTuple{132, 135, 134}, 5);
	if (lower == "sandstone")
		return closest_blocks(RGBTuple{216, 203, 156}, 5);
	if (lower == "concrete")
		return closest_blocks(RGBTuple{128, 127, 128}, 5);
	if (lower == "wood" || lower == "timber")
		return closest_blocks(RGBTuple{162, 131, 79}, 5);
	if (lower == "marble")
		return closest_blocks(RGBTuple{230, 226, 220}, 5);
	if (lower == "granite")
		return closest_blocks(RGBTuple{149, 103, 86}, 5);
	if (lower == "limestone")
		return closest_blocks(RGBTuple{210, 195, 165}, 5);
	if (lower == "metal" || lower == "steel" || lower == "iron")
		return closest_blocks(RGBTuple{180, 180, 180}, 5);
	if (lower == "glass")
		return closest_blocks(RGBTuple{180, 200, 215}, 5);
	if (lower == "copper")
		return closest_blocks(RGBTuple{192, 108, 80}, 5);

	const auto man_made = tag(e, "man_made");
	if (man_made == "tower" || man_made == "obelisk" || man_made == "chimney")
		return tower;
	if (man_made == "lighthouse")
		return lighthouse;
	if (man_made == "monument")
		return statue;

	const auto historic_tag = tag(e, "historic");
	if (historic_tag == "castle" || historic_tag == "fort" || historic_tag == "ruins" ||
			historic_tag == "city_gate" || historic_tag == "archaeological_site")
		return historic;
	if (historic_tag == "memorial" || historic_tag == "monument")
		return statue;

	const auto amenity = tag(e, "amenity");
	if (amenity == "place_of_worship")
		return religious;
	if (amenity == "fountain")
		return lighthouse;
	if (tag(e, "tourism") == "artwork")
		return statue;

	const auto building = tag(e, "building");
	if (building == "industrial" || building == "warehouse")
		return industrial;
	if (building == "house" || building == "detached" || building == "residential" ||
			building == "apartments" || building == "terrace")
		return residential;
	if (building == "church" || building == "cathedral" || building == "mosque" ||
			building == "temple" || building == "synagogue" || building == "chapel" ||
			building == "religious")
		return religious;
	if (building == "tower" || building == "clock_tower")
		return tower;
	return fallback;
}
}
PrescanResult prescan(const std::vector<ProcessedElement> &elements, double rotation,
		double scale, const std::vector<std::pair<std::string, std::uint64_t>> &already)
{
	PrescanResult r;
	if (scale <= 0)
		return r;
	struct FootprintOwner
	{
		Bounds bounds;
		std::pair<std::string, std::uint64_t> key;
	};
	std::vector<FootprintOwner> footprints;
	for (const auto &e : elements) {
		auto key = std::make_pair(std::string(e.kind()), e.id());
		if (has(already, key))
			continue;
		auto qid = trim(tag(e, "wikidata"));
		if (landmarks::has_landmark(qid))
			continue;
		auto *entry = lookup_wikidata(qid);
		if (!entry)
			continue;
		auto p = points(e);
		if (p.empty())
			continue;
		long long sx = 0, sz = 0;
		int minx = p[0].first, maxx = minx, minz = p[0].second, maxz = minz;
		for (auto [x, z] : p) {
			sx += x;
			sz += z;
			minx = std::min(minx, x);
			maxx = std::max(maxx, x);
			minz = std::min(minz, z);
			maxz = std::max(maxz, z);
		}
		// Rust's centroid divides signed i64 sums by a signed i64 count.
		// size_t would convert negative coordinates to unsigned before division.
		const auto count = static_cast<long long>(p.size());
		int ax = static_cast<int>(sx / count), az = static_cast<int>(sz / count);
		bool raw = maxx > minx || maxz > minz;
		Bounds fp = raw ? Bounds{minx, minz, maxx, maxz}
						: Bounds{ax - 8, az - 8, ax + 8, az + 8};
		double yaw = 0;
		direction(tag(e, "direction"), yaw);
		std::optional<double> h =
				entry->height_m ? entry->height_m : meters(tag(e, "height"));
		std::optional<double> extent;
		if (!entry->height_m) {
			// Match Rust's synthetic footprint for point landmarks.  Using the
			// raw one-point bbox here produces a zero extent and incorrectly
			// suppresses otherwise valid statue/tower models.
			extent = std::max(fp.max_x - fp.min_x, fp.max_z - fp.min_z) / scale;
		}
		r.placements.push_back({e.id(), std::string(e.kind()), raw, qid, ax, az, fp,
				yaw + rotation + entry->yaw_deg.value_or(0.0), h, extent, palette_for(e),
				resolve_palette_layers(entry->palette_layers)});
		r.suppressed.push_back(key);
		r.suppression_claims.push_back({key, key});
		if (raw)
			footprints.push_back({fp, key});
	}
	for (const auto &e : elements) {
		auto key = std::make_pair(std::string(e.kind()), e.id());
		if (has(already, key) || has(r.suppressed, key) ||
				(tag(e, "building").empty() && tag(e, "building:part").empty()))
			continue;
		auto p = points(e);
		if (p.empty())
			continue;
		long long sx = 0, sz = 0;
		for (auto [x, z] : p) {
			sx += x;
			sz += z;
		}
		const auto count = static_cast<long long>(p.size());
		int x = static_cast<int>(sx / count), z = static_cast<int>(sz / count);
		for (const auto &owner : footprints)
			if (owner.bounds.contains(x, z)) {
				r.suppressed.push_back(key);
				r.suppression_claims.push_back({key, owner.key});
				break;
			}
	}
	return r;
}
std::vector<std::pair<int, int>> deferred_regions(const PrescanResult &r, double scale)
{
	std::vector<std::pair<int, int>> o;
	const int d = rust_numeric::saturating_i32(
			std::ceil(static_cast<double>(MAX_XZ_EXTENT_M) * scale));
	for (auto &p : r.placements)
		// Rust's region_keys_around reserves one extra region on each side.
		// Keep the same safety ring for streamed model voxelization.
		for (int z = tiles::region_floor(p.anchor_z - d) - 1;
				z <= tiles::region_floor(p.anchor_z + d) + 1; ++z)
			for (int x = tiles::region_floor(p.anchor_x - d) - 1;
					x <= tiles::region_floor(p.anchor_x + d) + 1; ++x)
				o.push_back({x, z});
	std::sort(o.begin(), o.end());
	o.erase(std::unique(o.begin(), o.end()), o.end());
	return o;
}
void retain_fetchable(
		PrescanResult &r, const std::function<bool(const std::string &)> &fetchable)
{
	if (!fetchable)
		return;
	// Rust fetches each distinct source URL once, even when multiple QIDs
	// reference the same Commons asset. Keep that URL-level de-duplication in
	// the C++ prescan too; the provider callback accepts QIDs, so retain one
	// representative QID for each URL and share its availability result.
	std::unordered_map<std::string, std::string> representative_qid_by_url;
	for (const auto &placement : r.placements) {
		const auto *entry = lookup_wikidata(placement.qid);
		if (entry && !entry->url.empty())
			representative_qid_by_url.try_emplace(entry->url, placement.qid);
	}
	std::unordered_map<std::string, bool> fetchable_by_url;
	fetchable_by_url.reserve(representative_qid_by_url.size());
	std::vector<std::pair<std::string, std::string>> unique_urls;
	unique_urls.reserve(representative_qid_by_url.size());
	for (const auto &[url, qid] : representative_qid_by_url)
		unique_urls.emplace_back(url, qid);
	std::vector<std::uint8_t> available(unique_urls.size(), 0);
	if (unique_urls.size() == 1) {
		available[0] = fetchable(unique_urls[0].second) ? 1 : 0;
	} else if (!unique_urls.empty()) {
		// Rust uses Rayon over the distinct URL list. Keep network/model parsing
		// concurrent, but write each result to a fixed slot and rebuild the map
		// only after joining so placement and suppression order remain stable.
		std::atomic<std::size_t> next{0};
		const auto worker_count = std::min<std::size_t>(
				unique_urls.size(), std::max(1u, std::thread::hardware_concurrency()));
		std::vector<std::thread> workers;
		workers.reserve(worker_count);
		for (std::size_t worker = 0; worker < worker_count; ++worker)
			workers.emplace_back([&] {
				for (;;) {
					const auto i = next.fetch_add(1, std::memory_order_relaxed);
					if (i >= unique_urls.size())
						break;
					try {
						available[i] = fetchable(unique_urls[i].second) ? 1 : 0;
					} catch (...) {
						available[i] = 0;
					}
				}
			});
		for (auto &worker : workers)
			worker.join();
	}
	for (std::size_t i = 0; i < unique_urls.size(); ++i)
		fetchable_by_url.emplace(unique_urls[i].first, available[i] != 0);

	std::vector<std::pair<std::string, std::uint64_t>> kept;
	kept.reserve(r.placements.size());
	r.placements.erase(
			std::remove_if(r.placements.begin(), r.placements.end(),
					[&](const Placement &p) {
						const auto *entry = lookup_wikidata(p.qid);
						if (!entry)
							return true;
						const auto fetched = fetchable_by_url.find(entry->url);
						if (fetched == fetchable_by_url.end() || !fetched->second)
							return true;
						kept.emplace_back(p.osm_kind, p.osm_id);
						return false;
					}),
			r.placements.end());
	r.suppression_claims.erase(
			std::remove_if(r.suppression_claims.begin(), r.suppression_claims.end(),
					[&](const SuppressionClaim &claim) {
						return std::find(kept.begin(), kept.end(), claim.owner_key) ==
							   kept.end();
					}),
			r.suppression_claims.end());
	r.suppressed.clear();
	for (const auto &claim : r.suppression_claims)
		if (!has(r.suppressed, claim.key))
			r.suppressed.push_back(claim.key);
}
}
