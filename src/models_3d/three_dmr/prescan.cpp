#include "prescan.h"
#include "../../../../arnis_adapter.h"
#include "../../../../fm_model_footprint.h"
#include "../../strict_parse.h"
#include "../../tile.h"
#include "../../unicode_text.h"
#include <algorithm>
#include <cmath>
#include <unordered_set>
#include <string_view>
namespace arnis::models_3d::three_dmr
{
namespace
{
std::string tag(const ProcessedElement &e, const char *n)
{
	auto i = e.tags().find(n);
	return i == e.tags().end() ? std::string{} : i->second;
}
bool has(const std::vector<std::pair<std::string, std::uint64_t>> &v,
		const std::pair<std::string, std::uint64_t> &k)
{
	return std::find(v.begin(), v.end(), k) != v.end();
}
bool direction(const std::string &s, double &o)
{
	const auto [begin, end] = unicode_text::trim_whitespace(s);
	const std::string_view value(s.data() + begin, end - begin);
	if (const auto degrees = strict_parse::f64(value);
			degrees && std::isfinite(*degrees)) {
		o = std::fmod(std::fmod(*degrees, 360.0) + 360.0, 360.0);
		return true;
	}
	static const std::pair<const char *, double> names[] = {{"N", 0}, {"NORTH", 0},
			{"NNE", 22.5}, {"NE", 45}, {"ENE", 67.5}, {"E", 90}, {"EAST", 90},
			{"ESE", 112.5}, {"SE", 135}, {"SSE", 157.5}, {"S", 180}, {"SOUTH", 180},
			{"SSW", 202.5}, {"SW", 225}, {"WSW", 247.5}, {"W", 270}, {"WEST", 270},
			{"WNW", 292.5}, {"NW", 315}, {"NNW", 337.5}};
	std::string u{value};
	std::transform(u.begin(), u.end(), u.begin(), [](unsigned char c) {
		return static_cast<char>(c >= 'a' && c <= 'z' ? c - ('a' - 'A') : c);
	});
	for (auto [n, d] : names)
		if (u == n) {
			o = d;
			return true;
		}
	return false;
}
}
PrescanResult prescan(const std::vector<ProcessedElement> &elements, double rotation,
		const std::vector<std::pair<std::string, std::uint64_t>> &already)
{
	PrescanResult r;
	struct Footprint
	{
		Bounds bounds;
		std::optional<model_footprint::Area> ground;
		std::pair<std::string, std::uint64_t> key;
		std::unordered_set<std::uint64_t> member_ways;
	};
	std::vector<Footprint> footprints;
	for (const auto &e : elements) {
		auto key = std::make_pair(std::string(e.kind()), e.id());
		if (has(already, key))
			continue;
		std::uint64_t model = 0;
		try {
			const auto raw = tag(e, "3dmr");
			const auto [first, last] = unicode_text::trim_whitespace(raw);
			std::string_view value(raw.data() + first, last - first);
			if (value.empty())
				continue;
			const auto digits_begin =
					value.starts_with('+') ? std::size_t{1} : std::size_t{0};
			if (digits_begin == value.size() ||
					!std::all_of(
							value.begin() + static_cast<std::ptrdiff_t>(digits_begin),
							value.end(),
							[](unsigned char c) { return c >= '0' && c <= '9'; }))
				continue;
			std::size_t n = 0;
			model = std::stoull(std::string(value.substr(digits_begin)), &n);
			if (n != value.size() - digits_begin)
				continue;
		} catch (...) {
			continue;
		}
		const auto anchor = model_element_anchor(e);
		if (!anchor)
			continue;
		const auto bounds = model_footprint::element_bounds(e);
		if (!bounds)
			continue;
		const auto [ax, az] = *anchor;
		// Match Rust's osm_bbox: a node (or degenerate one-point geometry)
		// retains its actual point-sized footprint. Do not synthesize an area.
		Bounds fp{bounds->min_x, bounds->min_z, bounds->max_x, bounds->max_z};
		double yaw = 0;
		direction(tag(e, "direction"), yaw);
		r.placements.push_back({e.id(), model, ax, az, fp, yaw + rotation});
		r.suppressed.push_back(key);
		// Rust also uses this raw OSM bbox for building suppression.
		Footprint footprint{fp, model_footprint::element_area(e), key, {}};
		if (e.is_relation())
			for (const auto &member : e.as_relation().members)
				if (member.way)
					footprint.member_ways.insert(member.way->id);
		footprints.push_back(std::move(footprint));
	}
	for (const auto &e : elements) {
		auto key = std::make_pair(std::string(e.kind()), e.id());
		if (has(already, key) || has(r.suppressed, key) ||
				(!e.tags().contains("building") && !e.tags().contains("building:part")))
			continue;
		const auto anchor = model_element_anchor(e);
		const auto bounds = model_footprint::element_bounds(e);
		if (!anchor || !bounds)
			continue;
		const auto [x, z] = *anchor;
		const auto area = model_footprint::element_area(e);
		for (const auto &footprint : footprints) {
			if (!footprint.bounds.contains(x, z))
				continue;
			const bool owned_way =
					e.is_way() && footprint.member_ways.contains(e.as_way().id);
			bool declared_part = false;
			if (const auto part = e.tags().find("arnis:model_part_of");
					part != e.tags().end()) {
				const auto owner_key =
						footprint.key.first + "/" + std::to_string(footprint.key.second);
				std::string_view rest = part->second;
				while (!rest.empty()) {
					while (!rest.empty() && rest.front() == ' ')
						rest.remove_prefix(1);
					const auto end = rest.find(' ');
					if (rest.substr(0, end) == owner_key) {
						declared_part = true;
						break;
					}
					if (end == std::string_view::npos)
						break;
					rest.remove_prefix(end + 1);
				}
			}
			if (!footprint.ground || owned_way || declared_part) {
				r.suppressed.push_back(key);
				break;
			}
			if (area && footprint.ground->shared(*area) >=
								0.5 * std::min(area->size, footprint.ground->size)) {
				r.suppressed.push_back(key);
				break;
			}
			if (!area && footprint.ground->holds(static_cast<double>(x) + 0.5, z)) {
				r.suppressed.push_back(key);
				break;
			}
		}
	}
	return r;
}
std::vector<std::pair<int, int>> deferred_regions(const PrescanResult &r, double scale)
{
	std::vector<std::pair<int, int>> o;
	int d = std::ceil(ASSUMED_HALF_EXTENT_M * scale);
	for (auto &p : r.placements)
		// Match Rust's region_keys_around safety ring. A conservative full-region
		// margin keeps streamed output intact if voxelization reaches the edge.
		for (int z = tiles::region_floor(p.anchor_z - d) - 1;
				z <= tiles::region_floor(p.anchor_z + d) + 1; ++z)
			for (int x = tiles::region_floor(p.anchor_x - d) - 1;
					x <= tiles::region_floor(p.anchor_x + d) + 1; ++x)
				o.push_back({x, z});
	std::sort(o.begin(), o.end());
	o.erase(std::unique(o.begin(), o.end()), o.end());
	return o;
}
}
