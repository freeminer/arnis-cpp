#include "fm_building_porches.h"

#include "../bresenham.h"
#include "../deterministic_rng.h"
#include "../strict_parse.h"
#include "../unicode_text.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <numeric>

namespace arnis::element_processing::fm_building_porches
{
namespace
{
using Point = std::pair<int, int>;

int outward_side(const std::vector<ProcessedNode> &nodes)
{
	std::int64_t area = 0;
	for (std::size_t i = 0; i + 1 < nodes.size(); ++i)
		area += std::int64_t{nodes[i].x} * nodes[i + 1].z -
				std::int64_t{nodes[i + 1].x} * nodes[i].z;
	return area > 0 ? -1 : 1;
}

Point normal(const ProcessedNode &a, const ProcessedNode &b, int outward)
{
	const int dx = b.x - a.x, dz = b.z - a.z;
	const int nx = -dz * outward, nz = dx * outward;
	if (std::abs(nx) >= std::abs(nz))
		return {nx < 0 ? -1 : nx > 0 ? 1 : 0, 0};
	return {0, nz < 0 ? -1 : nz > 0 ? 1 : 0};
}

int main_entrance_wall(const std::vector<ProcessedNode> &nodes)
{
	if (nodes.size() < 2)
		return -1;
	const std::size_t count = nodes.size() - 1;
	auto rank = [&](std::size_t i) -> std::optional<int> {
		const auto &tags = nodes[i].tags;
		const auto entrance = tags.get("entrance");
		const auto door = tags.get("door");
		const auto level = tags.get("level");
		const auto [level_begin, level_end] = unicode_text::trim_whitespace(level);
		const auto parsed_level = strict_parse::f64(
				std::string_view(level).substr(level_begin, level_end - level_begin));
		if ((entrance.empty() && door.empty()) ||
				(parsed_level && *parsed_level != 0.0) || entrance == "no" ||
				door == "no" || entrance == "service" || entrance == "garage" ||
				door == "garage")
			return std::nullopt;
		if (entrance == "main")
			return 0;
		if (entrance.empty() || entrance == "yes" || entrance == "home")
			return 1;
		return 2;
	};
	std::optional<std::pair<int, std::size_t>> best;
	for (std::size_t i = 0; i < count; ++i)
		if (const auto r = rank(i); r && (!best || *r < best->first))
			best = std::pair{*r, i};
	if (!best)
		return -1;
	const auto length = [&](std::size_t i) {
		return std::max(std::abs(nodes[i].x - nodes[i + 1].x),
				std::abs(nodes[i].z - nodes[i + 1].z));
	};
	const auto k = best->second;
	return k > 0 && length(k - 1) > 0 && (length(k - 1) >= length(k) || length(k) == 0)
				   ? static_cast<int>(k - 1)
				   : static_cast<int>(k);
}

int longest_free(const building_facade::FacadePlan &facade)
{
	int selected = -1;
	int length = std::numeric_limits<int>::min();
	for (std::size_t i = 0; i < facade.segments.size(); ++i)
		if (facade.segments[i] &&
				facade.segments[i]->facade_class != building_facade::FacadeClass::Party &&
				facade.segments[i]->len >= length) {
			selected = static_cast<int>(i);
			length = facade.segments[i]->len;
		}
	return selected;
}

std::vector<std::size_t> straight_with(
		const std::vector<std::optional<building_facade::SegmentFacade>> &segments,
		std::size_t i)
{
	if (i >= segments.size() || !segments[i])
		return {};
	const auto direction = segments[i]->normal;
	std::vector<std::size_t> result{i};
	const auto same = [&](std::size_t j) {
		return segments[j] && segments[j]->normal == direction;
	};
	auto j = i;
	while (result.size() < segments.size()) {
		j = (j + segments.size() - 1) % segments.size();
		if (!same(j) || std::find(result.begin(), result.end(), j) != result.end())
			break;
		result.push_back(j);
	}
	j = i;
	while (result.size() < segments.size()) {
		j = (j + 1) % segments.size();
		if (!same(j) || std::find(result.begin(), result.end(), j) != result.end())
			break;
		result.push_back(j);
	}
	return result;
}

bool near_rectangle(const std::vector<ProcessedNode> &nodes)
{
	const std::size_t n = nodes.size() > 0 ? nodes.size() - 1 : 0;
	if (n < 4)
		return false;
	const auto at = [&](std::size_t i) {
		return std::pair{double(nodes[i % n].x), double(nodes[i % n].z)};
	};
	std::size_t corners = 0;
	for (std::size_t i = 0; i < n; ++i) {
		const auto [px, pz] = at(i + n - 1);
		const auto [vx, vz] = at(i);
		const auto [qx, qz] = at(i + 1);
		const double ax = vx - px, az = vz - pz, bx = qx - vx, bz = qz - vz;
		const double la = std::hypot(ax, az), lb = std::hypot(bx, bz);
		if (la > 0.0 && lb > 0.0 && (ax * bx + az * bz) / (la * lb) < 0.9)
			++corners;
	}
	if (corners != 4)
		return false;
	double minimum_box = std::numeric_limits<double>::max();
	for (std::size_t i = 0; i < n; ++i) {
		const auto [ax, az] = at(i);
		const auto [bx, bz] = at(i + 1);
		const double length = std::hypot(bx - ax, bz - az);
		if (length <= 0.0)
			continue;
		const double ux = (bx - ax) / length, uz = (bz - az) / length;
		double u0 = std::numeric_limits<double>::max();
		double u1 = std::numeric_limits<double>::lowest();
		double v0 = std::numeric_limits<double>::max();
		double v1 = std::numeric_limits<double>::lowest();
		for (std::size_t k = 0; k < n; ++k) {
			const auto [x, z] = at(k);
			const double u = x * ux + z * uz, v = z * ux - x * uz;
			u0 = std::min(u0, u);
			u1 = std::max(u1, u);
			v0 = std::min(v0, v);
			v1 = std::max(v1, v);
		}
		minimum_box = std::min(minimum_box, (u1 - u0) * (v1 - v0));
	}
	std::int64_t twice_area = 0;
	for (std::size_t i = 0; i < n; ++i)
		twice_area += std::int64_t{nodes[i].x} * nodes[(i + 1) % n].z -
					  std::int64_t{nodes[(i + 1) % n].x} * nodes[i].z;
	const double area = std::abs(static_cast<double>(twice_area)) * 0.5;
	return minimum_box < std::numeric_limits<double>::max() && area >= 0.85 * minimum_box;
}

bool convex(Point p, Point c, Point q, int outward)
{
	const std::int64_t cross = std::int64_t{c.first - p.first} * (q.second - c.second) -
							   std::int64_t{c.second - p.second} * (q.first - c.first);
	return cross != 0 && (cross > 0 ? 1 : -1) == -outward;
}

bool convex_ends(const ProcessedWay &element, const std::vector<std::size_t> &run)
{
	const auto &nodes = element.nodes;
	if (nodes.size() < 4)
		return false;
	const std::size_t n = nodes.size() - 1;
	const int outward = outward_side(nodes);
	for (const auto j : run) {
		const bool starts =
				std::find(run.begin(), run.end(), (j + n - 1) % n) == run.end();
		const bool ends = std::find(run.begin(), run.end(), (j + 1) % n) == run.end();
		if ((starts && !convex({nodes[(j + n - 1) % n].x, nodes[(j + n - 1) % n].z},
							   {nodes[j].x, nodes[j].z},
							   {nodes[(j + 1) % n].x, nodes[(j + 1) % n].z}, outward)) ||
				(ends && !convex({nodes[j].x, nodes[j].z},
								 {nodes[(j + 1) % n].x, nodes[(j + 1) % n].z},
								 {nodes[(j + 2) % n].x, nodes[(j + 2) % n].z}, outward)))
			return false;
	}
	return true;
}
} // namespace

std::optional<Plan> pick(const Inputs &in)
{
	if (in.element.tags.contains("building:part"))
		return std::nullopt;
	const bool house_type =
			in.building_type == "house" || in.building_type == "detached" ||
			in.building_type == "bungalow" || in.building_type == "villa" ||
			in.building_type == "farm" ||
			((in.building_type == "residential" || in.building_type == "yes") &&
					in.residential_land);
	const bool small = in.footprint_m2 >= 40.0 && in.footprint_m2 <= 450.0;
	const bool party = std::any_of(
			in.facade.segments.begin(), in.facade.segments.end(), [](const auto &s) {
				return s && s->facade_class == building_facade::FacadeClass::Party;
			});
	const bool house =
			(in.category == buildings::BuildingCategory::House &&
					(house_type || in.residential_land)) ||
			(house_type && (in.category == buildings::BuildingCategory::Residential ||
								   in.category == buildings::BuildingCategory::Default));
	if (!house || !small || party || in.attached || in.storeys > 2.5)
		return std::nullopt;
	const bool old = in.era == buildings::ArchEra::HistoricOrnate ||
					 in.era == buildings::ArchEra::TraditionalPreWar ||
					 (in.start_year && *in.start_year < 1950);
	const bool modern = in.era == buildings::ArchEra::PostWarPanel ||
						in.era == buildings::ArchEra::Contemporary;
	Kind kind;
	double chance;
	using building_style::MaterialRegion;
	switch (in.materials) {
	case MaterialRegion::NorthAmerica:
	case MaterialRegion::Canada:
		kind = Kind::Porch;
		chance = old ? 0.7 : modern ? 0.1 : 0.4;
		break;
	case MaterialRegion::NorthAmericaSunbelt:
		kind = Kind::Porch;
		chance = old ? 0.5 : modern ? 0.05 : 0.1;
		break;
	case MaterialRegion::Australasia:
		kind = Kind::Veranda;
		chance = old ? 0.75 : modern ? 0.1 : 0.45;
		break;
	case MaterialRegion::Japan:
		if (modern)
			return std::nullopt;
		kind = Kind::Engawa;
		chance = old ? 0.5 : 0.15;
		break;
	default:
		return std::nullopt;
	}
	const auto &segments = in.facade.segments;
	const auto length_of = [&](const std::vector<std::size_t> &edges) {
		int length = 0;
		for (const auto edge : edges)
			if (edge < segments.size() && segments[edge])
				length += segments[edge]->len;
		return length;
	};
	int side = -1;
	if (kind == Kind::Engawa) {
		std::pair<bool, int> best_score{false, std::numeric_limits<int>::min()};
		for (std::size_t i = 0; i < segments.size(); ++i) {
			if (!segments[i] ||
					segments[i]->facade_class == building_facade::FacadeClass::Street ||
					segments[i]->facade_class == building_facade::FacadeClass::Party)
				continue;
			const auto run = straight_with(segments, i);
			const std::pair<bool, int> score{
					segments[i]->normal == Point{0, 1}, length_of(run)};
			if (score > best_score) {
				best_score = score;
				side = static_cast<int>(i);
			}
		}
	} else {
		side = main_entrance_wall(in.element.nodes);
		if (side < 0 && in.facade.front_segment)
			side = static_cast<int>(*in.facade.front_segment);
		if (side < 0)
			side = longest_free(in.facade);
	}
	if (side < 0 || static_cast<std::size_t>(side) >= segments.size())
		return std::nullopt;
	const auto run = straight_with(segments, static_cast<std::size_t>(side));
	const bool on_grid = std::all_of(run.begin(), run.end(), [&](std::size_t i) {
		return i + 1 < in.element.nodes.size() &&
			   std::min(std::abs(in.element.nodes[i].x - in.element.nodes[i + 1].x),
					   std::abs(in.element.nodes[i].z - in.element.nodes[i + 1].z)) <= 1;
	});
	if (length_of(run) < 7 || !on_grid || !convex_ends(in.element, run) ||
			!near_rectangle(in.element.nodes))
		return std::nullopt;
	const auto [nx, nz] = segments[static_cast<std::size_t>(side)]->normal;
	int depth = std::numeric_limits<int>::min(), far = std::numeric_limits<int>::max();
	for (const auto &node : in.element.nodes) {
		const int along = node.x * nx + node.z * nz;
		depth = std::max(depth, along);
		far = std::min(far, along);
	}
	depth = depth - far + 1;
	const bool tagged_ridge = in.element.tags.contains("roof:direction") ||
							  in.element.tags.contains("roof:orientation");
	const bool eave =
			in.own_roof || in.roof == Roof::Hipped || in.roof == Roof::Pyramidal ||
			(in.roof == Roof::Gabled && length_of(run) >= depth && !tagged_ridge);
	if (!eave)
		return std::nullopt;
	auto rng = element_rng(in.element.id ^ 0x9020C40000000001ULL);
	if (!rng.random_bool(chance))
		return std::nullopt;
	Plan result;
	result.kind = kind;
	result.edges.assign(segments.size(), false);
	for (const auto edge : run)
		result.edges[edge] = true;
	return result;
}

bool door_on_porch(const ProcessedWay &outline, const Plan &porch,
		const ProcessedWay &stepped, const building_facade::FacadePlan &facade)
{
	const bool mapped = std::any_of(
			outline.nodes.begin(), outline.nodes.end(), [](const ProcessedNode &node) {
				return (node.tags.contains("entrance") &&
							   node.tags.get("entrance") != "no") ||
					   (node.tags.contains("door") && node.tags.get("door") != "no");
			});
	if (mapped) {
		const int wall = main_entrance_wall(outline.nodes);
		return wall >= 0 && static_cast<std::size_t>(wall) < porch.edges.size() &&
			   porch.edges[static_cast<std::size_t>(wall)];
	}
	const auto edge = std::find(porch.edges.begin(), porch.edges.end(), true);
	if (edge == porch.edges.end())
		return false;
	const auto j = static_cast<std::size_t>(edge - porch.edges.begin());
	if (j + 1 >= outline.nodes.size() || j + 1 >= porch.edges.size())
		return false;
	const int outward = outward_side(outline.nodes);
	const auto [nx, nz] = normal(outline.nodes[j], outline.nodes[j + 1], outward);
	auto too_short = [&](std::size_t i) {
		if (i + 1 >= stepped.nodes.size() || i >= facade.segments.size() ||
				!facade.segments[i])
			return true;
		const int span = std::max(std::abs(stepped.nodes[i].x - stepped.nodes[i + 1].x),
								 std::abs(stepped.nodes[i].z - stepped.nodes[i + 1].z)) +
						 1;
		return facade.segments[i]->len < 4 || span < 5;
	};
	std::optional<std::size_t> door = facade.front_segment;
	if (!door)
		if (const int longest = longest_free(facade); longest >= 0)
			door = static_cast<std::size_t>(longest);
	if (door && too_short(*door)) {
		const int longest = longest_free(facade);
		door = longest >= 0 && !too_short(static_cast<std::size_t>(longest))
					   ? std::optional<std::size_t>(static_cast<std::size_t>(longest))
					   : std::nullopt;
	}
	return door && *door < facade.segments.size() && facade.segments[*door] &&
		   facade.segments[*door]->normal == Point{nx, nz};
}

std::vector<std::pair<std::vector<Point>, Point>> rows(
		const std::vector<ProcessedNode> &outline, const Plan &porch,
		const building_inset::CellSet &strip)
{
	std::vector<std::pair<std::vector<Point>, Point>> result;
	const int outward = outward_side(outline);
	for (std::size_t i = 0; i + 1 < outline.size(); ++i) {
		if (i >= porch.edges.size() || !porch.edges[i])
			continue;
		const auto n = normal(outline[i], outline[i + 1], outward);
		if (n == Point{0, 0})
			continue;
		std::vector<Point> line;
		for (const auto &[x, unused_y, z] : bresenham_line(outline[i].x, 0, outline[i].z,
					 outline[i + 1].x, 0, outline[i + 1].z)) {
			(void)unused_y;
			if (strip.contains({x, z}))
				line.emplace_back(x, z);
		}
		result.emplace_back(std::move(line), n);
	}
	return result;
}

std::vector<std::pair<int, int>> outer_cells(const std::vector<ProcessedNode> &outline,
		const Plan &porch, const building_inset::CellSet &strip)
{
	std::vector<Point> result;
	for (const auto &[line, unused_normal] : rows(outline, porch, strip)) {
		(void)unused_normal;
		result.insert(result.end(), line.begin(), line.end());
	}
	return result;
}

} // namespace arnis::element_processing::fm_building_porches
