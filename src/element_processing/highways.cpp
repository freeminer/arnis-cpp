#include <vector>
#include <unordered_map>
#include <string>
#include <optional>
#include <tuple>
#include <cmath>
#include <algorithm>
#include <array>
#include <cassert>
#include <cctype>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <numeric>
#include <string_view>
#include <unordered_set>
#include <utility>

#include "../../../arnis_adapter.h"
#include "../floodfill_cache.h"
#include "bridge_styles.h"
#include "bridge_decks.h"
#include "bridges.h"
#include "surfaces.h"
#include "road_markings.h"
#include "road_detail.h"
#include "road_width.h"
#include "kerb_strips.h"
#include "../water_detail.h"
#include "raceways.h"
#include "highway_tunnels.h"
#include "highways.h"
#include "connected_blocks.h"
#include "rooftops.h"
#include "../tile.h"
#include "way_segments.h"
#include "road_mask_search.h"
#include "signage.h"
#include "../floodfill.h"
#include "../land_cover/land_cover.h"
#include "../rust_numeric.h"
#include "../unicode_text.h"
#include "../structures/helicopter.h"
#include "fm_highway_connectivity.h"
#include "fm_traffic_signals.h"
#include "traffic_lights.h"
#include "public_space.h"
#include "stations.h"
#include "cars.h"
#include "../strict_parse.h"
#include "../ground_decoration.h"
#include "../unicode_text.h"
namespace arnis
{

namespace highways
{

constexpr int MAX_BLOCK_RANGE = 8;
constexpr int LAYERED_LAMP_DECK_REACH = 3;

static void secure_paving(WorldEditor &editor, int x, int y, int z)
{
	using namespace crate::block_definitions;
	const auto surface = editor.get_block_absolute(x, y, z);
	if (!surface)
		return;

	std::optional<Block> solid;
	if (*surface == GRAY_CONCRETE_POWDER)
		solid = CYAN_TERRACOTTA;
	else if (*surface == LIGHT_GRAY_CONCRETE_POWDER || *surface == GRAVEL)
		solid = ANDESITE;
	if (!solid)
		return;

	const auto below = editor.get_block_absolute(x, y - 1, z);
	if (!below || *below == AIR || *below == WATER || *below == LIGHT)
		editor.set_block_absolute(
				*solid, x, y, z, std::vector<Block>{*surface}, std::nullopt);
}

static bool crosses_the_road(const tags_t &tags)
{
	for (const auto key : {"crossing", "footway", "cycleway", "path"})
		if (tags.get(key) == "crossing")
			return true;
	return tags.contains("crossing") && tags.get("crossing") != "no";
}

static std::span<const crate::block_definitions::Block> sidewalk_paving_palette()
{
	using namespace crate::block_definitions;
	static const std::vector<Block> palette{
			LIGHT_GRAY_CONCRETE_POWDER, ANDESITE, SMOOTH_STONE};
	return palette;
}

static bool is_sidewalk_paving(std::span<const crate::block_definitions::Block> blocks)
{
	const auto sidewalk = sidewalk_paving_palette();
	return blocks.size() == sidewalk.size() &&
		   std::equal(blocks.begin(), blocks.end(), sidewalk.begin());
}

crate::block_definitions::Block paving_block(
		int x, int z, std::span<const crate::block_definitions::Block> block_types)
{
	if (is_sidewalk_paving(block_types))
		return crate::surfaces::pavement_block(x, z);
	return crate::surfaces::semirandom_surface(x, z, block_types);
}

std::span<const Block> square_paving(const std::string &surface)
{
	using namespace block_definitions;
	static const std::vector<Block> sett{STONE_BRICKS};
	static const std::vector<Block> paving{SMOOTH_STONE};
	static const std::vector<Block> asphalt{ANDESITE};
	if (surface == "sett")
		return sett;
	if (surface == "asphalt" || surface == "chipseal" || surface == "bitmac")
		return asphalt;
	if (surface == "concrete" || surface == "concrete:plates" ||
			surface == "concrete:lanes" || surface == "paving_stones" ||
			surface == "paved" || surface == "cement")
		return paving;
	return surfaces::get_blocks_for_surface(surface);
}

std::optional<double> parse_width_tag_m(
		const std::unordered_map<std::string, std::string> &tags)
{
	const auto it = tags.find("width");
	if (it == tags.end())
		return std::nullopt;
	return road_width::metres(it->second);
}

const std::vector<crate::block_definitions::Block> &default_road_mix()
{
	static const std::vector<crate::block_definitions::Block> palette{
			crate::block_definitions::GRAY_CONCRETE_POWDER,
			crate::block_definitions::CYAN_TERRACOTTA};
	return palette;
}

std::vector<crate::block_definitions::Block> palette_copy(
		std::span<const crate::block_definitions::Block> palette)
{
	return {palette.begin(), palette.end()};
}

std::vector<crate::block_definitions::Block> road_protected_surfaces()
{
	std::vector<crate::block_definitions::Block> result{
			crate::block_definitions::BLACK_CONCRETE,
			crate::block_definitions::GRAY_CONCRETE_POWDER,
			crate::block_definitions::CYAN_TERRACOTTA,
			crate::block_definitions::WHITE_CONCRETE,
			crate::block_definitions::YELLOW_CONCRETE,
			crate::block_definitions::RED_CONCRETE,
			crate::block_definitions::RED_TERRACOTTA,
			crate::block_definitions::WARPED_STAIRS,
			crate::block_definitions::WARPED_TRAPDOOR,
			crate::block_definitions::WARPED_SLAB,
			crate::block_definitions::STRIPPED_WARPED_STEM,
			crate::block_definitions::STRIPPED_WARPED_HYPHAE,
			crate::block_definitions::ANDESITE_WALL,
			crate::block_definitions::SEA_LANTERN,
			crate::block_definitions::SMOOTH_SANDSTONE_STAIRS};
	if (crate::block_definitions::STREETS_MARKINGS_AVAILABLE) {
		result.insert(result.end(),
				{crate::block_definitions::ROAD_MARK_DASHED_WHITE,
						crate::block_definitions::ROAD_MARK_DASHED_WHITE_R90,
						crate::block_definitions::ROAD_MARK_SOLID_WHITE_STRIPE,
						crate::block_definitions::ROAD_MARK_SOLID_WHITE_STRIPE_R90});
	}
	return result;
}

std::vector<crate::block_definitions::Block> cycleway_protected_surfaces()
{
	return {crate::block_definitions::BLACK_CONCRETE,
			crate::block_definitions::WHITE_CONCRETE,
			crate::block_definitions::YELLOW_CONCRETE,
			crate::block_definitions::WARPED_STAIRS,
			crate::block_definitions::WARPED_TRAPDOOR,
			crate::block_definitions::WARPED_SLAB,
			crate::block_definitions::STRIPPED_WARPED_STEM,
			crate::block_definitions::STRIPPED_WARPED_HYPHAE,
			crate::block_definitions::SEA_LANTERN,
			crate::block_definitions::ANDESITE_WALL,
			crate::block_definitions::SMOOTH_SANDSTONE_STAIRS,
			crate::block_definitions::RED_TERRACOTTA,
			crate::block_definitions::RED_CONCRETE};
}

double terrain_exact(const crate::world_editor::WorldEditor &editor, int x, int z)
{
	if (const auto height = editor.terrain_level_exact(x, z);
			height && std::isfinite(*height))
		return *height;
	return static_cast<double>(editor.get_ground_level(x, z));
}

constexpr int ROAD_STEP_COST = 5;
constexpr int ROAD_PROFILE_REACH = 2;
constexpr std::size_t ROAD_PROFILE_LEVELS = 2 * ROAD_PROFILE_REACH + 2;
constexpr std::size_t ROAD_HEADING_CELLS = 4;
constexpr int JUNCTION_RADIUS = 3;
constexpr std::array<double, 13> ROAD_SMOOTHING{0.0022, 0.0088, 0.0270, 0.0648, 0.1210,
		0.1760, 0.1995, 0.1760, 0.1210, 0.0648, 0.0270, 0.0088, 0.0022};

std::vector<int> level_profile(
		const std::vector<double> &smooth, const std::vector<std::optional<int>> &pins)
{
	const auto n = smooth.size();
	if (n == 0)
		return {};
	auto low = [&](std::size_t i) {
		return pins[i].value_or(
				static_cast<int>(std::floor(smooth[i])) - ROAD_PROFILE_REACH);
	};
	auto span = [&](std::size_t i) {
		return pins[i] ? std::size_t(1) : ROAD_PROFILE_LEVELS;
	};
	auto own = [&](std::size_t i, int y) {
		const double delta = y - smooth[i];
		return delta * delta;
	};
	std::array<double, ROAD_PROFILE_LEVELS> cost;
	cost.fill(std::numeric_limits<double>::infinity());
	for (std::size_t k = 0; k < span(0); ++k)
		cost[k] = own(0, low(0) + static_cast<int>(k));
	std::vector<std::uint8_t> back(n * ROAD_PROFILE_LEVELS, 0);
	for (std::size_t i = 1; i < n; ++i) {
		const int previous_low = low(i - 1), current_low = low(i);
		std::array<double, ROAD_PROFILE_LEVELS> next;
		next.fill(std::numeric_limits<double>::infinity());
		for (std::size_t k = 0; k < span(i); ++k) {
			const int y = current_low + static_cast<int>(k);
			double best = std::numeric_limits<double>::infinity();
			std::uint8_t best_j = 0;
			for (std::size_t j = 0; j < span(i - 1); ++j) {
				const double step = std::abs(y - previous_low - static_cast<int>(j));
				const double candidate = cost[j] + ROAD_STEP_COST * step * step;
				if (candidate < best) {
					best = candidate;
					best_j = static_cast<std::uint8_t>(j);
				}
			}
			next[k] = best + own(i, y);
			back[i * ROAD_PROFILE_LEVELS + k] = best_j;
		}
		cost = next;
	}
	std::size_t k = 0;
	for (std::size_t candidate = 1; candidate < span(n - 1); ++candidate)
		if (cost[candidate] < cost[k])
			k = candidate;
	std::vector<int> result(n);
	for (std::size_t i = n; i-- > 0;) {
		result[i] = low(i) + static_cast<int>(k);
		k = back[i * ROAD_PROFILE_LEVELS + k];
	}
	return result;
}

// Separate a road's one-block grade rise from the edge of a lowered street.
// Decide both ends from the unmodified profile so a short depression is
// treated symmetrically; pinned junctions remain authoritative.
void separate_kerb_steps(std::vector<int> &ys,
		const std::vector<std::optional<int>> &pins,
		const std::vector<std::pair<int, int>> &cells,
		const crate::world_editor::WorldEditor &editor)
{
	std::vector<std::pair<std::size_t, int>> changes;
	for (std::size_t i = 1; i + 1 < ys.size() && i < pins.size() && i < cells.size();
			++i) {
		if (pins[i])
			continue;
		std::size_t above = 0, beside = 0;
		if (ys[i - 1] - ys[i] == 1 && ys[i + 1] - ys[i] == 0) {
			above = i - 1;
			beside = i + 1;
		} else if (ys[i - 1] - ys[i] == 0 && ys[i + 1] - ys[i] == 1) {
			above = i + 1;
			beside = i - 1;
		} else {
			continue;
		}
		const auto lowered = [&](std::size_t j) {
			return j < cells.size() &&
				   editor.on_sunk_street(cells[j].first, cells[j].second);
		};
		if (!lowered(i) || !lowered(beside) || lowered(above))
			continue;
		changes.emplace_back(i, ys[above]);
		const auto outer = beside < i
								   ? (beside > 0 ? std::optional<std::size_t>(beside - 1)
												 : std::nullopt)
								   : std::optional<std::size_t>(beside + 1);
		if (beside < pins.size() && !pins[beside] && outer && *outer < ys.size() &&
				ys[*outer] == ys[beside] && lowered(*outer))
			changes.emplace_back(beside, ys[above]);
	}
	for (const auto &[i, y] : changes)
		ys[i] = y;
}

void ease_approach_steps(std::vector<int> &levels,
		const std::vector<std::optional<int>> &pins, int half,
		const TunnelApproach &approach)
{
	const auto high_side = [](int a, int b, int c) {
		return std::max(a, c) == b && std::min(a, c) == b - 1;
	};
	std::vector<std::size_t> lower;
	const auto end = static_cast<std::size_t>(std::max(0, half)) + 1;
	if (levels.size() <= end * 2)
		return;
	for (std::size_t i = end; i < levels.size() - end; ++i)
		if (i < pins.size() && !pins[i] &&
				high_side(levels[i - 1], levels[i], levels[i + 1]) &&
				approach.offset(static_cast<int>(i)) < 0 &&
				high_side(approach.offset(static_cast<int>(i - 1)),
						approach.offset(static_cast<int>(i)),
						approach.offset(static_cast<int>(i + 1))))
			lower.push_back(i);
	for (const auto i : lower)
		--levels[i];
}

static std::vector<int> road_profile_impl(const crate::world_editor::WorldEditor &editor,
		const crate::osm_parser::ProcessedWay &way, int block_range,
		const HighwayConnectivity &connectivity,
		const std::function<std::optional<int>(int, int)> &pin_at,
		const std::function<int(int, int)> &hold_at, bool separate_kerbs,
		const std::optional<TunnelApproach> &approach = std::nullopt)
{
	if (way.nodes.empty())
		return {};
	std::vector<std::pair<int, int>> cells{{way.nodes.front().x, way.nodes.front().z}};
	std::vector<std::size_t> node_cells{0};
	for (std::size_t segment = 1; segment < way.nodes.size(); ++segment) {
		const auto &from = way.nodes[segment - 1];
		const auto &to = way.nodes[segment];
		const auto path =
				crate::bresenham::bresenham_line(from.x, 0, from.z, to.x, 0, to.z);
		for (std::size_t i = 1; i < path.size(); ++i)
			cells.emplace_back(std::get<0>(path[i]), std::get<2>(path[i]));
		node_cells.push_back(cells.size() - 1);
	}
	const auto n = cells.size();
	const double width = 2.0 * block_range + 1.0;
	std::vector<double> across(n);
	for (std::size_t i = 0; i < n; ++i) {
		const auto a = cells[i - std::min(i, ROAD_HEADING_CELLS)];
		const auto b = cells[std::min(n - 1, i + ROAD_HEADING_CELLS)];
		const double tx = b.first - a.first, tz = b.second - a.second;
		const double length = std::hypot(tx, tz);
		const double px = length > 0.0 ? -tz / length : 0.0;
		const double pz = length > 0.0 ? tx / length : 0.0;
		double sum = 0.0;
		for (int k = -block_range; k <= block_range; ++k) {
			const auto x = static_cast<int>(std::llround(cells[i].first + px * k));
			const auto z = static_cast<int>(std::llround(cells[i].second + pz * k));
			sum += terrain_exact(editor, x, z);
		}
		across[i] = sum / width;
	}
	std::vector<double> smooth(n);
	const auto half = ROAD_SMOOTHING.size() / 2;
	const double smoothing_weight =
			std::accumulate(ROAD_SMOOTHING.begin(), ROAD_SMOOTHING.end(), 0.0);
	for (std::size_t i = 0; i < n; ++i)
		for (std::size_t k = 0; k < ROAD_SMOOTHING.size(); ++k) {
			const auto sample = std::clamp<std::ptrdiff_t>(
					static_cast<std::ptrdiff_t>(i) + static_cast<std::ptrdiff_t>(k) -
							static_cast<std::ptrdiff_t>(half),
					0, static_cast<std::ptrdiff_t>(n - 1));
			smooth[i] += ROAD_SMOOTHING[k] * across[static_cast<std::size_t>(sample)] /
						 smoothing_weight;
		}
	crate::element_processing::public_space::pond_walk(
			editor, way, cells, block_range, smooth);
	std::vector<std::optional<int>> pins(n);
	struct HeldPin
	{
		std::size_t cell;
		int radius;
		int level;
	};
	std::vector<HeldPin> held;
	for (std::size_t i = 0; i < way.nodes.size(); ++i) {
		if (auto y = pin_at(way.nodes[i].x, way.nodes[i].z)) {
			pins[node_cells[i]] = *y;
			const int reach = hold_at ? hold_at(way.nodes[i].x, way.nodes[i].z) : 0;
			if (reach > 0)
				held.push_back({node_cells[i], reach + block_range, *y});
		}
	}
	for (std::size_t i = 1; i < held.size(); ++i) {
		auto &previous = held[i - 1];
		auto &current = held[i];
		if (previous.level == current.level)
			continue;
		const auto climb =
				static_cast<std::size_t>(3 * std::abs(previous.level - current.level));
		const auto room = current.cell > previous.cell + climb
								  ? current.cell - previous.cell - climb
								  : 0;
		const auto radii = static_cast<std::size_t>(previous.radius) + current.radius;
		if (radii > room) {
			current.radius =
					static_cast<int>(std::min<std::size_t>(current.radius, room / 2));
			previous.radius = static_cast<int>(std::min<std::size_t>(
					previous.radius, room - static_cast<std::size_t>(current.radius)));
		}
	}
	for (const auto &pin : held) {
		const auto near_ = [&](std::size_t i) {
			return std::abs(smooth[i] - static_cast<double>(pin.level)) <= 1.0;
		};
		std::size_t begin = pin.cell > static_cast<std::size_t>(pin.radius)
									? pin.cell - pin.radius
									: 0;
		std::size_t i = pin.cell;
		while (i > begin && near_(i - 1)) {
			--i;
			if (!pins[i])
				pins[i] = pin.level;
		}
		const auto end = std::min(n - 1, pin.cell + static_cast<std::size_t>(pin.radius));
		for (i = pin.cell + 1; i <= end && near_(i); ++i)
			if (!pins[i])
				pins[i] = pin.level;
	}
	if (connectivity.area) {
		auto inside = [&](std::size_t i) {
			return connectivity.area->contains(
					crate::cartesian::XZPoint{cells[i].first, cells[i].second});
		};
		for (std::size_t i = 1; i < n; ++i) {
			if (inside(i - 1) == inside(i))
				continue;
			const auto lower = cells[i - 1] < cells[i] ? i - 1 : i;
			const int y = rust_numeric::round_i32(smooth[lower]);
			if (!pins[i - 1])
				pins[i - 1] = y;
			if (!pins[i])
				pins[i] = y;
		}
	}
	auto profile = level_profile(smooth, pins);
	const auto type = way.tags.get("highway");
	if (approach)
		ease_approach_steps(profile, pins, block_range, *approach);
	else if (separate_kerbs && is_carriageway(type) && type != "service" &&
			 crate::element_processing::public_space::at_grade(way))
		separate_kerb_steps(profile, pins, cells, editor);
	return profile;
}

std::vector<int> road_profile(const crate::world_editor::WorldEditor &editor,
		const crate::osm_parser::ProcessedWay &way, int block_range,
		const HighwayConnectivity &connectivity,
		const std::function<std::optional<int>(int, int)> &pin_at,
		const std::function<int(int, int)> &hold_at)
{
	return road_profile_impl(
			editor, way, block_range, connectivity, pin_at, hold_at, false, std::nullopt);
}

int junction_level(const crate::world_editor::WorldEditor &editor, int x, int z)
{
	double sum = 0.0;
	for (int dz = -JUNCTION_RADIUS; dz <= JUNCTION_RADIUS; ++dz)
		for (int dx = -JUNCTION_RADIUS; dx <= JUNCTION_RADIUS; ++dx)
			sum += terrain_exact(editor, x + dx, z + dz);
	const double side = 2 * JUNCTION_RADIUS + 1;
	return rust_numeric::round_i32(sum / (side * side));
}

namespace
{

class CutCellMemo
{
public:
	template <typename Find>
	bool get_or(int x, int z, Find &&find)
	{
		const auto euclid = [](int value) { return (value % SIDE + SIDE) % SIDE; };
		auto &slot = slots_[static_cast<std::size_t>(euclid(z) * SIDE + euclid(x))];
		if (slot.x != x || slot.z != z) {
			slot.x = x;
			slot.z = z;
			slot.cut = std::forward<Find>(find)();
		}
		return slot.cut;
	}

private:
	static constexpr int SIDE = 32;
	struct Slot
	{
		int x = std::numeric_limits<int>::min();
		int z = std::numeric_limits<int>::min();
		bool cut = false;
	};
	std::array<Slot, SIDE * SIDE> slots_{};
};

std::vector<int> at_grade_profile(const crate::world_editor::WorldEditor &editor,
		const ProcessedWay &way, int block_range, const HighwayConnectivity &connectivity,
		const TunnelPortalMap &tunnel_portals, const bridges::BridgeStructureMap &bridges)
{
	return road_profile_impl(
			editor, way, block_range, connectivity,
			[&](int x, int z) -> std::optional<int> {
				if (!connectivity.is_shared(x, z))
					return std::nullopt;
				if (const auto landing = bridges.landing_y(x, z))
					return landing;
				if (tunnel_portals.is_open_end({x, z}))
					return editor.terrain_level(x, z).value_or(
							editor.get_ground_level(x, z));
				return junction_level(editor, x, z);
			},
			[&](int x, int z) {
				return bridges.landing_y(x, z).has_value() ||
									   tunnel_portals.is_open_end({x, z})
							   ? 0
							   : connectivity.junction_reach(x, z);
			},
			!tunnel_portals.approach(way.id).has_value(),
			tunnel_portals.approach(way.id));
}

struct XZCellHash
{
	std::size_t operator()(const std::pair<int, int> &p) const noexcept
	{
		return std::hash<std::int64_t>{}(
				(std::int64_t(p.first) << 32) ^ std::uint32_t(p.second));
	}
};

} // namespace

struct RoadSurfaces::WaySurface
{
	static constexpr int SURFACE_TILE = 16;
	std::vector<std::pair<int, int>> cells;
	std::vector<int> ys;
	std::unordered_map<std::pair<int, int>, std::vector<std::uint32_t>, XZCellHash> tiles;

	WaySurface(std::vector<std::pair<int, int>> cells_, std::vector<int> ys_) :
			cells(std::move(cells_)), ys(std::move(ys_))
	{
		for (std::size_t i = 0; i < cells.size(); ++i)
			tiles[{cells[i].first / SURFACE_TILE - (cells[i].first % SURFACE_TILE < 0),
						  cells[i].second / SURFACE_TILE -
								  (cells[i].second % SURFACE_TILE < 0)}]
					.push_back(static_cast<std::uint32_t>(i));
	}

	std::size_t nearest(int x, int z) const
	{
		if (cells.empty())
			return 0;
		auto distance = [&](std::size_t i) {
			const auto dx = std::int64_t(cells[i].first) - x;
			const auto dz = std::int64_t(cells[i].second) - z;
			return dx * dx + dz * dz;
		};
		const int tx = x / SURFACE_TILE - (x % SURFACE_TILE < 0);
		const int tz = z / SURFACE_TILE - (z % SURFACE_TILE < 0);
		std::optional<std::size_t> best;
		for (int dz = -1; dz <= 1; ++dz)
			for (int dx = -1; dx <= 1; ++dx)
				if (const auto it = tiles.find({tx + dx, tz + dz}); it != tiles.end())
					for (const auto i : it->second)
						if (!best || distance(i) < distance(*best))
							best = i;
		if (best && distance(*best) <= std::int64_t(SURFACE_TILE * SURFACE_TILE))
			return *best;
		return static_cast<std::size_t>(std::min_element(cells.begin(), cells.end(),
												[&](const auto &a, const auto &b) {
													return distance(&a - cells.data()) <
														   distance(&b - cells.data());
												}) -
										cells.begin());
	}
};

RoadSurfaces::RoadSurfaces(const crate::world_editor::WorldEditor &editor,
		const bridges::BridgeStructureMap &bridges,
		const HighwayConnectivity &connectivity, const TunnelPortalMap &tunnel_portals,
		double scale) :
		editor_(editor), bridges_(bridges), connectivity_(connectivity),
		tunnel_portals_(tunnel_portals), scale_(scale)
{
}

RoadSurfaces::~RoadSurfaces() = default;

std::shared_ptr<const RoadSurfaces::WaySurface> RoadSurfaces::surface_of(
		const ProcessedWay &way) const
{
	auto cells = bridges::way_cells(way);
	std::vector<int> ys;
	if (const auto *member = bridges_.lookup_member(way.id)) {
		ys.reserve(cells.size());
		const auto total = cells.size();
		const auto ramp_length = std::max<std::size_t>(1, total / 2);
		for (std::size_t i = 0; i < cells.size(); ++i)
			ys.push_back(member->y_at(i, total, ramp_length));
	} else if (const auto *ramp = bridges_.lookup_ramp(way.id)) {
		ys.reserve(cells.size());
		for (std::size_t i = 0; i < cells.size(); ++i)
			ys.push_back(ramp->y_at(i));
	} else {
		const int half = highway_block_range(way.tags.get("highway"), way.tags, scale_);
		ys = at_grade_profile(
				editor_, way, half, connectivity_, tunnel_portals_, bridges_);
		const auto approach = tunnel_portals_.approach(way.id);
		for (std::size_t i = 0; i < ys.size(); ++i) {
			const int drop =
					approach ? std::min(0, approach->offset(static_cast<int>(i))) : 0;
			ys[i] += drop;
			// Rust lowers a sunk street only until its tunnel approach starts. Applying
			// this after the tunnel offset avoids lowering the same profile cell twice.
			if (drop == 0 && i < cells.size() &&
					editor_.on_sunk_street(cells[i].first, cells[i].second))
				--ys[i];
		}
	}
	return std::make_shared<const WaySurface>(std::move(cells), std::move(ys));
}

int RoadSurfaces::y_at(const ProcessedWay &way, int x, int z) const
{
	auto [it, inserted] = ways_.try_emplace(way.id);
	if (inserted)
		it->second = surface_of(way);
	const auto nearest = it->second->nearest(x, z);
	if (nearest < it->second->ys.size())
		return it->second->ys[nearest];
	return editor_.get_ground_level(x, z);
}

double perpendicular_median_raw(const crate::world_editor::WorldEditor &editor, int set_x,
		int set_z, int centerline_x, int centerline_z, int block_range,
		bool dir_horizontal)
{
	assert(block_range >= 0 && block_range <= MAX_BLOCK_RANGE);
	std::array<double, 2 * MAX_BLOCK_RANGE + 1> ys{};
	const std::size_t len = static_cast<std::size_t>(block_range * 2 + 1);
	std::size_t i = 0;
	for (int t = -block_range; t <= block_range; ++t)
		ys[i++] = dir_horizontal ? terrain_exact(editor, set_x, centerline_z + t)
								 : terrain_exact(editor, centerline_x + t, set_z);
	std::nth_element(ys.begin(), ys.begin() + len / 2, ys.begin() + len);
	return ys[len / 2];
}

int perpendicular_median_ground_y(const crate::world_editor::WorldEditor &editor,
		int set_x, int set_z, int centerline_x, int centerline_z, int block_range,
		bool dir_horizontal)
{
	const double prev = perpendicular_median_raw(editor,
			dir_horizontal ? set_x - 1 : set_x, dir_horizontal ? set_z : set_z - 1,
			centerline_x, centerline_z, block_range, dir_horizontal);
	const double current = perpendicular_median_raw(editor, set_x, set_z, centerline_x,
			centerline_z, block_range, dir_horizontal);
	const double next = perpendicular_median_raw(editor,
			dir_horizontal ? set_x + 1 : set_x, dir_horizontal ? set_z : set_z + 1,
			centerline_x, centerline_z, block_range, dir_horizontal);
	return rust_numeric::round_i32(
			std::max(std::min(prev, current), std::min(std::max(prev, current), next)));
}

void precompute_row_medians(const crate::world_editor::WorldEditor &editor,
		int centerline_x, int centerline_z, int block_range, bool dir_horizontal,
		std::array<int, 2 * MAX_BLOCK_RANGE + 1> &out)
{
	assert(block_range >= 0 && block_range <= MAX_BLOCK_RANGE);
	std::array<double, 2 * MAX_BLOCK_RANGE + 3> raw{};
	const int len = block_range * 2 + 1;
	for (int i = 0; i < len + 2; ++i) {
		const int axial = -block_range - 1 + i;
		const int sample_x = dir_horizontal ? centerline_x + axial : centerline_x;
		const int sample_z = dir_horizontal ? centerline_z : centerline_z + axial;
		raw[static_cast<std::size_t>(i)] = perpendicular_median_raw(editor, sample_x,
				sample_z, centerline_x, centerline_z, block_range, dir_horizontal);
	}
	for (int i = 0; i < len; ++i) {
		std::array<double, 3> taps{raw[static_cast<std::size_t>(i)],
				raw[static_cast<std::size_t>(i + 1)],
				raw[static_cast<std::size_t>(i + 2)]};
		std::sort(taps.begin(), taps.end());
		out[static_cast<std::size_t>(i)] = taps[1];
	}
}

bool is_carriageway(const std::string &type)
{
	return type != "footway" && type != "path" && type != "steps" &&
		   type != "pedestrian" && type != "cycleway" && type != "bridleway" &&
		   type != "corridor" && type != "track" && type != "elevator" &&
		   type != "platform";
}

std::optional<std::string> surface_highway_type(const ProcessedWay &way)
{
	if (!way.tags.contains("highway"))
		return std::nullopt;
	const auto highway_type = way.tags.get("highway");
	// Piers may be tagged as footways, but their surface is a deck over water,
	// not a road surface that should suppress the water pass below it.
	if (way.tags.get("man_made") == "pier")
		return std::nullopt;
	if (highway_type == "street_lamp" || highway_type == "crossing" ||
			highway_type == "bus_stop" || way.tags.get("area") == "yes" ||
			way.tags.get("indoor") == "yes" || way.tags.get("aeroway") == "jet_bridge")
		return std::nullopt;
	if (below_street_level(way.tags))
		return std::nullopt;
	return highway_type;
}

bool below_street_level(const crate::tags_t &tags)
{
	const auto levels = tags.get("level");
	if (levels.empty())
		return false;
	std::size_t start = 0;
	while (start <= levels.size()) {
		const auto end = levels.find(';', start);
		const auto part = std::string_view(levels).substr(
				start, end == std::string::npos ? std::string::npos : end - start);
		const auto parsed = crate::strict_parse::f64(part);
		if (part.empty() || !parsed || !std::isfinite(*parsed) || *parsed >= 0.0)
			return false;
		if (end == std::string::npos)
			break;
		start = end + 1;
	}
	return true;
}

bool area_under_ground(const crate::tags_t &tags)
{
	const auto location = tags.get("location");
	const auto tunnel = tags.get("tunnel");
	if (location == "underground" || tunnel == "yes")
		return true;
	bool deep = false;
	if (tags.contains("level")) {
		deep = below_street_level(tags);
	} else if (const auto layer = crate::strict_parse::f64(tags.get("layer"))) {
		deep = *layer < 0.0;
	}
	if (!deep)
		return false;
	for (const auto key : {"indoor", "covered", "tunnel"}) {
		if (tags.contains(key) && tags.get(key) != "no")
			return true;
	}
	return false;
}

bool tunnel_renders_at_surface(
		const ProcessedWay &way, const world_editor::WorldEditor *editor, double scale)
{
	return !renders_as_highway_tunnel(way) ||
		   (way.tags.get("location") != "underground" && editor &&
				   !tunnel_bore_fits(*editor, way, scale));
}

bool is_pedestrian_way_tags(const crate::tags_t &tags)
{
	const auto highway = tags.get("highway");
	if (highway == "footway" || highway == "pedestrian" || highway == "steps")
		return true;
	const auto footway = tags.get("footway");
	// Match Rust's Some(v) check: a present-but-empty footway tag is still a
	// pedestrian-way hint; only the explicit negative value opts out.
	return tags.contains("footway") && footway != "no";
}

std::span<const crate::block_definitions::Block> pedestrian_paving_palette(
		const crate::tags_t &tags)
{
	if (!is_pedestrian_way_tags(tags))
		return {};
	const auto surface = tags.get("surface");
	static const std::vector<crate::block_definitions::Block> gray_concrete{
			crate::block_definitions::GRAY_CONCRETE};
	static const std::vector<crate::block_definitions::Block> setts{
			crate::block_definitions::COBBLED_DEEPSLATE};
	static const std::vector<crate::block_definitions::Block> wide_paving{
			crate::block_definitions::SMOOTH_STONE};
	const bool street = tags.get("highway") == "pedestrian";
	const bool area = tags.get("area") == "yes";
	if (tags.contains("surface")) {
		if (street && !area && surface == "sett")
			return setts;
		if (street || area) {
			const auto paving = square_paving(surface);
			return !paving.empty() ? paving
				   : street		   ? std::span<const Block>(wide_paving)
								   : std::span<const Block>{};
		}
	} else if (street) {
		return wide_paving;
	}
	const auto smooth_stone = sidewalk_paving_palette();
	if (!tags.contains("surface") && tags.get("footway") == "sidewalk")
		return smooth_stone;
	if (surface == "concrete" || surface == "concrete:plates" ||
			surface == "concrete:lanes" || surface == "paving_stones" ||
			surface == "sett" || surface == "paved" || surface == "cement")
		return smooth_stone;
	if (surface == "asphalt" || surface == "chipseal" || surface == "bitmac")
		return gray_concrete;
	return {};
}

bool is_walkway(const std::string &highway)
{
	return highway == "footway" || highway == "path" || highway == "cycleway" ||
		   highway == "bridleway" || highway == "pedestrian" || highway == "steps";
}

bool stamps_bridge_square(const ProcessedWay &way)
{
	const bool ring = way.nodes.size() > 2 && way.nodes.front().x == way.nodes.back().x &&
					  way.nodes.front().z == way.nodes.back().z;
	const auto highway = way.tags.get("highway");
	const bool stop_ring = ring && (highway == "platform" || highway == "bus_stop");
	return bridges::is_bridge_way(way) && !stop_ring && way.tags.get("area") != "yes";
}

std::optional<int> wall_core(
		const ProcessedWay &way, const std::string &highway, double scale)
{
	if (stamps_bridge_square(way) || way.tags.get("tunnel") == "building_passage")
		return std::nullopt;
	const int kerb = road_width::road_halves(highway, way.tags, scale).kerb;
	const int core = road_width::wall_half(highway, way.tags, scale);
	return core < kerb ? std::optional<int>(core) : std::nullopt;
}

std::optional<int> path_core_candidate(
		const ProcessedWay &way, const std::string &highway, double scale)
{
	if (wall_core(way, highway, scale) || stamps_bridge_square(way) ||
			way.tags.get("tunnel") == "building_passage" || !is_carriageway(highway) ||
			highway == "motorway" || highway == "motorway_link")
		return std::nullopt;
	const int kerb = road_width::road_halves(highway, way.tags, scale).kerb;
	const int lane_core = std::max(
			1, static_cast<int>(std::lround(
					   (road_markings::oneway_sign(highway, way.tags) != 0 ? 1.0 : 2.0) *
					   scale)));
	return lane_core < kerb ? std::optional<int>(lane_core) : std::nullopt;
}

bool is_mapped_path_way(const ProcessedWay &way, const std::string &highway)
{
	const auto alongside = way.tags.get("footway") == "sidewalk" ||
						   way.tags.get("cycleway") == "sidewalk" ||
						   way.tags.get("path") == "sidewalk" ||
						   way.tags.get("is_sidepath") == "yes";
	if (is_carriageway(highway) || !alongside || bridges::is_bridge_way(way) ||
			(way.tags.contains("tunnel") && way.tags.get("tunnel") != "no"))
		return false;
	for (const auto key : {"layer", "level"}) {
		if (const auto it = way.tags.find(key); it != way.tags.end()) {
			const auto level = strict_parse::f64(it->second);
			if (!level || *level != 0.0)
				return false;
		}
	}
	return true;
}

bool sidewalks_run_along(const ProcessedWay &way, int core, int kerb,
		const std::function<bool(int, int)> &on_path)
{
	std::uint32_t samples = 0;
	std::uint32_t hits = 0;
	for (std::size_t i = 1; i < way.nodes.size(); ++i) {
		const auto &a = way.nodes[i - 1];
		const auto &b = way.nodes[i];
		const double ax = static_cast<double>(a.x) + 0.5;
		const double az = static_cast<double>(a.z) + 0.5;
		const double dx = static_cast<double>(b.x - a.x);
		const double dz = static_cast<double>(b.z - a.z);
		const double length = std::hypot(dx, dz);
		if (length < 1.0)
			continue;
		const double ux = dx / length;
		const double uz = dz / length;
		for (int t = 0; t < static_cast<int>(length); t += 2) {
			const double px = ax + ux * t;
			const double pz = az + uz * t;
			++samples;
			bool found = false;
			for (const double side : {-1.0, 1.0}) {
				for (int offset = core + 1; offset <= kerb; ++offset) {
					const double distance = offset * side;
					if (on_path(static_cast<int>(std::floor(px - uz * distance)),
								static_cast<int>(std::floor(pz + ux * distance)))) {
						found = true;
						break;
					}
				}
				if (found)
					break;
			}
			hits += static_cast<std::uint32_t>(found);
		}
	}
	return hits >= 3 && hits * 4 >= samples;
}

std::optional<int> kept_core(const ProcessedWay &way, const std::string &highway,
		double scale, bool narrow_to_paths, const std::function<bool(int, int)> &on_path)
{
	if (const auto core = wall_core(way, highway, scale))
		return core;
	if (!narrow_to_paths)
		return std::nullopt;
	const auto candidate = path_core_candidate(way, highway, scale);
	if (!candidate)
		return std::nullopt;
	const int kerb = road_width::road_halves(highway, way.tags, scale).kerb;
	return sidewalks_run_along(way, *candidate, kerb, on_path) ? candidate : std::nullopt;
}

bool paves_like_road(const std::string &highway, const crate::tags_t &tags)
{
	if (highway == "pedestrian")
		return true;
	const auto crossing = tags.get("crossing");
	if (tags.contains("crossing") && crossing != "no")
		return true;
	for (const auto key : {"footway", "cycleway", "path"})
		if (tags.get(key) == "crossing")
			return true;
	return tags.get("footway") == "access_aisle";
}

std::span<const crate::block_definitions::Block> car_free_paving(
		const std::string &highway, const crate::tags_t &tags)
{
	using namespace crate::block_definitions;
	if (!is_walkway(highway) || paves_like_road(highway, tags) ||
			tags.get("area") == "yes")
		return {};
	std::string surface = tags.get("surface");
	if (!tags.contains("surface")) {
		if (highway == "cycleway")
			surface = "asphalt";
		else if ((highway == "footway" || highway == "steps") &&
				 tags.get("footway") != "sidewalk")
			surface = "asphalt";
		else
			return {};
	}
	static const std::vector<Block> path_asphalt{POLISHED_ANDESITE};
	const auto smooth_stone = sidewalk_paving_palette();
	if (surface == "asphalt" || surface == "chipseal" || surface == "bitmac")
		return path_asphalt;
	if (surface == "concrete" || surface == "concrete:plates" ||
			surface == "concrete:lanes" || surface == "paving_stones" ||
			surface == "sett" || surface == "paved" || surface == "cement")
		return smooth_stone;
	return {};
}

std::span<const crate::block_definitions::Block> surface_palette_view(
		const std::string &highway, const crate::tags_t &tags)
{
	if (highway == "construction") {
		static const std::vector<crate::block_definitions::Block> construction_bed{
				crate::block_definitions::COARSE_DIRT, crate::block_definitions::GRAVEL,
				crate::block_definitions::DIRT};
		return construction_bed;
	}
	if (highway == "cycleway")
		if (const auto blocks = crate::surfaces::cycleway_palette(tags); !blocks.empty())
			return blocks;
	if (const auto blocks = car_free_paving(highway, tags); !blocks.empty())
		return blocks;
	if (const auto blocks = pedestrian_paving_palette(tags); !blocks.empty())
		return blocks;
	const auto surface = tags.get("surface");
	if (surface == "sett") {
		static const std::vector<crate::block_definitions::Block> setts{
				crate::block_definitions::COBBLED_DEEPSLATE};
		return setts;
	}
	if (const auto blocks = crate::surfaces::get_blocks_for_surface(surface);
			!blocks.empty())
		return blocks;
	if (highway == "raceway")
		if (const auto palette = raceways::unsurfaced_palette(tags); !palette.empty())
			return palette;
	if (highway == "footway" || highway == "pedestrian" || highway == "steps") {
		static const std::vector<crate::block_definitions::Block> gray_concrete{
				crate::block_definitions::GRAY_CONCRETE};
		return gray_concrete;
	}
	if (highway == "path" || highway == "bridleway") {
		static const std::vector<crate::block_definitions::Block> dirt_path{
				crate::block_definitions::DIRT_PATH};
		return dirt_path;
	}
	if (highway == "escape") {
		static const std::vector<crate::block_definitions::Block> sand{
				crate::block_definitions::SAND};
		return sand;
	}
	return default_road_mix();
}

struct LaneLine
{
	float offset;
	bool solid;
	crate::block_definitions::Block block;
	bool centre;
};

int highway_default_lanes(const std::string &highway)
{
	return highway == "motorway" || highway == "primary" || highway == "trunk" ||
						   highway == "secondary" || highway == "tertiary"
				   ? 2
				   : 1;
}

int lane_marking_count(const std::string &highway, const crate::tags_t &tags)
{
	if (highway == "construction")
		return 1;
	const auto marked = tags.get("lane_markings");
	if (marked == "no" || (highway == "raceway" && marked != "yes"))
		return 1;
	const auto parsed_lanes = crate::strict_parse::i32(tags.get("lanes"));
	int lanes = 1;
	if (parsed_lanes) {
		lanes = std::clamp(*parsed_lanes, 1, 16);
	} else {
		const auto junction = tags.get("junction");
		if (junction == "roundabout" || junction == "circular")
			lanes = 1;
		else
			lanes = highway_default_lanes(highway);
	}
	const bool minor = highway == "residential" || highway == "living_street" ||
					   highway == "service" || highway == "track";
	if (minor && lanes < 3 && marked != "yes")
		return 1;
	return lanes;
}

bool is_roundabout(const crate::tags_t &tags)
{
	const auto junction = tags.get("junction");
	return junction == "roundabout" || junction == "circular";
}

int oneway_sign(const std::string &highway, const crate::tags_t &tags)
{
	const auto value = tags.get("oneway");
	if (value == "yes" || value == "true" || value == "1")
		return 1;
	if (value == "-1" || value == "reverse")
		return -1;
	if (value == "no" || value == "false" || value == "0" || value == "reversible" ||
			value == "alternating")
		return 0;
	return is_roundabout(tags) || highway == "motorway" || highway == "motorway_link" ? 1
																					  : 0;
}

std::vector<LaneLine> lane_lines(const std::string &highway, const crate::tags_t &tags,
		int block_range, const crate::road_markings::RoadMarkingIndex &markings,
		RoadDetail detail)
{
	const int lanes = lane_marking_count(highway, tags);
	if (lanes < 2)
		return {};
	const float width = static_cast<float>(2 * block_range + 1);
	const float lane_width = width / lanes;
	const bool two_way = oneway_sign(highway, tags) == 0;
	auto parse = [&](const char *key) -> std::optional<int> {
		return crate::strict_parse::i32(tags.get(key));
	};
	const int both = std::max(0, parse("lanes:both_ways").value_or(0));
	std::vector<int> separators;
	if (two_way) {
		if (const auto fw = parse("lanes:forward"), bw = parse("lanes:backward");
				fw && bw) {
			const int left = markings.drives_on_left ? *fw : *bw;
			if (*fw + *bw + both == lanes && left > 0 && left + both < lanes)
				for (int i = left; i <= left + both; ++i)
					separators.push_back(i);
		} else if ((lanes - both) % 2 == 0 && lanes > both + 1) {
			const int left = (lanes - both) / 2;
			for (int i = left; i <= left + both; ++i)
				separators.push_back(i);
		}
	}
	auto at = [&](int lane) { return lane * lane_width - width / 2.0f; };
	const bool double_yellow =
			markings.yellow_centre && separators.size() == 1 && lane_width >= 3.5f;
	std::vector<LaneLine> result;
	auto append_centre = [&](int lane) {
		const bool solid = lanes >= 4 || markings.yellow_centre;
		const auto block = markings.yellow_centre
								   ? crate::block_definitions::YELLOW_CONCRETE
								   : crate::block_definitions::WHITE_CONCRETE;
		if (double_yellow) {
			result.push_back({at(lane) - 1.0f, solid, block, true});
			result.push_back({at(lane) + 1.0f, solid, block, true});
		} else {
			result.push_back({at(lane), solid, block, true});
		}
	};
	auto apply_detail = [&] {
		const int road_width = static_cast<int>(width);
		const bool oneway = oneway_sign(highway, tags) != 0;
		result.erase(std::remove_if(result.begin(), result.end(),
							 [&](const LaneLine &line) {
								 return !road_detail::keeps_lane_line(detail, highway,
										 tags, road_width, line.centre, oneway);
							 }),
				result.end());
	};
	if (width + 1.0f < 3.0f * lanes) {
		for (const auto lane : separators)
			append_centre(lane);
		apply_detail();
		return result;
	}
	for (int lane = 1; lane < lanes; ++lane) {
		if (std::find(separators.begin(), separators.end(), lane) != separators.end()) {
			append_centre(lane);
		} else {
			result.push_back(
					{at(lane), false, crate::block_definitions::WHITE_CONCRETE, false});
		}
	}
	apply_detail();
	return result;
}

bool fast_road(const std::string &highway, const crate::tags_t &tags)
{
	if (highway == "motorway" || highway == "trunk" || highway == "motorway_link" ||
			highway == "trunk_link")
		return true;
	const auto speed = tags.get("maxspeed");
	std::size_t digits = 0;
	while (digits < speed.size() && static_cast<unsigned char>(speed[digits]) >= '0' &&
			static_cast<unsigned char>(speed[digits]) <= '9')
		++digits;
	if (digits) {
		try {
			double kmh = std::stod(speed.substr(0, digits));
			if (speed.find("mph") != std::string::npos)
				kmh *= 1.609;
			return kmh >= 70.0;
		} catch (...) {
		}
	}
	if (speed == "none")
		return true;
	for (const auto key :
			{"maxspeed", "maxspeed:type", "source:maxspeed", "zone:traffic"}) {
		const auto value = tags.get(key);
		if (value.find("rural") != std::string::npos ||
				value.find("motorway") != std::string::npos ||
				value.find("nsl") != std::string::npos)
			return true;
	}
	return false;
}

int node_feature_base_y(const crate::world_editor::WorldEditor &editor,
		const crate::bridges::BridgeSurfaceMap &bridge_surface,
		const std::unordered_map<std::string, std::string> &tags, int x, int z,
		int bridge_radius = 0)
{
	bool layered = false;
	if (tags.find("indoor") == tags.end() || tags.at("indoor") != "yes") {
		if (const auto it = tags.find("layer"); it != tags.end()) {
			layered = crate::strict_parse::i32(it->second).value_or(0) > 0;
		}
	}
	if (layered) {
		if (const auto deck = bridge_surface.nearest_deck_cell(
					x, z, std::max(1, bridge_radius)))
			return deck->second;
	} else if (const auto deck = bridge_surface.nearby_deck_y(x, z, bridge_radius)) {
		return *deck;
	}
	return editor.get_absolute_y(x, 0, z);
}

void place_way_lamps(crate::world_editor::WorldEditor &editor,
		const crate::osm_parser::ProcessedWay &way, int block_range,
		const crate::RoadMaskBitmap &road_mask)
{
	using namespace crate::block_definitions;
	constexpr std::size_t interval = 25;
	const auto inferred_lamp_cover =
			[&editor](int x, int z, int base) -> std::optional<std::vector<Block>> {
		if (editor.on_wall_footprint(x, z) || editor.is_barrier(x, z) ||
				editor.on_rail_bed(x, z) || editor.station_on_platform(x, z) ||
				base > editor.writable_y_bounds().second - 6)
			return std::nullopt;
		std::vector<Block> cover(6, AIR);
		const std::vector<Block> paving{GRAY_CONCRETE, LIGHT_GRAY_CONCRETE,
				POLISHED_ANDESITE, SMOOTH_STONE, STONE, STONE_BRICKS, BRICK, GRAVEL,
				COBBLED_DEEPSLATE, DIRT_PATH};
		const auto &plants = crate::ground_decoration::loose_plant_blocks();
		for (std::size_t i = 0; i < cover.size(); ++i) {
			const int y = base + 1 + static_cast<int>(i);
			if (editor.cell_has_frame(x, y, z) || (editor.in_door_way(x, z) && [&] {
					const std::vector<Block> doors{OAK_DOOR, OAK_DOOR_UPPER,
							DARK_OAK_DOOR_LOWER, DARK_OAK_DOOR_UPPER, SPRUCE_DOOR_LOWER,
							SPRUCE_DOOR_UPPER, BIRCH_DOOR, IRON_DOOR, CRIMSON_DOOR,
							WAXED_EXPOSED_COPPER_DOOR};
					for (int dz = -1; dz <= 1; ++dz)
						for (int dx = -1; dx <= 1; ++dx) {
							const auto block =
									editor.get_block_absolute(x + dx, y, z + dz);
							if (block && std::find(doors.begin(), doors.end(), *block) !=
												 doors.end())
								return true;
						}
					return false;
				}()))
				return std::nullopt;
			const auto existing = editor.get_block_absolute(x, y, z);
			if (!existing)
				continue;
			if (i == 0 &&
					std::find(paving.begin(), paving.end(), *existing) != paving.end())
				continue;
			const bool loose_plant =
					std::find(plants.begin(), plants.end(), *existing) != plants.end() &&
					*existing != CACTUS && *existing != PUMPKIN;
			if (*existing == AIR || *existing == SNOW_LAYER || loose_plant ||
					*existing == CHERRY_LEAVES || *existing == MANGROVE_LEAVES) {
				cover[i] = *existing;
				continue;
			}
			return std::nullopt;
		}
		return cover;
	};
	const auto place_street_lamp = [&editor, &inferred_lamp_cover](
										   int x, int z, int base, bool inferred) {
		const std::optional<std::vector<Block>> lamp_blocks{
				std::vector<Block>{REDSTONE_LAMP}};
		for (int dz = -3; dz <= 3; ++dz)
			for (int dx = -3; dx <= 3; ++dx)
				for (int y = base + 2; y <= base + 9; ++y)
					if (editor.check_for_block_absolute(
								x + dx, y, z + dz, lamp_blocks, std::nullopt))
						return true;
		std::optional<std::vector<Block>> cover;
		if (inferred) {
			cover = inferred_lamp_cover(x, z, base);
			if (!cover)
				return false;
		}
		editor.register_lamp(x, z);
		editor.set_block_absolute(SMOOTH_STONE, x, base + 1, z, std::nullopt, cover);
		for (int dy = 2; dy <= 4; ++dy)
			editor.set_block_absolute(
					STONE_BRICK_WALL, x, base + dy, z, std::nullopt, cover);
		editor.set_block_with_properties_absolute(
				BlockWithProperties{
						REDSTONE_LAMP, BlockWithProperties::Properties{{"lit", "true"}}},
				x, base + 5, z, std::nullopt, cover);
		editor.set_block_absolute(IRON_TRAPDOOR, x, base + 6, z, std::nullopt, cover);
		return true;
	};
	std::size_t tds = 0;
	int side = 1;
	for (std::size_t i = 1; i < way.nodes.size(); ++i) {
		const auto &a = way.nodes[i - 1];
		const auto &b = way.nodes[i];
		const int dx = b.x - a.x, dz = b.z - a.z;
		const double length =
				std::hypot(static_cast<double>(dx), static_cast<double>(dz));
		if (length == 0.0)
			continue;
		const int px = static_cast<int>(std::round(-static_cast<double>(dz) / length));
		const int pz = static_cast<int>(std::round(static_cast<double>(dx) / length));
		for (const auto &[x, y, z] :
				crate::bresenham::bresenham_line(a.x, 0, a.z, b.x, 0, b.z)) {
			(void)y;
			if (tds > 0 && tds % interval == 0) {
				bool attempted = false;
				for (const int candidate_side : {side, -side}) {
					const int lx = x + px * (block_range + 2) * candidate_side;
					const int lz = z + pz * (block_range + 2) * candidate_side;
					if (road_mask.contains(lx, lz) || editor.is_lc_water(lx, lz))
						continue;
					if (attempted && (editor.in_door_way(lx, lz) ||
											 editor.keeps_a_pit(lx, lz,
													 [&](int x, int z) {
														 return road_mask.contains(x, z);
													 }) ||
											 [&] {
												 for (int dz = -1; dz <= 1; ++dz)
													 for (int dx = -1; dx <= 1; ++dx)
														 if (editor.on_wall_footprint(
																	 lx + dx, lz + dz))
															 return true;
												 return false;
											 }()))
						continue;
					attempted = true;
					const int base = editor.get_absolute_y(lx, 0, lz);
					if (place_street_lamp(lx, lz, base, true))
						break;
				}
				if (attempted)
					side = -side;
			}
			++tds;
		}
	}
}

void drop_lamps_in_water(crate::world_editor::WorldEditor &editor)
{
	using namespace crate::block_definitions;
	const std::vector<Block> parts{
			SMOOTH_STONE, STONE_BRICK_WALL, REDSTONE_LAMP, IRON_TRAPDOOR};
	for (const auto &[x, z] : editor.take_lamps()) {
		const auto is = [&](int y, std::initializer_list<Block> blocks) {
			return editor.check_for_block_absolute(x, y, z,
					std::optional<std::vector<Block>>{std::vector<Block>(blocks)},
					std::nullopt);
		};
		const int ground = editor.get_ground_level(x, z);
		std::optional<int> head;
		for (int y = ground + 2; y <= ground + 12; ++y)
			if (is(y, {REDSTONE_LAMP}) && is(y - 1, {STONE_BRICK_WALL})) {
				head = y;
				break;
			}
		if (!head)
			continue;
		int foot = *head - 1;
		while (foot > *head - 4 && is(foot - 1, {STONE_BRICK_WALL, SMOOTH_STONE}))
			--foot;
		if (!is(foot - 1, {WATER}))
			continue;
		for (int y = foot; y <= *head + 1; ++y)
			editor.set_block_absolute(AIR, x, y, z, parts, std::nullopt);
	}
}

HighwayConnectivity build_highway_connectivity_map(
		const std::vector<crate::osm_parser::ProcessedElement> &elements, double scale)
{
	HighwayConnectivity connectivity;
	std::vector<std::uint64_t> points;
	std::vector<std::uint64_t> own;
	for (const auto &element : elements) {
		if (element.is_way()) {
			const crate::osm_parser::ProcessedWay &way = element.as_way();
			auto it_highway = way.tags.find("highway");
			if (it_highway != way.tags.end()) {
				int layer_value = 0;
				auto it_layer = way.tags.find("layer");
				if (it_layer != way.tags.end())
					layer_value = crate::strict_parse::i32(it_layer->second).value_or(0);
				// Treat negative layers as ground level (0) for connectivity
				if (layer_value < 0) {
					layer_value = 0;
				}
				if (!way.nodes.empty()) {
					const crate::osm_parser::ProcessedNode &start_node =
							way.nodes.front();
					const crate::osm_parser::ProcessedNode &end_node = way.nodes.back();
					std::pair<int, int> start_coord = {start_node.x, start_node.z};
					std::pair<int, int> end_coord = {end_node.x, end_node.z};
					connectivity.ends[start_coord].push_back(layer_value);
					connectivity.ends[end_coord].push_back(layer_value);
				}
				own.clear();
				own.reserve(way.nodes.size());
				for (const auto &node : way.nodes)
					own.push_back((std::uint64_t(std::uint32_t(node.x)) << 32) |
								  std::uint32_t(node.z));
				std::sort(own.begin(), own.end());
				own.erase(std::unique(own.begin(), own.end()), own.end());
				points.insert(points.end(), own.begin(), own.end());
			}
		}
	}
	std::sort(points.begin(), points.end());
	for (std::size_t i = 1; i < points.size(); ++i)
		if (points[i - 1] == points[i])
			connectivity.shared.push_back(points[i]);
	connectivity.shared.erase(
			std::unique(connectivity.shared.begin(), connectivity.shared.end()),
			connectivity.shared.end());
	std::unordered_map<std::uint64_t, std::pair<std::uint32_t, int>> arms;
	for (const auto &element : elements) {
		if (!element.is_way())
			continue;
		const auto &way = element.as_way();
		if (way.nodes.empty())
			continue;
		const auto type = surface_highway_type(way);
		if (!type || !is_carriageway(*type))
			continue;
		const int half = highway_block_range(*type, way.tags, scale);
		const std::size_t last = way.nodes.size() - 1;
		for (std::size_t i = 0; i < way.nodes.size(); ++i) {
			const auto &node = way.nodes[i];
			const auto packed =
					(std::uint64_t(std::uint32_t(node.x)) << 32) | std::uint32_t(node.z);
			auto &entry = arms[packed];
			entry.first += (i == 0 || i == last) ? 1u : 2u;
			entry.second = std::max(entry.second, half + 1);
		}
	}
	for (const auto &[packed, data] : arms)
		if (data.first >= 3)
			connectivity.reach.emplace(packed, data.second);
	return connectivity;
}

void plan_highway_continuations(HighwayConnectivity &connectivity,
		const std::vector<crate::osm_parser::ProcessedElement> &elements,
		const crate::world_editor::WorldEditor &editor, const TunnelPortalMap &portals,
		const crate::bridges::BridgeStructureMap &bridges, double scale)
{
	struct End
	{
		const ProcessedWay *way = nullptr;
		bool last = false;
		std::pair<int, int> next{};
		int half = 0;
	};
	std::unordered_map<std::pair<int, int>, std::vector<End>, PairHash> ends;
	for (const auto &element : elements) {
		if (!element.is_way())
			continue;
		const auto &way = element.as_way();
		const auto type = surface_highway_type(way);
		if (!type || !is_carriageway(*type) || way.nodes.size() < 2 ||
				!crate::element_processing::public_space::at_grade(way) ||
				bridges.lookup_ramp(way.id) || portals.approach(way.id))
			continue;
		const auto n = way.nodes.size();
		const int half = highway_block_range(*type, way.tags, scale);
		for (const auto [i, j] :
				{std::pair<std::size_t, std::size_t>{0, 1}, {n - 1, n - 2}}) {
			const auto &node = way.nodes[i];
			const auto &next_node = way.nodes[j];
			const std::pair tip{node.x, node.z};
			const std::pair next{next_node.x, next_node.z};
			const int margin = half + 1;
			const bool on_seam =
					connectivity.area &&
					(tip.first <= connectivity.area->min_x() + margin ||
							tip.second <= connectivity.area->min_z() + margin ||
							tip.first >= connectivity.area->max_x() - margin ||
							tip.second >= connectivity.area->max_z() - margin);
			const auto found = connectivity.ends.find(tip);
			if (tip == next || on_seam || found == connectivity.ends.end() ||
					found->second.size() < 2 ||
					!connectivity.is_shared(tip.first, tip.second) ||
					bridges.landing_y(tip.first, tip.second) || portals.is_open_end(tip))
				continue;
			ends[tip].push_back(End{&way, i != 0, next, half});
		}
	}
	for (const auto &[tip, arms] : ends) {
		if (arms.size() != 2)
			continue;
		const auto direction = [&](const End &end) {
			return std::pair<double, double>{
					static_cast<double>(end.next.first - tip.first),
					static_cast<double>(end.next.second - tip.second)};
		};
		const auto [ax, az] = direction(arms[0]);
		const auto [bx, bz] = direction(arms[1]);
		const double dot = ax * bx + az * bz;
		if (arms[0].way->id == arms[1].way->id || dot >= 0.0 ||
				dot * dot < 0.75 * (ax * ax + az * az) * (bx * bx + bz * bz))
			continue;
		for (const auto &[a, b] :
				{std::pair<const End *, const End *>{&arms[0], &arms[1]},
						{&arms[1], &arms[0]}}) {
			const auto [dx, dz] = direction(*b);
			const double t = static_cast<double>(a->half + 1) /
							 std::max(std::abs(dx), std::abs(dz));
			const int x = tip.first + static_cast<int>(std::lround(t * dx));
			const int z = tip.second + static_cast<int>(std::lround(t * dz));
			if (std::abs(terrain_exact(editor, x, z) -
						 terrain_exact(editor, tip.first, tip.second)) < 1.0)
				continue;
			auto levels = at_grade_profile(
					editor, *b->way, b->half, connectivity, portals, bridges);
			if (b->last)
				std::reverse(levels.begin(), levels.end());
			const auto count = std::min<std::size_t>(
					levels.size(), static_cast<std::size_t>(std::max(a->half, 0)) + 2);
			levels.resize(count);
			if (levels.empty() || std::none_of(levels.begin(), levels.end(), [&](int y) {
					return std::abs(y - levels.front()) > 1;
				}))
				continue;
			connectivity.continuations[a->way->id][static_cast<std::size_t>(a->last)] =
					HighwayConnectivity::EndGrade{tip, b->next, std::move(levels)};
		}
	}
}

void add_highway_support_pillar(crate::world_editor::WorldEditor &editor, int x,
		int highway_y, int z, int dx, int dz, int /*_block_range*/)
{
	using crate::block_definitions::STONE_BRICKS;
	if (dx == 0 && dz == 0 && ((x + z) % 8) == 0) {
		for (int y = 1; y < highway_y; ++y) {
			editor.set_block(STONE_BRICKS, x, y, z,
					std::optional<std::vector<crate::block_definitions::Block>>(),
					std::optional<std::vector<crate::block_definitions::Block>>());
		}
		for (int base_dx = -1; base_dx <= 1; ++base_dx) {
			for (int base_dz = -1; base_dz <= 1; ++base_dz) {
				editor.set_block(STONE_BRICKS, x + base_dx, 0, z + base_dz,
						std::optional<std::vector<crate::block_definitions::Block>>(),
						std::optional<std::vector<crate::block_definitions::Block>>());
			}
		}
	}
}

// Add support pillars for bridges using absolute Y coordinates
// Pillars extend from ground level up to the bridge deck
void add_highway_support_pillar_absolute(crate::world_editor::WorldEditor &editor, int x,
		int bridge_deck_y, int z, int dx, int dz, int /*_block_range*/)
{
	using crate::block_definitions::STONE_BRICKS;
	if (dx == 0 && dz == 0 && ((x + z) % 8) == 0) {
		// Get the actual ground level at this position
		int ground_y = 0;
		auto *ground = editor.get_ground();
		if (ground) {
			ground_y = ground->level(crate::coordinate_system::cartesian::XZPoint(x, z));
		}

		// Add pillar from ground up to bridge deck
		// Only if the bridge is actually above the ground
		if (bridge_deck_y > ground_y) {
			for (int y = ground_y + 1; y < bridge_deck_y; ++y) {
				editor.set_block_absolute(STONE_BRICKS, x, y, z,
						std::optional<std::vector<crate::block_definitions::Block>>(),
						std::optional<std::vector<crate::block_definitions::Block>>());
			}

			// Add pillar base at ground level
			for (int base_dx = -1; base_dx <= 1; ++base_dx) {
				for (int base_dz = -1; base_dz <= 1; ++base_dz) {
					editor.set_block_absolute(STONE_BRICKS, x + base_dx, ground_y,
							z + base_dz,
							std::optional<std::vector<crate::block_definitions::Block>>(),
							std::optional<
									std::vector<crate::block_definitions::Block>>());
				}
			}
		}
	}
}

bool should_add_slope_at_node(const crate::osm_parser::ProcessedNode &node,
		int current_layer, const HighwayConnectivity &highway_connectivity)
{
	std::pair<int, int> node_coord = {node.x, node.z};
	if (highway_connectivity.empty()) {
		return current_layer != 0;
	}
	auto it = highway_connectivity.ends.find(node_coord);
	if (it != highway_connectivity.ends.end()) {
		const std::vector<int> &connected_layers = it->second;
		std::size_t same_layer_count = 0;
		for (int layer : connected_layers) {
			if (layer == current_layer) {
				++same_layer_count;
			}
		}
		if (same_layer_count <= 1) {
			return current_layer != 0;
		}
		return false;
	} else {
		return current_layer != 0;
	}
}

std::size_t calculate_way_length(const crate::osm_parser::ProcessedWay &way)
{
	std::size_t total_length = 0;
	const crate::osm_parser::ProcessedNode *prev = nullptr;
	for (const auto &node : way.nodes) {
		if (prev != nullptr) {
			int dx = (node.x - prev->x);
			int dz = (node.z - prev->z);
			double seg = std::sqrt(static_cast<double>(dx * dx + dz * dz));
			total_length += static_cast<std::size_t>(seg);
		}
		prev = &node;
	}
	return total_length;
}

std::size_t calculate_total_bresenham_length(const crate::osm_parser::ProcessedWay &way)
{
	if (way.nodes.size() < 2) {
		return 0;
	}
	std::size_t total_length = 1;
	for (std::size_t i = 1; i < way.nodes.size(); ++i) {
		const auto &prev = way.nodes[i - 1];
		const auto &cur = way.nodes[i];
		total_length += static_cast<std::size_t>(
				std::max(std::abs(cur.x - prev.x), std::abs(cur.z - prev.z)));
	}
	return total_length;
}

std::vector<std::pair<int, int>> stair_fill_cells(
		std::pair<int, int> prev, std::pair<int, int> curr)
{
	std::vector<std::pair<int, int>> cells;
	int x = prev.first;
	int z = prev.second;
	while (x != curr.first || z != curr.second) {
		if (x != curr.first) {
			x += (curr.first - x) > 0 ? 1 : -1;
			cells.emplace_back(x, z);
		}
		if (z != curr.second) {
			z += (curr.second - z) > 0 ? 1 : -1;
			cells.emplace_back(x, z);
		}
	}
	if (cells.empty()) {
		cells.push_back(curr);
	}
	return cells;
}

int highway_block_range(const std::string &highway_type,
		const std::unordered_map<std::string, std::string> &tags, double scale)
{
	return road_width::road_halves(highway_type, tags, scale).kerb;
}

int calculate_point_elevation(std::size_t distance, std::size_t total_distance,
		int base_elevation, bool needs_start_slope, bool needs_end_slope,
		std::size_t slope_length)
{
	const auto ramp = [&](std::size_t d) {
		return std::min(static_cast<float>(d) / static_cast<float>(std::max<std::size_t>(
														1, slope_length)),
				1.0f);
	};
	float share = 1.0f;
	if (needs_start_slope)
		share = std::min(share, ramp(distance));
	if (needs_end_slope)
		share = std::min(
				share, ramp(total_distance > distance ? total_distance - distance : 0));
	return rust_numeric::round_i32(
			static_cast<double>(static_cast<float>(base_elevation) * share));
}

void generate_highways_internal(crate::world_editor::WorldEditor &editor,
		const crate::osm_parser::ProcessedElement &element, const crate::args::Args &args,
		const HighwayConnectivity &highway_connectivity,
		const crate::FloodFillCache *flood_fill_cache,
		const std::optional<std::chrono::duration<double>> &floodfill_timeout,
		const crate::RoadMaskBitmap &road_mask,
		const crate::bridges::BridgeStructureMap &bridge_structures,
		const crate::bridges::BridgeSurfaceMap &bridge_surface,
		const TunnelPortalMap &tunnel_portals,
		const crate::road_markings::RoadMarkingIndex &markings,
		const crate::CoordinateBitmap *tunnel_footprint,
		const crate::CoordinateBitmap *building_footprints,
		const crate::CoordinateBitmap *wall_footprints, std::vector<RoadStep> *road_steps)
{
	using crate::block_definitions::BLACK_WOOL;
	using crate::block_definitions::Block;
	using crate::block_definitions::COBBLESTONE_WALL;
	using crate::block_definitions::GLOWSTONE;
	using crate::block_definitions::GREEN_WOOL;
	using crate::block_definitions::IRON_BARS;
	using crate::block_definitions::LIGHT_GRAY_WALL_BANNER;
	using crate::block_definitions::OAK_FENCE;
	using crate::block_definitions::RED_WOOL;
	using crate::block_definitions::WHITE_WOOL;
	using crate::block_definitions::YELLOW_WOOL;
	(void)COBBLESTONE_WALL;
	(void)IRON_BARS;
	(void)BLACK_WOOL;
	(void)LIGHT_GRAY_WALL_BANNER;
	(void)OAK_FENCE;
	(void)GLOWSTONE;
	(void)GREEN_WOOL;
	(void)YELLOW_WOOL;
	(void)RED_WOOL;
	(void)WHITE_WOOL;

	auto it_highway = element.tags().find("highway");
	std::string fallback_highway_type;
	if (it_highway == element.tags().end()) {
		const auto crossing = element.tags().find("crossing");
		if (!element.is_node() || crossing == element.tags().end() ||
				crossing->second != "traffic_signals")
			return;
		// Rust sends signalised crossings through the highway processor even
		// when OSM omits highway=crossing on the node.
		fallback_highway_type = "crossing";
	}
	const std::string &highway_type = it_highway == element.tags().end()
											  ? fallback_highway_type
											  : it_highway->second;
	auto protected_surface_blocks = road_protected_surfaces();
	if (highway_type == "cycleway" && element.is_way() &&
			!crate::surfaces::cycleway_palette(element.as_way()).empty()) {
		protected_surface_blocks = cycleway_protected_surfaces();
	}
	const std::optional<std::vector<crate::block_definitions::Block>> protected_surfaces{
			std::move(protected_surface_blocks)};
	const std::optional<std::vector<crate::block_definitions::Block>>
			over_asphalt_protected_surfaces{cycleway_protected_surfaces()};

	if (highway_type == "street_lamp") {
		if (element.is_node()) {
			int x = element.as_node().x;
			int z = element.as_node().z;
			const auto &tags = element.tags();
			const auto indoor = tags.find("indoor");
			const auto layer = tags.find("layer");
			const bool layered = (indoor == tags.end() || indoor->second != "yes") &&
								 layer != tags.end() &&
								 crate::strict_parse::i32(layer->second).value_or(0) > 0;
			std::optional<int> curb_y;
			if (!bridge_surface.contains(x, z) &&
					(layered || editor.is_mapped_water(x, z))) {
				if (const auto railing = bridge_surface.nearest_railing(
							x, z, LAYERED_LAMP_DECK_REACH)) {
					x = railing->first.first;
					z = railing->first.second;
					curb_y = railing->second;
				} else if (const auto deck = bridge_surface.nearest_deck_cell(
								   x, z, LAYERED_LAMP_DECK_REACH)) {
					x = deck->first.first;
					z = deck->first.second;
				}
			}
			const int base = curb_y.value_or(
					node_feature_base_y(editor, bridge_surface, element.tags(), x, z));
			const std::optional<std::vector<Block>> lamp_blocks{
					std::vector<Block>{crate::block_definitions::REDSTONE_LAMP}};
			bool crowded = false;
			for (int dz = -3; dz <= 3 && !crowded; ++dz)
				for (int dx = -3; dx <= 3 && !crowded; ++dx)
					for (int y = base + 2; y <= base + 9; ++y)
						if (editor.check_for_block_absolute(
									x + dx, y, z + dz, lamp_blocks, std::nullopt)) {
							crowded = true;
							break;
						}
			if (crowded)
				return;
			editor.set_block_absolute(crate::block_definitions::COBBLESTONE_WALL, x,
					base + 1, z, std::optional<std::vector<Block>>(),
					std::optional<std::vector<Block>>());
			for (int dy = 2; dy <= 4; ++dy) {
				editor.set_block_absolute(crate::block_definitions::STREETS_POLE, x,
						base + dy, z, std::optional<std::vector<Block>>(),
						std::optional<std::vector<Block>>());
			}
			editor.set_block_absolute(crate::block_definitions::EARTH_STREET_LAMP, x,
					base + 5, z, std::optional<std::vector<Block>>(),
					std::optional<std::vector<Block>>());
		}
		return;
	} else if (highway_type == "crossing" || highway_type == "traffic_signals") {
		auto it_crossing = element.tags().find("crossing");
		if (highway_type == "traffic_signals" ||
				(it_crossing != element.tags().end() &&
						it_crossing->second == "traffic_signals")) {
			if (element.is_node()) {
				const auto &signal_node = element.as_node();
				if (editor.traffic_signal_index) {
					editor.traffic_signal_index->place_node(
							editor, signal_node, [&](int px, int pz) {
								return node_feature_base_y(editor, bridge_surface,
										element.tags(), px, pz, 1);
							});
					return;
				}
				int x = element.as_node().x;
				int z = element.as_node().z;
				const int head_base =
						node_feature_base_y(editor, bridge_surface, element.tags(), x, z);
				auto set_block = [&](const Block &block, int bx, int by, int bz) {
					editor.set_block_absolute(block, bx, by, bz,
							std::optional<std::vector<Block>>(),
							std::optional<std::vector<Block>>());
				};
				const auto anchor =
						road_mask.contains(x, z)
								? crate::element_processing::get_nearest_non_road_block(
										  x, z, 4, road_mask)
								: std::nullopt;
				if (anchor) {
					const auto [ax, az] = *anchor;
					const int pole_base = node_feature_base_y(
							editor, bridge_surface, element.tags(), ax, az, 1);
					set_block(COBBLESTONE_WALL, ax, pole_base + 1, az);
					const int arm_y = head_base + 6;
					for (int y = pole_base + 2; y < arm_y; ++y)
						set_block(IRON_BARS, ax, y, az);

					std::vector<std::pair<int, int>> arm;
					for (const auto &[lx, unused_y, lz] :
							crate::bresenham::bresenham_line(x, 0, z, ax, 0, az)) {
						(void)unused_y;
						arm.emplace_back(lx, lz);
					}
					arm = crate::connected_blocks::four_connected_line(arm);
					const std::unordered_set<std::pair<int, int>, PairHash> arm_cells(
							arm.begin(), arm.end());
					for (const auto &[lx, lz] : arm) {
						auto joins = [&, lx = lx, lz = lz](int dx, int dz) {
							return arm_cells.contains({lx + dx, lz + dz});
						};
						const auto bars = crate::connected_blocks::connected_fence(
								IRON_BARS, joins(0, -1), joins(0, 1), joins(1, 0),
								joins(-1, 0));
						editor.set_block_with_properties_absolute(
								bars, lx, arm_y, lz, std::nullopt, std::nullopt);
					}
				} else {
					set_block(COBBLESTONE_WALL, x, head_base + 1, z);
					set_block(IRON_BARS, x, head_base + 2, z);
					set_block(IRON_BARS, x, head_base + 3, z);
				}

				if (fm_place_native_traffic_signals(editor, x, head_base, z))
					return;

				set_block(BLACK_WOOL, x, head_base + 4, z);
				set_block(BLACK_WOOL, x, head_base + 5, z);
				const std::vector<std::pair<std::string, std::string>> banner_patterns{
						{"red", "minecraft:triangle_top"},
						{"lime", "minecraft:triangle_bottom"},
						{"yellow", "minecraft:circle"},
						{"black", "minecraft:curly_border"},
						{"black", "minecraft:border"}};
				const int banner_y = head_base + 5;
				const std::array<std::tuple<int, int, const char *>, 4> banner_offsets{
						{{0, -1, "north"}, {0, 1, "south"}, {-1, 0, "west"},
								{1, 0, "east"}}};
				for (const auto &[dx, dz, facing] : banner_offsets)
					editor.place_wall_banner(LIGHT_GRAY_WALL_BANNER, x + dx, banner_y,
							z + dz, facing, "light_gray", banner_patterns);
			}
		}
		return;
	} else if (highway_type == "bus_stop") {
		if (element.is_node()) {
			int x = element.as_node().x;
			int z = element.as_node().z;
			const int base =
					node_feature_base_y(editor, bridge_surface, element.tags(), x, z);
			for (int dy = 1; dy <= 3; ++dy) {
				editor.set_block_absolute(crate::block_definitions::COBBLESTONE_WALL, x,
						base + dy, z, std::optional<std::vector<Block>>(),
						std::optional<std::vector<Block>>());
			}
			editor.set_block_absolute(crate::block_definitions::WHITE_WOOL, x, base + 4,
					z, std::optional<std::vector<Block>>(),
					std::optional<std::vector<Block>>());
			const int neighbour_base = node_feature_base_y(
					editor, bridge_surface, element.tags(), x + 1, z, 1);
			editor.set_block_absolute(crate::block_definitions::WHITE_WOOL, x + 1,
					neighbour_base + 4, z, std::optional<std::vector<Block>>(),
					std::optional<std::vector<Block>>());
			signage::place_bus_stop_signs(
					editor, element.as_node().tags, x, neighbour_base + 4, z);
		}
		return;
	} else {
		auto it_area = element.tags().find("area");
		if (it_area != element.tags().end() && it_area->second == "yes") {
			if (!element.is_way()) {
				return;
			}
			const crate::osm_parser::ProcessedWay &way = element.as_way();
			static const std::vector<crate::block_definitions::Block> stone_surface{
					crate::block_definitions::STONE};
			const auto fallback = highway_type == "raceway"
										  ? surface_palette_view(highway_type, way.tags)
										  : std::span<const Block>(stone_surface);
			const auto pedestrian_surface = pedestrian_paving_palette(way.tags);
			const auto surface_blocks =
					is_pedestrian_way_tags(way.tags) && !pedestrian_surface.empty()
							? pedestrian_surface
							: crate::surfaces::get_blocks_for_surface_way(way, fallback);
			crate::FloodFillResult filled_area;
			if (flood_fill_cache) {
				filled_area = flood_fill_cache->get_or_compute(way, args.timeout);
			} else {
				std::vector<std::pair<int, int>> polygon_coords;
				polygon_coords.reserve(way.nodes.size());
				for (const auto &n : way.nodes)
					polygon_coords.emplace_back(n.x, n.z);
				auto cells = crate::floodfill::flood_fill_area(
						polygon_coords, floodfill_timeout);
				filled_area =
						std::make_shared<const std::vector<std::pair<int32_t, int32_t>>>(
								std::move(cells));
			}
			for (const auto &p : *filled_area) {
				const auto surface_block = [&] {
					if (is_sidewalk_paving(surface_blocks))
						return crate::surfaces::pavement_block(p.first, p.second);
					return surface_blocks.empty() ? crate::block_definitions::STONE
												  : surface_blocks.front();
				}();
				editor.set_block(surface_block, p.first, 0, p.second,
						std::optional<std::vector<Block>>(),
						std::optional<std::vector<Block>>());
			}
			return;
		}
	}

	// Main highway/walkway processing below
	int block_range = 2;
	bool add_stripe = false;
	bool add_outline = false;
	double scale_factor = args.scale;

	int layer_value = 0;
	auto it_layer = element.tags().find("layer");
	if (it_layer != element.tags().end())
		layer_value = crate::strict_parse::i32(it_layer->second).value_or(0);
	// Treat negative layers as ground level (0)
	if (layer_value < 0) {
		layer_value = 0;
	}
	if (element.tags().find("indoor") != element.tags().end() &&
			element.tags().at("indoor") == "yes")
		layer_value = 0;

	if (crate::highways::below_street_level(element.tags()))
		return;

	if (highway_type == "footway" || highway_type == "pedestrian") {
		block_range = 1;
	} else if (highway_type == "path") {
		block_range = 1;
	} else if (highway_type == "motorway" || highway_type == "primary" ||
			   highway_type == "trunk") {
		block_range = 5;
		add_stripe = true;
	} else if (highway_type == "secondary") {
		block_range = 4;
		add_stripe = true;
	} else if (highway_type == "tertiary") {
		add_stripe = true;
	} else if (highway_type == "track") {
		block_range = 1;
	} else if (highway_type == "service") {
		block_range = 2;
	} else if (highway_type == "secondary_link" || highway_type == "tertiary_link") {
		// Exit ramps, sliproads
		block_range = 1;
	} else if (highway_type == "escape") {
		// Sand trap for vehicles on mountainous roads
		block_range = 1;
	} else if (highway_type == "steps") {
		// Steps use slab-like paving; elevation interpolation below preserves the
		// tagged ascent while keeping the one-block pedestrian width.
		block_range = 1;
	} else {
		auto it_lanes = element.tags().find("lanes");
		if (it_lanes != element.tags().end()) {
			const std::string &lanes = it_lanes->second;
			if (lanes == "2") {
				block_range = 3;
				add_stripe = true;
				add_outline = true;
			} else if (lanes != "1") {
				block_range = 4;
				add_stripe = true;
				add_outline = true;
			}
		}
	}

	if (!element.is_way()) {
		return;
	}
	const crate::osm_parser::ProcessedWay &way = element.as_way();
	// Keep the renderer's width in sync with the road-mask prescan and the
	// current Rust implementation (lanes=* and width=* both affect it).
	block_range = highway_block_range(highway_type, way.tags, scale_factor);
	add_stripe = lane_marking_count(highway_type, way.tags) >= 2;
	// Rust does not paint lane markings on a tunnel way; preserve pavement width
	// and the tunnel's own interior treatment, but omit all surface stripe blocks.
	const bool tunnel_way = renders_as_highway_tunnel(way);
	const auto painted_lanes = tunnel_way
									   ? std::vector<LaneLine>{}
									   : lane_lines(highway_type, way.tags, block_range,
												 markings, args.road_detail);
	std::optional<std::pair<float, float>> centre_span;
	for (const auto &line : painted_lanes) {
		if (!line.centre)
			continue;
		if (!centre_span)
			centre_span = std::make_pair(line.offset, line.offset);
		else {
			centre_span->first = std::min(centre_span->first, line.offset);
			centre_span->second = std::max(centre_span->second, line.offset);
		}
	}
	const auto *bridge_member = bridge_structures.lookup_member(way.id);
	const auto *bridge_ramp = bridge_structures.lookup_ramp(way.id);
	if (bridge_member && bridge_member->covered_by_wider)
		return;
	const bool is_bridge_member = bridge_member != nullptr;
	const bool is_bridge_ramp = bridge_ramp != nullptr;
	const bool on_ground_way = !is_bridge_member && !is_bridge_ramp && layer_value == 0;
	const bool soft_verge = on_ground_way && highway_type == "path" && block_range >= 1 &&
							!way.tags.contains("width") &&
							!way.tags.contains("surface") &&
							crate::element_processing::public_space::at_grade(way);
	const auto block_types = surface_palette_view(highway_type, way.tags);
	const auto tunnel_approach = (is_bridge_member || is_bridge_ramp)
										 ? std::nullopt
										 : tunnel_portals.approach(way.id);
	const auto default_palette = default_road_mix();
	const bool ease_steps =
			road_steps &&
			(is_bridge_member || is_bridge_ramp || tunnel_approach.has_value()) &&
			is_carriageway(highway_type) &&
			block_types.size() == default_palette.size() &&
			std::equal(block_types.begin(), block_types.end(), default_palette.begin());
	std::optional<std::pair<std::tuple<int, int, int>, bool>> last_step;
	if (way.tags.get("lit") == "yes" && args.mode != GenerationMode::Blueprint &&
			!is_bridge_member && !is_bridge_ramp && layer_value == 0 &&
			highway_type != "steps" && highway_type != "construction")
		place_way_lamps(editor, way, block_range, road_mask);

	auto way_surface_protection = protected_surfaces;
	const bool walkway_uses_red_cycleway_palette =
			highway_type == "cycleway" && !crate::surfaces::cycleway_palette(way).empty();
	if (is_walkway(highway_type) && !paves_like_road(highway_type, way.tags) &&
			!walkway_uses_red_cycleway_palette) {
		auto walkway_protection = road_protected_surfaces();
		walkway_protection.push_back(crate::block_definitions::POLISHED_ANDESITE);
		if (block_types.size() == 1 &&
				block_types.front() == crate::block_definitions::POLISHED_ANDESITE)
			walkway_protection.push_back(crate::block_definitions::GRAY_CONCRETE);
		way_surface_protection = std::move(walkway_protection);
	}
	const int lane_range =
			road_width::road_halves(highway_type, way.tags, scale_factor).lanes;
	const bool is_sidewalk = way.tags.get("footway") == "sidewalk" ||
							 way.tags.get("footway") == "crossing";
	// Crossing paths and driveways share the kerb opening and grade of the road.
	const bool crossing_way = highway_type == "service" || crosses_the_road(way.tags);
	const bool paved_ends =
			editor.lowers_streets() && is_walkway(highway_type) &&
			highway_type != "pedestrian" && crosses_the_road(way.tags) &&
			block_types.size() == 1 &&
			block_types.front() == crate::block_definitions::GRAY_CONCRETE;
	const bool sinks_with_street =
			(is_carriageway(highway_type) && highway_type != "service") ||
			crosses_the_road(way.tags);
	const bool bridge_area =
			bridges::is_bridge_way(way) && way.tags.get("area") != "yes" &&
			!((way.tags.get("highway") == "platform" ||
					  way.tags.get("highway") == "bus_stop") &&
					way.nodes.size() > 2 && way.nodes.front().x == way.nodes.back().x &&
					way.nodes.front().z == way.nodes.back().z);
	const int wall_half = road_width::wall_half(highway_type, way.tags, scale_factor);
	const auto kept_by_walls =
			kept_core(way, highway_type, scale_factor, editor.narrows_to_paths(),
					[&editor](int x, int z) { return editor.on_mapped_path(x, z); });
	const int core_half = kept_by_walls.value_or(wall_half);
	const bool can_cut_beside = !bridge_area &&
								way.tags.get("tunnel") != "building_passage" &&
								kept_by_walls.has_value();
	const auto kerb_sides = road_width::kerb_sides(highway_type, way.tags, scale_factor);
	const bool keep_verges = !road_width::parks_along(way.tags);
	const auto *walls = wall_footprints ? wall_footprints : building_footprints;
	const auto in_road_stamp = [](int dx, int dz, int half) {
		return dx * dx + dz * dz <= half * half + half;
	};
	// Give mapped pit lanes a narrow, continuous paved apron where the lane
	// stops just short of its pit wall. This is marked before ground generation
	// so it remains stable across tile boundaries and does not widen the track.
	if (highway_type == "raceway" && raceways::is_pit_lane(way.tags) &&
			raceways::is_paved(way.tags) && on_ground_way && !bridge_area &&
			!tunnel_way && way.tags.get("area") != "yes" &&
			way.tags.get("indoor") != "yes" && walls) {
		const int half = highway_block_range("raceway", way.tags, scale_factor);
		for (std::size_t i = 1; i < way.nodes.size(); ++i) {
			const auto &a = way.nodes[i - 1];
			const auto &b = way.nodes[i];
			const int dx = std::abs(a.x - b.x), dz = std::abs(a.z - b.z);
			if (dx == 0 && dz == 0)
				continue;
			const double factor =
					std::hypot(static_cast<double>(dx), static_cast<double>(dz)) /
					std::max(dx, dz);
			const int edge = static_cast<int>(std::floor(half * factor));
			const int gap = static_cast<int>(
					std::ceil(std::clamp(4.0 * scale_factor, 1.0, 4.0) * factor));
			for (const auto &[x, unused_y, z] :
					crate::bresenham::bresenham_line(a.x, 0, a.z, b.x, 0, b.z)) {
				(void)unused_y;
				if (!editor.in_bounds(x, z))
					continue;
				for (const int side : {-1, 1}) {
					auto at = [&](int offset) {
						return dx >= dz ? std::pair{x, z + side * offset}
										: std::pair{x + side * offset, z};
					};
					int wall = -1;
					for (int offset = edge + 1; offset <= edge + gap + 2; ++offset) {
						const auto [u, v] = at(offset);
						if (walls->contains(u, v)) {
							wall = offset;
							break;
						}
					}
					if (wall < 0)
						continue;
					const int y = editor.get_ground_level(x, z);
					std::vector<std::pair<int, int>> strip;
					for (int offset = edge + 1; offset < std::min(wall, edge + gap + 1);
							offset++)
						strip.push_back(at(offset));
					if (std::all_of(strip.begin(), strip.end(), [&](const auto &cell) {
							const auto [u, v] = cell;
							return editor.in_bounds(u, v) &&
								   editor.get_ground_level(u, v) == y &&
								   !editor.is_mapped_water(u, v) &&
								   !editor.is_barrier(u, v);
						}))
						for (const auto &[u, v] : strip)
							editor.mark_pit_apron(u, v);
				}
			}
		}
	}
	const auto near_centreline = [&](int half, int px, int pz) {
		const double reach = std::sqrt(static_cast<double>(half * half + half));
		for (std::size_t i = 1; i < way.nodes.size(); ++i) {
			const auto &a = way.nodes[i - 1];
			const auto &b = way.nodes[i];
			const double dx = b.x - a.x, dz = b.z - a.z;
			const double length2 = dx * dx + dz * dz;
			const double t =
					length2 > 0.0
							? std::clamp(((px - a.x) * dx + (pz - a.z) * dz) / length2,
									  0.0, 1.0)
							: 0.0;
			if (std::hypot(px - a.x - t * dx, pz - a.z - t * dz) <= reach)
				return true;
		}
		return false;
	};
	const auto crossing_paint =
			is_pedestrian_way_tags(way.tags) &&
							road_detail::paints_crossings(args.road_detail)
					? markings.crossing_way_paint(way)
					: std::nullopt;
	CutCellMemo cut_beside_cache;
	const auto cut_beside_at = [&](int px, int pz) {
		return cut_beside_cache.get_or(px, pz, [&] {
			const std::function<bool(int, int)> paved = [&](int tx, int tz) {
				return (walls && walls->contains(tx, tz)) ||
					   near_centreline(core_half, tx, tz);
			};
			const bool kept = keep_verges ? editor.keeps_its_ground(px, pz, paved)
										  : editor.keeps_a_pit(px, pz, paved);
			return (walls && walls->contains(px, pz)) || editor.on_mapped_path(px, pz) ||
				   editor.is_mapped_water(px, pz) || kept;
		});
	};
	const auto *crossing_clips =
			crossing_paint ? markings.crossing_clips(way.id) : nullptr;
	std::vector<std::optional<int>> crossing_kept_cores;
	std::vector<CutCellMemo> crossing_cut_memos;
	if (crossing_clips) {
		crossing_kept_cores.reserve(crossing_clips->size());
		for (const auto &clip : *crossing_clips)
			crossing_kept_cores.push_back(clip.kept_core([&editor](int x, int z) {
				return editor.narrows_to_paths() && editor.on_mapped_path(x, z);
			}));
		crossing_cut_memos.resize(crossing_clips->size());
	}
	const auto crossing_carriageway_at =
			[&](int x, int z) -> const crate::road_markings::CarriagewayClip * {
		if (!crossing_clips)
			return nullptr;
		for (std::size_t i = 0; i < crossing_clips->size(); ++i) {
			const auto &clip = (*crossing_clips)[i];
			if (!clip.contains(x, z))
				continue;
			const auto core = crossing_kept_cores[i];
			if (core && !clip.in_core(*core, x, z)) {
				const auto nearest =
						clip.nearest_centre(x, z).value_or(std::pair<int, int>{x, z});
				int dx = x - nearest.first;
				int dz = z - nearest.second;
				const auto in_stamp = [](int sx, int sz, int half) {
					return sx * sx + sz * sz <= half * half + half;
				};
				bool cut = false;
				while (!in_stamp(dx, dz, *core)) {
					const int ax = nearest.first + dx;
					const int az = nearest.second + dz;
					cut = crossing_cut_memos[i].get_or(ax, az, [&] {
						const auto paved = [&](int px, int pz) {
							return (walls && walls->contains(px, pz)) ||
								   clip.in_core(*core, px, pz);
						};
						const bool kept = clip.verges()
												  ? editor.keeps_its_ground(ax, az, paved)
												  : editor.keeps_a_pit(ax, az, paved);
						return (walls && walls->contains(ax, az)) ||
							   editor.on_mapped_path(ax, az) ||
							   editor.is_mapped_water(ax, az) || kept;
					});
					if (cut)
						return nullptr;
					const double length =
							std::hypot(static_cast<double>(dx), static_cast<double>(dz));
					if (length == 0.0)
						break;
					const double keep = (length - 1.0) / length;
					const int next_x = static_cast<int>(std::round(dx * keep));
					const int next_z = static_cast<int>(std::round(dz * keep));
					if (next_x == dx && next_z == dz)
						break;
					dx = next_x;
					dz = next_z;
				}
			}
			return &clip;
		}
		return nullptr;
	};
	const auto append_protected =
			[](std::vector<crate::block_definitions::Block> &into,
					const std::vector<crate::block_definitions::Block> &from) {
				for (const auto &block : from)
					if (std::find(into.begin(), into.end(), block) == into.end())
						into.push_back(block);
			};
	std::optional<std::vector<crate::block_definitions::Block>> parking_row_protection;
	if (lane_range < block_range && is_carriageway(highway_type)) {
		parking_row_protection = road_protected_surfaces();
		append_protected(*parking_row_protection,
				{crate::block_definitions::SMOOTH_STONE,
						crate::block_definitions::ANDESITE,
						crate::block_definitions::STONE_BRICKS,
						crate::block_definitions::LIGHT_GRAY_CONCRETE_POWDER,
						crate::block_definitions::GRAY_CONCRETE,
						crate::block_definitions::POLISHED_ANDESITE});
	}
	std::optional<std::vector<crate::block_definitions::Block>> sidewalk_protection;
	if (is_sidewalk) {
		sidewalk_protection = cycleway_protected_surfaces();
		if (paves_like_road(highway_type, way.tags)) {
			sidewalk_protection = over_asphalt_protected_surfaces;
		} else if (block_types.size() == 1 &&
				   block_types.front() == crate::block_definitions::POLISHED_ANDESITE) {
			append_protected(
					*sidewalk_protection, {crate::block_definitions::GRAY_CONCRETE});
		} else {
			append_protected(
					*sidewalk_protection, {crate::block_definitions::POLISHED_ANDESITE});
		}
	}
	const int race_deck = highway_type == "raceway" ? raceways::deck(way.tags) : 0;
	const bool marked_crossing =
			crossing_paint &&
			crossing_paint->kind == crate::road_markings::CrossingPaint::Kind::Zebra;

	const int LAYER_HEIGHT_STEP = 6;
	int base_elevation = layer_value * LAYER_HEIGHT_STEP;

	bool needs_start_slope = false;
	bool needs_end_slope = false;
	if (!way.nodes.empty()) {
		needs_start_slope = should_add_slope_at_node(
				way.nodes.front(), layer_value, highway_connectivity);
		needs_end_slope = should_add_slope_at_node(
				way.nodes.back(), layer_value, highway_connectivity);
	}

	std::size_t total_way_length = calculate_way_length(way);

	const std::size_t total_bresenham_length = calculate_total_bresenham_length(way);
	const auto bridge_asset_root = editor.get_schematic_asset_root();
	const bool bridge_module_selected =
			bridge_member && bridge_member->module_idx.has_value();
	const std::size_t raw_bridge_ramp_length = static_cast<std::size_t>(
			std::clamp(static_cast<float>(total_bresenham_length) * 0.35f, 15.0f, 50.0f));
	const std::size_t bridge_internal_ramp_length =
			std::clamp<std::size_t>(raw_bridge_ramp_length, 1,
					std::max<std::size_t>(1, total_bresenham_length / 2));

	// Check if this is a short isolated elevated segment (layer > 0), if so, treat as ground level
	bool is_short_isolated_elevated =
			(!is_bridge_member && !is_bridge_ramp && needs_start_slope &&
					needs_end_slope && layer_value > 0 && total_way_length <= 35);

	// Override elevation and slopes for short isolated segments
	int effective_elevation = 0;
	bool effective_start_slope = false;
	bool effective_end_slope = false;
	if (is_bridge_member || is_bridge_ramp || is_short_isolated_elevated) {
		effective_elevation = 0;
		effective_start_slope = false;
		effective_end_slope = false;
	} else {
		effective_elevation = base_elevation;
		effective_start_slope = needs_start_slope;
		effective_end_slope = needs_end_slope;
	}

	std::size_t slope_length = static_cast<std::size_t>(
			std::clamp(static_cast<double>(total_way_length) * 0.35, 15.0, 50.0));
	std::vector<int> own_profile;
	if (!is_bridge_member && !is_bridge_ramp)
		own_profile = road_profile_impl(
				editor, way, block_range, highway_connectivity,
				[&](int x, int z) -> std::optional<int> {
					if (!highway_connectivity.is_shared(x, z))
						return std::nullopt;
					if (tunnel_portals.is_open_end({x, z})) {
						const auto terrain = editor.terrain_level(x, z);
						return terrain.value_or(editor.get_ground_level(x, z));
					}
					double sum = 0.0;
					for (int dz = -3; dz <= 3; ++dz)
						for (int dx = -3; dx <= 3; ++dx)
							sum += terrain_exact(editor, x + dx, z + dz);
					return static_cast<int>(std::lround(sum / 49.0));
				},
				[&](int x, int z) {
					return bridge_structures.landing_y(x, z).has_value() ||
										   tunnel_portals.is_open_end({x, z})
								   ? 0
								   : highway_connectivity.junction_reach(x, z);
				},
				!tunnel_approach.has_value(), tunnel_approach);
	if (!own_profile.empty()) {
		const auto profile_cells = bridges::way_cells(way);
		for (std::size_t i = 0; i < own_profile.size() && i < profile_cells.size(); ++i) {
			const int drop =
					tunnel_approach
							? std::min(0, tunnel_approach->offset(static_cast<int>(i)))
							: 0;
			if (drop == 0 && sinks_with_street &&
					editor.on_sunk_street(
							profile_cells[i].first, profile_cells[i].second))
				--own_profile[i];
		}
	}

	std::optional<std::pair<int, int>> previous_node;
	std::size_t segment_index = 0;
	std::size_t cumulative_distance_from_start = 0;
	std::optional<int> previous_bridge_y;
	std::optional<std::pair<int, int>> previous_rail_left;
	std::optional<std::pair<int, int>> previous_rail_right;
	std::optional<std::pair<std::pair<int, int>, int>> previous_parapet_left;
	std::optional<std::pair<std::pair<int, int>, int>> previous_parapet_right;
	const auto bridge_style = bridge_member ? bridge_member->style
											: crate::bridge_styles::BridgeStyle::Beam;
	const auto *bridge_pylons = bridge_member && bridge_member->cable_pylons
										? &*bridge_member->cable_pylons
										: nullptr;
	const auto *bridge_cable_span = bridge_member && bridge_member->cable_span
											? bridge_member->cable_span.get()
											: nullptr;
	const bool bridge_cables_carry_deck = bridge_pylons != nullptr;
	const auto hangs_at = [&](int x, int z) {
		return bridge_cable_span ? bridge_cable_span->suspends(x, z)
								 : bridge_cables_carry_deck;
	};
	std::vector<crate::bridge_styles::BridgePathSample> bridge_path;
	const auto [min_x, min_z] = editor.get_min_coords();
	const auto [max_x, max_z] = editor.get_max_coords();
	// The host generates one chunk from an extract containing complete ways.
	// Keep a halo for road width, outlines and terrain median samples, but do
	// not populate the ground cache for miles of road outside this chunk.
	// Bridges retain their full path for whole-span decorations and rail joins.
	const auto road_halo = std::int64_t(block_range) * 3 + 4;
	std::vector<std::pair<int, int>> drowning_centres;
	for (std::size_t i = 1; i < way.nodes.size(); ++i) {
		const auto points = crate::bresenham::bresenham_line(way.nodes[i - 1].x, 0,
				way.nodes[i - 1].z, way.nodes[i].x, 0, way.nodes[i].z);
		for (std::size_t j = i > 1 ? 1 : 0; j < points.size(); ++j) {
			const auto &p = points[j];
			drowning_centres.emplace_back(std::get<0>(p), std::get<2>(p));
		}
	}
	std::vector<bool> drowned_centres(drowning_centres.size(), false);
	if (!is_bridge_member && !is_bridge_ramp &&
			water_detail::drowns_crossing(args.water_detail, args.scale, way.tags))
		drowned_centres = water_detail::drowned_points(
				drowning_centres, block_range, [&](int x, int z) {
					return editor.is_lc_water(x, z) &&
						   editor.carved_bed(x, z).has_value();
				});

	for (const auto &node : way.nodes) {
		if (previous_node.has_value()) {
			int x1 = previous_node->first;
			int z1 = previous_node->second;
			int x2 = node.x;
			int z2 = node.z;
			const bool dir_horizontal = std::abs(x2 - x1) >= std::abs(z2 - z1);
			const bool flatten_width =
					!is_bridge_member && !is_bridge_ramp && block_range >= 1;
			std::vector<std::tuple<int, int, int>> bresenham_points =
					crate::bresenham::bresenham_line(x1, 0, z1, x2, 0, z2);
			const float run =
					static_cast<float>(std::max(std::abs(x2 - x1), std::abs(z2 - z1)));
			const float ex = run > 0.0f ? static_cast<float>(x2 - x1) / run : 0.0f;
			const float ez = run > 0.0f ? static_cast<float>(z2 - z1) / run : 0.0f;
			const float along_inverse =
					1.0f /
					std::max(ex * ex + ez * ez, std::numeric_limits<float>::epsilon());
			auto along_offset = [&](int dx, int dz) {
				return static_cast<int>(std::lround(
						(static_cast<float>(dx) * ex + static_cast<float>(dz) * ez) *
						along_inverse));
			};

			const float dx_segment = static_cast<float>(x2 - x1);
			const float dz_segment = static_cast<float>(z2 - z1);
			const float segment_norm =
					std::sqrt(dx_segment * dx_segment + dz_segment * dz_segment);
			const float perp_x = segment_norm > 0.0f ? -dz_segment / segment_norm : 0.0f;
			const float perp_z = segment_norm > 0.0f ? dx_segment / segment_norm : 0.0f;
			const bool bridge_like = is_bridge_member || is_bridge_ramp;
			const std::size_t skip_first = bridge_like && segment_index > 0 ? 1 : 0;
			std::optional<std::pair<float, float>> bridge_rail_perp;
			if (bridge_like) {
				const float dx_seg = static_cast<float>(x2 - x1);
				const float dz_seg = static_cast<float>(z2 - z1);
				const float seg_len = std::sqrt(dx_seg * dx_seg + dz_seg * dz_seg);
				if (seg_len > 0.0f) {
					bridge_rail_perp =
							std::make_pair(-dz_seg / seg_len, dx_seg / seg_len);
				}
			}

			for (std::size_t point_index = skip_first;
					point_index < bresenham_points.size(); ++point_index) {
				int x = std::get<0>(bresenham_points[point_index]);
				int z = std::get<2>(bresenham_points[point_index]);
				const std::size_t tds = cumulative_distance_from_start + point_index;
				if (!bridge_like &&
						(std::int64_t(x) < std::int64_t(min_x) - road_halo ||
								std::int64_t(x) > std::int64_t(max_x) + road_halo ||
								std::int64_t(z) < std::int64_t(min_z) - road_halo ||
								std::int64_t(z) > std::int64_t(max_z) + road_halo)) {
					continue;
				}

				// Calculate Y elevation for this point
				// Bridge structures drive absolute Y for full bridge groups and their ramps.
				int current_y;
				int elevation_offset = 0;
				bool use_absolute_y = false;
				if (bridge_member) {
					current_y = bridge_member->y_at(
							tds, total_bresenham_length, bridge_internal_ramp_length);
					use_absolute_y = true;
				} else if (bridge_ramp) {
					current_y = bridge_ramp->y_at(tds);
					use_absolute_y = true;
				} else {
					// Rust's longitudinal profile is absolute terrain; layer ramps are an
					// offset applied after the profile has been levelled.
					elevation_offset = calculate_point_elevation(tds,
							total_bresenham_length > 0 ? total_bresenham_length - 1 : 0,
							effective_elevation, effective_start_slope,
							effective_end_slope, slope_length);
					current_y =
							own_profile.empty()
									? elevation_offset
									: own_profile[std::min(tds, own_profile.size() - 1)] +
											  elevation_offset;
					use_absolute_y = !own_profile.empty();
				}
				auto approach_at = [&](int dx, int dz) -> std::optional<int> {
					if (!tunnel_approach || own_profile.empty())
						return std::nullopt;
					const auto last = static_cast<int>(own_profile.size() - 1);
					const int path_index = std::clamp(
							static_cast<int>(tds) + along_offset(dx, dz), 0, last);
					const int drop = tunnel_approach->offset(path_index);
					if (drop < 0)
						return own_profile[static_cast<std::size_t>(path_index)] + drop;
					return std::nullopt;
				};
				auto profile_y_at = [&](int sample_x, int sample_z) {
					if (own_profile.empty())
						return current_y;
					const auto last = static_cast<int>(own_profile.size() - 1);
					const int raw_index = static_cast<int>(tds) +
										  along_offset(sample_x - x, sample_z - z);
					if (raw_index < 0 || raw_index > last)
						if (const auto continuation =
										highway_connectivity.continuation_level(way.id,
												raw_index > last, sample_x, sample_z))
							return *continuation;
					const int path_index = std::clamp(raw_index, 0, last);
					const int own = own_profile[static_cast<std::size_t>(path_index)] +
									elevation_offset;
					if (elevation_offset == 0)
						if (const auto existing =
										editor.surface_override(sample_x, sample_z);
								existing &&
								(!is_bridge_ramp || std::abs(*existing - own) <= 1))
							return *existing;
					return own;
				};
				if (ease_steps) {
					std::optional<int> graded_y;
					if (bridge_member)
						graded_y = bridge_member->y_at(
								tds, total_bresenham_length, bridge_internal_ramp_length);
					else if (bridge_ramp)
						graded_y = bridge_ramp->y_at(tds);
					else
						graded_y = approach_at(0, 0);
					const auto point =
							std::tuple{x, graded_y.value_or(profile_y_at(x, z)), z};
					if (last_step && (last_step->second || graded_y))
						if (auto step = RoadStep::between(
									last_step->first, point, block_range))
							road_steps->push_back(*step);
					last_step = std::pair{point, graded_y.has_value()};
				}
				if (auto deck_y = bridge_surface.deck_y_at(x, z)) {
					current_y = *deck_y;
					use_absolute_y = true;
				}
				if (is_bridge_member && bridge_rail_perp.has_value()) {
					bridge_path.push_back(
							crate::bridge_styles::BridgePathSample{x, current_y, z,
									bridge_rail_perp->first, bridge_rail_perp->second});
				}
				if (bridge_like) {
					if (previous_bridge_y.has_value()) {
						int fill_lo = 0;
						int fill_hi = -1;
						if (current_y >= *previous_bridge_y + 3) {
							fill_lo = *previous_bridge_y + 1;
							fill_hi = current_y - 2;
						} else if (current_y <= *previous_bridge_y - 3) {
							fill_lo = current_y + 1;
							fill_hi = *previous_bridge_y - 2;
						}
						if (fill_lo <= fill_hi) {
							for (int fill_y = fill_lo; fill_y <= fill_hi; ++fill_y) {
								for (int fdx = -block_range; fdx <= block_range; ++fdx) {
									for (int fdz = -block_range; fdz <= block_range;
											++fdz) {
										editor.set_block_absolute(
												crate::block_definitions::STONE_BRICKS,
												x + fdx, fill_y, z + fdz,
												std::optional<std::vector<
														crate::block_definitions::
																Block>>(),
												protected_surfaces);
									}
								}
							}
						}
					}
					previous_bridge_y = current_y;
				}

				// The perpendicular median depends on only one coordinate: X for a
				// horizontal segment and Z for a vertical segment. The old inner loop
				// recomputed the same median once for every cell on the other axis
				// (2r+1 times), including three allocations/nth_element calls each time.
				std::array<int, 2 * MAX_BLOCK_RANGE + 1> flattened_ground_profile{};
				const bool has_flattened_ground_profile =
						flatten_width && !use_absolute_y;
				if (has_flattened_ground_profile)
					precompute_row_medians(editor, x, z, block_range, dir_horizontal,
							flattened_ground_profile);
				auto flattened_ground_y_at = [&](int sample_x, int sample_z) {
					if (flatten_width && use_absolute_y)
						return profile_y_at(sample_x, sample_z);
					const int offset = dir_horizontal ? sample_x - x : sample_z - z;
					if (has_flattened_ground_profile && offset >= -block_range &&
							offset <= block_range)
						return flattened_ground_profile[static_cast<std::size_t>(
								offset + block_range)];
					return perpendicular_median_ground_y(editor, sample_x, sample_z, x, z,
							block_range, dir_horizontal);
				};
				if (crossing_paint &&
						crossing_paint->kind ==
								crate::road_markings::CrossingPaint::Kind::Lines &&
						segment_norm > 0.0f &&
						(!crossing_paint->broken || road_detail::bar(args.road_detail,
															dir_horizontal ? x : z))) {
					const auto line_block = crate::block_definitions::WHITE_CONCRETE;
					for (const int side : {-1, 1}) {
						const int offset = side * (block_range + 1);
						const int lx = dir_horizontal ? x + offset : x;
						const int lz = dir_horizontal ? z : z + offset;
						const auto *line_road = crossing_carriageway_at(lx, lz);
						if (!line_road)
							continue;
						const auto line_palette = palette_copy(line_road->palette());
						const bool absolute = use_absolute_y || flatten_width;
						const auto line_approach = approach_at(lx - x, lz - z);
						const int line_y =
								line_approach ? *line_approach
								: absolute
										? (use_absolute_y ? (flatten_width ? profile_y_at(
																					 lx,
																					 lz)
																		   : current_y)
														  : flattened_ground_y_at(
																	lx, lz) +
																	current_y)
										: current_y;
						if (absolute)
							editor.set_block_absolute(line_block, lx, line_y, lz,
									line_palette, std::nullopt);
						else
							editor.set_block(line_block, lx, line_y, lz, line_palette,
									std::nullopt);
					}
				}

				for (int dx = -block_range; dx <= block_range; ++dx) {
					for (int dz = -block_range; dz <= block_range; ++dz) {
						int set_x = x + dx;
						int set_z = z + dz;
						const bool parking_row = !bridge_area &&
												 lane_range < block_range &&
												 !in_road_stamp(dx, dz, lane_range);
						if (bridge_ramp && bridge_ramp->beside_road(set_x, set_z))
							continue;
						if (!bridge_area) {
							int side_half = std::max(kerb_sides.first, kerb_sides.second);
							if (segment_norm > 0.0f &&
									kerb_sides.first != kerb_sides.second) {
								const float right = dx * perp_x + dz * perp_z;
								if (right > 0.01f)
									side_half = kerb_sides.second;
								else if (right < -0.01f)
									side_half = kerb_sides.first;
							}
							if (!in_road_stamp(dx, dz, side_half))
								continue;
						}
						const bool surface_absolute = use_absolute_y || flatten_width;
						const auto approach_y = approach_at(dx, dz);
						const int surface_y =
								approach_y ? *approach_y
								: surface_absolute
										? (use_absolute_y ? (flatten_width ? profile_y_at(
																					 set_x,
																					 set_z)
																		   : current_y)
														  : flattened_ground_y_at(
																	set_x, set_z) +
																	current_y)
										: current_y;
						const int road_y = surface_y;
						// A mapped sidewalk or cycleway which does not cross the road keeps
						// its own level instead of paving over a lowered street's lanes.
						if (flatten_width && elevation_offset == 0 &&
								!sinks_with_street && bridge_member == nullptr &&
								!is_bridge_ramp && editor.on_sunk_street(set_x, set_z))
							continue;
						if (tds < drowned_centres.size() && drowned_centres[tds] &&
								editor.is_lc_water(set_x, set_z) &&
								editor.carved_bed(set_x, set_z).has_value())
							continue;
						if (can_cut_beside && !in_road_stamp(dx, dz, core_half)) {
							int cut_x = dx, cut_z = dz;
							bool cut = false;
							while (!in_road_stamp(cut_x, cut_z, core_half)) {
								const int px = set_x - dx + cut_x;
								const int pz = set_z - dz + cut_z;
								if (cut_beside_at(px, pz)) {
									cut = true;
									break;
								}
								const double length = std::hypot(cut_x, cut_z);
								if (length == 0.0)
									break;
								const double keep = (length - 1.0) / length;
								const int next_x =
										static_cast<int>(std::lround(cut_x * keep));
								const int next_z =
										static_cast<int>(std::lround(cut_z * keep));
								if (next_x == cut_x && next_z == cut_z)
									break;
								cut_x = next_x;
								cut_z = next_z;
							}
							if (cut)
								continue;
						}
						if (flatten_width && elevation_offset == 0 &&
								!(approach_y && tunnel_footprint &&
										tunnel_footprint->contains(set_x, set_z))) {
							if (approach_y)
								if (const auto upper =
												editor.surface_override(set_x, set_z);
										upper && *upper > road_y + 1)
									secure_paving(editor, set_x, *upper, set_z);
							editor.register_road_surface_y(set_x, set_z, road_y);
						}

						bool zebra = false;
						bool crossing_horizontal = false;
						if (marked_crossing) {
							crossing_horizontal =
									(std::abs(x2 - x1) >= std::abs(z2 - z1));
							if (crossing_horizontal) {
								if (road_detail::bar(args.road_detail, set_x))
									zebra = true;
							} else {
								if (road_detail::bar(args.road_detail, set_z))
									zebra = true;
							}
						}
						const auto *crossed_road =
								crossing_paint ? crossing_carriageway_at(set_x, set_z)
											   : nullptr;
						if (marked_crossing && !crossed_road)
							zebra = false;

						// Node-mapped crossings and junction controls are indexed before
						// rendering so that marks remain stable across way boundaries.
						bool transverse_white = false;
						bool transverse_crossing = false;
						if (segment_norm > 0.0f &&
								road_detail::paints_crossings(args.road_detail)) {
							if (const auto *way_marks = markings.way(way.id)) {
								const auto t = static_cast<std::uint32_t>(tds);
								for (const auto &mark : way_marks->marks) {
									if (!mark.covers(t))
										continue;
									const float ux = dx_segment / segment_norm;
									const float uz = dz_segment / segment_norm;
									const float px = -uz;
									const float pz = ux;
									const float along = dx * ux + dz * uz;
									const float across = dx * px + dz * pz;
									const float reach =
											block_range * (std::abs(px) + std::abs(pz));
									if (std::abs(along) > 0.5f ||
											std::abs(across) > reach + 0.01f)
										continue;
									const bool on_side =
											mark.side > 0
													? (centre_span ? across > centre_span->second +
																					  0.5f
																   : across > -0.5f)
											: mark.side < 0
													? (centre_span ? across < centre_span->first -
																					  0.5f
																   : across < 0.5f)
													: true;
									if (!on_side)
										continue;
									transverse_crossing |=
											mark.kind ==
													crate::road_markings::TransverseMark::
															Kind::Zebra ||
											mark.kind ==
													crate::road_markings::TransverseMark::
															Kind::CrossingLines;
									const float spacing = std::abs(px) + std::abs(pz);
									const int stripe = static_cast<int>(std::floor(
											(set_x * px + set_z * pz) / spacing));
									const bool bar =
											road_detail::bar(args.road_detail, stripe);
									transverse_white =
											mark.kind ==
													crate::road_markings::TransverseMark::
															Kind::Stop ||
											((mark.kind == crate::road_markings::
																	 TransverseMark::Kind::
																			 GiveWay ||
													 mark.kind ==
															 crate::road_markings::
																	 TransverseMark::
																			 Kind::Zebra ||
													 mark.kind ==
															 crate::road_markings::
																	 TransverseMark::Kind::
																			 CrossingLines) &&
													(mark.kind != crate::road_markings::
																			TransverseMark::
																					Kind::CrossingLines ||
															!mark.broken || bar) &&
													bar);
									if (mark.kind ==
													crate::road_markings::TransverseMark::
															Kind::CrossingLines &&
											!mark.broken)
										transverse_white = true;
									if (transverse_white)
										break;
								}
							}
						}
						// Keep the full marked crossing footprint even on unpainted zebra bars;
						// ground generation uses this shared mask to leave the kerb dropped here.
						if (transverse_crossing || (crossing_paint && crossed_road) ||
								crossing_way)
							editor.mark_crossing(set_x, set_z);

						if (zebra || transverse_white) {
							if (transverse_white)
								crossing_horizontal =
										std::abs(dx_segment) >= std::abs(dz_segment);
							const bool native_marking =
									crate::block_definitions::STREETS_MARKINGS_AVAILABLE;
							const auto zebra_block =
									native_marking
											? (crossing_horizontal
															  ? crate::block_definitions::
																		ROAD_MARK_SOLID_WHITE_STRIPE
															  : crate::block_definitions::
																		ROAD_MARK_SOLID_WHITE_STRIPE_R90)
											: crate::block_definitions::WHITE_CONCRETE;
							const auto &zebra_hosts =
									crossed_road
											? palette_copy(crossed_road->palette())
											: std::vector<
													  crate::block_definitions::Block>(
													  block_types.begin(),
													  block_types.end());
							if (surface_absolute) {
								editor.set_block_absolute(zebra_block, set_x, road_y,
										set_z,
										std::optional<std::vector<
												crate::block_definitions::Block>>(
												zebra_hosts),
										std::optional<std::vector<
												crate::block_definitions::Block>>());
							} else {
								editor.set_block(zebra_block, set_x, road_y, set_z,
										std::optional<std::vector<
												crate::block_definitions::Block>>(
												zebra_hosts),
										std::optional<std::vector<
												crate::block_definitions::Block>>());
							}
						} else {
							const auto race_mark =
									highway_type == "raceway"
											? markings.raceway_at(race_deck, set_x, set_z)
											: std::nullopt;
							const auto &surface_protection =
									race_mark ? over_asphalt_protected_surfaces
									: parking_row && parking_row_protection
											? parking_row_protection
									: is_sidewalk &&
													!editor.on_carriageway(
															set_x, set_z) &&
													sidewalk_protection
											? sidewalk_protection
											: way_surface_protection;
							const bool on_street = editor.on_carriageway(set_x, set_z) ||
												   editor.on_sunk_street(set_x, set_z);
							const auto palette =
									paved_ends && !on_street
											? sidewalk_paving_palette()
											: (crossed_road ? crossed_road->palette()
															: block_types);
							auto road_block = race_mark.value_or(
									paving_block(set_x, set_z, palette));
							if (soft_verge &&
									road_block == crate::block_definitions::DIRT_PATH &&
									!on_street && surface_absolute &&
									segment_norm > 0.0f &&
									std::abs(perp_x * dz - perp_z * dx) >=
											static_cast<float>(block_range) - 0.25f &&
									crate::element_processing::public_space::bank_edge(
											editor, set_x, set_z, road_y))
								road_block = crate::block_definitions::GRASS_BLOCK;
							if (surface_absolute) {
								editor.set_block_absolute(road_block, set_x, road_y,
										set_z,
										std::optional<std::vector<
												crate::block_definitions::Block>>(),
										surface_protection);
							} else {
								editor.set_block(road_block, set_x, road_y, set_z,
										std::optional<std::vector<
												crate::block_definitions::Block>>(),
										surface_protection);
							}
							const bool on_ground = !bridge_area && !is_bridge_ramp &&
												   effective_elevation == 0;
							if (on_ground && highway_type == "pedestrian")
								editor.register_pedestrian(set_x, set_z);
							if (parking_row && on_ground &&
									(road_block == crate::block_definitions::
															COBBLED_DEEPSLATE ||
											road_block == crate::block_definitions::
																  STONE_BRICKS ||
											road_block == crate::block_definitions::
																  COBBLESTONE) &&
									!editor.on_mapped_path(set_x, set_z))
								editor.register_sett_row(set_x, set_z);
						}

						const bool elevated_deck =
								(is_bridge_member && !bridge_module_selected) ||
								is_bridge_ramp || effective_elevation > 0;
						// Ordinary roads register their ground surface for embankment filling;
						// only bridges and explicit overpasses need a separate foundation.
						if (elevated_deck && (use_absolute_y || surface_y > 0)) {
							// Add 1 layer of stone bricks underneath the highway surface
							const auto foundation_block =
									is_bridge_member
											? (bridge_cable_span
															  ? bridge_cable_span->paint
															  : crate::bridge_styles::
																		foundation_block(
																				bridge_style))
											: crate::block_definitions::STONE_BRICKS;
							if (use_absolute_y) {
								editor.set_block_absolute(foundation_block, set_x,
										surface_y - 1, set_z,
										std::optional<std::vector<
												crate::block_definitions::Block>>(),
										std::optional<std::vector<
												crate::block_definitions::Block>>());
							} else {
								editor.set_block(foundation_block, set_x, surface_y - 1,
										set_z,
										std::optional<std::vector<
												crate::block_definitions::Block>>(),
										std::optional<std::vector<
												crate::block_definitions::Block>>());
							}
						}

						// Add support pillars for elevated highways/bridges
						if (elevated_deck && (use_absolute_y || surface_y > 0)) {
							if (is_bridge_member) {
								const std::size_t interval =
										crate::bridge_styles::pillar_interval(
												bridge_style, block_range);
								const bool is_centerline = dx == 0 && dz == 0;
								const bool is_pier_step = is_centerline && interval > 0 &&
														  tds % interval == interval / 2;
								const int cell_tds = std::clamp(
										static_cast<int>(tds) + along_offset(dx, dz), 0,
										static_cast<int>(total_bresenham_length - 1));
								const int centerline_ground_y =
										editor.get_ground_level(x, z);
								const bool blocked = use_absolute_y &&
													 bridge_surface.support_blocked(
															 set_x, set_z, surface_y);
								if ((bridge_style == crate::bridge_styles::BridgeStyle::
															 Arch &&
											!blocked) ||
										(bridge_style != crate::bridge_styles::
																 BridgeStyle::Arch &&
												!hangs_at(set_x, set_z)))
									crate::bridge_styles::place_bridge_support_below_deck(
											editor, bridge_style, set_x, surface_y, set_z,
											centerline_ground_y,
											static_cast<std::size_t>(cell_tds),
											total_bresenham_length, use_absolute_y,
											is_centerline, false);
								if (is_pier_step && use_absolute_y &&
										!hangs_at(set_x, set_z) && !blocked &&
										bridge_rail_perp.has_value())
									crate::bridge_styles::place_pier_bent(editor,
											bridge_surface, bridge_style, set_x, set_z,
											surface_y, *bridge_rail_perp, block_range);
							} else if (use_absolute_y) {
								add_highway_support_pillar_absolute(editor, set_x,
										surface_y, set_z, dx, dz, block_range);
							} else {
								add_highway_support_pillar(editor, set_x, surface_y,
										set_z, dx, dz, block_range);
							}
						}
					}
				}

				if (bridge_like && bridge_rail_perp.has_value()) {
					const float perp_x = bridge_rail_perp->first;
					const float perp_z = bridge_rail_perp->second;
					const auto rail_block =
							is_bridge_member
									? (bridge_cable_span
													  ? bridge_cable_span->paint
													  : crate::bridge_styles::rail_block(
																bridge_style))
									: crate::block_definitions::LIGHT_GRAY_CONCRETE;
					const auto rail_foundation =
							is_bridge_member
									? (bridge_cable_span ? bridge_cable_span->paint
														 : crate::bridge_styles::
																   rail_foundation_block(
																		   bridge_style))
									: crate::block_definitions::STONE_BRICKS;
					const auto parapet =
							is_bridge_member
									? crate::bridge_styles::parapet_block(bridge_style)
									: std::optional<crate::block_definitions::Block>{
											  crate::block_definitions::BRICK_WALL};
					const float rail_dist =
							static_cast<float>(block_range) *
									(std::abs(perp_x) + std::abs(perp_z)) +
							1.0f;
					for (int side = 0; side < 2; ++side) {
						const float sign = side == 0 ? 1.0f : -1.0f;
						const float side_rail_dist =
								bridge_ramp
										? bridge_ramp->rail_distance(x, z, perp_x * sign,
												  perp_z * sign, rail_dist)
										: rail_dist;
						auto &previous_rail =
								side == 0 ? previous_rail_left : previous_rail_right;
						auto &previous_parapet = side == 0 ? previous_parapet_left
														   : previous_parapet_right;
						const int rail_x = static_cast<int>(std::round(
								static_cast<float>(x) + perp_x * side_rail_dist * sign));
						const int rail_z = static_cast<int>(std::round(
								static_cast<float>(z) + perp_z * side_rail_dist * sign));
						const std::pair<int, int> rail_cell{rail_x, rail_z};
						const auto cells_to_fill =
								previous_rail.has_value()
										? stair_fill_cells(*previous_rail, rail_cell)
										: std::vector<std::pair<int, int>>{rail_cell};
						const bool skip_side_railing =
								is_bridge_member &&
								(!crate::bridge_styles::has_side_railing(bridge_style) ||
										bridge_module_selected);
						for (const auto &rail_fill : cells_to_fill) {
							const int rx = rail_fill.first;
							const int rz = rail_fill.second;
							if (skip_side_railing)
								continue;
							if (bridge_surface.deck_near(rx, rz, current_y, 2)) {
								previous_parapet.reset();
								continue;
							}
							if (bridge_ramp && bridge_ramp->blocks_lane(rx, rz)) {
								previous_parapet.reset();
								continue;
							}
							if (is_bridge_ramp &&
									current_y <= editor.get_ground_level(rx, rz)) {
								previous_parapet.reset();
								continue;
							}
							editor.set_block_absolute(rail_block, rx, current_y, rz,
									std::optional<std::vector<
											crate::block_definitions::Block>>(),
									protected_surfaces);
							if (current_y > 0) {
								editor.set_block_absolute(rail_foundation, rx,
										current_y - 1, rz,
										std::optional<std::vector<
												crate::block_definitions::Block>>(),
										std::optional<std::vector<
												crate::block_definitions::Block>>());
							}
							if (parapet) {
								const int top = current_y + 1;
								crate::connected_blocks::place_connected(
										editor, *parapet, rx, top, rz);
								if (previous_parapet.has_value()) {
									const auto &[previous_cell, previous_top] =
											*previous_parapet;
									const int px = previous_cell.first;
									const int pz = previous_cell.second;
									const bool adjacent =
											std::abs(px - rx) + std::abs(pz - rz) == 1;
									if (adjacent && previous_top == top - 1) {
										crate::connected_blocks::place_connected(
												editor, *parapet, px, top, pz);
									} else if (adjacent && previous_top == top + 1) {
										crate::connected_blocks::place_connected(
												editor, *parapet, rx, previous_top, rz);
									}
								}
								previous_parapet = std::make_pair(rail_cell, top);
							}
						}
						previous_rail = rail_cell;
					}
				}

				if (add_outline) {
					// Left outline
					for (int dz = -block_range; dz <= block_range; ++dz) {
						int outline_x = x - block_range - 1;
						int outline_z = z + dz;
						if (use_absolute_y) {
							editor.set_block_absolute(
									crate::block_definitions::LIGHT_GRAY_CONCRETE,
									outline_x, current_y, outline_z,
									std::optional<std::vector<
											crate::block_definitions::Block>>(),
									std::optional<std::vector<
											crate::block_definitions::Block>>());
						} else {
							editor.set_block(
									crate::block_definitions::LIGHT_GRAY_CONCRETE,
									outline_x, current_y, outline_z,
									std::optional<std::vector<
											crate::block_definitions::Block>>(),
									std::optional<std::vector<
											crate::block_definitions::Block>>());
						}
					}
					// Right outline
					for (int dz = -block_range; dz <= block_range; ++dz) {
						int outline_x = x + block_range + 1;
						int outline_z = z + dz;
						if (use_absolute_y) {
							editor.set_block_absolute(
									crate::block_definitions::LIGHT_GRAY_CONCRETE,
									outline_x, current_y, outline_z,
									std::optional<std::vector<
											crate::block_definitions::Block>>(),
									std::optional<std::vector<
											crate::block_definitions::Block>>());
						} else {
							editor.set_block(
									crate::block_definitions::LIGHT_GRAY_CONCRETE,
									outline_x, current_y, outline_z,
									std::optional<std::vector<
											crate::block_definitions::Block>>(),
									std::optional<std::vector<
											crate::block_definitions::Block>>());
						}
					}
				}

				if (add_stripe && segment_norm > 0.0f) {
					const auto *way_marks = markings.way(way.id);
					const auto t = static_cast<std::uint32_t>(tds);
					if (!way_marks || !way_marks->in_gap(t)) {
						const bool fast = fast_road(highway_type, way.tags);
						const int dash_on = std::max(1,
								static_cast<int>(
										std::lround((fast ? 6.0 : 3.0) * scale_factor)));
						const int dash_off = std::max(1,
								static_cast<int>(
										std::lround((fast ? 12.0 : 6.0) * scale_factor)));
						const auto [dash_length_value, dash_period_value] =
								road_detail::dash_pattern(args.road_detail,
										{static_cast<std::uint32_t>(dash_on),
												static_cast<std::uint32_t>(
														dash_on + dash_off)});
						const int dash_length = static_cast<int>(dash_length_value);
						const int dash_period = static_cast<int>(dash_period_value);
						const std::int64_t phase = way_marks
														   ? way_marks->dash_phase(t)
														   : static_cast<std::int64_t>(t);
						const int dash_phase = static_cast<int>(
								((phase % dash_period) + dash_period) % dash_period);
						const bool dash = dash_phase < static_cast<int>(dash_length);
						for (const auto &line : painted_lanes) {
							if (!line.solid && !dash)
								continue;
							const int stripe_x = static_cast<int>(
									std::round(x + perp_x * line.offset));
							const int stripe_z = static_cast<int>(
									std::round(z + perp_z * line.offset));
							const bool stripe_absolute = use_absolute_y || flatten_width;
							const int stripe_y =
									stripe_absolute
											? (use_absolute_y ? current_y
															  : flattened_ground_y_at(
																		stripe_x,
																		stripe_z) +
																		current_y)
											: current_y;
							const bool native_marking =
									line.block ==
											crate::block_definitions::WHITE_CONCRETE &&
									crate::block_definitions::
											STREETS_MARKINGS_AVAILABLE &&
									std::find(block_types.begin(), block_types.end(),
											crate::block_definitions::ROAD_ASPHALT) !=
											block_types.end();
							const auto stripe_block =
									native_marking
											? (line.solid ? (dir_horizontal ? crate::block_definitions::
																					  ROAD_MARK_SOLID_WHITE_STRIPE_R90
																			: crate::block_definitions::
																					  ROAD_MARK_SOLID_WHITE_STRIPE)
														  : (dir_horizontal ? crate::block_definitions::
																					  ROAD_MARK_DASHED_WHITE_R90
																			: crate::block_definitions::
																					  ROAD_MARK_DASHED_WHITE))
											: line.block;
							const auto stripe_hosts =
									native_marking
											? std::vector<crate::block_definitions::
															  Block>{crate::
															  block_definitions::
																	  ROAD_ASPHALT}
											: std::vector<
													  crate::block_definitions::Block>(
													  block_types.begin(),
													  block_types.end());
							if (stripe_absolute) {
								editor.set_block_absolute(stripe_block, stripe_x,
										stripe_y, stripe_z, stripe_hosts, std::nullopt);
							} else {
								editor.set_block(stripe_block, stripe_x, stripe_y,
										stripe_z, stripe_hosts, std::nullopt);
							}
						}
					}
				}
				if (segment_norm > 0.0f) {
					if (const auto *islands = markings.islands(way.id)) {
						for (const auto &row : *islands) {
							if (row.t != tds)
								continue;
							const float ux = dx_segment / segment_norm;
							const float uz = dz_segment / segment_norm;
							const int radius = row.half + 1;
							const int island_y =
									use_absolute_y ? current_y
									: flatten_width
											? flattened_ground_y_at(x, z) + current_y
											: current_y;
							for (int ix = -radius; ix <= radius; ++ix) {
								for (int iz = -radius; iz <= radius; ++iz) {
									const float along = ix * ux + iz * uz;
									const float across = ix * perp_x + iz * perp_z;
									if (std::abs(along) > 0.5f ||
											std::abs(across) > row.half + 0.5f)
										continue;
									const int island_x = x + ix;
									const int island_z = z + iz;
									if (use_absolute_y || flatten_width)
										editor.set_block_absolute(
												crate::block_definitions::
														SMOOTH_STONE_SLAB,
												island_x, island_y + 1, island_z,
												std::nullopt, std::nullopt);
									else
										editor.set_block(crate::block_definitions::
																 SMOOTH_STONE_SLAB,
												island_x, island_y + 1, island_z,
												std::nullopt, std::nullopt);
								}
							}
						}
					}
				}
			}

			++segment_index;
			if (!bresenham_points.empty()) {
				cumulative_distance_from_start += bresenham_points.size() - 1;
			}
		}
		previous_node = std::make_optional(std::pair<int, int>{node.x, node.z});
	}
	if (is_bridge_member) {
		const bool start_is_boundary =
				!bridge_member || bridge_member->start_is_group_boundary;
		const bool end_is_boundary =
				!bridge_member || bridge_member->end_is_group_boundary;
		const bool schematic =
				bridge_module_selected &&
				crate::bridge_styles::sweep_bridge_schematic(editor, bridge_surface,
						bridge_path, bridge_member->module_idx, bridge_asset_root);
		const bool cable_style =
				bridge_style == crate::bridge_styles::BridgeStyle::Suspension ||
				bridge_style == crate::bridge_styles::BridgeStyle::CableStayed;
		if (bridge_member) {
			if (const auto *parts = bridge_surface.parts_of(way.id))
				crate::bridge_decks::render(editor, bridge_member->deck_design, *parts);
			else
				crate::bridge_decks::render(editor, bridge_surface,
						bridge_member->deck_design, bridge_path, block_range,
						bridge_member->lit);
		}
		if (!schematic && (!cable_style || bridge_pylons))
			crate::bridge_styles::decorate_bridge_above_deck(editor, bridge_style,
					bridge_surface, bridge_path, block_range, start_is_boundary,
					end_is_boundary, bridge_pylons, bridge_cable_span);
	}
	if (editor.kerb_strips) {
		for (const auto &cell : editor.kerb_strips->of(way.id)) {
			const int x = cell.cell.first, z = cell.cell.second;
			const int y = editor.get_absolute_y(cell.from.first, 0, cell.from.second);
			const auto block = paving_block(x, z, block_types);
			editor.set_block_absolute(block, x, y, z, std::nullopt, protected_surfaces);
		}
	}
}

std::optional<RoadStep> RoadStep::between(
		std::tuple<int, int, int> a, std::tuple<int, int, int> b, int half_width)
{
	const auto [ax, ay, az] = a;
	const auto [bx, by, bz] = b;
	if (std::abs(ay - by) != 1 || std::max(std::abs(ax - bx), std::abs(az - bz)) != 1)
		return std::nullopt;
	const auto high = ay > by ? a : b;
	const auto low = ay > by ? b : a;
	return RoadStep{std::get<0>(high), std::get<1>(high), std::get<2>(high),
			std::get<0>(low) - std::get<0>(high), std::get<2>(low) - std::get<2>(high),
			half_width};
}

void append_tunnel_road_steps(const ProcessedWay &way,
		const std::vector<HighwayTunnelCell> &cells, std::size_t first,
		std::vector<RoadStep> &steps)
{
	const auto highway = surface_highway_type(way);
	if (!highway || !is_carriageway(*highway) || first >= cells.size())
		return;
	const auto palette = surface_palette_view(*highway, way.tags);
	const auto &road_mix = default_road_mix();
	if (palette.size() != road_mix.size() ||
			!std::equal(palette.begin(), palette.end(), road_mix.begin()))
		return;
	for (std::size_t i = std::max<std::size_t>(first + 1, 1); i < cells.size(); ++i) {
		const auto &a = cells[i - 1];
		const auto &b = cells[i];
		if (auto step = RoadStep::between(
					{a.x, a.road_y, a.z}, {b.x, b.road_y, b.z}, b.half_width))
			steps.push_back(*step);
	}
}

void append_tunnel_road_stripes(const ProcessedWay &way,
		const std::vector<HighwayTunnelCell> &cells, std::size_t first, const Args &args,
		const crate::road_markings::RoadMarkingIndex &markings,
		std::vector<RoadStripe> &stripes)
{
	const auto highway = surface_highway_type(way);
	if (!highway || !is_carriageway(*highway) || first >= cells.size() ||
			cells[first].palette.size() != default_road_mix().size() ||
			!std::equal(cells[first].palette.begin(), cells[first].palette.end(),
					default_road_mix().begin()))
		return;
	const int half = highway_block_range(*highway, way.tags, args.scale);
	const auto lines = lane_lines(*highway, way.tags, half, markings, args.road_detail);
	if (lines.empty())
		return;
	const auto *marks = markings.way(way.id);
	const bool fast = fast_road(*highway, way.tags);
	const int dash_on =
			std::max(1, static_cast<int>(std::lround((fast ? 6.0 : 3.0) * args.scale)));
	const int dash_off =
			std::max(1, static_cast<int>(std::lround((fast ? 12.0 : 6.0) * args.scale)));
	const auto [dash_length_value, dash_period_value] = road_detail::dash_pattern(
			args.road_detail, {static_cast<std::uint32_t>(dash_on),
									  static_cast<std::uint32_t>(dash_on + dash_off)});
	const int dash_length = static_cast<int>(dash_length_value);
	const int dash_period = static_cast<int>(dash_period_value);
	std::size_t start = first;
	for (std::size_t node = 1; node < way.nodes.size(); ++node) {
		const auto &a = way.nodes[node - 1];
		const auto &b = way.nodes[node];
		const int dx = b.x - a.x, dz = b.z - a.z;
		const auto length_cells =
				static_cast<std::size_t>(std::max(std::abs(dx), std::abs(dz)));
		if (length_cells == 0)
			continue;
		if (start + length_cells >= cells.size())
			break;
		const float length = std::hypot(static_cast<float>(dx), static_cast<float>(dz));
		const float normal_x = -static_cast<float>(dz) / length;
		const float normal_z = static_cast<float>(dx) / length;
		for (std::size_t i = 0; i <= length_cells; ++i) {
			const auto &cell = cells[start + i];
			const auto t = static_cast<std::uint32_t>(start + i - first);
			if (marks && marks->in_gap(t))
				continue;
			const std::int64_t phase = marks ? marks->dash_phase(t) : t;
			const int dash_phase =
					static_cast<int>(((phase % dash_period) + dash_period) % dash_period);
			const bool dash = dash_phase < dash_length;
			for (const auto &line : lines) {
				if (!line.solid && !dash)
					continue;
				const int x =
						static_cast<int>(std::lround(cell.x + normal_x * line.offset));
				const int z =
						static_cast<int>(std::lround(cell.z + normal_z * line.offset));
				const bool beyond = std::any_of(cell.faces.begin(), cell.faces.end(),
						[&](const PortalFace &face) {
							return (x - face.at.first) * face.out.first +
										   (z - face.at.second) * face.out.second >
								   0;
						});
				if (!beyond)
					stripes.push_back({x, cell.road_y, z, line.block});
			}
		}
		start += length_cells;
	}
}

void append_tunnel_road_entrances(const ProcessedWay &way,
		const std::vector<HighwayTunnelCell> &cells, std::size_t first,
		const TunnelPortalMap &portals, std::vector<RoadEntrance> &entrances)
{
	const auto *bore = portals.bore(way.id);
	const auto highway = surface_highway_type(way);
	if (!bore || !highway || !is_carriageway(*highway) || first >= cells.size() ||
			cells.size() == first ||
			cells[first].palette.size() != default_road_mix().size() ||
			!std::equal(cells[first].palette.begin(), cells[first].palette.end(),
					default_road_mix().begin()))
		return;
	for (std::size_t end = 0; end < 2; ++end) {
		if (!bore->building[end])
			continue;
		const auto &cell = cells[end == 0 ? first : cells.size() - 1];
		if (cell.faces.empty())
			continue;
		const auto face = std::find_if(cell.faces.begin(), cell.faces.end(),
				[&](const auto &f) { return f.at == std::pair{cell.x, cell.z}; });
		if (face != cell.faces.end())
			entrances.push_back({face->at.first, face->at.second, face->out.first,
					face->out.second, cell.road_y, cell.half_width});
	}
}

void finish_road_entrances(crate::world_editor::WorldEditor &editor,
		const std::vector<RoadEntrance> &entrances)
{
	using namespace crate::block_definitions;
	static const std::vector<Block> door_halves{OAK_DOOR, OAK_DOOR_UPPER, BIRCH_DOOR,
			SPRUCE_DOOR_LOWER, SPRUCE_DOOR_UPPER, DARK_OAK_DOOR_LOWER,
			DARK_OAK_DOOR_UPPER, IRON_DOOR, CRIMSON_DOOR, WAXED_EXPOSED_COPPER_DOOR};
	static const std::vector<Block> rails{RAIL, RAIL_NORTH_SOUTH, RAIL_EAST_WEST,
			RAIL_ASCENDING_EAST, RAIL_ASCENDING_WEST, RAIL_ASCENDING_NORTH,
			RAIL_ASCENDING_SOUTH, RAIL_NORTH_EAST, RAIL_NORTH_WEST, RAIL_SOUTH_EAST,
			RAIL_SOUTH_WEST};
	const auto same_kind = [](const Block &a, const Block &b) {
		return a.id() == b.id();
	};
	const auto in_palette = [&](const std::vector<Block> &palette, const Block &block) {
		return std::any_of(palette.begin(), palette.end(),
				[&](const Block &candidate) { return same_kind(candidate, block); });
	};
	const auto &road_mix = default_road_mix();
	for (const auto &portal : entrances) {
		for (int ox = -portal.half_width; ox <= portal.half_width; ++ox) {
			for (int oz = -portal.half_width; oz <= portal.half_width; ++oz) {
				if (std::abs(ox * portal.out_x + oz * portal.out_z) > 2)
					continue;
				const int x = portal.x + ox, z = portal.z + oz, y = portal.road_y;
				const auto surface = editor.get_block_absolute(x, y, z);
				if (!surface ||
						(!in_palette(road_mix, *surface) &&
								!same_kind(*surface, WHITE_CONCRETE) &&
								!same_kind(*surface, YELLOW_CONCRETE)) ||
						editor.in_door_way(x, z))
					continue;
				bool doorway_above = false;
				for (int h = y + 1; h <= y + 5; ++h) {
					const auto above = editor.get_block_absolute(x, h, z);
					if (above && in_palette(door_halves, *above)) {
						doorway_above = true;
						break;
					}
				}
				if (doorway_above)
					continue;
				for (int h = y + 1; h < y + 5; ++h) {
					const auto block = editor.get_block_absolute(x, h, z);
					// Rust skips a gap in the facade and continues looking for masonry
					// above it; a non-masonry block or protected overhead feature ends
					// the opening.
					if (!block)
						continue;
					if (!same_kind(*block, STONE_BRICKS) &&
							!same_kind(*block, CRACKED_STONE_BRICKS) &&
							!same_kind(*block, MOSSY_STONE_BRICKS) &&
							!same_kind(*block, POLISHED_ANDESITE))
						break;
					const auto above = editor.get_block_absolute(x, h + 1, z);
					if (above && (in_palette(rails, *above) ||
										 same_kind(*above, GRAY_CONCRETE_POWDER) ||
										 same_kind(*above, LIGHT_GRAY_CONCRETE_POWDER) ||
										 same_kind(*above, GRAVEL) ||
										 same_kind(*above, SAND) ||
										 same_kind(*above, RED_SAND)))
						break;
					editor.set_block_absolute(
							AIR, x, h, z, std::vector<Block>{*block}, std::nullopt);
				}
			}
		}
	}
}

void finish_road_stripes(
		crate::world_editor::WorldEditor &editor, const std::vector<RoadStripe> &stripes)
{
	const auto &road_mix = default_road_mix();
	const auto same_kind = [](const Block &a, const Block &b) {
		return a.id() == b.id();
	};
	for (const auto &stripe : stripes) {
		int y = stripe.y;
		const auto on_road = [&](int check_y) {
			const auto block = editor.get_block_absolute(stripe.x, check_y, stripe.z);
			return block && std::any_of(road_mix.begin(), road_mix.end(),
									[&](const Block &candidate) {
										return same_kind(candidate, *block);
									});
		};
		if (!on_road(y))
			continue;
		while (on_road(y + 1))
			++y;
		if (!editor.block_exists_absolute(stripe.x, y + 1, stripe.z) &&
				!editor.block_exists_absolute(stripe.x, y + 2, stripe.z))
			editor.set_block_absolute(stripe.paint, stripe.x, y, stripe.z,
					std::vector<Block>(road_mix.begin(), road_mix.end()), std::nullopt);
	}
}

void finish_road_steps(
		crate::world_editor::WorldEditor &editor, const std::vector<RoadStep> &steps)
{
	using namespace crate::block_definitions;
	const auto &road_mix = default_road_mix();
	const auto same_kind = [](const Block &a, const Block &b) {
		return a.id() == b.id();
	};
	const auto asphalt = [&](Block block) {
		return same_kind(block, WHITE_CONCRETE) || same_kind(block, YELLOW_CONCRETE) ||
			   std::any_of(road_mix.begin(), road_mix.end(), [&](const Block &candidate) {
				   return same_kind(candidate, block);
			   });
	};
	const auto road_adjacent = [&](int x, int y, int z) {
		const auto block = editor.get_block_absolute(x, y, z);
		if (!block)
			return false;
		if (asphalt(*block) || same_kind(*block, RED_TERRACOTTA) ||
				same_kind(*block, RED_CONCRETE) || same_kind(*block, GRAY_CONCRETE) ||
				same_kind(*block, BLACK_CONCRETE) || same_kind(*block, GRAVEL) ||
				same_kind(*block, DIRT_PATH) ||
				same_kind(*block, LIGHT_GRAY_CONCRETE_POWDER) ||
				same_kind(*block, ANDESITE) || same_kind(*block, SMOOTH_STONE) ||
				same_kind(*block, COBBLESTONE) || same_kind(*block, COBBLED_DEEPSLATE) ||
				same_kind(*block, STONE_BRICKS) || same_kind(*block, POLISHED_ANDESITE))
			return true;
		return false;
	};
	std::vector<std::tuple<int, int, int, Block>> treads;
	for (const auto &step : steps) {
		const int cx = step.high_x, y = step.high_y, cz = step.high_z;
		const auto clear = [&](int x, int z) {
			return !editor.block_exists_absolute(x, y + 1, z) &&
				   !editor.block_exists_absolute(x, y + 2, z);
		};
		const auto tread_at = [&](int x, int surface_y, int z) {
			const auto block = editor.get_block_absolute(x, surface_y, z);
			return block && asphalt(*block) &&
				   !editor.block_exists_absolute(x, surface_y + 1, z) &&
				   !editor.block_exists_absolute(x, surface_y + 2, z);
		};
		for (int x = cx - step.half_width; x <= cx + step.half_width; ++x) {
			for (int z = cz - step.half_width; z <= cz + step.half_width; ++z) {
				const auto surface = editor.get_block_absolute(x, y, z);
				if (!surface || !asphalt(*surface) || !clear(x, z))
					continue;
				const auto edge = [&](int dx, int dz) {
					return (dx != 0 || dz != 0) && tread_at(x + dx, y - 1, z + dz) &&
						   tread_at(x - dx, y, z - dz);
				};
				if (!edge(step.down_x, 0) && !edge(0, step.down_z))
					continue;
				bool higher_road = false;
				for (const auto [dx, dz] : {std::pair{1, 0}, {-1, 0}, {0, 1}, {0, -1}})
					higher_road = higher_road || road_adjacent(x + dx, y + 1, z + dz);
				if (!higher_road)
					treads.emplace_back(x, y, z, *surface);
			}
		}
	}
	for (const auto &[x, y, z, surface] : treads) {
		const Block slab = same_kind(surface, WHITE_CONCRETE)	 ? SMOOTH_QUARTZ_SLAB
						   : same_kind(surface, YELLOW_CONCRETE) ? BAMBOO_SLAB
																 : POLISHED_TUFF_SLAB;
		editor.set_block_absolute(
				slab, x, y, z, std::vector<Block>{surface}, std::nullopt);
	}
}

void generate_highways(crate::world_editor::WorldEditor &editor,
		const crate::osm_parser::ProcessedElement &element, const crate::args::Args &args,
		const std::vector<crate::osm_parser::ProcessedElement> &all_elements,
		const std::optional<std::chrono::duration<double>> &floodfill_timeout,
		const crate::RoadMaskBitmap &road_mask,
		const crate::bridges::BridgeStructureMap &bridge_structures,
		const crate::bridges::BridgeSurfaceMap &bridge_surface,
		const TunnelPortalMap &tunnel_portals,
		const crate::CoordinateBitmap *tunnel_footprint)
{
	auto highway_connectivity = build_highway_connectivity_map(all_elements, args.scale);
	if (args.one_world_run) {
		const auto [min_x, min_z] = editor.get_min_coords();
		const auto [max_x, max_z] = editor.get_max_coords();
		highway_connectivity.meet_at_edge_of(
				crate::cartesian::XZBBox::rect_from_min_max(min_x, min_z, max_x, max_z));
	}
	const auto [anchor_lat, anchor_lon] = editor.geo_anchor();
	const auto regional_markings =
			crate::road_markings::RoadMarkingIndex::build(all_elements, args.scale,
					crate::decals::detect_region(anchor_lat, anchor_lon));
	if (editor.car_network && element.is_way())
		editor.car_network->place_way(editor, element.as_way().id);
	std::vector<RoadStep> steps;
	generate_highways_internal(editor, element, args, highway_connectivity, nullptr,
			floodfill_timeout, road_mask, bridge_structures, bridge_surface,
			tunnel_portals, regional_markings, tunnel_footprint, nullptr, nullptr,
			&steps);
	finish_road_steps(editor, steps);
}

void generate_highways(crate::world_editor::WorldEditor &editor,
		const crate::osm_parser::ProcessedElement &element, const crate::args::Args &args,
		const std::vector<crate::osm_parser::ProcessedElement> &all_elements,
		const std::optional<std::chrono::duration<double>> &floodfill_timeout)
{
	static const crate::RoadMaskBitmap empty_road_mask =
			crate::RoadMaskBitmap::new_empty();
	static const crate::bridges::BridgeStructureMap empty_bridge_structures;
	static const crate::bridges::BridgeSurfaceMap empty_bridge_surface;
	static const TunnelPortalMap empty_tunnel_portals;
	generate_highways(editor, element, args, all_elements, floodfill_timeout,
			empty_road_mask, empty_bridge_structures, empty_bridge_surface,
			empty_tunnel_portals, nullptr);
}

void mark_crossings_for_ground(crate::world_editor::WorldEditor &editor,
		const std::vector<crate::osm_parser::ProcessedElement> &elements,
		const crate::road_markings::RoadMarkingIndex &markings, double scale)
{
	const auto [min_x, min_z] = editor.get_min_coords();
	const auto [max_x, max_z] = editor.get_max_coords();
	const auto in_ground_bounds = [&](int x, int z, int margin) {
		return x >= min_x - margin && x <= max_x + margin && z >= min_z - margin &&
			   z <= max_z + margin;
	};
	for (const auto &element : elements) {
		if (!element.is_way())
			continue;
		const auto &way = element.as_way();
		if (way.nodes.size() < 2)
			continue;
		const auto crossing_paint = markings.crossing_way_paint(way);
		const auto *crossing_clips =
				crossing_paint ? markings.crossing_clips(way.id) : nullptr;
		std::vector<std::optional<int>> kept_cores;
		std::vector<CutCellMemo> cut_memos;
		if (crossing_clips) {
			kept_cores.reserve(crossing_clips->size());
			for (const auto &clip : *crossing_clips)
				kept_cores.push_back(clip.kept_core([&editor](int x, int z) {
					return editor.narrows_to_paths() && editor.on_mapped_path(x, z);
				}));
			cut_memos.resize(crossing_clips->size());
		}
		const auto on_kept_crossing = [&](int x, int z) {
			if (!crossing_clips)
				return false;
			for (std::size_t ci = 0; ci < crossing_clips->size(); ++ci) {
				const auto &clip = (*crossing_clips)[ci];
				if (!clip.contains(x, z))
					continue;
				const auto core = kept_cores[ci];
				if (!core || clip.in_core(*core, x, z))
					return true;
				const auto centre =
						clip.nearest_centre(x, z).value_or(std::pair<int, int>{x, z});
				int dx = x - centre.first;
				int dz = z - centre.second;
				const auto in_stamp = [](int sx, int sz, int half) {
					return sx * sx + sz * sz <= half * half + half;
				};
				while (!in_stamp(dx, dz, *core)) {
					const int px = centre.first + dx;
					const int pz = centre.second + dz;
					const bool cut = cut_memos[ci].get_or(px, pz, [&] {
						const auto paved = [&](int sx, int sz) {
							return editor.on_wall_footprint(sx, sz) ||
								   clip.in_core(*core, sx, sz);
						};
						const bool kept = clip.verges()
												  ? editor.keeps_its_ground(px, pz, paved)
												  : editor.keeps_a_pit(px, pz, paved);
						return editor.on_wall_footprint(px, pz) ||
							   editor.on_mapped_path(px, pz) ||
							   editor.is_mapped_water(px, pz) || kept;
					});
					if (cut)
						break;
					const double length =
							std::hypot(static_cast<double>(dx), static_cast<double>(dz));
					if (length == 0.0)
						break;
					const double keep = (length - 1.0) / length;
					const int next_x = static_cast<int>(std::round(dx * keep));
					const int next_z = static_cast<int>(std::round(dz * keep));
					if (next_x == dx && next_z == dz)
						break;
					dx = next_x;
					dz = next_z;
				}
				if (in_stamp(dx, dz, *core))
					return true;
			}
			return false;
		};
		std::unordered_set<std::uint32_t> transverse_crossings;
		if (const auto *way_marks = markings.way(way.id))
			for (const auto &mark : way_marks->marks)
				if (mark.kind == crate::road_markings::TransverseMark::Kind::Zebra ||
						mark.kind ==
								crate::road_markings::TransverseMark::Kind::CrossingLines)
					transverse_crossings.insert(mark.t);
		if ((!crossing_paint || !crossing_clips || crossing_clips->empty()) &&
				transverse_crossings.empty())
			continue;

		const auto highway_type = surface_highway_type(way);
		const int half_width =
				highway_type ? highway_block_range(*highway_type, way.tags, scale) : 0;
		std::size_t distance = 0;
		for (std::size_t segment = 1; segment < way.nodes.size(); ++segment) {
			const auto &a = way.nodes[segment - 1];
			const auto &b = way.nodes[segment];
			const auto points =
					crate::bresenham::bresenham_line(a.x, 0, a.z, b.x, 0, b.z);
			const double dx = static_cast<double>(b.x - a.x);
			const double dz = static_cast<double>(b.z - a.z);
			const double length = std::hypot(dx, dz);
			const double normal_x = length > 0.0 ? -dz / length : 0.0;
			const double normal_z = length > 0.0 ? dx / length : 0.0;
			for (std::size_t i = 0; i < points.size(); ++i) {
				const auto t = distance + i;
				const int x = std::get<0>(points[i]);
				const int z = std::get<2>(points[i]);
				if (crossing_clips && in_ground_bounds(x, z, 2) && on_kept_crossing(x, z))
					editor.mark_crossing(x, z);

				if (!transverse_crossings.contains(static_cast<std::uint32_t>(t)) ||
						length == 0.0)
					continue;
				for (int lateral = -half_width - 1; lateral <= half_width + 1;
						++lateral) {
					const int px = static_cast<int>(std::lround(x + normal_x * lateral));
					const int pz = static_cast<int>(std::lround(z + normal_z * lateral));
					if (in_ground_bounds(px, pz, 2))
						editor.mark_crossing(px, pz);
				}
			}
			distance += points.size() > 0 ? points.size() - 1 : 0;
		}
	}
}

void generate_aeroway_impl(crate::world_editor::WorldEditor &editor,
		const crate::osm_parser::ProcessedWay &way, const crate::args::Args &args,
		const crate::FloodFillCache *fill_cache)
{
	const bool runway = way.tags.get("aeroway") == "runway";
	const bool taxiway = way.tags.get("aeroway") == "taxiway";
	const auto aeroway = way.tags.get("aeroway");
	const bool stopway = aeroway == "stopway";
	const bool stand_line = aeroway == "parking_position" || aeroway == "taxilane";
	const bool closed = way.nodes.size() >= 4 &&
						way.nodes.front().x == way.nodes.back().x &&
						way.nodes.front().z == way.nodes.back().z;
	const auto area_kind = way.tags.get("area:aeroway");
	const auto ordinary_area_kind =
			aeroway == "apron" || (way.tags.get("area") == "yes" && (runway || taxiway));
	const bool runway_area =
			closed &&
			(area_kind == "runway" || area_kind == "stopway" || area_kind == "blastpad" ||
					area_kind == "blast_pad" ||
					(area_kind.empty() && ordinary_area_kind && (runway || stopway)));
	const bool apron_area =
			closed &&
			(area_kind == "taxiway" || area_kind == "apron" ||
					area_kind == "parking_position" ||
					(area_kind.empty() && ordinary_area_kind && !runway && !stopway));
	if (runway_area || apron_area) {
		std::optional<Block> unpaved;
		const auto surface = way.tags.get("surface");
		static const std::unordered_set<std::string> unpaved_surfaces{"grass", "dirt",
				"ground", "earth", "soil", "unpaved", "gravel", "fine_gravel",
				"compacted", "sand", "clay", "mud"};
		if (unpaved_surfaces.contains(surface))
			if (const auto palette = crate::surfaces::get_blocks_for_surface(surface);
					!palette.empty())
				unpaved = palette.front();
		const Block block = unpaved.value_or(
				runway_area ? crate::block_definitions::GRAY_CONCRETE
							: crate::block_definitions::LIGHT_GRAY_CONCRETE);
		std::vector<std::pair<int, int>> outline;
		std::vector<std::pair<int, int>> uncached_cells;
		if (!fill_cache) {
			outline.reserve(way.nodes.size());
			for (const auto &node : way.nodes)
				outline.emplace_back(node.x, node.z);
			uncached_cells = crate::floodfill::flood_fill_area(outline);
		}
		const auto cached_cells = fill_cache
										  ? fill_cache->get_or_compute(way, args.timeout)
										  : FloodFillResult{};
		const auto &cells = fill_cache ? *cached_cells : uncached_cells;
		const std::vector<Block> runway_overwrites{
				crate::block_definitions::LIGHT_GRAY_CONCRETE,
				crate::block_definitions::YELLOW_CONCRETE};
		const std::optional<std::vector<Block>> over =
				block == crate::block_definitions::GRAY_CONCRETE
						? std::optional<std::vector<Block>>(runway_overwrites)
						: std::nullopt;
		for (const auto &[x, z] : cells)
			if (!editor.nested_area_owns(x, z))
				editor.set_block(block, x, 0, z, over, std::nullopt);
		return;
	}
	if (!(runway || taxiway || stand_line || stopway))
		return;
	std::optional<Block> unpaved;
	const auto surface = way.tags.get("surface");
	static const std::unordered_set<std::string> unpaved_surfaces{"grass", "dirt",
			"ground", "earth", "soil", "unpaved", "gravel", "fine_gravel", "compacted",
			"sand", "clay", "mud"};
	if (unpaved_surfaces.contains(surface))
		if (const auto palette = crate::surfaces::get_blocks_for_surface(surface);
				!palette.empty())
			unpaved = palette.front();
	double half_width_m = stand_line ? 2.5 : 12.0;
	if (!stand_line)
		if (const auto metres = parse_width_tag_m(way.tags))
			half_width_m = std::clamp(*metres * 0.5, 6.0, 40.0);
	const int half_width =
			std::max(1, static_cast<int>(std::round(half_width_m * args.scale)));
	const auto base = unpaved.value_or(
			runway || stopway ? crate::block_definitions::GRAY_CONCRETE
							  : crate::block_definitions::LIGHT_GRAY_CONCRETE);
	const std::vector<crate::block_definitions::Block> runway_overwrites = {
			crate::block_definitions::LIGHT_GRAY_CONCRETE,
			crate::block_definitions::YELLOW_CONCRETE};
	std::optional<std::vector<crate::block_definitions::Block>> base_over;
	if (runway && !unpaved)
		base_over = runway_overwrites;
	struct AerowayPoint
	{
		int x, z;
		float ux, uz, distance;
	};
	std::vector<AerowayPoint> points;
	float distance_from_start = 0.0f;
	for (size_t i = 1; i < way.nodes.size(); ++i) {
		const int x1 = way.nodes[i - 1].x, z1 = way.nodes[i - 1].z;
		const int x2 = way.nodes[i].x, z2 = way.nodes[i].z;
		const float length = std::max(1.0e-6f,
				std::hypot(static_cast<float>(x2 - x1), static_cast<float>(z2 - z1)));
		const float ux = static_cast<float>(x2 - x1) / length;
		const float uz = static_cast<float>(z2 - z1) / length;
		for (auto [x, y, z] : crate::bresenham::bresenham_line(x1, 0, z1, x2, 0, z2)) {
			if (!points.empty() && points.back().x == x && points.back().z == z)
				continue;
			if (!points.empty())
				distance_from_start += std::hypot(static_cast<float>(x - points.back().x),
						static_cast<float>(z - points.back().z));
			points.push_back({x, z, ux, uz, distance_from_start});
		}
	}
	for (const auto &point : points)
		for (int dx = -half_width; dx <= half_width; ++dx)
			for (int dz = -half_width; dz <= half_width; ++dz)
				editor.set_block(
						base, point.x + dx, 0, point.z + dz, base_over, std::nullopt);
	if (stopway || unpaved)
		return;
	const std::vector<crate::block_definitions::Block> over_base = {base};
	for (const auto &point : points) {
		const int x = point.x, z = point.z;
		if (taxiway || stand_line)
			editor.set_block(crate::block_definitions::YELLOW_CONCRETE, x, 0, z,
					over_base, std::nullopt);
		const float dash_on = std::max(1.0f, 10.0f * static_cast<float>(args.scale));
		const float dash_off = std::max(1.0f, 6.0f * static_cast<float>(args.scale));
		if (runway && std::fmod(point.distance, dash_on + dash_off) < dash_on)
			editor.set_block(crate::block_definitions::WHITE_CONCRETE, x, 0, z, over_base,
					std::nullopt);
		if (runway) {
			const float inset = std::max(0.0f, static_cast<float>(half_width) - 1.0f);
			const int ox = static_cast<int>(std::lround(-point.uz * inset));
			const int oz = static_cast<int>(std::lround(point.ux * inset));
			editor.set_block(crate::block_definitions::WHITE_CONCRETE, x + ox, 0, z + oz,
					over_base, std::nullopt);
			editor.set_block(crate::block_definitions::WHITE_CONCRETE, x - ox, 0, z - oz,
					over_base, std::nullopt);
		}
	}
}

namespace
{
constexpr double HELIPAD_RING_FRACTION = 0.85;

std::optional<double> roof_ring_radius(
		const std::vector<std::pair<int, int>> &cells, int cx, int cz, double radius)
{
	if (cells.empty())
		return std::nullopt;
	std::unordered_set<std::uint64_t> area;
	area.reserve(cells.size());
	const auto key = [](int x, int z) {
		return (static_cast<std::uint64_t>(static_cast<std::uint32_t>(x)) << 32) |
			   static_cast<std::uint32_t>(z);
	};
	for (const auto &[x, z] : cells)
		area.insert(key(x, z));
	const int limit = static_cast<int>(std::ceil(radius));
	double r2 = radius * radius;
	for (int dz = -limit; dz <= limit; ++dz) {
		for (int dx = -limit; dx <= limit; ++dx) {
			const double d2 = static_cast<double>(dx * dx + dz * dz);
			if (d2 < r2 && !area.contains(key(cx + dx, cz + dz)))
				r2 = d2;
		}
	}
	return r2 >= 25.0 ? std::optional<double>(std::sqrt(r2)) : std::nullopt;
}

void paint_roof_helipad(WorldEditor &editor,
		const std::vector<std::pair<int, int>> &cells, int cx, int cz,
		std::pair<int, Block> surface, double radius)
{
	const auto [y, cover] = surface;
	if (!std::all_of(cells.begin(), cells.end(), [&](const auto &cell) {
			const auto [x, z] = cell;
			const auto current = editor.get_block_absolute(x, y, z);
			return y >= editor.get_ground_level(x, z) + 3 && current &&
				   current->id() == cover.id() &&
				   editor.highest_block_between(x, z, y,
						   std::numeric_limits<int>::max()) == std::optional<int>(y);
		}))
		return;
	const int bar = rust_numeric::round_i32(0.36 * radius);
	const int height = static_cast<int>(0.54 * radius);
	const int stroke = static_cast<int>(radius / 14.0);
	for (const auto &[x, z] : cells) {
		const int dx = std::abs(x - cx), dz = std::abs(z - cz);
		const double distance =
				std::hypot(static_cast<double>(dx), static_cast<double>(dz));
		const Block block =
				(std::abs(dx - bar) <= stroke && dz <= height) ||
								(dz <= stroke && dx <= bar)
						? (cover == crate::block_definitions::WHITE_CONCRETE
										  ? crate::block_definitions::QUARTZ_BLOCK
										  : crate::block_definitions::WHITE_CONCRETE)
				: (distance >= radius - std::max(radius * 0.10, 1.2) && distance < radius)
						? (cover == crate::block_definitions::YELLOW_CONCRETE
										  ? crate::block_definitions::YELLOW_TERRACOTTA
										  : crate::block_definitions::YELLOW_CONCRETE)
						: (cover == crate::block_definitions::GRAY_CONCRETE
										  ? crate::block_definitions::SMOOTH_BASALT
										  : crate::block_definitions::GRAY_CONCRETE);
		editor.set_block_absolute(
				block, x, y, z, std::vector<Block>{cover}, std::nullopt);
	}
}

void paint_helipad(WorldEditor &editor, const std::vector<std::pair<int, int>> &cells,
		int cx, int cz, const CoordinateBitmap &building_footprints,
		const std::string &location, std::optional<std::pair<int, int>> site)
{
	if (cells.empty())
		return;
	const auto covered = std::count_if(cells.begin(), cells.end(), [&](const auto &p) {
		return building_footprints.contains(p.first, p.second);
	});
	const double radius = std::sqrt(static_cast<double>(cells.size()) / M_PI);
	if (site && (location.empty() || location == "roof" || location == "rooftop") &&
			editor.mapped_roofs) {
		if (const auto surface =
						editor.mapped_roofs->surface(site->first, site->second)) {
			if (covered == static_cast<std::ptrdiff_t>(cells.size())) {
				const double ring_radius = std::max(2.5, radius * HELIPAD_RING_FRACTION);
				if (const auto ring = roof_ring_radius(
							cells, site->first, site->second, ring_radius))
					paint_roof_helipad(
							editor, cells, site->first, site->second, *surface, *ring);
			}
			return;
		}
	}
	if (location == "roof" || location == "rooftop")
		return;
	// Mostly-rooftop pads are deliberately left to building processing.
	if (covered * 2 > static_cast<std::ptrdiff_t>(cells.size()))
		return;
	const double ring_radius = std::max(2.5, radius * HELIPAD_RING_FRACTION);
	const int bar_half_h = std::clamp(static_cast<int>(radius * .45), 2, 6);
	const int bar_half_w = std::clamp(static_cast<int>(radius * .30), 1, 4);
	for (const auto &[x, z] : cells) {
		if (!building_footprints.contains(x, z))
			editor.set_block(crate::block_definitions::LIGHT_GRAY_CONCRETE, x, 0, z,
					std::nullopt, std::nullopt);
	}
	const std::vector<crate::block_definitions::Block> over_base = {
			crate::block_definitions::LIGHT_GRAY_CONCRETE};
	for (const auto &[x, z] : cells) {
		if (building_footprints.contains(x, z))
			continue;
		const int dx = x - cx, dz = z - cz;
		const double distance = std::sqrt(static_cast<double>(dx * dx + dz * dz));
		const bool on_ring = distance >= ring_radius - 1.2 && distance < ring_radius;
		const bool on_h = (std::abs(dx) == bar_half_w && std::abs(dz) <= bar_half_h) ||
						  (dz == 0 && std::abs(dx) <= bar_half_w);
		if (on_ring || on_h)
			editor.set_block(crate::block_definitions::WHITE_CONCRETE, x, 0, z, over_base,
					std::nullopt);
	}
	if (radius >= 5.0 && !building_footprints.contains(cx, cz))
		structures::maybe_place_helicopter(editor, cx, cz);
}

void paint_helipad_disc(WorldEditor &editor, int cx, int cz, const Args &args,
		const CoordinateBitmap &building_footprints, const std::string &location)
{
	const int radius =
			std::max(4, rust_numeric::round_i32(HELIPAD_NODE_RADIUS_M * args.scale));
	std::vector<std::pair<int, int>> cells;
	for (int dx = -radius; dx <= radius; ++dx)
		for (int dz = -radius; dz <= radius; ++dz)
			if (dx * dx + dz * dz <= radius * radius)
				cells.emplace_back(cx + dx, cz + dz);
	paint_helipad(
			editor, cells, cx, cz, building_footprints, location, std::pair{cx, cz});
}
} // namespace

void generate_aeroway(WorldEditor &editor, const ProcessedWay &way, const Args &args)
{
	generate_aeroway_impl(editor, way, args, nullptr);
}

std::optional<AerowayAreaKind> aeroway_area_kind(const ProcessedWay &way)
{
	const auto aeroway = way.tags.get("aeroway");
	const bool runway = aeroway == "runway";
	const bool taxiway = aeroway == "taxiway";
	const bool stopway = aeroway == "stopway";
	const bool closed = way.nodes.size() >= 4 &&
						way.nodes.front().x == way.nodes.back().x &&
						way.nodes.front().z == way.nodes.back().z;
	if (!closed)
		return std::nullopt;
	const auto area_kind = way.tags.get("area:aeroway");
	const bool ordinary_area_kind =
			aeroway == "apron" || (way.tags.get("area") == "yes" && (runway || taxiway));
	const bool runway_area =
			area_kind == "runway" || area_kind == "stopway" || area_kind == "blastpad" ||
			area_kind == "blast_pad" ||
			(area_kind.empty() && ordinary_area_kind && (runway || stopway));
	const bool apron_area =
			area_kind == "taxiway" || area_kind == "apron" ||
			area_kind == "parking_position" ||
			(area_kind.empty() && ordinary_area_kind && !runway && !stopway);
	if (runway_area)
		return AerowayAreaKind::Runway;
	if (apron_area)
		return AerowayAreaKind::Apron;
	return std::nullopt;
}

bool is_aeroway_area(const ProcessedWay &way)
{
	return aeroway_area_kind(way).has_value();
}

std::optional<crate::block_definitions::Block> aeroway_area_block(const ProcessedWay &way)
{
	const auto kind = aeroway_area_kind(way);
	if (!kind)
		return std::nullopt;
	const auto surface = way.tags.get("surface");
	static const std::unordered_set<std::string> unpaved_surfaces{"grass", "dirt",
			"ground", "earth", "soil", "unpaved", "gravel", "fine_gravel", "compacted",
			"sand", "clay", "mud"};
	if (unpaved_surfaces.contains(surface))
		return std::nullopt;
	return *kind == AerowayAreaKind::Runway
				   ? crate::block_definitions::GRAY_CONCRETE
				   : crate::block_definitions::LIGHT_GRAY_CONCRETE;
}

void generate_helipad_node(WorldEditor &editor, const ProcessedNode &node,
		const Args &args, const CoordinateBitmap &building_footprints)
{
	paint_helipad_disc(
			editor, node.x, node.z, args, building_footprints, node.tags.get("location"));
}

void generate_aeroway(WorldEditor &editor, const ProcessedWay &way, const Args &args,
		const CoordinateBitmap &building_footprints)
{
	if (way.tags.get("aeroway") != "helipad") {
		generate_aeroway_impl(editor, way, args, nullptr);
		return;
	}
	const auto location = way.tags.get("location");
	std::vector<std::pair<int, int>> outline;
	outline.reserve(way.nodes.size());
	for (const auto &node : way.nodes)
		outline.emplace_back(node.x, node.z);
	auto cells = floodfill::flood_fill_area(
			outline, std::optional<std::chrono::duration<double>>{});
	if (cells.empty()) {
		if (!way.nodes.empty())
			paint_helipad_disc(editor, way.nodes.front().x, way.nodes.front().z, args,
					building_footprints, location);
		return;
	}
	std::int64_t sx = 0, sz = 0;
	for (const auto &[x, z] : cells) {
		sx += x;
		sz += z;
	}
	int cx = static_cast<int>(sx / static_cast<std::int64_t>(cells.size()));
	int cz = static_cast<int>(sz / static_cast<std::int64_t>(cells.size()));
	if (std::find(cells.begin(), cells.end(), std::pair<int, int>{cx, cz}) ==
			cells.end()) {
		auto nearest = std::min_element(
				cells.begin(), cells.end(), [&](const auto &a, const auto &b) {
					const auto da = std::int64_t(a.first - cx) * (a.first - cx) +
									std::int64_t(a.second - cz) * (a.second - cz);
					const auto db = std::int64_t(b.first - cx) * (b.first - cx) +
									std::int64_t(b.second - cz) * (b.second - cz);
					return da < db;
				});
		cx = nearest->first;
		cz = nearest->second;
	}
	std::optional<std::pair<int, int>> site;
	if (way.nodes.size() >= 4 && way.nodes.front().x == way.nodes.back().x &&
			way.nodes.front().z == way.nodes.back().z) {
		int min_x = way.nodes.front().x, max_x = min_x;
		int min_z = way.nodes.front().z, max_z = min_z;
		for (const auto &node : way.nodes) {
			min_x = std::min(min_x, node.x);
			max_x = std::max(max_x, node.x);
			min_z = std::min(min_z, node.z);
			max_z = std::max(max_z, node.z);
		}
		if (max_x - min_x >= 2 && max_z - min_z >= 2 &&
				static_cast<std::int64_t>(max_x - min_x + 1) * (max_z - min_z + 1) <=
						static_cast<std::int64_t>(DEFAULT_TILE_SIZE) * DEFAULT_TILE_SIZE)
			site = std::pair{rust_numeric::round_i32((min_x + max_x) / 2.0),
					rust_numeric::round_i32((min_z + max_z) / 2.0)};
	}
	paint_helipad(editor, cells, cx, cz, building_footprints, location, site);
}

void generate_aeroway(WorldEditor &editor, const ProcessedWay &way, const Args &args,
		const CoordinateBitmap &building_footprints, const FloodFillCache &fill_cache)
{
	if (way.tags.get("aeroway") == "helipad") {
		generate_aeroway(editor, way, args, building_footprints);
		return;
	}
	generate_aeroway_impl(editor, way, args, &fill_cache);
}

crate::CoordinateBitmap collect_road_surface_coords(
		const std::vector<crate::osm_parser::ProcessedElement> &elements,
		const crate::world_editor::WorldEditor &editor, const ::XZBBox &xzbbox,
		double scale)
{
	return collect_road_surface_coords(
			elements, editor, xzbbox, scale, WaterDetail::Default);
}

crate::CoordinateBitmap collect_road_surface_coords(
		const std::vector<crate::osm_parser::ProcessedElement> &elements,
		const crate::world_editor::WorldEditor &editor, const ::XZBBox &xzbbox,
		double scale, WaterDetail detail,
		const crate::CoordinateBitmap *building_footprints,
		const crate::CoordinateBitmap *wall_footprints,
		const crate::CoordinateBitmap *mapped_paths, crate::CoordinateBitmap *cut_cells,
		const std::function<bool(const ProcessedElement &)> *element_filter)
{
	crate::CoordinateBitmap bitmap(xzbbox);
	std::vector<std::uint64_t> cut_points;
	const auto *walls = wall_footprints ? wall_footprints : building_footprints;
	const auto in_road_stamp = [](int dx, int dz, int half) {
		return dx * dx + dz * dz <= half * half + half;
	};
	const auto point_key = [](int x, int z) {
		return (std::uint64_t(static_cast<std::uint32_t>(x)) << 32) |
			   static_cast<std::uint32_t>(z);
	};
	std::unordered_set<std::uint64_t> bridge_nodes;
	if (water_detail::drowns_crossing(detail, scale, {})) {
		for (const auto &element : elements) {
			if (element_filter && !(*element_filter)(element))
				continue;
			if (!element.is_way())
				continue;
			const auto &way = element.as_way();
			if (way.tags.get("indoor") == "yes" ||
					way.tags.get("aeroway") == "jet_bridge" ||
					way.tags.get("bridge").empty() || way.tags.get("bridge") == "no")
				continue;
			for (const auto &node : way.nodes)
				bridge_nodes.insert(point_key(node.x, node.z));
		}
	}
	for (const auto &element : elements) {
		if (element_filter && !(*element_filter)(element))
			continue;
		if (!element.is_way())
			continue;
		const auto &way = element.as_way();
		const auto highway_type = surface_highway_type(way);
		if (!highway_type || !tunnel_renders_at_surface(way, &editor, scale))
			continue;

		const int block_range = highway_block_range(*highway_type, way.tags, scale);
		const auto halves = road_width::road_halves(*highway_type, way.tags, scale);
		const auto sides = road_width::kerb_sides(*highway_type, way.tags, scale);
		const int wall_half = road_width::wall_half(*highway_type, way.tags, scale);
		const bool bridge_area = bridges::is_bridge_way(way) &&
								 way.tags.get("area") != "yes" &&
								 !((way.tags.get("highway") == "platform" ||
										   way.tags.get("highway") == "bus_stop") &&
										 way.nodes.size() > 2 &&
										 way.nodes.front().x == way.nodes.back().x &&
										 way.nodes.front().z == way.nodes.back().z);
		const auto kept_by_walls = kept_core(
				way, *highway_type, scale, editor.narrows_to_paths(), [&](int x, int z) {
					return mapped_paths ? mapped_paths->contains(x, z)
										: editor.on_mapped_path(x, z);
				});
		const int core_half = kept_by_walls.value_or(wall_half);
		const bool has_core = !bridge_area && kept_by_walls.has_value();
		const bool verges = !road_width::parks_along(way.tags);
		const auto near_centreline = [&](int px, int pz) {
			const double reach =
					std::sqrt(static_cast<double>(core_half * core_half + core_half));
			for (std::size_t n = 1; n < way.nodes.size(); ++n) {
				const auto &a = way.nodes[n - 1];
				const auto &b = way.nodes[n];
				const double sx = b.x - a.x, sz = b.z - a.z;
				const double len2 = sx * sx + sz * sz;
				const double t =
						len2 > 0.0
								? std::clamp(((px - a.x) * sx + (pz - a.z) * sz) / len2,
										  0.0, 1.0)
								: 0.0;
				if (std::hypot(px - a.x - t * sx, pz - a.z - t * sz) <= reach)
					return true;
			}
			return false;
		};
		CutCellMemo cut_beside_cache;
		const auto cut_beside_at = [&](int px, int pz) {
			return cut_beside_cache.get_or(px, pz, [&] {
				const auto paved = [&](int tx, int tz) {
					return (walls && walls->contains(tx, tz)) || near_centreline(tx, tz);
				};
				const bool kept = verges ? editor.keeps_its_ground(px, pz, paved)
										 : editor.keeps_a_pit(px, pz, paved);
				return (walls && walls->contains(px, pz)) ||
					   (mapped_paths && mapped_paths->contains(px, pz)) ||
					   editor.is_mapped_water(px, pz) || kept;
			});
		};
		const bool can_drown =
				water_detail::drowns_crossing(detail, scale, way.tags) &&
				std::none_of(way.nodes.begin(), way.nodes.end(), [&](const auto &node) {
					return bridge_nodes.contains(point_key(node.x, node.z));
				});
		std::vector<std::pair<int, int>> centres;
		for (std::size_t i = 1; i < way.nodes.size(); ++i) {
			const auto &prev = way.nodes[i - 1];
			const auto &cur = way.nodes[i];
			for (const auto &p :
					crate::bresenham::bresenham_line(prev.x, 0, prev.z, cur.x, 0, cur.z))
				centres.emplace_back(std::get<0>(p), std::get<2>(p));
		}
		std::vector<bool> drowned(centres.size(), false);
		if (can_drown)
			drowned =
					water_detail::drowned_points(centres, block_range, [&](int x, int z) {
						return editor.is_lc_water(x, z) &&
							   editor.carved_bed(x, z).has_value();
					});
		std::size_t centre_index = 0;
		for (std::size_t i = 1; i < way.nodes.size(); ++i) {
			const auto &prev = way.nodes[i - 1];
			const auto &cur = way.nodes[i];
			const double vx = static_cast<double>(cur.x - prev.x);
			const double vz = static_cast<double>(cur.z - prev.z);
			const double segment_length = std::hypot(vx, vz);
			const auto points =
					crate::bresenham::bresenham_line(prev.x, 0, prev.z, cur.x, 0, cur.z);
			for (const auto &p : points) {
				const int bx = std::get<0>(p);
				const int bz = std::get<2>(p);
				const bool skip_water =
						centre_index < drowned.size() && drowned[centre_index];
				for (int dx = -block_range; dx <= block_range; ++dx) {
					for (int dz = -block_range; dz <= block_range; ++dz) {
						if (skip_water && editor.is_lc_water(bx + dx, bz + dz) &&
								editor.carved_bed(bx + dx, bz + dz).has_value())
							continue;
						int side_half = std::max(sides.first, sides.second);
						if (!bridge_area && segment_length > 0.0 &&
								sides.first != sides.second) {
							const double right = dx * (-vz / segment_length) +
												 dz * (vx / segment_length);
							if (right > 0.01)
								side_half = sides.second;
							else if (right < -0.01)
								side_half = sides.first;
						}
						if (!bridge_area && !in_road_stamp(dx, dz, side_half))
							continue;
						if (has_core && !in_road_stamp(dx, dz, core_half)) {
							int cx = dx, cz = dz;
							bool cut = false;
							while (!in_road_stamp(cx, cz, core_half)) {
								const int px = bx + cx, pz = bz + cz;
								if (cut_beside_at(px, pz)) {
									cut = true;
									break;
								}
								const double radius = std::hypot(cx, cz);
								if (radius <= 0.0)
									break;
								const double keep = (radius - 1.0) / radius;
								const int nx = static_cast<int>(std::lround(cx * keep));
								const int nz = static_cast<int>(std::lround(cz * keep));
								if (nx == cx && nz == cz)
									break;
								cx = nx;
								cz = nz;
							}
							if (cut) {
								cut_points.push_back(point_key(bx + dx, bz + dz));
								continue;
							}
						}
						bitmap.set(bx + dx, bz + dz);
					}
				}
				++centre_index;
			}
		}
	}
	if (cut_cells) {
		std::sort(cut_points.begin(), cut_points.end());
		cut_points.erase(
				std::unique(cut_points.begin(), cut_points.end()), cut_points.end());
		for (const auto point : cut_points) {
			const auto x =
					static_cast<std::int32_t>(static_cast<std::uint32_t>(point >> 32));
			const auto z = static_cast<std::int32_t>(static_cast<std::uint32_t>(point));
			if (!bitmap.contains(x, z))
				cut_cells->set(x, z);
		}
	}
	return bitmap;
}

crate::CoordinateBitmap collect_lowered_street_coords(
		const std::vector<crate::osm_parser::ProcessedElement> &elements,
		const ::XZBBox &xzbbox, const crate::CoordinateBitmap &wall_footprints,
		const world_editor::WorldEditor &editor, double scale, bool enabled,
		const bridges::BridgeStructureMap *bridge_structures)
{
	crate::CoordinateBitmap sunk(xzbbox);
	if (!enabled)
		return sunk;
	static constexpr std::array<std::string_view, 12> sinkable{"primary", "primary_link",
			"secondary", "secondary_link", "tertiary", "tertiary_link", "trunk",
			"trunk_link", "unclassified", "residential", "road", "busway"};
	static constexpr std::array<std::string_view, 4> sidewalk_keys{
			"sidewalk", "sidewalk:both", "sidewalk:left", "sidewalk:right"};
	crate::CoordinateBitmap tram_beds(xzbbox);
	for (const auto &element : elements) {
		if (!element.is_way())
			continue;
		const auto &way = element.as_way();
		const auto railway = way.tags.get("railway");
		if (railway != "tram" && railway != "light_rail")
			continue;
		const auto raised = [&](const char *key) {
			const auto value = way.tags.get(key);
			return way.tags.contains(key) && value != "no";
		};
		const auto layer = way.tags.get("layer");
		const auto layer_start = layer.find_first_not_of(" \t\r\n");
		const auto layer_end = layer.find_last_not_of(" \t\r\n");
		const auto trimmed_layer =
				layer_start == std::string::npos
						? std::string{}
						: layer.substr(layer_start, layer_end - layer_start + 1);
		if (raised("bridge") || raised("tunnel") ||
				(way.tags.contains("layer") && trimmed_layer != "0"))
			continue;
		for (std::size_t i = 1; i < way.nodes.size(); ++i) {
			const auto &a = way.nodes[i - 1];
			const auto &b = way.nodes[i];
			for (const auto &[x, unused_y, z] :
					crate::bresenham::bresenham_line(a.x, 0, a.z, b.x, 0, b.z)) {
				(void)unused_y;
				tram_beds.set(x, z);
			}
		}
	}
	const auto tram_runs_along = [&](const ProcessedWay &way, int core, int reach) {
		std::uint32_t samples = 0;
		std::uint32_t hits = 0;
		for (std::size_t i = 1; i < way.nodes.size(); ++i) {
			const auto &a = way.nodes[i - 1];
			const auto &b = way.nodes[i];
			const double ax = static_cast<double>(a.x) + 0.5;
			const double az = static_cast<double>(a.z) + 0.5;
			const double dx = static_cast<double>(b.x - a.x);
			const double dz = static_cast<double>(b.z - a.z);
			const double length = std::hypot(dx, dz);
			if (length < 1.0)
				continue;
			const double ux = dx / length;
			const double uz = dz / length;
			for (int t = 0; t < static_cast<int>(length); t += 2) {
				const double px = ax + ux * t;
				const double pz = az + uz * t;
				++samples;
				bool found = false;
				for (const double side : {-1.0, 1.0}) {
					for (int k = core + 1; k <= reach; ++k) {
						const double offset = k * side;
						if (tram_beds.contains(
									static_cast<int>(std::floor(px - uz * offset)),
									static_cast<int>(std::floor(pz + ux * offset)))) {
							found = true;
							break;
						}
					}
					if (found)
						break;
				}
				hits += found;
			}
		}
		return hits >= 3 && hits * 4 >= samples;
	};
	const auto wall_share = [&](const ProcessedWay &way, int min_distance,
									int max_distance, double share, bool both_sides) {
		std::uint32_t samples = 0;
		std::uint32_t lined = 0;
		for (std::size_t i = 1; i < way.nodes.size(); ++i) {
			const auto &a = way.nodes[i - 1];
			const auto &b = way.nodes[i];
			const double dx = static_cast<double>(b.x) - a.x;
			const double dz = static_cast<double>(b.z) - a.z;
			const double length = std::hypot(dx, dz);
			if (length < 1.0)
				continue;
			const double nx = -dz / length;
			const double nz = dx / length;
			const auto line = crate::bresenham::bresenham_line(a.x, 0, a.z, b.x, 0, b.z);
			for (std::size_t p = 2; p < line.size(); p += 4) {
				const auto [cx, unused_y, cz] = line[p];
				(void)unused_y;
				if (both_sides && wall_footprints.contains(cx, cz))
					continue;
				++samples;
				const auto wall_on_side = [&](double side) {
					for (int d = min_distance; d <= max_distance; ++d) {
						const int wx = static_cast<int>(std::lround(cx + nx * d * side));
						const int wz = static_cast<int>(std::lround(cz + nz * d * side));
						if (wall_footprints.contains(wx, wz))
							return true;
					}
					return false;
				};
				const bool hit = both_sides ? wall_on_side(-1.0) && wall_on_side(1.0)
											: wall_on_side(-1.0) || wall_on_side(1.0);
				lined += hit;
			}
		}
		return samples > 0 && static_cast<double>(lined) >= samples * share;
	};
	const auto built_up_share = [&](const ProcessedWay &way) {
		std::uint32_t samples = 0;
		std::uint32_t built_up = 0;
		for (std::size_t i = 1; i < way.nodes.size(); ++i) {
			const auto &a = way.nodes[i - 1];
			const auto &b = way.nodes[i];
			const auto line = crate::bresenham::bresenham_line(a.x, 0, a.z, b.x, 0, b.z);
			for (std::size_t p = 2; p < line.size(); p += 4) {
				const auto [x, unused_y, z] = line[p];
				(void)unused_y;
				++samples;
				built_up += editor.cover_class(x, z) == land_cover::LC_BUILT_UP;
			}
		}
		return static_cast<std::uint64_t>(built_up) * 2 >=
			   std::max<std::uint32_t>(samples, 1);
	};
	std::vector<const ProcessedWay *> maybe_sunk;
	std::unordered_set<std::uint64_t> lowered_way_ids;
	for (const auto &element : elements) {
		if (!element.is_way())
			continue;
		const auto &way = element.as_way();
		if (bridge_structures && bridge_structures->lookup_ramp(way.id))
			continue;
		const auto type = way.tags.get("highway");
		if (!std::any_of(sinkable.begin(), sinkable.end(),
					[&](std::string_view candidate) { return candidate == type; }) ||
				way.nodes.size() < 2 || way.tags.get("area") == "yes")
			continue;
		const auto layer = way.tags.get("layer");
		const auto tunnel = way.tags.get("tunnel");
		const auto off_grade = [&](std::string_view key) {
			const auto owned_key = std::string(key);
			return way.tags.contains(owned_key) && way.tags.get(owned_key) != "no";
		};
		const auto layer_start = layer.find_first_not_of(" \t\r\n");
		const auto layer_end = layer.find_last_not_of(" \t\r\n");
		const auto trimmed_layer =
				layer_start == std::string::npos
						? std::string{}
						: layer.substr(layer_start, layer_end - layer_start + 1);
		if (off_grade("bridge") || off_grade("ford") || off_grade("indoor") ||
				(way.tags.contains("tunnel") && tunnel != "no" &&
						tunnel != "building_passage") ||
				(way.tags.contains("layer") && trimmed_layer != "0"))
			continue;
		bool tagged = false;
		bool explicit_sidewalk = false;
		bool separate_sidewalk = false;
		for (const auto key : sidewalk_keys) {
			const auto owned_key = std::string(key);
			if (!way.tags.contains(owned_key))
				continue;
			const auto value = way.tags.get(owned_key);
			tagged = true;
			if (value == "both" || value == "left" || value == "right" || value == "yes")
				explicit_sidewalk = true;
			if (value == "separate")
				separate_sidewalk = true;
		}
		const int half = highway_block_range(type, way.tags, scale);
		const int kerb = road_width::road_halves(type, way.tags, scale).kerb;
		if (!tram_beds.is_empty() && tram_runs_along(way, kerb, kerb + 6))
			continue;
		const int wall_reach = static_cast<int>(std::max(4.0, std::round(20.0 * scale)));
		const bool lined =
				wall_share(way, 3, wall_reach, separate_sidewalk ? 0.25 : 0.5, false);
		const bool hemmed = wall_share(way, 1, half + 2, 0.5, true);
		const bool under_building =
				tunnel == "building_passage" ||
				(way.tags.contains("covered") && way.tags.get("covered") != "no");
		const bool should_sink = explicit_sidewalk ||
								 (separate_sidewalk && (built_up_share(way) || lined)) ||
								 (!tagged && (under_building || !hemmed) && lined);
		if (!should_sink && !tagged && !under_building && hemmed)
			continue;
		if (!should_sink) {
			maybe_sunk.push_back(&way);
			continue;
		}
		lowered_way_ids.insert(way.id);
		const bool passage = tunnel == "building_passage";
		for (std::size_t i = 1; i < way.nodes.size(); ++i) {
			const auto &a = way.nodes[i - 1];
			const auto &b = way.nodes[i];
			for (const auto &[x, unused_y, z] :
					crate::bresenham::bresenham_line(a.x, 0, a.z, b.x, 0, b.z)) {
				(void)unused_y;
				for (int ox = -half; ox <= half; ++ox) {
					for (int oz = -half; oz <= half; ++oz) {
						if (ox * ox + oz * oz > half * half + half)
							continue;
						const int px = x + ox;
						const int pz = z + oz;
						if (xzbbox.contains(px, pz) &&
								(passage || !wall_footprints.contains(px, pz)))
							sunk.set(px, pz);
					}
				}
			}
		}
	}
	// Carry the sunk grade over parallel carriageways, as for the other half of a
	// divided road. Two passes allow a three-carriageway boulevard to settle together.
	const auto sample_way = [](const ProcessedWay &way, auto &&sink) {
		for (std::size_t i = 1; i < way.nodes.size(); ++i) {
			const auto &a = way.nodes[i - 1];
			const auto &b = way.nodes[i];
			const double dx = static_cast<double>(b.x) - a.x;
			const double dz = static_cast<double>(b.z) - a.z;
			const double length = std::hypot(dx, dz);
			if (length < 1.0)
				continue;
			const double ux = dx / length, uz = dz / length;
			for (double t = 2.0; t < length; t += 2.0)
				sink(a.x + ux * t, a.z + uz * t, ux, uz);
		}
	};
	const auto stamp_lowered = [&](const ProcessedWay &way) {
		const int half = highway_block_range(way.tags.get("highway"), way.tags, scale);
		const bool passage = way.tags.get("tunnel") == "building_passage";
		for (std::size_t i = 1; i < way.nodes.size(); ++i) {
			const auto &a = way.nodes[i - 1];
			const auto &b = way.nodes[i];
			for (const auto &[x, unused_y, z] :
					crate::bresenham::bresenham_line(a.x, 0, a.z, b.x, 0, b.z)) {
				(void)unused_y;
				for (int ox = -half; ox <= half; ++ox) {
					for (int oz = -half; oz <= half; ++oz) {
						if (ox * ox + oz * oz > half * half + half)
							continue;
						const int px = x + ox, pz = z + oz;
						if (xzbbox.contains(px, pz) &&
								(passage || !wall_footprints.contains(px, pz)))
							sunk.set(px, pz);
					}
				}
			}
		}
	};
	const double alongside_reach = std::max(10.0 * scale, 3.0);
	const auto bucket_size = static_cast<std::int64_t>(std::ceil(alongside_reach));
	const auto pack_bucket = [](std::int64_t x, std::int64_t z) {
		return (static_cast<std::uint64_t>(static_cast<std::uint32_t>(x)) << 32) |
			   static_cast<std::uint32_t>(z);
	};
	const auto bucket = [bucket_size, pack_bucket](double x, double z) {
		const auto euclidean_div = [bucket_size](double value) {
			const auto truncated = static_cast<std::int64_t>(value);
			return truncated >= 0 ? truncated / bucket_size
								  : -((-truncated + bucket_size - 1) / bucket_size);
		};
		return pack_bucket(euclidean_div(x), euclidean_div(z));
	};
	for (int pass = 0; pass < 2 && !maybe_sunk.empty(); ++pass) {
		std::unordered_set<std::uint64_t> near_;
		for (const auto *way : maybe_sunk) {
			sample_way(*way, [&](double x, double z, double, double) {
				const auto key = bucket(x, z);
				const auto bx = static_cast<std::int32_t>(key >> 32);
				const auto bz = static_cast<std::int32_t>(key);
				for (int dx = -1; dx <= 1; ++dx)
					for (int dz = -1; dz <= 1; ++dz)
						near_.insert(pack_bucket(static_cast<std::int64_t>(bx) + dx,
								static_cast<std::int64_t>(bz) + dz));
			});
		}
		std::unordered_map<std::uint64_t, std::vector<std::array<float, 4>>> grid;
		for (const auto &element : elements) {
			if (!element.is_way())
				continue;
			const auto &way = element.as_way();
			if (!lowered_way_ids.contains(way.id))
				continue;
			sample_way(way, [&](double x, double z, double ux, double uz) {
				const auto key = bucket(x, z);
				if (near_.contains(key))
					grid[key].push_back({static_cast<float>(x), static_cast<float>(z),
							static_cast<float>(ux), static_cast<float>(uz)});
			});
		}
		std::vector<const ProcessedWay *> remain;
		for (const auto *way : maybe_sunk) {
			std::uint32_t samples = 0, hits = 0;
			sample_way(*way, [&](double x, double z, double ux, double uz) {
				++samples;
				const auto key = bucket(x, z);
				const auto bx = static_cast<std::int32_t>(key >> 32);
				const auto bz = static_cast<std::int32_t>(key);
				bool found = false;
				for (int dx = -1; dx <= 1 && !found; ++dx) {
					for (int dz = -1; dz <= 1 && !found; ++dz) {
						const auto it =
								grid.find(pack_bucket(static_cast<std::int64_t>(bx) + dx,
										static_cast<std::int64_t>(bz) + dz));
						if (it == grid.end())
							continue;
						for (const auto &point : it->second) {
							if (std::hypot(static_cast<double>(point[0]) - x,
										static_cast<double>(point[1]) - z) <=
											alongside_reach &&
									std::abs(ux * point[2] + uz * point[3]) >= 0.9) {
								found = true;
								break;
							}
						}
					}
				}
				hits += found;
			});
			if (samples >= 1 && hits >= 3 && hits * 2 >= samples) {
				lowered_way_ids.insert(way->id);
				stamp_lowered(*way);
			} else {
				remain.push_back(way);
			}
		}
		maybe_sunk = std::move(remain);
	}
	// Untagged links between two lowered streets belong to the same lowered junction.
	const auto node_key = [](int x, int z) {
		return (static_cast<std::uint64_t>(static_cast<std::uint32_t>(x)) << 32) |
			   static_cast<std::uint32_t>(z);
	};
	std::unordered_set<std::uint64_t> sunk_nodes;
	for (const auto &element : elements) {
		if (!element.is_way())
			continue;
		const auto &way = element.as_way();
		if (!lowered_way_ids.contains(way.id))
			continue;
		for (const auto &node : way.nodes)
			if (sunk.contains(node.x, node.z))
				sunk_nodes.insert(node_key(node.x, node.z));
	}
	for (const auto *way : maybe_sunk) {
		const bool has_sidewalk_tag = std::any_of(
				sidewalk_keys.begin(), sidewalk_keys.end(), [&](std::string_view key) {
					return way->tags.contains(std::string(key));
				});
		if (!has_sidewalk_tag && !way->nodes.empty() &&
				sunk_nodes.contains(
						node_key(way->nodes.front().x, way->nodes.front().z)) &&
				sunk_nodes.contains(node_key(way->nodes.back().x, way->nodes.back().z))) {
			lowered_way_ids.insert(way->id);
			stamp_lowered(*way);
		}
	}
	// At-grade rail crossings keep the road at its original level. Ignore long
	// parallel runs: those are tram streets and sink together with the roadway.
	const auto crossing_run =
			static_cast<std::size_t>(std::max(6.0, std::round(30.0 * scale)));
	for (const auto &element : elements) {
		if (!element.is_way())
			continue;
		const auto &way = element.as_way();
		const auto railway = way.tags.get("railway");
		if (railway != "rail" && railway != "light_rail" && railway != "narrow_gauge" &&
				railway != "preserved" && railway != "subway")
			continue;
		const auto bridge = way.tags.get("bridge");
		const auto tunnel = way.tags.get("tunnel");
		if ((way.tags.contains("bridge") && bridge != "no") ||
				(way.tags.contains("tunnel") && tunnel != "no"))
			continue;
		std::vector<std::pair<int, int>> rail_cells;
		for (std::size_t i = 1; i < way.nodes.size(); ++i) {
			const auto &a = way.nodes[i - 1];
			const auto &b = way.nodes[i];
			for (const auto &[x, unused_y, z] :
					crate::bresenham::bresenham_line(a.x, 0, a.z, b.x, 0, b.z)) {
				(void)unused_y;
				if (rail_cells.empty() || rail_cells.back() != std::pair{x, z})
					rail_cells.emplace_back(x, z);
			}
		}
		std::size_t i = 0;
		while (i < rail_cells.size()) {
			while (i < rail_cells.size() &&
					!sunk.contains(rail_cells[i].first, rail_cells[i].second))
				++i;
			const auto start = i;
			while (i < rail_cells.size() &&
					sunk.contains(rail_cells[i].first, rail_cells[i].second))
				++i;
			if (i - start > crossing_run)
				continue;
			for (std::size_t p = start; p < i; ++p)
				for (int dx = -2; dx <= 2; ++dx)
					for (int dz = -2; dz <= 2; ++dz)
						sunk.clear(rail_cells[p].first + dx, rail_cells[p].second + dz);
		}
	}
	return sunk;
}

crate::CoordinateBitmap collect_square_cells(
		const std::vector<crate::osm_parser::ProcessedElement> &elements,
		const crate::CoordinateBitmap &sunk_streets, const ::XZBBox &xzbbox, double scale)
{
	crate::CoordinateBitmap cells(xzbbox);
	const auto fill_ring = [&](const std::vector<ProcessedNode> &nodes,
								   crate::CoordinateBitmap &target, bool clear) {
		std::vector<std::pair<int, int>> ring;
		ring.reserve(nodes.size());
		for (const auto &node : nodes)
			ring.emplace_back(node.x, node.z);
		if (ring.size() < 4 || ring.front() != ring.back())
			return;
		for (const auto &[x, z] : floodfill::flood_fill_area(ring, nullptr)) {
			if (clear)
				target.clear(x, z);
			else
				target.set(x, z);
		}
	};
	for (const auto &element : elements) {
		if (element.is_relation()) {
			const auto &relation = element.as_relation();
			if (relation.tags.get("type") != "multipolygon" ||
					relation.tags.get("highway") != "pedestrian" ||
					area_under_ground(relation.tags))
				continue;
			std::vector<std::vector<ProcessedNode>> outer, inner;
			for (const auto &member : relation.members) {
				if (!member.way)
					continue;
				if (member.role == ProcessedMemberRole::Outer)
					outer.push_back(member.way->nodes);
				else if (member.role == ProcessedMemberRole::Inner)
					inner.push_back(member.way->nodes);
			}
			merge_way_segments(outer);
			merge_way_segments(inner);
			CoordinateBitmap area(xzbbox);
			for (const auto &ring : outer)
				fill_ring(ring, area, false);
			for (const auto &ring : inner)
				fill_ring(ring, area, true);
			cells.union_with(area);
			continue;
		}
		if (!element.is_way())
			continue;
		const auto &way = element.as_way();
		if (way.tags.get("highway") != "pedestrian")
			continue;
		if (area_under_ground(way.tags))
			continue;
		if (way.tags.get("area") == "yes") {
			fill_ring(way.nodes, cells, false);
			continue;
		}
		const int half = std::max(1, highway_block_range("pedestrian", way.tags, scale));
		std::vector<std::pair<int, int>> meets;
		for (const auto &node : way.nodes) {
			bool near_sunk = false;
			for (int dx = -2; dx <= 2 && !near_sunk; ++dx)
				for (int dz = -2; dz <= 2; ++dz)
					if (sunk_streets.contains(node.x + dx, node.z + dz)) {
						near_sunk = true;
						break;
					}
			if (near_sunk)
				meets.emplace_back(node.x, node.z);
		}
		if (meets.empty())
			continue;
		const auto near_meeting = [&](int x, int z) {
			return std::any_of(meets.begin(), meets.end(), [&](const auto &point) {
				const std::int64_t dx = static_cast<std::int64_t>(x) - point.first;
				const std::int64_t dz = static_cast<std::int64_t>(z) - point.second;
				return dx * dx + dz * dz <= 16 * 16;
			});
		};
		for (std::size_t i = 1; i < way.nodes.size(); ++i) {
			const auto &a = way.nodes[i - 1];
			const auto &b = way.nodes[i];
			const int steps = std::max({std::abs(b.x - a.x), std::abs(b.z - a.z), 1});
			for (int step = 0; step <= steps; ++step) {
				const double t = static_cast<double>(step) / steps;
				const int x = static_cast<int>(std::lround(a.x + (b.x - a.x) * t));
				const int z = static_cast<int>(std::lround(a.z + (b.z - a.z) * t));
				if (!near_meeting(x, z))
					continue;
				for (int dx = -half; dx <= half; ++dx)
					for (int dz = -half; dz <= half; ++dz)
						if (dx * dx + dz * dz <= half * half)
							cells.set(x + dx, z + dz);
			}
		}
	}
	return cells;
}

std::pair<crate::CoordinateBitmap, crate::CoordinateBitmap>
collect_sunk_street_adjacent_masks(
		const std::vector<crate::osm_parser::ProcessedElement> &elements,
		const crate::world_editor::WorldEditor &editor,
		const crate::CoordinateBitmap &wall_footprints,
		const crate::CoordinateBitmap &mapped_paths,
		crate::CoordinateBitmap &sunk_streets, const crate::CoordinateBitmap &carriageway,
		const ::XZBBox &xzbbox, double scale, WaterDetail water_detail)
{
	crate::CoordinateBitmap walks(xzbbox), drives(xzbbox);
	if (sunk_streets.is_empty())
		return {std::move(walks), std::move(drives)};
	const auto is_walk_way = [](const ProcessedElement &element) {
		if (!element.is_way())
			return false;
		const auto &way = element.as_way();
		const auto type = surface_highway_type(way);
		return type && !is_carriageway(*type);
	};
	const auto is_walked_way = [&](const ProcessedElement &element) {
		return is_walk_way(element) && !crosses_the_road(element.as_way().tags);
	};
	const auto is_crossing_way = [&](const ProcessedElement &element) {
		return is_walk_way(element) && crosses_the_road(element.as_way().tags);
	};
	const auto is_service_way = [](const ProcessedElement &element) {
		return element.is_way() && element.as_way().tags.get("highway") == "service";
	};
	const std::function<bool(const ProcessedElement &)> walked_filter = is_walked_way;
	const std::function<bool(const ProcessedElement &)> crossing_filter = is_crossing_way;
	const std::function<bool(const ProcessedElement &)> service_filter = is_service_way;
	const auto has_way = [&](const auto &predicate) {
		return std::any_of(elements.begin(), elements.end(), predicate);
	};
	std::optional<crate::CoordinateBitmap> walked_stamps;
	std::optional<crate::CoordinateBitmap> crossing_stamps;
	std::optional<crate::CoordinateBitmap> service_stamps;
	if (has_way(is_walked_way))
		walked_stamps.emplace(collect_road_surface_coords(elements, editor, xzbbox, scale,
				water_detail, &wall_footprints, nullptr, &mapped_paths, nullptr,
				&walked_filter));
	if (has_way(is_crossing_way))
		crossing_stamps.emplace(collect_road_surface_coords(elements, editor, xzbbox,
				scale, water_detail, &wall_footprints, nullptr, &mapped_paths, nullptr,
				&crossing_filter));
	if (has_way(is_service_way))
		service_stamps.emplace(collect_road_surface_coords(elements, editor, xzbbox,
				scale, water_detail, &wall_footprints, nullptr, &mapped_paths, nullptr,
				&service_filter));
	const auto beside_sunk = [&](int x, int z) {
		return sunk_streets.contains(x - 1, z) || sunk_streets.contains(x + 1, z) ||
			   sunk_streets.contains(x, z - 1) || sunk_streets.contains(x, z + 1);
	};
	// Rust classifies every overlay against the same sunk-street mask, then
	// removes sidewalk cells from it after the scan. Defer those removals here
	// too; clearing in-place would make later sidewalks/drives miss their curb.
	std::vector<std::pair<int, int>> walked_cells_to_clear;
	for (int x = xzbbox.min_x(); x <= xzbbox.max_x(); ++x) {
		for (int z = xzbbox.min_z(); z <= xzbbox.max_z(); ++z) {
			if (walked_stamps && walked_stamps->contains(x, z)) {
				if (sunk_streets.contains(x, z) && !carriageway.contains(x, z)) {
					walked_cells_to_clear.emplace_back(x, z);
				} else if (beside_sunk(x, z)) {
					walks.set(x, z);
				}
			}
			if (crossing_stamps && crossing_stamps->contains(x, z) &&
					!sunk_streets.contains(x, z) && beside_sunk(x, z))
				walks.set(x, z);
			if (service_stamps && service_stamps->contains(x, z) &&
					!sunk_streets.contains(x, z)) {
				bool touches = false;
				for (int ox = -1; ox <= 1 && !touches; ++ox)
					for (int oz = -1; oz <= 1; ++oz)
						if (sunk_streets.contains(x + ox, z + oz)) {
							touches = true;
							break;
						}
				if (touches)
					drives.set(x, z);
			}
		}
	}
	for (const auto &[x, z] : walked_cells_to_clear) {
		sunk_streets.clear(x, z);
		walks.set(x, z);
	}
	return {std::move(walks), std::move(drives)};
}

crate::CoordinateBitmap collect_mapped_path_coords(
		const std::vector<crate::osm_parser::ProcessedElement> &elements,
		const crate::world_editor::WorldEditor &editor, const ::XZBBox &xzbbox,
		double scale, WaterDetail detail)
{
	const bool roads_widen = std::any_of(
			elements.begin(), elements.end(), [&](const ProcessedElement &element) {
				if (!element.is_way())
					return false;
				const auto &way = element.as_way();
				const auto type = surface_highway_type(way);
				return type && (wall_core(way, *type, scale).has_value() ||
									   is_mapped_path_way(way, *type));
			});
	if (!roads_widen)
		return CoordinateBitmap::new_empty();

	std::vector<ProcessedElement> path_elements;
	path_elements.reserve(elements.size() / 4);
	for (const auto &element : elements) {
		if (!element.is_way())
			continue;
		const auto &way = element.as_way();
		const auto type = surface_highway_type(way);
		if (type && is_mapped_path_way(way, *type))
			path_elements.push_back(element);
	}
	return path_elements.empty() ? CoordinateBitmap::new_empty()
								 : collect_road_surface_coords(
										   path_elements, editor, xzbbox, scale, detail);
}

crate::CoordinateBitmap collect_garden_streets(
		const std::vector<crate::osm_parser::ProcessedElement> &elements,
		const crate::world_editor::WorldEditor &editor, const ::XZBBox &xzbbox,
		double scale, WaterDetail detail, const FloodFillCache &flood_fill_cache)
{
	crate::CoordinateBitmap streets(xzbbox);
	const auto point_key = [](int x, int z) {
		return (std::uint64_t(static_cast<std::uint32_t>(x)) << 32) |
			   static_cast<std::uint32_t>(z);
	};
	std::unordered_set<std::uint64_t> bridge_nodes;
	if (water_detail::drowns_crossing(detail, scale, {})) {
		for (const auto &element : elements) {
			if (!element.is_way())
				continue;
			const auto &way = element.as_way();
			const auto bridge = way.tags.get("bridge");
			if (bridge.empty() || bridge == "no" || way.tags.get("indoor") == "yes" ||
					way.tags.get("aeroway") == "jet_bridge")
				continue;
			for (const auto &node : way.nodes)
				bridge_nodes.insert(point_key(node.x, node.z));
		}
	}
	for (const auto &element : elements) {
		if (!element.is_way())
			continue;
		const auto &way = element.as_way();
		const auto type = surface_highway_type(way);
		if (type && way.tags.get("service") != "driveway" &&
				(type == "pedestrian" || is_carriageway(*type)) &&
				tunnel_renders_at_surface(way, &editor, scale)) {
			const bool carriageway = is_carriageway(*type);
			const int half = highway_block_range(*type, way.tags, scale);
			const int lane_half = road_width::road_halves(*type, way.tags, scale).lanes;
			const auto sides = road_width::kerb_sides(*type, way.tags, scale);
			const bool bridge_way = way.tags.get("bridge") != "" &&
									way.tags.get("bridge") != "no" &&
									way.tags.get("indoor") != "yes" &&
									way.tags.get("aeroway") != "jet_bridge";
			const bool ring = way.nodes.size() > 2 &&
							  way.nodes.front().x == way.nodes.back().x &&
							  way.nodes.front().z == way.nodes.back().z;
			const auto highway_tag = way.tags.get("highway");
			const bool stop_ring =
					ring && (highway_tag == "platform" || highway_tag == "bus_stop");
			const bool square = bridge_way && !stop_ring && way.tags.get("area") != "yes";
			const bool can_drown =
					water_detail::drowns_crossing(detail, scale, way.tags) &&
					std::none_of(
							way.nodes.begin(), way.nodes.end(), [&](const auto &node) {
								return bridge_nodes.contains(point_key(node.x, node.z));
							});
			std::vector<std::pair<int, int>> centres;
			std::vector<std::optional<std::pair<float, float>>> directions;
			for (std::size_t i = 1; i < way.nodes.size(); ++i) {
				const auto &a = way.nodes[i - 1];
				const auto &b = way.nodes[i];
				const float vx = static_cast<float>(b.x - a.x);
				const float vz = static_cast<float>(b.z - a.z);
				const float length = std::hypot(vx, vz);
				const auto direction =
						length > 0.0f ? std::optional<std::pair<float, float>>(
												std::make_pair(vx / length, vz / length))
									  : std::nullopt;
				for (const auto &point :
						crate::bresenham::bresenham_line(a.x, 0, a.z, b.x, 0, b.z)) {
					centres.emplace_back(std::get<0>(point), std::get<2>(point));
					directions.push_back(direction);
				}
			}
			std::vector<bool> drowned(centres.size(), false);
			if (can_drown)
				drowned = water_detail::drowned_points(centres, half, [&](int x, int z) {
					return editor.is_lc_water(x, z) &&
						   editor.carved_bed(x, z).has_value();
				});
			for (std::size_t index = 0; index < centres.size(); ++index) {
				const auto &[x, z] = centres[index];
				const bool skip_water = index < drowned.size() && drowned[index];
				const auto direction =
						index < directions.size() ? directions[index] : std::nullopt;
				for (int dx = -half; dx <= half; ++dx)
					for (int dz = -half; dz <= half; ++dz) {
						if (!square) {
							int side_half = std::max(sides.first, sides.second);
							if (direction && sides.first != sides.second) {
								const float right =
										dx * -direction->second + dz * direction->first;
								if (right > 0.01f)
									side_half = sides.second;
								else if (right < -0.01f)
									side_half = sides.first;
							}
							if (dx * dx + dz * dz > side_half * side_half + side_half)
								continue;
						}
						if (carriageway &&
								(square ? (std::abs(dx) > lane_half ||
												  std::abs(dz) > lane_half)
										: dx * dx + dz * dz > lane_half * lane_half +
																	  lane_half))
							continue;
						const int sx = x + dx, sz = z + dz;
						if (skip_water && editor.is_lc_water(sx, sz) &&
								editor.carved_bed(sx, sz).has_value())
							continue;
						streets.set(sx, sz);
					}
			}
		}
		const auto amenity = way.tags.get("amenity");
		const auto parking = way.tags.get("parking");
		if (amenity == "parking" && !way.tags.contains("building") &&
				parking != "multi-storey" && parking != "underground" &&
				parking != "rooftop") {
			const auto fill = flood_fill_cache.get_or_compute(way, std::nullopt);
			for (const auto &[x, z] : *fill)
				streets.set(x, z);
		}
	}
	return streets;
}

crate::CoordinateBitmap collect_roads_at_grade(
		const std::vector<crate::osm_parser::ProcessedElement> &elements,
		const ::XZBBox &xzbbox, double scale)
{
	crate::CoordinateBitmap roads(xzbbox);
	crate::CoordinateBitmap paths(xzbbox);
	const auto tag_is = [](const ProcessedWay &way, const char *key, const char *value) {
		return way.tags.get(key) == value;
	};
	const auto bridge_way = [&](const ProcessedWay &way) {
		return !tag_is(way, "indoor", "yes") && !tag_is(way, "aeroway", "jet_bridge") &&
			   way.tags.contains("bridge") && way.tags.get("bridge") != "no";
	};
	const auto is_mapped_path = [&](const ProcessedWay &way, const std::string &type) {
		const bool alongside = tag_is(way, "footway", "sidewalk") ||
							   tag_is(way, "cycleway", "sidewalk") ||
							   tag_is(way, "path", "sidewalk") ||
							   tag_is(way, "is_sidepath", "yes");
		if (is_carriageway(type) || !alongside || bridge_way(way) ||
				(way.tags.contains("tunnel") && way.tags.get("tunnel") != "no"))
			return false;
		for (const char *key : {"layer", "level"}) {
			if (!way.tags.contains(key))
				continue;
			const auto raw = way.tags.get(key);
			const auto [begin, end] = unicode_text::trim_whitespace(raw);
			const std::string_view value(raw.data() + begin, end - begin);
			const auto level = crate::strict_parse::f64(value);
			if (!level || *level != 0.0)
				return false;
		}
		return true;
	};
	const auto inside_disc = [](int dx, int dz, int half) {
		return dx * dx + dz * dz <= half * half + half;
	};
	const auto mapped_stamp = [&](const ProcessedWay &way, int x, int z,
									  std::optional<std::pair<float, float>> direction,
									  const auto &sink) {
		const auto type = surface_highway_type(way);
		if (!type)
			return;
		const int half = highway_block_range(*type, way.tags, scale);
		const auto sides = road_width::kerb_sides(*type, way.tags, scale);
		const int wide = std::max(sides.first, sides.second);
		for (int dx = -half; dx <= half; ++dx) {
			for (int dz = -half; dz <= half; ++dz) {
				int side_half = wide;
				if (direction && sides.first != sides.second) {
					const float right = dx * -direction->second + dz * direction->first;
					if (right > 0.01f)
						side_half = sides.second;
					else if (right < -0.01f)
						side_half = sides.first;
				}
				if (inside_disc(dx, dz, side_half))
					sink(x + dx, z + dz);
			}
		}
	};
	const auto stamp_way = [&](const ProcessedWay &way, crate::CoordinateBitmap &mask) {
		if (!surface_highway_type(way) || renders_as_highway_tunnel(way))
			return;
		for (std::size_t i = 1; i < way.nodes.size(); ++i) {
			const auto &a = way.nodes[i - 1];
			const auto &b = way.nodes[i];
			const float dx = static_cast<float>(b.x - a.x);
			const float dz = static_cast<float>(b.z - a.z);
			const float length = std::hypot(dx, dz);
			std::optional<std::pair<float, float>> direction;
			if (length > 0.0f)
				direction = std::pair<float, float>{dx / length, dz / length};
			for (const auto &point :
					crate::bresenham::bresenham_line(a.x, 0, a.z, b.x, 0, b.z)) {
				const int x = std::get<0>(point);
				const int z = std::get<2>(point);
				mapped_stamp(
						way, x, z, direction, [&](int sx, int sz) { mask.set(sx, sz); });
			}
		}
	};
	// First pass: only mapped sidewalks and side paths. Roads widen or stop at
	// these cells in the second pass, matching Rust's paths-first precedence.
	for (const auto &element : elements) {
		if (!element.is_way())
			continue;
		const auto &way = element.as_way();
		const auto type = surface_highway_type(way);
		if (type && is_mapped_path(way, *type))
			stamp_way(way, paths);
	}
	for (const auto &element : elements) {
		if (!element.is_way())
			continue;
		const auto &way = element.as_way();
		const auto type = surface_highway_type(way);
		if (!type || bridge_way(way) || renders_as_highway_tunnel(way))
			continue;
		const int core = road_width::wall_half(*type, way.tags, scale);
		const auto sides = road_width::kerb_sides(*type, way.tags, scale);
		const int half = highway_block_range(*type, way.tags, scale);
		const bool has_core = core < half && way.tags.get("tunnel") != "building_passage";
		for (std::size_t i = 1; i < way.nodes.size(); ++i) {
			const auto &a = way.nodes[i - 1];
			const auto &b = way.nodes[i];
			const float vx = static_cast<float>(b.x - a.x);
			const float vz = static_cast<float>(b.z - a.z);
			const float length = std::hypot(vx, vz);
			std::optional<std::pair<float, float>> direction;
			if (length > 0.0f)
				direction = std::pair<float, float>{vx / length, vz / length};
			for (const auto &point :
					crate::bresenham::bresenham_line(a.x, 0, a.z, b.x, 0, b.z)) {
				const int x = std::get<0>(point);
				const int z = std::get<2>(point);
				mapped_stamp(way, x, z, direction, [&](int sx, int sz) {
					const int dx = sx - x;
					const int dz = sz - z;
					if (has_core && !inside_disc(dx, dz, core)) {
						int cx = dx, cz = dz;
						while (!inside_disc(cx, cz, core)) {
							if (paths.contains(x + cx, z + cz))
								return;
							const double length = std::hypot(double(cx), double(cz));
							if (length <= 0.0)
								break;
							const double keep = (length - 1.0) / length;
							const int nx =
									static_cast<int>(std::lround(double(cx) * keep));
							const int nz =
									static_cast<int>(std::lround(double(cz) * keep));
							if (nx == cx && nz == cz)
								break;
							cx = nx;
							cz = nz;
						}
					}
					roads.set(sx, sz);
				});
			}
		}
	}
	// A bridge's own way is not part of the at-grade road pass. Clear the
	// footprint of an actual deck after stamping the ground roads beneath it,
	// matching Rust's final `deck` pass: channels remain open under the bridge,
	// while the deck surface itself is handled by bridge generation.
	for (const auto &element : elements) {
		if (!element.is_way())
			continue;
		const auto &way = element.as_way();
		if (!bridges::is_bridge_way(way) || way.tags.get("area") == "yes")
			continue;
		if (renders_as_highway_tunnel(way))
			continue;
		const auto highway = surface_highway_type(way);
		if (!highway)
			continue;
		const auto type = way.tags.get("highway");
		const bool closed_ring = way.nodes.size() > 2 &&
								 way.nodes.front().x == way.nodes.back().x &&
								 way.nodes.front().z == way.nodes.back().z;
		if (closed_ring && (type == "platform" || type == "bus_stop"))
			continue;
		const int half = highway_block_range(*highway, way.tags, scale);
		for (std::size_t i = 1; i < way.nodes.size(); ++i) {
			const auto &a = way.nodes[i - 1];
			const auto &b = way.nodes[i];
			for (const auto &point :
					crate::bresenham::bresenham_line(a.x, 0, a.z, b.x, 0, b.z)) {
				const int x = std::get<0>(point);
				const int z = std::get<2>(point);
				for (int dx = -half; dx <= half; ++dx)
					for (int dz = -half; dz <= half; ++dz)
						roads.clear(x + dx, z + dz);
			}
		}
	}
	return roads;
}

crate::CoordinateBitmap collect_carriageway_coords(
		const std::vector<crate::osm_parser::ProcessedElement> &elements,
		const ::XZBBox &xzbbox, double scale)
{
	crate::CoordinateBitmap bitmap(xzbbox);
	for (const auto &element : elements) {
		if (!element.is_way())
			continue;
		const auto &way = element.as_way();
		const auto highway = surface_highway_type(way);
		if (!highway || !is_carriageway(*highway) ||
				!tunnel_renders_at_surface(way, nullptr, scale))
			continue;

		const int block_range = highway_block_range(*highway, way.tags, scale);
		for (std::size_t i = 1; i < way.nodes.size(); ++i) {
			const auto &prev = way.nodes[i - 1];
			const auto &cur = way.nodes[i];
			const auto points =
					crate::bresenham::bresenham_line(prev.x, 0, prev.z, cur.x, 0, cur.z);
			for (const auto &point : points) {
				const int x = std::get<0>(point);
				const int z = std::get<2>(point);
				for (int dx = -block_range; dx <= block_range; ++dx)
					for (int dz = -block_range; dz <= block_range; ++dz)
						bitmap.set(x + dx, z + dz);
			}
		}
	}
	return bitmap;
}

crate::CoordinateBitmap collect_building_passage_coords(
		const std::vector<crate::osm_parser::ProcessedElement> &elements,
		const ::XZBBox &xzbbox, double scale)
{
	bool has_any = false;
	for (const auto &element : elements) {
		if (element.is_way()) {
			const auto &way = element.as_way();
			if (way.tags.get("tunnel") == "building_passage" &&
					way.tags.contains("highway")) {
				has_any = true;
				break;
			}
		}
	}
	if (!has_any)
		return crate::CoordinateBitmap::new_empty();

	crate::CoordinateBitmap bitmap(xzbbox);
	for (const auto &element : elements) {
		if (!element.is_way())
			continue;
		const auto &way = element.as_way();
		if (way.tags.get("tunnel") != "building_passage")
			continue;
		auto it_highway = way.tags.find("highway");
		if (it_highway == way.tags.end())
			continue;

		const int block_range = highway_block_range(it_highway->second, way.tags, scale);
		for (std::size_t i = 1; i < way.nodes.size(); ++i) {
			const auto &prev = way.nodes[i - 1];
			const auto &cur = way.nodes[i];
			const auto points =
					crate::bresenham::bresenham_line(prev.x, 0, prev.z, cur.x, 0, cur.z);
			for (const auto &p : points) {
				const int bx = std::get<0>(p);
				const int bz = std::get<2>(p);
				for (int dx = -block_range; dx <= block_range; ++dx) {
					for (int dz = -block_range; dz <= block_range; ++dz) {
						bitmap.set(bx + dx, bz + dz);
					}
				}
			}
		}
	}
	return bitmap;
}

namespace
{

struct AircraftStripSegment
{
	double ax, az, bx, bz, half;

	bool contains(double x, double z) const
	{
		const double dx = bx - ax, dz = bz - az;
		const double length_squared = dx * dx + dz * dz;
		const double t =
				length_squared > 0.0
						? std::clamp(((x - ax) * dx + (z - az) * dz) / length_squared,
								  0.0, 1.0)
						: 0.0;
		const double px = ax + t * dx - x, pz = az + t * dz - z;
		return px * px + pz * pz <= half * half;
	}
};

void append_aircraft_strip_segments(std::vector<AircraftStripSegment> &segments,
		const ProcessedWay &way, double scale)
{
	const auto width_metres = parse_width_tag_m(way.tags);
	const double half_metres =
			width_metres ? std::clamp(*width_metres * 0.5, 6.0, 40.0) : 12.0;
	const double half = std::max(1.0, std::round(half_metres * scale));
	for (std::size_t i = 1; i < way.nodes.size(); ++i) {
		const auto &a = way.nodes[i - 1];
		const auto &b = way.nodes[i];
		segments.push_back({static_cast<double>(a.x), static_cast<double>(a.z),
				static_cast<double>(b.x), static_cast<double>(b.z), half});
	}
}

bool aircraft_area_contains(
		const std::vector<std::pair<int, int>> &ring, double x, double z)
{
	bool inside = false;
	for (std::size_t i = 1; i < ring.size(); ++i) {
		const auto &[x1i, z1i] = ring[i - 1];
		const auto &[x2i, z2i] = ring[i];
		const double x1 = x1i, z1 = z1i, x2 = x2i, z2 = z2i;
		if ((z1 > z) != (z2 > z) && x < x1 + (z - z1) * (x2 - x1) / (z2 - z1))
			inside = !inside;
	}
	return inside;
}

} // namespace

std::size_t drop_buildings_on_aircraft_pavement(
		const std::vector<ProcessedElement> &elements,
		std::vector<ProcessedElement> &filtered_elements, double scale)
{
	std::vector<AircraftStripSegment> runways, taxiways;
	std::vector<std::vector<std::pair<int, int>>> runway_areas, aprons;
	for (const auto &element : elements) {
		if (!element.is_way())
			continue;
		const auto &way = element.as_way();
		const auto aeroway = way.tags.get("aeroway");
		const auto area_kind = aeroway_area_kind(way);
		auto ring = [&] {
			std::vector<std::pair<int, int>> points;
			points.reserve(way.nodes.size());
			for (const auto &node : way.nodes)
				points.emplace_back(node.x, node.z);
			return points;
		};
		if (area_kind == AerowayAreaKind::Runway) {
			runway_areas.push_back(ring());
		} else if (area_kind == AerowayAreaKind::Apron) {
			aprons.push_back(ring());
		} else if (aeroway == "runway" || aeroway == "stopway") {
			append_aircraft_strip_segments(runways, way, scale);
		} else if (aeroway == "taxiway") {
			append_aircraft_strip_segments(taxiways, way, scale);
		}
	}
	if (runways.empty() && taxiways.empty() && runway_areas.empty() && aprons.empty())
		return 0;

	double min_x = std::numeric_limits<double>::max();
	double min_z = std::numeric_limits<double>::max();
	double max_x = std::numeric_limits<double>::lowest();
	double max_z = std::numeric_limits<double>::lowest();
	for (const auto &strip : runways) {
		min_x = std::min(min_x, std::min(strip.ax, strip.bx) - strip.half);
		max_x = std::max(max_x, std::max(strip.ax, strip.bx) + strip.half);
		min_z = std::min(min_z, std::min(strip.az, strip.bz) - strip.half);
		max_z = std::max(max_z, std::max(strip.az, strip.bz) + strip.half);
	}
	for (const auto &strip : taxiways) {
		min_x = std::min(min_x, std::min(strip.ax, strip.bx) - strip.half);
		max_x = std::max(max_x, std::max(strip.ax, strip.bx) + strip.half);
		min_z = std::min(min_z, std::min(strip.az, strip.bz) - strip.half);
		max_z = std::max(max_z, std::max(strip.az, strip.bz) + strip.half);
	}
	for (const auto *areas : {&runway_areas, &aprons})
		for (const auto &area : *areas)
			for (const auto &[x, z] : area) {
				min_x = std::min(min_x, static_cast<double>(x));
				max_x = std::max(max_x, static_cast<double>(x));
				min_z = std::min(min_z, static_cast<double>(z));
				max_z = std::max(max_z, static_cast<double>(z));
			}

	auto should_drop = [&](const ProcessedElement &element) {
		if (!element.is_way())
			return false;
		const auto &way = element.as_way();
		if (way.nodes.size() < 3 ||
				(!way.tags.contains("building") && !way.tags.contains("building:part")))
			return false;
		double cx = 0.0, cz = 0.0;
		for (const auto &node : way.nodes) {
			cx += node.x;
			cz += node.z;
		}
		cx /= way.nodes.size();
		cz /= way.nodes.size();
		if (cx < min_x || cx > max_x || cz < min_z || cz > max_z)
			return false;
		if (std::any_of(runways.begin(), runways.end(),
					[&](const auto &strip) { return strip.contains(cx, cz); }) ||
				std::any_of(
						runway_areas.begin(), runway_areas.end(), [&](const auto &area) {
							return aircraft_area_contains(area, cx, cz);
						}))
			return true;
		const bool traced_overture = way.tags.get("source") == "overture_maps";
		return traced_overture &&
			   (std::any_of(taxiways.begin(), taxiways.end(), [&](const auto &strip) {
				   return strip.contains(cx, cz);
			   }) || std::any_of(aprons.begin(), aprons.end(), [&](const auto &area) {
				   return aircraft_area_contains(area, cx, cz);
			   }));
	};
	if (std::none_of(elements.begin(), elements.end(), should_drop))
		return 0;
	auto candidate_elements = elements;
	const auto before = candidate_elements.size();
	candidate_elements.erase(std::remove_if(candidate_elements.begin(),
									 candidate_elements.end(), should_drop),
			candidate_elements.end());
	const auto dropped = before - candidate_elements.size();
	filtered_elements = std::move(candidate_elements);
	return dropped;
}
}
}
