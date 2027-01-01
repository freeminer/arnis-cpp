#pragma once

#include "../../../arnis_adapter.h"
#include "../block_definitions.h"
#include "fm_highway_connectivity.h"

#include <unordered_map>
#include <vector>
#include <optional>
#include <string>
#include <tuple>
#include <functional>
#include <span>
#include <memory>

namespace arnis
{
struct ProcessedWay;
class ProcessedElement;
class FloodFillCache;
class CoordinateBitmap;
struct Args;
enum class WaterDetail;
namespace road_markings
{
class RoadMarkingIndex;
}
namespace world_editor
{
struct WorldEditor;
}
namespace bridges
{
struct BridgeMemberInfo;
struct BridgeRampInfo;
class BridgeStructureMap;
}
}

namespace arnis::highways
{
class TunnelPortalMap;

struct HighwayTunnelCell;
class TunnelPortalMap;

struct RoadStep
{
	int high_x = 0;
	int high_y = 0;
	int high_z = 0;
	int down_x = 0;
	int down_z = 0;
	int half_width = 0;

	static std::optional<RoadStep> between(
			std::tuple<int, int, int> a, std::tuple<int, int, int> b, int half_width);
};

struct RoadStripe
{
	int x = 0;
	int y = 0;
	int z = 0;
	Block paint{};
};

struct RoadEntrance
{
	int x = 0;
	int z = 0;
	int out_x = 0;
	int out_z = 0;
	int road_y = 0;
	int half_width = 0;
};

void finish_road_steps(
		world_editor::WorldEditor &editor, const std::vector<RoadStep> &steps);
void append_tunnel_road_steps(const ProcessedWay &way,
		const std::vector<HighwayTunnelCell> &cells, std::size_t first,
		std::vector<RoadStep> &steps);
void append_tunnel_road_stripes(const ProcessedWay &way,
		const std::vector<HighwayTunnelCell> &cells, std::size_t first, const Args &args,
		const crate::road_markings::RoadMarkingIndex &markings,
		std::vector<RoadStripe> &stripes);
void append_tunnel_road_entrances(const ProcessedWay &way,
		const std::vector<HighwayTunnelCell> &cells, std::size_t first,
		const TunnelPortalMap &portals, std::vector<RoadEntrance> &entrances);
void finish_road_entrances(
		world_editor::WorldEditor &editor, const std::vector<RoadEntrance> &entrances);
void finish_road_stripes(
		world_editor::WorldEditor &editor, const std::vector<RoadStripe> &stripes);

/// Physical radius used by the OSM `aeroway=helipad` node renderer and tile
/// assignment; kept shared so tile ownership covers the exact rendered disc.
inline constexpr double HELIPAD_NODE_RADIUS_M = 8.0;
std::span<const Block> square_paving(const std::string &surface);
Block paving_block(int x, int z, std::span<const Block> blocks);

// Default total lane count for a highway when OSM does not provide `lanes`.
// Kept public within the generator module to match Rust's pre-scan API.
int highway_default_lanes(const std::string &highway_type);
std::optional<double> parse_width_tag_m(
		const std::unordered_map<std::string, std::string> &tags);

/// Shared highway classification used by surface masks, barriers and signage.
bool is_carriageway(const std::string &highway_type);
bool stamps_bridge_square(const ProcessedWay &way);
std::optional<int> kept_core(const ProcessedWay &way, const std::string &highway_type,
		double scale, bool narrow_to_paths, const std::function<bool(int, int)> &on_path);
std::optional<std::string> surface_highway_type(const ProcessedWay &way);
bool below_street_level(const crate::tags_t &tags);
bool area_under_ground(const crate::tags_t &tags);
bool tunnel_renders_at_surface(
		const ProcessedWay &way, const world_editor::WorldEditor *editor, double scale);
CoordinateBitmap collect_road_surface_coords(
		const std::vector<ProcessedElement> &elements,
		const world_editor::WorldEditor &editor, const ::XZBBox &xzbbox, double scale,
		WaterDetail water_detail, const CoordinateBitmap *building_footprints = nullptr,
		const CoordinateBitmap *wall_footprints = nullptr,
		const CoordinateBitmap *mapped_paths = nullptr,
		CoordinateBitmap *cut_cells = nullptr,
		const std::function<bool(const ProcessedElement &)> *element_filter = nullptr);
CoordinateBitmap collect_lowered_street_coords(
		const std::vector<ProcessedElement> &elements, const ::XZBBox &xzbbox,
		const CoordinateBitmap &wall_footprints, const world_editor::WorldEditor &editor,
		double scale, bool enabled,
		const bridges::BridgeStructureMap *bridge_structures = nullptr);
CoordinateBitmap collect_square_cells(const std::vector<ProcessedElement> &elements,
		const CoordinateBitmap &sunk_streets, const ::XZBBox &xzbbox, double scale);
std::pair<CoordinateBitmap, CoordinateBitmap> collect_sunk_street_adjacent_masks(
		const std::vector<ProcessedElement> &elements,
		const world_editor::WorldEditor &editor, const CoordinateBitmap &wall_footprints,
		const CoordinateBitmap &mapped_paths, CoordinateBitmap &sunk_streets,
		const CoordinateBitmap &carriageway, const ::XZBBox &xzbbox, double scale,
		WaterDetail water_detail);
CoordinateBitmap collect_road_surface_coords(
		const std::vector<ProcessedElement> &elements,
		const world_editor::WorldEditor &editor, const ::XZBBox &xzbbox, double scale);
CoordinateBitmap collect_mapped_path_coords(const std::vector<ProcessedElement> &elements,
		const world_editor::WorldEditor &editor, const ::XZBBox &xzbbox, double scale,
		WaterDetail water_detail);
CoordinateBitmap collect_garden_streets(const std::vector<ProcessedElement> &elements,
		const world_editor::WorldEditor &editor, const ::XZBBox &xzbbox, double scale,
		WaterDetail water_detail, const FloodFillCache &flood_fill_cache);
CoordinateBitmap collect_roads_at_grade(const std::vector<ProcessedElement> &elements,
		const ::XZBBox &xzbbox, double scale);
void mark_crossings_for_ground(world_editor::WorldEditor &editor,
		const std::vector<ProcessedElement> &elements,
		const crate::road_markings::RoadMarkingIndex &markings, double scale);

/// Canonical terrain-following surface profile shared by road and bridge ramps.
std::vector<int> road_profile(const world_editor::WorldEditor &editor,
		const ProcessedWay &way, int block_range, const HighwayConnectivity &connectivity,
		const std::function<std::optional<int>(int, int)> &pin_at,
		const std::function<int(int, int)> &hold_at = {});
/// Stable ground level used for roads meeting at one connected junction.
int junction_level(const world_editor::WorldEditor &editor, int x, int z);
void plan_highway_continuations(HighwayConnectivity &connectivity,
		const std::vector<ProcessedElement> &elements,
		const world_editor::WorldEditor &editor, const TunnelPortalMap &portals,
		const bridges::BridgeStructureMap &bridges, double scale);

class TunnelPortalMap;
// Exact road surface for moving traffic: a deck, ramp, or the laid at-grade
// profile, rather than the top of whatever happens to occupy a column.
class RoadSurfaces
{
public:
	RoadSurfaces(const world_editor::WorldEditor &editor,
			const bridges::BridgeStructureMap &bridges,
			const HighwayConnectivity &connectivity,
			const TunnelPortalMap &tunnel_portals, double scale);
	~RoadSurfaces();
	int y_at(const ProcessedWay &way, int x, int z) const;

private:
	struct WaySurface;
	const world_editor::WorldEditor &editor_;
	const bridges::BridgeStructureMap &bridges_;
	const HighwayConnectivity &connectivity_;
	const TunnelPortalMap &tunnel_portals_;
	double scale_;
	mutable std::unordered_map<std::uint64_t, std::shared_ptr<const WaySurface>> ways_;
	std::shared_ptr<const WaySurface> surface_of(const ProcessedWay &way) const;
};

// Closed aeroway polygons handled by the aeroway renderer and flood-fill cache.
enum class AerowayAreaKind
{
	Runway,
	Apron,
};
std::optional<AerowayAreaKind> aeroway_area_kind(const ProcessedWay &way);
bool is_aeroway_area(const ProcessedWay &way);
// Remove buildings that occupy aircraft pavement before building-dependent
// indices and masks are prepared. The filtered output is left untouched when
// no buildings are removed, avoiding a copy of the OSM element vector.
std::size_t drop_buildings_on_aircraft_pavement(
		const std::vector<ProcessedElement> &elements,
		std::vector<ProcessedElement> &filtered_elements, double scale);
// Paved airport areas which take part in sealed-surface precedence.
std::optional<crate::block_definitions::Block> aeroway_area_block(
		const ProcessedWay &way);

/// Remove street lamps whose plinths were swallowed by the later water pass.
void drop_lamps_in_water(world_editor::WorldEditor &editor);

void generate_aeroway(world_editor::WorldEditor &editor, const ProcessedWay &way,
		const Args &args, const CoordinateBitmap &building_footprints,
		const FloodFillCache &fill_cache);

// Effective half-width of a paved way, including lane and explicit width tags.
int highway_block_range(const std::string &highway_type,
		const std::unordered_map<std::string, std::string> &tags, double scale);

// Number of lanes used for road marking layout, including tagged overrides.
int lane_marking_count(const std::string &highway_type, const crate::tags_t &tags);

// Rust exposes the selected way palette as a static block slice. The returned
// palette is backed by process-lifetime storage, so callers can retain this
// view without copying a vector for every OSM way.
std::span<const crate::block_definitions::Block> surface_palette_view(
		const std::string &highway_type, const crate::tags_t &tags);

} // namespace arnis::highways
