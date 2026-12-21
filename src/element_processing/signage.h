#pragma once
#include "../args.h"
#include "../decals/registry.h"
#include "../floodfill_cache.h"
#include "../osm_parser.h"
#include "building_facade.h"
#include "world_editor.h"
#include <cstddef>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <tuple>
#include <unordered_map>
#include <unordered_set>

namespace arnis::bridges
{
class BridgeSurfaceMap;
}
namespace arnis::fm_town_signs
{
struct Plan;
}
namespace arnis::signage
{
struct GuidePlan;
bool place_native_sign_panel(world_editor::WorldEditor &editor, int x, int y, int z,
		std::int8_t facing, const decals::DecalKey &key, bool require_hosts);

struct StreetNameBlade
{
	std::string name;
	std::pair<double, double> direction{1.0, 0.0};
	int half_width{1};
};
struct IntersectionPost
{
	std::uint64_t owner_way{0};
	std::vector<StreetNameBlade> blades;
};
using IntersectionIndex = std::unordered_map<std::uint64_t, IntersectionPost>;
using CrossingRails =
		std::pair<std::pair<int, int>, std::vector<std::pair<double, double>>>;

struct NodeSignHeading
{
	std::pair<double, double> dir{0.0, 0.0};
	bool both_ways{false};
	int kerb{0};
};

struct SignageContext
{
	std::shared_ptr<const decals::DecalRegistry> registry;
	SignageLevel level{SignageLevel::None};
	decals::SignRegion region{decals::SignRegion::Europe};
	// Country-level route shield conventions refine the broader SignRegion.
	std::string country;
	IntersectionIndex intersections;
	std::shared_ptr<const GuidePlan> guide;
	std::shared_ptr<const arnis::fm_town_signs::Plan> town;
	mutable std::unordered_map<std::uint64_t, NodeSignHeading> node_headings;
	mutable std::unordered_map<std::uint64_t, CrossingRails> crossing_rails;
	double scale{1.0};
	// Placement-only mask. Cleared after signage placement to release the large
	// per-column bitmap before serialization; summary/report data stays resident.
	mutable RoadMaskBitmap carriageway;
	void release_placement_masks() const
	{
		carriageway = RoadMaskBitmap::new_empty();
		node_headings.clear();
		crossing_rails.clear();
	}
	void note(const char *kind, int x, int y, int z) const;
	std::string summary(bool verbose) const;

private:
	mutable std::mutex report_mutex;
	mutable std::map<std::string,
			std::pair<std::size_t, std::set<std::tuple<int, int, int>>>>
			report;

public:
	bool has(const decals::DecalKey &key) const
	{
		return registry && registry->contains(key);
	}
};

struct WaySigns
{
	std::optional<decals::DecalKey> speed, shield, no_entry, cycleway;
};
WaySigns highway_way_signs(
		const tags_t &tags, decals::SignRegion region, std::string_view country = {});
std::optional<decals::DecalKey> highway_node_sign(const tags_t &tags, SignageLevel level);
std::optional<decals::DecalKey> power_sign(const tags_t &tags);
std::vector<decals::DecalKey> advertising_keys(const tags_t &tags, std::uint64_t id);
std::optional<decals::DecalKey> information_key(const ProcessedNode &node);
std::optional<decals::DecalKey> furniture_pictogram(const tags_t &tags);
std::shared_ptr<const decals::DecalRegistry> build_registry(
		const std::vector<ProcessedElement> &elements, SignageLevel level,
		decals::SignRegion region, double scale,
		int first_map_id = decals::DecalRegistry::FIRST_ID, bool winter = false,
		std::string_view country = {}, const XZBBox *bounds = nullptr,
		const arnis::fm_town_signs::Plan *town_plan = nullptr);
std::shared_ptr<const SignageContext> build_context(
		const std::vector<ProcessedElement> &elements, SignageLevel level,
		decals::SignRegion region, double scale, const RoadMaskBitmap &carriageway,
		int first_map_id = decals::DecalRegistry::FIRST_ID, bool winter = false,
		std::string_view country = {}, const XZBBox *bounds = nullptr);
IntersectionIndex build_intersection_index(
		const std::vector<ProcessedElement> &elements, double scale);
std::unordered_map<std::uint64_t, NodeSignHeading> build_node_headings(
		const std::vector<ProcessedElement> &elements, SignageLevel level, double scale);
void place_node_signage(world_editor::WorldEditor &editor, const ProcessedNode &node,
		SignageLevel level, decals::SignRegion region);
void place_way_signage(world_editor::WorldEditor &editor, const ProcessedWay &way,
		decals::SignRegion region);

// Building and POI signage
struct NameSign
{
	std::string text;
	std::optional<decals::DecalKey> key;
};
std::optional<NameSign> poi_name(const tags_t &tags, SignageLevel level);
std::optional<decals::DecalKey> house_number(const tags_t &tags, SignageLevel level);
void generate_building_signage(world_editor::WorldEditor &editor, const ProcessedWay &way,
		const std::optional<building_facade::FacadeAnchor> &anchor);
void generate_node_signage(world_editor::WorldEditor &editor, const ProcessedNode &node,
		const BuildingFootprintBitmap &footprints, const RoadMaskBitmap &road_mask,
		bool crossing_has_sign = false);
void generate_node_facade_signage(world_editor::WorldEditor &editor,
		const ProcessedNode &node, const BuildingFootprintBitmap &footprints,
		const RoadMaskBitmap &road_mask);
void generate_power_signage(world_editor::WorldEditor &editor, const ProcessedWay &way,
		const RoadMaskBitmap &road_mask);
void generate_highway_way_signage(world_editor::WorldEditor &editor,
		const ProcessedWay &way, const BuildingFootprintBitmap &footprints,
		const RoadMaskBitmap &road_mask);
void generate_guide_signage(world_editor::WorldEditor &editor, const ProcessedWay &way,
		const BuildingFootprintBitmap &footprints,
		const bridges::BridgeSurfaceMap &bridge_surface);
void generate_town_signage(world_editor::WorldEditor &editor, const ProcessedWay &way,
		const BuildingFootprintBitmap &footprints,
		const bridges::BridgeSurfaceMap &bridges);
void generate_parking_signage(world_editor::WorldEditor &editor, const ProcessedWay &way,
		const BuildingFootprintBitmap &footprints, const RoadMaskBitmap &road_mask);

// Billboard and advertising support
bool generate_billboard(
		WorldEditor &editor, const ProcessedNode &node, const RoadMaskBitmap &road_mask);
bool generate_column(WorldEditor &editor, const ProcessedNode &node);
bool generate_poster_box_posters(WorldEditor &editor, const ProcessedNode &node);
bool generate_information_board(
		WorldEditor &editor, const ProcessedNode &node, const RoadMaskBitmap &road_mask);
std::optional<decals::DecalKey> plaque_key(const tags_t &tags);
std::optional<std::string> machine_front(const tags_t &tags);
std::optional<decals::DecalKey> platform_name_key(const tags_t &tags);
bool place_platform_name(WorldEditor &editor, int x, int y, int z, std::int8_t facing,
		const std::string &name);
bool generate_plaque(WorldEditor &editor, const ProcessedNode &node);
void place_bus_stop_signs(
		WorldEditor &editor, const tags_t &tags, int x, int sign_y, int z);

}
