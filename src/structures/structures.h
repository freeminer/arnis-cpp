#pragma once

#include <cstddef>
#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <utility>
#include <vector>
#include <string>
#include <optional>
#include <tuple>
#include <unordered_set>
#include <unordered_map>

#include "../../../arnis_adapter.h"
#include "../block_definitions.h"
#include "../floodfill_cache.h"
#include "../osm_parser.h"

namespace arnis::bridges
{
class BridgeSurfaceMap;
}

namespace arnis::structures
{
struct StructureAsset
{
	const char *name;
	const char *schematic;
	int width = 0, height = 0, length = 0;
	unsigned default_rotation = 0;
};
const std::vector<StructureAsset> &rust_structure_assets();
const StructureAsset *find_structure_asset(const std::string &name);
const StructureAsset *find_structure_asset_ci(const std::string &name);
const StructureAsset *find_structure_asset_alias(const std::string &name);
std::string canonical_structure_name(const std::string &name);
std::filesystem::path structure_asset_path(const WorldEditor &, const std::string &name);
bool structure_asset_available(const WorldEditor &, const std::string &name);
std::vector<std::string> missing_structure_assets(const WorldEditor &);
std::optional<std::tuple<int, int, int>> structure_dimensions(
		const WorldEditor &, const std::string &name);
std::vector<std::pair<std::string, std::tuple<int, int, int>>>
available_structure_dimensions(const WorldEditor &);
std::vector<std::string> invalid_structure_assets(const WorldEditor &);
struct StructureAudit
{
	std::size_t total = 0, available = 0, missing = 0, invalid = 0;
};
StructureAudit audit_structures(const WorldEditor &);
std::string format_structure_audit(const StructureAudit &);
bool audit_usable(const StructureAudit &);
std::string structure_registry_fingerprint();
std::string structure_registry_manifest();
bool structure_registry_valid();
bool structure_has_procedural_generator(const std::string &name);
std::vector<StructureAsset> procedural_structure_assets();
std::vector<StructureAsset> schematic_only_structure_assets();
enum class StructureBackend
{
	Procedural,
	Schematic,
	Missing
};
StructureBackend structure_backend(const WorldEditor &, const std::string &name);
struct PlacementResult
{
	bool recognized = false;
	bool placed = false;
	const char *asset = nullptr;
};
std::vector<PlacementResult> place_structures_checked(WorldEditor &,
		const std::vector<std::string> &, int x, int z, unsigned rotation = 0,
		std::size_t area_cells = 0);
PlacementResult place_structure_auto(WorldEditor &, const std::string &, int x, int z,
		unsigned rotation = 0, std::size_t area_cells = 0);
std::vector<PlacementResult> place_structures_auto(WorldEditor &,
		const std::vector<std::string> &, int x, int z, unsigned rotation = 0,
		std::size_t area_cells = 0);
struct PlacementStats
{
	std::size_t recognized = 0, placed = 0, missing = 0;
};
struct CheckedPlacements
{
	PlacementStats stats;
	StructureAudit audit;
	std::vector<PlacementResult> results;
};
CheckedPlacements place_structures_with_audit(WorldEditor &,
		const std::vector<std::string> &, int x, int z, unsigned rotation = 0,
		std::size_t area_cells = 0);
PlacementStats placement_stats(const std::vector<PlacementResult> &);
std::vector<std::string> normalize_structure_names(const std::vector<std::string> &);
std::vector<std::string> valid_structure_names();
PlacementResult place_named_structure_result(
		WorldEditor &, const std::string &, int x, int z, std::size_t area_cells = 0);
PlacementResult place_named_structure_rotated(WorldEditor &, const std::string &, int x,
		int z, unsigned rotation, std::size_t area_cells = 0);
bool place_named_structure(
		WorldEditor &, const std::string &name, int x, int z, std::size_t area_cells = 0);

namespace fountain
{
// Maximum horizontal reach of a point-mapped fountain, including its anchor
// nudge. Used by tile assignment so every tile touched by a sunk basin gets
// the fountain pass after that tile's terrain pass.
std::optional<int> node_spread(const tags_t &tags, double scale);
// Furthest footprint cell from the anchor, without the anchor nudge. Used by
// conservative water masks when the exact room-dependent model cannot be picked.
int node_reach_bound(const tags_t &tags, double scale);
void place_node(WorldEditor &, const tags_t &, int x, int z, double scale,
		const CoordinateBitmap &roads, const CoordinateBitmap &wall_footprints);
void place_area(
		WorldEditor &, const tags_t &, const std::vector<std::pair<int, int>> &cells);
std::vector<std::pair<int, int>> with_ring(const std::vector<std::pair<int, int>> &fill,
		const std::vector<std::pair<int, int>> &ring);
std::vector<std::pair<int, int>> node_columns(const WorldEditor &, const tags_t &, int x,
		int z, double scale, const CoordinateBitmap &roads,
		const CoordinateBitmap &wall_footprints);
void place(WorldEditor &editor, int x, int z, std::size_t area_cells);
std::vector<std::pair<int, int>> point_columns(const WorldEditor &editor, int x, int z);
}

namespace playground
{
struct Device
{
	enum class Piece : std::uint8_t
	{
		Swing,
		DoubleSwing,
		Slide
	};
	int x{}, z{};
	Piece piece{Piece::Swing};
	std::optional<unsigned> turn;
};

class Clutter
{
public:
	struct Rect
	{
		int x0 = 0, z0 = 0, x1 = -1, z1 = -1;
		static Rect at(int x, int z) { return {x, z, x, z}; }
		Rect united(const Rect &other) const;
		Rect moved(int dx, int dz) const;
		std::size_t area() const;
		bool has(int x, int z) const;
		bool holds(const Rect &other) const;
		bool overlaps(const Rect &other) const;
		Rect grown(int amount) const;
	};

	static std::shared_ptr<const Clutter> collect(
			const std::vector<ProcessedElement> &elements, const FloodFillCache &fills,
			const std::optional<std::chrono::milliseconds> &timeout,
			std::optional<Rect> own = std::nullopt);
	bool contains(int x, int z) const;
	bool covers(int x, int z) const;
	const std::optional<Rect> &own() const { return own_; }
	const std::vector<Device> &devices(std::uint64_t site) const;

private:
	std::unordered_set<std::uint64_t> cells_;
	std::unordered_map<std::uint64_t, std::vector<Device>> devices_;
	std::vector<std::pair<std::uint64_t, Rect>> grounds_;
	std::unordered_map<std::uint64_t, std::vector<std::size_t>> bins_;
	std::optional<Rect> own_;
	std::vector<std::size_t> near_(const Rect &rect) const;
	std::vector<std::pair<int, int>> way_cells(const ProcessedWay &way,
			const FloodFillCache &fills,
			const std::optional<std::chrono::milliseconds> &timeout) const;
};

void scatter_playgrounds(WorldEditor &editor,
		const std::vector<std::pair<int, int>> &cells,
		const CoordinateBitmap *roads = nullptr,
		const CoordinateBitmap *buildings = nullptr,
		const bridges::BridgeSurfaceMap *bridge_surface = nullptr, std::uint64_t site = 0,
		Block surface = SAND);
}

namespace lighthouse
{
void place(WorldEditor &editor, int x, int z);
}

namespace crane
{
void maybe_place_crane(
		WorldEditor &editor, const std::vector<std::pair<int, int>> &cells);
void maybe_place_crane(WorldEditor &, const std::vector<std::pair<int, int>> &cells,
		const CoordinateBitmap &building_footprints);
void place_mapped(WorldEditor &, int x, int z, const tags_t &tags,
		const CoordinateBitmap &building_footprints);
std::optional<std::pair<int, int>> mapped_crane_on(
		const WorldEditor &, const std::vector<std::pair<int, int>> &cells);
void place_on_site(WorldEditor &, int x, int z, int base_y, std::uint64_t seed);
}

namespace excavator
{
void scatter_excavators(
		WorldEditor &editor, const std::vector<std::pair<int, int>> &cells);
}

namespace tractor
{
void maybe_place_tractor(
		WorldEditor &editor, const std::vector<std::pair<int, int>> &cells);
}

namespace boat
{
void scatter_boats(WorldEditor &editor, int min_x, int min_z, int max_x, int max_z);
}

namespace car
{
void maybe_place_car(WorldEditor &editor, int cx, int cz, uint8_t rot_base);
void place_vehicle(WorldEditor &editor, int cx, int cz, uint8_t rot_base, bool camper,
		std::uint64_t h);
void maybe_place_car_on_deck(WorldEditor &editor, int cx, int cz, int base_y,
		uint8_t rot_base, int max_height);
}

namespace helicopter
{
void maybe_place_helicopter(WorldEditor &editor, int cx, int cz);
}

namespace starship
{
inline constexpr uint64_t STARBASE_PAD2_INNER_RING_WAY = 1486752423ULL;
void place_on_launch_mount(WorldEditor &editor, const ProcessedWay &ring);
}

namespace tombstone
{
void maybe_place(WorldEditor &editor, int x, int z, const RoadMaskBitmap &road_mask);
bool near_crypt(int x, int z);
bool place_model(WorldEditor &editor, bool cross, std::pair<int, int> anchor,
		std::pair<int, int> dir, std::uint64_t seed);
bool place_grave(WorldEditor &editor, std::pair<int, int> head, std::pair<int, int> dir,
		std::uint64_t seed);
bool place_cross(WorldEditor &editor, int x, int z);
void maybe_place_crypt(
		WorldEditor &editor, int x, int z, const RoadMaskBitmap &road_mask);
}

namespace windturbine
{
void place(WorldEditor &editor, int x, int z);
}

}
