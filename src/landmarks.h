#pragma once

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

#include "building_values.h"

namespace arnis
{
class ProcessedElement;
struct Args;
}
namespace arnis::world_editor
{
struct WorldEditor;
}
namespace arnis::structures
{
struct PalettizedSchematic;
}

namespace arnis::landmarks
{

inline constexpr int MAX_LEVELLED_SPREAD = 16;
inline constexpr int NEAR_BUILDING = 6;
inline constexpr int FAR_FROM_BUILDING = 24;
inline constexpr int MOST_BEYOND_PERCENT = 15;

bool cut_allowed(int over, int height);
int drawing_height(int height, double scale);
int drawing_margin(int metres, double scale);

// Static metadata mirrors landmarks.rs.  The schematic path is deliberately
// kept alongside the placement data so a library client can decide when and
// how to materialise the model.
struct Landmark
{
	const char *name;
	const char *qid;
	std::vector<std::pair<std::string, std::uint64_t>> osm_ids;
	const char *schematic_path;
	double latitude, longitude;
	double anchor_x, anchor_z;
	int ground_y, ground_offset;
	std::vector<std::string> interior_markers;
	int ground_overlap;
	double suppress_half_x, suppress_half_z;
	int reach_m;
	int height;
	std::shared_ptr<const structures::PalettizedSchematic> (*built_model)() = nullptr;
	// Some surveyed assets drape each model column over terrain; terrain-derived
	// relief assets instead require the native elevation scale and stay level.
	bool on_terrain = false;
	bool requires_true_relief = false;
	// A pre-oriented model is eligible only when the map turn is within the
	// Rust catalogue's tolerance. Such a model is already aligned to world XZ
	// and must not be rotated again while stamping.
	std::optional<double> turn = std::nullopt;
	// Optional overlay authored in the same schematic box; it fills only cells
	// left empty by the model's own columns.
	const char *shared_schematic_path = nullptr;
	// Entry drawings are downloaded into the shared cache and may need a
	// quarter-turn independent of the world's residual rotation.
	std::optional<double> drawing_rotation = std::nullopt;
	// Published drawings use a prescan-selected terrain datum. Keeping it on
	// the landmark prevents each placement pass from independently re-leveling.
	std::optional<int> fixed_base_y = std::nullopt;
	std::shared_ptr<const std::string> owned_name;
	std::shared_ptr<const std::string> owned_qid;
	std::shared_ptr<const std::string> owned_schematic_path;
	// Published entry drawings are validated and sanitized before placement.
	std::shared_ptr<const structures::PalettizedSchematic> prepared_schematic;
};

// Projection is owned by the map host.  Supplying resolved world anchors
// preserves the Rust prescan's separation between coordinate transformation
// and landmark matching, without tying this library to a particular exporter.
struct WorldAnchor
{
	const char *qid;
	int x, z;
	// Distinguishes catalogue variants sharing a QID but using different
	// geographic anchors/assets. Null preserves the older QID-only API.
	const Landmark *landmark = nullptr;
};
struct WorldBounds
{
	int min_x, min_z, max_x, max_z;
};
struct Placement
{
	const Landmark *landmark = nullptr;
	int world_x = 0, world_z = 0;
	std::shared_ptr<const Landmark> dynamic_owner;
};
struct PrescanResult
{
	std::vector<Placement> placements;
	std::vector<building_values::EntryReliefAsset> entry_reliefs;
	std::vector<std::pair<std::string, std::uint64_t>> suppressed;
	std::vector<std::pair<int, int>> deferred_regions;
};

using NeighbourColumns = std::vector<std::vector<std::pair<int, int>>>;

// World columns covered by placed landmark drawings, plus the one-column
// clearance ring used by vegetation and tree placement.
std::vector<std::pair<int, int>> drawn_columns(
		const PrescanResult &plan, double scale, double rotation_degrees);
NeighbourColumns neighbours_kept(const PrescanResult &plan,
		const std::vector<ProcessedElement> &elements, double scale,
		double rotation_degrees,
		const std::function<bool(const std::pair<std::string, std::uint64_t> &)>
				&standing);

const std::vector<Landmark> &catalogue();
bool sturdy(const world_editor::WorldEditor &editor, Block block);
bool has_landmark(const std::string &qid);
std::unordered_set<std::uint64_t> replaced_doors(
		const std::vector<ProcessedElement> &elements,
		const std::vector<std::pair<std::string, std::uint64_t>> &suppressed,
		const std::function<bool(const std::pair<std::string, std::uint64_t> &)> &drawn);
// Shared gate for prescan, elevation fitting and placement, matching Rust's
// landmarks::placed: only enabled landmark props in object-building runs count.
bool placed(const Args &args);
// True when this generation run places a bundled landmark that replaces the
// given OSM element (used by ground reconciliation before landmark stamping).
bool builds(const Args &args, const std::string &kind, std::uint64_t id);
// Fill cells enclosed by true mask cells. The mask is row-major: z * span_x + x.
std::vector<std::uint8_t> fill_enclosed(
		const std::vector<std::uint8_t> &mask, std::size_t span_x, std::size_t span_z);
PrescanResult prescan(const std::vector<ProcessedElement> &elements,
		const std::vector<WorldAnchor> &anchors, const WorldBounds &world_bounds,
		double scale, double rotation_degrees = 0.0,
		const std::vector<std::pair<std::string, std::uint64_t>> &already_suppressed = {},
		std::optional<double> relief_blocks_per_meter = std::nullopt);
std::vector<std::vector<std::pair<int, int>>> placement_regions(
		const PrescanResult &, double scale);
// Stamp one resolved landmark after ground generation.  Placement intentionally
// uses the generic Sponge decoder rather than an exporter-specific writer.
bool place(world_editor::WorldEditor &, const Placement &, double scale,
		double rotation_degrees = 0.0,
		const std::vector<std::pair<int, int>> *neighbours_kept = nullptr);
std::size_t place_all(world_editor::WorldEditor &, const PrescanResult &, double scale,
		double rotation_degrees = 0.0, const NeighbourColumns *neighbours_kept = nullptr);
// Add validated, cached building-entry drawings to the ordinary landmark
// placement plan so tile deferral and suppression use the same path.
void add_entry_drawings(PrescanResult &, const std::vector<ProcessedElement> &,
		world_editor::WorldEditor &, const Args &,
		const std::filesystem::path &entries_seed,
		const std::vector<ProcessedElement> *whole_extract_elements = nullptr);
void add_entry_relief_assets(PrescanResult &, const std::vector<ProcessedElement> &,
		world_editor::WorldEditor &, const Args &,
		const std::filesystem::path &entries_seed,
		const std::vector<ProcessedElement> *whole_extract_elements = nullptr);

} // namespace arnis::landmarks
