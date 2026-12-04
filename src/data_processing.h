#pragma once
#include "../../arnis_adapter.h"
#include "floodfill_cache.h"
#include "args.h"
#include <array>
#include <cstdint>
#include <unordered_map>
#include <unordered_set>
#include <algorithm>
#include <filesystem>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace arnis
{
namespace overture
{
class OvertureHints;
}
namespace mapillary
{
class FacadeJob;
}
// Note: Types are defined in arnis_adapter.h, no forward declarations needed

// Hash for pair<string, uint64_t> used in StillWaterSurfaces
struct PairHashStringUint
{
	std::size_t operator()(const std::pair<std::string, std::uint64_t> &p) const noexcept
	{
		// Simple hash combining string hash and uint64
		std::size_t h1 = std::hash<std::string>{}(p.first);
		std::size_t h2 = std::hash<std::uint64_t>{}(p.second);
		return h1 ^ (h2 << 1);
	}
};

enum class WorldFormat
{
	JavaAnvil,
	BedrockMcWorld,
	LuantiWorld,
	HytaleWorld
};
// Internal Y ceiling of Hytale's 320-block column after its -64 storage offset.
inline constexpr std::int32_t HYTALE_MAX_Y = 383;
using OutlineSuppression =
		std::unordered_set<std::pair<std::string, std::uint64_t>, PairHashStringUint>;
using PartGroups = std::unordered_map<std::uint64_t, std::uint64_t>;
using RelationPartGroups = std::unordered_map<std::uint64_t, std::uint64_t>;

struct PreparedBuildingData
{
	OutlineSuppression outline_suppression;
	PartGroups part_groups;
	RelationPartGroups relation_part_groups;
	// Rust's parser propagates outline/relation tags to way and relation parts
	// before feature processing. Keep the resulting additions separate so host-
	// prepared inputs and the in-pipeline path apply identical tags.
	std::unordered_map<std::uint64_t, tags_t> inherited_way_tags;
	std::unordered_map<std::uint64_t, tags_t> inherited_relation_tags;
	// Masonry facade tags mapped on an outline/relation are inherited by
	// untagged building parts in the same prepared group, as in Rust parsing.
	std::unordered_map<std::uint64_t, tags_t> inherited_facade_tags;
	std::unordered_set<std::uint64_t> suppressed_relations;
	// Building-part relations spatially associated with a residential outline
	// inherit its storey-height scale, matching Rust's HousingRelationParts.
	std::unordered_set<std::uint64_t> housing_relation_parts;
};

PreparedBuildingData prepare_building_data(const std::vector<ProcessedElement> &elements);

struct GenerationOptions
{
	WorldFormat format = WorldFormat::JavaAnvil;
	std::optional<PreparedBuildingData> prepared_buildings;
	std::filesystem::path output_path;
	std::string level_name;
	// Rust-compatible optional custom world folder name.  Backends may use this
	// with world_utils::unique_world_folder_name when allocating output paths.
	std::optional<std::string> world_name;
	bool map_preview = false, map_item = true, bake_lighting = false, use_3d = true;
	std::optional<structures::PropSet> props;
	std::optional<double> props_min_scale;
	// Rust's provider selection is carried with generation options so callers
	// can choose PMTiles, GeoParquet, or the automatic policy explicitly.
	OvertureSource overture_source = OvertureSource::Auto;
	int ground_level = 0;
	int spawn_x = 0, spawn_y = 0, spawn_z = 0;
	// Optional map marker in world coordinates; used to move the spawn when
	// extending an existing Java One World, matching Rust's GenerationOptions.
	std::optional<std::pair<int, int>> spawn_point;
	std::string projection_name;
	double projection_scale = 1.0;
	double min_lat = 0.0, max_lat = 0.0, min_lon = 0.0, max_lon = 0.0;
	// Shared asynchronous facade precompute, started by the host before world
	// preparation and joined by the building pass when its export is needed.
	std::shared_ptr<mapillary::FacadeJob> facades;
};
inline bool is_java(WorldFormat f)
{
	return f == WorldFormat::JavaAnvil;
}
inline bool is_bedrock(WorldFormat f)
{
	return f == WorldFormat::BedrockMcWorld;
}
inline bool is_luanti(WorldFormat f)
{
	return f == WorldFormat::LuantiWorld;
}
inline const char *format_name(WorldFormat f)
{
	switch (f) {
	case WorldFormat::JavaAnvil:
		return "java";
	case WorldFormat::BedrockMcWorld:
		return "bedrock";
	case WorldFormat::LuantiWorld:
		return "luanti";
	case WorldFormat::HytaleWorld:
		return "hytale";
	}
	return "unknown";
}
inline const char *format_extension(WorldFormat f)
{
	switch (f) {
	case WorldFormat::JavaAnvil:
		return "mca";
	case WorldFormat::BedrockMcWorld:
		return "mcworld";
	case WorldFormat::LuantiWorld:
		return "world";
	case WorldFormat::HytaleWorld:
		return "world";
	}
	return "";
}
inline std::filesystem::path generation_output_path(const GenerationOptions &o)
{
	if (!o.output_path.empty())
		return o.output_path;
	std::string base = o.level_name.empty() ? "Arnis World" : o.level_name;
	return std::filesystem::path(base + "." + format_extension(o.format));
}
inline bool valid_generation_options(const GenerationOptions &o, const Args &base_args)
{
	if (!valid_scale(o.projection_scale))
		return false;
	// Ground-level bounds depend on the adapted format and extended-height args;
	// validate the same effective configuration the generation pass will receive.
	Args adapted = base_args;
	adapted.ground_level = o.ground_level;
	adapted.scale = o.projection_scale;
	adapted.props = o.props;
	adapted.props_min_scale = o.props_min_scale;
	adapted.bedrock = is_bedrock(o.format);
	adapted.luanti = is_luanti(o.format);
	adapted.hytale = o.format == WorldFormat::HytaleWorld;
	if (!adapted.valid())
		return false;
#if !defined(USE_ARROW) || !USE_ARROW
	if (o.overture_source == OvertureSource::Parquet)
		return false;
#endif
	return true;
}
inline void apply_generation_options(WorldEditor &editor, const GenerationOptions &o)
{
	editor.set_generation_format(static_cast<int>(o.format));
	editor.set_output_path(o.output_path);
	editor.set_level_name(o.level_name);
	editor.set_spawn(o.spawn_x, o.spawn_y, o.spawn_z);
	editor.set_projection_info(o.projection_name, o.projection_scale);
	editor.set_geographic_bounds(o.min_lat, o.max_lat, o.min_lon, o.max_lon);
	editor.set_bake_lighting(o.bake_lighting);
	editor.set_place_schematics(true);
	editor.set_props(o.props_min_scale && o.projection_scale < *o.props_min_scale
							 ? structures::PropSet::none()
							 : o.props.value_or(o.use_3d ? structures::PropSet::all()
														 : structures::PropSet::none()));
	editor.set_start_with_map(o.map_item);
	editor.set_map_decals(is_java(o.format));
}

// Java region output streams to disk by default, matching Rust. Setting
// ARNIS_STREAM_TO_DISK=0 disables it. The legacy sizing arguments are retained
// for source compatibility; the decision no longer depends on area or free RAM.
bool should_stream_to_disk(std::size_t tile_count, bool fillground = false);
// Compatibility overload; available_mb is retained but does not affect policy.
bool should_stream_to_disk(
		std::size_t tile_count, std::uint64_t available_mb, bool fillground);
bool should_use_parallel_tiles(
		std::size_t tile_count, bool java_format, bool bedrock_format = false);
struct GenerationFeatureFlags
{
	bool map_item = false, map_preview = false, branding = false, map_decals = false;
};
GenerationFeatureFlags generation_features(
		bool java_format, bool luanti_format, bool map_item, bool map_preview);
struct GenerationTilePolicy
{
	bool parallel = false;
	bool stream_to_disk = false;
};
GenerationTilePolicy generation_tile_policy(std::size_t tile_count, bool java_format,
		bool fillground = false, bool bedrock_format = false);
struct GenerationProgress
{
	double processing = 19.5, world_start = 20.0, world_end = 70.0, ground_start = 70.0,
		   ground_end = 90.0, saving_start = 90.0, saving_end = 97.0,
		   finalizing_start = 97.0, finalizing_end = 100.0;
};

/// Water surface Y of every still OSM water body, resolved once per element.
struct StillWaterSurfaces
{
	std::unordered_map<std::pair<std::string, std::uint64_t>, int, PairHashStringUint>
			surfaces;

	int get(const std::string &kind, std::uint64_t id) const
	{
		auto it = surfaces.find({kind, id});
		return it != surfaces.end() ? it->second : -1000; // Below world
	}
	bool has(const std::string &kind, std::uint64_t id) const
	{
		return surfaces.find({kind, id}) != surfaces.end();
	}
};

namespace water_areas
{
/// Resolve fill surfaces before world generation so every consumer agrees.
StillWaterSurfaces prescan_still_surfaces(const std::vector<ProcessedElement> &elements,
		const Ground *ground, const XZBBox &xzbbox);
}
inline double generation_stage_progress(const GenerationProgress &p,
		double world_fraction, double ground_fraction, bool saving)
{
	if (saving)
		return p.saving_start +
			   (p.saving_end - p.saving_start) * std::clamp(world_fraction, 0.0, 1.0);
	if (ground_fraction > 0)
		return p.ground_start +
			   (p.ground_end - p.ground_start) * std::clamp(ground_fraction, 0.0, 1.0);
	return p.world_start +
		   (p.world_end - p.world_start) * std::clamp(world_fraction, 0.0, 1.0);
}
inline double generation_finalize_progress(const GenerationProgress &p, double fraction)
{
	return p.finalizing_start +
		   (p.finalizing_end - p.finalizing_start) * std::clamp(fraction, 0.0, 1.0);
}
struct GenerationRuntime
{
	GenerationOptions options;
	GenerationFeatureFlags features;
	GenerationTilePolicy tiles;
	GenerationProgress progress;
	bool initialized = false, completed = false, failed = false;
	std::string error;
	void initialize(std::size_t tile_count, bool fillground = false)
	{
		features = generation_features(is_java(options.format), is_luanti(options.format),
				options.map_item, options.map_preview);
		tiles = generation_tile_policy(tile_count, is_java(options.format), fillground,
				is_bedrock(options.format));
		progress = GenerationProgress{};
		initialized = true;
		completed = false;
		failed = false;
		error.clear();
	}
	void finish()
	{
		completed = true;
		failed = false;
	}
	void fail(std::string message)
	{
		failed = true;
		completed = false;
		error = std::move(message);
	}
	double world_progress(double fraction) const
	{
		return generation_stage_progress(progress, fraction, 0.0, false);
	}
	double ground_progress(double fraction) const
	{
		return generation_stage_progress(progress, 1.0, fraction, false);
	}
	double saving_progress(double fraction = 1.0) const
	{
		return generation_stage_progress(progress, fraction, 1.0, true);
	}
	double finalizing_progress(double fraction = 1.0) const
	{
		return generation_finalize_progress(progress, fraction);
	}
	bool usable() const { return initialized && !failed; }
	void reset()
	{
		initialized = false;
		completed = false;
		failed = false;
		error.clear();
	}
};
inline GenerationProgress generation_progress()
{
	return {};
}
void release_finished_fills(FloodFillCache &cache,
		const std::unordered_map<std::uint64_t, std::size_t> &last_use,
		const ProcessedElement &element, std::size_t index);
std::unordered_map<std::uint64_t, std::size_t> compute_last_fill_use(
		const std::vector<ProcessedElement> &elements);

// Matches Rust's GUI dispatch priority (landuse after non-landuse elements).
void sort_elements_by_priority(std::vector<ProcessedElement> &elements);
// Applies dispatch priority and then orders nested ground-fill polygons.
void prepare_elements_for_generation(std::vector<ProcessedElement> &elements);

// Start Rust's asynchronous Mapillary facade pipeline for geographic bounds
// supplied by an embedding host. Bounds are min-lat, max-lat, min-lon, max-lon.
std::shared_ptr<mapillary::FacadeJob> start_mapillary_facade_job(
		const Args &, const std::array<double, 4> &geographic_bounds);

// fm: Optional immutable bridge profile cache shared by streamed chunks.
namespace bridges
{
struct BridgeContext;
}
// ===

bool generate_world(WorldEditor &editor, const std::vector<ProcessedElement> &elements,
		const Args &args, FloodFillCache &flood_fill_cache,
		BuildingFootprintBitmap const &building_footprints,
		bool elements_prepared = false,
		const PreparedBuildingData *prepared_buildings = nullptr,
		mapillary::FacadeJob *facade_job = nullptr,
		std::optional<std::pair<int, int>> spawn_point = std::nullopt,
		const bridges::BridgeContext *shared_bridges = nullptr,
		const overture::OvertureHints *overture_hints = nullptr);
// Options-aware entry point matching Rust's generate_world_with_options for
// library callers that already own the backend editor instance.
bool generate_world_with_options(WorldEditor &editor,
		const std::vector<ProcessedElement> &elements, Args args,
		FloodFillCache &flood_fill_cache,
		BuildingFootprintBitmap const &building_footprints,
		const GenerationOptions &options, bool elements_prepared = false);
}
