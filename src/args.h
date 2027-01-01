#pragma once

#include <chrono>
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <iomanip>
#include <limits>
#include <optional>
#include <sstream>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "celestial.h"
#include "projection/web_mercator.h"
#include "one_world.h"
#include "world_utils.h"
#include "element_processing/field_texture.h"
#include "trees/tree_library.h"
#include "trees/size_weights.h"
#include "trees/pack_dir.h"
#include "structures/prop_set.h"
#include "caves_biomes.h"
#include "climate.h"
#include "fm_ll_shapes.h"
#include "survey/survey.h"

namespace arnis
{

enum class GenerationMode
{
	GeoTerrain,
	GeoOnly,
	TerrainOnly,
	Blueprint
};
enum class GameMode
{
	Survival,
	Creative,
	Spectator
};
enum class WorldType
{
	Void,
	Flat
};
// Natural spawning mode written to Java level.dat. Monsters require a
// non-Peaceful difficulty; when enabled, mob griefing stays disabled so they
// cannot damage the generated city.
enum class MobSpawning
{
	Off,
	Animals,
	All
};
constexpr bool mob_spawning_enabled(MobSpawning mobs)
{
	return mobs != MobSpawning::Off;
}
constexpr bool mob_spawning_monsters(MobSpawning mobs)
{
	return mobs == MobSpawning::All;
}
constexpr std::int8_t java_difficulty(MobSpawning mobs)
{
	return mob_spawning_monsters(mobs) ? 2 : 0;
}
constexpr std::int32_t bedrock_difficulty(MobSpawning mobs)
{
	return mobs == MobSpawning::Animals ? 0 : 2;
}
constexpr int java_game_type(GameMode mode)
{
	return mode == GameMode::Survival ? 0 : (mode == GameMode::Creative ? 1 : 3);
}
constexpr int bedrock_game_type(GameMode mode)
{
	return mode == GameMode::Survival ? 0 : (mode == GameMode::Creative ? 1 : 6);
}
inline GameMode game_mode_from_string(const std::string &value)
{
	if (value == "survival")
		return GameMode::Survival;
	if (value == "spectator")
		return GameMode::Spectator;
	return GameMode::Creative;
}
enum class SignageLevel
{
	None,
	Basic,
	Full
};
enum class FacadeMode
{
	Photos,
	Blocks
};
constexpr bool facade_mode_places_displays(FacadeMode mode)
{
	return mode == FacadeMode::Photos;
}
enum class FacadeDetail
{
	Standard,
	High
};
enum class RoadDetail
{
	Max,
	Clean,
	Compact
};
enum class WaterDetail
{
	Default,
	Scaled
};
enum class RiverBed
{
	Off,
	V1
};
// Rust's seasonal Christmas generation switch. Auto is resolved once at the
// generation boundary from the current UTC date, so every piece uses one mode.
enum class ChristmasMode
{
	Auto,
	On,
	Off
};
enum class CaveStyle
{
	Vanilla,
	MoreVanilla,
	AllMix,
	MoreMix
};
enum class CaveOres
{
	Normal,
	More
};
enum class OvertureSource
{
	Auto,
	Tiles,
	Parquet
};
inline constexpr std::uint32_t ATLAS_SIDE_STANDARD = 8192;
inline constexpr std::uint32_t ATLAS_SIDE_HIGH = 16384;
inline constexpr std::uint32_t facade_atlas_side(FacadeDetail detail)
{
	return detail == FacadeDetail::High ? ATLAS_SIDE_HIGH : ATLAS_SIDE_STANDARD;
}

inline constexpr double OBJECT_SKIP_SCALE = 0.3;
inline constexpr double MIN_SCALE = 0.05;
inline constexpr double MAX_SCALE = 4.0;
inline constexpr double MIN_HEIGHT_MULTIPLIER = 0.1;
inline constexpr double MAX_HEIGHT_MULTIPLIER = 10.0;
inline constexpr double LASER_MIN_SCALE = 0.75;
inline constexpr std::int64_t DEFAULT_WORLD_TIME = 6000;
inline constexpr std::int64_t MIDNIGHT_TICKS = 18000;
inline constexpr int DISASTER_GROUND_LEVEL = -40;

inline bool valid_scale(double scale)
{
	return std::isfinite(scale) && scale >= MIN_SCALE && scale <= MAX_SCALE;
}

inline bool validate_scale(double scale)
{
	return valid_scale(scale);
}

// C++ counterpart of args.rs::validate_height_multiplier. Keep this available
// to library callers that validate options before starting a generation pass.
inline std::optional<std::string> validate_height_multiplier(double multiplier)
{
	if (!std::isfinite(multiplier) || multiplier < MIN_HEIGHT_MULTIPLIER ||
			multiplier > MAX_HEIGHT_MULTIPLIER)
		return "Terrain height multiplier must be between " +
			   std::to_string(MIN_HEIGHT_MULTIPLIER) + " and " +
			   std::to_string(MAX_HEIGHT_MULTIPLIER) + " (got " +
			   std::to_string(multiplier) + ").";
	return std::nullopt;
}

constexpr bool generation_mode_terrain(GenerationMode mode)
{
	return mode != GenerationMode::GeoOnly;
}
constexpr bool generation_mode_skips_objects(GenerationMode mode)
{
	return mode == GenerationMode::TerrainOnly;
}
constexpr bool generation_mode_natural_land_cover(GenerationMode mode)
{
	return mode == GenerationMode::TerrainOnly || mode == GenerationMode::Blueprint;
}
inline GenerationMode generation_mode_from_string(const std::string &value)
{
	if (value == "geo-only")
		return GenerationMode::GeoOnly;
	if (value == "terrain-only")
		return GenerationMode::TerrainOnly;
	if (value == "blueprint")
		return GenerationMode::Blueprint;
	return GenerationMode::GeoTerrain;
}
inline const char *generation_mode_name(GenerationMode mode)
{
	switch (mode) {
	case GenerationMode::GeoOnly:
		return "geo-only";
	case GenerationMode::TerrainOnly:
		return "terrain-only";
	case GenerationMode::Blueprint:
		return "blueprint";
	case GenerationMode::GeoTerrain:
		return "geo-terrain";
	}
	return "geo-terrain";
}
constexpr bool signage_enabled(SignageLevel level)
{
	return level != SignageLevel::None;
}
constexpr bool signage_full(SignageLevel level)
{
	return level == SignageLevel::Full;
}
inline FacadeDetail facade_detail_from_string(const std::string &value)
{
	return value == "high" ? FacadeDetail::High : FacadeDetail::Standard;
}
inline FacadeMode facade_mode_from_string(const std::string &value)
{
	auto normalized = value;
	const auto first = normalized.find_first_not_of(" \t\n\r\f\v");
	if (first == std::string::npos)
		return FacadeMode::Photos;
	const auto last = normalized.find_last_not_of(" \t\n\r\f\v");
	normalized = normalized.substr(first, last - first + 1);
	std::transform(normalized.begin(), normalized.end(), normalized.begin(),
			[](unsigned char c) {
				return static_cast<char>(c >= 'A' && c <= 'Z' ? c + ('a' - 'A') : c);
			});
	return normalized == "blocks" ? FacadeMode::Blocks : FacadeMode::Photos;
}
inline OvertureSource overture_source_from_string(const std::string &value)
{
	if (value == "tiles")
		return OvertureSource::Tiles;
	if (value == "parquet")
		return OvertureSource::Parquet;
	return OvertureSource::Auto;
}
inline const char *overture_source_name(OvertureSource source)
{
	switch (source) {
	case OvertureSource::Tiles:
		return "tiles";
	case OvertureSource::Parquet:
		return "parquet";
	case OvertureSource::Auto:
		return "auto";
	}
	return "auto";
}
inline SignageLevel signage_level_from_string(const std::string &value)
{
	return value == "none"	 ? SignageLevel::None
		   : value == "full" ? SignageLevel::Full
							 : SignageLevel::Basic;
}

struct Args
{
	// Matches Rust's optional --seed, with zero preserving the historical
	// deterministic streams. Freeminer exposes this as arnis.seed.
	std::optional<std::uint64_t> seed;
	struct ScatterOptions
	{
		bool rocks{true};
		double rock_density{0.02};
		bool bushes{true};
		double bush_density{0.05};
	};
	ScatterOptions scatter;
	// Optional Rust-compatible geographic polygon selection. Library callers can
	// set `shapes` directly or provide --polygon/GeoJSON values and resolve them.
	std::vector<std::string> polygon;
	std::optional<std::string> polygon_file;
	std::optional<LLShapes> shapes;
	std::optional<geographic::LLBBox> bbox;
	bool resolve_shapes(std::string *error = nullptr);
	// Bounding box of the area (min_lat,min_lng,max_lat,max_lng) (required)
	//LLBBox bbox{};

	// Local OSM input: .osm/.xml, Overpass JSON, or .osm.pbf (optional)
	std::optional<std::string> file{std::nullopt};

	// JSON file to save OSM data to (optional)
	std::optional<std::string> save_json_file{std::nullopt};

	// Output directory for the generated world (required for Java, optional for Bedrock).
	// Use --output-dir (or the deprecated --path alias) to specify where the world is created.
	std::optional<std::string> path{std::nullopt};
	// Optional custom world folder name (--world-name in the Rust CLI).
	std::optional<std::string> world_name{std::nullopt};

	// Generate a Bedrock Edition world (.mcworld) instead of Java Edition
	bool bedrock{false};
	// Select the Luanti-compatible output path when embedding Arnis as a library.
	bool luanti{false};
	// Hytale is a sandbox output: no Minecraft packs/entities or auto-fitted height.
	// Set by the native output adapter when WorldFormat::HytaleWorld is selected.
	bool hytale{false};
	bool sandbox() const { return luanti || hytale; }
	bool java() const { return !bedrock && !sandbox(); }
	// Keep terrain under the vanilla ceiling instead of automatically extending it.
	bool vanilla_height{false};

	// Downloader method (requests/curl/wget) (optional)
	std::string downloader{std::string("requests")};
	// Global limit for concurrent provider requests; absent keeps the Rust default.
	std::optional<std::uint64_t> max_downloads;
	// Resource hints for the native tile pipeline. A zero RAM budget means
	// detect available system memory, matching Rust's --ram-budget-mb behavior.
	std::optional<std::uint32_t> threads;
	std::optional<std::uint64_t> ram_budget_mb;
	// Refuse provider network requests after cache misses and report them rather
	// than silently generating with incomplete remote inputs.
	bool offline{false};
	// Fetch/cache required inputs without writing a generated world. Front ends
	// may direct the run to a scratch backend; the generator records uncached
	// sources so they can report an incomplete prewarm.
	bool prewarm{false};
	// Ordered replacement Overpass endpoints. Empty preserves the bundled
	// Arnis endpoint; requests try the configured endpoints in order.
	std::vector<std::string> overpass_url;
	// OSM tile archive source. Rust tries this before Overpass unless disabled.
	std::string osm_tiles_url{"https://tiles.arnisproject.com/v1"};
	bool no_tile_archive{false};
	// Optional local/geofabrik PBF source, kept separate from --file to mirror
	// Rust's explicit source selection. Freeminer callers can set these directly.
	std::optional<std::string> osm_pbf;
	std::optional<std::string> osm_pbf_url;

	// World scale to use, in blocks per meter (1.0 = real size)
	double scale{1.0};
	// Vertical-only relief multiplier; horizontal geometry keeps using `scale`.
	double height_multiplier{1.0};
	// Optional fixed origin for a persistent One World frame (latitude, longitude).
	std::optional<std::pair<double, double>> origin;
	// Moon and Mars use the same geographic projection but a body-specific
	// terrain scale/palette. Latitude is supplied by library callers for Mars'
	// polar caps when no geographic bbox is retained in Args.
	CelestialBody body{CelestialBody::Earth};
	projection::ProjectionKind projection{projection::ProjectionKind::Local};
	double celestial_latitude_degrees{0.0};
	// Requested persistent One World mode. Kept separate from the prepared run
	// context so validation and height fitting match Rust before prepare().
	bool one_world{false};
	// Fixed world frame inherited when this run extends a One World manifest.
	std::optional<one_world::RunContext> one_world_run;
	bool one_world_enabled() const { return one_world || one_world_run.has_value(); }
	// Existing Java dimension bounds supplied by library/UI callers. When absent,
	// generation discovers them from the destination world's tall datapack.
	std::optional<std::pair<std::int32_t, std::int32_t>> tall_range;
	// Explicit Java dimension endpoints; omitted endpoints retain the bundled
	// tall datapack's respective limit.
	std::optional<std::int32_t> min_y;
	std::optional<std::int32_t> max_y;
	field_texture::FieldPreset fields{field_texture::FieldPreset::Patchwork};
	climate::ClimateMode climate_mode{climate::ClimateMode::Origin};
	RoadDetail road_detail{RoadDetail::Max};
	WaterDetail water_detail{WaterDetail::Default};
	// Raise mapped water sources and flood connected low ground by this many metres.
	double flood_level{0.0};
	RiverBed river_bed{RiverBed::Off};
	ChristmasMode christmas{ChristmasMode::Auto};

	// Ground level to use in the Minecraft world
	int ground_level{-62};

	// Generation mode mirrors Rust. `terrain` remains as a compatibility cache for
	// the existing C++ processors and defaults to the Rust geo-terrain behaviour.
	GenerationMode mode{GenerationMode::GeoTerrain};
	bool terrain{true};
	bool legacy_terrain{false};
	// Match Rust's optional coherent multi-block paving/asphalt palettes.
	bool surface_patches{false};
	// Lower eligible at-grade town streets by one block beside their sidewalks.
	// Rust defaults this on; One World runs deliberately disable it at dispatch.
	bool lowered_streets{true};
	// Optional final-world transformations introduced by Rust: environmental
	// winter dressing and post-apocalyptic ruins/overgrowth.
	bool winter{false};
	bool post_apocalyptic{false};
	// Largest schematic tree tier permitted by the Rust tree-pack selector.
	trees::TreeSize max_tree_size{trees::TreeSize::Giant};
	// Optional Rust-compatible weighting of the five schematic size tiers.
	std::optional<trees::SizeWeights> tree_size_weights;
	// Optional user schematic packs, merged into bundled regional communities.
	std::optional<std::filesystem::path> tree_pack_dir;
	trees::TreePackMode tree_pack_mode{trees::TreePackMode::Add};
	// "auto" selects by ecoregion and location; any other value forces a realm.
	std::optional<std::string> tree_realm;
	bool terrain_enabled() const { return mode != GenerationMode::GeoOnly; }
	structures::PropSet resolved_props() const
	{
		// A blueprint must leave its source outline intact, and modes that skip
		// objects cannot place prop schematics even when explicitly requested.
		if (mode == GenerationMode::Blueprint || skip_objects() ||
				(props_min_scale && scale < *props_min_scale))
			return structures::PropSet::none();
		return props.value_or(
				use_3d ? structures::PropSet::all() : structures::PropSet::none());
	}
	bool skip_objects() const
	{
		return mode == GenerationMode::TerrainOnly || scale < OBJECT_SKIP_SCALE;
	}
	bool skip_objects_due_to_scale() const
	{
		return mode != GenerationMode::TerrainOnly && scale < OBJECT_SKIP_SCALE;
	}
	bool skip_osm() const { return scale < OBJECT_SKIP_SCALE || !is_earth(body); }
	void apply_body_defaults()
	{
		// Rust applies mode-derived options before returning for Earth too; keep
		// direct library callers consistent with CLI and generator entry points.
		apply_mode_defaults();
		if (is_earth(body))
			return;
		// There are no rivers or seas to raise on the Moon or Mars.
		flood_level = 0.0;
		winter = false;
		post_apocalyptic = false;
		christmas = ChristmasMode::Off;
		scale = celestial_world_scale(body);
		mode = GenerationMode::TerrainOnly;
		world_type = WorldType::Void;
		overture = false;
		canopy_height = false;
		use_3d = false;
		interior = false;
		legacy_trees = false;
		aws_only_elevation = false;
		// Cave carving and its themed decorations are Earth-only; do not carry
		// an explicit library setting onto Moon or Mars generation.
		caves = false;
		building_facades = false;
		mapillary_facades = false;
		disable_height_limit = false;
		vanilla_height = true;
		// Explicit bounds must not reactivate the height pack after these defaults.
		min_y.reset();
		max_y.reset();
		// Preserve an explicitly selected time; otherwise airless worlds use
		// Minecraft midnight (Rust's MIDNIGHT_TICKS).
		if (world_time == DEFAULT_WORLD_TIME)
			world_time = MIDNIGHT_TICKS;
		// Roads and their signal/car extras are Earth-only. Match Rust's body
		// defaults even when a library caller enabled these before adapting the
		// requested celestial body.
		traffic_lights = false;
		discoveries = false;
		moving_cars = false;
		moving_vehicles = false;
		police_chase = false;
		pedestrians = false;
		rides = false;
		mob_spawning = MobSpawning::Off;
		// Body defaults replace the requested generation mode, so refresh the
		// compatibility cache after that normalization as well.
		apply_mode_defaults();
	}
	// Keep the legacy boolean cache synchronized with the Rust generation mode.
	// Library callers may still inspect `terrain` while the generator uses the
	// richer mode enum directly.
	void apply_mode_defaults()
	{
		terrain = generation_mode_terrain(mode);
		if (mode == GenerationMode::Blueprint) {
			use_3d = false;
			interior = false;
			building_facades = false;
			mapillary_facades = false;
			signage = SignageLevel::None;
			// Blueprint mode omits signal nodes; keep vehicles from stopping at
			// traffic lights that will not be generated.
			traffic_lights = false;
		}
	}
	void apply_feature_needs()
	{
		// Overture only contributes building footprints, and Mapillary only
		// supplies building facades. Match Rust's normalized options so callers
		// using Args outside generate_world do not fetch data for disabled buildings.
		overture = overture && buildings;
		if (!buildings)
			mapillary_facades = false;
		if (caves || disasters)
			fillground = true;
		if (disasters)
			ground_level = std::max(ground_level, DISASTER_GROUND_LEVEL);
		// These features bring their own mobs and difficulty; never enable
		// ambient spawning alongside their scripted encounters.
		if (disasters || zombie_outbreak)
			mob_spawning = MobSpawning::Off;
	}
	void apply_y_bounds()
	{
		if (!min_y && !max_y)
			return;
		disable_height_limit = true;
		tall_range = std::pair<std::int32_t, std::int32_t>{
				min_y.value_or(world_utils::TALL_DATAPACK_FULL_RANGE.first),
				max_y.value_or(world_utils::TALL_DATAPACK_FULL_RANGE.second)};
	}
	bool mapillary_facades_wanted() const
	{
		return mapillary_facades_on() || mapillary_facades_dir.has_value();
	}
	bool mapillary_facades_on() const
	{
		return !building_facades && mapillary_facades.value_or(true) &&
			   mapillary_api_token().has_value();
	}
	std::optional<std::string> mapillary_api_token() const
	{
		const auto nonblank = [](const std::string &value) -> std::optional<std::string> {
			const auto first = value.find_first_not_of(" \t\n\r\f\v");
			if (first == std::string::npos)
				return std::nullopt;
			const auto last = value.find_last_not_of(" \t\n\r\f\v");
			return value.substr(first, last - first + 1);
		};
		if (mapillary_token)
			return nonblank(*mapillary_token);
		if (const char *env = std::getenv("MAPILLARY_TOKEN"); env)
			return nonblank(env);
		return std::nullopt;
	}
	bool mapillary_pipeline_on() const
	{
		return mapillary_facades_on() && !mapillary_facades_dir.has_value();
	}

	// Rust's CLI leaves interior generation off unless explicitly requested.
	bool interior{false};
	// Optional JSON-backed interior chest table, equivalent to Rust --loot-table.
	std::optional<std::filesystem::path> loot_table;
	// Retained for parity with Rust argument validation; exporters may consume
	// these options when they support facade panels.
	// Rust's --no-buildings counterpart. Terrain and transport remain enabled,
	// while buildings, building parts, doors and entrances are omitted.
	bool buildings{true};
	bool building_facades{false};
	std::optional<bool> mapillary_facades{std::nullopt};
	bool mapillary_probe{false};
	std::optional<std::string> mapillary_token{std::nullopt};
	// Probe output directory, matching Rust's --mapillary-debug-dir.
	std::optional<std::string> mapillary_debug_dir{std::nullopt};
	std::optional<std::string> mapillary_facades_dir{std::nullopt};
	std::optional<std::string> mapillary_facade_debug_dir{std::nullopt};
	std::string mapillary_facade_debug_walls;
	FacadeMode mapillary_facade_mode{FacadeMode::Photos};
	FacadeDetail facade_detail{FacadeDetail::Standard};
	std::uint32_t facade_px{16};
	std::optional<std::string> building_facades_dir{std::nullopt};
	// Optional Rust-compatible JSON side file with surveyed building facts.
	std::optional<std::filesystem::path> building_values;

	// Enable roof generation (optional)
	bool roof{true};

	bool legacy_trees{false};
	bool canopy_height{true};
	// Optional regional airborne-laser features. The C++ library can receive a
	// SurveyData grid through Ground; these options mirror Rust's request policy.
	bool lidar{false};
	bool garden_detail{true};
	bool measured_trees{true};
	bool measured_heights{true};
	bool measured_roofs{true};
	std::uint32_t lidar_max_mb{1000};
	std::optional<survey::Features> lidar_features() const
	{
		const bool buildings_enabled =
				buildings && !skip_objects() && mode != GenerationMode::Blueprint;
		const survey::Features features{garden_detail && !skip_objects(), measured_trees,
				measured_heights && buildings_enabled,
				measured_roofs && buildings_enabled};
		return lidar &&
							   (features.garden || features.trees || features.heights ||
									   features.roofs) &&
							   !lidar_off_reason()
					   ? std::optional<survey::Features>(features)
					   : std::nullopt;
	}
	std::optional<std::string> lidar_off_reason() const
	{
		if (!lidar)
			return std::nullopt;
		if (!is_earth(body))
			return "it is the Earth's only";
		if (one_world_enabled())
			return "One World does not use it";
		if (scale < LASER_MIN_SCALE) {
			std::ostringstream message;
			message << "it needs a scale of " << LASER_MIN_SCALE
					<< " or more, and this run's is " << std::fixed
					<< std::setprecision(2) << scale;
			return message.str();
		}
		return std::nullopt;
	}
	bool overture{true};
	bool use_3d{true};
	std::optional<structures::PropSet> props;
	std::optional<double> props_min_scale;
	bool disable_height_limit{false};
	bool aws_only_elevation{false};
	bool bake_lighting{false};
	bool map_preview{false};
	bool map_item{true};
	bool benchmark{false};
	// Restrict Java players to the generated rectangle with Minecraft's saved
	// world border; One World keeps this around its complete manifest extent.
	bool world_border{false};
	bool voxy_lod{false};
	bool dh_lod{false};
	bool debug{false};
	std::optional<double> spawn_lat{std::nullopt};
	std::optional<double> spawn_lng{std::nullopt};
	double rotation{0.0};
	OvertureSource overture_source{OvertureSource::Auto};
	GameMode gamemode{GameMode::Creative};
	MobSpawning mob_spawning{MobSpawning::Off};
	int64_t world_time{6000};
	WorldType world_type{WorldType::Void};
	SignageLevel signage{SignageLevel::Basic};
	// Measure one map-wide turn from the complete OSM area before rotation.
	// Chunked hosts must settle this once per job, not once per chunk.
	bool align_to_streets{false};
	// Set when an archive vote has already chosen the rotation before local data is read.
	// Prevents the parsed extract from replacing the selection-wide decision.
	bool turn_measured{false};
	// Java backend extras mirrored from Rust. Entity generation is opt-in.
	bool traffic_lights{false};
	// Optional Java data-pack extras. The library API carries the same requested
	// configuration as Rust; a backend may consume these when writing a world.
	bool body_gravity{false};
	bool discoveries{false};
	bool pause_menu{false};
	bool zombie_outbreak{false};
	// Rust's current option name covers both road vehicles and rail services.
	// Keep moving_cars as a source-compatible alias for existing C++ callers.
	bool moving_vehicles{false};
	bool moving_cars{false};
	bool moving_vehicles_enabled() const { return moving_vehicles || moving_cars; }
	// Bedrock's native vehicle add-on can run the optional police chase.
	bool police_chase{false};
	// Java-only autonomous footway pedestrians; they share the moving-vehicle
	// data pack and are disabled for airless bodies by body defaults.
	bool pedestrians{false};
	// Java item-display animations for cable cars, lifts and fairground rides.
	bool rides{false};

	// Enable filling ground (optional)
	bool fillground{false};
	// Minecraft-style cave generation options.  The CLI adapter may populate these;
	// the generator keeps them optional so existing library callers remain stable.
	bool caves{false};
	bool disasters{false};
	std::optional<CaveStyle> cave_style;
	std::optional<CaveOres> cave_ores;
	std::optional<std::uint64_t> cave_seed;
	std::optional<std::int32_t> cave_datum_y;
	std::optional<std::string> cave_biomes{std::nullopt};
	std::optional<std::string> cave_asset_pack{std::nullopt};
	// Rust's diagnostic cave-zone preview controls. The renderer itself is
	// exposed as a library API; callers provide the already-projected block bbox.
	std::optional<std::filesystem::path> cave_zone_map{std::nullopt};
	std::optional<std::uint32_t> cave_zone_map_step{std::nullopt};

	// Enable city boundary ground generation (optional)
	// When enabled, detects building clusters and places stone ground in urban areas.
	// Isolated buildings in rural areas will keep grass around them.
	bool city_boundaries{true};

	// Set floodfill timeout (seconds) (optional)
	std::optional<std::chrono::milliseconds> timeout{std::nullopt};
	std::chrono::milliseconds timeout_ref() const
	{
		return timeout.value_or(std::chrono::milliseconds(3000));
	}
	// Rust's validate_args equivalent for library callers.  Keep validation
	// side-effect free so CLI adapters can turn the boolean into their own
	// diagnostic/error type.
	std::optional<std::string> validation_error() const
	{
		if (!std::isfinite(flood_level) || flood_level < 0.0 || flood_level > 100.0)
			return "Flood level must be between 0 and 100 metres.";
		if (min_y || max_y) {
			constexpr std::int32_t vanilla_min_y = -64;
			constexpr std::int32_t vanilla_max_y = 319;
			if (!disable_height_limit || !java())
				return "--min-y/--max-y set the range of the extended build height: Java worlds only.";
			if (one_world_enabled())
				return "--min-y/--max-y do not combine with --one-world: the world fixes its own build height.";
			const auto [pack_min, pack_max] = world_utils::TALL_DATAPACK_FULL_RANGE;
			if (min_y &&
					(*min_y % 16 != 0 || *min_y < pack_min || *min_y > vanilla_min_y))
				return "--min-y must be a multiple of 16 from " +
					   std::to_string(pack_min) + " to " + std::to_string(vanilla_min_y) +
					   " (got " + std::to_string(*min_y) + ").";
			const auto section_end = [](std::int32_t y) {
				return ((y % 16) + 16) % 16 == 15;
			};
			if (max_y &&
					(!section_end(*max_y) || *max_y < vanilla_max_y || *max_y > pack_max))
				return "--max-y must end a section (16n - 1) from " +
					   std::to_string(vanilla_max_y) + " to " + std::to_string(pack_max) +
					   " (got " + std::to_string(*max_y) + ").";
		}
		if (shapes && one_world_enabled())
			return "--polygon makes a world of its own and cannot be combined with --one-world";
		if ((polygon_file || !polygon.empty()) && !shapes)
			return "polygon inputs must be resolved before generation";
		// Planetary scales intentionally sit below the Earth object scale
		// minimum; Rust validates scale only for geographic Earth worlds.
		if (is_earth(body) && !valid_scale(scale))
			return "invalid scale, height multiplier, or timeout";
		if (const auto error = validate_height_multiplier(height_multiplier))
			return error;
		if (threads && *threads == 0)
			return "thread count must be at least 1";
		if (!std::isfinite(scatter.rock_density) || scatter.rock_density < 0.0 ||
				scatter.rock_density > 1.0)
			return "Rock density must be between 0 and 1.";
		if (!std::isfinite(scatter.bush_density) || scatter.bush_density < 0.0 ||
				scatter.bush_density > 1.0)
			return "Bush density must be between 0 and 1.";
		if (props_min_scale &&
				(!std::isfinite(*props_min_scale) || *props_min_scale < 0.0))
			return "props minimum scale must be a finite value of 0 or more";
		if (tree_pack_dir) {
			std::error_code error;
			if (!std::filesystem::is_directory(*tree_pack_dir, error) || error)
				return "--tree-pack-dir: " + tree_pack_dir->string() +
					   " is not a directory.";
		}
		if (timeout_ref().count() < 0)
			return "timeout must not be negative";
		if (loot_table && !interior)
			return "--loot-table requires interior generation";
		if (world_time < 0 || world_time >= 24000)
			return "world time must be between 0 and 23999";
		if (vanilla_height && disable_height_limit)
			return "--vanilla-height conflicts with --disable-height-limit";
		if (world_border && !java())
			return "--world-border applies to Java worlds only.";
		if (static_cast<int>(bedrock) + static_cast<int>(luanti) +
						static_cast<int>(hytale) >
				1)
			return "Pick one of --bedrock, --luanti and --hytale.";
		if (police_chase && !moving_vehicles_enabled())
			return "--police-chase needs --moving-vehicles, whose cars it chases you in.";
		if (police_chase && !bedrock)
			return "--police-chase is currently available only for Bedrock worlds.";
		if (police_chase && one_world_enabled())
			return "--police-chase is not available with --one-world yet.";
		const std::pair<bool, const char *> java_pack_extras[]{
				{pause_menu, "--pause-menu"},
				{discoveries, "--discoveries"},
				{traffic_lights, "--traffic-lights"},
				{zombie_outbreak, "--zombie-outbreak"},
				{disasters, "--disasters"},
				{body_gravity, "--body-gravity"},
				{moving_vehicles_enabled(), "--moving-vehicles"},
				{pedestrians, "--pedestrians"},
				{rides, "--rides"},
		};
		if (!java()) {
			for (const auto &[enabled, flag] : java_pack_extras) {
				// Bedrock moving vehicles are generated as an add-on, not a Java
				// data pack. Luanti has no equivalent backend support.
				if (enabled &&
						!(bedrock && std::string_view(flag) == "--moving-vehicles"))
					return std::string(flag) +
						   " runs from a Java Edition data pack and is not available for Bedrock, Luanti or Hytale worlds.";
			}
		}
		if (one_world_enabled()) {
			for (const auto &[enabled, flag] : java_pack_extras)
				if (enabled)
					return std::string(flag) + " is not available with --one-world yet.";
		}
		if (body_gravity && is_earth(body))
			return "--body-gravity only applies to --body moon or --body mars.";
		if (spawn_lat.has_value() != spawn_lng.has_value())
			return "Both --spawn-lat and --spawn-lng must be provided together.";
		if (spawn_lat && spawn_lng &&
				(!std::isfinite(*spawn_lat) || !std::isfinite(*spawn_lng) ||
						*spawn_lat < -90.0 || *spawn_lat > 90.0 || *spawn_lng < -180.0 ||
						*spawn_lng > 180.0))
			return "Invalid spawn coordinates: latitude/longitude out of range";
		if (spawn_lat && spawn_lng) {
			const geographic::LLPoint spawn(*spawn_lat, *spawn_lng);
			// Match Rust validate_args: a spawn inside the area rectangle may
			// still lie in a gap or a polygon hole.
			if (bbox && !bbox->contains(spawn))
				return "Spawn point (--spawn-lat, --spawn-lng) must be within the bounding box.";
			if (shapes && !shapes->contains(spawn))
				return "Spawn point (--spawn-lat, --spawn-lng) must be inside the --polygon shapes.";
		}
		if (!std::isfinite(rotation) || rotation < -90.0 || rotation > 90.0)
			return "Rotation angle must be between -90 and 90 degrees.";
		if (climate_mode == climate::ClimateMode::PerPosition &&
				std::abs(rotation) > std::numeric_limits<double>::epsilon())
			return "per-position climate does not support rotation";
		if (align_to_streets &&
				std::abs(rotation) > std::numeric_limits<double>::epsilon())
			return "--align-to-streets measures the turn itself; drop --rotation.";
		if (align_to_streets && climate_mode == climate::ClimateMode::PerPosition)
			return "--climate-mode per-position does not support --align-to-streets.";
		const int floor = (disable_height_limit && !bedrock && !luanti
										  ? (tall_range ? tall_range->first : -2032)
										  : -64) +
						  2;
		const int top = hytale							  ? 255
						: !disable_height_limit || luanti ? 319
						: bedrock						  ? 511
						: tall_range					  ? tall_range->second
														  : 2031;
		const int ceiling = top - 15;
		if (ground_level < floor || ground_level > ceiling)
			return "--ground-level must be between " + std::to_string(floor) + " and " +
				   std::to_string(ceiling) + " for this world format (got " +
				   std::to_string(ground_level) + ").";
		if (legacy_terrain && mode == GenerationMode::GeoOnly)
			return "legacy terrain cannot be combined with geo-only mode";
		if (map_preview && sandbox())
			return "--map-preview is not supported for Luanti or Hytale worlds.";
		if (mob_spawning_enabled(mob_spawning) && sandbox())
			return "--mob-spawning is not available for Luanti or Hytale worlds.";
		if (hytale && disable_height_limit)
			return "--disable-height-limit is not available for Hytale worlds.";
		if (one_world_enabled() &&
				(!java() || !is_earth(body) ||
						std::abs(rotation) > std::numeric_limits<double>::epsilon() ||
						mapillary_probe))
			return "One World mode conflicts with the selected format, body, rotation, or Mapillary probe";
		if (one_world_enabled() && align_to_streets)
			return "--one-world keeps the world aligned to real-world coordinates; drop --align-to-streets.";
		if (!one_world_enabled() && world_name)
			return "--world-name only applies to --one-world.";
		if (!one_world_enabled() && origin)
			return "--origin only applies to --one-world.";
		if (origin && (!std::isfinite(origin->first) || std::abs(origin->first) > 85.0 ||
							  !std::isfinite(origin->second) ||
							  std::abs(origin->second) > 180.0))
			return "Invalid --origin: latitude must be within 85 degrees and longitude within 180 degrees.";
		// Rust accepts standalone Web Mercator and warns that scale varies with
		// latitude; the library validator must not turn that warning into a rejection.
		if ((mapillary_facades == std::optional<bool>(true) || mapillary_probe) &&
				!mapillary_api_token().has_value())
			return "Mapillary facade/probe mode requires an API token";
		if (mapillary_debug_dir && !mapillary_probe)
			return "Mapillary debug output requires probe mode";
		if (facade_px != 4 && facade_px != 8 && facade_px != 16 && facade_px != 32)
			return "facade pixel size must be 4, 8, 16, or 32";
		if (mapillary_facade_debug_walls.size() > 4096)
			return "Mapillary facade debug wall list exceeds 4096 characters";
		if (mapillary_facades_wanted() && !java() &&
				facade_mode_places_displays(mapillary_facade_mode))
			return "Mapillary photo facades are incompatible with Bedrock/Luanti/Hytale output";
		if (building_facades && !java())
			return "building facades are incompatible with Bedrock/Luanti/Hytale output";
		if (building_facades_dir) {
			std::error_code ec;
			if (!std::filesystem::is_directory(*building_facades_dir, ec))
				return "building facade directory does not exist or is not a directory";
		}
		const bool cave_preview = cave_zone_map.has_value();
		if ((cave_style || cave_seed) && !caves && !cave_preview)
			return "--cave-style and --cave-seed only apply to --caves or --cave-zone-map.";
		if (cave_ores && !caves)
			return "--cave-ores only applies to --caves.";
		if (cave_datum_y && !caves)
			return "--cave-datum-y only applies to --caves.";
		if (cave_datum_y && (*cave_datum_y % 16 != 0 || *cave_datum_y < -2032 ||
									*cave_datum_y > 2016))
			return "--cave-datum-y must be a multiple of 16 from -2032 to 2016.";
		if (cave_datum_y) {
			// Rust validates the datum against the dimension this run will use,
			// including a Java range that may be extended automatically. Do not
			// accept a datum that is in the tall-pack range but outside a vanilla,
			// Bedrock, Luanti, or Hytale world's actual vertical bounds.
			const bool auto_height = !vanilla_height && !disable_height_limit &&
									 !sandbox() && is_earth(body) && !one_world_enabled();
			const bool extended =
					disable_height_limit || one_world_enabled() || auto_height;
			const auto [pack_min, pack_max] =
					(tall_range ? *tall_range : world_utils::TALL_DATAPACK_FULL_RANGE);
			const int bottom = extended && java() ? pack_min : -64;
			const int top = hytale					? 255
							: (!extended || luanti) ? 319
							: bedrock				? 511
													: pack_max;
			if (*cave_datum_y < bottom || *cave_datum_y > top)
				return "--cave-datum-y must lie inside this world's height, " +
					   std::to_string(bottom) + " to " + std::to_string(top) + " (got " +
					   std::to_string(*cave_datum_y) + ").";
		}
		if (cave_biomes && !caves && !cave_preview)
			return "cave biome weights require cave generation or a cave-zone preview";
		if (cave_biomes) {
			std::string error;
			if (caves::BiomeAmounts::parse(*cave_biomes, &error), !error.empty())
				return "invalid cave biome weights: " + error;
		}
		if (cave_asset_pack && !caves)
			return "cave asset pack requires cave generation";
		if (cave_asset_pack &&
				!std::filesystem::is_regular_file(
						std::filesystem::path(*cave_asset_pack) / "cave_pack.json"))
			return "cave asset pack is missing cave_pack.json";
		if (cave_zone_map_step && !cave_preview)
			return "cave-zone-map step requires a cave-zone preview";
		if (cave_preview && (rotation != 0.0 || align_to_streets))
			return "cave-zone preview does not support --rotation or --align-to-streets.";
		if (!mapillary_facade_debug_walls.empty() && !mapillary_facade_debug_dir)
			return "Mapillary facade debug walls require a debug output directory";
		if (mapillary_facade_debug_dir && !mapillary_pipeline_on())
			return "Mapillary facade debug output requires the Mapillary pipeline";
		if (mapillary_facades_dir &&
				!std::filesystem::is_directory(*mapillary_facades_dir))
			return "Mapillary facade export directory does not exist";
		return std::nullopt;
	}
	bool valid() const { return !validation_error().has_value(); }
};
}
