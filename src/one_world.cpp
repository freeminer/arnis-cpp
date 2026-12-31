#include "one_world.h"
#include "args.h"
#include "../../arnis_ground.h"
#include "projection/projection_spec.h"
#include "elevation/postprocess.h"
#include "projection/web_mercator.h"
#include "world_utils.h"
#include "coordinate_system/cartesian/xzbbox/xzbbox_enum.h"
#include "coordinate_system/geographic/llbbox.h"
#include <nlohmann/json.hpp>
#include <chrono>
#include <cctype>
#include <iomanip>
#include <fstream>
#include <limits>
#include <cmath>
#include <iostream>
#include <iterator>
#include <numbers>
#include <sstream>
#include <system_error>
namespace arnis::one_world
{
using json = nlohmann::json;

namespace
{
std::uint64_t unix_now()
{
	const auto now = std::chrono::system_clock::now().time_since_epoch();
	return static_cast<std::uint64_t>(
			std::chrono::duration_cast<std::chrono::seconds>(now).count());
}

std::uint64_t unix_now_ms()
{
	const auto now = std::chrono::system_clock::now().time_since_epoch();
	return static_cast<std::uint64_t>(
			std::chrono::duration_cast<std::chrono::milliseconds>(now).count());
}

std::string fixed_2(double value)
{
	std::ostringstream out;
	out << std::fixed << std::setprecision(2) << value;
	return out.str();
}

ElevationAffine from_elevation_affine(const elevation::ElevationAffine &affine)
{
	return {affine.min_height_m, affine.blocks_per_meter, affine.ground_level,
			affine.soft_top ? std::optional<SoftTop>(SoftTop{affine.soft_top->knee_m,
									  affine.soft_top->width_blocks})
							: std::nullopt};
}

std::pair<double, double> new_origin(
		const geographic::LLBBox &requested, const Args &args)
{
	if (args.origin)
		return *args.origin;
	return {(requested.min().lat() + requested.max().lat()) * 0.5,
			(requested.min().lng() + requested.max().lng()) * 0.5};
}
} // namespace

cartesian::XZBBoxRect piece_build_rect(
		const cartesian::XZBBoxRect &rect, const cartesian::XZBBoxRect &selection)
{
	const auto owned_min = rect.min();
	const auto owned_max = rect.max();
	const auto selected_min = selection.min();
	const auto selected_max = selection.max();
	const auto min_x = std::max<std::int64_t>(
			std::int64_t(owned_min.x) - PIECE_HALO_BLOCKS, selected_min.x);
	const auto min_z = std::max<std::int64_t>(
			std::int64_t(owned_min.z) - PIECE_HALO_BLOCKS, selected_min.z);
	const auto max_x = std::min<std::int64_t>(
			std::int64_t(owned_max.x) + PIECE_HALO_BLOCKS, selected_max.x);
	const auto max_z = std::min<std::int64_t>(
			std::int64_t(owned_max.z) + PIECE_HALO_BLOCKS, selected_max.z);
	if (min_x > max_x || min_z > max_z)
		return rect;
	return {{static_cast<std::int32_t>(min_x), static_cast<std::int32_t>(min_z)},
			{static_cast<std::int32_t>(max_x), static_cast<std::int32_t>(max_z)}};
}

Manifest Manifest::create(const ::arnis::Args &args, double origin_lat, double origin_lon,
		const std::string &version)
{
	Manifest manifest;
	manifest.version =
			args.seed || args.cave_seed || args.cave_datum_y || args.world_border
					? MANIFEST_VERSION
					: MANIFEST_VERSION - 1;
	manifest.created_with = "arnis " + version;
	manifest.created_at = unix_now();
	manifest.origin_lat = stable(origin_lat, 7);
	manifest.origin_lon = stable(origin_lon, 7);
	manifest.scale = stable(args.scale, 9);
	manifest.ground_level = args.ground_level;
	manifest.terrain = args.terrain_enabled();
	manifest.disable_height_limit = args.disable_height_limit;
	manifest.aws_only_elevation = args.aws_only_elevation;
	manifest.height_multiplier = stable(args.height_multiplier, 6);
	manifest.seed = args.seed;
	manifest.cave_seed = args.cave_seed;
	manifest.cave_datum_y = args.cave_datum_y;
	manifest.world_border = args.world_border;
	if (manifest.terrain) {
		auto affine = elevation::ElevationAffine::whole_earth(
				manifest.scale * manifest.height_multiplier,
				min_ground_level_for(args) + 16, extended_max_y_for(args));
		if (affine.soft_top) {
			affine.soft_top->knee_m = stable(affine.soft_top->knee_m, 6);
			affine.soft_top->width_blocks =
					stable(affine.soft_top->width_blocks - 5e-7, 6);
		}
		manifest.elevation = from_elevation_affine(affine);
	}
	return manifest;
}

std::filesystem::path Manifest::path_in(const std::filesystem::path &w)
{
	return w / MANIFEST_FILE;
}
std::optional<Manifest> Manifest::load(const std::filesystem::path &w, std::string *error)
{
	const auto p = path_in(w);
	if (!std::filesystem::is_regular_file(p))
		return std::nullopt;
	try {
		std::ifstream in(p);
		json j;
		in >> j;
		if (!j.is_object())
			throw std::runtime_error("manifest root is not an object");
		Manifest m;
		// Match Rust's serde schema: only height_multiplier and optional fields
		// have defaults. Missing required keys must not make a damaged manifest
		// look like a valid, empty One World.
		m.version = j.at("version").get<std::uint32_t>();
		if (m.version > MANIFEST_VERSION)
			throw std::runtime_error("manifest version is newer");
		m.created_with = j.at("created_with").get<std::string>();
		m.created_at = j.at("created_at").get<std::uint64_t>();
		m.origin_lat = j.at("origin_lat").get<double>();
		m.origin_lon = j.at("origin_lon").get<double>();
		m.scale = j.at("scale").get<double>();
		m.ground_level = j.at("ground_level").get<int>();
		m.terrain = j.at("terrain").get<bool>();
		m.disable_height_limit = j.at("disable_height_limit").get<bool>();
		m.aws_only_elevation = j.at("aws_only_elevation").get<bool>();
		m.height_multiplier = j.value("height_multiplier", 1.);
		if (j.contains("seed") && !j["seed"].is_null())
			m.seed = j.at("seed").get<std::uint64_t>();
		if (j.contains("cave_seed") && !j["cave_seed"].is_null())
			m.cave_seed = j.at("cave_seed").get<std::uint64_t>();
		if (j.contains("cave_datum_y") && !j["cave_datum_y"].is_null())
			m.cave_datum_y = j.at("cave_datum_y").get<std::int32_t>();
		if (j.contains("elevation") && !j["elevation"].is_null()) {
			ElevationAffine e;
			const auto &ej = j.at("elevation");
			e.min_height_m = ej.at("min_height_m").get<double>();
			e.blocks_per_meter = ej.at("blocks_per_meter").get<double>();
			e.ground_level = ej.at("ground_level").get<int>();
			if (ej.contains("soft_top") && !ej["soft_top"].is_null())
				e.soft_top = SoftTop{ej["soft_top"].at("knee_m").get<double>(),
						ej["soft_top"].at("width_blocks").get<double>()};
			m.elevation = e;
		}
		m.next_area_id = j.at("next_area_id").get<std::uint32_t>();
		const auto &areas = j.at("areas");
		if (!areas.is_array())
			throw std::runtime_error("manifest areas is not an array");
		for (const auto &x : areas) {
			GeneratedArea a;
			a.id = x.at("id").get<std::uint32_t>();
			a.generated_at = x.at("generated_at").get<std::uint64_t>();
			a.arnis_version = x.at("arnis_version").get<std::string>();
			a.min_x = x.at("min_x").get<int>();
			a.min_z = x.at("min_z").get<int>();
			a.max_x = x.at("max_x").get<int>();
			a.max_z = x.at("max_z").get<int>();
			a.min_lat = x.at("min_lat").get<double>();
			a.min_lon = x.at("min_lon").get<double>();
			a.max_lat = x.at("max_lat").get<double>();
			a.max_lon = x.at("max_lon").get<double>();
			if (x.contains("preview") && !x["preview"].is_null())
				a.preview = x.at("preview").get<std::string>();
			if (x.contains("piece") && x["piece"].is_object()) {
				const auto &piece = x.at("piece");
				a.piece = GeneratedArea::PieceRef{piece.at("job").get<std::string>(),
						piece.at("index").get<std::uint32_t>()};
			}
			if (!a.contains(a.min_x, a.min_z, a.max_x, a.max_z))
				throw std::runtime_error("invalid generated area");
			m.areas.push_back(std::move(a));
		}
		m.world_border = j.value("world_border", false);
		if (j.contains("place_name") && !j["place_name"].is_null())
			m.place_name = j.at("place_name").get<std::string>();
		if (j.contains("map_id") && !j["map_id"].is_null())
			m.map_id = j.at("map_id").get<std::int32_t>();
		if (j.contains("jobs") && j["jobs"].is_array()) {
			for (const auto &entry : j["jobs"]) {
				JobRecord job;
				job.name = entry.value("name", std::string{});
				job.settings = entry.value("settings", std::vector<std::string>{});
				if (entry.contains("bbox") && entry["bbox"].is_array() &&
						entry["bbox"].size() == 4)
					job.bbox = entry["bbox"].get<std::array<double, 4>>();
				if (entry.contains("status") && entry["status"].is_object()) {
					const auto &status = entry["status"];
					job.status.done = status.value("done", 0u);
					job.status.total = status.value("total", 0u);
					job.status.finished = status.value("finished", false);
					job.status.last_run_ms =
							status.value("last_run_ms", std::uint64_t{0});
				}
				m.jobs.push_back(std::move(job));
			}
		}
		std::string validation;
		if (!m.valid(&validation))
			throw std::runtime_error("invalid manifest: " + validation);
		return m;
	} catch (const std::exception &e) {
		if (error)
			*error = e.what();
		return std::nullopt;
	}
}
bool Manifest::save(const std::filesystem::path &w, std::string *error) const
{
	const bool needs_v4 =
			seed || cave_seed || cave_datum_y || world_border || !jobs.empty() ||
			std::any_of(areas.begin(), areas.end(),
					[](const auto &area) { return area.piece.has_value(); });
	const auto written_version = needs_v4 ? std::max(version, MANIFEST_VERSION)
										  : std::min(version, MANIFEST_VERSION - 1);
	json j = {{"version", written_version}, {"created_with", created_with},
			{"created_at", created_at}, {"origin_lat", origin_lat},
			{"origin_lon", origin_lon}, {"scale", scale}, {"ground_level", ground_level},
			{"terrain", terrain}, {"disable_height_limit", disable_height_limit},
			{"aws_only_elevation", aws_only_elevation},
			{"height_multiplier", height_multiplier}, {"next_area_id", next_area_id},
			{"areas", json::array()}};
	if (seed)
		j["seed"] = *seed;
	if (cave_seed)
		j["cave_seed"] = *cave_seed;
	if (cave_datum_y)
		j["cave_datum_y"] = *cave_datum_y;
	if (elevation) {
		json e = {{"min_height_m", elevation->min_height_m},
				{"blocks_per_meter", elevation->blocks_per_meter},
				{"ground_level", elevation->ground_level}};
		if (elevation->soft_top)
			e["soft_top"] = {{"knee_m", elevation->soft_top->knee_m},
					{"width_blocks", elevation->soft_top->width_blocks}};
		j["elevation"] = std::move(e);
	}
	if (world_border)
		j["world_border"] = true;
	if (place_name)
		j["place_name"] = *place_name;
	if (map_id)
		j["map_id"] = *map_id;
	if (!jobs.empty()) {
		j["jobs"] = json::array();
		for (const auto &job : jobs) {
			json status = {{"done", job.status.done}, {"total", job.status.total},
					{"finished", job.status.finished},
					{"last_run_ms", job.status.last_run_ms}};
			json entry = {{"name", job.name}, {"settings", job.settings},
					{"status", std::move(status)}};
			if (job.bbox)
				entry["bbox"] = *job.bbox;
			j["jobs"].push_back(std::move(entry));
		}
	}
	for (const auto &a : areas) {
		json entry = {{"id", a.id}, {"generated_at", a.generated_at},
				{"arnis_version", a.arnis_version}, {"min_x", a.min_x},
				{"min_z", a.min_z}, {"max_x", a.max_x}, {"max_z", a.max_z},
				{"min_lat", a.min_lat}, {"min_lon", a.min_lon}, {"max_lat", a.max_lat},
				{"max_lon", a.max_lon}};
		if (a.preview)
			entry["preview"] = *a.preview;
		if (a.piece)
			entry["piece"] = {{"job", a.piece->job}, {"index", a.piece->index}};
		j["areas"].push_back(std::move(entry));
	}
	const auto text = j.dump(2);
	const std::vector<std::uint8_t> bytes(text.begin(), text.end());
	if (!world_utils::replace_file_atomically(path_in(w), bytes)) {
		if (error)
			*error = "failed to write manifest";
		return false;
	}
	return true;
}
std::optional<std::array<int, 4>> Manifest::extent() const
{
	if (areas.empty())
		return std::nullopt;
	std::array<int, 4> e{areas.front().min_x, areas.front().min_z, areas.front().max_x,
			areas.front().max_z};
	for (const auto &a : areas) {
		e[0] = std::min(e[0], a.min_x);
		e[1] = std::min(e[1], a.min_z);
		e[2] = std::max(e[2], a.max_x);
		e[3] = std::max(e[3], a.max_z);
	}
	return e;
}

projection::WebMercatorProjection Manifest::projection() const
{
	return {origin_lat, origin_lon, scale};
}

std::optional<projection::WebMercatorProjection> frame_for(
		const std::filesystem::path &world_dir, const geographic::LLBBox &requested,
		const Args &args, std::string *error)
{
	std::string load_error;
	auto manifest = Manifest::load(world_dir, &load_error);
	if (!load_error.empty()) {
		if (error)
			*error = std::move(load_error);
		return std::nullopt;
	}
	if (manifest)
		return manifest->projection();
	const auto [lat, lon] = new_origin(requested, args);
	return Manifest::create(args, lat, lon, "").projection();
}

bool Manifest::valid(std::string *error) const
{
	if (!std::isfinite(origin_lat) || std::abs(origin_lat) > 85.0 ||
			!std::isfinite(origin_lon) || std::abs(origin_lon) > 180.0 ||
			!valid_scale(scale) || !std::isfinite(height_multiplier) ||
			height_multiplier < MIN_HEIGHT_MULTIPLIER ||
			height_multiplier > MAX_HEIGHT_MULTIPLIER ||
			(elevation &&
					(!std::isfinite(elevation->min_height_m) ||
							elevation->blocks_per_meter < 0.0 ||
							!std::isfinite(elevation->blocks_per_meter) ||
							(elevation->soft_top &&
									(!std::isfinite(elevation->soft_top->knee_m) ||
											!std::isfinite(
													elevation->soft_top->width_blocks) ||
											elevation->soft_top->width_blocks <=
													0.0))))) {
		if (error)
			*error = "invalid world frame";
		return false;
	}
	for (const auto &a : areas)
		if (a.min_x > a.max_x || a.min_z > a.max_z) {
			if (error)
				*error = "generated area has an empty rectangle";
			return false;
		}
	return true;
}

std::optional<Session> prepare(const std::filesystem::path &world_dir,
		const geographic::LLBBox &requested, Args &args, const std::string &arnis_version,
		std::string *error)
{
	args.one_world = true;
	auto fail = [&](std::string message) -> std::optional<Session> {
		if (error)
			*error = std::move(message);
		return std::nullopt;
	};
	args.apply_mode_defaults();
	args.apply_body_defaults();
	if (args.shapes)
		return fail(
				"--polygon makes a world of its own; --one-world generates rectangles.");
	if (!args.java())
		return fail("One World is available for Java Edition worlds only.");
	if (!is_earth(args.body))
		return fail("One World is available for Earth only.");
	if (std::abs(args.rotation) > std::numeric_limits<double>::epsilon() ||
			args.align_to_streets)
		return fail(
				"One World keeps the world aligned to real-world coordinates, so rotation must be 0.");
	if (requested.min().lat() < -85.0 || requested.max().lat() > 85.0)
		return fail("One World covers latitudes up to 85 degrees north and south.");
	if (!valid_scale(args.scale))
		return fail("options rejected: invalid world scale");

	const bool fresh_dir = !std::filesystem::exists(world_dir);
	std::error_code ec;
	if (!fresh_dir) {
		std::string load_error;
		if (!Manifest::load(world_dir, &load_error)) {
			if (!load_error.empty())
				return fail("invalid One World manifest: " + load_error);
			const auto it = std::filesystem::directory_iterator(world_dir, ec);
			if (ec)
				return fail("failed to read " + world_dir.string() + ": " + ec.message());
			if (it != std::filesystem::directory_iterator{})
				return fail(world_dir.string() + " exists but is not a One World (no " +
							std::string(MANIFEST_FILE) +
							"). Choose another world name or delete the folder.");
		}
	}
	if (world_utils::world_is_locked(world_dir))
		return fail(
				"The One World at " + world_dir.string() +
				" is open in Minecraft. Leave the world (or close the game) and try again.");
	std::filesystem::create_directories(world_dir, ec);
	if (ec)
		return fail("Failed to create " + world_dir.string() + ": " + ec.message());
	auto unique_lock = world_utils::SessionLock::acquire(world_dir, error);
	if (!unique_lock) {
		if (error && error->empty())
			*error =
					"The One World at " + world_dir.string() +
					" is open in Minecraft. Leave the world (or close the game) and try again.";
		return std::nullopt;
	}
	std::shared_ptr<world_utils::SessionLock> lock(std::move(unique_lock));
	bool owned = false;
	auto fail_locked = [&](std::string message) -> std::optional<Session> {
		lock.reset();
		if (fresh_dir && owned) {
			std::error_code cleanup_error;
			std::filesystem::remove_all(world_dir, cleanup_error);
		}
		return fail(std::move(message));
	};

	std::string load_error;
	auto manifest = Manifest::load(world_dir, &load_error);
	if (!manifest && !load_error.empty())
		return fail_locked("invalid One World manifest: " + load_error);
	bool created = !manifest;
	if (created) {
		for (std::filesystem::directory_iterator it(world_dir, ec), end; !ec && it != end;
				it.increment(ec)) {
			if (it->path().filename() != "session.lock")
				return fail_locked(world_dir.string() +
								   " exists but is not a One World (no " +
								   std::string(MANIFEST_FILE) +
								   "). Choose another world name or delete the folder.");
		}
		if (ec)
			return fail_locked(
					"failed to read " + world_dir.string() + ": " + ec.message());
		owned = true;
	}
	if (manifest) {
		if (!std::filesystem::is_regular_file(world_dir / "level.dat"))
			return fail_locked(
					world_dir.string() +
					" has a One World manifest but no level.dat; the world seems damaged.");
		std::vector<std::string> mismatches;
		if (std::abs(manifest->scale - args.scale) > 1e-9)
			mismatches.push_back("world scale " + fixed_2(args.scale) +
								 " does not match the world's " +
								 fixed_2(manifest->scale));
		if (manifest->ground_level != args.ground_level)
			mismatches.push_back("ground level " + std::to_string(args.ground_level) +
								 " does not match the world's " +
								 std::to_string(manifest->ground_level));
		if (manifest->terrain != args.terrain_enabled())
			mismatches.push_back(std::string("the world was generated ") +
								 (manifest->terrain ? "with" : "without") +
								 " terrain, so this area must be too");
		if (!mismatches.empty()) {
			std::string joined;
			for (const auto &item : mismatches) {
				if (!joined.empty())
					joined += "; ";
				joined += item;
			}
			return fail_locked(
					"This area cannot be added to the One World at " +
					world_dir.string() + ": " + joined +
					". Change the setting, or use another world name to start a new One World.");
		}
		if (manifest->disable_height_limit != args.disable_height_limit) {
			std::cout << "Note: One World keeps the build height it was created with ("
					  << (manifest->disable_height_limit ? "extended" : "vanilla")
					  << ").\n";
			args.disable_height_limit = manifest->disable_height_limit;
		}
		if (manifest->height_multiplier != args.height_multiplier) {
			std::cout
					<< "Note: One World keeps the terrain height multiplier it was created "
					   "with ("
					<< manifest->height_multiplier << "x).\n";
			args.height_multiplier = manifest->height_multiplier;
		}
		if (args.origin &&
				(stable(args.origin->first, 7) != manifest->origin_lat ||
						stable(args.origin->second, 7) != manifest->origin_lon)) {
			std::cout
					<< "Note: --origin " << args.origin->first << ','
					<< args.origin->second
					<< " is ignored; the One World keeps the origin it was created with ("
					<< manifest->origin_lat << ',' << manifest->origin_lon << ").\n";
		}
		if (manifest->aws_only_elevation != args.aws_only_elevation) {
			std::cout
					<< "Note: One World keeps the elevation source it was created with ("
					<< (manifest->aws_only_elevation ? "legacy AWS terrain"
													 : "high-resolution terrain")
					<< ").\n";
			args.aws_only_elevation = manifest->aws_only_elevation;
		}
	} else {
		if (args.vanilla_height)
			return fail_locked(
					"A new One World always has the extended build height, so any place on Earth fits. Leave out --vanilla-height.");
		// The first area must not limit the vertical range of future locations.
		args.disable_height_limit = true;
		const auto [origin_lat, origin_lon] = new_origin(requested, args);
		manifest = Manifest::create(args, origin_lat, origin_lon, arnis_version);
	}
	if (manifest->version < 2) {
		std::string repair_error;
		const auto removed = world_utils::drop_misplaced_chunks(world_dir, &repair_error);
		if (!removed)
			return fail_locked("Failed to repair the One World at " + world_dir.string() +
							   ": " + repair_error);
		std::cout << "One World: repaired a world from an earlier build (" << *removed
				  << " stray chunks dropped).\n";
		manifest->version = 2;
		if (!manifest->save(world_dir, error))
			return fail_locked(error && !error->empty()
									   ? *error
									   : "failed to save One World manifest");
	}

	args.scale = manifest->scale;
	if (manifest->world_border && !args.world_border) {
		std::cout << "Note: One World keeps its world border around all its areas.\n";
		args.world_border = true;
	}
	if (args.seed && args.seed != manifest->seed) {
		const auto kept = manifest->seed ? std::to_string(*manifest->seed) : "none";
		std::cout << "Note: One World keeps the seed it was created with (" << kept
				  << ").\n";
	}
	args.seed = manifest->seed;
	if (args.cave_seed && args.cave_seed != manifest->cave_seed) {
		const auto kept =
				manifest->cave_seed ? std::to_string(*manifest->cave_seed) : "none";
		std::cout << "Note: One World keeps the cave seed it was created with (" << kept
				  << ").\n";
	}
	args.cave_seed = manifest->cave_seed;
	if (args.cave_datum_y && args.cave_datum_y != manifest->cave_datum_y)
		return fail_locked(
				"One World keeps the cave datum it was created with (" +
				(manifest->cave_datum_y ? std::to_string(*manifest->cave_datum_y)
										: std::string("terrain-relative")) +
				").");
	args.cave_datum_y = manifest->cave_datum_y;
	const auto [rect, effective_bbox] =
			projection::snap_bbox_to_chunks(manifest->projection(), requested);
	if (created && !manifest->save(world_dir, error))
		return fail_locked(
				error && !error->empty() ? *error : "failed to save One World manifest");
	args.aws_only_elevation = manifest->aws_only_elevation;
	const auto replaced = created ? 0
								  : existing_chunks(world_dir, rect.min().x, rect.min().z,
											rect.max().x, rect.max().z);
	const auto area_id = manifest->next_area_id;
	RunContext run;
	run.world_dir = world_dir;
	run.origin_lat = manifest->origin_lat;
	run.origin_lon = manifest->origin_lon;
	run.extending = !manifest->areas.empty();
	run.elevation = manifest->elevation;
	run.replaced_chunks = replaced;
	run.area_id = area_id;
	run.session_lock = lock;
	args.one_world_run = std::move(run);
	args.projection = projection::ProjectionKind::WebMercator;
	if (args.world_type == WorldType::Flat) {
		std::cout
				<< "Note: One World is always a void world; the flat world type is off.\n";
		args.world_type = WorldType::Void;
	}
	if (args.one_world_run->extending)
		std::cout << "Note: One World keeps the game mode, time of day, world type, mob "
					 "spawning and map item of its first area.\n";
	if (args.voxy_lod)
		std::cout << "Note: the Voxy LOD cache is off in One World mode.\n";
	args.voxy_lod = false;
	if (args.dh_lod)
		std::cout << "Note: the Distant Horizons LOD cache is off in One World mode.\n";
	args.dh_lod = false;
	if (args.mapillary_facades_wanted() &&
			facade_mode_places_displays(args.mapillary_facade_mode)) {
		std::cout
				<< "Note: One World builds Mapillary facades as blocks; photo panels are off.\n";
		args.mapillary_facade_mode = FacadeMode::Blocks;
	}
	if (args.building_facades) {
		std::cout << "Note: the preset building facades are off in One World mode.\n";
		args.building_facades = false;
	}
	args.map_preview = true;
	const auto area_name = world_dir.filename().string();
	std::cout << "One World: "
			  << (created								 ? "created"
						 : args.one_world_run->extending ? "extending"
														 : "using")
			  << ' ' << (area_name.empty() ? DEFAULT_WORLD_NAME : area_name) << " at "
			  << world_dir.string() << '\n';
	std::cout << "  area #" << area_id << ": blocks x " << rect.min().x
			  << "..=" << rect.max().x << " z " << rect.min().z << "..=" << rect.max().z
			  << " (" << rect.total_blocks_x() / 16 << " x " << rect.total_blocks_z() / 16
			  << " chunks)";
	if (replaced > 0)
		std::cout << ", " << replaced << " existing chunks will be replaced";
	std::cout << ")\n";
	const double centre_lat =
			(effective_bbox.min().lat() + effective_bbox.max().lat()) * 0.5;
	const double density = std::cos(manifest->origin_lat * std::numbers::pi / 180.0) /
						   std::cos(centre_lat * std::numbers::pi / 180.0);
	if (!(density >= 0.8 && density <= 1.25)) {
		std::cout << "Note: this far from the world's origin one metre is "
				  << fixed_2(args.scale * density) << " blocks instead of "
				  << fixed_2(args.scale) << ".\n";
	}
	return Session{created, effective_bbox, rect, std::move(lock)};
}

std::uint64_t existing_chunks(
		const std::filesystem::path &world, int min_x, int min_z, int max_x, int max_z)
{
	auto div16 = [](int v) { return v >= 0 ? v / 16 : -((-v + 15) / 16); };
	const int cx0 = div16(min_x), cz0 = div16(min_z), cx1 = div16(max_x),
			  cz1 = div16(max_z);
	auto div32 = [](int v) { return v >= 0 ? v / 32 : -((-v + 31) / 32); };
	const auto region_dir =
			world_utils::WorldLayout::of(world).overworld_dir(world) / "region";
	std::uint64_t count = 0;
	for (int rz = div32(cz0); rz <= div32(cz1); ++rz)
		for (int rx = div32(cx0); rx <= div32(cx1); ++rx) {
			std::ifstream f(region_dir / ("r." + std::to_string(rx) + "." +
												 std::to_string(rz) + ".mca"),
					std::ios::binary);
			std::array<unsigned char, 4096> h{};
			if (!f || !f.read(reinterpret_cast<char *>(h.data()), h.size()))
				continue;
			for (int lz = 0; lz < 32; ++lz)
				for (int lx = 0; lx < 32; ++lx) {
					const int cx = rx * 32 + lx, cz = rz * 32 + lz;
					if (cx < cx0 || cx > cx1 || cz < cz0 || cz > cz1)
						continue;
					const auto i = 4u * unsigned(lx + lz * 32);
					if (h[i] || h[i + 1] || h[i + 2] || h[i + 3])
						++count;
				}
		}
	return count;
}
std::optional<std::filesystem::path> safe_preview_path(
		const std::filesystem::path &world, const std::string &relative)
{
	const std::string prefix = std::string(PREVIEW_DIR) + "/";
	if (!relative.starts_with(prefix))
		return std::nullopt;
	const auto name = relative.substr(prefix.size());
	if (!name.ends_with(".png") || name.find("..") != std::string::npos ||
			!std::all_of(name.begin(), name.end(), [](unsigned char c) {
				return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') ||
					   (c >= '0' && c <= '9') || c == '-' || c == '_' || c == '.';
			}))
		return std::nullopt;
	return world / prefix / name;
}

bool record_job(const std::filesystem::path &world_dir, const std::string &name,
		const std::optional<std::vector<std::string>> &settings,
		const std::optional<std::array<double, 4>> &bbox, std::uint32_t done,
		std::uint32_t total, bool finished, std::string *error)
{
	std::string load_error;
	auto manifest = Manifest::load(world_dir, &load_error);
	if (!manifest) {
		if (error)
			*error = load_error.empty() ? "The One World vanished." : load_error;
		return false;
	}
	auto it = std::find_if(manifest->jobs.begin(), manifest->jobs.end(),
			[&](const auto &job) { return job.name == name; });
	if (it == manifest->jobs.end()) {
		manifest->jobs.push_back(JobRecord{});
		it = std::prev(manifest->jobs.end());
		it->name = name;
	}
	if (settings)
		it->settings = *settings;
	if (bbox)
		it->bbox = bbox;
	it->status = {done, total, finished, unix_now_ms()};
	return manifest->save(world_dir, error);
}

bool record_map_item(
		const std::filesystem::path &world_dir, std::int32_t map_id, std::string *error)
{
	std::string load_error;
	auto manifest = Manifest::load(world_dir, &load_error);
	if (!manifest) {
		if (error)
			*error = load_error.empty() ? "The One World vanished." : load_error;
		return false;
	}
	manifest->map_id = map_id;
	return manifest->save(world_dir, error);
}

bool record_area(const RunContext &run, const geographic::LLBBox &llbbox,
		const cartesian::XZBBox &xzbbox, std::optional<ElevationAffine> elevation,
		const std::optional<std::filesystem::path> &preview,
		const std::string &arnis_version, std::string *error)
{
	std::string load_error;
	auto manifest = Manifest::load(run.world_dir, &load_error);
	if (!manifest) {
		if (error)
			*error = load_error.empty() ? Manifest::path_in(run.world_dir).string() +
												  " vanished during generation"
										: std::move(load_error);
		return false;
	}
	if (!manifest->elevation)
		manifest->elevation = std::move(elevation);

	std::optional<std::string> preview_relative;
	if (preview) {
		const auto relative = preview->lexically_relative(run.world_dir);
		if (!relative.empty() && !relative.is_absolute()) {
			const auto first = relative.begin();
			if (first == relative.end() || *first != "..") {
				std::string value = relative.generic_string();
				std::replace(value.begin(), value.end(), '\\', '/');
				preview_relative = std::move(value);
			}
		}
	}

	std::vector<GeneratedArea> kept;
	std::vector<GeneratedArea> covered;
	kept.reserve(manifest->areas.size() + 1);
	for (auto &area : manifest->areas) {
		if (area.is_inside(
					xzbbox.min_x(), xzbbox.min_z(), xzbbox.max_x(), xzbbox.max_z()))
			covered.push_back(std::move(area));
		else
			kept.push_back(std::move(area));
	}
	manifest->areas = std::move(kept);
	const auto &min = llbbox.min();
	const auto &max = llbbox.max();
	manifest->areas.push_back({run.area_id, unix_now(), arnis_version, xzbbox.min_x(),
			xzbbox.min_z(), xzbbox.max_x(), xzbbox.max_z(), min.lat(), min.lng(),
			max.lat(), max.lng(), preview_relative});
	manifest->areas.back().piece = run.piece;
	const auto next_id = run.area_id == std::numeric_limits<std::uint32_t>::max()
								 ? run.area_id
								 : run.area_id + 1;
	manifest->next_area_id = std::max(manifest->next_area_id, next_id);
	if (!manifest->save(run.world_dir, error))
		return false;

	for (const auto &old : covered) {
		if (!old.preview || old.preview == preview_relative)
			continue;
		if (const auto old_path = safe_preview_path(run.world_dir, *old.preview)) {
			std::error_code remove_error;
			std::filesystem::remove(*old_path, remove_error);
		}
	}
	return true;
}

bool record_live_tile(const std::filesystem::path &world_dir,
		const geographic::LLBBox &llbbox, const cartesian::XZBBox &xzbbox,
		const std::optional<std::filesystem::path> &preview,
		const std::string &arnis_version, std::string *error)
{
	std::string load_error;
	auto manifest = Manifest::load(world_dir, &load_error);
	if (!manifest) {
		if (error)
			*error = load_error.empty() ? Manifest::path_in(world_dir).string() +
												  " vanished during live generation"
										: std::move(load_error);
		return false;
	}

	const auto area_id = manifest->next_area_id;
	std::optional<std::filesystem::path> managed_preview;
	if (preview) {
		std::error_code ec;
		const auto directory = world_dir / PREVIEW_DIR;
		std::filesystem::create_directories(directory, ec);
		if (!ec) {
			const auto destination =
					directory / ("area-" + std::to_string(area_id) + ".png");
			ec.clear();
			std::filesystem::rename(*preview, destination, ec);
			if (ec) {
				ec.clear();
				std::filesystem::copy_file(*preview, destination,
						std::filesystem::copy_options::overwrite_existing, ec);
			}
			if (!ec)
				managed_preview = destination;
		}
	}

	RunContext run;
	run.world_dir = world_dir;
	run.origin_lat = manifest->origin_lat;
	run.origin_lon = manifest->origin_lon;
	run.extending = true;
	run.elevation = manifest->elevation;
	run.area_id = area_id;
	return record_area(run, llbbox, xzbbox, manifest->elevation, managed_preview,
			arnis_version, error);
}

bool remember_elevation(
		const RunContext &run, const ElevationAffine &elevation, std::string *error)
{
	if (run.elevation)
		return true;
	std::string load_error;
	auto manifest = Manifest::load(run.world_dir, &load_error);
	if (!manifest) {
		const bool missing = load_error.empty();
		if (!missing && error)
			*error = std::move(load_error);
		return missing;
	}
	if (!manifest->elevation) {
		manifest->elevation = elevation;
		return manifest->save(run.world_dir, error);
	}
	return true;
}

void apply_world_border(const std::filesystem::path &world_dir, int min_x, int min_z,
		int max_x, int max_z)
{
	std::string error;
	auto manifest = Manifest::load(world_dir, &error);
	if (!error.empty()) {
		std::cerr << "Warning: Failed to read One World border extent: " << error << '\n';
		return;
	}
	auto bounds = std::array<int, 4>{min_x, min_z, max_x, max_z};
	if (manifest)
		if (const auto extent = manifest->extent())
			bounds = *extent;
	if (!world_utils::set_world_border(
				world_dir, bounds[0], bounds[1], bounds[2], bounds[3], &error)) {
		std::cerr << "Warning: Failed to set the world border: " << error << '\n';
		return;
	}
	if (manifest && !manifest->world_border) {
		manifest->world_border = true;
		if (!manifest->save(world_dir, &error))
			std::cerr << "Warning: Failed to record the world border: " << error << '\n';
	}
	std::cout << "World border set around " << bounds[0] << ',' << bounds[1] << " to "
			  << bounds[2] << ',' << bounds[3] << ".\n";
}
}
