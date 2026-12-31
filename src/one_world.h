#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>
#include <optional>
#include <filesystem>
#include <vector>
#include <array>
#include <memory>

#include "coordinate_system/geographic/llbbox.h"
#include "coordinate_system/cartesian/xzbbox/rectangle.h"
#include "projection/web_mercator.h"

namespace arnis
{
struct Args;
}
namespace arnis::geographic
{
class LLBBox;
}
namespace arnis::cartesian
{
class XZBBox;
}
namespace arnis::projection
{
class WebMercatorProjection;
}
namespace arnis::world_utils
{
class SessionLock;
}

namespace arnis::one_world
{
inline constexpr const char *MANIFEST_FILE = "arnis_one_world.json";
inline constexpr const char *PREVIEW_DIR = "arnis_one_world/previews";
inline constexpr const char *DEFAULT_WORLD_NAME = "Arnis One World";
inline constexpr std::uint32_t MANIFEST_VERSION = 4;
inline constexpr int CLIP_PAD_BLOCKS = 128;
// Each independently generated piece includes this many neighbouring blocks
// as a working halo, while only its owned rectangle is committed.
inline constexpr int PIECE_HALO_BLOCKS = 32;
static_assert(PIECE_HALO_BLOCKS % 16 == 0);
inline int ground_pad_blocks(double scale)
{
	return std::max(96, int(std::ceil(100.0 * scale))) + CLIP_PAD_BLOCKS;
}
// The bounds generated for one independently built piece: grow its owned
// rectangle by the shared halo, but never beyond the original selection.
cartesian::XZBBoxRect piece_build_rect(
		const cartesian::XZBBoxRect &rect, const cartesian::XZBBoxRect &selection);
inline double stable(double value, int decimals)
{
	const double factor = std::pow(10.0, decimals);
	return std::round(value * factor) / factor;
}
struct GeneratedArea
{
	std::uint32_t id = 0;
	std::uint64_t generated_at = 0;
	std::string arnis_version;
	int min_x = 0, min_z = 0, max_x = -1, max_z = -1;
	double min_lat = 0, min_lon = 0, max_lat = 0, max_lon = 0;
	std::optional<std::string> preview;
	struct PieceRef
	{
		std::string job;
		std::uint32_t index = 0;
	};
	std::optional<PieceRef> piece;
	bool contains(int x0, int z0, int x1, int z1) const
	{
		return x0 <= min_x && z0 <= min_z && x1 >= max_x && z1 >= max_z;
	}
	// Rust's GeneratedArea::is_inside uses this same containment direction:
	// return true when the requested rectangle fully covers this saved area.
	bool is_inside(int x0, int z0, int x1, int z1) const
	{
		return contains(x0, z0, x1, z1);
	}
};
struct JobStatus
{
	std::uint32_t done = 0, total = 0;
	bool finished = false;
	std::uint64_t last_run_ms = 0;
};
struct JobRecord
{
	std::string name;
	std::vector<std::string> settings;
	std::optional<std::array<double, 4>> bbox;
	JobStatus status;
};
struct SoftTop
{
	double knee_m = 0;
	double width_blocks = 0;
};
struct UnitLease
{
	std::uint32_t piece = 0;
	std::uint32_t area_id = 0;
	bool extending = false;
	std::int32_t first_map_id = 0;
	// The unit's owned rectangle and the full job rectangle, inclusive.
	std::array<std::int32_t, 4> rect{};
	std::array<std::int32_t, 4> job{};
	bool tiled = false;
	// Shared coordination directory for pieces of this job. Embedders may leave
	// it empty when the pieces do not need cross-process cave datum sharing.
	std::filesystem::path job_dir;
};
struct ElevationAffine
{
	double min_height_m = 0;
	double blocks_per_meter = 0;
	int ground_level = 0;
	std::optional<SoftTop> soft_top;
	double y_for_metres(double height_m) const
	{
		if (soft_top && blocks_per_meter > 0.0) {
			const double knee_y =
					ground_level + (soft_top->knee_m - min_height_m) * blocks_per_meter;
			if (height_m > soft_top->knee_m)
				return knee_y +
					   soft_top->width_blocks *
							   std::asinh((height_m - soft_top->knee_m) *
										  blocks_per_meter / soft_top->width_blocks);
		}
		return ground_level + (height_m - min_height_m) * blocks_per_meter;
	}
};
struct Manifest
{
	std::uint32_t version = MANIFEST_VERSION;
	std::string created_with;
	std::uint64_t created_at = 0;
	double origin_lat = 0, origin_lon = 0, scale = 1;
	int ground_level = 0;
	bool terrain = true, disable_height_limit = false, aws_only_elevation = false;
	double height_multiplier = 1;
	std::optional<std::uint64_t> seed;
	std::optional<std::uint64_t> cave_seed;
	std::optional<std::int32_t> cave_datum_y;
	std::optional<ElevationAffine> elevation;
	bool world_border = false;
	std::uint32_t next_area_id = 1;
	std::vector<GeneratedArea> areas;
	std::optional<std::string> place_name;
	std::vector<JobRecord> jobs;
	std::optional<std::int32_t> map_id;
	static Manifest create(const ::arnis::Args &args, double origin_lat,
			double origin_lon, const std::string &arnis_version);
	projection::WebMercatorProjection projection() const;
	static std::filesystem::path path_in(const std::filesystem::path &world);
	static std::optional<Manifest> load(
			const std::filesystem::path &world, std::string *error = nullptr);
	bool save(const std::filesystem::path &world, std::string *error = nullptr) const;
	std::optional<std::array<int, 4>> extent() const;
	bool valid(std::string *error = nullptr) const;
};
std::uint64_t existing_chunks(const std::filesystem::path &, int, int, int, int);
// Projection frame selected for a requested area: the existing world's frame,
// or the frame a new world would use. This is read-only and takes no lock.
std::optional<projection::WebMercatorProjection> frame_for(
		const std::filesystem::path &world_dir, const geographic::LLBBox &requested,
		const Args &args, std::string *error = nullptr);
std::optional<std::filesystem::path> safe_preview_path(
		const std::filesystem::path &, const std::string &);
struct RunContext
{
	std::filesystem::path world_dir;
	double origin_lat = 0, origin_lon = 0;
	std::optional<ElevationAffine> elevation;
	bool extending = false;
	std::uint64_t replaced_chunks = 0;
	std::uint32_t area_id = 0;
	std::optional<GeneratedArea::PieceRef> piece;
	// Set when this process builds one leased region-group piece of a job.
	std::optional<UnitLease> unit;
	// Optional lock acquired by prepare(). Direct library callers that construct
	// RunContext themselves are still protected by generate_world's local guard.
	std::shared_ptr<world_utils::SessionLock> session_lock;
	std::filesystem::path preview_path() const
	{
		return world_dir / PREVIEW_DIR / ("area-" + std::to_string(area_id) + ".png");
	}
};

// Backend-neutral portion of Rust's One World prepare lifecycle. It configures
// Args and keeps the session lock alive through generation, but deliberately
// leaves world-format files (level.dat, region layout, etc.) to the host backend.
struct Session
{
	bool created = false;
	geographic::LLBBox llbbox;
	cartesian::XZBBoxRect xzbbox;
	std::shared_ptr<world_utils::SessionLock> lock;
};

std::optional<Session> prepare(const std::filesystem::path &world_dir,
		const geographic::LLBBox &requested, Args &args, const std::string &arnis_version,
		std::string *error = nullptr);

bool record_area(const RunContext &run, const geographic::LLBBox &llbbox,
		const cartesian::XZBBox &xzbbox, std::optional<ElevationAffine> elevation,
		const std::optional<std::filesystem::path> &preview,
		const std::string &arnis_version, std::string *error = nullptr);
// Records a tile generated by an embedding/live host, assigning the next area id
// and moving its optional preview into the world's managed preview directory.
// As with record_area, the host must serialize writes to a world's manifest.
bool record_live_tile(const std::filesystem::path &world_dir,
		const geographic::LLBBox &llbbox, const cartesian::XZBBox &xzbbox,
		const std::optional<std::filesystem::path> &preview,
		const std::string &arnis_version, std::string *error = nullptr);
bool record_job(const std::filesystem::path &world_dir, const std::string &name,
		const std::optional<std::vector<std::string>> &settings,
		const std::optional<std::array<double, 4>> &bbox, std::uint32_t done,
		std::uint32_t total, bool finished, std::string *error = nullptr);
bool record_map_item(const std::filesystem::path &world_dir, std::int32_t map_id,
		std::string *error = nullptr);
bool remember_elevation(const RunContext &run, const ElevationAffine &elevation,
		std::string *error = nullptr);
// Apply --world-border around the full recorded extent, persisting the choice
// so future areas widen it even when the flag is omitted.
void apply_world_border(const std::filesystem::path &world_dir, int min_x, int min_z,
		int max_x, int max_z);
}
