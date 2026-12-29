#pragma once

#include <vector>
#include <unordered_map>
#include <memory>
#include <chrono>
#include <cassert>
#include <optional>
#include <mutex>
#include <unordered_map>
#include <functional>
#include <utility>
#include <string_view>

#include "mapgen/earth/arnis_adapter.h"
#include "osm_parser.h"
#include "fm_xz_bbox_shape.h"

/// Simple bounding box structure for defining world bounds
struct XZBBox
{
	int32_t min_x_;
	int32_t min_z_;
	int32_t max_x_;
	int32_t max_z_;
	std::shared_ptr<const arnis::XZBBoxShape> outline_;

	XZBBox(int32_t min_x, int32_t min_z, int32_t max_x, int32_t max_z) :
			min_x_(min_x), min_z_(min_z), max_x_(max_x), max_z_(max_z)
	{
	}

	int32_t min_x() const { return min_x_; }
	int32_t min_z() const { return min_z_; }
	int32_t max_x() const { return max_x_; }
	int32_t max_z() const { return max_z_; }
	bool contains(int32_t x, int32_t z) const
	{
		return x >= min_x_ && x <= max_x_ && z >= min_z_ && z <= max_z_ &&
			   (!outline_ || outline_->contains(x, z));
	}
	bool covers(int32_t min_x, int32_t min_z, int32_t max_x, int32_t max_z) const
	{
		if (min_x < min_x_ || min_z < min_z_ || max_x > max_x_ || max_z > max_z_)
			return false;
		return !outline_ || outline_->covers(min_x, min_z, max_x, max_z);
	}
	bool touches(int32_t min_x, int32_t min_z, int32_t max_x, int32_t max_z) const
	{
		if (!outline_)
			return min_x <= max_x_ && max_x >= min_x_ && min_z <= max_z_ &&
				   max_z >= min_z_;
		return outline_->touches(min_x, min_z, max_x, max_z);
	}
	XZBBox with_outline(std::shared_ptr<const arnis::XZBBoxShape> shape) const
	{
		XZBBox result(*this);
		result.outline_ = std::move(shape);
		return result;
	}
	const std::shared_ptr<const arnis::XZBBoxShape> &outline() const { return outline_; }
	template <typename Point>
	bool contains(const Point &point) const
	{
		return contains(point.x, point.z);
	}
};

namespace arnis
{

bool is_sealed_leisure_surface(std::string_view leisure_type);

/// A memory-efficient bitmap for storing coordinates.
///
/// Instead of storing each coordinate individually (~24 bytes per entry in a HashSet),
/// this uses 1 bit per coordinate in the world bounds, reducing memory usage by ~200x.
class CoordinateBitmap
{
private:
	/// The bitmap data, where each bit represents one (x, z) coordinate
	std::vector<uint8_t> bits_;
	/// Minimum x coordinate (offset for indexing)
	int32_t min_x_;
	/// Minimum z coordinate (offset for indexing)
	int32_t min_z_;
	/// Width of the world (max_x - min_x + 1)
	size_t width_;
	/// Height of the world (max_z - min_z + 1)
	size_t height_;
	/// Number of coordinates marked
	size_t count_;

public:
	CoordinateBitmap() : min_x_(0), min_z_(0), width_(0), height_(0), count_(0) {}

	/// Creates a new empty bitmap covering the given world bounds.
	CoordinateBitmap(const XZBBox &xzbbox);

	static CoordinateBitmap new_empty() { return CoordinateBitmap(); }

	/// Sets a coordinate.
	void set(int32_t x, int32_t z);
	/// Marks a collection of coordinates.
	void set_points(const std::vector<std::pair<std::int32_t, std::int32_t>> &points);

	/// Clears a coordinate, keeping the population count consistent.
	void clear(int32_t x, int32_t z);

	/// Checks if a coordinate is set.
	bool contains(int32_t x, int32_t z) const;
	/// Whether a coordinate lies in the bitmap's covered area, whether set or not.
	bool in_bounds(int32_t x, int32_t z) const;
	/// Checks whether any marked coordinate intersects an inclusive rectangle.
	bool any_in(int32_t min_x, int32_t min_z, int32_t max_x, int32_t max_z) const;
	/// Marks every coordinate in another bitmap with the same bounds.
	void union_with(const CoordinateBitmap &other)
	{
		if (other.is_empty())
			return;
		if (bits_.empty()) {
			*this = other;
			return;
		}
		assert(min_x_ == other.min_x_ && min_z_ == other.min_z_ &&
				width_ == other.width_ && "bitmaps over different bounds");
		for (std::size_t i = 0; i < std::min(bits_.size(), other.bits_.size()); ++i)
			bits_[i] |= other.bits_[i];
		count_ = 0;
		for (const auto byte : bits_)
			count_ += static_cast<std::size_t>(__builtin_popcount(byte));
	}
	bool is_unset_in_bounds(int32_t x, int32_t z) const;

	/// Returns true if no coordinates are marked.
	bool is_empty() const { return count_ == 0; }

	/// Returns the number of coordinates that are set.
	size_t count() const { return count_; }

	/// Counts how many coordinates from the given container are set in this bitmap.
	template <typename Container>
	size_t count_contained(const Container &coords) const
	{
		size_t result = 0;
		for (const auto &coord : coords) {
			if (contains(coord.first, coord.second)) {
				++result;
			}
		}
		return result;
	}

	/// Counts the number of set bits in a rectangular range.
	///
	/// Returns (urban_count, total_count) for the given range.
	std::pair<size_t, size_t> count_in_range(
			int32_t min_x, int32_t min_z, int32_t max_x, int32_t max_z) const;
};

/// Type alias for building footprint bitmap (for backwards compatibility).
using BuildingFootprintBitmap = CoordinateBitmap;
using RoadMaskBitmap = CoordinateBitmap;
using SealedSurfaceBitmap = CoordinateBitmap;
using FloodFillResult = std::shared_ptr<const std::vector<std::pair<int32_t, int32_t>>>;

/// Relation inner rings and their projected bounds, reused for each outer member.
class InnerRings
{
public:
	struct Entry
	{
		const ProcessedWay *way{};
		int32_t min_x{}, min_z{}, max_x{}, max_z{};
	};
	std::vector<Entry> rings;
	explicit InnerRings(const ProcessedRelation &relation);
};

/// Fill cells of inner rings and their outlines. A hole's outline is retained
/// for surface fill but prevents the outer ring edge from crossing it.
class Holes
{
public:
	CoordinateBitmap cells;
	CoordinateBitmap edges;
	Holes(CoordinateBitmap cells_, CoordinateBitmap edges_) :
			cells(std::move(cells_)), edges(std::move(edges_))
	{
	}
	bool contains(int32_t x, int32_t z) const { return cells.contains(x, z); }
	bool covers(int32_t x, int32_t z) const
	{
		return cells.contains(x, z) || edges.contains(x, z);
	}
};

bool in_hole(const Holes *holes, int32_t x, int32_t z);
bool edge_in_hole(const Holes *holes, int32_t x, int32_t z);
std::vector<std::pair<int32_t, int32_t>> without_holes(
		const std::vector<std::pair<int32_t, int32_t>> &cells, const Holes *holes);
FloodFillResult without_holes(const FloodFillResult &cells, const Holes *holes);

/// Mapped water columns and their margin that measured trees must keep clear.
/// Mirrors Rust floodfill_cache::collect_tree_keep_clear.
std::optional<CoordinateBitmap> collect_tree_keep_clear(
		const std::vector<ProcessedElement> &elements, const XZBBox &bbox, double scale,
		std::optional<int> channel_width_cap = std::nullopt, int margin = 0,
		const std::function<std::vector<std::pair<int32_t, int32_t>>(
				const tags_t &, int, int)> &point_fountain_columns = {});

// A closed ring whose bounding box exceeds the bitmap-fill cap.  Consumers
// distinguish this deliberate refusal from an open way or a thin ring with no
// interior, so they do not paint an orphan outline around untouched ground.
bool is_oversized_ring(const ProcessedWay &way);
/// Rust-equivalent classification shared by area processors that need to
/// preserve mapped paved/leisure surfaces from being overwritten.
bool is_sealed_surface_way(const ProcessedWay &way);

// Closed, clipped relation member rings after joining split way segments.
std::vector<std::vector<ProcessedNode>> relation_rings(
		const ProcessedRelation &relation, ProcessedMemberRole role, const XZBBox &bbox);

/// Forward declaration
class FloodFillCache;

/// A cache of pre-computed flood fill results, keyed by element ID.
class FloodFillCache
{
private:
	struct CachedFill
	{
		mutable std::mutex mutex;
		FloodFillResult result;
		std::vector<std::pair<int32_t, int32_t>> ring;
		bool released{false};
		explicit CachedFill(std::vector<std::pair<int32_t, int32_t>> points) :
				ring(std::move(points))
		{
		}
	};

	/// Registered rings and their lazily materialized fills, keyed by element ID.
	mutable std::unordered_map<uint64_t, std::shared_ptr<CachedFill>> way_cache;
	mutable std::mutex way_cache_mutex;
	bool retain_entries_{false};
	std::optional<std::chrono::milliseconds> timeout_;
	std::shared_ptr<CachedFill> find_cached_fill(uint64_t way_id) const;

	/// Determines if a way element needs flood fill based on its tags.
	static bool way_needs_flood_fill(const ProcessedWay &way);
	static bool fill_goes_unread(const ProcessedWay &way);
	static bool is_waterfront(const std::unordered_map<std::string, std::string> &tags);

	/// Computes the centroid of a set of coordinates.
	static std::optional<std::pair<int32_t, int32_t>> compute_centroid(
			const std::vector<std::pair<int32_t, int32_t>> &coords);

public:
	/// Creates an empty cache.
	FloodFillCache() = default;
	CoordinateBitmap collect_water_areas(
			const std::vector<ProcessedElement> &elements, const XZBBox &xzbbox) const;
	CoordinateBitmap collect_kerb_blockers(
			const std::vector<ProcessedElement> &elements, const XZBBox &xzbbox) const;
	std::optional<SealedSurfaceBitmap> collect_sealed_surfaces(
			const std::vector<ProcessedElement> &elements,
			const RoadMaskBitmap &roads) const;
	FloodFillCache(const FloodFillCache &) = delete;
	FloodFillCache &operator=(const FloodFillCache &) = delete;
	FloodFillCache(FloodFillCache &&other) noexcept;
	FloodFillCache &operator=(FloodFillCache &&other) noexcept;

	/// Registers rings whose handlers need fills; coordinate fills are built on first read.
	static FloodFillCache precompute(const std::vector<ProcessedElement> &elements,
			const std::optional<std::chrono::milliseconds> &timeout);

	/// Gets cached flood fill result for a way, or computes it if not cached.
	std::shared_ptr<const std::vector<std::pair<int32_t, int32_t>>> get_cached(
			uint64_t way_id) const;
	/// Materializes a fill without retaining it in the cache when not already cached.
	FloodFillResult transient_fill(uint64_t way_id) const;
	bool contains(uint64_t way_id) const;
	void release(uint64_t way_id) const;

	/// Keeps precomputed entries after a generation pass. Cached Earth extracts
	/// use this because the same horizontal area is rendered by many Y chunks.
	void retain_entries() { retain_entries_ = true; }

	/// Releases all filled-cell vectors while retaining the cache object.
	void clear();

	/// Gets cached flood fill result for a way, or computes it if not cached.
	FloodFillResult get_or_compute(const ProcessedWay &way,
			const std::optional<std::chrono::milliseconds> &timeout) const;
	std::optional<Holes> holes_in(const ProcessedWay &outer, const InnerRings &inners,
			const std::optional<std::chrono::milliseconds> &timeout) const;

	/// Gets cached flood fill result for a ProcessedElement (Way only).
	/// For Nodes/Relations, returns empty vec.
	FloodFillResult get_or_compute_element(const ProcessedElement &element,
			const std::optional<std::chrono::milliseconds> &timeout) const;

	/// Collects all building footprint coordinates from the pre-computed cache.
	BuildingFootprintBitmap collect_building_footprints(
			const std::vector<ProcessedElement> &elements, const XZBBox &xzbbox) const;
	/// Collects all footprints and, separately, footprints whose walls reach grade.
	std::pair<BuildingFootprintBitmap, BuildingFootprintBitmap>
	collect_building_and_wall_footprints(
			const std::vector<ProcessedElement> &elements, const XZBBox &xzbbox) const;

	/// Collects centroids of all buildings from the pre-computed cache.
	std::vector<std::pair<int32_t, int32_t>> collect_building_centroids(
			const std::vector<ProcessedElement> &elements) const;

	/// Removes a way's cached flood fill result, freeing memory.
	void remove_way(uint64_t way_id);

	/// Removes all cached flood fill results for ways in a relation.
	void remove_relation_ways(const std::vector<uint64_t> &way_ids);
};

/// Configures the global thread pool with a CPU usage cap.
void configure_thread_pool(double cpu_fraction);

} // namespace arnis
