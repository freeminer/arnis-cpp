#pragma once

#include "../floodfill_cache.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace arnis::interior_uses
{
class InteriorUseIndex;
}
namespace arnis::buildings
{
class PartyTops;
}

namespace arnis::building_facade
{
inline constexpr std::size_t MIN_FACADE_FOOTPRINT = 12;

enum class RowRoad : std::uint8_t
{
	Local,
	Main,
	Major
};
enum class RowFrontage : std::uint8_t
{
	Unknown,
	Homes,
	Through,
	Main
};

struct RowRunInfo
{
	std::optional<std::uint64_t> street;
	std::uint64_t run{};
	std::uint64_t cluster{};
	std::uint32_t slot{};
	RowRoad road{RowRoad::Local};
	RowFrontage frontage{RowFrontage::Unknown};
};

struct PointHash
{
	std::size_t operator()(const std::pair<int, int> &point) const noexcept;
};
using PointSet = std::unordered_set<std::pair<int, int>, PointHash>;

// Sparse 64x64 bit tiles keep the precomputed facade street context cheap for
// large extracts while allowing constant-time cell lookups during planning.
class StreetRanks
{
	struct TileBits
	{
		std::array<std::uint64_t, 64> rows{};
	};
	using TileMap = std::unordered_map<std::pair<int, int>, TileBits, PointHash>;
	TileMap fronts_;
	TileMap major_fronts_;
	TileMap backs_;
	std::unordered_map<std::uint64_t, RowRunInfo> row_runs_;
	std::unordered_map<std::pair<int, int>, std::vector<std::pair<int, int>>, PointHash>
			drive_ends_;
	static void set_span(TileMap &tiles, int x0, int x1, int z);
	static bool contains(const TileMap &tiles, int x, int z);
	static void stamp_line(TileMap &tiles, const ProcessedWay &way, int radius);
	static void fill_ring(TileMap &tiles, const ProcessedWay &way);

public:
	static StreetRanks build(const std::vector<ProcessedElement> &elements,
			const XZBBox &xzbbox, double scale, bool one_world = false);
	bool is_front(int x, int z) const { return contains(fronts_, x, z); }
	bool is_major_front(int x, int z) const { return contains(major_fronts_, x, z); }
	std::optional<RowRunInfo> row_run(std::uint64_t way_id) const;
	std::optional<std::uint64_t> row_run_seed(std::uint64_t way_id) const;
	std::uint8_t rank(int x, int z) const;
	std::vector<std::pair<int, int>> drive_ends_in(int x0, int z0, int x1, int z1) const;
	void set_row_run(std::uint64_t way_id, RowRunInfo run)
	{
		row_runs_[way_id] = std::move(run);
	}
};

// Which part of a planned facade bay occupies one wall column. Keep the
// unplanned lattice distinct from solid end and inter-window piers: callers
// can fall back to the world-aligned rhythm only for the former.
struct BaySlot
{
	enum class Kind
	{
		Lattice,
		End,
		Pier,
		Window
	};

	Kind kind{Kind::Lattice};
	int k{0};
	int width{0};
	int bay{0};

	bool is_window() const { return kind == Kind::Window; }
	bool is_wide_window() const { return is_window() && width >= 2; }
};

struct ColumnFacade
{
	int wall_u{0};
	bool party{false};
	int party_top{std::numeric_limits<int>::max()};
	bool street{true};
	bool corner{false};
	BaySlot slot{};
	BaySlot shop{};
	bool party_at(int y, int start_y, int cycle) const;
	bool party_throughout() const;
};

struct BuildingContext
{
	const FloodFillCache &flood_fill_cache;
	const CoordinateBitmap &building_passages;
	const CoordinateBitmap &road_mask;
	const CoordinateBitmap &building_footprints;
	const std::unordered_map<std::uint64_t, std::vector<std::uint64_t>> &group_members;
	const arnis::interior_uses::InteriorUseIndex &interior_uses;
	const arnis::buildings::PartyTops *party_tops{nullptr};
	const StreetRanks *streets{nullptr};
};

enum class FacadeClass
{
	Street,
	Rear,
	Party,
	Open
};

struct SegmentFacade
{
	FacadeClass facade_class{FacadeClass::Open};
	std::optional<int> road_dist;
	std::pair<int, int> normal;
	std::pair<int, int> tangent;
	int len{0};
	std::optional<int> way_dist;
	std::uint8_t rank{0};
};

struct CornerPlan
{
	std::pair<int, int> vertex;
	std::size_t seg_a{0};
	std::size_t seg_b{0};
};

struct FacadeAnchor
{
	int x{0};
	int z{0};
	std::pair<int, int> normal;
	int fascia_y{0};
	int number_y{0};
	std::optional<std::pair<int, int>> door;
};

class FacadePlan
{
	PointSet party_columns_;
	std::unordered_map<std::pair<int, int>, int, PointHash> party_tops_;
	std::unordered_map<std::pair<int, int>, PointSet, PointHash>
			directional_party_columns_;
	PointSet street_columns_;
	PointSet front_columns_;
	PointSet sun_columns_;
	std::unordered_map<std::pair<int, int>, PointSet, PointHash> door_bay_columns_;

public:
	std::vector<std::optional<SegmentFacade>> segments;
	PointSet door_columns;
	std::optional<std::size_t> front_segment;
	std::optional<std::size_t> ridge_front;
	std::optional<CornerPlan> corner;
	bool has_any_street{false};

	static FacadePlan empty();
	bool is_party(int x, int z) const;
	bool party_throughout(int x, int z) const;
	bool party_at(int x, int z, int y, int start_y, int cycle) const;
	int party_top(int x, int z) const;
	bool is_party(int x, int z, int normal_x, int normal_z) const;
	bool is_street(int x, int z) const;
	bool is_front(int x, int z) const;
	bool is_balcony_front(int x, int z) const;
	bool has_sun_front() const { return !sun_columns_.empty(); }
	void set_sun_columns(PointSet columns) { sun_columns_ = std::move(columns); }
	bool is_door(int x, int z) const;
	bool is_door_bay(int x, int z, int normal_x, int normal_z) const;
	void mark_door_bay(int x, int z, int normal_x, int normal_z);
	void mark_door_column(int x, int z);
	void mark_front_column(int x, int z) { front_columns_.insert({x, z}); }
	void take_driveway_front(const ProcessedWay &element, const BuildingContext &context);
	void keep_shop_sides(const ProcessedWay &element,
			const std::vector<std::pair<int, int>> &points, int reach);
	void add_party_column(int x, int z, int normal_x, int normal_z, int party_top);
	void add_street_column(int x, int z);
};

FacadePlan compute_facade_plan(const ProcessedWay &element,
		const BuildingContext &context, double scale, const PointSet &own_cells);
FacadePlan compute_stepped_facade_plan(const ProcessedWay &element,
		const BuildingContext &context, double scale, const PointSet &own_cells,
		int inset);
}
