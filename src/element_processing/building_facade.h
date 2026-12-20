#pragma once

#include "../floodfill_cache.h"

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

struct PointHash
{
	std::size_t operator()(const std::pair<int, int> &point) const noexcept;
};
using PointSet = std::unordered_set<std::pair<int, int>, PointHash>;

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
	PointSet sun_columns_;

public:
	std::vector<std::optional<SegmentFacade>> segments;
	PointSet door_columns;
	std::optional<std::size_t> front_segment;
	std::optional<CornerPlan> corner;
	bool has_any_street{false};

	static FacadePlan empty();
	bool is_party(int x, int z) const;
	bool party_throughout(int x, int z) const;
	bool party_at(int x, int z, int y, int start_y, int cycle) const;
	int party_top(int x, int z) const;
	bool is_party(int x, int z, int normal_x, int normal_z) const;
	bool is_street(int x, int z) const;
	bool is_balcony_front(int x, int z) const;
	bool has_sun_front() const { return !sun_columns_.empty(); }
	void set_sun_columns(PointSet columns) { sun_columns_ = std::move(columns); }
	bool is_door(int x, int z) const;
	void mark_door_column(int x, int z);
	void add_party_column(int x, int z, int normal_x, int normal_z, int party_top);
	void add_street_column(int x, int z);
};

FacadePlan compute_facade_plan(const ProcessedWay &element,
		const BuildingContext &context, double scale, const PointSet &own_cells);
FacadePlan compute_stepped_facade_plan(const ProcessedWay &element,
		const BuildingContext &context, double scale, const PointSet &own_cells,
		int inset);
}
