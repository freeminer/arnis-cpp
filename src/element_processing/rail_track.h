#pragma once

#include "../../../arnis_adapter.h"
#include "../coordinate_system/cartesian/xzbbox/xzbbox_enum.h"

#include <array>
#include <cstdint>
#include <functional>
#include <optional>
#include <tuple>
#include <unordered_map>
#include <utility>
#include <vector>

struct XZBBox;

namespace arnis
{
class CoordinateBitmap;
}

namespace arnis::railways
{

inline constexpr int RAIL_TUNNEL_DEPTH = 3;
inline constexpr int RAIL_TUNNEL_INTERIOR_HEIGHT = 4;
inline constexpr int RAIL_TUNNEL_FLOOR_DEPTH =
		RAIL_TUNNEL_DEPTH + RAIL_TUNNEL_INTERIOR_HEIGHT + 1;

enum class TrackLevel
{
	Surface,
	Tunnel
};

struct TrackEnd
{
	std::vector<std::pair<int, int>> beyond;
	std::optional<std::tuple<std::uint64_t, std::size_t, int>> into;
	bool owns = true;
	bool shared = false;
	bool meets_surface = false;
};

// Network-wide tunnel profile for one OSM way.  Keeping this in the shared rail
// graph makes a tunnel split over ways or generation tiles use one continuous grade.
struct TunnelBore
{
	std::vector<int> floors;
	std::vector<bool> open;
	std::vector<bool> shut;
	std::array<std::optional<int>, 2> beyond{};
};

std::optional<TrackLevel> track_level(const ProcessedWay &way);
// True only for tracks rendered at the terrain surface (not bridge decks or
// implicit/explicit rail tunnels). Shared by level-crossing planning.
bool is_at_grade_track(const ProcessedWay &way);
// Smoothed world-space raster of a way's rail centreline.
struct TrackCells
{
	std::vector<std::pair<int, int>> cells;
	std::vector<std::size_t> node_cells;
};
TrackCells track_cells(const ProcessedWay &way);

std::vector<bool> straight_cells(const std::vector<std::pair<int, int>> &cells,
		std::optional<std::pair<int, int>> before = std::nullopt,
		std::optional<std::pair<int, int>> after = std::nullopt);
std::vector<int> rail_profile(const std::vector<bool> &straight,
		const std::function<std::pair<int, int>(std::size_t)> &range,
		const std::function<double(std::size_t, int)> &cost, double step_cost);
std::vector<int> fit_rail_deck(const std::vector<std::pair<int, int>> &cells,
		const std::vector<int> &terrain, std::vector<int> heights,
		std::array<bool, 2> internal);
std::vector<Block> rail_shapes(const std::vector<std::pair<int, int>> &cells,
		const std::vector<int> &heights,
		std::optional<std::tuple<std::pair<int, int>, int>> before = std::nullopt,
		std::optional<std::tuple<std::pair<int, int>, int>> after = std::nullopt);

// Precomputed once over the complete OSM rail network. Keeping it immutable
// makes adjoining ways and independently processed generation tiles agree.
class RailJoins
{
public:
	using LevelFn = std::function<std::optional<TrackLevel>(const ProcessedWay &)>;
	static RailJoins build(
			const std::vector<ProcessedElement> &elements, const LevelFn &level);
	void set_laid_levels(std::unordered_map<std::uint64_t, TrackLevel> levels)
	{
		laid_levels_ = std::move(levels);
		laid_levels_ready_ = true;
	}
	bool has_laid_levels() const { return laid_levels_ready_; }
	std::optional<TrackLevel> laid_level(std::uint64_t way) const
	{
		const auto it = laid_levels_.find(way);
		return it == laid_levels_.end() ? std::nullopt
										: std::optional<TrackLevel>(it->second);
	}
	std::array<TrackEnd, 2> ends(std::uint64_t way) const;
	void set_tunnels(std::unordered_map<std::uint64_t, TunnelBore> tunnels)
	{
		tunnels_ = std::move(tunnels);
	}
	const TunnelBore *tunnel(std::uint64_t way) const
	{
		const auto it = tunnels_.find(way);
		return it == tunnels_.end() ? nullptr : &it->second;
	}
	void meet_at_edge_of(cartesian::XZBBox area) { area_ = std::move(area); }
	const cartesian::XZBBox *area() const { return area_ ? &*area_ : nullptr; }
	std::vector<std::array<std::size_t, 2>> edge_crossings(
			const std::vector<std::pair<int, int>> &cells) const;

private:
	std::unordered_map<std::uint64_t, std::array<TrackEnd, 2>> ends_;
	std::unordered_map<std::uint64_t, TrackLevel> laid_levels_;
	bool laid_levels_ready_ = false;
	std::unordered_map<std::uint64_t, TunnelBore> tunnels_;
	// The One World area whose independently generated neighbors must share
	// track levels across its boundary.
	std::optional<cartesian::XZBBox> area_;
};

std::optional<TrackLevel> level_in(const ProcessedWay &way, const RailJoins &joins);
std::unordered_map<std::uint64_t, TrackLevel> laid_levels(
		const std::vector<ProcessedElement> &elements, const WorldEditor &editor,
		const cartesian::XZBBox &area, double scale);
void add_tunnel_footprint(const std::vector<ProcessedElement> &elements,
		const RailJoins &joins, const ::XZBBox &xzbbox, CoordinateBitmap &footprint);

std::unordered_map<std::uint64_t, TunnelBore> plan_rail_tunnels(
		const std::vector<ProcessedElement> &elements, const WorldEditor &editor,
		const RailJoins &joins);

} // namespace arnis::railways
