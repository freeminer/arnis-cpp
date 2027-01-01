#pragma once

#include <cstddef>
#include <optional>
#include <memory>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "../../../arnis_adapter.h"
#include "../floodfill_cache.h"
#include "bridge_styles.h"
#include "bridge_towers.h"

#include <memory>

namespace arnis::bridge_decks
{
struct DeckParts;
}

namespace arnis::bridges
{
inline constexpr int ARCH_MIN_CLEARANCE = 8;

class BridgeSurfaceMap;
}

namespace arnis::railways
{
extern const int RAIL_BRIDGE_FLAT_CLEARANCE;
extern const int RAIL_BRIDGE_DIP_THRESHOLD;
extern const int RAIL_DECK_HALF_WIDTH;
extern const int RAIL_DECK_GAP_FILL;
bool renders_as_rail_bridge(const ProcessedWay &way);
std::vector<std::pair<int, int>> build_smoothed_centerline(const ProcessedWay &way);
std::vector<int> rail_bridge_profile(const std::vector<int> &terrain, int level,
		bool start_internal, bool end_internal);
std::vector<std::pair<std::pair<int, int>, int>> rail_deck_footprint(
		const bridges::BridgeSurfaceMap &surface, const ProcessedWay &way,
		const std::vector<int> &ys);
}

namespace arnis::highways
{
struct HighwayConnectivity;
}

namespace arnis::bridges
{

enum class RailDeckKind
{
	Level,
	Carried,
};

struct RailDeckInfo
{
	RailDeckKind kind = RailDeckKind::Level;
	int level_y = 0;
	std::vector<int> ys;
	// Per centerline cell, a mapped cable span carries the track from above.
	std::vector<bool> hung;
	bool start_is_boundary = true;
	bool end_is_boundary = true;
};

enum class DeckDesign
{
	Motorway,
	Road,
	Foot,
	Glass,
	Stone,
	Brick,
	Timber,
	Boardwalk,
	Covered,
};

struct BridgeMemberInfo
{
	int deck_y = 0;
	std::size_t structure_id = 0;
	bridge_styles::BridgeStyle style = bridge_styles::BridgeStyle::Beam;
	DeckDesign deck_design = DeckDesign::Road;
	bool lit = false;
	std::optional<std::pair<std::pair<float, float>, std::pair<float, float>>>
			structure_axis;
	bool start_is_group_boundary = true;
	bool end_is_group_boundary = true;
	std::optional<int> start_internal_ramp;
	std::optional<int> end_internal_ramp;
	std::optional<std::size_t> module_idx;
	int module_half_width = 0;
	bool covered_by_wider = false;
	std::vector<int> ys;
	// Traffic on a covered way follows the wider deck above it.
	std::vector<int> carried_ys;
	std::optional<std::vector<std::pair<int, int>>> cable_pylons;
	std::shared_ptr<const bridge_towers::CableSpan> cable_span;

	int y_at(std::size_t tds, std::size_t total_bresenham, std::size_t ramp_length) const;
	int drive_y_at(std::size_t tds) const;
};

std::vector<std::pair<int, int>> way_cells(const ProcessedWay &way);

struct BridgeRampInfo
{
	struct Fork
	{
		std::pair<int, int> foot;
		std::pair<float, float> normal;
		std::pair<float, float> ramp;
		std::pair<float, float> road;
		float length{};
		float half{};
	};

	std::vector<int> ys;
	std::optional<Fork> fork;
	int y_at(std::size_t tds) const;
	bool beside_road(int x, int z) const;
	float rail_distance(int x, int z, float px, float pz, float full) const;
	bool blocks_lane(int x, int z) const;
};

class BridgeStructureMap
{
public:
	static BridgeStructureMap build(const std::vector<ProcessedElement> &elements,
			const WorldEditor &editor, double scale = 1.0);
	static BridgeStructureMap build(const std::vector<ProcessedElement> &elements,
			const WorldEditor &editor, const bridge_styles::BridgeOutlineIndex &outlines,
			double scale = 1.0);
	static BridgeStructureMap build(const std::vector<ProcessedElement> &elements,
			const WorldEditor &editor, const highways::HighwayConnectivity &connectivity,
			const bridge_styles::BridgeOutlineIndex &outlines, double scale = 1.0);

	const BridgeMemberInfo *lookup_member(std::uint64_t way_id) const;
	const BridgeRampInfo *lookup_ramp(std::uint64_t way_id) const;
	const std::unordered_map<std::uint64_t, std::optional<std::uint64_t>> &
	fork_arms() const
	{
		return fork_arms_;
	}
	const RailDeckInfo *rail_deck(std::uint64_t way_id) const;
	std::optional<int> landing_y(int x, int z) const;

private:
	struct LandingHash
	{
		std::size_t operator()(const std::pair<int, int> &p) const noexcept
		{
			return std::hash<std::uint64_t>{}(
					(static_cast<std::uint64_t>(static_cast<std::uint32_t>(p.first))
							<< 32) |
					static_cast<std::uint32_t>(p.second));
		}
	};
	std::unordered_map<std::uint64_t, BridgeMemberInfo> members_;
	std::unordered_map<std::uint64_t, BridgeRampInfo> ramps_;
	std::unordered_map<std::uint64_t, std::optional<std::uint64_t>> fork_arms_;
	std::unordered_map<std::uint64_t, RailDeckInfo> rail_decks_;
	std::unordered_map<std::pair<int, int>, int, LandingHash> landings_;
};

class BridgeSurfaceMap
{
public:
	static BridgeSurfaceMap build(const std::vector<ProcessedElement> &elements,
			const BridgeStructureMap &structures, double scale,
			const WorldEditor *editor = nullptr);

	std::optional<int> deck_y_at(int x, int z) const;
	// Lowest and highest structural surface of the lane deck at a cell. Rail-only
	// decks and the fill between separate lanes are not part of this span.
	std::optional<std::pair<int, int>> lane_span_at(int x, int z) const;
	std::optional<int> rail_deck_at(int x, int z) const;
	std::optional<int> curb_at(int x, int z) const;
	std::optional<int> fill_at(int x, int z) const;
	std::optional<std::pair<std::pair<int, int>, int>> nearest_deck_cell(
			int x, int z, int radius) const;
	std::optional<std::pair<std::pair<int, int>, int>> nearest_railing(
			int x, int z, int radius) const;
	std::optional<int> nearby_deck_y(int x, int z, int radius) const;
	bool deck_near(int x, int z, int y, int tolerance) const;
	bool rail_deck_near(int x, int z, int y, int tolerance) const;
	std::optional<std::pair<std::uint64_t, int>> rail_track_at(int x, int z) const;
	// Barrier placement queries road-deck cells via nearby_deck_y; rail-only
	// shelter footprints must not make this road-deck map appear non-empty.
	bool is_empty() const { return deck_y_.empty(); }
	bool support_blocked(int x, int z, int deck_y) const;
	std::optional<int> supported_top(
			const WorldEditor &editor, int x, int z, int radius) const;
	bool contains(int x, int z) const { return deck_y_at(x, z).has_value(); }
	// Rust water-carving contract: a deck clears the water only when its lowest
	// structural block (including girders) is above the water surface.
	bool deck_clears(int x, int z, int water_y) const;
	bool over_grade_way(int x, int z) const;
	bool keeps_clear(int x, int z) const
	{
		return deck_y_.contains({x, z}) || railings_.contains({x, z});
	}
	const bridge_decks::DeckParts *parts_of(std::uint64_t way_id) const;
	void set_deck_parts(std::unordered_map<std::uint64_t,
			std::shared_ptr<const bridge_decks::DeckParts>>
					parts);

private:
	struct PairHash
	{
		std::size_t operator()(const std::pair<int, int> &p) const noexcept
		{
			return std::hash<long long>()((static_cast<long long>(p.first) << 32) ^
										  static_cast<unsigned long long>(p.second));
		}
	};
	std::unordered_map<std::pair<int, int>, int, PairHash> deck_y_;
	std::unordered_map<std::pair<int, int>, int, PairHash> deck_low_y_;
	std::unordered_map<std::pair<int, int>, int, PairHash> railings_;
	std::unordered_map<std::pair<int, int>, int, PairHash> rail_deck_y_;
	std::unordered_set<std::pair<int, int>, PairHash> fills_;
	std::unordered_map<std::pair<int, int>, std::pair<std::uint64_t, int>, PairHash>
			rail_tracks_;
	std::unordered_set<std::pair<int, int>, PairHash> grade_crossings_;
	std::unordered_map<std::uint64_t, std::shared_ptr<const bridge_decks::DeckParts>>
			deck_parts_;
};

bool is_bridge_way(const ProcessedWay &way);

}
