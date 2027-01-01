#pragma once
#include <array>
#include <optional>
#include <functional>
#include <string_view>
#include <utility>
#include <unordered_map>
#include <unordered_set>
#include <vector>
#include "../../../arnis_adapter.h"
#include "../building_values.h"
#include "../floodfill_cache.h"
#include "../fm_rail_passages.h"
#include "building_facade.h"

namespace arnis
{

namespace building_eras
{
class EraIndex;
}

namespace bridges
{
class BridgeSurfaceMap;
}

namespace interior_uses
{
class InteriorUseIndex;
}
class ChaCha8Rng;

namespace buildings
{

using NeighbourHeights = std::unordered_map<std::uint64_t, std::vector<double>>;
using InsetPlan = std::unordered_map<std::uint64_t, std::optional<std::vector<bool>>>;

// Shared mapped-neighbour wall tops used to decide where party facades may
// open above a shorter attached building. Built once from the complete input
// element set before any building is rendered.
class PartyTops
{
	struct Ring
	{
		std::vector<std::pair<int, int>> nodes;
		std::array<int, 4> bounds{};
		int top{};
		int walls{};
		std::array<std::uint64_t, 2> owners{};
		bool outbuilding{false};
		bool canopy{false};
	};
	std::vector<Ring> rings_;
	std::vector<std::pair<std::int64_t, std::uint32_t>> index_;
	std::vector<const Ring *> rings_at(int x, int z, std::uint64_t own) const;

public:
	double window_share{0.6};
	static PartyTops build(const std::vector<ProcessedElement> &elements,
			const CoordinateBitmap &footprints,
			const std::function<bool(std::string_view, std::uint64_t)> &replaced,
			double scale, double window_share);
	std::optional<int> top_at(int x, int z, std::uint64_t own) const;
	std::optional<int> walls_at(int x, int z, std::uint64_t own) const;
	std::optional<int> own_walls(int x, int z, std::uint64_t own) const;
	bool outbuildings_at(int x, int z, std::uint64_t own, std::optional<int> own_walls,
			double scale) const;
};

NeighbourHeights tagged_neighbour_heights(
		const std::vector<ProcessedElement> &elements, double scale);
InsetPlan plan_attached_steps(const std::vector<ProcessedElement> &elements,
		const FloodFillCache &cache, const CoordinateBitmap &footprints, double scale);

// Shared underground predicate used by building generation and blueprint
// outlines, matching Rust's is_underground_building helper.
bool is_underground_building(const tags_t &tags);
void mark_levels_around(
		std::vector<ProcessedElement> &elements, double scale, bool pieces);

enum class BuildingCondition
{
	Normal,
	Construction,
	Disused,
	Abandoned,
	Ruined
};

enum class WallDepthStyle
{
	None,
	SubtlePilasters,
	ModernPillars,
	InstitutionalBands,
	IndustrialBeams,
	HistoricOrnate,
	ReligiousButtress,
	SkyscraperFins,
	GlassCurtain
};

enum class DetailTier
{
	Minimal,
	Standard,
	Enhanced,
	Landmark
};

enum class BuildingCategory
{
	Residential,
	House,
	Farm,
	Commercial,
	Office,
	Hotel,
	Industrial,
	Warehouse,
	School,
	Hospital,
	Religious,
	TallBuilding,
	GlassySkyscraper,
	GlassCornerSkyscraper,
	GridSkyscraper,
	ContemporarySkyscraper,
	ModernSkyscraper,
	MasonrySkyscraper,
	Historic,
	Tower,
	Garage,
	Shed,
	Greenhouse,
	Default
};

enum class ArchEra
{
	Unknown,
	HistoricOrnate,
	TraditionalPreWar,
	PostWarPanel,
	Contemporary
};

struct HolePolygon
{
	ProcessedWay way;
	bool add_walls{true};
};

struct HeightHint
{
	std::optional<double> height_m;
	std::optional<double> levels;
};

// Highest wall/roof point this generator can produce above the footprint.
// Used by elevation fitting for Overture hints before block placement.
std::optional<double> mapped_top_m(
		const tags_t &tags, HeightHint hint, double width_m, double length_m);
// Rust counterpart used by terrain fitting to avoid treating a short wall as
// a tall building just because the roof may grow with a very wide footprint.
std::optional<std::pair<double, bool>> mapped_walls_m(
		const tags_t &tags, HeightHint hint);
std::optional<Block> houseboat_wall_from_tags(const ProcessedWay &way, ChaCha8Rng &rng);
std::optional<Block> houseboat_roof_from_tags(const ProcessedWay &way, ChaCha8Rng &rng);

// Return the clipped, merged outer rings with the same synthetic IDs used by
// relation building generation. Consumers that attach per-wall metadata must
// project against these exact generated ways.
std::vector<ProcessedWay> facade_outer_rings(
		const ProcessedRelation &relation, const XZBBox &xzbbox);

void generate_building_from_relation(
		WorldEditor &editor, const ProcessedRelation &relation, const Args &args);
void generate_building_from_relation(WorldEditor &editor,
		const ProcessedRelation &relation, const Args &args,
		const FloodFillCache &flood_fill_cache, const XZBBox &xzbbox,
		const CoordinateBitmap &building_passages,
		const interior_uses::InteriorUseIndex *interior_index = nullptr,
		const RoadMaskBitmap *road_mask = nullptr,
		const BuildingFootprintBitmap *building_footprints = nullptr,
		const std::unordered_map<std::uint64_t, std::vector<std::uint64_t>>
				*group_members = nullptr,
		const railways::RailPassages *rail_passages = nullptr,
		const PartyTops *party_tops = nullptr,
		const std::unordered_map<std::uint64_t, std::uint64_t> *relation_part_groups =
				nullptr,
		const building_eras::EraIndex *era_index = nullptr,
		const std::vector<building_values::EntryReliefAsset> *entry_reliefs = nullptr,
		const building_facade::StreetRanks *street_ranks = nullptr);
std::optional<building_facade::FacadeAnchor> generate_buildings(WorldEditor *editor,
		const ProcessedWay &element, const Args &args,
		const std::optional<int> &relation_levels);
std::optional<building_facade::FacadeAnchor> generate_buildings(WorldEditor *editor,
		ProcessedWay element, const Args &args, const std::optional<int> &relation_levels,
		const FloodFillCache &flood_fill_cache, const CoordinateBitmap &building_passages,
		const std::vector<HolePolygon> *hole_polygons = nullptr,
		std::optional<std::uint64_t> style_seed = std::nullopt,
		const CoordinateBitmap *road_mask = nullptr,
		const CoordinateBitmap *building_footprints = nullptr,
		const std::unordered_map<std::uint64_t, std::vector<std::uint64_t>>
				*group_members = nullptr,
		const interior_uses::InteriorUseIndex *interior_index = nullptr,
		const railways::RailPassages *rail_passages = nullptr,
		const NeighbourHeights *neighbour_heights = nullptr,
		const InsetPlan *inset_plan = nullptr, const PartyTops *party_tops = nullptr,
		const building_eras::EraIndex *era_index = nullptr,
		const std::vector<building_values::EntryReliefAsset> *entry_reliefs = nullptr,
		const bridges::BridgeSurfaceMap *bridge_surface = nullptr,
		const building_facade::StreetRanks *street_ranks = nullptr);
}
}
