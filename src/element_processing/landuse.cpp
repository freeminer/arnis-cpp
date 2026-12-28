#include <algorithm>
#include <array>
#include <cstdint>
#include <limits>
#include <string>
#include <utility>
#include <vector>
#include <optional>

#include "../args.h"
#include "../floodfill_cache.h"
#include "block_definitions.h"
#include "tree.h"
#include "bush.h"
#include "construction_site.h"
#include "highways.h"
#include "../osm_parser.h"
#include "world_editor.h"
#include "../deterministic_rng.h"
#include "../bresenham.h"
#include "../structures/structures.h"
#include "bridges.h"
#include "../ground_decoration.h"
#include "../ground_generation.h"
#include "../terrain_surface.h"
#include "../climate.h"
#include "../land_cover/land_cover.h"
#include "relation_area.h"
#include "landuse.h"
#include "way_segments.h"
#include "field_texture.h"
#include "greenhouses.h"
#include "plantations.h"
#include "allotments.h"
#include "cemetery.h"
#include "natural.h"

#include "../../../arnis_adapter.h"
#include "../../../arnis_ground.h"
namespace arnis
{

namespace landuse
{
bool ground_is_protected(WorldEditor &editor, int x, int z)
{
	static const std::vector<Block> protected_blocks{BLACK_CONCRETE, GRAY_CONCRETE_POWDER,
			CYAN_TERRACOTTA, GRAY_CONCRETE, LIGHT_GRAY_CONCRETE, WHITE_CONCRETE,
			DIRT_PATH, SMOOTH_STONE, WATER};
	return editor.surface_is_sealed(x, z) ||
		   editor.check_for_block(
				   x, 0, z, std::optional<std::vector<Block>>{protected_blocks});
}

namespace
{
struct GardenEdge
{
	double x1, z1, x2, z2;
};
using GardenSpan = std::pair<int, int>;
using GardenRing = std::vector<ProcessedNode>;

std::vector<GardenEdge> garden_edges(const GardenRing &ring)
{
	std::vector<GardenEdge> result;
	if (ring.size() < 2)
		return result;
	result.reserve(ring.size());
	for (std::size_t i = 0; i + 1 < ring.size(); ++i) {
		const auto &a = ring[i];
		const auto &b = ring[i + 1];
		if (a.z != b.z)
			result.push_back({double(a.x), double(a.z), double(b.x), double(b.z)});
	}
	const auto &first = ring.front();
	const auto &last = ring.back();
	if (first.z != last.z)
		result.push_back(
				{double(last.x), double(last.z), double(first.x), double(first.z)});
	return result;
}

std::vector<GardenSpan> garden_scanline(
		const std::vector<GardenEdge> &edges, int z, int min_x, int max_x)
{
	std::vector<double> crossings;
	for (const auto &edge : edges) {
		if ((edge.z1 > z) == (edge.z2 > z))
			continue;
		const double t = (z - edge.z1) / (edge.z2 - edge.z1);
		crossings.push_back(edge.x1 + t * (edge.x2 - edge.x1));
	}
	std::sort(crossings.begin(), crossings.end());
	std::vector<GardenSpan> spans;
	for (std::size_t i = 0; i + 1 < crossings.size(); i += 2) {
		const double left = std::ceil(crossings[i]);
		const double right = std::floor(crossings[i + 1]);
		if (left > max_x || right < min_x)
			continue;
		const int x0 = static_cast<int>(std::max(left, double(min_x)));
		const int x1 = static_cast<int>(std::min(right, double(max_x)));
		if (x0 <= x1)
			spans.emplace_back(x0, x1);
	}
	return spans;
}

std::vector<GardenSpan> union_garden_spans(
		const std::vector<GardenSpan> &a, const std::vector<GardenSpan> &b)
{
	std::vector<GardenSpan> all = a;
	all.insert(all.end(), b.begin(), b.end());
	std::sort(all.begin(), all.end());
	std::vector<GardenSpan> result;
	for (const auto &span : all) {
		if (result.empty() ||
				std::int64_t(span.first) > std::int64_t(result.back().second) + 1) {
			result.push_back(span);
		} else {
			result.back().second = std::max(result.back().second, span.second);
		}
	}
	return result;
}

std::vector<GardenSpan> subtract_garden_spans(
		const std::vector<GardenSpan> &a, const std::vector<GardenSpan> &b)
{
	std::vector<GardenSpan> result;
	std::size_t bi = 0;
	for (const auto &[a0, a1] : a) {
		std::int64_t cursor = a0;
		while (bi < b.size() && b[bi].second < a0)
			++bi;
		for (auto j = bi; j < b.size() && b[j].first <= a1; ++j) {
			if (b[j].first > cursor)
				result.emplace_back(
						static_cast<int>(cursor), std::min(a1, b[j].first - 1));
			cursor = std::max(cursor, std::int64_t(b[j].second) + 1);
			if (cursor > a1)
				break;
		}
		if (cursor <= a1)
			result.emplace_back(static_cast<int>(cursor), a1);
	}
	return result;
}

template <typename Pick, typename SpanSink>
void garden_area_spans(const std::vector<ProcessedElement> &elements, const XZBBox &bbox,
		Pick pick, SpanSink sink)
{
	const auto is_ring = [](const GardenRing &ring) {
		return ring.size() >= 4 && ring.front().x == ring.back().x &&
			   ring.front().z == ring.back().z;
	};
	const auto fill = [&](const std::vector<GardenRing> &outers,
							  const std::vector<GardenRing> &inners) {
		if (outers.empty())
			return;
		std::vector<element_processing::RingGroup> groups =
				element_processing::hole_groups(outers, inners);
		for (const auto &[outer_indices, inner_indices] : groups) {
			std::vector<std::vector<GardenEdge>> outer_edges;
			std::vector<GardenEdge> inner_edges;
			int min_z = std::numeric_limits<int>::max();
			int max_z = std::numeric_limits<int>::min();
			for (const auto oi : outer_indices) {
				outer_edges.push_back(garden_edges(outers[oi]));
				for (const auto &point : outers[oi]) {
					min_z = std::min(min_z, point.z);
					max_z = std::max(max_z, point.z);
				}
			}
			for (const auto ii : inner_indices) {
				auto edges = garden_edges(inners[ii]);
				inner_edges.insert(inner_edges.end(), edges.begin(), edges.end());
			}
			min_z = std::max(min_z, bbox.min_z());
			max_z = std::min(max_z, bbox.max_z());
			for (std::int64_t z64 = min_z; z64 <= max_z; ++z64) {
				const int z = static_cast<int>(z64);
				std::vector<GardenSpan> outer_spans;
				for (const auto &edges : outer_edges)
					outer_spans = union_garden_spans(outer_spans,
							garden_scanline(edges, z, bbox.min_x(), bbox.max_x()));
				const auto inner_spans =
						garden_scanline(inner_edges, z, bbox.min_x(), bbox.max_x());
				for (const auto &[x0, x1] :
						subtract_garden_spans(outer_spans, inner_spans))
					sink(x0, x1, z);
			}
		}
	};
	for (const auto &element : elements) {
		if (element.is_way()) {
			const auto &way = element.as_way();
			if (pick(way.tags, false) && is_ring(way.nodes))
				fill({way.nodes}, {});
		} else if (element.is_relation()) {
			const auto &relation = element.as_relation();
			if (!pick(relation.tags, true))
				continue;
			std::vector<GardenRing> outers, inners;
			for (const auto &member : relation.members) {
				if (!member.way)
					continue;
				if (member.role == ProcessedMemberRole::Outer)
					outers.push_back(member.way->nodes);
				else if (member.role == ProcessedMemberRole::Inner)
					inners.push_back(member.way->nodes);
			}
			arnis::merge_way_segments(outers);
			arnis::merge_way_segments(inners);
			std::erase_if(outers, [&](const auto &ring) { return !is_ring(ring); });
			std::erase_if(inners, [&](const auto &ring) { return !is_ring(ring); });
			fill(outers, inners);
		}
	}
}

bool keeps_no_gardens(const tags_t &tags)
{
	const auto landuse = tags.get("landuse");
	const auto amenity = tags.get("amenity");
	return landuse == "commercial" || landuse == "retail" || landuse == "education" ||
		   amenity == "school" || amenity == "college" || amenity == "university" ||
		   amenity == "hospital" || amenity == "clinic" || amenity == "townhall";
}

std::optional<Block> military_ground(
		const WorldEditor &editor, biome::Climate climate_value, int x, int z, bool rough)
{
	const auto *ground = editor.get_ground();
	const std::uint8_t cover =
			ground ? ground->cover_class(editor.ground_point(x, z)) : std::uint8_t{0};
	const auto hash = land_cover::coord_hash(x, z);
	if (cover == land_cover::LC_WATER || cover == land_cover::LC_WETLAND ||
			cover == land_cover::LC_MANGROVES || cover == land_cover::LC_SNOW_ICE ||
			cover == land_cover::LC_BEACH)
		return std::nullopt;
	if (cover == land_cover::LC_BUILT_UP) {
		const double noise = ground_generation::value_noise_01(x + 211, z + 17, 7);
		if (noise < .25)
			return GRASS_BLOCK;
		if (noise > .8)
			return GRAVEL;
		if (hash % 10 <= 6)
			return POLISHED_ANDESITE;
		if (hash % 10 <= 8)
			return ANDESITE;
		return STONE;
	}
	const auto rock =
			ground ? terrain_surface::rock_at(climate_value, x, z,
							 [&](int sx, int sz) {
								 return ground->ecoregion_at(editor.ground_point(sx, sz));
							 })
				   : terrain_surface::Rock::Grey;
	if (const auto palette = climate::surface_palette(
				climate_value, cover, x, z, rock == terrain_surface::Rock::Red))
		return palette->first;
	const double worn_share = cover == land_cover::LC_BARE ? .7 : rough ? .4 : .25;
	if (ground_generation::value_noise_01(x + 97, z + 31, 9) >= worn_share)
		return GRASS_BLOCK;
	if (hash % 10 <= 5)
		return COARSE_DIRT;
	if (hash % 10 <= 7)
		return DIRT;
	return GRAVEL;
}

std::optional<Block> industrial_ground(
		const WorldEditor &editor, biome::Climate climate_value, int x, int z)
{
	constexpr std::uint32_t salt = 0x9A2D1D05;
	const auto bend = [&](std::uint32_t s) {
		return static_cast<int>(
				(ground_generation::value_noise_salted(x, z, 7, s) - .5) * 12.0);
	};
	const auto cover = editor.cover_class(x + bend(salt ^ 1), z + bend(salt ^ 2));
	if (cover == land_cover::LC_TREE_COVER || cover == land_cover::LC_SHRUBLAND ||
			cover == land_cover::LC_GRASSLAND || cover == land_cover::LC_CROPLAND)
		return biome::climate_is_dry(climate_value) ? std::nullopt
													: std::optional<Block>{GRASS_BLOCK};
	const double n = ground_generation::ground_noise(x, z, 9, salt);
	return n < .14 ? GRAVEL : n < .42 ? ANDESITE : STONE;
}

void plant_field_plot(
		WorldEditor &editor, const field_texture::Plot &plot, Block surface, int x, int z)
{
	if (!editor.check_for_block(
				x, 0, z, std::optional<std::vector<Block>>{std::vector<Block>{surface}}))
		return;
	if (const auto cover = plot.cover(surface, x, z)) {
		const int ground_y = editor.get_absolute_y(x, 0, z);
		field_texture::place_cover(editor, *cover, x, ground_y, z);
	}
}
} // namespace

void area_spans(const std::vector<ProcessedElement> &elements, const XZBBox &bbox,
		const std::function<bool(const tags_t &, bool)> &pick,
		const std::function<void(int, int, int)> &sink)
{
	garden_area_spans(elements, bbox, pick, sink);
}

void garden_areas(const std::vector<ProcessedElement> &elements, const XZBBox &bbox,
		CoarseMask &grounds, CoarseMask &residential)
{
	garden_area_spans(
			elements, bbox,
			[](const tags_t &tags, bool) { return keeps_no_gardens(tags); },
			[&](int x0, int x1, int z) { grounds.set_span(x0, x1, z); });
	garden_area_spans(
			elements, bbox,
			[](const tags_t &tags, bool) { return tags.get("landuse") == "residential"; },
			[&](int x0, int x1, int z) { residential.set_span(x0, x1, z); });
}

void mark_paved_areas(const std::vector<ProcessedElement> &elements, const XZBBox &bbox,
		CoordinateBitmap &streets)
{
	garden_area_spans(
			elements, bbox,
			[](const tags_t &tags, bool relation) {
				const auto amenity = tags.get("amenity");
				const auto parking = tags.get("parking");
				const bool surface_parking =
						amenity == "parking" && !tags.contains("building") &&
						parking != "multi-storey" && parking != "underground" &&
						parking != "rooftop";
				return tags.contains("area:highway") || tags.get("place") == "square" ||
					   amenity == "marketplace" || (relation && surface_parking) ||
					   (tags.contains("highway") &&
							   (relation || tags.get("area") == "yes"));
			},
			[&](int x0, int x1, int z) {
				for (std::int64_t x = x0; x <= x1; ++x)
					streets.set(static_cast<int>(x), z);
			});
}

static void generate_landuse_area(WorldEditor &editor, ProcessedWay const &element,
		Args const &args, FloodFillCache const &flood_fill_cache,
		BuildingFootprintBitmap const &building_footprints,
		const RoadMaskBitmap &road_mask, const bridges::BridgeSurfaceMap &bridge_surface,
		const Holes *holes)
{
	if (!element_processing::landuse_paints_ground(element.tags))
		return;
	const std::string binding = std::string();
	const std::string landuse_tag = [&]() -> std::string {
		auto it = element.tags.find(std::string("landuse"));
		return (it != element.tags.end()) ? it->second : binding;
	}();
	if (landuse_tag == "greenhouse_horticulture") {
		const auto fill = flood_fill_cache.get_or_compute(element, args.timeout_ref());
		greenhouses::horticulture_area(
				editor, element, *fill, road_mask, building_footprints, holes);
		return;
	}
	if (landuse_tag == "vineyard" || landuse_tag == "orchard") {
		const auto fill = flood_fill_cache.get_or_compute(element, args.timeout_ref());
		if (landuse_tag == "vineyard")
			plantations::vineyard_area(
					editor, element, *fill, road_mask, building_footprints, holes);
		else
			plantations::orchard_area(
					editor, element, *fill, road_mask, building_footprints, holes);
		return;
	}
	if (landuse_tag == "allotments") {
		const auto fill = flood_fill_cache.get_or_compute(element, args.timeout_ref());
		allotments::generate_area(
				editor, element, *fill, road_mask, building_footprints, holes);
		return;
	}
	if (landuse_tag == "cemetery") {
		cemetery::cemetery_area(editor, element, args, flood_fill_cache,
				building_footprints, road_mask, bridge_surface, holes);
		return;
	}

	Block block_type = GRASS_BLOCK;
	if (landuse_tag == "greenfield" || landuse_tag == "meadow" ||
			landuse_tag == "grass" || landuse_tag == "orchard" ||
			landuse_tag == "forest") {
		block_type = GRASS_BLOCK;
	} else if (landuse_tag == "flowerbed") {
		block_type = DIRT;
	} else if (landuse_tag == "farmland") {
		block_type = FARMLAND;
	} else if (landuse_tag == "construction") {
		block_type = COARSE_DIRT;
	} else if (landuse_tag == "traffic_island") {
		block_type = STONE_BLOCK_SLAB;
	} else if (landuse_tag == "residential" || landuse_tag == "commercial") {
		return;
	} else if (landuse_tag == "industrial") {
		block_type = STONE;
	} else if (landuse_tag == "military") {
		// The per-cell palette below selects the actual military surface. Keep
		// this default consistent with Rust's landuse match arm as well.
		block_type = GRASS_BLOCK;
	} else if (landuse_tag == "railway") {
		block_type = GRAVEL;
	} else if (landuse_tag == "vineyard" || landuse_tag == "brownfield" ||
			   landuse_tag == "farmyard") {
		block_type = COARSE_DIRT;
	} else if (landuse_tag == "landfill") {
		auto it = element.tags.find(std::string("man_made"));
		std::string manmade_tag = (it != element.tags.end()) ? it->second : binding;
		if (manmade_tag == "spoil_heap" || manmade_tag == "heap") {
			block_type = GRAVEL;
		} else {
			block_type = COARSE_DIRT;
		}
	} else if (landuse_tag == "quarry") {
		block_type = STONE;
	} else {
		block_type = GRASS_BLOCK;
	}
	const bool is_military = landuse_tag == "military";
	const auto military_tag = element.tags.find("military");
	const bool military_rough =
			is_military && military_tag != element.tags.end() &&
			(military_tag->second == "training_area" || military_tag->second == "range" ||
					military_tag->second == "danger_area" ||
					military_tag->second == "trench");
	const auto area_climate = editor.climate();

	// Use deterministic RNG seeded by element ID for consistent results across region boundaries
	auto rng = element_rng(element.id);

	// Get the area of the landuse element using cache
	const auto fill = flood_fill_cache.get_or_compute(element, args.timeout_ref());
	const auto &floor_area = *fill;
	const auto field_layout = landuse_tag == "farmland"
									  ? field_texture::FieldLayout::make_for_way(
												args.fields, args.scale, element)
									  : std::nullopt;

	// Trees ok to generate based on leaf_type
	std::vector<TreeType> trees_ok_to_generate;
	bool leaf_type_tagged = false;
	auto it_leaf_type = element.tags.find("leaf_type");
	if (it_leaf_type != element.tags.end()) {
		const std::string &leaf_type = it_leaf_type->second;
		leaf_type_tagged = leaf_type == "broadleaved" || leaf_type == "needleleaved";
		if (leaf_type == "broadleaved") {
			trees_ok_to_generate.push_back(TreeType::Oak);
			trees_ok_to_generate.push_back(TreeType::Birch);
			trees_ok_to_generate.push_back(TreeType::TallOak);
			trees_ok_to_generate.push_back(TreeType::Bush);
			trees_ok_to_generate.push_back(TreeType::AzaleaBush);
		} else if (leaf_type == "needleleaved") {
			trees_ok_to_generate.push_back(TreeType::Spruce);
			trees_ok_to_generate.push_back(TreeType::Pine);
		} else {
			trees_ok_to_generate.push_back(TreeType::Oak);
			trees_ok_to_generate.push_back(TreeType::Spruce);
			trees_ok_to_generate.push_back(TreeType::Birch);
			trees_ok_to_generate.push_back(TreeType::TallOak);
			trees_ok_to_generate.push_back(TreeType::Pine);
			trees_ok_to_generate.push_back(TreeType::Bush);
			trees_ok_to_generate.push_back(TreeType::AzaleaBush);
			trees_ok_to_generate.push_back(TreeType::Willow);
		}
	} else {
		trees_ok_to_generate.push_back(TreeType::Oak);
		trees_ok_to_generate.push_back(TreeType::Spruce);
		trees_ok_to_generate.push_back(TreeType::Birch);
		trees_ok_to_generate.push_back(TreeType::TallOak);
		trees_ok_to_generate.push_back(TreeType::Pine);
		trees_ok_to_generate.push_back(TreeType::Bush);
		trees_ok_to_generate.push_back(TreeType::AzaleaBush);
	}
	const bool per_cell_woods = natural::woods_by_cell(args);
	const bool wild_land = landuse_tag == "forest" || landuse_tag == "meadow";
	const bool mown_land =
			landuse_tag == "village_green" ||
			(landuse_tag == "recreation_ground" &&
					floor_area.size() <=
							static_cast<std::size_t>(50000.0 * args.scale * args.scale));

	for (auto const &coord : floor_area) {
		int x = coord.first;
		int z = coord.second;
		if (in_hole(holes, x, z))
			continue;
		// Flood-fill results cover the source area. Skip cells only when they are
		// outside both this editor's write bounds and its ownership rectangle;
		// owned clip-margin cells still advance the deterministic material stream.
		if (!editor.in_bounds(x, z) && !editor.owns(x, z)) {
			if (landuse_tag == "quarry")
				(void)rng.uniform(100);
			continue;
		}
		if (wild_land)
			editor.mark_ground(GroundMark::Wild, x, z);
		const auto plot =
				field_layout
						? std::optional<field_texture::Plot>{field_layout->plot_at(x, z)}
						: std::nullopt;
		const auto climate = editor.local_climate(x, z).value_or(area_climate);
		const auto forest_floor =
				landuse_tag == "forest" ? editor.forest_floor_at(x, z) : std::nullopt;

		// Apply per-block randomness for certain landuse types
		Block actual_block = block_type;
		if (plot) {
			actual_block = plot->surface(x, z);
		} else if (landuse_tag == "construction") {
			actual_block = construction_site::ground_block(
					x, z, construction_site::is_arid(climate));
		} else if (landuse_tag == "industrial") {
			const auto surface = industrial_ground(editor, climate, x, z);
			if (!surface)
				continue;
			actual_block = *surface;
		} else if (is_military) {
			const auto surface = military_ground(editor, climate, x, z, military_rough);
			if (!surface)
				continue;
			actual_block = *surface;
		} else if (forest_floor) {
			actual_block = *forest_floor;
		} else if (landuse_tag == "quarry") {
			int random_value = static_cast<int>(rng.uniform(100));
			if (random_value < 40) {
				actual_block = STONE;
			} else if (random_value < 60) {
				actual_block = GRAVEL;
			} else if (random_value < 80) {
				actual_block = COBBLESTONE;
			} else {
				actual_block = ANDESITE;
			}
		}

		// The persistent surface mask covers tracks and paved areas whose material
		// is not distinguishable through the legacy block palette alone.
		const bool is_protected = ground_is_protected(editor, x, z);

		if (landuse_tag == "traffic_island") {
			editor.set_block(actual_block, x, 1, z, std::optional<std::vector<Block>>(),
					std::optional<std::vector<Block>>());
		} else if (landuse_tag == "construction") {
			if (!is_protected)
				editor.set_block(actual_block, x, 0, z,
						std::optional<std::vector<Block>>(),
						std::optional<std::vector<Block>>{std::vector<Block>{SPONGE}});
		} else if (landuse_tag == "railway") {
			// Ballast sits on the existing ground but must not overwrite roads or water.
			if (!is_protected)
				editor.set_block(actual_block, x, 0, z,
						std::optional<std::vector<Block>>(),
						std::optional<std::vector<Block>>{std::vector<Block>{SPONGE}});
		} else if (!is_protected) {
			editor.set_block(actual_block, x, 0, z, std::optional<std::vector<Block>>(),
					std::optional<std::vector<Block>>());
		}
		if (landuse_tag == "industrial" && actual_block == GRASS_BLOCK)
			editor.mark_ground(GroundMark::Lawn, x, z);
		const bool has_land_cover = editor.ground && editor.ground->has_land_cover();
		const auto cover = has_land_cover ? editor.cover_class(x, z) : 0;
		if (mown_land && !editor.surface_is_sealed(x, z) &&
				editor.check_for_block(x, 0, z,
						std::optional<std::vector<Block>>{
								std::vector<Block>{GRASS_BLOCK}}) &&
				land_cover::mown_cover(has_land_cover ? std::optional<std::uint8_t>(cover)
													  : std::nullopt))
			editor.mark_ground(GroundMark::Lawn, x, z);

		// Scatter only on the owning tile and never on land-cover water. The
		// ground pass may include its halo, but plants there belong to that tile.
		if (editor.is_lc_water(x, z) || !editor.owns(x, z))
			continue;
		// Playground pads replace ground with sand; keep the surrounding mapped
		// playground surface clear of vegetation as Rust's shared clutter index does.
		if (editor.surface_is_sealed(x, z) && editor.playground_clutter &&
				editor.playground_clutter->covers(x, z))
			continue;
		const bool roots = natural::piece_plants_at(args, x, z);

		if (landuse_tag == "forest") {
			const bool litter = editor.check_for_block(
					x, 0, z, ground_generation::forest_litter_blocks());
			if (editor.check_for_block(x, 0, z,
						std::optional<std::vector<Block>>{
								std::vector<Block>{GRASS_BLOCK}}) ||
					litter) {
				const bool floor = forest_floor.has_value();
				const double density = ground_generation::value_noise_01(x, z, 32);
				const int tree_threshold =
						std::max(5, static_cast<int>(60.0 - density * 45.0));
				std::optional<ChaCha8Rng> cell_rng;
				if (per_cell_woods)
					cell_rng.emplace(
							coord_rng(x, z, static_cast<std::uint64_t>(element.id)));
				auto &tree_rng = cell_rng ? *cell_rng : rng;
				const bool spawn_tree =
						tree_rng.uniform(static_cast<std::uint32_t>(tree_threshold)) == 0;
				if (spawn_tree) {
					const TreeType tree_type =
							trees_ok_to_generate.empty()
									? TreeType::Oak
									: trees_ok_to_generate[tree_rng.uniform(
											  static_cast<std::uint32_t>(
													  trees_ok_to_generate.size()))];
					if (roots || per_cell_woods)
						Tree::create_of_type(editor, Coord{x, 1, z}, tree_type,
								&building_footprints, &bridge_surface, false,
								std::nullopt, leaf_type_tagged);
				} else {
					// Rust only advances the area RNG for undergrowth when this cell
					// did not spawn a tree. Keep per-cell woods draws isolated above.
					const int random_choice = static_cast<int>(rng.uniform(30));
					if (random_choice == 2) {
						const int feature = 1 + static_cast<int>(rng.uniform(6));
						if (feature == 1) {
							if (roots)
								bush::place(editor, x, z, bush::Kind::Wild);
						} else if (feature == 5)
							editor.set_block(FERN, x, 1, z, std::nullopt, std::nullopt);
						else
							ground_decoration::place_scattered_flower(editor, x, z,
									ground_decoration::FlowerSetting::Forest);
					} else if (random_choice <= 12) {
						// Consume this draw for litter cells too, matching Rust's per-cell
						// RNG stream for every later forest decoration choice.
						const bool fern = rng.uniform(100) < 12;
						if (litter) {
							if (random_choice <= 3)
								editor.set_block(
										FERN, x, 1, z, std::nullopt, std::nullopt);
						} else if (fern)
							editor.set_block(FERN, x, 1, z, std::nullopt, std::nullopt);
						else if (!floor || random_choice <= 5)
							editor.set_block(GRASS, x, 1, z, std::nullopt, std::nullopt);
					}
				}
			}
		} else if (landuse_tag == "grass") {
			if (editor.check_for_block(x, 0, z,
						std::optional<std::vector<Block>>{
								std::vector<Block>{GRASS_BLOCK}})) {
				int r = static_cast<int>(rng.uniform(200));
				if (r == 0) {
					if (roots)
						bush::place(editor, x, z, bush::Kind::Garden);
				} else if (r <= 8) {
					editor.set_block(FERN, x, 1, z, std::optional<std::vector<Block>>(),
							std::optional<std::vector<Block>>());
				} else if (r <= 170) {
					editor.set_block(GRASS, x, 1, z, std::optional<std::vector<Block>>(),
							std::optional<std::vector<Block>>());
				}
			}
		} else if (landuse_tag == "flowerbed") {
			if (editor.check_for_block(x, 0, z,
						std::optional<std::vector<Block>>{std::vector<Block>{DIRT}}))
				ground_decoration::place_bed_flower(editor, x, z);
		} else if (landuse_tag == "greenfield") {
			if (editor.check_for_block(x, 0, z,
						std::optional<std::vector<Block>>{
								std::vector<Block>{GRASS_BLOCK}})) {
				int r = static_cast<int>(rng.uniform(200));
				if (r == 0) {
					if (roots)
						bush::place(editor, x, z, bush::Kind::Wild);
				} else if (r <= 2) {
					editor.set_block(FERN, x, 1, z, std::optional<std::vector<Block>>(),
							std::optional<std::vector<Block>>());
				} else if (r < 17) {
					editor.set_block(GRASS, x, 1, z, std::optional<std::vector<Block>>(),
							std::optional<std::vector<Block>>());
				}
			}
		} else if (landuse_tag == "meadow") {
			if (editor.check_for_block(x, 0, z,
						std::optional<std::vector<Block>>{
								std::vector<Block>{GRASS_BLOCK}})) {
				int random_choice = static_cast<int>(rng.uniform(1001));
				if (random_choice < 5 && editor.land_cover_backs_trees(x, z)) {
					if (roots)
						Tree::create(editor, Coord{x, 1, z}, &building_footprints,
								&bridge_surface);
				} else if (random_choice < 6) {
					ground_decoration::place_scattered_flower(
							editor, x, z, ground_decoration::FlowerSetting::Meadow);
				} else if (random_choice < 9) {
					if (roots)
						bush::place(editor, x, z, bush::Kind::Wild);
				} else if (random_choice < 40) {
					editor.set_block(FERN, x, 1, z, std::optional<std::vector<Block>>(),
							std::optional<std::vector<Block>>());
				} else if (random_choice < 65) {
					editor.set_block(LARGE_FERN_LOWER, x, 1, z,
							std::optional<std::vector<Block>>(),
							std::optional<std::vector<Block>>());
					editor.set_block(LARGE_FERN_UPPER, x, 2, z,
							std::optional<std::vector<Block>>(),
							std::optional<std::vector<Block>>());
				} else if (random_choice < 825) {
					editor.set_block(GRASS, x, 1, z, std::optional<std::vector<Block>>(),
							std::optional<std::vector<Block>>());
				}
			}
		} else if (landuse_tag == "orchard") {
			if (x % 18 == 0 && z % 10 == 0) {
				Tree::create(
						editor, Coord{x, 1, z}, &building_footprints, &bridge_surface);
			} else if (editor.check_for_block(x, 0, z,
							   std::optional<std::vector<Block>>{
									   std::vector<Block>{GRASS_BLOCK}})) {
				int r = static_cast<int>(rng.uniform(100));
				if (r == 0) {
					bush::place(editor, x, z, bush::Kind::Wild);
				} else if (r <= 2) {
					editor.set_block(FERN, x, 1, z, std::optional<std::vector<Block>>(),
							std::optional<std::vector<Block>>());
				} else if (r <= 20) {
					editor.set_block(GRASS, x, 1, z, std::optional<std::vector<Block>>(),
							std::optional<std::vector<Block>>());
				}
			}
		} else if ((landuse_tag == "vineyard" || landuse_tag == "brownfield" ||
						   landuse_tag == "landfill") &&
				   editor.check_for_block(x, 0, z,
						   std::optional<std::vector<Block>>{
								   std::vector<Block>{COARSE_DIRT}})) {
			int r = static_cast<int>(rng.uniform(150));
			if (r <= 3) {
				if (roots)
					bush::place(editor, x, z, bush::Kind::Low);
			} else if (r == 4) {
				editor.set_block(DEAD_BUSH, x, 1, z, std::nullopt, std::nullopt);
			} else if (r <= 15) {
				editor.set_block(GRASS, x, 1, z, std::nullopt, std::nullopt);
			}
		} else if (landuse_tag == "farmland") {
			if (field_layout) {
				if (plot && !is_protected)
					plant_field_plot(editor, *plot, actual_block, x, z);
			} else if (!editor.check_for_block(x, 0, z,
							   std::optional<std::vector<Block>>{
									   std::vector<Block>{WATER}})) {
				int r = static_cast<int>(rng.uniform(76));
				if (r == 0) {
					int special_choice = 1 + static_cast<int>(rng.uniform(10));
					if (special_choice <= 4) {
						editor.set_block(HAY_BALE, x, 1, z,
								std::optional<std::vector<Block>>(),
								std::optional<std::vector<Block>>{
										std::vector<Block>{SPONGE}});
					} else {
						bush::place(editor, x, z, bush::Kind::Low);
					}
				} else if (editor.check_for_block(x, 0, z,
								   std::optional<std::vector<Block>>{
										   std::vector<Block>{FARMLAND}})) {
					int crop_choice = static_cast<int>(rng.uniform(3));
					Block crop = WHEAT;
					if (crop_choice == 1)
						crop = CARROTS;
					else if (crop_choice == 2)
						crop = POTATOES;
					editor.set_block(crop, x, 1, z, std::optional<std::vector<Block>>(),
							std::optional<std::vector<Block>>());
				}
			}
		} else if (landuse_tag == "quarry") {
			editor.set_block(STONE, x, -1, z,
					std::optional<std::vector<Block>>{std::vector<Block>{STONE}},
					std::optional<std::vector<Block>>());
			editor.set_block(STONE, x, -2, z,
					std::optional<std::vector<Block>>{std::vector<Block>{STONE}},
					std::optional<std::vector<Block>>());
			auto it = element.tags.find(std::string("resource"));
			if (it != element.tags.end()) {
				Block ore_block = STONE;
				std::string const &resource = it->second;
				if (resource == "iron_ore")
					ore_block = IRON_ORE;
				else if (resource == "coal")
					ore_block = COAL_ORE;
				else if (resource == "copper")
					ore_block = COPPER_ORE;
				else if (resource == "gold")
					ore_block = GOLD_ORE;
				else if (resource == "clay" || resource == "kaolinite")
					ore_block = CLAY;
				int abs_y = editor.get_absolute_y(x, 0, z);
				const auto resource_range = static_cast<int>(
						std::clamp<std::int64_t>(static_cast<std::int64_t>(abs_y) + 100,
								1, std::numeric_limits<int>::max()));
				int random_choice = static_cast<int>(rng.uniform(resource_range));
				if (random_choice < 5) {
					editor.set_block(ore_block, x, 0, z,
							std::optional<std::vector<Block>>{std::vector<Block>{STONE}},
							std::optional<std::vector<Block>>());
				}
			}
		}
	}

	if (landuse_tag == "construction") {
		// Preserve the cache's shared fill when there are no holes, as Rust's
		// Arc-based without_holes does; copy only for the filtered case.
		const auto area_without_holes = without_holes(fill, holes);
		structures::crane::maybe_place_crane(
				editor, *area_without_holes, building_footprints);
		structures::excavator::scatter_excavators(editor, *area_without_holes);
		construction_site::furnish(
				editor, element, *area_without_holes, building_footprints);
	}

	if (landuse_tag == "farmland") {
		const auto area_without_holes = without_holes(fill, holes);
		structures::tractor::maybe_place_tractor(editor, *area_without_holes);
	}
}

void generate_landuse(WorldEditor &editor, ProcessedWay const &element, Args const &args,
		FloodFillCache const &flood_fill_cache,
		BuildingFootprintBitmap const &building_footprints,
		const RoadMaskBitmap &road_mask, const bridges::BridgeSurfaceMap &bridge_surface)
{
	generate_landuse_area(editor, element, args, flood_fill_cache, building_footprints,
			road_mask, bridge_surface, nullptr);
}

void generate_landuse_from_relation(WorldEditor &editor, ProcessedRelation const &rel,
		Args const &args, FloodFillCache const &flood_fill_cache,
		BuildingFootprintBitmap const &building_footprints,
		const RoadMaskBitmap &road_mask, const bridges::BridgeSurfaceMap &bridge_surface)
{
	if (rel.tags.contains("landuse") &&
			element_processing::landuse_paints_ground(rel.tags)) {
		// Process each outer member way individually using cached flood fill.
		// We intentionally do not combine all outer nodes into one mega-way,
		// because that creates a nonsensical polygon spanning the whole relation
		// extent, misses the flood fill cache, and can cause multi-GB allocations.
		InnerRings inners(rel);
		for (const auto &member : rel.members) {
			if (member.role != ProcessedMemberRole::Outer || !member.way)
				continue;
			const auto holes =
					flood_fill_cache.holes_in(*member.way, inners, args.timeout_ref());
			// Use relation tags so the member inherits the relation's landuse=* type.
			ProcessedWay way_with_rel_tags{member.way->id, member.way->nodes, rel.tags};
			if (const auto frame = member.way->tags.find(field_texture::FRAME_TAG);
					frame != member.way->tags.end())
				way_with_rel_tags.tags.insert_or_assign(frame->first, frame->second);
			generate_landuse_area(editor, way_with_rel_tags, args, flood_fill_cache,
					building_footprints, road_mask, bridge_surface,
					holes ? &*holes : nullptr);
		}
	}
}

/// Generates ground blocks for place=* areas (squares, neighbourhoods, etc.)
void generate_place(WorldEditor &editor, ProcessedWay const &element, Args const &args,
		FloodFillCache const &flood_fill_cache)
{
	auto it_place = element.tags.find("place");
	if (it_place == element.tags.end()) {
		return;
	}

	const std::string &place_tag = it_place->second;

	// Determine block type based on place tag
	Block block_type;
	if (place_tag == "square") {
		block_type = STONE_BRICKS;
	} else if (place_tag == "neighbourhood" || place_tag == "city_block" ||
			   place_tag == "quarter" || place_tag == "suburb") {
		return;
	} else {
		return;
	}

	const auto paving = element.tags.contains("surface")
								? highways::square_paving(element.tags.get("surface"))
								: std::span<const Block>{};
	// Get the area using flood fill cache
	const auto floor_area = flood_fill_cache.get_or_compute(element, args.timeout_ref());

	// Place ground blocks
	for (auto const &coord : *floor_area) {
		int x = coord.first;
		int z = coord.second;
		const Block block =
				paving.empty() ? block_type : highways::paving_block(x, z, paving);
		editor.set_block(block, x, 0, z, std::optional<std::vector<Block>>(),
				std::optional<std::vector<Block>>());
		editor.register_pedestrian(x, z);
	}
}

}
}
