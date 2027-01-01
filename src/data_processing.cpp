#include "data_processing.h"
#include "building_sources.h"
#include "building_values.h"
#include "biome.h"
// fm: Optional full-source bridge analysis shared by streamed chunks.
#include "element_processing/fm_bridge_context.h"
// ===
#include "fm_datapack_disasters.h"
#include "fm_flood.h"
#include "progress.h"
#include "fm_arnis_bench.h"
#include "element_processing/fm_highway_connectivity.h"
#include "fm_ecoregion_cache.h"
#include "fm_rail_passages.h"
#include "element_processing/signage.h"
#include "element_processing/fm_pistes.h"
#include "element_processing/fm_christmas_filter.h"
#include "element_processing/fm_christmas.h"
#include "element_processing/fm_skylights.h"
#include "element_processing/fm_raceway_spans.h"
#include "element_processing/raceways.h"
#include "element_processing/advtrains.h"
#include "overture.h"
#include "deterministic_rng.h"
#include "world_style.h"
#include <sys/types.h>
#include <atomic>
#include <unordered_set>
#include <array>
#include <algorithm>
#include <bit>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <iterator>
#include <limits>
#include <memory>
#include <map>
#include <numeric>
#include <set>
#include <utility>
#include <cstdlib>
#include <fstream>
#include <condition_variable>
#include <mutex>
#include <unordered_map>
#include <thread>
#include <future>
#include <tuple>
#include <stdexcept>
#include <string_view>

#if defined(_WIN32)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#elif defined(__APPLE__)
#include <mach/mach.h>
#include <mach/mach_host.h>
#include <sys/sysctl.h>
#endif

#include "../../arnis_adapter.h"
#include "../../arnis_ground.h"
#include "assets_root.h"
#include "vehicle_models.h"
#include "retrieve_data.h"
#include "bresenham.h"
#include "cache_root.h"
#include "building_suppression.h"
#include "element_processing/historic.h"
#include "element_processing/statues.h"
#include "element_processing/relation_area.h"
#include "element_processing/aerialways.h"
#include "element_processing/attractions.h"
#include "element_processing/mobile_homes.h"
#include "element_processing/fuel_stations.h"
#include "element_processing/golf.h"
#include "element_processing/camp_sites.h"
#include "element_processing/allotments.h"
#include "element_processing/road_detail.h"
#include "fm_street_grid.h"
#include "element_processing/cemetery.h"
#include "element_processing/fortifications.h"
#include "element_processing/building_region.h"
#include "element_processing/stadiums.h"
#include "element_processing/power.h"
#include "element_processing/emergency.h"
#include "element_processing/advertising.h"
#include "element_processing/bridges.h"
#include "structures/structures.h"
#include "element_processing/barriers.h"
#include "element_processing/way_segments.h"
#include "element_processing/highways.h"
#include "element_processing/rooftops.h"
#include "element_processing/public_space.h"
#include "element_processing/landuse.h"
#include "element_processing/surfaces.h"
#include "element_processing/highway_tunnels.h"
#include "element_processing/road_markings.h"
#include "element_processing/traffic_lights.h"
#include "element_processing/parking_lots.h"
#include "survey/heights.h"
#include "survey/elements.h"
#include "element_processing/kerb_strips.h"
#include "datapack/extras.h"
#include "element_processing/cars.h"
#include "element_processing/fm_police.h"
#include "element_processing/pedestrians.h"
#include "water_probe.h"
#include "element_processing/trains.h"
#include "element_processing/aircraft.h"
#include "element_processing/level_crossings.h"
#include "element_processing/ships.h"
#include "element_processing/swimming_pools.h"
#include "element_processing/rail_track.h"
#include "element_processing/stations.h"
#include "element_processing/street_furniture.h"
#include "element_processing/buildings.h"
#include "element_processing/building_eras.h"
#include "element_processing/blueprint.h"
#include "element_processing/waterfront.h"
#include "element_processing/waterways.h"
#include "element_processing/tree.h"
#include "element_processing/subprocessor/interior/index.h"
#include "element_processing/subprocessor/buildings_loot.h"
#include "building_facades/registry.h"
#include "ground_decoration.h"
#include "mapillary/atlas.h"
#include "mapillary/credits.h"
#include "mapillary/facades.h"
#include "mapillary/displays.h"
#include "mode_filter.h"
#include "mapillary/pipeline.h"
#include "mapillary/fetch.h"
#include "net.h"
#include "fm_country.h"
#include "httpfetch.h"
#include "floodfill_cache.h"
#include "ground_generation.h"
#include "projection/projection_spec.h"
#include "coordinate_system/geographic/llpoint.h"
#include "map_transformation/rotate/rotator.h"
#include "ecoregion.h"
#include "land_cover/land_cover.h"
#include "ore_generation.h"
#include "caves_deepslate.h"
#include "caves_carver.h"
#include "caves_theme.h"
#include "caves_ores.h"
#include "caves_water.h"
#include "trees/region.h"
#include "water_depth.h"
#include "water_detail.h"
#include "water_steps.h"
#include "world_editor/floor_state.h"
#include "progress.h"
#include "clipping.h"
#include "structures/boat.h"
#include "structures/starship.h"
#include "structures/helicopter.h"
#include "structures/jetbridge.h"
#include "structures/plane.h"
#include "tile.h"
//#include "models_3d/wikidata/osm_models.h"
#include "models_3d/wikidata/remote_provider.h"
#include "canopy/canopy.h"
#include "elevation/elevation.h"
#include "elevation/cache.h"
#include "one_world.h"
#include "coordinate_system/cartesian/xzbbox/xzbbox_enum.h"
#include "coordinate_system/geographic/llbbox.h"
#include "projection/web_mercator.h"
#include "trees/mapped.h"
#include "models_3d/pipeline.h"
#include "models_3d/placement_executor.h"
#include "landmarks.h"
#include "deferred_placement.h"
#include "trees/engine.h"
#include "decals/render.h"
#include "map_item.h"
#include "map_item_palette.h"
#include "world_utils.h"
#include "util/base64.h"
#include "util/png.h"

namespace arnis
{

namespace
{
class WriteBoundsRestore
{
	world_editor::WorldEditor &editor_;
	std::optional<std::tuple<int, int, int, int>> previous_;

public:
	explicit WriteBoundsRestore(world_editor::WorldEditor &editor) :
			editor_(editor), previous_(editor.get_write_bounds())
	{
	}
	~WriteBoundsRestore() { editor_.set_write_bounds(std::move(previous_)); }
};

class BuildingReliefScope
{
	world_editor::WorldEditor &editor_;

public:
	explicit BuildingReliefScope(world_editor::WorldEditor &editor) : editor_(editor)
	{
		editor_.set_relief_guard(true);
	}
	~BuildingReliefScope() { editor_.set_relief_guard(false); }
};

struct OpenCrossingApproach
{
	double x{}, z{};
	int half{};
	bool from_negative{};
	bool from_positive{};
};

struct OpenCrossingInfo
{
	std::vector<OpenCrossingApproach> roads;
	std::vector<std::pair<double, double>> rails;
	std::size_t number{};
	int x{}, z{};
	bool heavy_track{};
	std::optional<bool> service_heavy;
	std::optional<bool> barrier;
	std::optional<bool> light;
};

// Index tagged crossings once. Rust's CrossingPlan does the same before walking
// the elements; scanning every way from every node made dense urban extracts
// quadratic in the number of crossing nodes.
std::unordered_map<std::uint64_t, OpenCrossingInfo> collect_open_crossings(
		const std::vector<ProcessedElement> &elements, double scale)
{
	std::unordered_map<std::uint64_t, OpenCrossingInfo> crossings;
	std::vector<std::vector<std::uint64_t>> nearby_groups;
	for (const auto &element : elements) {
		if (!element.is_way())
			continue;
		const auto &way = element.as_way();
		if (way.nodes.size() < 2)
			continue;
		const auto railway = way.tags.get("railway");
		const auto highway = way.tags.get("highway");
		const bool is_rail = railway == "rail" || railway == "light_rail" ||
							 railway == "tram" || railway == "subway" ||
							 railway == "narrow_gauge" || railway == "preserved";
		const bool is_road = highways::cars::drivable(way.tags);
		if (!is_rail && !is_road)
			continue;
		if (std::none_of(way.nodes.begin(), way.nodes.end(), [](const auto &node) {
				return node.tags.get("railway") == "level_crossing";
			}))
			continue;
		std::vector<std::pair<double, double>> line;
		line.reserve(way.nodes.size());
		std::vector<double> arcs{0.0};
		for (const auto &point : way.nodes) {
			line.emplace_back(point.x + 0.5, point.z + 0.5);
			if (line.size() > 1) {
				const auto &[px, pz] = line[line.size() - 2];
				arcs.push_back(arcs.back() + std::hypot(line.back().first - px,
													 line.back().second - pz));
			}
		}
		const auto line_at = [&](double distance) {
			const auto n = line.size();
			std::size_t segment = 0;
			double offset = distance;
			if (distance >= arcs.back()) {
				segment = n - 2;
				offset = distance - arcs[segment];
			} else if (distance > 0.0) {
				const auto upper = std::upper_bound(arcs.begin(), arcs.end(), distance);
				segment = static_cast<std::size_t>(upper - arcs.begin() - 1);
				offset = distance - arcs[segment];
			}
			const auto [ax, az] = line[segment];
			const auto [bx, bz] = line[segment + 1];
			const double length = std::hypot(bx - ax, bz - az);
			if (length < 1e-9)
				return line[segment];
			return std::pair{
					ax + (bx - ax) * offset / length, az + (bz - az) * offset / length};
		};
		std::vector<std::size_t> tagged_nodes;
		for (std::size_t i = 0; i < way.nodes.size(); ++i) {
			const auto &node = way.nodes[i];
			if (node.tags.get("railway") != "level_crossing")
				continue;
			tagged_nodes.push_back(i);
			auto &[id, crossing] = *crossings.try_emplace(node.id).first;
			(void)id;
			crossing.x = node.x;
			crossing.z = node.z;
			if (node.tags.contains("crossing:barrier"))
				crossing.barrier = node.tags.get("crossing:barrier") != "no";
			if (node.tags.contains("crossing:light"))
				crossing.light = node.tags.get("crossing:light") != "no";
			const auto before = line_at(arcs[i] - 1.5);
			const auto after = line_at(arcs[i] + 1.5);
			const double dx = after.first - before.first;
			const double dz = after.second - before.second;
			const double length = std::hypot(dx, dz);
			if (length < 1e-6)
				continue;
			const std::pair<double, double> dir{dx / length, dz / length};
			if (is_rail) {
				crossing.rails.push_back(dir);
				crossing.heavy_track |= railway == "rail" || railway == "narrow_gauge" ||
										railway == "preserved";
			}
			if (is_road) {
				const int half = std::max(
						1, highways::highway_block_range(highway, way.tags, scale));
				const int oneway = road_markings::oneway_sign(highway, way.tags);
				const bool from_negative = i > 0 && oneway >= 0;
				const bool from_positive = i + 1 < way.nodes.size() && oneway <= 0;
				auto same = std::find_if(crossing.roads.begin(), crossing.roads.end(),
						[&](const auto &old) {
							return std::abs(old.x * dir.second - old.z * dir.first) < 0.1;
						});
				if (same == crossing.roads.end()) {
					crossing.roads.push_back(
							{dir.first, dir.second, half, from_negative, from_positive});
				} else {
					same->half = std::max(same->half, half);
					same->from_negative |= from_negative;
					same->from_positive |= from_positive;
				}
			}
		}
		for (std::size_t first = 0; first < tagged_nodes.size();) {
			std::size_t last = first + 1;
			while (last < tagged_nodes.size() &&
					arcs[tagged_nodes[last]] - arcs[tagged_nodes[last - 1]] <=
							16.0 * std::max(scale, 0.6))
				++last;
			if (is_road && last - first > 1) {
				auto &group = nearby_groups.emplace_back();
				group.reserve(last - first);
				for (std::size_t i = first; i < last; ++i)
					group.push_back(way.nodes[tagged_nodes[i]].id);
			}
			first = last;
		}
	}
	std::vector<std::uint64_t> ids;
	ids.reserve(crossings.size());
	for (const auto &[id, crossing] : crossings) {
		(void)crossing;
		ids.push_back(id);
	}
	std::sort(ids.begin(), ids.end());
	std::unordered_map<std::uint64_t, std::size_t> index_of;
	index_of.reserve(ids.size());
	for (std::size_t i = 0; i < ids.size(); ++i)
		index_of.emplace(ids[i], i);
	std::vector<std::size_t> parent(ids.size());
	for (std::size_t i = 0; i < parent.size(); ++i)
		parent[i] = i;
	const auto root = [&](std::size_t item, auto &&self) -> std::size_t {
		if (parent[item] != item)
			parent[item] = self(parent[item], self);
		return parent[item];
	};
	for (const auto &group : nearby_groups) {
		if (group.empty())
			continue;
		const auto first = index_of.find(group.front());
		if (first == index_of.end())
			continue;
		for (std::size_t i = 1; i < group.size(); ++i) {
			const auto found = index_of.find(group[i]);
			if (found == index_of.end())
				continue;
			const auto a = root(first->second, root);
			const auto b = root(found->second, root);
			parent[std::max(a, b)] = std::min(a, b);
		}
	}
	std::map<std::size_t, std::size_t> number_by_root;
	std::vector<std::optional<bool>> cluster_barrier;
	std::vector<std::optional<bool>> cluster_light;
	std::vector<bool> cluster_heavy;
	for (std::size_t i = 0; i < ids.size(); ++i) {
		const auto representative = root(i, root);
		const auto [number, inserted] =
				number_by_root.try_emplace(representative, number_by_root.size());
		const auto cluster = number->second;
		if (inserted) {
			cluster_barrier.emplace_back();
			cluster_light.emplace_back();
			cluster_heavy.push_back(false);
		}
		auto &crossing = crossings.at(ids[i]);
		crossing.number = cluster;
		if (!cluster_barrier[cluster] && crossing.barrier)
			cluster_barrier[cluster] = crossing.barrier;
		if (!cluster_light[cluster] && crossing.light)
			cluster_light[cluster] = crossing.light;
		cluster_heavy[cluster] = cluster_heavy[cluster] || crossing.heavy_track;
	}
	for (auto &[id, crossing] : crossings) {
		(void)id;
		crossing.barrier = cluster_barrier[crossing.number];
		crossing.light = cluster_light[crossing.number];
		crossing.heavy_track = cluster_heavy[crossing.number];
	}
	return crossings;
}

struct OpenCrossingGate
{
	int x{}, z{}, curb{};
	double facing_x{}, facing_z{}, side_x{}, side_z{}, sign{};
	double base_x{}, base_z{};
};

std::vector<OpenCrossingGate> open_crossing_gates(int node_x, int node_z,
		const OpenCrossingInfo &crossing, const RoadMaskBitmap &road_mask,
		bool drives_on_left)
{
	std::vector<OpenCrossingGate> gates;
	for (const auto &approach : crossing.roads) {
		const double rx = approach.x;
		const double rz = approach.z;
		const bool crosses = std::any_of(
				crossing.rails.begin(), crossing.rails.end(), [&](const auto &rail) {
					return std::abs(rx * rail.second - rz * rail.first) >=
						   0.42261826174069944;
				});
		if (!crosses)
			continue;
		for (const double sign : {-1.0, 1.0}) {
			if ((sign < 0.0 && !approach.from_negative) ||
					(sign > 0.0 && !approach.from_positive))
				continue;
			const double travel_x = -sign * rx;
			const double travel_z = -sign * rz;
			const double side_x = drives_on_left ? -travel_z : travel_z;
			const double side_z = drives_on_left ? travel_x : -travel_x;
			const double along = approach.half + 2.0;
			const double base_x = node_x + 0.5 + sign * rx * along;
			const double base_z = node_z + 0.5 + sign * rz * along;
			int x = 0, z = 0, curb = approach.half + 1;
			for (; curb <= approach.half + 4; ++curb) {
				x = static_cast<int>(std::floor(base_x + side_x * curb));
				z = static_cast<int>(std::floor(base_z + side_z * curb));
				if (!road_mask.contains(x, z))
					break;
			}
			if (curb > approach.half + 4) {
				curb = approach.half + 1;
				x = static_cast<int>(std::floor(base_x + side_x * curb));
				z = static_cast<int>(std::floor(base_z + side_z * curb));
			}
			gates.push_back({x, z, curb, sign * rx, sign * rz, side_x, side_z, sign,
					base_x, base_z});
		}
	}
	return gates;
}

bool post_stands(
		const WorldEditor &editor, const CoordinateBitmap &wall_footprints, int x, int z)
{
	if (wall_footprints.contains(x, z))
		return false;
	for (int dx = -1; dx <= 1; ++dx)
		for (int dz = -1; dz <= 1; ++dz)
			if (editor.water_at(x + dx, z + dz))
				return false;
	return true;
}

bool crossing_has_standable_post(const WorldEditor &editor,
		const OpenCrossingInfo &crossing, const RoadMaskBitmap &road_mask,
		const CoordinateBitmap &wall_footprints, const CoordinateBitmap &carriageway,
		bool drives_on_left)
{
	for (const auto &gate : open_crossing_gates(
				 crossing.x, crossing.z, crossing, road_mask, drives_on_left)) {
		for (const int offset : {gate.curb, gate.curb - 1}) {
			const int x =
					static_cast<int>(std::floor(gate.base_x + gate.side_x * offset));
			const int z =
					static_cast<int>(std::floor(gate.base_z + gate.side_z * offset));
			if (post_stands(editor, wall_footprints, x, z) && !carriageway.contains(x, z))
				return true;
		}
	}
	return false;
}

std::vector<element_processing::level_crossings::CrossingSchedule>
build_crossing_schedules(std::unordered_map<std::uint64_t, OpenCrossingInfo> &crossings,
		const trains::TrainRouteNetwork &train_network, const RoadMaskBitmap &road_mask,
		bool drives_on_left, const std::function<bool(int, int)> &stands,
		const std::function<bool(int, int)> &lane)
{
	using Schedule = element_processing::level_crossings::CrossingSchedule;
	std::size_t schedule_count = 0;
	for (const auto &[id, crossing] : crossings) {
		(void)id;
		schedule_count = std::max(schedule_count, crossing.number + 1);
	}
	std::vector<Schedule> schedules(schedule_count);
	if (schedules.empty())
		return schedules;
	std::vector<std::uint64_t> ids;
	ids.reserve(crossings.size());
	for (const auto &[id, crossing] : crossings) {
		(void)crossing;
		ids.push_back(id);
	}
	std::sort(ids.begin(), ids.end());
	std::vector<trains::RoutePoint> positions;
	positions.reserve(ids.size());
	for (const auto id : ids) {
		const auto &crossing = crossings.at(id);
		positions.push_back({crossing.x + 0.5, crossing.z + 0.5});
	}
	const auto tracks = train_network.tracks_at(positions, 2.0);
	for (std::size_t point_index = 0;
			point_index < ids.size() && point_index < tracks.size(); point_index++) {
		const auto id = ids[point_index];
		const auto &crossing = crossings.at(id);
		const auto index = crossing.number;
		auto &mutable_crossing = crossings.at(id);
		for (const auto &track : tracks[point_index]) {
			const bool known_direction = std::any_of(mutable_crossing.rails.begin(),
					mutable_crossing.rails.end(), [&](const auto &rail) {
						return std::abs(rail.first * track.dir.first +
										rail.second * track.dir.second) > 0.999;
					});
			if (!known_direction)
				mutable_crossing.rails.push_back(track.dir);
		}
		for (const auto &gate : open_crossing_gates(crossing.x, crossing.z,
					 mutable_crossing, road_mask, drives_on_left)) {
			// Rust plans only posts that can actually stand: it tries the first cell
			// beyond the road, then the edge cell, rejecting walls, water and lanes.
			for (const int offset : {gate.curb, gate.curb - 1}) {
				const int x =
						static_cast<int>(std::floor(gate.base_x + gate.side_x * offset));
				const int z =
						static_cast<int>(std::floor(gate.base_z + gate.side_z * offset));
				if (stands(x, z) && !lane(x, z)) {
					schedules[index].posts.emplace_back(x, z);
					break;
				}
			}
		}
		for (const auto &road : crossing.roads) {
			for (double offset = -road.half; offset <= road.half; offset += 2.0) {
				schedules[index].spots.emplace_back(
						positions[point_index].x - road.z * offset,
						positions[point_index].z + road.x * offset);
			}
		}
		for (const auto &track : tracks[point_index]) {
			// Track lookup is per tagged node; merged road clusters collect the
			// services found at every member node into one timetable schedule.
			double minimum_sine = 1.0;
			int half = 0;
			for (const auto &road : crossing.roads) {
				const double sine =
						std::abs(road.x * track.dir.second - road.z * track.dir.first);
				if (sine < 0.42261826174069944)
					continue;
				minimum_sine = std::min(minimum_sine, sine);
				half = std::max(half, road.half);
			}
			if (half == 0 || minimum_sine >= 1.0)
				continue;
			const auto same_walk_track = std::find_if(schedules[index].walk_stops.begin(),
					schedules[index].walk_stops.end(), [&](const auto &stop) {
						return std::abs(stop.track.first - track.dir.first) < 0.01 &&
							   std::abs(stop.track.second - track.dir.second) < 0.01;
					});
			if (same_walk_track == schedules[index].walk_stops.end())
				schedules[index].walk_stops.push_back({static_cast<std::uint32_t>(index),
						{crossing.x + 0.5, crossing.z + 0.5}, track.dir});
			const bool service_heavy =
					track.mode == trains::Mode::Rail || track.mode == trains::Mode::SBahn;
			mutable_crossing.service_heavy =
					mutable_crossing.service_heavy.value_or(false) || service_heavy;
			const double track_half = (half + 2.0) / minimum_sine;
			auto &scheduled = schedules[index].tracks;
			const auto same = std::find_if(
					scheduled.begin(), scheduled.end(), [&](const auto &old) {
						return old.service == track.service &&
							   std::abs(old.at - track.at) < 1.0;
					});
			if (same == scheduled.end())
				scheduled.push_back({track.service, track.at, track_half});
			else
				same->half = std::max(same->half, track_half);
		}
	}
	std::vector<std::optional<bool>> service_heavy(schedule_count);
	std::vector<bool> heavy_track(schedule_count, false);
	for (const auto &[id, crossing] : crossings) {
		(void)id;
		if (crossing.number >= schedule_count)
			continue;
		if (crossing.heavy_track)
			heavy_track[crossing.number] = true;
		if (crossing.service_heavy.value_or(false))
			service_heavy[crossing.number] = true;
		else if (crossing.service_heavy && !service_heavy[crossing.number])
			service_heavy[crossing.number] = false;
	}
	for (auto &[id, crossing] : crossings) {
		(void)id;
		if (crossing.number < schedule_count) {
			crossing.heavy_track = heavy_track[crossing.number];
			if (service_heavy[crossing.number])
				crossing.service_heavy = service_heavy[crossing.number];
		}
	}
	return schedules;
}

// Rust also closes an unmarked crossing where a mapped footway crosses an at-grade
// railway. Keep those pedestrian-only crossings in the same timetable namespace as
// road crossings so the walker pack can wait on the same train state.
void add_footpath_crossings(
		std::vector<element_processing::level_crossings::CrossingSchedule> &schedules,
		const std::vector<ProcessedElement> &elements,
		const trains::TrainRouteNetwork &train_network, double metres)
{
	using Point = std::pair<double, double>;
	struct Segment
	{
		Point a, b;
	};
	struct Hit
	{
		Point at, track;
		double sine{};
	};
	constexpr double CELL = 64.0;
	constexpr double MIN_SINE = 0.42261826174069944; // sin(25 degrees)
	const auto cell = [=](double value) {
		return static_cast<int>(std::floor(value / CELL));
	};
	const auto unit = [](double x, double z) -> std::optional<Point> {
		const double length = std::hypot(x, z);
		if (length <= 1e-9)
			return std::nullopt;
		return Point{x / length, z / length};
	};
	const auto heading = [&](const std::vector<Point> &points,
								 const std::vector<double> &arcs, std::size_t node) {
		const auto at = [&](double distance) {
			std::size_t segment = 0;
			double offset = distance;
			if (distance <= 0.0) {
				segment = 0;
			} else if (distance >= arcs.back()) {
				segment = points.size() - 2;
				offset = arcs.back() - arcs[segment] + distance - arcs.back();
			} else {
				const auto upper = std::upper_bound(arcs.begin(), arcs.end(), distance);
				segment = static_cast<std::size_t>(upper - arcs.begin() - 1);
				offset = distance - arcs[segment];
			}
			const double dx = points[segment + 1].first - points[segment].first;
			const double dz = points[segment + 1].second - points[segment].second;
			const double length = std::hypot(dx, dz);
			if (length <= 1e-9)
				return points[segment];
			return Point{points[segment].first + dx * offset / length,
					points[segment].second + dz * offset / length};
		};
		const auto before = at(arcs[node] - 1.5);
		const auto after = at(arcs[node] + 1.5);
		return unit(after.first - before.first, after.second - before.second)
				.value_or(Point{1.0, 0.0});
	};
	std::vector<Segment> tracks;
	std::map<std::pair<int, int>, std::vector<std::size_t>> grid;
	std::unordered_map<std::uint64_t, Point> on_track;
	for (const auto &element : elements) {
		if (!element.is_way())
			continue;
		const auto &way = element.as_way();
		const auto railway = way.tags.get("railway");
		if (railway != "rail" && railway != "light_rail" && railway != "tram" &&
				railway != "subway" && railway != "narrow_gauge" &&
				railway != "preserved")
			continue;
		if (!railways::is_at_grade_track(way))
			continue;
		std::vector<Point> points;
		std::vector<double> arcs{0.0};
		points.reserve(way.nodes.size());
		for (const auto &node : way.nodes) {
			points.emplace_back(node.x + 0.5, node.z + 0.5);
			if (points.size() > 1) {
				const auto &a = points[points.size() - 2];
				const auto &b = points.back();
				arcs.push_back(
						arcs.back() + std::hypot(b.first - a.first, b.second - a.second));
			}
		}
		for (std::size_t i = 0; i < way.nodes.size(); ++i)
			on_track[way.nodes[i].id] = heading(points, arcs, i);
		for (std::size_t i = 1; i < way.nodes.size(); ++i) {
			const Segment segment{points[i - 1], points[i]};
			const auto index = tracks.size();
			for (int gx = cell(std::min(segment.a.first, segment.b.first));
					gx <= cell(std::max(segment.a.first, segment.b.first)); ++gx)
				for (int gz = cell(std::min(segment.a.second, segment.b.second));
						gz <= cell(std::max(segment.a.second, segment.b.second)); ++gz)
					grid[{gx, gz}].push_back(index);
			tracks.push_back(segment);
		}
	}
	if (tracks.empty())
		return;
	std::vector<Hit> hits;
	std::map<std::pair<int, int>, std::vector<std::size_t>> hit_grid;
	const auto add_hit = [&](Point at, Point path, Point track) {
		const double sine =
				std::abs(path.first * track.second - path.second * track.first);
		if (sine < MIN_SINE)
			return;
		const auto gx = cell(at.first), gz = cell(at.second);
		for (int x = gx - 1; x <= gx + 1; ++x)
			for (int z = gz - 1; z <= gz + 1; ++z) {
				const auto found = hit_grid.find({x, z});
				if (found == hit_grid.end())
					continue;
				for (const auto existing : found->second)
					if (std::hypot(hits[existing].at.first - at.first,
								hits[existing].at.second - at.second) < 1.0)
						return;
			}
		const auto index = hits.size();
		hits.push_back({at, track, sine});
		hit_grid[{gx, gz}].push_back(index);
	};
	for (const auto &element : elements) {
		if (!element.is_way())
			continue;
		const auto &way = element.as_way();
		if (way.nodes.size() < 2 ||
				!element_processing::pedestrians::walk_density(way.tags) ||
				highways::cars::drivable(way.tags) ||
				(way.tags.contains("bridge") && way.tags.get("bridge") != "no") ||
				(way.tags.contains("tunnel") && way.tags.get("tunnel") != "no"))
			continue;
		std::vector<Point> points;
		std::vector<double> arcs{0.0};
		points.reserve(way.nodes.size());
		for (const auto &node : way.nodes) {
			points.emplace_back(node.x + 0.5, node.z + 0.5);
			if (points.size() > 1) {
				const auto &a = points[points.size() - 2];
				const auto &b = points.back();
				arcs.push_back(
						arcs.back() + std::hypot(b.first - a.first, b.second - a.second));
			}
		}
		for (std::size_t i = 0; i < way.nodes.size(); ++i) {
			const auto track = on_track.find(way.nodes[i].id);
			if (track != on_track.end())
				add_hit(points[i], heading(points, arcs, i), track->second);
		}
		for (std::size_t i = 1; i < way.nodes.size(); ++i) {
			const Point a = points[i - 1];
			const Point b = points[i];
			const auto path = unit(b.first - a.first, b.second - a.second);
			if (!path)
				continue;
			std::set<std::size_t> seen;
			for (int gx = cell(std::min(a.first, b.first));
					gx <= cell(std::max(a.first, b.first)); ++gx)
				for (int gz = cell(std::min(a.second, b.second));
						gz <= cell(std::max(a.second, b.second)); ++gz) {
					const auto bucket = grid.find({gx, gz});
					if (bucket == grid.end())
						continue;
					seen.insert(bucket->second.begin(), bucket->second.end());
				}
			for (const auto index : seen) {
				const auto &track_segment = tracks[index];
				const double rx = b.first - a.first, rz = b.second - a.second;
				const double sx = track_segment.b.first - track_segment.a.first;
				const double sz = track_segment.b.second - track_segment.a.second;
				const double denominator = rx * sz - rz * sx;
				if (std::abs(denominator) <= 1e-9)
					continue;
				const double qx = track_segment.a.first - a.first;
				const double qz = track_segment.a.second - a.second;
				const double t = (qx * sz - qz * sx) / denominator;
				const double u = (qx * rz - qz * rx) / denominator;
				if (t < 0.0 || t > 1.0 || u < 0.0 || u > 1.0)
					continue;
				const auto track = unit(sx, sz);
				if (track)
					add_hit({a.first + t * rx, a.second + t * rz}, *path, *track);
			}
		}
	}
	if (hits.empty())
		return;
	std::vector<trains::RoutePoint> positions;
	positions.reserve(hits.size());
	for (const auto &hit : hits)
		positions.push_back({hit.at.first, hit.at.second});
	const auto served = train_network.tracks_at(positions, 2.0);
	const double cluster_reach = 16.0 * metres / 2.0;
	std::vector<std::optional<std::size_t>> crossing_at(hits.size());
	for (std::size_t i = 0; i < hits.size() && i < served.size(); ++i) {
		if (served[i].empty())
			continue;
		std::optional<std::size_t> crossing_index;
		for (std::size_t j = 0; j < i; ++j) {
			if (!crossing_at[j])
				continue;
			if (std::hypot(hits[i].at.first - hits[j].at.first,
						hits[i].at.second - hits[j].at.second) <= cluster_reach) {
				crossing_index = crossing_at[j];
				break;
			}
		}
		if (!crossing_index) {
			crossing_index = schedules.size();
			schedules.emplace_back();
		}
		crossing_at[i] = crossing_index;
		auto &schedule = schedules[*crossing_index];
		const auto crossing = static_cast<std::uint32_t>(*crossing_index);
		schedule.walk_stops.push_back({crossing, hits[i].at, hits[i].track});
		for (const auto &track : served[i]) {
			const auto duplicate = std::find_if(
					schedule.tracks.begin(), schedule.tracks.end(), [&](const auto &old) {
						return old.service == track.service &&
							   std::abs(old.at - track.at) < 1.0;
					});
			if (duplicate == schedule.tracks.end())
				schedule.tracks.push_back({track.service, track.at, 3.0 / hits[i].sine});
		}
	}
}

element_processing::level_crossings::BreakMap build_crossing_breaks(
		const std::vector<ProcessedElement> &elements,
		const std::unordered_map<std::uint64_t, OpenCrossingInfo> &crossings,
		double scale)
{
	using BreakMap = element_processing::level_crossings::BreakMap;
	constexpr double MIN_SINE = 0.42261826174069944;
	constexpr double TRACK_HALF_M = 2.0;
	constexpr double BOOM_M = 2.0;
	constexpr double LINE_M = 1.5;
	constexpr double EXIT_M = 0.5;
	constexpr int KERB_REACH = 3;
	const double metres = std::max(scale, 0.6);
	BreakMap result;
	for (const auto &element : elements) {
		if (!element.is_way())
			continue;
		const auto &way = element.as_way();
		if (way.nodes.size() < 2 || !highways::cars::drivable(way.tags))
			continue;
		const auto highway = way.tags.get("highway");
		const int half =
				std::max(1, highways::highway_block_range(highway, way.tags, scale));
		std::vector<std::pair<double, double>> points;
		std::vector<double> arcs{0.0};
		points.reserve(way.nodes.size());
		for (const auto &node : way.nodes) {
			points.emplace_back(node.x + 0.5, node.z + 0.5);
			if (points.size() > 1) {
				const auto &a = points[points.size() - 2];
				const auto &b = points.back();
				arcs.push_back(
						arcs.back() + std::hypot(b.first - a.first, b.second - a.second));
			}
		}
		const auto line_at = [&](double distance) {
			std::size_t segment = 0;
			double offset = distance;
			if (distance >= arcs.back()) {
				segment = points.size() - 2;
				offset = distance - arcs[segment];
			} else if (distance > 0.0) {
				const auto upper = std::upper_bound(arcs.begin(), arcs.end(), distance);
				segment = static_cast<std::size_t>(upper - arcs.begin() - 1);
				offset = distance - arcs[segment];
			}
			const auto &[ax, az] = points[segment];
			const auto &[bx, bz] = points[segment + 1];
			const double length = std::hypot(bx - ax, bz - az);
			if (length < 1e-9)
				return points[segment];
			return std::pair{
					ax + (bx - ax) * offset / length, az + (bz - az) * offset / length};
		};
		std::vector<std::size_t> tagged;
		for (std::size_t i = 0; i < way.nodes.size(); ++i) {
			const auto found = crossings.find(way.nodes[i].id);
			if (way.nodes[i].tags.get("railway") == "level_crossing" &&
					found != crossings.end() && !found->second.rails.empty())
				tagged.push_back(i);
		}
		for (std::size_t begin = 0; begin < tagged.size();) {
			std::size_t end = begin + 1;
			while (end < tagged.size() &&
					arcs[tagged[end]] - arcs[tagged[end - 1]] <= 16.0 * metres)
				++end;
			const auto lo = tagged[begin];
			const auto hi = tagged[end - 1];
			const auto split = hi + 1 == way.nodes.size() ? hi : lo;
			const auto a = line_at(arcs[lo] - 4.0);
			const auto b = line_at(arcs[hi] + 4.0);
			const double road_length = std::hypot(b.first - a.first, b.second - a.second);
			if (road_length < 1e-9) {
				begin = end;
				continue;
			}
			const std::pair<double, double> road{(b.first - a.first) / road_length,
					(b.second - a.second) / road_length};
			const double across = half + KERB_REACH;
			double from = std::numeric_limits<double>::max();
			double to = std::numeric_limits<double>::lowest();
			for (std::size_t p = begin; p < end; ++p) {
				const auto index = tagged[p];
				const auto &crossing = crossings.at(way.nodes[index].id);
				const double at = arcs[index] - arcs[split];
				for (const auto &[ux, uz] : crossing.rails) {
					const double sine = std::abs(road.first * uz - road.second * ux);
					if (sine < MIN_SINE)
						continue;
					const double cosine = std::abs(road.first * ux + road.second * uz);
					const double reach =
							across * cosine / sine + TRACK_HALF_M * metres / sine;
					from = std::min(from, at - reach);
					to = std::max(to, at + reach);
				}
			}
			if (from <= to) {
				const auto crossing_id = crossings.at(way.nodes[lo].id).number;
				result[{way.id, way.nodes[split].id}] = {crossing_id,
						std::max(0.0, -from + (BOOM_M + LINE_M) * metres),
						std::max(0.0, -from + EXIT_M * metres),
						std::max(0.0, to + (BOOM_M + LINE_M) * metres),
						std::max(0.0, to + EXIT_M * metres)};
			}
			begin = end;
		}
	}
	return result;
}

struct CrossingDisplayPiece
{
	std::array<double, 3> at{};
	std::array<double, 3> size{};
	double roll{};
	const char *block{};
	bool dim{};
};

std::vector<CrossingDisplayPiece> standing_crossing_pieces(
		bool booms, double boom_m, bool road_right)
{
	constexpr double U = 1.0 / 32.0;
	constexpr double PI = 3.14159265358979323846;
	const auto piece = [=](std::array<double, 3> at, std::array<double, 3> size,
							   const char *block) {
		for (auto &value : at)
			value *= U;
		for (auto &value : size)
			value *= U;
		return CrossingDisplayPiece{at, size, 0.0, block, false};
	};
	std::vector<CrossingDisplayPiece> pieces{
			piece({0.0, 2.5, 0.0}, {12.0, 5.0, 12.0}, "minecraft:smooth_stone"),
			piece({0.0, 55.5, 0.0}, {4.0, 101.0, 4.0}, "minecraft:light_gray_concrete"),
			piece({0.0, 74.0, 0.0}, {24.0, 3.0, 3.0}, "minecraft:light_gray_concrete")};
	for (const double x : {-12.0, 12.0}) {
		pieces.push_back(
				piece({x, 74.0, 2.25}, {16.0, 16.0, 1.5}, "minecraft:black_concrete"));
		auto lens = piece({x, 74.0, 3.125}, {9.0, 9.0, 0.25}, "minecraft:red_concrete");
		lens.dim = true;
		pieces.push_back(lens);
	}
	for (const auto &[roll, z] : {std::pair{45.0, 3.0}, std::pair{-45.0, 3.25}}) {
		const double radians = roll * PI / 180.0;
		const double cosine = std::cos(radians), sine = std::sin(radians);
		for (const auto &[along, length, block] :
				{std::tuple{-16.0, 6.0, "minecraft:red_concrete"},
						std::tuple{0.0, 26.0, "minecraft:white_concrete"},
						std::tuple{16.0, 6.0, "minecraft:red_concrete"}}) {
			auto cross = piece(
					{along * cosine, 98.0 + along * sine, z}, {length, 6.0, 1.0}, block);
			cross.roll = roll;
			pieces.push_back(cross);
		}
	}
	if (!booms)
		return pieces;
	pieces.push_back(
			piece({0.0, 30.0, 7.75}, {14.0, 32.0, 11.5}, "minecraft:smooth_stone"));
	pieces.push_back(
			piece({0.0, 9.5, 7.5}, {10.0, 9.0, 7.0}, "minecraft:light_gray_concrete"));
	const double roll = road_right ? 80.0 : 100.0;
	const double radians = roll * PI / 180.0;
	const double cosine = std::cos(radians), sine = std::sin(radians);
	const auto along = [&](double distance) {
		return std::array{distance * cosine, 1.0 + distance * sine, 15.0 / 32.0};
	};
	const auto stripes =
			static_cast<std::size_t>(std::clamp(std::lround(boom_m / 0.5), 2l, 12l));
	const double stripe = boom_m / stripes;
	for (std::size_t i = 0; i < stripes; ++i) {
		const bool red = i % 2 == 1 || i + 1 == stripes;
		pieces.push_back({along(stripe * (static_cast<double>(i) + 0.5)),
				{stripe, 2.5 * U, 1.5 * U}, roll,
				red ? "minecraft:red_concrete" : "minecraft:white_concrete", false});
	}
	pieces.push_back({along(-12.0 * U), {24.0 * U, 5.0 * U, 4.0 * U}, roll,
			"minecraft:gray_concrete", false});
	return pieces;
}

void place_standing_crossing_displays(WorldEditor &editor, int x, int z, double facing_x,
		double facing_z, double reach_x, double reach_z, bool booms, double boom_m,
		double size, std::int64_t seed)
{
	constexpr double PI = 3.14159265358979323846;
	const double ground = editor.get_ground_level(x, z) + 1.0;
	const double centre_x = x + 0.5, centre_z = z + 0.5;
	const double yaw = std::atan2(-facing_x, facing_z) * 180.0 / PI;
	const std::array<double, 2> right{facing_z, -facing_x};
	const bool road_right = reach_x * right[0] + reach_z * right[1] > 0.0;
	const auto pieces = standing_crossing_pieces(booms, boom_m, road_right);
	for (std::size_t i = 0; i < pieces.size(); ++i) {
		const auto &part = pieces[i];
		const std::array<double, 3> dimensions{
				part.size[0] * size, part.size[1] * size, part.size[2] * size};
		const double radians = part.roll * PI / 180.0;
		const double sine = std::sin(radians / 2.0), cosine = std::cos(radians / 2.0);
		const double half_x = dimensions[0] / 2.0;
		const double half_y = dimensions[1] / 2.0;
		const double middle_x = half_x * std::cos(radians) - half_y * std::sin(radians);
		const double middle_y = half_x * std::sin(radians) + half_y * std::cos(radians);
		const std::array<double, 3> translation{part.at[0] * size - middle_x,
				part.at[1] * size - middle_y, part.at[2] * size - dimensions[2] / 2.0};
		nlohmann::json nbt{{"block_state", {{"Name", part.block}}},
				{"transformation",
						{{"left_rotation", {0.0f, 0.0f, static_cast<float>(sine),
												   static_cast<float>(cosine)}},
								{"right_rotation", {0.0f, 0.0f, 0.0f, 1.0f}},
								{"translation", translation}, {"scale", dimensions}}},
				{"Rotation", {static_cast<float>(yaw), 0.0f}}};
		if (part.dim)
			nbt["brightness"] = {{"sky", 11}, {"block", 4}};
		editor.add_block_display(centre_x, ground, centre_z,
				seed + static_cast<std::int64_t>(i), std::move(nbt));
	}
}

// Place the native gate displays; timetable changes are installed in the Java extras
// datapack after the completed rail network has resolved its track heights.
void place_open_level_crossing(WorldEditor &editor, const ProcessedNode &node,
		const OpenCrossingInfo *crossing, const RoadMaskBitmap &road_mask,
		const CoordinateBitmap &wall_footprints, const CoordinateBitmap &carriageway,
		bool drives_on_left, bool model_displays, bool block_displays)
{
	if (!crossing || !editor.owns(node.x, node.z) || crossing->roads.empty() ||
			crossing->rails.empty())
		return;
	const bool booms = crossing->barrier.value_or(
			crossing->service_heavy.value_or(crossing->heavy_track));
	const bool lamps = booms || crossing->light.value_or(true);
	if (!lamps)
		return;
	const auto cardinal = [](double dx, double dz) {
		if (std::abs(dx) >= std::abs(dz))
			return dx >= 0.0 ? std::tuple{"east", 1, 0} : std::tuple{"west", -1, 0};
		return dz >= 0.0 ? std::tuple{"south", 0, 1} : std::tuple{"north", 0, -1};
	};
	constexpr double PI = 3.14159265358979323846;
	const double size = std::clamp(editor.scale(), 0.6, 2.0);
	// Nearby tagged nodes share one timetable id, but each physical mast still
	// needs its own stable entity seed.
	const auto node_seed = static_cast<std::int64_t>(node.id & 0x0000FFFFFFFFFFFFULL) * 4;
	bool bell_assigned = false;
	for (const auto &gate :
			open_crossing_gates(node.x, node.z, *crossing, road_mask, drives_on_left)) {
		int cx = gate.x;
		int cz = gate.z;
		int curb = gate.curb;
		const double facing_x = gate.facing_x;
		const double facing_z = gate.facing_z;
		const double side_x = gate.side_x;
		const double side_z = gate.side_z;
		const double sign = gate.sign;
		// Rust tries the first cell beyond the road, then one cell toward the
		// road edge. A pole must not occupy a wall, mapped water, or a vehicle lane.
		bool found_stand = false;
		for (const int offset : {gate.curb, gate.curb - 1}) {
			const int candidate_x =
					static_cast<int>(std::floor(gate.base_x + side_x * offset));
			const int candidate_z =
					static_cast<int>(std::floor(gate.base_z + side_z * offset));
			if (wall_footprints.contains(candidate_x, candidate_z) ||
					carriageway.contains(candidate_x, candidate_z))
				continue;
			bool dry = true;
			for (int dx = -1; dx <= 1 && dry; ++dx)
				for (int dz = -1; dz <= 1; ++dz)
					if (editor.is_lc_water(candidate_x + dx, candidate_z + dz) ||
							editor.is_mapped_water(candidate_x + dx, candidate_z + dz)) {
						dry = false;
						break;
					}
			if (!dry)
				continue;
			cx = candidate_x;
			cz = candidate_z;
			curb = offset;
			found_stand = true;
			break;
		}
		if (!found_stand)
			continue;
		if (!editor.owns(cx, cz))
			continue;
		const int ground = editor.get_ground_level(cx, cz);
		const int head = ground + std::max(3, static_cast<int>(std::lround(3.3 * size)));
		if (model_displays) {
			const double yaw = std::atan2(-facing_x, facing_z) * 180.0 / PI;
			const auto model_nbt = [&](const std::string &model, double model_size,
										   double model_yaw,
										   std::vector<std::string> tags) {
				const auto look = vehicle_models::Look::plain(
						model, "std", "minecraft:black_concrete");
				auto nbt = vehicle_models::display_nbt(
						model, vehicle_models::item_model(look), model_size, false);
				nbt["item"]["components"]["minecraft:custom_data"] = {
						{"x", static_cast<std::int32_t>(crossing->number)}};
				nbt["Rotation"] = {static_cast<float>(model_yaw), 0.0f};
				nbt["Tags"] = std::move(tags);
				return nbt;
			};
			const double display_y = ground + 1.0;
			const double centre_x = cx + 0.5;
			const double centre_z = cz + 0.5;
			const std::string crossing_tag = "arnis.x" + std::to_string(crossing->number);
			std::vector<std::string> mast_tags{"arnis.xp", crossing_tag, "arnis.xlamp"};
			if (!bell_assigned) {
				mast_tags.emplace_back("arnis.xbell");
				bell_assigned = true;
			}
			editor.add_item_display(centre_x, display_y, centre_z,
					0x580000 + node_seed + static_cast<std::int64_t>(sign + 1.0),
					model_nbt("xing_light_off", 0.5 * size, yaw, std::move(mast_tags)));
			if (booms) {
				const double reach_x = -side_x;
				const double reach_z = -side_z;
				const double front_x = reach_z;
				const double front_z = -reach_x;
				const double boom_yaw = std::atan2(-front_x, front_z) * 180.0 / PI;
				const double boom_metres = std::clamp((curb - 0.25) / size, 1.5, 14.0);
				const double hinge_front = 15.0 / 32.0;
				const double hinge_up = 1.0;
				const auto seed =
						0x580000 + node_seed + static_cast<std::int64_t>(sign + 1.0) + 1;
				auto boom_nbt = model_nbt("xing_boom", 0.5 * size, boom_yaw,
						{"arnis.xp", crossing_tag, "arnis.xboom"});
				auto &transform = boom_nbt["transformation"];
				const double half_angle = 80.0 * PI / 360.0;
				transform["left_rotation"] = {0.0f, 0.0f,
						static_cast<float>(-std::sin(half_angle)),
						static_cast<float>(std::cos(half_angle))};
				transform["scale"][0] =
						transform["scale"][0].get<double>() * boom_metres / (4.0 * size);
				const double room = boom_metres + 4.0 * size * 0.25;
				boom_nbt["width"] = static_cast<float>(2.0 * room + 1.0);
				boom_nbt["height"] = static_cast<float>(room + 1.0);
				editor.add_item_display(centre_x + facing_x * hinge_front * size,
						display_y + hinge_up * size,
						centre_z + facing_z * hinge_front * size, seed,
						std::move(boom_nbt));
			}
			continue;
		}
		if (block_displays) {
			const double boom_m = std::clamp((curb - 0.25) / size, 1.5, 14.0);
			place_standing_crossing_displays(editor, cx, cz, facing_x, facing_z, -side_x,
					-side_z, booms, boom_m, size,
					0x5A0000 + node_seed + static_cast<std::int64_t>(sign + 1.0) * 16);
			continue;
		}
		editor.set_block_absolute(
				block_definitions::COBBLESTONE_WALL, cx, ground + 1, cz);
		for (int y = ground + 2; y < head; ++y)
			editor.set_block_absolute(block_definitions::IRON_BARS, cx, y, cz);
		editor.set_block_absolute(block_definitions::LIGHT_GRAY_CONCRETE, cx, head, cz);
		const auto [facing, fx, fz] = cardinal(facing_x, facing_z);
		editor.place_wall_banner(block_definitions::WHITE_WALL_BANNER, cx + fx, head,
				cz + fz, facing, "white", {{"red", "minecraft:cross"}});
		if (!booms)
			continue;
		const int bx = cx - fx, bz = cz - fz;
		// Rust leaves the raised, open boom beside the carriageway rather than
		// placing a solid block in a drivable lane.
		if (road_mask.contains(bx, bz))
			continue;
		const int boom_rows =
				std::clamp(static_cast<int>(std::lround(curb - 0.25)), 2, 8);
		const int boom_y = editor.get_ground_level(bx, bz);
		for (int row = 1; row <= boom_rows; ++row) {
			const Block &stripe = row % 2 == 0 || row == boom_rows
										  ? block_definitions::BRICK_WALL
										  : block_definitions::DIORITE_WALL;
			editor.set_block_absolute(stripe, bx, boom_y + row, bz);
		}
	}
}

// Keep the manifest's per-area generator version aligned with the Rust package
// version in Cargo.toml. The C++ library is built independently of Cargo.
constexpr char ARNIS_PACKAGE_VERSION[] = "3.3.0";
one_world::ElevationAffine one_world_elevation(const elevation::ElevationAffine &affine)
{
	return {affine.min_height_m, affine.blocks_per_meter, affine.ground_level,
			affine.soft_top
					? std::optional<one_world::SoftTop>(one_world::SoftTop{
							  affine.soft_top->knee_m, affine.soft_top->width_blocks})
					: std::nullopt};
}

int area_floor_for(const Ground *ground, const Args &args)
{
	if (!ground)
		return args.ground_level;
	int floor = ground->base_level(args.ground_level);
	if (!args.one_world_run || !args.disable_height_limit || !ground->elevation_enabled)
		return floor;
	std::optional<int> lowest;
	for (const auto &row : ground->elevation_grid)
		for (const float height : row)
			if (std::isfinite(height)) {
				const double floored = std::floor(static_cast<double>(height));
				const int y = floored <= std::numeric_limits<int>::min()
									  ? std::numeric_limits<int>::min()
							  : floored >= std::numeric_limits<int>::max()
									  ? std::numeric_limits<int>::max()
									  : static_cast<int>(floored);
				lowest = lowest ? std::min(*lowest, y) : y;
			}
	return lowest.value_or(floor);
}

std::shared_ptr<arnis::trees::RegionSelector> cached_region_selector(
		const std::filesystem::path &root, const std::string &realm, double latitude,
		double longitude, double scale, int ground_level, arnis::trees::TreeSize max_size,
		double blocks_per_meter, const std::vector<std::uint16_t> &ecoregion_ids,
		bool exclude_palms, bool wait_for_load = false,
		const std::optional<arnis::trees::SizeWeights> &size_weights = std::nullopt,
		std::shared_ptr<const arnis::trees::PackDir> pack_dir = {})
{
	// Tree pack loading eagerly opens every referenced schematic. Keep it out
	// of the synchronous generation path so terrain and structures can proceed.
	using Selector = std::shared_ptr<arnis::trees::RegionSelector>;
	// Rust loads the pack at every scale, but only attaches area-specific mixes
	// when schematic trees can actually be placed. Tiny-scale worlds use the
	// compact procedural tree path, so decoding cross-pack communities there is
	// wasted work and must not alter the selected pack.
	const auto effective_ecoregion_ids =
			scale >= MICRO_TREE_MAX_SCALE ? ecoregion_ids : std::vector<std::uint16_t>{};
	struct CacheState
	{
		struct Job
		{
			Selector selector;
			bool complete{};
			std::uint64_t used{};
		};
		std::mutex mutex;
		std::condition_variable ready;
		std::unordered_map<std::string, std::shared_ptr<Job>> selectors;
		std::uint64_t clock{};
		unsigned active_loaders{};
		void trim()
		{
			// Keep four completed location-specific selectors. Active callers and
			// waiters retain their own references, so eviction cannot invalidate them.
			for (;;) {
				std::size_t completed = 0;
				auto oldest = selectors.end();
				for (auto it = selectors.begin(); it != selectors.end(); ++it) {
					if (!it->second->complete)
						continue;
					++completed;
					if (oldest == selectors.end() ||
							it->second->used < oldest->second->used)
						oldest = it;
				}
				if (completed <= 4)
					return;
				selectors.erase(oldest);
			}
		}
	};
	// The initializer is detached so process shutdown must not destroy its cache
	// while the tree pack is still being read.
	static CacheState *state = new CacheState;
	// A selector retains location-specific latitude rules and may resolve its
	// default realm from the coordinates. Keep selectors for distinct locations
	// separate even when their other loading parameters match.
	const auto key =
			root.string() + "|" + realm + "|" +
			std::to_string(std::bit_cast<std::uint64_t>(latitude)) + "|" +
			std::to_string(std::bit_cast<std::uint64_t>(longitude)) + "|" +
			std::to_string(std::bit_cast<std::uint64_t>(scale)) + "|" +
			std::to_string(ground_level) + "|" +
			std::to_string(static_cast<int>(max_size)) + "|" +
			std::to_string(std::bit_cast<std::uint64_t>(blocks_per_meter)) + "|" +
			(exclude_palms ? "exclude-palms" : "include-palms") + "|" +
			(size_weights ? size_weights->key() : "default-weights") + "|" +
			(pack_dir ? pack_dir->root().lexically_normal().string() : "bundled") +
			(pack_dir && pack_dir->mode() == arnis::trees::TreePackMode::Replace
							? "|replace"
							: "|add") +
			[&] {
				std::string suffix;
				for (const auto id : effective_ecoregion_ids)
					suffix += "|" + std::to_string(id);
				return suffix;
			}();
	std::shared_ptr<CacheState::Job> job;
	{
		std::unique_lock lock(state->mutex);
		if (const auto it = state->selectors.find(key); it != state->selectors.end()) {
			job = it->second;
			job->used = ++state->clock;
			if (job->complete)
				return job->selector;
			if (!wait_for_load)
				return {};
			state->ready.wait(lock, [&] { return job->complete; });
			return job->selector;
		}
		job = std::make_shared<CacheState::Job>();
		job->used = ++state->clock;
		state->selectors.emplace(key, job);
	}
	auto load = [root, realm, latitude, longitude, scale, ground_level, max_size,
						blocks_per_meter, effective_ecoregion_ids, exclude_palms,
						size_weights, pack_dir, job] {
		{
			std::unique_lock lock(state->mutex);
			state->ready.wait(lock, [&] { return state->active_loaders < 2; });
			++state->active_loaders;
		}
		Selector result;
		try {
			auto loaded = arnis::trees::RegionSelector::load_for_location(latitude,
					longitude, root, scale, ground_level,
					arnis::trees::SizeFilter::up_to(max_size), blocks_per_meter,
					realm.empty() ? std::nullopt : std::optional<std::string>(realm),
					effective_ecoregion_ids, exclude_palms, size_weights, pack_dir);
			if (loaded) {
				// Rust's TreePackSource::load reports the selected realm, community
				// counts and enabled size tiers when the pack is first loaded. The
				// cached C++ selector reports once at cache population, not on every
				// mapgen worker that reuses it.
				loaded->report();
				result = std::make_shared<arnis::trees::RegionSelector>(
						std::move(*loaded));
			}
		} catch (...) {
			// A missing or malformed regional pack disables this optional source.
		}
		{
			std::lock_guard lock(state->mutex);
			job->selector = std::move(result);
			job->complete = true;
			job->used = ++state->clock;
			--state->active_loaders;
			state->trim();
		}
		state->ready.notify_all();
	};
	try {
		std::thread(load).detach();
	} catch (...) {
		// Thread resource exhaustion must not leave a pending job/waiter stranded.
		load();
	}
	if (wait_for_load) {
		std::unique_lock lock(state->mutex);
		state->ready.wait(lock, [&] { return job->complete; });
		return job->selector;
	}
	return {};
}

}

// Helper functions for ground fill area detection
namespace
{

// Rust's cave module deliberately uses one fixed, world-independent seed so
// streamed/tiled generation produces the same cave geometry at every entry
// point.  Deriving this from the current bbox makes neighboring generation
// requests disagree at their seams.
constexpr std::int64_t CAVE_SEED = 0xCA7ECA7E;

std::optional<std::string> decal_texture(
		const decals::DecalRegistry &registry, int map_id)
{
	const auto tile = registry.tile(map_id);
	if (!tile)
		return std::nullopt;
	const auto &[key, tile_x, tile_y] = *tile;
	const auto canvas = decals::render(key);
	constexpr std::uint32_t size = decals::TILE;
	std::vector<std::uint8_t> rgba(std::size_t(size) * size * 4);
	for (std::uint32_t y = 0; y < size; ++y)
		for (std::uint32_t x = 0; x < size; ++x) {
			const auto color = canvas.get(int(tile_x * size + x), int(tile_y * size + y));
			const auto [r, g, b] = map_palette::map_color_rgb(color);
			const auto offset = (std::size_t(y) * size + x) * 4;
			rgba[offset] = r;
			rgba[offset + 1] = g;
			rgba[offset + 2] = b;
			rgba[offset + 3] = color == TRANSPARENT ? 0 : 255;
		}
	const auto png = encodePNG(rgba.data(), size, size, 6);
	return "[png:" + base64_encode(png);
}

#if defined(__APPLE__)
std::optional<std::uint64_t> macos_available_memory_mb()
{
	std::uint32_t level = 0;
	size_t level_size = sizeof(level);
	if (sysctlbyname("kern.memorystatus_level", &level, &level_size, nullptr, 0) != 0 ||
			level_size != sizeof(level) || level == 0 || level > 100)
		return std::nullopt;

	std::uint64_t total = 0;
	size_t total_size = sizeof(total);
	if (sysctlbyname("hw.memsize", &total, &total_size, nullptr, 0) != 0 ||
			total_size != sizeof(total))
		return std::nullopt;

	return (total / 100 * level) / (1024 * 1024);
}
#endif

std::uint64_t available_memory_mb()
{
#if defined(_WIN32)
	MEMORYSTATUSEX memory{};
	memory.dwLength = sizeof(memory);
	return GlobalMemoryStatusEx(&memory) ? memory.ullAvailPhys / (1024 * 1024) : 0;
#elif defined(__APPLE__)
	// Match Rust's kernel memory-pressure estimate. Mach's free/inactive counts
	// omit compressed pages, which can otherwise make the scheduler believe a
	// busy but healthy system has only a few hundred MB available.
	if (const auto available = macos_available_memory_mb())
		return *available;
	vm_statistics64_data_t statistics{};
	mach_msg_type_number_t count = HOST_VM_INFO64_COUNT;
	vm_size_t page_size = 0;
	const auto host = mach_host_self();
	const auto page_status = host_page_size(host, &page_size);
	const auto stats_status =
			page_status == KERN_SUCCESS && page_size > 0
					? host_statistics64(host, HOST_VM_INFO64,
							  reinterpret_cast<host_info64_t>(&statistics), &count)
					: KERN_FAILURE;
	mach_port_deallocate(mach_task_self(), host);
	if (page_status != KERN_SUCCESS || page_size == 0 || stats_status != KERN_SUCCESS)
		return 0;
	return (std::uint64_t(statistics.free_count) + statistics.inactive_count +
				   statistics.speculative_count) *
		   page_size / (1024 * 1024);
#elif defined(__linux__)
	std::ifstream mem("/proc/meminfo");
	std::string key;
	std::uint64_t kb;
	while (mem >> key >> kb) {
		if (key == "MemAvailable:")
			return kb / 1024;
		std::string unit;
		std::getline(mem, unit);
	}
	return 0;
#else
	return 0;
#endif
}

std::uint64_t available_memory_mb(const Args &args)
{
	if (args.ram_budget_mb && *args.ram_budget_mb > 0)
		return *args.ram_budget_mb;
	return available_memory_mb();
}

std::uint64_t per_region_estimate_mb(bool fillground)
{
	constexpr std::uint64_t BASE_REGION_MB = 26;
	constexpr int VANILLA_SPAN =
			world_editor::DEFAULT_MAX_Y - world_editor::DEFAULT_MIN_Y;
	const auto span = static_cast<std::uint64_t>(
			std::max(world_editor::terrain_top_y() - world_editor::terrain_floor_y(),
					VANILLA_SPAN));
	return fillground ? BASE_REGION_MB * span / static_cast<std::uint64_t>(VANILLA_SPAN)
					  : BASE_REGION_MB;
}

std::size_t tile_processing_threads(
		std::size_t pool_threads, std::uint64_t available_mb, bool fillground)
{
	pool_threads = std::max<std::size_t>(1, pool_threads);
	if (available_mb == 0)
		return pool_threads;
	constexpr std::uint64_t TILE_RAM_BUDGET_PERCENT = 20;
	constexpr std::uint64_t REGIONS_PER_TILE_ESTIMATE = 2;
	const auto per_tile_mb =
			std::max<std::uint64_t>(1, per_region_estimate_mb(fillground)) *
			REGIONS_PER_TILE_ESTIMATE;
	const auto tile_budget_mb = (available_mb / 100) * TILE_RAM_BUDGET_PERCENT +
								(available_mb % 100) * TILE_RAM_BUDGET_PERCENT / 100;
	const auto memory_bound = std::max<std::uint64_t>(1, tile_budget_mb / per_tile_mb);
	return std::min<std::size_t>(
			pool_threads, memory_bound > std::numeric_limits<std::size_t>::max()
								  ? std::numeric_limits<std::size_t>::max()
								  : static_cast<std::size_t>(memory_bound));
}

} // anonymous namespace

bool should_stream_to_disk(
		std::size_t tile_count, std::uint64_t available_mb, bool fillground)
{
	// Rust streams Java regions by default so peak RAM and output don't depend on
	// the host's current free-memory estimate. Keep the explicit opt-out for
	// callers that prefer to retain the complete world in memory.
	(void)tile_count;
	(void)available_mb;
	(void)fillground;
	const char *setting = std::getenv("ARNIS_STREAM_TO_DISK");
	return !setting || std::string_view(setting) != "0";
}

bool should_stream_to_disk(std::size_t tile_count, bool fillground)
{
	return should_stream_to_disk(tile_count, available_memory_mb(), fillground);
}

bool should_use_parallel_tiles(
		std::size_t tile_count, bool java_format, bool bedrock_format)
{
	// Match Rust: Java and Bedrock writers can use independent tile editors;
	// Luanti retains ordered writes because its editor carries per-game state.
	return (java_format || bedrock_format) && tile_count >= 3;
}

GenerationFeatureFlags generation_features(
		bool java_format, bool luanti_format, bool map_item, bool map_preview)
{
	GenerationFeatureFlags f;
	f.map_item = map_item && java_format;
	f.map_preview = map_preview && !luanti_format;
	f.branding = java_format;
	f.map_decals = java_format;
	return f;
}

GenerationTilePolicy generation_tile_policy(
		std::size_t tile_count, bool java_format, bool fillground, bool bedrock_format)
{
	return {should_use_parallel_tiles(tile_count, java_format, bedrock_format),
			// Rust's eviction path is Java-region specific. Bedrock may parallelize
			// tile placement, but neither Bedrock nor Luanti inherits Java streaming.
			java_format && should_stream_to_disk(tile_count, fillground)};
}

using FillExpirations = std::unordered_map<std::size_t, std::vector<std::uint64_t>>;

FillExpirations fills_expiring_at(
		const std::unordered_map<std::uint64_t, std::size_t> &last_use)
{
	FillExpirations result;
	for (const auto &[way_id, index] : last_use)
		result[index].push_back(way_id);
	return result;
}

void release_finished_fills(
		FloodFillCache &cache, const FillExpirations &expiring_at, std::size_t index)
{
	if (const auto found = expiring_at.find(index); found != expiring_at.end())
		for (const auto way_id : found->second)
			cache.remove_way(way_id);
}

std::unordered_map<std::uint64_t, std::size_t> compute_last_fill_use(
		const std::vector<ProcessedElement> &elements,
		const std::vector<std::pair<std::size_t, std::size_t>> &element_tasks,
		const std::unordered_map<std::uint64_t, std::uint64_t> &part_groups,
		const std::unordered_map<std::uint64_t, std::vector<std::uint64_t>>
				&group_members)
{
	std::unordered_map<std::uint64_t, std::size_t> result;
	auto record_last_use = [&](std::uint64_t id, std::size_t index) {
		auto [it, inserted] = result.emplace(id, index);
		if (!inserted)
			it->second = std::max(it->second, index);
	};
	auto record_with_siblings = [&](std::uint64_t id, std::size_t index) {
		record_last_use(id, index);
		const auto group = part_groups.find(id);
		const auto seed = group == part_groups.end() ? id : group->second;
		for (const auto key : {osm_parser::group_key(seed), osm_parser::group_key(id)}) {
			if (const auto members = group_members.find(key);
					members != group_members.end())
				for (const auto sibling_id : members->second)
					record_last_use(sibling_id, index);
		}
	};
	for (std::size_t task_index = 0; task_index < element_tasks.size(); ++task_index) {
		const auto &element = elements[element_tasks[task_index].first];
		if (element.is_way()) {
			record_with_siblings(element.as_way().id, task_index);
		} else if (element.is_relation()) {
			record_with_siblings(element.as_relation().id, task_index);
			for (const auto &member : element.as_relation().members)
				record_with_siblings(member.way->id, task_index);
		}
	}
	return result;
}

struct TileFillReaders
{
	std::vector<std::vector<std::uint64_t>> tile_ids;
	std::unordered_map<std::uint64_t, std::size_t> remaining_readers;
};

TileFillReaders compute_tile_fill_readers(
		const std::vector<std::vector<std::size_t>> &tile_assignments,
		const std::vector<ProcessedElement> &elements,
		const std::unordered_map<std::uint64_t, std::uint64_t> &part_groups,
		const std::unordered_map<std::uint64_t, std::vector<std::uint64_t>>
				&group_members,
		const FloodFillCache &cache)
{
	TileFillReaders result;
	result.tile_ids.reserve(tile_assignments.size());
	for (const auto &assigned : tile_assignments) {
		std::vector<std::uint64_t> ids;
		auto add_with_siblings = [&](std::uint64_t id) {
			ids.push_back(id);
			const auto group = part_groups.find(id);
			const auto seed = group == part_groups.end() ? id : group->second;
			for (const auto key :
					{osm_parser::group_key(seed), osm_parser::group_key(id)})
				if (const auto members = group_members.find(key);
						members != group_members.end())
					ids.insert(ids.end(), members->second.begin(), members->second.end());
		};
		for (const auto element_index : assigned) {
			const auto &element = elements[element_index];
			if (element.is_way()) {
				add_with_siblings(element.as_way().id);
			} else if (element.is_relation()) {
				add_with_siblings(element.as_relation().id);
				for (const auto &member : element.as_relation().members)
					add_with_siblings(member.way->id);
			}
		}
		ids.erase(std::remove_if(ids.begin(), ids.end(),
						  [&](std::uint64_t id) { return !cache.contains(id); }),
				ids.end());
		std::sort(ids.begin(), ids.end());
		ids.erase(std::unique(ids.begin(), ids.end()), ids.end());
		for (const auto id : ids)
			++result.remaining_readers[id];
		result.tile_ids.push_back(std::move(ids));
	}
	return result;
}

void release_tile_fills(const std::vector<std::uint64_t> &ids,
		std::unordered_map<std::uint64_t, std::size_t> &remaining_readers,
		FloodFillCache &cache)
{
	for (const auto id : ids) {
		const auto found = remaining_readers.find(id);
		if (found == remaining_readers.end() || found->second == 0)
			continue;
		if (--found->second == 0) {
			cache.release(id);
			remaining_readers.erase(found);
		}
	}
}

namespace
{

bool is_closed_ring(const std::vector<ProcessedNode> &nodes)
{
	return nodes.size() >= 4 && nodes.front().x == nodes.back().x &&
		   nodes.front().z == nodes.back().z;
}

bool tag_is(const tags_t &tags, const std::string &key, const std::string &value)
{
	const auto it = tags.find(key);
	return it != tags.end() && it->second == value;
}

double ring_area(const std::vector<ProcessedNode> &nodes)
{
	if (nodes.size() < 3)
		return 0.0;
	double twice_area = 0.0;
	for (size_t i = 0; i < nodes.size(); ++i) {
		const auto &a = nodes[i];
		const auto &b = nodes[(i + 1) % nodes.size()];
		twice_area += static_cast<double>(a.x) * b.z - static_cast<double>(b.x) * a.z;
	}
	return std::abs(twice_area * 0.5);
}

bool landuse_paints_ground(const tags_t &tags)
{
	return element_processing::landuse_paints_ground(tags);
}

std::optional<double> ground_fill_area(const ProcessedElement &element)
{
	double area = 0.0;
	if (element.is_way()) {
		const auto &way = element.as_way();
		const auto &tags = way.tags;
		if (tags.contains("building") || tags.contains("building:part") ||
				tags.contains("highway"))
			return std::nullopt;
		bool fills = false;
		if (swimming_pools::is_swimming_pool(tags) || golf::claims(tags) ||
				cemetery::claims(tags) || camp_sites::claims(tags))
			fills = true;
		else if (tags.contains("landuse"))
			fills = landuse_paints_ground(tags);
		else if (tags.contains("natural")) {
			const auto natural = tags.find("natural");
			fills = natural->second != "tree_row" && !tag_is(tags, "amenity", "fountain");
		} else if (tags.contains("amenity")) {
			fills = false;
		} else if (tags.contains("leisure")) {
			fills = true;
		} else {
			fills = tag_is(tags, "place", "square");
		}
		if (!fills)
			return std::nullopt;
		area = ring_area(way.nodes);
	} else if (element.is_relation()) {
		const auto &rel = element.as_relation();
		const auto &tags = rel.tags;
		const auto area_kind = element_processing::relation_area(tags);
		const bool draws_ground =
				area_kind == element_processing::RelationArea::Natural ||
				area_kind == element_processing::RelationArea::Leisure ||
				area_kind == element_processing::RelationArea::Golf ||
				area_kind == element_processing::RelationArea::Grounds ||
				area_kind == element_processing::RelationArea::Pool ||
				(area_kind == element_processing::RelationArea::Landuse &&
						element_processing::landuse_paints_ground(tags));
		if (!draws_ground)
			return std::nullopt;
		double outer_area = 0.0;
		double inner_area = 0.0;
		for (const auto &member : rel.members) {
			if (member.role == ProcessedMemberRole::Outer)
				outer_area += ring_area(member.way->nodes);
			else if (member.role == ProcessedMemberRole::Inner)
				inner_area += ring_area(member.way->nodes);
		}
		area = outer_area > inner_area ? outer_area - inner_area : outer_area;
	} else {
		return std::nullopt;
	}
	return area > 0.0 ? std::optional<double>(area) : std::nullopt;
}

std::vector<size_t> ground_fill_area_order(const std::vector<ProcessedElement> &elements)
{
	std::vector<size_t> order(elements.size());
	std::iota(order.begin(), order.end(), 0);
	std::vector<size_t> slots;
	std::vector<double> areas;
	for (size_t i = 0; i < elements.size(); ++i) {
		if (const auto area = ground_fill_area(elements[i])) {
			slots.push_back(i);
			areas.push_back(*area);
		}
	}
	const size_t count = slots.size();
	if (count < 2)
		return order;

	// src[k] is the compact area index that belongs at slots[k].
	std::vector<size_t> src(count);
	std::iota(src.begin(), src.end(), 0);
	std::stable_sort(src.begin(), src.end(), [&](size_t a, size_t b) {
		// Match Rust's f64::total_cmp, including signed zeroes and NaNs.
		const auto total_order_key = [](double value) {
			const auto bits = std::bit_cast<std::uint64_t>(value);
			constexpr std::uint64_t sign = std::uint64_t{1} << 63;
			return (bits & sign) ? ~bits : (bits ^ sign);
		};
		const auto area_a = total_order_key(areas[a]);
		const auto area_b = total_order_key(areas[b]);
		if (area_a != area_b)
			return area_a < area_b;
		return elements[slots[a]].id() < elements[slots[b]].id();
	});

	// At each ground-fill slot, select the source element in ascending-area order.
	for (size_t k = 0; k < count; ++k)
		order[slots[k]] = slots[src[k]];
	return order;
}

void sort_ground_fill_areas(std::vector<ProcessedElement> &elements)
{
	auto order = ground_fill_area_order(elements);
	// ground_fill_area_order maps each destination slot to the source element
	// that belongs there. To apply that permutation by swaps, invert it first:
	// Rust's sort_ground_fill_areas stores this source-to-destination mapping
	// (`dest`) and swaps only while an element has not reached its destination.
	std::vector<size_t> dest(order.size());
	for (size_t destination = 0; destination < order.size(); ++destination)
		dest[order[destination]] = destination;
	for (size_t k = 0; k < order.size(); ++k)
		while (dest[k] != k) {
			const size_t target = dest[k];
			std::swap(elements[k], elements[target]);
			std::swap(dest[k], dest[target]);
		}
}

bool is_water_polygon_way(const ProcessedWay &way)
{
	return tag_is(way.tags, "natural", "water") || tag_is(way.tags, "natural", "bay") ||
		   tag_is(way.tags, "waterway", "riverbank") ||
		   tag_is(way.tags, "landuse", "reservoir") || way.tags.contains("water");
}

bool is_water_relation(const ProcessedRelation &rel)
{
	return rel.tags.contains("water") || tag_is(rel.tags, "natural", "water") ||
		   tag_is(rel.tags, "natural", "bay") ||
		   tag_is(rel.tags, "waterway", "riverbank") ||
		   tag_is(rel.tags, "landuse", "reservoir");
}

int waterway_width(const ProcessedWay &way)
{
	const auto it_width = way.tags.find("width");
	if (it_width != way.tags.end()) {
		try {
			return std::max(1, static_cast<int>(std::round(std::stod(it_width->second))));
		} catch (...) {
		}
	}
	const auto it = way.tags.find("waterway");
	if (it == way.tags.end())
		return 1;
	if (it->second == "river")
		return 8;
	if (it->second == "canal")
		return 5;
	if (it->second == "stream" || it->second == "drain")
		return 2;
	return 3;
}

std::pair<std::size_t, std::size_t> grid_index_for(
		int x, int z, const XZBBox &xzbbox, std::size_t width, std::size_t height)
{
	const double xr = std::clamp(static_cast<double>(x - xzbbox.min_x()) /
										 static_cast<double>(std::max<int>(
												 1, xzbbox.max_x() - xzbbox.min_x())),
			0.0, 1.0);
	const double zr = std::clamp(static_cast<double>(z - xzbbox.min_z()) /
										 static_cast<double>(std::max<int>(
												 1, xzbbox.max_z() - xzbbox.min_z())),
			0.0, 1.0);
	const auto gx = std::min<std::size_t>(
			static_cast<std::size_t>(std::llround(xr * static_cast<double>(width - 1))),
			width - 1);
	const auto gz = std::min<std::size_t>(
			static_cast<std::size_t>(std::llround(zr * static_cast<double>(height - 1))),
			height - 1);
	return {gx, gz};
}

bool point_in_ring(double px, double pz, const std::vector<ProcessedNode> &ring)
{
	bool inside = false;
	for (std::size_t i = 0, j = ring.size() - 1; i < ring.size(); j = i++) {
		const double xi = ring[i].x;
		const double zi = ring[i].z;
		const double xj = ring[j].x;
		const double zj = ring[j].z;
		if (((zi > pz) != (zj > pz)) && (px < (xj - xi) * (pz - zi) / (zj - zi) + xi))
			inside = !inside;
	}
	return inside;
}

void mark_grid_radius(
		land_cover::LandCoverData &lc, const XZBBox &xzbbox, int x, int z, int radius)
{
	if (lc.width == 0 || lc.height == 0)
		return;
	for (int dz = -radius; dz <= radius; ++dz) {
		for (int dx = -radius; dx <= radius; ++dx) {
			if (dx * dx + dz * dz > radius * radius)
				continue;
			const auto [gx, gz] =
					grid_index_for(x + dx, z + dz, xzbbox, lc.width, lc.height);
			lc.grid[gz][gx] = land_cover::LC_WATER;
		}
	}
}

void mark_polygon(land_cover::LandCoverData &lc, const XZBBox &xzbbox,
		const std::vector<ProcessedNode> &outer,
		const std::vector<std::vector<ProcessedNode>> &inners)
{
	if (!is_closed_ring(outer))
		return;
	int min_x = xzbbox.max_x();
	int max_x = xzbbox.min_x();
	int min_z = xzbbox.max_z();
	int max_z = xzbbox.min_z();
	for (const auto &n : outer) {
		min_x = std::min(min_x, n.x);
		max_x = std::max(max_x, n.x);
		min_z = std::min(min_z, n.z);
		max_z = std::max(max_z, n.z);
	}
	min_x = std::max(min_x, xzbbox.min_x());
	max_x = std::min(max_x, xzbbox.max_x());
	min_z = std::max(min_z, xzbbox.min_z());
	max_z = std::min(max_z, xzbbox.max_z());
	if (min_x > max_x || min_z > max_z)
		return;

	for (int z = min_z; z <= max_z; ++z) {
		for (int x = min_x; x <= max_x; ++x) {
			if (!point_in_ring(static_cast<double>(x) + 0.5, static_cast<double>(z) + 0.5,
						outer))
				continue;
			bool in_hole = false;
			for (const auto &inner : inners) {
				if (is_closed_ring(inner) &&
						point_in_ring(static_cast<double>(x) + 0.5,
								static_cast<double>(z) + 0.5, inner)) {
					in_hole = true;
					break;
				}
			}
			if (in_hole)
				continue;
			const auto [gx, gz] = grid_index_for(x, z, xzbbox, lc.width, lc.height);
			lc.grid[gz][gx] = land_cover::LC_WATER;
		}
	}
}

land_cover::LandCoverData build_osm_water_land_cover(
		const std::vector<ProcessedElement> &elements, const XZBBox &xzbbox)
{
	// Source selection is isolated here; ESAWorldCover can replace this provider
	// without changing bridge repair or ground-generation consumers.
	const auto width = static_cast<std::size_t>(xzbbox.max_x() - xzbbox.min_x() + 1);
	const auto height = static_cast<std::size_t>(xzbbox.max_z() - xzbbox.min_z() + 1);
	land_cover::LandCoverData lc;
	if (width == 0 || height == 0)
		return lc;
	lc.width = width;
	lc.height = height;
	lc.grid.assign(height, std::vector<uint8_t>(width, 0));

	for (const auto &element : elements) {
		if (element.is_way()) {
			const auto &way = element.as_way();
			const auto waterway = way.tags.find("waterway");
			if (is_water_polygon_way(way) && is_closed_ring(way.nodes)) {
				if (auto clipped = clipping::clip_water_ring_to_bbox(way.nodes, xzbbox))
					mark_polygon(lc, xzbbox, *clipped, {});
			} else if (waterway != way.tags.end() && !way.nodes.empty()) {
				const int radius = std::max(1, waterway_width(way) / 2);
				for (std::size_t i = 1; i < way.nodes.size(); ++i) {
					const auto points = bresenham_line(way.nodes[i - 1].x, 0,
							way.nodes[i - 1].z, way.nodes[i].x, 0, way.nodes[i].z);
					for (const auto &[x, y, z] : points) {
						(void)y;
						mark_grid_radius(lc, xzbbox, x, z, radius);
					}
				}
			}
		} else if (element.is_relation()) {
			const auto &rel = element.as_relation();
			if (!is_water_relation(rel))
				continue;
			std::vector<std::vector<ProcessedNode>> outers;
			std::vector<std::vector<ProcessedNode>> inners;
			for (const auto &member : rel.members) {
				if (member.way->nodes.empty())
					continue;
				if (member.role == ProcessedMemberRole::Inner)
					inners.push_back(member.way->nodes);
				else if (member.role == ProcessedMemberRole::Outer)
					outers.push_back(member.way->nodes);
			}
			merge_way_segments(outers);
			merge_way_segments(inners);
			for (const auto &[members, cutting] :
					element_processing::hole_groups(outers, inners)) {
				std::vector<std::vector<ProcessedNode>> group_inners;
				group_inners.reserve(cutting.size());
				for (const auto index : cutting)
					group_inners.push_back(inners[index]);
				for (const auto index : members)
					if (auto clipped = clipping::clip_water_ring_to_bbox(
								outers[index], xzbbox))
						mark_polygon(lc, xzbbox, *clipped, group_inners);
			}
		}
	}

	bool any = false;
	for (const auto &row : lc.grid) {
		if (std::find(row.begin(), row.end(), land_cover::LC_WATER) != row.end()) {
			any = true;
			break;
		}
	}
	if (!any) {
		lc.grid.clear();
		lc.width = 0;
		lc.height = 0;
	}
	return lc;
}

}

void sort_elements_by_priority(std::vector<ProcessedElement> &elements)
{
	// Match the Rust GUI dispatch order: landuse is applied after other
	// features; the remaining elements follow osm_parser::get_priority().
	std::stable_sort(elements.begin(), elements.end(),
			[](const ProcessedElement &a, const ProcessedElement &b) {
				constexpr std::size_t PRIORITY_COUNT = 6;
				const bool a_landuse = osm_parser::get_priority(a) >= PRIORITY_COUNT &&
									   a.tags().contains("landuse");
				const bool b_landuse = osm_parser::get_priority(b) >= PRIORITY_COUNT &&
									   b.tags().contains("landuse");
				if (a_landuse != b_landuse)
					return !a_landuse;
				return osm_parser::get_priority(a) < osm_parser::get_priority(b);
			});
}

void prepare_elements_for_generation(std::vector<ProcessedElement> &elements)
{
	sort_elements_by_priority(elements);
	// Nested ground areas then render smallest-first, matching Rust's later pass.
	sort_ground_fill_areas(elements);
}

std::shared_ptr<mapillary::FacadeJob> start_mapillary_facade_job(
		const Args &args, const std::array<double, 4> &geo)
{
	mapillary::credits::reset();
	const bool geographic_bounds_valid =
			std::all_of(geo.begin(), geo.end(),
					[](double value) { return std::isfinite(value); }) &&
			geo[1] > geo[0] && geo[3] > geo[2];
	if (!geographic_bounds_valid || !args.mapillary_pipeline_on() || args.skip_osm() ||
			args.mapillary_probe)
		return {};

	const mapillary::BBox bbox{geo[0], geo[2], geo[1], geo[3]};
	mapillary::PipelineConfig config;
	config.bounds = {bbox.min_lon, bbox.min_lat, bbox.max_lon, bbox.max_lat};
	config.access_token = *args.mapillary_api_token();
	constexpr double pi = 3.14159265358979323846;
	constexpr double earth_radius_m = 6371000.0;
	const double mid_lat = 0.5 * (bbox.min_lat + bbox.max_lat);
	const double height_m = (bbox.max_lat - bbox.min_lat) * pi / 180.0 * earth_radius_m;
	const double width_m = (bbox.max_lon - bbox.min_lon) * pi / 180.0 * earth_radius_m *
						   std::cos(mid_lat * pi / 180.0);
	if (std::abs(width_m * height_m) > 100000.0)
		config.cache_only = "area is too large for a cold Mapillary facade run";
	auto overpass_fetcher =
			[](const retrieve_data::OverpassEndpoint &endpoint,
					const std::string &query) -> std::optional<std::string> {
		auto permit = net::request_permit();
		HTTPFetchRequest request;
		request.url = endpoint.url;
		request.method = HTTP_POST;
		request.fields.emplace("data", query);
		request.timeout = static_cast<long>(endpoint.timeout_seconds) * 1000L;
		request.connect_timeout = 10000L;
		request.useragent = retrieve_data::osm_user_agent();
		request.quiet = true;
		HTTPFetchResult response;
		httpfetch_sync(request, response);
		if (!response.succeeded || response.response_code < 200 ||
				response.response_code >= 300 || response.data.size() > 64 * 1024 * 1024)
			return std::nullopt;
		return std::move(response.data);
	};
	config.osm_fetch =
			mapillary::osm_fetch_config(bbox, args, std::move(overpass_fetcher));
	mapillary::Client client;
	return std::make_shared<mapillary::FacadeJob>(
			mapillary::FacadeJob::start(std::move(client), std::move(config)));
}

// Forward declarations for all element processing functions
namespace buildings
{
void generate_building_from_relation(
		WorldEditor &editor, const ProcessedRelation &relation, const Args &args);
void generate_building_from_relation(WorldEditor &editor,
		const ProcessedRelation &relation, const Args &args,
		const FloodFillCache &flood_fill_cache, const XZBBox &xzbbox,
		const CoordinateBitmap &building_passages,
		const interior_uses::InteriorUseIndex *interior_index,
		const RoadMaskBitmap *road_mask,
		const BuildingFootprintBitmap *building_footprints,
		const std::unordered_map<std::uint64_t, std::vector<std::uint64_t>>
				*group_members,
		const railways::RailPassages *rail_passages,
		const buildings::PartyTops *party_tops,
		const std::unordered_map<std::uint64_t, std::uint64_t> *relation_part_groups,
		const building_eras::EraIndex *era_index,
		const std::vector<building_values::EntryReliefAsset> *entry_reliefs);
std::optional<building_facade::FacadeAnchor> generate_buildings(WorldEditor *editor,
		ProcessedWay element, const Args &args,
		const std::optional<int> &relation_levels);
std::optional<building_facade::FacadeAnchor> generate_buildings(WorldEditor *editor,
		ProcessedWay element, const Args &args, const std::optional<int> &relation_levels,
		const FloodFillCache &flood_fill_cache, const CoordinateBitmap &building_passages,
		const std::vector<HolePolygon> *hole_polygons,
		std::optional<std::uint64_t> style_seed, const CoordinateBitmap *road_mask,
		const CoordinateBitmap *building_footprints,
		const std::unordered_map<std::uint64_t, std::vector<std::uint64_t>>
				*group_members,
		const interior_uses::InteriorUseIndex *interior_index,
		const railways::RailPassages *rail_passages,
		const buildings::NeighbourHeights *neighbour_heights,
		const buildings::InsetPlan *inset_plan, const buildings::PartyTops *party_tops,
		const building_eras::EraIndex *era_index,
		const std::vector<building_values::EntryReliefAsset> *entry_reliefs,
		const bridges::BridgeSurfaceMap *bridge_surface);
}

namespace highways
{
void generate_highways_internal(WorldEditor &editor, const ProcessedElement &element,
		const Args &args, const HighwayConnectivity &highway_connectivity,
		const FloodFillCache *flood_fill_cache,
		const std::optional<std::chrono::duration<double>> &floodfill_timeout,
		const RoadMaskBitmap &road_mask,
		const bridges::BridgeStructureMap &bridge_structures,
		const bridges::BridgeSurfaceMap &bridge_surface,
		const TunnelPortalMap &tunnel_portals,
		const road_markings::RoadMarkingIndex &markings,
		const CoordinateBitmap *tunnel_footprint,
		const CoordinateBitmap *building_footprints = nullptr,
		const CoordinateBitmap *wall_footprints = nullptr,
		std::vector<RoadStep> *road_steps = nullptr);

void generate_highways(WorldEditor &editor, const ProcessedElement &element,
		const Args &args, const std::vector<ProcessedElement> &all_elements,
		const std::optional<std::chrono::duration<double>> &floodfill_timeout);
void generate_highways(WorldEditor &editor, const ProcessedElement &element,
		const Args &args, const std::vector<ProcessedElement> &all_elements,
		const std::optional<std::chrono::duration<double>> &floodfill_timeout,
		const RoadMaskBitmap &road_mask,
		const bridges::BridgeStructureMap &bridge_structures,
		const bridges::BridgeSurfaceMap &bridge_surface,
		const TunnelPortalMap &tunnel_portals,
		const CoordinateBitmap *tunnel_footprint = nullptr);
void generate_aeroway(WorldEditor &editor, const ProcessedWay &way, const Args &args);
void generate_aeroway(WorldEditor &editor, const ProcessedWay &way, const Args &args,
		const CoordinateBitmap &building_footprints);
void generate_aeroway(WorldEditor &editor, const ProcessedWay &way, const Args &args,
		const CoordinateBitmap &building_footprints,
		const FloodFillCache &flood_fill_cache);
void generate_helipad_node(WorldEditor &editor, const ProcessedNode &node,
		const Args &args, const CoordinateBitmap &building_footprints);
CoordinateBitmap collect_road_surface_coords(
		const std::vector<ProcessedElement> &elements, const WorldEditor &editor,
		const ::XZBBox &xzbbox, double scale, WaterDetail water_detail,
		const CoordinateBitmap *building_footprints,
		const CoordinateBitmap *wall_footprints, const CoordinateBitmap *mapped_paths);
CoordinateBitmap collect_carriageway_coords(const std::vector<ProcessedElement> &elements,
		const ::XZBBox &xzbbox, double scale);
CoordinateBitmap collect_building_passage_coords(
		const std::vector<ProcessedElement> &elements, const ::XZBBox &xzbbox,
		double scale);
}

namespace landuse
{
void generate_landuse(WorldEditor &editor, const ProcessedWay &way, const Args &args,
		FloodFillCache const &flood_fill_cache,
		BuildingFootprintBitmap const &building_footprints,
		const RoadMaskBitmap &road_mask, const bridges::BridgeSurfaceMap &bridge_surface);
void generate_landuse_from_relation(WorldEditor &editor, const ProcessedRelation &rel,
		const Args &args, FloodFillCache const &flood_fill_cache,
		BuildingFootprintBitmap const &building_footprints,
		const RoadMaskBitmap &road_mask, const bridges::BridgeSurfaceMap &bridge_surface);
void generate_place(WorldEditor &editor, const ProcessedWay &way, const Args &args,
		FloodFillCache const &flood_fill_cache);
}

namespace natural
{
void generate_natural(WorldEditor &editor, const ProcessedElement &element,
		const Args &args, FloodFillCache const &flood_fill_cache,
		BuildingFootprintBitmap const &building_footprints,
		const bridges::BridgeSurfaceMap &bridge_surface);
void generate_natural_from_relation(WorldEditor &editor, const ProcessedRelation &rel,
		const Args &args, FloodFillCache const &flood_fill_cache,
		BuildingFootprintBitmap const &building_footprints,
		const bridges::BridgeSurfaceMap &bridge_surface);
}

namespace amenities
{
void generate_amenities(
		WorldEditor &editor, const ProcessedElement &element, const Args &args);
void generate_amenities(WorldEditor &editor, const ProcessedElement &element,
		const Args &args, const FloodFillCache &flood_fill_cache,
		const RoadMaskBitmap &road_mask, const bridges::BridgeSurfaceMap &bridge_surface,
		const CoordinateBitmap &wall_footprints);
void drop_furniture_in_water(WorldEditor &editor);
}

namespace leisure
{
void generate_leisure(WorldEditor &editor, const ProcessedWay &way, const Args &args,
		FloodFillCache const &flood_fill_cache,
		BuildingFootprintBitmap const &building_footprints,
		const bridges::BridgeSurfaceMap &bridge_surface, const RoadMaskBitmap &road_mask);
void generate_leisure_from_relation(WorldEditor &editor, const ProcessedRelation &rel,
		const Args &args, FloodFillCache const &flood_fill_cache,
		BuildingFootprintBitmap const &building_footprints,
		const bridges::BridgeSurfaceMap &bridge_surface, const RoadMaskBitmap &road_mask);
}

namespace water_areas
{
StillWaterSurfaces prescan_still_surfaces(const std::vector<ProcessedElement> &elements,
		const Ground *ground, const XZBBox &xzbbox);
void generate_water_areas_from_relation(WorldEditor &editor, const ProcessedRelation &rel,
		const XZBBox &xzbbox, const water_depth::BigWaterField &bwf,
		const RoadMaskBitmap &road_mask, const RoadMaskBitmap *tunnel_footprint,
		const bridges::BridgeSurfaceMap &bridge_surface,
		std::optional<int> precomputed_surface);
void generate_water_area_from_way(WorldEditor &editor, const ProcessedWay &way,
		const water_depth::BigWaterField &bwf, const RoadMaskBitmap &road_mask,
		const RoadMaskBitmap *tunnel_footprint,
		const bridges::BridgeSurfaceMap &bridge_surface,
		std::optional<int> precomputed_surface);
}

namespace railways
{
void clear_rail_gauge(WorldEditor &editor, const CoordinateBitmap &building_footprints);
void generate_roller_coaster(WorldEditor &editor, const ProcessedWay &way);
void generate_railways(WorldEditor &editor, const ProcessedWay &element);
void generate_railways(WorldEditor &editor, const ProcessedWay &element,
		std::vector<std::tuple<int, int, int, bool>> &rail_tunnel_points,
		const bridge_styles::BridgeOutlineIndex &bridge_outlines,
		const CoordinateBitmap &road_mask, const CoordinateBitmap &building_footprints,
		const CoordinateBitmap &rail_mask,
		const bridges::BridgeStructureMap &bridge_structures,
		const bridges::BridgeSurfaceMap &bridge_surface,
		const railways::RailJoins &rail_joins);
CoordinateBitmap collect_at_grade_rail_mask(
		const std::vector<ProcessedElement> &elements, const XZBBox &xzbbox);
CoordinateBitmap collect_rail_bed(
		const std::vector<ProcessedElement> &elements, const XZBBox &xzbbox, int reach);
constexpr int BALLAST_REACH = 3;
void add_tunnel_footprint(const std::vector<ProcessedElement> &elements,
		const railways::RailJoins &joins, const XZBBox &xzbbox,
		CoordinateBitmap &footprint);
std::vector<highways::TunnelLight> carve_rail_tunnel_interior(WorldEditor &editor,
		const std::vector<std::tuple<int, int, int, bool>> &rail_tunnel_points);
}

namespace tourisms
{
void generate_tourisms(
		WorldEditor &editor, const ProcessedNode &node, const RoadMaskBitmap &road_mask);
}

namespace man_made
{
bool is_summit_cross(const tags_t &tags);
std::size_t drop_doubled_summit_crosses(
		std::vector<ProcessedElement> &elements, double scale);
std::vector<std::pair<int, int>> mapped_crane_points(
		const std::vector<ProcessedElement> &elements);
void generate_summit_cross(
		WorldEditor &editor, const ProcessedNode &node, const Args &args);
void generate_man_made(WorldEditor &editor, const ProcessedElement &element,
		const Args &args, const FloodFillCache &flood_fill_cache,
		const CoordinateBitmap &building_footprints);
void generate_man_made_nodes(WorldEditor &editor, const ProcessedNode &node);
void generate_man_made_nodes(WorldEditor &editor, const ProcessedNode &node,
		const Args &args, const CoordinateBitmap &building_footprints);
}

namespace doors
{
void generate_doors(WorldEditor &editor, const ProcessedNode &rel);
}

namespace historic
{
void generate_pyramid(WorldEditor &editor, const ProcessedWay &way, const Args &args,
		const FloodFillCache &flood_fill_cache);
void generate_historic(WorldEditor &editor, const ProcessedNode &node);
}

namespace power
{
void generate_power(WorldEditor &editor, const ProcessedElement &element);
void generate_power_nodes(WorldEditor &editor, const ProcessedNode &node);
}

namespace emergency
{
void generate_emergency(
		WorldEditor &editor, const ProcessedNode &node, const RoadMaskBitmap &road_mask);
}

namespace advertising
{
void generate_advertising(WorldEditor &editor, const ProcessedNode &node);
}

// Main generate_world function
bool generate_world(WorldEditor &editor,
		const std::vector<ProcessedElement> &input_elements, const Args &args_,
		FloodFillCache &flood_fill_cache,
		BuildingFootprintBitmap const &input_building_footprints, bool elements_prepared,
		const PreparedBuildingData *prepared_buildings, mapillary::FacadeJob *facade_job,
		std::optional<std::pair<int, int>> spawn_point,
		// fm: Immutable bridge profiles shared by streamed chunks.
		const bridges::BridgeContext *shared_bridges,
		const overture::OvertureHints *overture_hints,
		const std::vector<ProcessedElement> *whole_extract_elements)
// ===
{
	WriteBoundsRestore write_bounds_restore(editor);
	// Rust starts this best-effort sweep from both CLI and GUI entry points.
	// The C++ library has a single generation boundary, so do it here using
	// the caller-configured Arnis cache root; its daily stamp makes repeated
	// mapchunk/world requests cheap.
	elevation::spawn_throttled_cleanup(cache::base_directory());

	Args effective_args = args_;
	if (!effective_args.shapes &&
			(!effective_args.polygon.empty() || effective_args.polygon_file)) {
		std::string shape_error;
		if (!effective_args.resolve_shapes(&shape_error)) {
			const std::string message = "invalid polygon selection: " + shape_error;
			editor.report_generation_error(message);
			std::cerr << "Arnis generation error: " << message << '\n';
			return false;
		}
	}
	effective_args.apply_y_bounds();
	effective_args.apply_mode_defaults();
	effective_args.apply_body_defaults();
	effective_args.apply_feature_needs();
	surfaces::set_patches(effective_args.surface_patches);
	if (!effective_args.buildings) {
		// --no-buildings also makes building-only external work irrelevant; do
		// not reject a generation because a disabled facade directory is missing.
		effective_args.building_facades = false;
		effective_args.mapillary_facades = false;
		effective_args.mapillary_probe = false;
		effective_args.mapillary_facades_dir.reset();
		effective_args.mapillary_debug_dir.reset();
		effective_args.mapillary_facade_debug_dir.reset();
		effective_args.building_facades_dir.reset();
	}
	// Rust no longer exposes a roof-generation toggle: roof handling is always
	// part of building generation. Keep the legacy C++ field for source
	// compatibility, but normalize it at the pipeline boundary.
	effective_args.roof = true;
	const Args &args = effective_args;
	// Rust keeps mapped sidewalks distinct from a street's parking rows, except
	// in One World pieces where independently clipped paths would create seams.
	editor.set_narrow_to_paths(!args.one_world_enabled());
	// Rust's offline policy is scoped to one generation invocation. All provider
	// cache lookups happen before request_permit(), so cached inputs remain usable.
	const auto request_limit =
			args.max_downloads
					? std::optional<std::size_t>(static_cast<std::size_t>(
							  std::min<std::uint64_t>(*args.max_downloads,
									  std::numeric_limits<std::size_t>::max())))
					: std::nullopt;
	net::RunScope network_run(args.offline, args.prewarm, request_limit);
	std::string loot_table_error;
	if (!buildings_loot::configure_loot_table(args.loot_table, &loot_table_error)) {
		const std::string message =
				"invalid interior loot table" +
				(args.loot_table ? " (" + args.loot_table->string() + ")" : "") + ": " +
				loot_table_error;
		editor.report_generation_error(message);
		std::cerr << "Arnis generation error: " << message << '\n';
		return false;
	}
	caves::set_cave_datum(args.cave_datum_y);
	caves::set_piece_cave_datum(std::nullopt);
	// Match Rust's process-wide world seed before any element/coordinate RNG is
	// created. The default zero keeps existing worlds' random streams unchanged.
	set_world_seed(args.seed.value_or(0));
	const std::int64_t cave_seed =
			args.cave_seed ? std::bit_cast<std::int64_t>(*args.cave_seed) : CAVE_SEED;
	const bool more_cave_ores = args.cave_ores == CaveOres::More;
	Bench bench(args.benchmark);
	// Rust's Args::skip_osm() boundary replaces the parsed OSM payload with an
	// empty OsmData value. Enforce that here too, since library callers may pass
	// prepared elements, footprints, or facade work independently of the parser.
	static const std::vector<ProcessedElement> no_osm_elements;
	const bool skip_osm = args.skip_osm();
	const auto seasonal_input =
			skip_osm ? std::optional<std::vector<ProcessedElement>>{}
					 : element_processing::christmas_filter::without_seasonal_features(
							   input_elements,
							   element_processing::christmas_filter::active(args));
	const auto &parsed_generation_input = skip_osm		   ? no_osm_elements
										  : seasonal_input ? *seasonal_input
														   : input_elements;
	std::optional<building_values::Run> building_value_run;
	std::vector<ProcessedElement> building_value_input;
	const std::vector<ProcessedElement> *base_generation_input = &parsed_generation_input;
	const auto entry_geo = editor.geographic_bounds();
	geographic::LLBBox entry_area(entry_geo[0], entry_geo[2], entry_geo[1], entry_geo[3]);
	std::filesystem::path entry_pinned_dir;
	const std::filesystem::path *entry_pin = nullptr;
	if (args.one_world_run && args.one_world_run->unit &&
			!args.one_world_run->unit->job_dir.empty()) {
		const auto &job = args.one_world_run->unit->job;
		try {
			const cartesian::XZBBoxRect job_rect({job[0], job[1]}, {job[2], job[3]});
			const projection::WebMercatorProjection job_projection(
					args.one_world_run->origin_lat, args.one_world_run->origin_lon,
					args.scale);
			entry_area = projection::llbbox_for_rect(job_projection, job_rect);
			entry_pinned_dir = args.one_world_run->unit->job_dir / "building_entries";
			entry_pin = &entry_pinned_dir;
		} catch (const std::exception &) {
			// The current piece's geographic bounds remain a safe fallback.
		}
	}
	if (!skip_osm && args.buildings &&
			(args.building_values || (args.use_3d && !args.skip_objects()))) {
		if (auto values = building_values::Run::load_for_elements(args.building_values,
					assets::path("building_entries.json"), parsed_generation_input,
					args.use_3d && !args.skip_objects(), &entry_area, entry_pin,
					args.one_world_run && args.one_world_run->unit &&
							args.one_world_run->unit->extending)) {
			building_value_input = parsed_generation_input;
			values->apply_map(building_value_input, editor, args.scale);
			building_value_run.emplace(std::move(*values));
			base_generation_input = &building_value_input;
		}
	}
	std::vector<ProcessedElement> reconciled_input;
	const std::vector<ProcessedElement> *generation_input = base_generation_input;
	// Host-parsed OSM is reconciled once in osmium.cpp and arrives with prepared
	// building metadata. Direct library callers take the equivalent parser stage
	// here, before any survey/Overture source can raise an outline over its parts.
	if (!skip_osm && args.buildings) {
		reconciled_input = *generation_input;
		if (prepared_buildings && !building_value_run) {
			apply_part_inheritance(reconciled_input, *prepared_buildings);
		} else {
			const auto building_data = prepare_building_data(reconciled_input);
			apply_part_inheritance(reconciled_input, building_data);
			lower_outlines_under_parts(reconciled_input, building_data);
		}
		generation_input = &reconciled_input;
	}
	// Rust removes enclosed ESA-water shadows before any building source is
	// matched against water. Running the pass here keeps laser/Overture garden
	// footprints from being rejected by water that OSM maps as streets/buildings.
	if (!skip_osm && editor.ground && editor.ground->has_land_cover()) {
		const auto [drop_min_x, drop_min_z] = editor.get_min_coords();
		const auto [drop_max_x, drop_max_z] = editor.get_max_coords();
		const ::XZBBox drop_bbox(drop_min_x, drop_min_z, drop_max_x, drop_max_z);
		const auto dropped = editor.ground->drop_unmapped_water(*generation_input,
				drop_bbox, args.scale,
				water_detail::channel_width_cap(args.water_detail, args.scale));
		if (dropped > 0)
			std::cout << "  Restored " << dropped
					  << " unmapped water-shadow cells under OSM land\n";
		const auto levelled =
				editor.ground->level_walled_basins(*generation_input, drop_bbox, args);
		if (levelled > 0)
			std::cout << "  Leveled " << levelled
					  << " water cells in bundled-landmark basins\n";
	}
	std::vector<ProcessedElement> survey_height_elements;
	bool survey_heights_applied = false;
	const bool has_overture_hints = overture_hints && !overture_hints->empty();
	if (!parsed_generation_input.empty() &&
			(has_overture_hints ||
					(editor.ground && (editor.ground->laser_heights_wanted() ||
											  editor.ground->laser_roofs_wanted())))) {
		survey_height_elements = *generation_input;
		const auto [survey_min_x, survey_min_z] = editor.get_min_coords();
		const auto [survey_max_x, survey_max_z] = editor.get_max_coords();
		const ::XZBBox survey_bbox(
				survey_min_x, survey_min_z, survey_max_x, survey_max_z);
		const auto merged = building_sources::merge_heights(survey_height_elements,
				editor.ground, survey_bbox, args.scale,
				has_overture_hints ? overture_hints : nullptr);
		survey_heights_applied =
				merged.measured + merged.overture + merged.deferred + merged.roof_shapes >
				0;
		if (merged.measured + merged.deferred > 0)
			std::cout << "  Measured heights for " << merged.measured + merged.deferred
					  << " buildings from laser scans\n";
		if (merged.overture > 0)
			std::cout << "  Filled heights on " << merged.overture
					  << " OSM buildings from Overture Maps\n";
		if (merged.roof_shapes > 0)
			std::cout << "  Measured roof shapes for " << merged.roof_shapes
					  << " buildings from laser scans\n";
		generation_input = &survey_height_elements;
	}
	// Rust derives its footprint mask from the final element set and clipped
	// generation bounds. Keep the legacy precomputed argument for ABI/source
	// compatibility, but don't let its unpadded bounds truncate One World seams.
	(void)input_building_footprints;
	const PreparedBuildingData *generation_prepared_buildings =
			(skip_osm || survey_heights_applied) ? nullptr : prepared_buildings;
	if ((skip_osm || !args.buildings) && facade_job) {
		facade_job->cancel();
		facade_job = nullptr;
	}
	// Rust removes buildings covered by aircraft pavement before any pass that
	// derives building-dependent state (facade projection, tree masks, indices).
	// Keep one filtered view for the rest of this generation call.
	std::vector<ProcessedElement> aircraft_filtered_elements;
	std::size_t dropped_aircraft_buildings =
			highways::drop_buildings_on_aircraft_pavement(
					*generation_input, aircraft_filtered_elements, args.scale);
	const std::vector<ProcessedElement> *elements_source = generation_input;
	if (dropped_aircraft_buildings > 0) {
		std::cout << "  Skipped " << dropped_aircraft_buildings
				  << " building(s) on runways, taxiways and aprons\n";
		elements_source = &aircraft_filtered_elements;
	}
	// A prestarted FacadeJob resets before its worker can record credits. Direct
	// generation without a job still starts with fresh attribution.
	if (!facade_job)
		mapillary::credits::reset();
	// The facade output/cache path is allowed to be new. Create it before the
	// side-effect-free Args validator checks the supplied directory, otherwise
	// validation rejects the path before the existing setup can create it.
	if (args.building_facades && args.building_facades_dir) {
		std::error_code create_error;
		std::filesystem::create_directories(*args.building_facades_dir, create_error);
		if (create_error) {
			const auto message = "cannot create building facade directory: " +
								 *args.building_facades_dir + ": " +
								 create_error.message();
			editor.report_generation_error(message);
			std::cerr << "Arnis generation error: " << message << '\n';
			return false;
		}
	}
	if (const auto validation_error = args.validation_error()) {
		editor.report_generation_error("options rejected: " + *validation_error);
		std::cerr << "Arnis generation options rejected: " << *validation_error << '\n';
		return false;
	}
	if (args.path && !args.path->empty()) {
		const auto geo = editor.geographic_bounds();
		const geographic::LLBBox bbox(geo[0], geo[2], geo[1], geo[3]);
		const WorldFormat format = args.bedrock	 ? WorldFormat::BedrockMcWorld
								   : args.luanti ? WorldFormat::LuantiWorld
								   : args.hytale ? WorldFormat::HytaleWorld
												 : WorldFormat::JavaAnvil;
		world_utils::RunSizeError size_error;
		if (!world_utils::check_run_size(
					args, bbox, format, std::filesystem::path(*args.path), &size_error)) {
			editor.report_generation_error("run refused: " + size_error.detail);
			std::cerr << "Earth: Arnis generation refused: " << size_error.detail << '\n';
			return false;
		}
	}
	// Rust holds Minecraft's session.lock across every write into a One World.
	// Keep the guard alive until persistence and manifest recording both finish.
	std::unique_ptr<world_utils::SessionLock> one_world_lock;
	if (args.one_world_run && !args.one_world_run->session_lock) {
		std::string lock_error;
		one_world_lock = world_utils::SessionLock::acquire(
				args.one_world_run->world_dir, &lock_error);
		if (!one_world_lock) {
			const auto message = "cannot acquire One World session lock: " + lock_error;
			editor.report_generation_error(message);
			std::cerr << "Arnis generation error: " << message << '\n';
			return false;
		}
	}
	const bool java_world =
			editor.get_generation_format() == static_cast<int>(WorldFormat::JavaAnvil);
	const bool bedrock_world = editor.get_generation_format() ==
							   static_cast<int>(WorldFormat::BedrockMcWorld);
	const bool hytale_world =
			editor.get_generation_format() == static_cast<int>(WorldFormat::HytaleWorld);
	const auto generation_format = java_world	   ? WorldFormat::JavaAnvil
								   : bedrock_world ? WorldFormat::BedrockMcWorld
								   : hytale_world  ? WorldFormat::HytaleWorld
												   : WorldFormat::LuantiWorld;
	auto extras = datapack::Extras::from_args(args).for_format(generation_format);
	std::shared_ptr<fm::RideMap> ride_map;
	auto car_model_looks = java_world && extras.cars
								   ? highways::cars::java_looks()
								   : std::vector<vehicle_models::Look>{};
	if (java_world && extras.police) {
		const auto police_looks = element_processing::fm_police::looks();
		car_model_looks.insert(
				car_model_looks.end(), police_looks.begin(), police_looks.end());
	}
	if (java_world && extras.traffic_lights)
		for (const auto *model :
				{"signal_car_red", "signal_car_amber", "signal_car_green",
						"signal_car_red_amber", "signal_walk_red", "signal_walk_green"})
			car_model_looks.push_back(vehicle_models::Look::plain(
					model, "std", "minecraft:black_concrete"));
	std::vector<vehicle_models::Look> parked_model_looks;
	const bool extending_world = args.one_world_run && args.one_world_run->extending;
	const auto java_world_path =
			args.one_world_run ? args.one_world_run->world_dir : editor.output_path;
	// A drawn outline can leave untouched template chunks in an otherwise flat
	// Java world too; remove those just as for a void world. Never alter a world
	// being extended, whose existing chunks are authoritative.
	if (java_world && !extending_world && !java_world_path.empty() &&
			(args.world_type == WorldType::Void || args.shapes.has_value()))
		world_utils::remove_untouched_template_region(java_world_path);
	// Explicit --props can re-enable a schematic family independently of the
	// --no-3d toggle used by external model providers.
	editor.set_place_schematics(true);
	editor.set_props(args.resolved_props());
	// A One World extension keeps the first area's level.dat settings intact;
	// standalone/new worlds receive this run's requested values.
	if (!(args.one_world_run && args.one_world_run->extending))
		editor.set_game_settings(args.gamemode, args.world_time, args.mob_spawning);
	editor.set_projection_info(projection::to_string(args.projection), args.scale);
	// Structure schematics and cave packs are distinct asset families. Keep
	// their roots separate so the installed Arnis assets directory can be
	// supplied independently from an optional user cave pack.
	editor.set_schematic_asset_root(assets::path("structures"));
	editor.set_cave_asset_root({});
	if (args.cave_asset_pack) {
		editor.set_cave_asset_root(*args.cave_asset_pack);
	} else if (args.caves) {
		const std::array<std::filesystem::path, 3> cave_pack_candidates = {
				assets::path("cave-pack"), std::filesystem::path("cave-pack"),
				std::filesystem::path(__FILE__).parent_path().parent_path() /
						"cave-pack"};
		for (const auto &candidate : cave_pack_candidates)
			if (std::filesystem::is_regular_file(candidate / "cave_pack.json")) {
				editor.set_cave_asset_root(candidate);
				break;
			}
	}
	// Keep direct generation calls consistent with Rust's editor setup. Decals
	// are Java-only; the editor still receives the requested map-item policy,
	// while the format-specific exporter decides whether to emit it.
	const bool java_format = args.java();
	// Rust enables baked lighting when either Java LOD backend is requested.
	// Keep the same format gate for direct C++ callers as well.
	editor.set_bake_lighting(
			args.bake_lighting || ((args.voxy_lod || args.dh_lod) && java_format));
	if (!(args.one_world_run && args.one_world_run->extending))
		editor.set_start_with_map(args.map_item);
	editor.set_map_decals(java_format);
	const bool wants_map_item = args.map_item && java_world && !extending_world;
	const bool place_branding = (java_world || bedrock_world) && !extending_world;
	int first_map_id = map_item::FIRST_MAP_ID;
	if (java_world && (place_branding || signage_enabled(args.signage))) {
		if (args.one_world_run && args.one_world_run->unit) {
			first_map_id = args.one_world_run->unit->first_map_id;
		} else {
			std::string map_id_error;
			const auto first = map_item::begin_map_ids(java_world_path, &map_id_error);
			if (!first) {
				const auto message = "could not reserve map ids: " + map_id_error;
				editor.report_generation_error(message);
				std::cerr << "Arnis generation error: " << message << '\n';
				return false;
			}
			first_map_id = *first;
		}
	}
	const int decal_offset = wants_map_item ? 2 : (place_branding ? 1 : 0);
	if (first_map_id > std::numeric_limits<int>::max() - decal_offset) {
		const std::string message = "This world has run out of map ids. Use a new world.";
		editor.report_generation_error(message);
		std::cerr << "Arnis generation error: " << message << '\n';
		return false;
	}
	const int first_decal_map_id = first_map_id + decal_offset;
	editor.set_first_decal_map_id(first_decal_map_id);
	editor.clear_facade_panels();
	mapillary::atlas::set_atlas_side(facade_atlas_side(args.facade_detail));
	std::vector<vehicle_models::Look> atlas_vehicle_looks = car_model_looks;
	atlas_vehicle_looks.insert(atlas_vehicle_looks.end(), parked_model_looks.begin(),
			parked_model_looks.end());
	mapillary::atlas::reserve(vehicle_models::atlas_px(atlas_vehicle_looks));
	std::optional<std::filesystem::path> facade_directory =
			args.building_facades_dir
					? std::optional<std::filesystem::path>(*args.building_facades_dir)
					: std::nullopt;
	if (!facade_directory && args.building_facades) {
		// Rust's resolver accepts a replacement facade pack from the environment
		// before searching the packaged assets. Keep an invalid override from
		// masking the usable packaged set, matching manifest::resolve().
		if (const char *override_dir = std::getenv("ARNIS_BUILDING_FACADES_DIR");
				override_dir && *override_dir) {
			const std::filesystem::path candidate(override_dir);
			if (std::filesystem::is_regular_file(candidate / "manifest.json"))
				facade_directory = candidate;
		}
	}
	if (!facade_directory && args.building_facades) {
		// Match Rust's executable/repository asset search instead of depending
		// on the caller's current working directory.
		const std::array<std::filesystem::path, 1> candidates = {
				assets::path("building-facades")};
		for (const auto &candidate : candidates)
			if (std::filesystem::is_directory(candidate)) {
				facade_directory = candidate;
				break;
			}
	}
	// Mapillary exports and preset building textures are different schemas.
	// Do not feed a Mapillary export directory to FacadeSet::load_directory;
	// Rust installs that export into its own facade store first.
	const bool facade_set_enabled =
			args.buildings && args.building_facades && java_format;
	building_facades::reset(
			facade_set_enabled, facade_directory, args.facade_px, args.scale);
	mapillary::facades::clear();
	// Rust treats an explicit off toggle as authoritative even when an export
	// directory was also supplied (the GUI can set both independently).
	if (!skip_osm && args.buildings &&
			args.mapillary_facades != std::optional<bool>(false) &&
			args.mapillary_facades_dir) {
		std::string facade_error;
		if (auto export_data = mapillary::facades::load_export(
					*args.mapillary_facades_dir, &facade_error))
			mapillary::facades::install_export(std::move(*export_data));
	}
	if (facade_job &&
			(!args.buildings || args.mapillary_facades == std::optional<bool>(false) ||
					args.mapillary_facades_dir))
		facade_job->cancel();
	// Rust creates each WorldEditor with the area's XZ origin. C++ receives an
	// editor from its host, so establish the same frame here instead of relying
	// on the host to have called set_ground_origin(). Land-cover sampling,
	// including the bounded water pass, uses coordinates relative to this origin.
	const auto [ground_origin_x, ground_origin_z] = editor.get_min_coords();
	editor.set_ground_origin(ground_origin_x, ground_origin_z);
	editor.reserve_ground_level_cache();
	const bool extended_world_height = args.disable_height_limit ||
									   (editor.ground && editor.ground->extended_ceiling);
	// An automatic extension caused only by a tall building/model does not grow
	// terrain, caves, or filled ground. Rust's settle_build_height therefore
	// repeats the disk-space check only when the fitted terrain itself exceeds
	// the vanilla ground-level band.
	const int vanilla_ground_min = world_editor::DEFAULT_MIN_Y + 2;
	const int vanilla_ground_max =
			world_editor::DEFAULT_MAX_Y - elevation::TERRAIN_HEIGHT_BUFFER;
	const bool terrain_exceeds_vanilla =
			editor.ground &&
			(editor.ground->base_level(args.ground_level) < vanilla_ground_min ||
					world_editor::terrain_top_y() > vanilla_ground_max);
	if (extended_world_height && !args.disable_height_limit && terrain_exceeds_vanilla) {
		const auto geo = editor.geographic_bounds();
		const geographic::LLBBox bbox(geo[0], geo[2], geo[1], geo[3]);
		const auto world_path = args.one_world_run
										? args.one_world_run->world_dir
										: (args.path ? std::filesystem::path(*args.path)
													 : editor.output_path);
		if (!world_path.empty()) {
			std::string disk_error;
			if (!world_utils::check_disk_for_extended_height(args, bbox,
						static_cast<WorldFormat>(editor.get_generation_format()),
						world_path, &disk_error)) {
				editor.report_generation_error("run refused: " + disk_error);
				std::cerr << "Earth: Arnis generation refused: " << disk_error << '\n';
				return false;
			}
		}
	}
	Args world_height_args = args;
	world_height_args.disable_height_limit = extended_world_height;
	// Ground preparation has already sized an automatically extended Java
	// dimension around this area's terrain and tallest structures. Preserve
	// those bounds so chunk heightmaps and the installed datapack agree.
	if (!editor.ground || !editor.ground->extended_ceiling)
		world_editor::set_world_bounds(extended_min_y_for(world_height_args),
				world_top_y_for(world_height_args));
	if (editor.ground) {
		editor.ground->set_celestial_body(args.body);
		editor.ground->set_winter(args.winter);
		editor.ground->set_extended_ceiling(
				extended_world_height &&
				extended_max_y_for(args) > world_editor::DEFAULT_MAX_Y);
	}
	int area_floor = area_floor_for(editor.ground, args);
	world_editor::set_terrain_floor_y(area_floor);
	world_editor::set_base_chunk_y(area_floor);
	// Match Rust's filler palette for out-of-bounds chunks on non-Earth bodies.
	const Block filler =
			args.body == CelestialBody::Moon
					? ANDESITE
					: (args.body == CelestialBody::Mars ? RED_TERRACOTTA : GRASS_BLOCK);
	world_editor::set_base_chunk_block_id(filler.id());
	static const std::vector<ProcessedElement> no_elements;
	const auto &source_elements =
			args.skip_objects_due_to_scale() ? no_elements : *elements_source;
	// Preserve the full priority-ordered element set for the Rust-equivalent
	// OSM water/land/bridge ground passes. Mode filtering affects object
	// placement, but Rust applies those ground overrides before filtering.
	std::vector<ProcessedElement> ordered_source_elements = source_elements;
	// Rust drops pier paths and duplicate mapped summit crosses before it
	// derives ground overrides, mode-specific objects, footprints, or indexes.
	// Apply both prepasses to the shared ordered input so every later view agrees.
	const auto dropped_pier_paths = waterfront::drop_paths_on_piers(
			ordered_source_elements, args.scale, flood_fill_cache, args.timeout);
	if (dropped_pier_paths > 0)
		std::cout << "  Replaced " << dropped_pier_paths
				  << " footpath(s) with mapped pier decks\n";
	man_made::drop_doubled_summit_crosses(ordered_source_elements, args.scale);
	const auto oriented_parking_lots =
			element_processing::parking_lots::orient_parking_lots(
					ordered_source_elements);
	if (oriented_parking_lots > 0)
		std::cout << "  Oriented " << oriented_parking_lots
				  << " parking lot(s) along their mapped aisles\n";
	road_detail::retain(ordered_source_elements, args.road_detail);
	camp_sites::prepare(ordered_source_elements);
	allotments::prepare(ordered_source_elements, args.scale);
	// Tag house-shaped footprints in trailer parks before deriving building
	// groups, suppression sets and shared footprint masks.
	mobile_homes::prepare(ordered_source_elements, args.scale);
	const auto [anchor_lat, anchor_lon] = editor.geo_anchor();
	const auto pavement_region =
			building_style::building_region_at(anchor_lat, anchor_lon);
	surfaces::set_concrete_pavements(
			pavement_region != building_style::BuildingRegion::Europe &&
			editor.get_generation_format() != static_cast<int>(WorldFormat::HytaleWorld));
	const auto cemetery_region = decals::detect_region(anchor_lat, anchor_lon);
	cemetery::prepare(ordered_source_elements, cemetery_region);
	if (!elements_prepared)
		sort_elements_by_priority(ordered_source_elements);
	// Survey-derived structures are Rust building sources, not a late rendering
	// overlay: add them before footprints, suppression groups and mode filters are
	// built so every downstream generation pass sees the same element set.
	const auto geo = editor.geographic_bounds();
	const double centre_lat = (geo[0] + geo[1]) * .5, centre_lon = (geo[2] + geo[3]) * .5;
	const geographic::LLBBox generation_geographic_bbox(geo[0], geo[2], geo[1], geo[3]);
	const auto tree_ground_frame =
			GroundFrame::from_args(args, generation_geographic_bbox);
	const auto &tree_anchor_bbox = tree_ground_frame.anchor ? *tree_ground_frame.anchor
															: generation_geographic_bbox;
	const double tree_anchor_lat =
			(tree_anchor_bbox.min().lat() + tree_anchor_bbox.max().lat()) * .5;
	const double tree_anchor_lon =
			(tree_anchor_bbox.min().lng() + tree_anchor_bbox.max().lng()) * .5;
	auto [min_x, min_z] = editor.get_min_coords();
	auto [max_x, max_z] = editor.get_max_coords();
	::XZBBox xzbbox(min_x, min_z, max_x, max_z);
	if (extras.rides) {
		ride_map = std::make_shared<fm::RideMap>(fm::RideMap::Bounds{
				xzbbox.min_x(), xzbbox.min_z(), xzbbox.max_x(), xzbbox.max_z()});
		editor.set_ride_map(ride_map);
	}
	if (args.shapes) {
		const geographic::LLBBox geographic_bbox(geo[0], geo[2], geo[1], geo[3]);
		const auto projection_spec = projection::ProjectionSpec::from_args(args);
		const auto shaped_frame =
				cartesian::XZBBox::rect_from_min_max(min_x, min_z, max_x, max_z);
		std::string outline_error;
		if (auto shaped = projection_spec.shaped(
					geographic_bbox, shaped_frame, *args.shapes, &outline_error)) {
			const auto all_columns = shaped_frame.bounding_rect().total_blocks();
			const auto covered_columns = shaped->outline()->covered_columns();
			xzbbox = xzbbox.with_outline(shaped->outline());
			const auto percent =
					all_columns == 0 ? 0
									 : static_cast<int>(std::round(
											   100.0 * covered_columns / all_columns));
			std::cout << "  Area shape covers " << covered_columns << " of the "
					  << all_columns << " columns around it (" << percent << "%)\n";
		} else {
			const std::string message =
					"could not project polygon outline: " + outline_error;
			editor.report_generation_error(message);
			std::cerr << "Arnis generation error: " << message << '\n';
			return false;
		}
	}
	if (editor.ground && editor.ground->has_survey()) {
		// Rust builds this mask from the complete retained element set before
		// garden detail is merged. WorldEditor::is_mapped_water() is not
		// equivalent here: the generation water-area bitmap is installed later.
		const auto mapped_water = collect_tree_keep_clear(
				ordered_source_elements, xzbbox, args.scale, std::nullopt, 0);
		const auto result = building_sources::merge_gardens(*editor.ground, xzbbox,
				ordered_source_elements, args.scale, [&](int x, int z) {
					return (mapped_water && mapped_water->contains(x, z)) ||
						   (editor.ground->has_land_cover() &&
								   editor.ground->cover_class(editor.ground_point(
										   x, z)) == land_cover::LC_WATER);
				});
		if (!result.elements.empty()) {
			std::cout << "  Added " << result.elements.size()
					  << " sheds, garages and pools from garden detail\n";
			ordered_source_elements.insert(ordered_source_elements.end(),
					std::make_move_iterator(result.elements.begin()),
					std::make_move_iterator(result.elements.end()));
			if (!elements_prepared)
				sort_elements_by_priority(ordered_source_elements);
			// Host-prepared suppression/index data predates these outlines.
			generation_prepared_buildings = nullptr;
		}
		if (result.on_paved > 0)
			std::cout << "  Left out " << result.on_paved
					  << " garden features on roads, tracks, squares or car parks\n";
	}
	if (building_value_run)
		building_value_run->apply_measured(ordered_source_elements, editor);
	if (args.mode != GenerationMode::Blueprint)
		element_processing::fm_raceway_spans::mark(ordered_source_elements, args.scale);
	const std::vector<ProcessedElement> &land_cover_elements = ordered_source_elements;
	std::vector<ProcessedElement> building_filtered_elements = land_cover_elements;
	mode_filter::retain_for_mode(
			building_filtered_elements, GenerationMode::GeoTerrain, args.buildings);
	// Prepare Rust-equivalent building suppression and part groups before any pass
	// builds masks, footprints, or indexes from OSM tags.
	std::optional<PreparedBuildingData> computed_buildings;
	if (!args.buildings || !generation_prepared_buildings ||
			dropped_aircraft_buildings > 0)
		computed_buildings = prepare_building_data(building_filtered_elements);
	const PreparedBuildingData &building_data =
			args.buildings && generation_prepared_buildings &&
							dropped_aircraft_buildings == 0
					? *generation_prepared_buildings
					: *computed_buildings;
	// Rust applies PartInheritance while parsing, before any feature pass sees
	// the parts. Apply the same prepared additions here for both parser-produced
	// metadata and direct library callers.
	apply_part_inheritance(building_filtered_elements, building_data);
	// Castle-grounds inheritance depends on the outline identity tags above;
	// run it before the final priority ordering, as the Rust parser does.
	fortifications::mark_castle_grounds(building_filtered_elements, args.scale);
	buildings::mark_levels_around(
			building_filtered_elements, args.scale, args.one_world_enabled());
	if (!elements_prepared)
		sort_elements_by_priority(building_filtered_elements);
	std::vector<ProcessedElement> mode_filtered_elements = building_filtered_elements;
	mode_filter::retain_for_mode(mode_filtered_elements, args.mode, args.buildings);
	// Prepared host input already has Rust priority ordering; direct callers now
	// retain that ordering through the full and mode-filtered views above.
	auto &elements = mode_filtered_elements;
	// Rust tags only building parts that are not owned by a building group or
	// relation, then temporarily exposes those elements to geometry prescans.
	// Keep them out of the ordinary element dispatch so they cannot become walls.
	element_processing::fm_skylights::mark_open(
			elements, building_data.part_groups, building_data.relation_part_groups);
	// Rust settles skylights against the complete merged source set before mode
	// filtering. Mark the unfiltered copy too, so another skylight part is not
	// mistaken for an enclosing building while it is used as the cover set.
	element_processing::fm_skylights::mark_open(building_filtered_elements,
			building_data.part_groups, building_data.relation_part_groups);
	element_processing::fm_skylights::settle(elements, building_filtered_elements);
	const auto skylight_outline_suppression = mode_filter::outline_suppression_for_mode(
			building_data.outline_suppression, args.mode);
	auto ground_skylights = element_processing::fm_skylights::take(
			elements,
			[&](std::string_view kind, std::uint64_t id) {
				return skylight_outline_suppression.contains({std::string(kind), id});
			},
			xzbbox);
	// Like Rust, put eligible streets on their gently drifting grid lines before
	// deriving any road, building or bridge masks. One World pieces keep mapped
	// geometry so neighbouring pieces cannot make different seam decisions.
	const bool lower_streets =
			args.lowered_streets && !args.one_world_enabled() && !args.hytale;
	// Build the authored-trunk index once per generation.  Ground decoration
	// can then suppress only procedural crowns overlapping mapped trees, while
	// preserving deterministic results for streamed tiles.
	auto mapped_trunks = trees::mapped::MappedTrunks::collect(elements, args.scale);
	// Ground may receive its shared canopy raster asynchronously below. Do not
	// freeze the typical mapped-tree height before that fetch completes; Rust
	// measures this index only after its Ground already owns the final canopy.
	editor.mapped_trunks.reset();
	editor.mapped_cranes = std::make_shared<const std::vector<std::pair<int, int>>>(
			man_made::mapped_crane_points(elements));
	auto own_rect = cartesian::XZBBox::rect_from_min_max(min_x, min_z, max_x, max_z);
	if (args.one_world_run && args.one_world_run->unit) {
		const auto &lease = *args.one_world_run->unit;
		if (lease.rect[2] < lease.rect[0] || lease.rect[3] < lease.rect[1] ||
				lease.job[2] < lease.job[0] || lease.job[3] < lease.job[1] ||
				lease.rect[0] < lease.job[0] || lease.rect[1] < lease.job[1] ||
				lease.rect[2] > lease.job[2] || lease.rect[3] > lease.job[3]) {
			const std::string message = "One World piece lease has an invalid rectangle";
			editor.report_generation_error(message);
			std::cerr << "Arnis generation error: " << message << '\n';
			return false;
		}
		own_rect = cartesian::XZBBox::rect_from_min_max(
				lease.rect[0], lease.rect[1], lease.rect[2], lease.rect[3]);
		editor.set_write_bounds(
				std::tuple{lease.rect[0], lease.rect[1], lease.rect[2], lease.rect[3]});
	}
	if (!args.cave_datum_y && args.caves && args.one_world_run &&
			args.one_world_run->unit && !args.one_world_run->unit->job_dir.empty()) {
		caves::set_piece_cave_datum(caves::share_piece_datum(
				args.one_world_run->unit->job_dir, world_editor::terrain_floor_y()));
	}
	const auto cave_world_bounds = [&]() {
		if (caves::cave_datum_pinned())
			return caves::CaveRect::everywhere();
		if (args.one_world_run && args.one_world_run->unit) {
			const auto &job = args.one_world_run->unit->job;
			return caves::CaveRect{job[0], job[2], job[1], job[3]};
		}
		return caves::CaveRect{
				xzbbox.min_x(), xzbbox.max_x(), xzbbox.min_z(), xzbbox.max_z()};
	};
	editor.set_generation_bounds(
			xzbbox.min_x(), xzbbox.min_z(), xzbbox.max_x(), xzbbox.max_z());
	editor.set_generation_outline(xzbbox.outline());
	// Rust filters aircraft-pavement buildings before deriving its footprint
	// bitmap. The Freeminer host normally supplies an already-filtered bitmap,
	// but direct library callers may pass one derived from the unfiltered input.
	// Rebuild only in that case so removed airport buildings do not continue to
	// suppress trees, ground decoration, or other footprint-aware features.
	// Persist the elevation mapping before terrain or structures are written so
	// a later failed generation cannot leave chunks using an unrecorded mapping.
	if (args.one_world_run && editor.ground) {
		if (const auto affine = editor.ground->elevation_affine()) {
			std::string error;
			if (!one_world::remember_elevation(
						*args.one_world_run, one_world_elevation(*affine), &error)) {
				const auto message = "could not remember One World elevation: " + error;
				editor.report_generation_error(message);
				std::cerr << "Arnis generation error: " << message << '\n';
				return false;
			}
		}
	}
	if (editor.ground) {
		// Rust derives the snow threshold from the whole One World job bbox, so
		// separately generated pieces do not choose different snow lines.
		const double snow_line_lat =
				tree_ground_frame.anchor_lat(generation_geographic_bbox);
		const double snow_line_lon =
				tree_ground_frame.anchor_lon(generation_geographic_bbox);
		editor.ground->set_snow_line_for_latitude(snow_line_lat, snow_line_lon);
	}
	// Rust loads the global ecoregion raster as a source, then builds and keeps
	// a bbox-aligned EcoMap on Ground so vegetation can query it per column.
	// Freeminer may not have run Rust's Ground constructor, so seed the same
	// source map here before materializing the local map below.
	if (editor.ground && args.body == CelestialBody::Earth &&
			(!editor.ground->ecoregion_map() ||
					!editor.ground->ecoregion_map()->is_local())) {
		if (const auto &map = ecoregion::generation_map().map)
			editor.ground->set_ecoregion_map(std::move(*map));
	}
	editor.set_regional_tree_placer({});
	editor.set_mapped_regional_tree_placer({});
	editor.tree_crown_columns = {};
	editor.set_schematic_tree_pack_available(false);
	std::shared_ptr<trees::RegionSelector> shared_selector;
	const auto tree_pack_root = assets::path("tree-packs");
	std::shared_ptr<const trees::PackDir> custom_tree_pack;
	if (args.tree_pack_dir) {
		auto scanned = trees::PackDir::scan(*args.tree_pack_dir, args.tree_pack_mode);
		scanned.report();
		custom_tree_pack = std::make_shared<const trees::PackDir>(std::move(scanned));
	}
	std::shared_ptr<const ecoregion::EcoMap> job_ecoregions;
	if (tree_ground_frame.anchor && args.body == CelestialBody::Earth) {
		auto job_frame = GroundFrame::from_args(args, *tree_ground_frame.anchor);
		if (job_frame.world_dims)
			job_ecoregions = job_frame.ecoregions(*tree_ground_frame.anchor,
					job_frame.world_dims->first, job_frame.world_dims->second);
	}
	std::optional<std::string> dominant_tree_realm;
	std::vector<std::uint16_t> area_ecoregion_ids;
	bool ecoregion_map_has_gaps = true;
	const auto *tree_ecoregions =
			job_ecoregions ? job_ecoregions.get()
						   : (editor.ground ? editor.ground->ecoregion_map() : nullptr);
	if (tree_ecoregions) {
		const auto *ecoregions = tree_ecoregions;
		if (ecoregions->is_local()) {
			// Area-local maps are small and vary with the current bbox, so their
			// summary must be computed from this map.
			dominant_tree_realm = ecoregions->dominant_tree_pack();
			ecoregion_map_has_gaps = ecoregions->has_gaps();
			for (const auto &[id, count] : ecoregions->by_area()) {
				(void)count;
				if (ecoregion::tree_mix(id))
					area_ecoregion_ids.push_back(id);
			}
		} else {
			// Freeminer may attach the immutable world raster instead of Rust's
			// area-local map. Build the same coarse summary over this generation
			// bbox; using a global summary makes every chunk load every realm's
			// communities and picks the first realm in the entire raster.
			const auto &source = ecoregion::generation_map().map;
			const auto width = std::int64_t(xzbbox.max_x()) - xzbbox.min_x() + 1;
			const auto height = std::int64_t(xzbbox.max_z()) - xzbbox.min_z() + 1;
			if (source && editor.mg && width > 0 && height > 0 &&
					width <= std::numeric_limits<std::int32_t>::max() &&
					height <= std::numeric_limits<std::int32_t>::max()) {
				const auto min_x = xzbbox.min_x();
				const auto min_z = xzbbox.min_z();
				auto area_map = ecoregion::EcoMap::build(static_cast<std::size_t>(width),
						static_cast<std::size_t>(height), {min_x, min_z},
						[&editor, min_x, min_z](
								double x, double z) -> std::pair<double, double> {
							const auto ll = editor.mg->pos_to_ll(
									static_cast<int>(std::floor(min_x + x)),
									static_cast<int>(std::floor(min_z + z)));
							return {static_cast<double>(ll.lat),
									static_cast<double>(ll.lon)};
						});
				if (area_map) {
					ecoregion_map_has_gaps = area_map->has_gaps();
					for (const auto &[id, count] : area_map->by_area()) {
						(void)count;
						if (!ecoregion::tree_mix(id))
							continue;
						if (!dominant_tree_realm)
							if (const auto mix = ecoregion::tree_mix(id))
								dominant_tree_realm = std::string(mix->first);
						area_ecoregion_ids.push_back(id);
					}
					// Rust Ground keeps the bbox-aligned EcoMap, not the global source
					// raster: Ground::ecoregion_at only indexes local maps. Retain the
					// same local map used for the area summary so vegetation and other
					// ground consumers can resolve per-cell ecoregions as well.
					editor.ground->set_ecoregion_map(std::move(*area_map));
				}
			}
		}
	}
	const bool forced_tree_realm =
			args.tree_realm && !args.tree_realm->empty() && *args.tree_realm != "auto";
	if (forced_tree_realm) {
		dominant_tree_realm = *args.tree_realm;
		area_ecoregion_ids.clear();
	}
	const double abs_centre_lat = std::abs(tree_anchor_lat);
	const bool unmapped_palms = ecoregion_map_has_gaps && abs_centre_lat <= 35.0;
	const bool any_area_ecoregion_allows_palms = std::any_of(
			area_ecoregion_ids.begin(), area_ecoregion_ids.end(), [&](std::uint16_t id) {
				const auto eco = ecoregion::lookup(id);
				return eco && ecoregion::palms_belong(*eco, abs_centre_lat);
			});
	const bool exclude_palms =
			!forced_tree_realm && !unmapped_palms && !any_area_ecoregion_allows_palms;
	if (!args.legacy_trees) {
		const auto selector = cached_region_selector(tree_pack_root,
				dominant_tree_realm.value_or(""), tree_anchor_lat, tree_anchor_lon,
				args.scale, area_floor, args.max_tree_size,
				editor.ground_blocks_per_meter(), area_ecoregion_ids, exclude_palms,
				false, args.tree_size_weights, custom_tree_pack);
		if (selector)
			shared_selector = selector;
		if (shared_selector) {
			editor.set_tree_slot_spacing(shared_selector->slot_spacing(true));
			editor.set_schematic_tree_pack_available(true);
			editor.tree_crown_columns = [shared_selector](int height) {
				return shared_selector->crown_columns(height);
			};
		}
	}
	models_3d::RemoteModelProvider wikidata_provider(
			cache::provider_cache_root("wikidata"));
	// Landmarks use their matched OSM feature's projected centre as the world
	// anchor when the host does not supply a mapgen projection. Prefer the
	// canonical geographic anchor, as Rust does, so an absent or clipped OSM
	// feature cannot prevent a catalogue landmark from being placed.
	std::vector<landmarks::WorldAnchor> landmark_anchors;
	const auto landmark_geo = editor.geographic_bounds();
	const geographic::LLBBox landmark_bbox(
			landmark_geo[0], landmark_geo[2], landmark_geo[1], landmark_geo[3]);
	const auto landmark_projection = projection::ProjectionSpec::from_args(args);
	std::optional<std::pair<coordinate_system::CoordTransformer, cartesian::XZBBoxRect>>
			landmark_transformer;
	try {
		landmark_transformer = landmark_projection.transformer(landmark_bbox);
	} catch (const std::exception &) {
		// The matched-geometry fallback below remains available to hosts whose
		// geographic extent cannot be transformed by the selected projection.
	}
	auto normalize_qid = [](std::string value) {
		const auto first = value.find_first_not_of(" \t\r\n");
		if (first == std::string::npos)
			return std::string{};
		const auto last = value.find_last_not_of(" \t\r\n");
		value = value.substr(first, last - first + 1);
		return value;
	};
	for (const auto &landmark : landmarks::catalogue()) {
		// Rust anchors every catalogue entry from its canonical lat/lon, whether
		// or not the corresponding OSM feature survived clipping or was returned
		// by Overpass.  The Freeminer adapter already owns the authoritative
		// projection used to turn those same coordinates into ProcessedNodes.
		// Prefer it here so suppression and placement use the identical world
		// frame instead of a centroid that moves when a way is clipped.
		if (editor.mg) {
			const auto position =
					editor.mg->ll_to_pos({landmark.latitude, landmark.longitude});
			landmark_anchors.push_back({landmark.qid, static_cast<int>(position.X),
					static_cast<int>(position.Y), &landmark});
			continue;
		}
		if (landmark_transformer) {
			const auto [transformer, before_rotation] = *landmark_transformer;
			const auto [projected_x, projected_z] = transformer.transform_point_f64(
					geographic::LLPoint(landmark.latitude, landmark.longitude));
			const auto project_integer = [&](double value) {
				return landmark_projection.kind == projection::ProjectionKind::Local
							   ? static_cast<int>(value)
							   : static_cast<int>(std::floor(value));
			};
			const int point_x = project_integer(projected_x);
			const int point_z = project_integer(projected_z);
			const auto rotation_bbox = cartesian::XZBBox::rect_from_min_max(
					before_rotation.min().x, before_rotation.min().z,
					before_rotation.max().x, before_rotation.max().z);
			const auto [x, z] = map_transformation::rotate::rotate_xz_point(
					point_x, point_z, args.rotation, rotation_bbox);
			landmark_anchors.push_back({landmark.qid, x, z, &landmark});
			continue;
		}
		// If projection setup failed, retain a geometry-based fallback rather
		// than making landmark resolution itself fatal to generation.
		for (const auto &element : elements) {
			auto wikidata = element.tags().find("wikidata");
			const auto key = std::pair<std::string, std::uint64_t>{
					std::string(element.kind()), element.id()};
			const bool named_match = wikidata != element.tags().end() &&
									 normalize_qid(wikidata->second) == landmark.qid;
			const bool osm_match =
					std::find(landmark.osm_ids.begin(), landmark.osm_ids.end(), key) !=
					landmark.osm_ids.end();
			if (!named_match && !osm_match)
				continue;
			std::vector<std::pair<int, int>> points;
			if (element.is_node())
				points.emplace_back(element.as_node().x, element.as_node().z);
			else if (element.is_way())
				for (const auto &n : element.as_way().nodes)
					points.emplace_back(n.x, n.z);
			else
				for (const auto &m : element.as_relation().members)
					for (const auto &n : m.way->nodes)
						points.emplace_back(n.x, n.z);
			if (points.empty())
				continue;
			std::int64_t sx = 0, sz = 0;
			for (const auto &[x, z] : points) {
				sx += x;
				sz += z;
			}
			const auto count = static_cast<std::int64_t>(points.size());
			landmark_anchors.push_back({landmark.qid, static_cast<int>(sx / count),
					static_cast<int>(sz / count), &landmark});
			break;
		}
	}
	const auto [landmark_min_x, landmark_min_z] = editor.get_min_coords();
	const auto [landmark_max_x, landmark_max_z] = editor.get_max_coords();
	auto landmark_plan =
			landmarks::placed(args)
					? element_processing::fm_skylights::with_taken(ground_skylights,
							  elements,
							  [&](auto &prescan_elements) {
								  return landmarks::prescan(prescan_elements,
										  landmark_anchors,
										  {landmark_min_x, landmark_min_z, landmark_max_x,
												  landmark_max_z},
										  args.scale, args.rotation, {},
										  editor.elevation_blocks_per_meter());
							  })
					: landmarks::PrescanResult{};
	// Building-entry drawings use the same landmark placement plan as bundled
	// models, so replacement suppression and deferred-region holds are visible
	// to every later generator pass.
	landmarks::add_entry_drawings(landmark_plan, elements, editor, args,
			assets::path("building_entries.json"), whole_extract_elements);
	landmarks::add_entry_relief_assets(landmark_plan, elements, editor, args,
			assets::path("building_entries.json"), whole_extract_elements);
	// Rust's HeldColumns is assembled from the resolved landmark and entry
	// placements before vegetation runs. Keep the corresponding columns in the
	// native editor as a shared bitmap so tile workers and their halos see the
	// same drawing exclusions.
	auto drawn_columns = std::make_shared<fm::DrawnColumns>();
	const auto mark_drawn = [&](int x, int z) { drawn_columns->set(x, z); };
	for (const auto &[x, z] :
			landmarks::drawn_columns(landmark_plan, args.scale, args.rotation))
		mark_drawn(x, z);
	for (const auto &relief : landmark_plan.entry_reliefs) {
		if (!relief.plan)
			continue;
		for (const auto &[x, z] : relief.plan->columns())
			for (int dz = -1; dz <= 1; ++dz)
				for (int dx = -1; dx <= 1; ++dx)
					mark_drawn(x + dx, z + dz);
	}
	if (drawn_columns->empty())
		editor.set_drawn(std::shared_ptr<const fm::DrawnColumns>{});
	else
		editor.set_drawn(std::move(drawn_columns));
	auto provider_suppression = landmark_plan.suppressed;
	std::vector<std::pair<std::string, std::uint64_t>> entry_held;
	for (const auto &element : elements)
		if (element.tags().contains(std::string(building_values::ENTRY)))
			entry_held.emplace_back(element.kind(), element.id());
	std::sort(entry_held.begin(), entry_held.end());
	entry_held.erase(std::unique(entry_held.begin(), entry_held.end()), entry_held.end());
	// Building entries hold their values-backed elements out of Wikidata's model
	// provider, matching Rust's current model pipeline.
	const auto model_pipeline =
			args.use_3d ? std::optional<models_3d::Models3dPipeline>(
								  element_processing::fm_skylights::with_taken(
										  ground_skylights, elements,
										  [&](auto &prescan_elements) {
											  return models_3d::Models3dPipeline::prescan(
													  prescan_elements, args,
													  wikidata_provider,
													  provider_suppression, entry_held);
										  }))
						: std::nullopt;
	// Mirror Rust's offline preflight: a missing external 3D model must fail
	// before the terrain and structures have been partially written.
	if (args.offline && model_pipeline) {
		const auto missing = net::offline_misses();
		if (!missing.empty()) {
			std::string message = "offline generation is missing cached network inputs:";
			for (const auto &[name, count] : missing)
				message += " " + name + " (" + std::to_string(count) + ")";
			editor.report_generation_error(message);
			std::cerr << "Arnis generation error: " << message << '\n';
			return false;
		}
	}
	std::set<element_processing::stadiums::Key> stadium_already;
	for (const auto &key : landmark_plan.suppressed)
		stadium_already.emplace(key.first, key.second);
	if (model_pipeline)
		for (const auto &key : model_pipeline->suppressed())
			stadium_already.emplace(key.first, key.second);
	const auto stadium_plan =
			element_processing::stadiums::prescan(elements, args, stadium_already);
	auto plane_candidates =
			args.resolved_props().has(structures::Prop::Plane)
					? structures::plane::prescan_placements(elements, args.scale)
					: std::vector<structures::plane::Placement>{};
	const auto projection_spec = projection::ProjectionSpec::from_args(args);
	const cartesian::XZBBoxRect padded_clip =
			projection_spec.clip_bbox({{min_x, min_z}, {max_x, max_z}});
	const ::XZBBox clip_bbox(padded_clip.min().x, padded_clip.min().z,
			padded_clip.max().x, padded_clip.max().z);
	// Rust's coarse ground marks are shared across the extract and all tile workers.
	// Initialize the same grid before element dispatch so feature processors can mark
	// footprints without racing to allocate it on a worker.
	editor.init_ground_marks(clip_bbox);
	std::optional<interior_uses::InteriorUseIndex> interior_use_index;
	if (args.interior)
		interior_use_index.emplace(
				interior_uses::InteriorUseIndex::build(elements, clip_bbox));
	// Rust waits for precomputation after terrain/OSM preparation, immediately
	// before its export is projected and buildings are placed. Explicit review
	// exports were installed above and remain authoritative.
	if (facade_job && args.buildings &&
			args.mapillary_facades != std::optional<bool>(false) &&
			!args.mapillary_facades_dir) {
		if (const auto export_dir = facade_job->join()) {
			std::string facade_error;
			if (auto export_data =
							mapillary::facades::load_export(*export_dir, &facade_error))
				mapillary::facades::install_export(std::move(*export_data));
		}
	}
	mapillary::facades::set_displays_enabled(
			args.buildings && java_format &&
			args.mapillary_facades != std::optional<bool>(false) &&
			args.mapillary_facade_mode == FacadeMode::Photos);
	const auto facade_attribution_dir =
			args.mapillary_facades != std::optional<bool>(false) &&
							args.mapillary_facades_dir
					? std::optional<std::filesystem::path>(*args.mapillary_facades_dir)
					: std::nullopt;
	if (args.buildings)
		mapillary::facades::project_export(
				elements, xzbbox, args.scale, facade_attribution_dir);
	building_facades::set_world_extent(
			xzbbox.min_x(), xzbbox.min_z(), xzbbox.max_x(), xzbbox.max_z());
	const auto ground_geographic = editor.geographic_bounds();
	const geographic::LLBBox ground_bbox(ground_geographic[0], ground_geographic[2],
			ground_geographic[1], ground_geographic[3]);
	const auto ground_frame = GroundFrame::from_args(args, ground_bbox);
	const auto ground_fetch_plan = ground_frame.fetch_plan(ground_bbox, args.scale);
	const auto grid_width = std::get<2>(ground_fetch_plan.dims);
	const auto grid_height = std::get<3>(ground_fetch_plan.dims);
	const auto &[final_width, final_height] = ground_fetch_plan.final_dims;
	const auto &pad = ground_fetch_plan.pad_blocks;
	const land_cover::GeographicBounds ground_fetch_bounds{
			ground_fetch_plan.bbox.min().lat(), ground_fetch_plan.bbox.min().lng(),
			ground_fetch_plan.bbox.max().lat(), ground_fetch_plan.bbox.max().lng()};
	const bool fetch_land_cover = editor.ground && args.body == CelestialBody::Earth &&
								  !editor.ground->has_land_cover();
	const bool fetch_canopy = editor.ground && args.canopy_height &&
							  args.body == CelestialBody::Earth &&
							  !editor.ground->has_canopy();
	std::optional<std::future<land_cover::LandCoverData>> land_cover_job;
	std::optional<std::future<std::optional<canopy::CanopyData>>> canopy_job;
	// Rust starts the independent Earth rasters together. Keep the host adapter's
	// fetches overlapped too, then install each completed grid on this generation's
	// Ground before the elevation-dependent surface passes begin.
	if (fetch_land_cover) {
		const auto bounds = ground_fetch_bounds;
		const auto width = grid_width;
		const auto height = grid_height;
		const auto meters_per_cell = ground_fetch_plan.meters_per_cell;
		land_cover_job.emplace(
				std::async(std::launch::async, [bounds, width, height, meters_per_cell] {
					return land_cover::fetch_land_cover_data(
							bounds, width, height, true, meters_per_cell);
				}));
	}
	if (fetch_canopy) {
		const std::array<double, 4> bounds{ground_fetch_plan.bbox.min().lat(),
				ground_fetch_plan.bbox.max().lat(), ground_fetch_plan.bbox.min().lng(),
				ground_fetch_plan.bbox.max().lng()};
		const auto width = grid_width;
		const auto height = grid_height;
		const auto cache_root = cache::provider_cache_root("canopy");
		canopy_job.emplace(
				std::async(std::launch::async, [bounds, width, height, cache_root] {
					return canopy::fetch_canopy_data(cache_root, bounds[0], bounds[2],
							bounds[1], bounds[3], width, height);
				}));
	}
	if (land_cover_job) {
		// Match Ground::new_enabled: land-cover samples use the same world/grid
		// dimensions as elevation. One World additionally fetches a padded,
		// Mercator-row-remapped source grid and crops to the generated rectangle.
		auto land_cover = land_cover_job->get();
		if (land_cover.width == 0 || land_cover.height == 0) {
			land_cover = build_osm_water_land_cover(elements, xzbbox);
		} else {
			if (ground_frame.mercator)
				land_cover.remap_rows_to_mercator(ground_fetch_plan.bbox.max().lat(),
						ground_fetch_plan.bbox.min().lat());
			if (pad > 0) {
				editor.ground->water_rim = water_depth::WaterRim::from_padded(
						land_cover.grid, pad, final_width, final_height);
				land_cover.crop(pad, pad, final_width, final_height);
			}
		}
		if (land_cover.width > 0 && land_cover.height > 0) {
			editor.ground->set_land_cover_data(
					std::move(land_cover), final_width, final_height);
		}
	}
	// Rust fetches canopy alongside land cover and only enables it for Earth.
	// Keep the acquisition optional for library hosts: a missing canopy tile
	// must not prevent terrain generation, while a successful raster is shared
	// by tree placement and the natural-surface pass.
	if (canopy_job) {
		if (auto canopy = canopy_job->get()) {
			if (ground_frame.mercator)
				canopy->remap_rows_to_mercator(ground_fetch_plan.bbox.max().lat(),
						ground_fetch_plan.bbox.min().lat());
			if (pad > 0)
				canopy->crop(pad, pad, final_width, final_height);
			editor.ground->set_canopy_data(std::move(*canopy), final_width, final_height);
		}
	}
	std::size_t dropped_water_footprints = 0;
	std::shared_ptr<const CoordinateBitmap> roads_at_grade;
	const int mapped_tree_crown_radius = crown_probe_blocks(args.scale);
	mapped_trunks.measure_typical_height([&editor, mapped_tree_crown_radius](int x,
												 int z) -> std::optional<std::uint8_t> {
		const auto top = editor.canopy_top_m(x, z, mapped_tree_crown_radius);
		return top ? *top : std::nullopt;
	});
	editor.mapped_trunks =
			std::make_shared<const trees::mapped::MappedTrunks>(std::move(mapped_trunks));
	// Rust has its selected tree pack in place before indexing trunks and building
	// road masks. The speculative load above may still be warming, so wait here,
	// after the canopy fetch but before either mask can consult canopy verdicts.
	if (!shared_selector && !args.legacy_trees) {
		shared_selector = cached_region_selector(tree_pack_root,
				dominant_tree_realm.value_or(""), tree_anchor_lat, tree_anchor_lon,
				args.scale, area_floor, args.max_tree_size,
				editor.ground_blocks_per_meter(), area_ecoregion_ids, exclude_palms, true,
				args.tree_size_weights, custom_tree_pack);
		if (shared_selector) {
			editor.set_tree_slot_spacing(shared_selector->slot_spacing(true));
			editor.set_schematic_tree_pack_available(true);
			editor.tree_crown_columns = [shared_selector](int height) {
				return shared_selector->crown_columns(height);
			};
		}
	}
	if (args.river_bed != RiverBed::Off || args.water_detail != WaterDetail::Default) {
		auto at_grade_elements = elements;
		road_detail::retain(at_grade_elements, args.road_detail);
		roads_at_grade = std::make_shared<const CoordinateBitmap>(
				highways::collect_roads_at_grade(at_grade_elements, xzbbox, args.scale));
	}
	if (editor.ground && editor.ground->has_land_cover()) {
		// These are elevation-mutating passes in Rust. Run them through Ground so
		// water snapping and bridge repair update the authoritative DEM, rather
		// than a rounded land-cover-sized sample that is discarded afterwards.
		editor.ground->apply_osm_water_override(land_cover_elements, xzbbox, args.scale,
				water_detail::channel_width_cap(args.water_detail, args.scale),
				roads_at_grade.get());
		// Match Rust's order: drop water/bridge-shadow detections after OSM water
		// is carved, but before pier and shoreline overrides turn supported cells
		// into land.
		if (!skip_osm) {
			dropped_water_footprints = overture::drop_footprints_in_water(
					ordered_source_elements, args.scale,
					[&editor, &xzbbox](int x, int z) {
						return editor.ground->cover_class({x - xzbbox.min_x(),
									   z - xzbbox.min_z()}) == land_cover::LC_WATER;
					});
			if (dropped_water_footprints > 0) {
				mode_filtered_elements = ordered_source_elements;
				mode_filter::retain_for_mode(
						mode_filtered_elements, args.mode, args.buildings);
				road_detail::retain(mode_filtered_elements, args.road_detail);
			}
		}
		editor.ground->apply_osm_land_override(land_cover_elements, xzbbox, args.scale,
				water_detail::channel_width_cap(args.water_detail, args.scale),
				roads_at_grade.get());
		if (args.debug)
			editor.ground->save_land_cover_debug_image("landcover_debug_post_osm_water");
		editor.ground->apply_bridge_land_cover_repair(
				land_cover_elements, xzbbox, args.scale);
		editor.ground->finish_land_cover(args.mode);
		// Rust applies OSM water/land and bridge repairs before area_floor_for;
		// these can lower cells in an extended One World, so refresh the global
		// filler/bedrock plane and the floor passed to tree placement here.
		area_floor = area_floor_for(editor.ground, args);
		world_editor::set_terrain_floor_y(area_floor);
		world_editor::set_base_chunk_y(area_floor);
		if (args.debug)
			editor.ground->save_land_cover_debug_image(
					"landcover_debug_post_bridge_repair");
	}
	if (lower_streets) {
		const auto moved =
				fm_street_grid::straighten_streets(elements, [&editor](int x, int z) {
					if (!editor.ground)
						return false;
					const auto point = editor.ground_point(x, z);
					return editor.ground->cover_class(point) == land_cover::LC_WATER ||
						   editor.ground->water_distance(point) > 0;
				});
		if (moved > 0)
			std::cout << "  Lowered streets: put " << moved
					  << " street node(s) on their grid line\n";
	}
	// Elements may have been removed above (runway/water footprints), and the
	// caller's legacy bitmap is bounded to the original extract, not clip_bbox.
	// Rebuild from the final elements so vegetation and structures agree at seams.
	auto building_footprint_masks = std::make_shared<
			decltype(flood_fill_cache.collect_building_and_wall_footprints(
					elements, clip_bbox))>(
			flood_fill_cache.collect_building_and_wall_footprints(elements, clip_bbox));
	const auto &building_footprints = building_footprint_masks->first;
	const auto &wall_footprints = building_footprint_masks->second;
	// Rust pre-collects mapped rooftop fixtures before tile workers start. They
	// share this registry so whichever worker draws a building can publish its
	// deck for the later helipad pass.
	editor.mapped_roofs = buildings::rooftops::MappedRoofs::collect(elements);
	editor.set_wall_footprints(std::shared_ptr<const CoordinateBitmap>(
			building_footprint_masks, &building_footprint_masks->second));
	auto highway_connectivity =
			highways::build_highway_connectivity_map(elements, args.scale);
	if (args.one_world_run)
		highway_connectivity.meet_at_edge_of(own_rect);
	// fm: Shared chunks retain the full-source bridge analysis. Other callers keep
	// building their own map from the elements supplied to this invocation.
	std::optional<bridges::BridgeContext> local_bridge_context;
	const auto *bridge_context = shared_bridges;
	if (!bridge_context) {
		local_bridge_context.emplace();
		local_bridge_context->outlines =
				bridge_styles::BridgeOutlineIndex::build(elements);
		local_bridge_context->structures = bridges::BridgeStructureMap::build(elements,
				editor, highway_connectivity, local_bridge_context->outlines, args.scale);
		local_bridge_context->surface = bridges::BridgeSurfaceMap::build(
				elements, local_bridge_context->structures, args.scale, &editor);
		bridge_context = &*local_bridge_context;
	}
	const auto &bridge_structures = bridge_context->structures;
	const auto &bridge_surface = bridge_context->surface;
	// ===
	auto sunk_streets = std::make_shared<CoordinateBitmap>(
			highways::collect_lowered_street_coords(elements, clip_bbox, wall_footprints,
					editor, args.scale, lower_streets, &bridge_structures));
	// Rust materializes the lazy one-bit-per-world-column ESA water mask after
	// ground/shoreline preparation and before terrain workers start. This also
	// keeps the call harmless when a backend supplied no land-cover data.
	if (editor.ground)
		editor.ground->warm_water_blend();
	const auto water_areas = std::make_shared<const CoordinateBitmap>(
			flood_fill_cache.collect_water_areas(elements, clip_bbox));
	editor.set_water_areas(water_areas);
	const auto flood_map = editor.ground && args.flood_level > 0.0
								   ? fm_flood::FloodMap::build(*editor.ground,
											 *water_areas, xzbbox, args.flood_level)
								   : std::shared_ptr<const fm_flood::FloodMap>{};
	const auto mapped_paths =
			std::make_shared<const CoordinateBitmap>(highways::collect_mapped_path_coords(
					elements, editor, clip_bbox, args.scale, args.water_detail));
	auto carriageway_owner = std::make_shared<const CoordinateBitmap>(
			highways::collect_carriageway_coords(elements, xzbbox, args.scale));
	auto [walks_by_sunk, drives_by_sunk] = highways::collect_sunk_street_adjacent_masks(
			elements, editor, wall_footprints, *mapped_paths, *sunk_streets,
			*carriageway_owner, clip_bbox, args.scale, args.water_detail);
	auto squares = std::make_shared<const CoordinateBitmap>(
			lower_streets ? highways::collect_square_cells(
									elements, *sunk_streets, clip_bbox, args.scale)
						  : CoordinateBitmap::new_empty());
	// Like Rust, absence of the optional sunk-street mask means street lowering
	// is disabled; an allocated but empty mask is still an active lowering pass.
	if (lower_streets)
		editor.set_sunk_streets(sunk_streets);
	else
		editor.set_sunk_streets({});
	editor.set_squares(std::move(squares));
	editor.set_walks_by_sunk(
			std::make_shared<const CoordinateBitmap>(std::move(walks_by_sunk)));
	editor.set_drives_by_sunk(
			std::make_shared<const CoordinateBitmap>(std::move(drives_by_sunk)));
	editor.set_mapped_paths(mapped_paths);
	editor.set_carriageway(carriageway_owner);
	CoordinateBitmap road_cut(clip_bbox);
	auto road_mask_owner = std::make_shared<RoadMaskBitmap>(
			highways::collect_road_surface_coords(elements, editor, clip_bbox, args.scale,
					args.water_detail, &building_footprints, &wall_footprints,
					mapped_paths.get(), &road_cut));
	auto &road_mask = *road_mask_owner;
	// Build ski-run coverage once from the complete extract, then share it with
	// tile workers. Terrain and tree passes consume the same stable masks.
	editor.set_pistes(element_processing::pistes::PisteIndex::build(elements, xzbbox,
			args.scale, decals::detect_region(centre_lat, centre_lon), args.winter,
			road_mask, building_footprints, *water_areas,
			[&](int x, int z) { return editor.get_ground_level(x, z); }));
	// Mirror Rust's whole-extract garden prepass: coarse area masks use the generation
	// bounds, while paved street marks are clipped to the active write bounds.
	auto garden_land = std::make_shared<GardenLand>(xzbbox);
	garden_land->streets =
			std::make_shared<CoordinateBitmap>(highways::collect_garden_streets(elements,
					editor, clip_bbox, args.scale, args.water_detail, flood_fill_cache));
	landuse::garden_areas(
			elements, xzbbox, garden_land->grounds, garden_land->residential);
	landuse::mark_paved_areas(elements, clip_bbox, *garden_land->streets);
	editor.set_garden_land(garden_land);
	const auto building_neighbour_heights =
			buildings::tagged_neighbour_heights(elements, args.scale);
	const auto attached_building_insets = buildings::plan_attached_steps(
			elements, flood_fill_cache, building_footprints, args.scale);
	// Build sidewalk-to-road strips from the same tagged geometry and final masks
	// consumed by rendering. Fold their cells into the shared road mask before
	// vegetation, water and subsequent feature placement read sealed surfaces.
	auto sealed = flood_fill_cache.collect_sealed_surfaces(elements, road_mask);
	const auto kerb_blockers =
			flood_fill_cache.collect_kerb_blockers(elements, clip_bbox);
	const auto kerb_ways = element_processing::kerb_strips::KerbWays::stamp(
			elements, editor, clip_bbox, args.scale);
	auto kerb_strips =
			std::make_shared<const element_processing::kerb_strips::KerbStrips>(
					kerb_ways.strips(editor, args.scale, road_mask, building_footprints,
							kerb_blockers));
	for (const auto &[x, z] : kerb_strips->cells()) {
		road_mask.set(x, z);
		if (sealed)
			sealed->set(x, z);
	}
	editor.set_kerb_strips(kerb_strips);
	struct KerbStripsScope
	{
		WorldEditor &editor;
		~KerbStripsScope() { editor.release_kerb_strips(); }
	} kerb_strips_scope{editor};
	std::vector<datapack::discoveries::Place> extra_places;
	std::optional<std::string> settlement;
	if (extras.wants_places()) {
		const auto discovery_bbox = cartesian::XZBBox::rect_from_min_max(
				xzbbox.min_x(), xzbbox.min_z(), xzbbox.max_x(), xzbbox.max_z());
		auto collected = datapack::discoveries::collect(elements, discovery_bbox);
		extra_places = std::move(collected.first);
		settlement = std::move(collected.second);
		for (auto &place : extra_places) {
			place.settle(
					[&](int x, int z) {
						return xzbbox.contains(x, z) &&
							   !building_footprints.contains(x, z) &&
							   (!editor.ground || editor.ground->cover_class(
														  editor.ground_point(x, z)) !=
														  land_cover::LC_WATER);
					},
					[&](int x, int z) { return road_mask.contains(x, z); },
					[&](int x, int z) {
						return editor.ground
									   ? editor.ground->level(editor.ground_point(x, z))
									   : args.ground_level;
					});
		}
	}
	const auto clear_corridors = std::make_shared<const CoordinateBitmap>(
			aerialways::clear_corridors(elements, xzbbox));
	editor.set_clear_corridors(clear_corridors);
	const auto raceway_runoff = std::make_shared<const raceways::Runoff>(
			raceways::Runoff::build(elements, clip_bbox, args.scale));
	editor.raceway_runoff = raceway_runoff->empty() ? nullptr : raceway_runoff;
	editor.set_tree_keep_clear(nullptr);
	// Laser-classified trees keep OSM-mapped pools, rivers, channels and fountain
	// footprints clear. The bitmap is immutable and shared by each tile editor.
	if (editor.ground && editor.ground->laser_trees_wanted()) {
		const auto keep_clear = collect_tree_keep_clear(elements, xzbbox, args.scale,
				water_detail::channel_width_cap(args.water_detail, args.scale), 1,
				[&](const tags_t &tags, int x, int z) {
					return structures::fountain::node_columns(
							editor, tags, x, z, args.scale, road_mask, wall_footprints);
				});
		if (keep_clear)
			editor.set_tree_keep_clear(
					std::make_shared<const CoordinateBitmap>(std::move(*keep_clear)));
	}
	const auto station_platforms = stations::collect_platforms(elements, args.timeout);
	std::vector<stations::Platform> station_surface_groups;
	const auto station_tree_clearance = std::make_shared<const stations::SparseCells>(
			stations::surface_track_tree_clearance(elements, station_platforms));
	editor.set_station_tree_clearance(station_tree_clearance);
	editor.set_fuel_index(std::make_shared<const fuel_stations::FuelIndex>(
			fuel_stations::FuelIndex::build(elements, args.scale)));
	auto barrier_clearance =
			barriers::RoadClearance::build(elements, editor, args.scale, road_mask_owner);
	// Share the road bitmap when no additional paved area contributes cells.
	// The scope guard releases the generation mask on every exit path.
	editor.set_sealed_surface(
			sealed ? std::make_shared<const CoordinateBitmap>(std::move(*sealed))
				   : road_mask_owner);
	struct SealedSurfaceScope
	{
		WorldEditor &editor;
		~SealedSurfaceScope() { editor.release_sealed_surface(); }
	} sealed_surface_scope{editor};
	if (editor.map_decals) {
		std::shared_ptr<const signage::SignageContext> context;
		if (signage_enabled(args.signage)) {
			auto signage_carriageway =
					highways::collect_carriageway_coords(elements, xzbbox, args.scale);
			std::string country;
			// Rust chooses guide-sign standards from Ground::anchor(), falling
			// back to the generation bounds only when no fixed ground anchor exists.
			if (tree_anchor_lat >= 22.10 && tree_anchor_lat <= 22.22 &&
					tree_anchor_lon >= 113.52 && tree_anchor_lon <= 113.60) {
				country = "MO";
			} else if (tree_anchor_lat >= 22.15 && tree_anchor_lat <= 22.51 &&
					   tree_anchor_lon >= 113.83 && tree_anchor_lon <= 114.45) {
				country = "HK";
			} else if (const auto code =
							   fm_country::country_at(tree_anchor_lat, tree_anchor_lon)) {
				country.assign(*code);
			}
			context = signage::build_context(elements, args.signage,
					decals::detect_region(tree_anchor_lat, tree_anchor_lon), args.scale,
					signage_carriageway, editor.first_decal_map_id, args.winter, country,
					&xzbbox);
		}
		editor.set_signage_context(context);
		editor.set_decal_registry(context ? context->registry : nullptr);
	}
	if (editor.decal_registry && !editor.decal_frame_sink) {
		editor.set_decal_frame_sink(
				[](WorldEditor &target, const WorldEditor::DecalFrame &frame) {
					if (!target.decal_registry)
						return false;
					const auto texture =
							decal_texture(*target.decal_registry, frame.map_id);
					if (!texture)
						return false;
					Block node = block_definitions::DECAL_FRAME;
					target.set_block_absolute(
							node, frame.x, frame.y, frame.z, std::nullopt, std::nullopt);
#if defined(__clang__)
#pragma clang diagnostic push
#pragma clang diagnostic ignored "-Wc++11-narrowing"
#elif defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wnarrowing"
#endif
					return target.mg &&
						   target.mg->queueGeneratedDecal(target.active_tile_overlay,
								   {frame.x, frame.y, frame.z}, *texture, frame.map_id,
								   frame.facing, frame.rotation, frame.glow);
#if defined(__clang__)
#pragma clang diagnostic pop
#elif defined(__GNUC__)
#pragma GCC diagnostic pop
#endif
				},
				true);
	}
	auto water_field = water_depth::compute_big_water_field(
			editor, xzbbox, args.water_detail, args.scale);
	if (args.river_bed != RiverBed::Off && editor.ground) {
		const int width_cap =
				water_detail::channel_width_cap(args.water_detail, args.scale);
		std::optional<int> river_width_cap;
		if (width_cap > 0)
			river_width_cap = width_cap;
		water_field.set_river_bed(river_bed::compute_river_bed_field(args.river_bed,
				elements, *editor.ground, water_field, xzbbox.min_x(), xzbbox.min_z(),
				clip_bbox.min_x(), clip_bbox.max_x(), clip_bbox.min_z(),
				clip_bbox.max_z(), args.scale, river_width_cap, roads_at_grade.get()));
	}
	auto big_water_field =
			std::make_shared<const water_depth::BigWaterField>(std::move(water_field));
	editor.set_water_field(big_water_field);
	// Pre-scan still water surfaces for consistent water levels across tiles
	StillWaterSurfaces still_surfaces;
	if (editor.ground)
		still_surfaces =
				water_areas::prescan_still_surfaces(elements, editor.ground, xzbbox);
	progress::emit_gui_progress_update(19.5, "Processing data...");
	// Rust switches to compact proportional trees before consulting schematic
	// packs at very small world scales. Keep the selector callbacks disabled in
	// that mode so both mapped and land-cover trees take the same micro path.
	if (shared_selector && args.scale >= MICRO_TREE_MAX_SCALE) {
		editor.tree_crown_columns = [shared_selector](int height) {
			return shared_selector->crown_columns(height);
		};
		editor.set_regional_tree_placer(
				[shared_selector, &building_footprints, &bridge_surface](
						WorldEditor &tile_editor, int x, int y, int z, std::uint8_t cover,
						std::optional<trees::Habitat> habitat_hint, bool tagged,
						bool wet_ground, bool allow_on_paved,
						bool density_decided) -> std::optional<bool> {
					trees::SlotRequest request;
					request.density_decided = density_decided;
					request.tagged = tagged;
					const auto [slot_x, slot_z] = trees::trunk_slot_s(
							x, z, shared_selector->slot_spacing(density_decided));
					const auto slot_cover =
							tile_editor.ground
									? tile_editor.ground->cover_class(
											  tile_editor.ground_point(slot_x, slot_z))
									: cover;
					request.wet_ground =
							tile_editor.ground
									? slot_cover == land_cover::LC_WETLAND ||
											  slot_cover == land_cover::LC_MANGROVES
									: wet_ground;
					request.eco =
							tile_editor.ground
									? tile_editor.ground->ecoregion_at(
											  tile_editor.ground_point(slot_x, slot_z))
									: std::nullopt;
					request.want_height =
							Tree::wanted_height_blocks(tile_editor, slot_x, slot_z);
					request.beach =
							request.eco &&
							tile_editor.near_beach(slot_x, slot_z,
									std::clamp(std::round(12.0 * tile_editor.scale()),
											2.0, 12.0));
					if (!habitat_hint)
						return trees::place_selected_region_tree_for_cover(tile_editor,
								*shared_selector, x, z, slot_cover, y, request,
								&building_footprints, &bridge_surface, allow_on_paved);
					return trees::place_selected_region_tree(tile_editor,
							*shared_selector, x, z, *habitat_hint, y, request,
							&building_footprints, &bridge_surface, allow_on_paved);
				},
				true);
		editor.set_mapped_regional_tree_placer(
				[shared_selector, &building_footprints, &bridge_surface](
						WorldEditor &tile_editor, int x, int y, int z, std::uint8_t cover,
						const trees::MappedRequest &request) -> std::optional<bool> {
					(void)cover;
					// Tree::create_mapped passes an absolute placement height, while
					// schematic placement expects an offset from local ground.
					const int ground_y = tile_editor.get_ground_level(x, z);
					const int y_offset = y - ground_y;
					// Rust falls back to the requested absolute base when sampled
					// terrain elevation is unavailable.
					const int elevation = tile_editor.terrain_level(x, z).value_or(y);
					return trees::place_selected_mapped_region_tree(tile_editor,
							*shared_selector, x, z, elevation, y_offset, request,
							&building_footprints, &bridge_surface);
				},
				true);
	}
	struct RegionalTreeScope
	{
		WorldEditor &editor;
		~RegionalTreeScope()
		{
			editor.set_regional_tree_placer({});
			editor.set_mapped_regional_tree_placer({});
		}
	} regional_tree_scope{editor};
	auto building_passages =
			highways::collect_building_passage_coords(elements, clip_bbox, args.scale);
	auto rail_passages = railways::collect_rail_passages(
			elements, clip_bbox, args.scale, building_footprints);
	building_passages.union_with(rail_passages.cells);
	// Rust also builds the junction/crossing index before it reorders ground
	// fills; only then does element dispatch begin.
	const auto sign_region = decals::detect_region(tree_anchor_lat, tree_anchor_lon);
	const bool drives_on_left = decals::drives_on_left(sign_region);
	auto marking_index = road_markings::RoadMarkingIndex::build_with(elements, args.scale,
			sign_region, drives_on_left, road_detail::paints_crossings(args.road_detail),
			!args.one_world_enabled() || args.road_detail == RoadDetail::Max);
	// Make crossing footprints available before parallel tile workers enter
	// ground generation; otherwise a neighboring tile could decide its kerb
	// before the crossing way has finished rendering in another worker.
	highways::mark_crossings_for_ground(editor, elements, marking_index, args.scale);
	// Rust plans poles for Java even without the optional cycling data pack;
	// native block backends need the same signal geometry as well.
	if (extras.traffic_lights || java_world) {
		highways::SignalIndex::Ground signal_ground{
				[&editor, &wall_footprints](int x, int z) {
					return post_stands(editor, wall_footprints, x, z);
				},
				[&carriageway_owner](
						int x, int z) { return carriageway_owner->contains(x, z); }};
		editor.traffic_signal_index = highways::SignalIndex::build(elements, args.scale,
				marking_index.drives_on_left, road_mask, *mapped_paths,
				std::move(signal_ground), extras.traffic_lights);
	} else {
		editor.traffic_signal_index.reset();
	}
	std::optional<element_processing::ships::ShipPlan> ship_plan;
	std::shared_ptr<water_probe::WaterProbe> water_probe;
	std::optional<element_processing::pedestrians::WalkNetwork> walk_network;
	std::shared_ptr<water_probe::WalkProbe> walk_probe;
	editor.set_walk_probe({});
	std::shared_ptr<trains::TrainRouteNetwork> generation_train_network;
	// Rust builds the backend-neutral train timetable before tile dispatch and
	// shares it with the editor so the library's consumer can animate or render
	// the scheduled rail services.
	if (extras.cars) {
		auto train_bounds = cartesian::XZBBox::rect_from_min_max(
				xzbbox.min_x(), xzbbox.min_z(), xzbbox.max_x(), xzbbox.max_z());
		if (xzbbox.outline())
			train_bounds = train_bounds.with_outline(xzbbox.outline());
		ship_plan.emplace(element_processing::ships::ShipPlan::build(
				elements, args.scale, train_bounds, [&](int x, int z) {
					return editor.ground &&
						   editor.ground->cover_class(editor.ground_point(x, z)) ==
								   land_cover::LC_WATER;
				}));
		if (!ship_plan->is_empty()) {
			water_probe = ship_plan->probe();
			editor.set_water_probe(water_probe);
		}
		auto network =
				trains::TrainRouteNetwork::build(elements, args.scale, train_bounds);
		std::optional<element_processing::aircraft::AirPlan> air_plan;
		if (args.resolved_props().has(structures::Prop::Plane)) {
			const double ceiling = bedrock_world
										   ? element_processing::aircraft::BEDROCK_CEILING
										   : std::numeric_limits<double>::infinity();
			air_plan = element_processing::aircraft::AirPlan::build(elements, args.scale,
					network.room_for_aircraft(), ceiling,
					[&](int x, int z) -> std::optional<double> {
						if (!editor.ground || !xzbbox.contains(x, z))
							return std::nullopt;
						return editor.ground->level(editor.ground_point(x, z));
					});
			if (air_plan && !air_plan->is_empty()) {
				const auto [flying, parked] = air_plan->counts();
				std::cout << "  Moving vehicles: " << flying << " aircraft flying and "
						  << parked << " standing at the airfields\n";
				const auto &extents = air_plan->extents();
				plane_candidates.erase(
						std::remove_if(plane_candidates.begin(), plane_candidates.end(),
								[&](const auto &placement) {
									return std::any_of(extents.begin(), extents.end(),
											[&](const auto &extent) {
												return placement.anchor_x >= extent[0] &&
													   placement.anchor_x <= extent[2] &&
													   placement.anchor_z >= extent[1] &&
													   placement.anchor_z <= extent[3];
											});
								}),
						plane_candidates.end());
				network.add_aircraft(std::move(*air_plan).into_fields());
			}
		}
		const bool has_rail_trains = network.train_count() > 0;
		if (!network.is_empty() || (ship_plan && !ship_plan->is_empty())) {
			generation_train_network =
					std::make_shared<trains::TrainRouteNetwork>(std::move(network));
			editor.train_network = generation_train_network;
		} else
			editor.train_network.reset();
		if (has_rail_trains)
			editor.enable_rail_height_collection();
		else {
			editor.rail_heights.reset();
			editor.rail_heights_mutex.reset();
		}
	} else {
		editor.train_network.reset();
		editor.rail_heights.reset();
		editor.rail_heights_mutex.reset();
	}
	extras.trains = editor.train_network && !editor.train_network->is_empty();
	// Rust reorders only ground-fill elements here, after applying OSM ground
	// overrides and building the shared indexes. Keep the cached element vector
	// immutable and carry this order as indices to avoid a deep copy per chunk.
	auto dispatch_order = ground_fill_area_order(elements);
	std::vector<std::size_t> dispatch_rank(elements.size());
	for (std::size_t rank = 0; rank < dispatch_order.size(); ++rank)
		dispatch_rank[dispatch_order[rank]] = rank;
	struct ElementDispatchState
	{
		std::vector<std::tuple<int, int, int, bool>> rail_tunnel_points;
		std::vector<highways::HighwayTunnelCell> highway_tunnel_cells;
		std::vector<highways::RoadStep> road_steps;
		std::vector<highways::RoadStripe> road_stripes;
		std::vector<highways::RoadEntrance> road_entrances;
	};
	ElementDispatchState dispatch_state;
	auto tunnel_internal_endpoints =
			highways::collect_tunnel_internal_endpoints(elements, xzbbox);
	auto tunnel_portals = highways::collect_tunnel_portals(
			elements, editor, bridge_structures, tunnel_internal_endpoints, args.scale);
	std::optional<::XZBBox> tunnel_area;
	if (args.one_world_run) {
		tunnel_area.emplace(
				own_rect.min_x(), own_rect.min_z(), own_rect.max_x(), own_rect.max_z());
		if (own_rect.outline())
			tunnel_area = tunnel_area->with_outline(own_rect.outline());
	}
	tunnel_portals.plan_bores(elements, editor, tunnel_internal_endpoints, args.scale,
			tunnel_area ? &*tunnel_area : nullptr);
	if (args.terrain)
		highways::plan_highway_continuations(highway_connectivity, elements, editor,
				tunnel_portals, bridge_structures, args.scale);
	auto open_crossings = collect_open_crossings(elements, args.scale);
	auto crossing_schedules =
			extras.cars && editor.train_network
					? build_crossing_schedules(
							  open_crossings, *editor.train_network, road_mask,
							  marking_index.drives_on_left,
							  [&editor, &wall_footprints](int x, int z) {
								  return post_stands(editor, wall_footprints, x, z);
							  },
							  [&carriageway_owner](int x, int z) {
								  return carriageway_owner->contains(x, z);
							  })
					: std::vector<
							  element_processing::level_crossings::CrossingSchedule>{};
	std::unordered_set<std::size_t> crossing_clusters_with_posts;
	for (const auto &[id, crossing] : open_crossings) {
		(void)id;
		if (!crossing.roads.empty() && !crossing.rails.empty() &&
				crossing_has_standable_post(editor, crossing, road_mask, wall_footprints,
						*carriageway_owner, marking_index.drives_on_left))
			crossing_clusters_with_posts.insert(crossing.number);
	}
	if (extras.cars && editor.train_network)
		add_footpath_crossings(
				crossing_schedules, elements, *editor.train_network, args.scale);
	std::vector<element_processing::level_crossings::WalkStop> crossing_walk_stops;
	for (const auto &crossing : crossing_schedules)
		crossing_walk_stops.insert(crossing_walk_stops.end(), crossing.walk_stops.begin(),
				crossing.walk_stops.end());
	if (extras.pedestrians) {
		auto walk_bounds = cartesian::XZBBox::rect_from_min_max(
				xzbbox.min_x(), xzbbox.min_z(), xzbbox.max_x(), xzbbox.max_z());
		if (xzbbox.outline())
			walk_bounds = walk_bounds.with_outline(xzbbox.outline());
		const highways::RoadSurfaces surfaces(editor, bridge_structures,
				highway_connectivity, tunnel_portals, args.scale);
		auto network = element_processing::pedestrians::WalkNetwork::build(
				elements, args.scale, marking_index.drives_on_left, extras.traffic_lights,
				walk_bounds,
				[&surfaces](const ProcessedWay &way, int x, int z) {
					return surfaces.y_at(way, x, z);
				},
				crossing_walk_stops);
		if (!network.is_empty()) {
			walk_probe = network.probe();
			editor.set_walk_probe(walk_probe);
			walk_network.emplace(std::move(network));
		}
	}
	extras.pedestrians = walk_network.has_value();
	auto tunnel_footprint = highways::collect_tunnel_footprint(
			elements, editor, tunnel_internal_endpoints, xzbbox, args.scale);
	const auto crossing_breaks =
			build_crossing_breaks(elements, open_crossings, args.scale);
	const bool has_scheduled_crossings =
			java_world && extras.cars &&
			std::any_of(crossing_schedules.begin(), crossing_schedules.end(),
					[](const auto &crossing) { return !crossing.tracks.empty(); });
	const bool crossing_models =
			has_scheduled_crossings &&
			std::any_of(crossing_schedules.begin(), crossing_schedules.end(),
					[](const auto &crossing) {
						return !crossing.tracks.empty() && !crossing.posts.empty();
					});
	extras.crossings = has_scheduled_crossings;
	if (crossing_models)
		for (const auto *model :
				{"xing_light_off", "xing_light_a", "xing_light_b", "xing_boom"})
			car_model_looks.push_back(vehicle_models::Look::plain(
					model, "std", "minecraft:black_concrete"));
	if (extras.cars) {
		auto surfaces = highways::RoadSurfaces(editor, bridge_structures,
				highway_connectivity, tunnel_portals, args.scale);
		editor.car_network = std::make_shared<const highways::cars::CarNetwork>(
				highways::cars::CarNetwork::build(
						elements, args.scale, marking_index.drives_on_left,
						extras.traffic_lights, xzbbox,
						[&](const ProcessedWay &way, int x, int z) {
							return surfaces.y_at(way, x, z);
						},
						[&](int x, int z) {
							return building_footprints.contains(x, z) ||
								   road_cut.contains(x, z);
						},
						&crossing_breaks, editor.traffic_signal_index.get(),
						&marking_index, &bridge_structures.fork_arms()));
	} else {
		editor.car_network.reset();
	}
	if (editor.car_network)
		parked_model_looks = editor.car_network->parked_looks();
	// Rust reserves atlas capacity for vehicles before facade panels are admitted.
	// At this point the complete train/aircraft network, car looks and crossing
	// models are known; ship appearances are reserved conservatively before their
	// finished-water probe decides which routes can launch.
	if (java_world) {
		std::vector<vehicle_models::Look> generation_vehicle_looks = car_model_looks;
		if (editor.train_network) {
			auto looks = editor.train_network->java_looks();
			generation_vehicle_looks.insert(
					generation_vehicle_looks.end(), looks.begin(), looks.end());
		}
		if (ship_plan) {
			auto looks = ship_plan->possible_looks();
			generation_vehicle_looks.insert(
					generation_vehicle_looks.end(), looks.begin(), looks.end());
		}
		generation_vehicle_looks.insert(generation_vehicle_looks.end(),
				parked_model_looks.begin(), parked_model_looks.end());
		mapillary::atlas::reserve(vehicle_models::atlas_px(generation_vehicle_looks));
	}
	auto laid_levels = railways::laid_levels(elements, editor, own_rect, args.scale);
	auto rail_joins = railways::RailJoins::build(elements, [&](const ProcessedWay &way) {
		const auto it = laid_levels.find(way.id);
		return it == laid_levels.end() ? std::nullopt
									   : std::optional<railways::TrackLevel>(it->second);
	});
	rail_joins.set_laid_levels(std::move(laid_levels));
	// Rust extends the shared rail graph to the One World boundary before station
	// layout, so halls and tunnel pins see the same clipped endpoints as track
	// rendering in every adjacent area.
	if (args.one_world_run)
		rail_joins.meet_at_edge_of(own_rect);
	// Rust registers fitted station surfaces before dispatch so rail profiles
	// and adjoining track beds can use the shared station elevation immediately.
	auto station_track_beds =
			stations::register_surface_platform_levels(editor, station_platforms,
					elements, bridge_structures, xzbbox.min_x(), xzbbox.min_z(),
					xzbbox.max_x(), xzbbox.max_z(), true, &station_surface_groups);
	editor.set_station_track_beds(std::make_shared<const stations::TrackBedIndex>(
			std::move(station_track_beds)));
	editor.set_station_surface_levels(
			std::make_shared<const WorldEditor::RoadSurfaceOverrides>(
					editor.road_surface_overrides));
	auto tunnel_pins = std::make_shared<const stations::TunnelPinIndex>(
			stations::underground_track_pins(elements, station_platforms, editor,
					rail_joins, xzbbox, tunnel_footprint, building_footprints, args.scale,
					args.mode != GenerationMode::Blueprint));
	if (args.mode != GenerationMode::Blueprint) {
		auto tree_clearance = stations::surface_track_tree_clearance(
				elements, station_platforms, tunnel_pins.get());
		tree_clearance.merge(tunnel_pins->entrance_tree_clearance());
		editor.set_station_tree_clearance(
				std::make_shared<const stations::SparseCells>(std::move(tree_clearance)));
	}
	editor.station_tunnel_pins = std::move(tunnel_pins);
	// Solve each connected underground run once before tile dispatch. Per-way
	// grading can otherwise choose different levels on the same shared node.
	rail_joins.set_tunnels(railways::plan_rail_tunnels(elements, editor, rail_joins));
	// fm: Share the resolved network with tile workers, including standalone callers.
	editor.native_rail_network = railways::advtrains::prepare_network(elements, editor);
	// ===
	railways::add_tunnel_footprint(elements, rail_joins, xzbbox, tunnel_footprint);
	// Centreline bitmap prevents catenary masts from being stamped into a
	// neighbouring parallel track, matching the Rust railway pass.
	auto rail_mask = railways::collect_at_grade_rail_mask(elements, xzbbox);
	// Resolve small terrain steps over a regulation pitch once from the complete
	// extract. All tile workers then inherit the same surface overrides.
	if (args.mode == GenerationMode::GeoTerrain && !args.one_world_enabled()) {
		const auto pitch_levels = stadium_plan.pitch_levels(editor, [&](int x, int z) {
			return road_mask.contains(x, z) || rail_mask.contains(x, z);
		});
		pitch_levels.register_surface(editor);
	}
	if (editor.ground && editor.ground->has_survey()) {
		auto rail_bed = std::make_shared<const CoordinateBitmap>(
				railways::collect_rail_bed(elements, xzbbox, railways::BALLAST_REACH));
		editor.set_rail_bed(std::move(rail_bed));
	} else {
		editor.set_rail_bed(nullptr);
	}

	// Both the parser-prepared path and direct library callers use the same
	// geographic suppression/grouping pass as Rust. Reconstructing a reduced
	// projected-space approximation here loses split relation rings and can
	// render duplicate building outlines.
	auto outline_suppression = mode_filter::outline_suppression_for_mode(
			building_data.outline_suppression, args.mode);
	const auto ground_skylight_cells = std::make_shared<
			const element_processing::fm_skylights::Cells>(
			element_processing::fm_skylights::columns(
					ground_skylights,
					[&](std::string_view kind, std::uint64_t id) {
						const std::pair<std::string, std::uint64_t> key{
								std::string(kind), id};
						return std::find(landmark_plan.suppressed.begin(),
									   landmark_plan.suppressed.end(),
									   key) != landmark_plan.suppressed.end() ||
							   (model_pipeline &&
									   std::find(model_pipeline->suppressed().begin(),
											   model_pipeline->suppressed().end(), key) !=
											   model_pipeline->suppressed().end());
					},
					[&](int x, int z) {
						return carriageway_owner->contains(x, z) ||
							   rail_mask.contains(x, z) || editor.in_drawn(x, z) ||
							   bridge_surface.deck_near(
									   x, z, editor.get_ground_level(x, z) + 1, 2);
					}));
	if (!ground_skylight_cells->empty())
		editor.set_skylights(
				element_processing::fm_skylights::bitmap(*ground_skylight_cells, xzbbox));
	const auto element_standing = [&](const auto &key) {
		if (outline_suppression.contains(key) ||
				std::find(landmark_plan.suppressed.begin(),
						landmark_plan.suppressed.end(),
						key) != landmark_plan.suppressed.end() ||
				stadium_plan.suppressed.contains(key))
			return false;
		return !model_pipeline || std::find(model_pipeline->suppressed().begin(),
										  model_pipeline->suppressed().end(),
										  key) == model_pipeline->suppressed().end();
	};
	const auto replaced_door_ids = landmarks::replaced_doors(
			elements, landmark_plan.suppressed, element_standing);
	const auto landmark_neighbours_kept = landmarks::neighbours_kept(
			landmark_plan, elements, args.scale, args.rotation, element_standing);
	editor.set_replaced_doors(
			replaced_door_ids.empty()
					? nullptr
					: std::make_shared<const std::unordered_set<std::uint64_t>>(
							  replaced_door_ids));
	const auto party_tops = buildings::PartyTops::build(
			elements, building_footprints,
			[&outline_suppression](std::string_view kind, std::uint64_t id) {
				return outline_suppression.contains({std::string(kind), id});
			},
			args.scale,
			pavement_region == building_style::BuildingRegion::Europe ? 0.3 : 0.6);
	// Rust's facade classifier shares one rank map across all buildings. Build it
	// from the retained, final-mode elements so mapped sidewalks, squares and
	// service ways influence frontage consistently without per-building rescans.
	const auto facade_street_ranks = building_facade::StreetRanks::build(
			elements, xzbbox, args.scale, args.one_world_run.has_value());
	std::optional<building_eras::EraIndex> building_era_index;
	if (!args.one_world_run)
		building_era_index.emplace(building_eras::EraIndex::build(elements, args.scale));
	std::unordered_set<std::uint64_t> station_skipped_ways;
	std::unordered_set<std::uint64_t> station_outline_suppressed;
	std::unordered_set<std::uint64_t> station_taken_ways;
	std::unordered_set<std::uint64_t> station_taken_relations;
	auto building_part_groups = building_data.part_groups;
	for (const auto &[kind, id] : outline_suppression)
		if (kind == "way") {
			station_skipped_ways.insert(id);
			station_outline_suppressed.insert(id);
		} else if (kind == "relation") {
			station_taken_relations.insert(id);
		}
	auto track_station_taken = [&](const auto &suppressed) {
		for (const auto &[kind, id] : suppressed) {
			if (kind == "way") {
				station_skipped_ways.insert(id);
				station_taken_ways.insert(id);
			} else if (kind == "relation") {
				station_taken_relations.insert(id);
			}
		}
	};
	station_taken_relations.insert(building_data.suppressed_relations.begin(),
			building_data.suppressed_relations.end());
	track_station_taken(landmark_plan.suppressed);
	if (model_pipeline)
		track_station_taken(model_pipeline->suppressed());
	const auto station_mapped_covers =
			args.mode == GenerationMode::Blueprint
					? std::vector<stations::MappedCover>{}
					: stations::collect_mapped_covers(elements, station_surface_groups,
							  station_skipped_ways, args.timeout);
	const auto restored_station_buildings = stations::station_buildings(elements,
			station_mapped_covers, station_surface_groups, station_outline_suppressed,
			station_taken_ways, station_taken_relations, args.timeout);
	for (const auto &[piece, part] : restored_station_buildings) {
		if (part) {
			if (const auto seed = building_part_groups.find(*part);
					seed != building_part_groups.end()) {
				const auto style_seed = seed->second;
				building_part_groups.emplace(piece.id(), style_seed);
			}
		}
		mode_filtered_elements.push_back(piece);
	}
	std::unordered_set<std::uint64_t> station_cover_buildings;
	for (const auto &cover : station_mapped_covers)
		station_cover_buildings.insert(cover.id);
	const auto &suppressed_relations = building_data.suppressed_relations;
	std::unordered_map<std::uint64_t, std::vector<std::uint64_t>> building_group_members;
	// Match Rust's grouping key, which clears packed facade, year and housing metadata.
	building_group_members.clear();
	for (const auto &[way_id, seed] : building_part_groups)
		building_group_members[osm_parser::group_key(seed)].push_back(way_id);
	for (auto it = building_group_members.begin(); it != building_group_members.end();) {
		if (it->second.size() < 2)
			it = building_group_members.erase(it);
		else {
			std::sort(it->second.begin(), it->second.end());
			++it;
		}
	}
	std::optional<structures::playground::Clutter::Rect> playground_own;
	if (args.one_world_run)
		playground_own = structures::playground::Clutter::Rect{
				own_rect.min_x(), own_rect.min_z(), own_rect.max_x(), own_rect.max_z()};
	editor.set_playground_clutter(structures::playground::Clutter::collect(
			elements, flood_fill_cache, args.timeout, playground_own));
	// A fill may be read by its way, by a relation containing it, and by every
	// sibling part's shared building/facade context. Tile ownership can schedule
	// one source element on multiple tiles, so compute expiry in task order and
	// keep each fill alive until its last tile has consumed it.
	auto element_tiles = create_tiles(xzbbox, DEFAULT_TILE_SIZE);
	const bool tiled_element_dispatch =
			should_use_parallel_tiles(element_tiles.size(), java_format, bedrock_world);
	// Streaming is independent of scheduling policy: ARNIS_NO_BAND only switches
	// the eviction-safe row bands back to LPT order for diagnosis.
	const bool force_lpt_tile_order = std::getenv("ARNIS_NO_BAND") != nullptr;
	bool eviction_active = false;
	bool band_tile_order = false;
	std::uint64_t tile_available_memory_mb = 0;
	std::vector<std::vector<std::size_t>> element_assignments;
	std::vector<std::pair<std::size_t, std::size_t>> element_tasks;
	std::optional<TileFillReaders> tile_fill_reader_state;
	std::mutex tile_fill_release_mutex;
	FillExpirations expiring_fills;
	if (tiled_element_dispatch) {
		element_assignments =
				assign_elements_to_tiles(elements, element_tiles, args.scale);
		for (auto &assigned : element_assignments)
			std::stable_sort(
					assigned.begin(), assigned.end(), [&](std::size_t a, std::size_t b) {
						return dispatch_rank[a] < dispatch_rank[b];
					});
		// Rust samples available memory after the expensive tile/fill precompute.
		// Do the same here so streaming reflects the working set this pass has
		// actually allocated, not the more optimistic pre-assignment snapshot.
		tile_fill_reader_state = compute_tile_fill_readers(element_assignments, elements,
				building_part_groups, building_group_members, flood_fill_cache);
		tile_available_memory_mb = available_memory_mb(args);
		eviction_active =
				java_format && should_stream_to_disk(element_tiles.size(),
									   tile_available_memory_mb, args.fillground);
		band_tile_order = eviction_active && !force_lpt_tile_order;
		// Streaming normally uses row-major region bands to keep the eviction
		// frontier monotonic; ARNIS_NO_BAND selects LPT for ordering diagnostics.
		// The C++ Freeminer backend still processes overlays serially, but stable
		// tile/merge order keeps overlapping halo writes deterministic.
		std::vector<std::size_t> tile_order(element_tiles.size());
		std::iota(tile_order.begin(), tile_order.end(), 0);
		std::stable_sort(
				tile_order.begin(), tile_order.end(), [&](std::size_t a, std::size_t b) {
					if (band_tile_order) {
						const auto row_a = element_tiles[a].min_z >> 9;
						const auto row_b = element_tiles[b].min_z >> 9;
						if (row_a != row_b)
							return row_a < row_b;
					}
					return element_assignments[a].size() > element_assignments[b].size();
				});
		std::vector<TileBounds> ordered_tiles;
		std::vector<std::vector<std::size_t>> ordered_assignments;
		std::vector<std::vector<std::uint64_t>> ordered_fill_ids;
		ordered_tiles.reserve(element_tiles.size());
		ordered_assignments.reserve(element_assignments.size());
		ordered_fill_ids.reserve(tile_fill_reader_state->tile_ids.size());
		for (const auto index : tile_order) {
			ordered_tiles.push_back(std::move(element_tiles[index]));
			ordered_assignments.push_back(std::move(element_assignments[index]));
			ordered_fill_ids.push_back(
					std::move(tile_fill_reader_state->tile_ids[index]));
		}
		element_tiles = std::move(ordered_tiles);
		element_assignments = std::move(ordered_assignments);
		tile_fill_reader_state->tile_ids = std::move(ordered_fill_ids);
		std::size_t task_count = 0;
		for (const auto &assigned : element_assignments)
			task_count += assigned.size();
		element_tasks.reserve(task_count);
		for (std::size_t tile_index = 0; tile_index < element_assignments.size();
				++tile_index)
			for (const auto element_index : element_assignments[tile_index])
				element_tasks.emplace_back(element_index, tile_index);
	} else {
		element_tasks.reserve(elements.size());
		for (const auto element_index : dispatch_order)
			element_tasks.emplace_back(
					element_index, std::numeric_limits<std::size_t>::max());
	}
	if (!tiled_element_dispatch) {
		auto last_fill_use = compute_last_fill_use(
				elements, element_tasks, building_part_groups, building_group_members);
		expiring_fills = fills_expiring_at(last_fill_use);
	}
	auto release_task_fills = [&](std::size_t task_index) {
		if (!tile_fill_reader_state)
			release_finished_fills(flood_fill_cache, expiring_fills, task_index);
	};
	auto release_tile_fills_for = [&](std::size_t tile_index) {
		if (tile_fill_reader_state &&
				tile_index < tile_fill_reader_state->tile_ids.size()) {
			std::lock_guard<std::mutex> lock(tile_fill_release_mutex);
			release_tile_fills(tile_fill_reader_state->tile_ids[tile_index],
					tile_fill_reader_state->remaining_readers, flood_fill_cache);
		}
	};

	// All roads share the same immutable connectivity and marking index.
	// Rust builds Java and Bedrock tiles against independent editors, then merges
	// results in stable order in bounded batches. Only use worker editors when
	// the host supplies overlay-backed writes and backend callbacks are tile-safe.
	const bool regional_ground_passes = tiled_element_dispatch &&
										(java_format || bedrock_world) &&
										element_tiles.size() >= 3;
	const std::size_t model_unit_count =
			model_pipeline ? model_pipeline->wikidata().placements.size() : 0;
	const std::size_t plane_unit_count = plane_candidates.size();
	const std::size_t stadium_unit_count = stadium_plan.placement_count();
	const std::size_t landmark_unit_count = landmark_plan.placements.size();
	const std::size_t plane_unit_begin = model_unit_count;
	const std::size_t stadium_unit_begin = plane_unit_begin + plane_unit_count;
	const std::size_t landmark_unit_begin = stadium_unit_begin + stadium_unit_count;
	DeferredPlacements deferred_placements;
	const bool deferred_placements_active = eviction_active && regional_ground_passes;
	std::set<std::pair<int, int>> styled_regions;
	std::vector<std::pair<int, int>> tile_regions;
	std::set<std::pair<int, int>> real_regions;
	std::map<std::pair<int, int>, std::size_t> remaining_region_tiles;
	if (deferred_placements_active) {
		std::vector<std::vector<std::pair<int, int>>> unit_regions;
		if (model_pipeline) {
			auto regions = model_pipeline->placement_regions(args.scale);
			unit_regions.insert(unit_regions.end(),
					std::make_move_iterator(regions.begin()),
					std::make_move_iterator(regions.end()));
		}
		auto plane_regions = structures::plane::placement_regions(plane_candidates);
		unit_regions.insert(unit_regions.end(),
				std::make_move_iterator(plane_regions.begin()),
				std::make_move_iterator(plane_regions.end()));
		auto stadium_regions = stadium_plan.placement_regions();
		unit_regions.insert(unit_regions.end(),
				std::make_move_iterator(stadium_regions.begin()),
				std::make_move_iterator(stadium_regions.end()));
		auto landmark_regions = landmarks::placement_regions(landmark_plan, args.scale);
		unit_regions.insert(unit_regions.end(),
				std::make_move_iterator(landmark_regions.begin()),
				std::make_move_iterator(landmark_regions.end()));
		tile_regions.reserve(element_tiles.size());
		for (const auto &tile : element_tiles) {
			const auto region = std::pair{
					tiles::region_floor(tile.min_x), tiles::region_floor(tile.min_z)};
			tile_regions.push_back(region);
			real_regions.insert(region);
		}
		// A region is not final when only its own tile has merged: neighboring
		// tile tasks can write into it through element/model halos. Track every
		// in-world tile that may contribute to each 3x3 region neighborhood, as
		// Rust's streaming coordinator does before releasing or styling regions.
		for (const auto &source : tile_regions)
			for (int dz = -1; dz <= 1; ++dz)
				for (int dx = -1; dx <= 1; ++dx) {
					const auto target = std::pair{source.first + dx, source.second + dz};
					if (real_regions.contains(target))
						++remaining_region_tiles[target];
				}
		deferred_placements = DeferredPlacements(
				std::move(unit_regions), [&real_regions](const auto region) {
					return real_regions.contains(region);
				});
	}
	std::set<std::pair<int, int>> deferred_write_regions;
	if (deferred_placements_active)
		for (const auto &region : deferred_placements.regions())
			deferred_write_regions.insert(region);
	// Winter and ruins styling reads road elevations after tiles merge. Preserve
	// those overrides for every style region, not only regions with deferred models.
	const bool keep_roads_for_style = world_style::is_active(args);
	auto execute_deferred_placements = [&](const std::vector<std::size_t> &units) {
		if (units.empty())
			return;
		std::vector<std::size_t> model_units, plane_units, stadium_units, landmark_units;
		for (const auto unit : units) {
			if (unit < model_unit_count)
				model_units.push_back(unit);
			else if (unit < stadium_unit_begin)
				plane_units.push_back(unit - plane_unit_begin);
			else if (unit < landmark_unit_begin)
				stadium_units.push_back(unit - stadium_unit_begin);
			else if (unit < landmark_unit_begin + landmark_unit_count)
				landmark_units.push_back(unit - landmark_unit_begin);
		}
		if (model_pipeline && !model_units.empty())
			model_pipeline->place_selected(
					wikidata_provider, editor, args.scale, model_units);
		if (!plane_units.empty()) {
			std::vector<structures::plane::Placement> selected;
			selected.reserve(plane_units.size());
			for (const auto index : plane_units)
				if (index < plane_candidates.size())
					selected.push_back(plane_candidates[index]);
			structures::plane::place_plane_placements(editor, selected);
		}
		if (!stadium_units.empty())
			element_processing::stadiums::place_stadiums(
					editor, stadium_plan, stadium_units);
		for (const auto index : landmark_units)
			if (index < landmark_plan.placements.size())
				landmarks::place(editor, landmark_plan.placements[index], args.scale,
						args.rotation,
						index < landmark_neighbours_kept.size()
								? &landmark_neighbours_kept[index]
								: nullptr);
	};
	auto style_region_if_ready = [&](const std::pair<int, int> &region) {
		const auto remaining = remaining_region_tiles.find(region);
		if (!deferred_placements_active || remaining == remaining_region_tiles.end() ||
				remaining->second != 0 || deferred_placements.holds(region) ||
				!styled_regions.insert(region).second)
			return;
		editor.clear_strict_bounds();
		world_style::apply_region(
				editor, args, building_footprints, region.first, region.second);
		if (world_style::is_active(args)) {
			if (!flood_map && !deferred_write_regions.contains(region))
				editor.release_road_surface_overrides(region.first, region.second);
			editor.release_transparent_to_snow(region.first, region.second);
		}
	};
	water_steps::Borders water_borders;
	std::mutex water_borders_mutex;
	std::atomic<std::int64_t> water_steps_elapsed_ns{0};
	auto complete_deferred_tile = [&](const TileBounds &tile) {
		if (!deferred_placements_active)
			return true;
		if (!editor.flush_deferred_tile_merges())
			return false;
		// Deferred placements and regional styling intentionally escape the
		// just-merged tile's element bounds; the next tile reinstates its bounds.
		editor.clear_strict_bounds();
		const auto completed_region = std::pair{
				tiles::region_floor(tile.min_x), tiles::region_floor(tile.min_z)};
		std::vector<std::pair<int, int>> newly_ready;
		std::vector<std::pair<int, int>> flushable_regions;
		for (int dz = -1; dz <= 1; ++dz)
			for (int dx = -1; dx <= 1; ++dx) {
				const auto region = std::pair{
						completed_region.first + dx, completed_region.second + dz};
				auto remaining = remaining_region_tiles.find(region);
				if (remaining == remaining_region_tiles.end() || remaining->second == 0)
					continue;
				if (--remaining->second == 0) {
					if (!args.winter) {
						std::lock_guard<std::mutex> lock(water_borders_mutex);
						const auto water_steps_start = Bench::Clock::now();
						water_steps::shape_region(editor, water_borders, region,
								args.caves, [&](water_steps::Borders::Region r) {
									return real_regions.contains(r);
								});
						water_steps_elapsed_ns.fetch_add(
								std::chrono::duration_cast<std::chrono::nanoseconds>(
										Bench::Clock::now() - water_steps_start)
										.count(),
								std::memory_order_relaxed);
					}
					flushable_regions.push_back(region);
					newly_ready.push_back(region);
				}
			}
		// Release every newly-complete region before styling any of them. A model
		// spanning two regions may become placeable on this tile and still write
		// back into another region that reached zero in the same completion step.
		for (const auto &region : flushable_regions) {
			const auto waves = deferred_placements.complete(region);
			for (const auto &wave : waves) {
				for (const auto unit : wave) {
					const auto &regions = deferred_placements.regions_of(unit);
					newly_ready.insert(newly_ready.end(), regions.begin(), regions.end());
				}
				execute_deferred_placements(wave);
			}
		}
		std::sort(newly_ready.begin(), newly_ready.end());
		newly_ready.erase(
				std::unique(newly_ready.begin(), newly_ready.end()), newly_ready.end());
		for (const auto &region : newly_ready)
			style_region_if_ready(region);
		return true;
	};
	const bool parallel_tile_workers =
			regional_ground_passes && bool(editor.begin_tile_sink) &&
			bool(editor.merge_tile_sink) && editor.tile_worker_callbacks_safe();
	const auto detected_threads =
			std::max(1u, std::min(16u, std::thread::hardware_concurrency()));
	const auto pool_threads = static_cast<std::size_t>(
			args.threads ? std::max(1u, *args.threads) : detected_threads);
	if (!tiled_element_dispatch)
		tile_available_memory_mb = available_memory_mb(args);
	const auto tile_batch_size = tile_processing_threads(
			pool_threads, tile_available_memory_mb, args.fillground);
	std::size_t deferred_tiles_in_batch = 0;
	if (regional_ground_passes)
		editor.set_defer_tile_merges(true);
	auto begin_generation_tile = [&](WorldEditor &tile_editor, std::size_t tile_index) {
		// fm: Async tile threads must bind the same immutable native rail network.
		railways::advtrains::use_network(tile_editor);
		// ===
		const auto &tile = element_tiles[tile_index];
		const int min_x = std::max(tile.min_x, xzbbox.min_x());
		const int max_x = std::min(tile.max_x - 1, xzbbox.max_x());
		const int min_z = std::max(tile.min_z, xzbbox.min_z());
		const int max_z = std::min(tile.max_z - 1, xzbbox.max_z());
		tile_editor.set_strict_bounds(min_x, min_z, max_x, max_z);
		tile_editor.set_tile_editor_bounds(
				std::max(tile.min_x - TILE_EDITOR_HALO, xzbbox.min_x()),
				std::max(tile.min_z - TILE_EDITOR_HALO, xzbbox.min_z()),
				std::min(tile.max_x - 1 + TILE_EDITOR_HALO, xzbbox.max_x()),
				std::min(tile.max_z - 1 + TILE_EDITOR_HALO, xzbbox.max_z()));
		const bool began = tile_editor.begin_tile(
				tile.min_x, tile.min_z, tile.max_x - 1, tile.max_z - 1);
		if (!began)
			tile_editor.report_generation_error("failed to begin tile overlay");
		return began;
	};
	auto merge_finished_tile = [&](WorldEditor &tile_editor, const TileBounds &tile) {
		const bool merged = tile_editor.merge_tile(
				tile.min_x, tile.min_z, tile.max_x - 1, tile.max_z - 1);
		if (!merged) {
			editor.report_generation_error("failed to finish tile overlay");
			return false;
		}
		if (&tile_editor != &editor &&
				!editor.merge_tile_worker(std::move(tile_editor), tile.min_x, tile.min_z,
						tile.max_x - 1, tile.max_z - 1,
						eviction_active && !keep_roads_for_style ? &deferred_write_regions
																 : nullptr)) {
			editor.report_generation_error("failed to collect tile worker result");
			return false;
		}
		if (deferred_placements_active) {
			deferred_tiles_in_batch = 0;
			if (!complete_deferred_tile(tile)) {
				editor.report_generation_error(
						"failed to flush completed placement region");
				return false;
			}
		} else if (++deferred_tiles_in_batch >= tile_batch_size) {
			deferred_tiles_in_batch = 0;
			if (!editor.flush_deferred_tile_merges()) {
				editor.report_generation_error("failed to merge tile overlay batch");
				return false;
			}
		}
		return true;
	};
	progress::emit_gui_progress_update(20.0, "Generating area...");
	const std::size_t generation_work_total =
			regional_ground_passes ? element_tiles.size() : element_tasks.size();
	std::atomic<std::size_t> completed_generation_tiles{0};
	std::atomic<int> last_generation_progress_bucket{regional_ground_passes ? 20 : 80};
	auto report_generation_work = [&](std::size_t completed) {
		if (generation_work_total == 0)
			return;
		const double pct = 20.0 + 50.0 * std::min(completed, generation_work_total) /
										  static_cast<double>(generation_work_total);
		const int bucket =
				static_cast<int>(std::floor(pct * (regional_ground_passes ? 1.0 : 4.0)));
		int previous = last_generation_progress_bucket.load(std::memory_order_relaxed);
		while (bucket > previous) {
			if (last_generation_progress_bucket.compare_exchange_weak(previous, bucket,
						std::memory_order_relaxed, std::memory_order_relaxed)) {
				progress::emit_gui_progress_update_ex(pct, "", eviction_active);
				break;
			}
		}
	};
	auto report_finished_tile = [&] {
		const auto completed =
				completed_generation_tiles.fetch_add(1, std::memory_order_relaxed) + 1;
		report_generation_work(completed);
	};
	std::vector<stations::StationVoid> deferred_station_voids;
	std::mutex deferred_station_voids_mutex;
	auto finish_ground_tile = [&](WorldEditor &tile_editor,
									  ElementDispatchState &tile_state,
									  std::size_t tile_index,
									  bool return_worker_result = false) {
		WorldEditor &editor = tile_editor;
		const auto &tile = element_tiles[tile_index];
		const int min_x = std::max(tile.min_x, xzbbox.min_x());
		const int max_x = std::min(tile.max_x - 1, xzbbox.max_x());
		const int min_z = std::max(tile.min_z, xzbbox.min_z());
		const int max_z = std::min(tile.max_z - 1, xzbbox.max_z());
		if (min_x > max_x || min_z > max_z) {
			const bool merged = return_worker_result
										? tile_editor.merge_tile(tile.min_x, tile.min_z,
												  tile.max_x - 1, tile.max_z - 1)
										: merge_finished_tile(tile_editor, tile);
			if (merged && regional_ground_passes)
				report_finished_tile();
			return merged;
		}
		editor.set_strict_bounds(min_x, min_z, max_x, max_z);
		// These POI/address plates need their host building, and must precede
		// ground decoration just like other tile-owned element writes.
		if (editor.signage_enabled())
			for (const auto element_index : element_assignments[tile_index]) {
				const auto &element = elements[element_index];
				if (element.is_node())
					signage::generate_node_facade_signage(
							editor, element.as_node(), building_footprints, road_mask);
			}
		// Rust renders station platforms immediately after element placement and
		// before ground decoration; keep that order so the ground pass sees the
		// platform deck and does not leave vegetation/details through it.
		stations::render_surface_platforms(editor, station_surface_groups, elements,
				station_mapped_covers, bridge_structures, road_mask, building_footprints,
				min_x, min_z, max_x, max_z, args.scale);
		stations::render_mapped_covers(editor, station_mapped_covers,
				station_surface_groups, elements, road_mask, rail_mask, min_x, min_z,
				max_x, max_z, args.scale);
		if (editor.piste_index)
			editor.piste_index->place(editor);
		if (!ground_skylight_cells->empty())
			tile_editor.set_skylights(element_processing::fm_skylights::bitmap(
					*ground_skylight_cells, xzbbox));
		// Rust reserves underground halls and entrance voids before terrain and
		// cave generation. Keep the LIGHT placeholders until the final hall pass
		// below so carving, ores, and decoration cannot claim those cells.
		std::vector<stations::StationVoid> tile_station_voids;
		if (editor.station_tunnel_pins)
			tile_station_voids = stations::render_underground_halls(
					editor, *editor.station_tunnel_pins, args.post_apocalyptic);
		ground_generation::generate_ground_region(editor, args, xzbbox,
				building_footprints, min_x, max_x, min_z, max_z,
				tunnel_footprint.is_empty() ? nullptr : &tunnel_footprint,
				&bridge_surface);
		railways::clear_rail_gauge(editor, building_footprints);
		if (args.caves) {
			const caves::CaveRect cave_world = cave_world_bounds();
			const caves::CaveRect cave_region{min_x, max_x, min_z, max_z};
			caves::CaveEllipsoids tile_ellipsoids;
			std::unordered_set<std::int64_t> cave_air;
			caves::carve_region(editor, cave_region, cave_world, cave_seed,
					world_editor::terrain_floor_y(), &tile_ellipsoids, &cave_air);
			const caves::CaveShapeQuery cave_shape(editor, cave_world, cave_region,
					cave_seed, world_editor::terrain_floor_y(), tile_ellipsoids);
			std::unordered_set<std::int64_t> cave_basin_fluid;
			std::unordered_set<std::int64_t> cave_water_cells;
			caves::WaterPlan cave_water_plan;
			caves::generate_water_features(editor, cave_world, cave_region, cave_seed,
					world_editor::terrain_floor_y(), args, cave_shape, &cave_basin_fluid,
					&cave_water_cells, &cave_air, &cave_water_plan);
			caves::generate_deep_lava_sea(editor, cave_region,
					world_editor::terrain_floor_y(), cave_air, cave_water_cells,
					&cave_basin_fluid);
			caves::stamp_schematics_region(editor, cave_region, cave_air, cave_seed,
					world_editor::terrain_floor_y(), args, &cave_basin_fluid);
			caves::place_ores_region(editor, cave_region, cave_seed,
					world_editor::terrain_floor_y(), more_cave_ores);
			caves::decorate_region(editor, cave_region, cave_world, cave_seed,
					world_editor::terrain_floor_y(), args, cave_shape, cave_water_plan,
					&cave_basin_fluid, &cave_water_cells, &cave_air, [&](int x, int z) {
						return tunnel_footprint.contains(x, z) ||
							   (editor.station_tunnel_pins &&
									   editor.station_tunnel_pins->digs(x, z));
					});
		} else if (args.fillground) {
			ore_generation::generate_ores_region(
					editor, min_x, max_x, min_z, max_z, false);
		}
		water_depth::carve_lc_water_region(editor, *big_water_field, road_mask,
				tunnel_footprint, min_x, max_x, min_z, max_z, &bridge_surface);
		water_depth::pierce_support_columns(editor);
		highways::drop_lamps_in_water(editor);
		amenities::drop_furniture_in_water(editor);
		element_processing::fm_skylights::lay(editor, *ground_skylight_cells);
		// Rust's eviction path cannot run these passes after regions have been
		// released. Match it by reopening tunnel interiors after the tile's ground,
		// ore and water writes, then sealing any newly exposed cave fluids before
		// this tile is merged. The editor's strict bounds keep the global tunnel
		// indexes from writing outside the tile being finalized.
		if (regional_ground_passes && eviction_active) {
			std::vector<highways::TunnelLight> tunnel_lights;
			if (!tile_state.rail_tunnel_points.empty())
				tunnel_lights = railways::carve_rail_tunnel_interior(
						editor, tile_state.rail_tunnel_points);
			if (!tile_state.highway_tunnel_cells.empty()) {
				auto road_lights = highways::carve_highway_tunnel_interior(
						editor, tile_state.highway_tunnel_cells);
				tunnel_lights.insert(
						tunnel_lights.end(), road_lights.begin(), road_lights.end());
			}
			highways::finish_road_entrances(editor, tile_state.road_entrances);
			highways::finish_road_stripes(editor, tile_state.road_stripes);
			highways::finish_road_steps(editor, tile_state.road_steps);
			highways::light_tunnels(editor, tunnel_lights, args.post_apocalyptic);
		}
		if (regional_ground_passes && eviction_active) {
			stations::clear_underground_voids(editor, tile_station_voids);
		} else if (regional_ground_passes && !tile_station_voids.empty()) {
			std::lock_guard<std::mutex> lock(deferred_station_voids_mutex);
			deferred_station_voids.insert(deferred_station_voids.end(),
					tile_station_voids.begin(), tile_station_voids.end());
		}
		// Station stairs and halls are opened after the tile ground/water passes;
		// seal any fluids those openings exposed before merging this tile.
		if (regional_ground_passes && eviction_active && args.caves)
			caves::seal_floating_fluid_region(editor, {min_x, max_x, min_z, max_z},
					world_editor::terrain_floor_y());
		if (deferred_placements_active && !args.winter) {
			std::lock_guard<std::mutex> lock(water_borders_mutex);
			water_steps::collect_region_candidates(
					editor, water_borders, min_x, max_x, min_z, max_z);
		}
		const bool merged = return_worker_result
									? tile_editor.merge_tile(tile.min_x, tile.min_z,
											  tile.max_x - 1, tile.max_z - 1)
									: merge_finished_tile(tile_editor, tile);
		if (merged && regional_ground_passes)
			report_finished_tile();
		return merged;
	};
	std::size_t active_tile = std::numeric_limits<std::size_t>::max();
	std::size_t next_ground_tile = 0;
	std::optional<WorldEditor> active_tile_worker;
	ElementDispatchState active_tile_dispatch_state;
	auto collect_tile_dispatch_state = [&](const ElementDispatchState &state,
											   const TileBounds &tile) {
		for (const auto &point : state.rail_tunnel_points)
			if (tile.contains(std::get<0>(point), std::get<1>(point)))
				dispatch_state.rail_tunnel_points.push_back(point);
		dispatch_state.highway_tunnel_cells.insert(
				dispatch_state.highway_tunnel_cells.end(),
				state.highway_tunnel_cells.begin(), state.highway_tunnel_cells.end());
		dispatch_state.road_steps.insert(dispatch_state.road_steps.end(),
				state.road_steps.begin(), state.road_steps.end());
		dispatch_state.road_stripes.insert(dispatch_state.road_stripes.end(),
				state.road_stripes.begin(), state.road_stripes.end());
		dispatch_state.road_entrances.insert(dispatch_state.road_entrances.end(),
				state.road_entrances.begin(), state.road_entrances.end());
	};
	struct GroundMarksOnlyScope
	{
		WorldEditor &editor;
		bool previous;
		explicit GroundMarksOnlyScope(WorldEditor &e) :
				editor(e), previous(e.is_ground_marks_only())
		{
			editor.set_ground_marks_only(true);
		}
		~GroundMarksOnlyScope() { editor.set_ground_marks_only(previous); }
	};
	auto mark_landmark_replaced_building = [&](WorldEditor &target,
												   const ProcessedElement &element) {
		if (effective_args.mode == GenerationMode::Blueprint)
			return;
		GroundMarksOnlyScope marks_only(target);
		if (element.is_way()) {
			const auto &way = element.as_way();
			if ((!way.tags.contains("building") && !way.tags.contains("building:part")) ||
					way.tags.get("man_made") == std::optional<std::string>("pier") ||
					attractions::claims(way.tags) ||
					fuel_stations::is_station_canopy(target, way) ||
					station_cover_buildings.contains(way.id))
				return;
			const auto group = building_part_groups.find(way.id);
			buildings::generate_buildings(&target, way, effective_args, std::nullopt,
					flood_fill_cache, building_passages, nullptr,
					group == building_part_groups.end()
							? std::nullopt
							: std::optional<std::uint64_t>(group->second),
					&road_mask, &building_footprints, &building_group_members,
					interior_use_index ? &*interior_use_index : nullptr, &rail_passages,
					&building_neighbour_heights, &attached_building_insets, &party_tops,
					building_era_index ? &*building_era_index : nullptr,
					&landmark_plan.entry_reliefs, &bridge_surface, &facade_street_ranks);
			return;
		}
		if (element.is_relation()) {
			const auto &relation = element.as_relation();
			if (element_processing::relation_area(relation.tags) !=
					std::optional<element_processing::RelationArea>(
							element_processing::RelationArea::Building))
				return;
			buildings::generate_building_from_relation(target, relation, effective_args,
					flood_fill_cache, clip_bbox, building_passages,
					interior_use_index ? &*interior_use_index : nullptr, &road_mask,
					&building_footprints, &building_group_members, &rail_passages,
					&party_tops, &building_data.relation_part_groups,
					building_era_index ? &*building_era_index : nullptr,
					&landmark_plan.entry_reliefs, &facade_street_ranks);
		}
	};
	auto process_assigned_element = [&](WorldEditor &target, ElementDispatchState &state,
											std::size_t task_index,
											std::size_t element_index) {
		WorldEditor &editor = target;
		const auto &element = elements[element_index];
		// Rust passes the same normalized generation options to every element;
		// terrain-aware handlers query their own coordinates rather than mutating
		// the shared flat-ground fallback from an element's first node.
		const Args &args = effective_args;
		if (args.mode != GenerationMode::Blueprint && element.is_relation() &&
				suppressed_relations.count(element.id())) {
			release_task_fills(task_index);
			return;
		}
		const std::pair<std::string, std::uint64_t> suppression_key{
				std::string(element.kind()), element.id()};
		if (!outline_suppression.contains(suppression_key) &&
				std::find(landmark_plan.suppressed.begin(),
						landmark_plan.suppressed.end(),
						suppression_key) != landmark_plan.suppressed.end())
			mark_landmark_replaced_building(editor, element);
		if (outline_suppression.count({std::string(element.kind()), element.id()})) {
			release_task_fills(task_index);
			return;
		}
		if (model_pipeline &&
				std::find(model_pipeline->suppressed().begin(),
						model_pipeline->suppressed().end(),
						std::pair<std::string, std::uint64_t>{std::string(element.kind()),
								element.id()}) != model_pipeline->suppressed().end()) {
			release_task_fills(task_index);
			return;
		}
		if (!landmark_plan.suppressed.empty() &&
				std::find(landmark_plan.suppressed.begin(),
						landmark_plan.suppressed.end(),
						std::pair<std::string, std::uint64_t>{std::string(element.kind()),
								element.id()}) != landmark_plan.suppressed.end()) {
			release_task_fills(task_index);
			return;
		}
		if (stadium_plan.suppressed.contains(
					{std::string(element.kind()), element.id()})) {
			release_task_fills(task_index);
			return;
		}

		if (element.is_way()) {
			auto const &way = element.as_way();
			if (way.tags.contains("barrier") && !way.tags.contains("building") &&
					way.tags.get("power") == std::optional<std::string>("generator"))
				power::generate_power(editor, element, building_footprints,
						flood_fill_cache, bridge_surface, args.timeout);

			if (way.tags.get("man_made") == std::optional<std::string>("pier")) {
				// Rust dispatches piers directly to the waterfront pass before the
				// generic man_made layer/level filtering and before building handling.
				// Keep that ordering here as piers may also carry building/path tags.
				waterfront::generate_pier(editor, element, flood_fill_cache, args);
			} else if (args.mode != GenerationMode::Blueprint &&
					   attractions::claims(way.tags) &&
					   attractions::generate_ride(editor, element, flood_fill_cache,
							   building_footprints, road_mask, args.scale,
							   args.timeout)) {
			} else if (args.mode != GenerationMode::Blueprint &&
					   fuel_stations::is_station_canopy(editor, way) &&
					   fuel_stations::generate_canopy(editor, way, flood_fill_cache,
							   road_mask, args.scale, args.timeout)) {
				if (way.tags.get("amenity") == std::optional<std::string>("fuel"))
					fuel_stations::generate_station(editor, element, flood_fill_cache,
							building_footprints, road_mask, args.scale, args.timeout);
			} else if ((way.tags.contains("building") ||
							   way.tags.contains("building:part")) &&
					   station_cover_buildings.contains(way.id)) {
				// The station surface pass owns mapped platform covers in every mode.
			} else if (args.mode == GenerationMode::Blueprint &&
					   (way.tags.contains("building") ||
							   way.tags.contains("building:part"))) {
				blueprint::generate_outline(editor, way);
			} else if (way.tags.contains("building") ||
					   way.tags.contains("building:part")) {
				if (station_outline_suppressed.find(way.id) ==
						station_outline_suppressed.end()) {
					auto group = building_part_groups.find(way.id);
					std::optional<building_facade::FacadeAnchor> anchor;
					{
						BuildingReliefScope relief(editor);
						anchor = buildings::generate_buildings(&editor, way, args,
								std::optional<int>{}, flood_fill_cache, building_passages,
								nullptr,
								group == building_part_groups.end()
										? std::nullopt
										: std::optional<std::uint64_t>(group->second),
								&road_mask, &building_footprints, &building_group_members,
								interior_use_index ? &*interior_use_index : nullptr,
								&rail_passages, &building_neighbour_heights,
								&attached_building_insets, &party_tops,
								building_era_index ? &*building_era_index : nullptr,
								&landmark_plan.entry_reliefs, &bridge_surface,
								&facade_street_ranks);
					}
					if (editor.signage_enabled())
						signage::generate_building_signage(editor, way, anchor);
					if (way.tags.get("amenity") == std::optional<std::string>("fuel"))
						fuel_stations::generate_station(editor, element, flood_fill_cache,
								building_footprints, road_mask, args.scale, args.timeout);
				}
			} else if (aerialways::is_lift(way.tags)) {
				aerialways::generate_aerialway(
						editor, way, building_footprints, road_mask);
			} else if (structures::jetbridge::claims(way)) {
				structures::jetbridge::generate_jet_bridge(
						editor, way, building_footprints);
			} else if (way.tags.contains("highway")) {
				// Bedrock consumes the backend-neutral network when its addon is
				// assembled after generation; Java places marker/display entities now.
				if (editor.car_network && java_world)
					editor.car_network->place_way(editor, way.id);
				const auto tunnel_cell_start = state.highway_tunnel_cells.size();
				const bool tunnel_rendered =
						highways::renders_as_highway_tunnel(way) &&
						highways::generate_highway_tunnel_shell(editor, way, args,
								tunnel_internal_endpoints, tunnel_portals,
								state.highway_tunnel_cells);
				if (tunnel_rendered) {
					highways::append_tunnel_road_steps(way, state.highway_tunnel_cells,
							tunnel_cell_start, state.road_steps);
					highways::append_tunnel_road_stripes(way, state.highway_tunnel_cells,
							tunnel_cell_start, args, marking_index, state.road_stripes);
					highways::append_tunnel_road_entrances(way,
							state.highway_tunnel_cells, tunnel_cell_start, tunnel_portals,
							state.road_entrances);
				} else {
					highways::generate_highways_internal(editor, element, args,
							highway_connectivity, &flood_fill_cache, args.timeout,
							road_mask, bridge_structures, bridge_surface, tunnel_portals,
							marking_index,
							tunnel_footprint.is_empty() ? nullptr : &tunnel_footprint,
							&building_footprints, &wall_footprints, &state.road_steps);
				}
				if (editor.signage_enabled())
					signage::generate_highway_way_signage(
							editor, way, building_footprints, road_mask);
				signage::generate_guide_signage(
						editor, way, building_footprints, bridge_surface);
				signage::generate_town_signage(
						editor, way, building_footprints, bridge_surface);
			} else if (way.tags.get("amenity") == std::optional<std::string>("fuel")) {
				fuel_stations::generate_station(editor, element, flood_fill_cache,
						building_footprints, road_mask, args.scale, args.timeout);
			} else if (swimming_pools::is_swimming_pool(way.tags)) {
				swimming_pools::generate(editor, way, args, flood_fill_cache,
						building_footprints, road_mask);
			} else if (golf::claims(way.tags)) {
				golf::generate_golf(editor, way, args, flood_fill_cache);
			} else if (camp_sites::claims(way.tags)) {
				camp_sites::generate_camp_site(editor, way, flood_fill_cache,
						building_footprints, road_mask, args.timeout);
			} else if (cemetery::claims(way.tags)) {
				cemetery::generate_cemetery(editor, way, args, flood_fill_cache,
						building_footprints, road_mask, bridge_surface);
			} else if (way.tags.contains("landuse")) {
				landuse::generate_landuse(editor, way, args, flood_fill_cache,
						building_footprints, road_mask, bridge_surface);
			} else if (way.tags.contains("natural") &&
					   way.tags.get("amenity") !=
							   std::optional<std::string>(std::string("fountain"))) {
				natural::generate_natural(editor, element, args, flood_fill_cache,
						building_footprints, bridge_surface);
			} else if (way.tags.contains("amenity")) {
				if (way.tags.get("amenity") == std::optional<std::string>("fuel"))
					fuel_stations::generate_station(editor, element, flood_fill_cache,
							building_footprints, road_mask, args.scale, args.timeout);
				amenities::generate_amenities(editor, element, args, flood_fill_cache,
						road_mask, bridge_surface, wall_footprints);
				if (editor.signage_enabled() && way.tags.get("amenity") == "parking")
					signage::generate_parking_signage(
							editor, way, building_footprints, road_mask);
			} else if (way.tags.contains("leisure")) {
				leisure::generate_leisure(editor, way, args, flood_fill_cache,
						building_footprints, bridge_surface, road_mask);
			} else if (way.tags.contains("barrier")) {
				barriers::generate_barriers(editor, element, bridge_surface,
						barrier_clearance, building_footprints);
			} else if (way.tags.contains("waterway")) {
				auto it_val = way.tags.find("waterway");
				if (it_val != way.tags.end() &&
						(it_val->second == "dock" || it_val->second == "riverbank")) {
					std::optional<int> surface_level;
					if (still_surfaces.has("way", way.id))
						surface_level = still_surfaces.get("way", way.id);
					water_areas::generate_water_area_from_way(editor, way,
							*big_water_field, road_mask,
							tunnel_footprint.is_empty() ? nullptr : &tunnel_footprint,
							bridge_surface, surface_level);
				} else {
					const auto *piped_under_roads =
							(args.river_bed != RiverBed::Off ||
									args.water_detail != WaterDetail::Default)
									? &bridge_surface
									: nullptr;
					waterways::generate_waterways(editor, way, args.water_detail,
							args.scale,
							waterways::ChannelBed{*big_water_field, road_mask,
									tunnel_footprint, piped_under_roads,
									roads_at_grade.get()});
				}
			} else if (way.tags.contains("railway")) {
				railways::generate_railways(editor, way, state.rail_tunnel_points,
						bridge_context->outlines, road_mask, building_footprints,
						rail_mask, bridge_structures, bridge_surface, rail_joins);
			} else if (way.tags.contains("roller_coaster")) {
				railways::generate_roller_coaster(editor, way);
			} else if (way.tags.contains("aeroway") ||
					   way.tags.contains("area:aeroway")) {
				highways::generate_aeroway(
						editor, way, args, building_footprints, flood_fill_cache);
			} else if (const auto form = statues::form(way.tags); form) {
				statues::place_on_way(editor, way, *form);
			} else if (way.tags.get("tomb") ==
					   std::optional<std::string>(std::string("pyramid"))) {
				historic::generate_pyramid(editor, way, args, flood_fill_cache);
			} else if (way.tags.contains("man_made")) {
				man_made::generate_man_made(
						editor, element, args, flood_fill_cache, building_footprints);
			} else if (way.tags.contains("power")) {
				power::generate_power(editor, element, building_footprints,
						flood_fill_cache, bridge_surface, args.timeout);
				if (editor.signage_enabled())
					signage::generate_power_signage(editor, way, road_mask);
			} else if (way.tags.contains("place")) {
				landuse::generate_place(editor, way, args, flood_fill_cache);
			} else if (golf::is_hole(way.tags)) {
				golf::generate_hole_flag(editor, way);
			}
		} else if (element.is_node()) {
			auto const &node = element.as_node();
			if (std::find(landmark_plan.suppressed.begin(),
						landmark_plan.suppressed.end(),
						std::pair<std::string, std::uint64_t>{"node", node.id}) !=
					landmark_plan.suppressed.end()) {
				release_task_fills(task_index);
				return;
			}
			// Point fountains may sink a basin across a tile boundary. Assign the
			// point to every tile within its model reach and let each tile place the
			// owned columns; otherwise that neighboring tile's terrain pass covers
			// the basin and leaves a dry hole in the fountain.
			if (!editor.owns(node.x, node.z) &&
					structures::fountain::node_spread(node.tags, args.scale)) {
				const auto natural = node.tags.get("natural");
				const bool claimed_before =
						node.tags.contains("door") || node.tags.contains("entrance") ||
						(natural == "tree") || attractions::claims(node.tags) ||
						man_made::is_summit_cross(node.tags);
				if (!claimed_before)
					amenities::generate_amenities(editor, element, args, flood_fill_cache,
							road_mask, bridge_surface, wall_footprints);
				return;
			}
			const auto crossing = open_crossings.find(node.id);
			const bool crossing_has_sign =
					crossing != open_crossings.end() && !crossing->second.roads.empty() &&
					!crossing->second.rails.empty() &&
					crossing_clusters_with_posts.contains(crossing->second.number) &&
					(crossing->second.barrier.value_or(
							 crossing->second.service_heavy.value_or(
									 crossing->second.heavy_track)) ||
							crossing->second.light.value_or(true));
			if (editor.signage_enabled())
				signage::generate_node_signage(
						editor, node, building_footprints, road_mask, crossing_has_sign);
			place_open_level_crossing(editor, node,
					crossing == open_crossings.end() ? nullptr : &crossing->second,
					road_mask, wall_footprints, *carriageway_owner,
					marking_index.drives_on_left, crossing_models,
					java_world && !crossing_models);

			if ((node.tags.contains("door") || node.tags.contains("entrance")) &&
					!tunnel_portals.is_open_end({node.x, node.z})) {
				doors::generate_doors(editor, node);
			} else if (node.tags.contains("natural") &&
					   node.tags.get("natural") ==
							   std::optional<std::string>(std::string("tree"))) {
				natural::generate_natural(editor, element, args, flood_fill_cache,
						building_footprints, bridge_surface);
			} else if (attractions::claims(node.tags)) {
				attractions::generate_ride(editor, element, flood_fill_cache,
						building_footprints, road_mask, args.scale, args.timeout);
			} else if (man_made::is_summit_cross(node.tags)) {
				man_made::generate_summit_cross(editor, node, args);
			} else if (node.tags.get("amenity") == std::optional<std::string>("fuel")) {
				fuel_stations::generate_station(editor, element, flood_fill_cache,
						building_footprints, road_mask, args.scale, args.timeout);
			} else if (node.tags.contains("amenity")) {
				amenities::generate_amenities(editor, element, args, flood_fill_cache,
						road_mask, bridge_surface, wall_footprints);
			} else if (node.tags.contains("barrier")) {
				barriers::generate_barrier_nodes(editor, node, bridge_surface);
			} else if (node.tags.contains("highway") || highways::is_signal(node.tags)) {
				highways::generate_highways_internal(editor, element, args,
						highway_connectivity, &flood_fill_cache, args.timeout, road_mask,
						bridge_structures, bridge_surface, tunnel_portals, marking_index,
						tunnel_footprint.is_empty() ? nullptr : &tunnel_footprint,
						&building_footprints, &wall_footprints);
			} else if (node.tags.get("aeroway") ==
					   std::optional<std::string>(std::string("helipad"))) {
				highways::generate_helipad_node(editor, node, args, building_footprints);
			} else if (cemetery::is_mapped_grave(node.tags)) {
				cemetery::generate_mapped_grave(editor, node, building_footprints);
			} else if (camp_sites::is_pitch(node.tags)) {
				camp_sites::generate_pitch_node(editor, node);
			} else if (node.tags.contains("tourism")) {
				tourisms::generate_tourisms(editor, node, road_mask);
			} else if (node.tags.contains("man_made")) {
				man_made::generate_man_made_nodes(
						editor, node, args, building_footprints);
			} else if (node.tags.contains("power")) {
				power::generate_power_nodes(editor, node);
			} else if (node.tags.contains("historic")) {
				historic::generate_historic(editor, node);
			} else if (node.tags.contains("emergency")) {
				emergency::generate_emergency(editor, node, road_mask);
			} else if (node.tags.contains("advertising")) {
				advertising::generate_advertising(editor, node, road_mask);
			} else if (node.tags.get("leisure") ==
					   std::optional<std::string>(std::string("picnic_table"))) {
				street_furniture::generate_picnic_table(
						editor, node, road_mask, building_footprints);
			} else if (node.tags.get("natural") == std::optional<std::string>("stone") ||
					   node.tags.get("natural") == std::optional<std::string>("rock")) {
				// Rust places mapped boulders after advertising and other node
				// features so a natural marker cannot overwrite a higher-priority asset.
				if (args.scale >= 0.75 &&
						editor.cover_class(node.x, node.z) != land_cover::LC_WATER)
					natural::generate_natural(editor, element, args, flood_fill_cache,
							building_footprints, bridge_surface);
			}
		} else if (element.is_relation()) {
			auto const &rel = element.as_relation();
			if (std::find(landmark_plan.suppressed.begin(),
						landmark_plan.suppressed.end(),
						std::pair<std::string, std::uint64_t>{"relation", rel.id}) !=
					landmark_plan.suppressed.end()) {
				release_task_fills(task_index);
				return;
			}
			// Use the same ordered relation classification as Rust's process_element,
			// rather than maintaining a second chain of tag predicates here. This keeps
			// overlapping tags (for example building + natural) on one deterministic arm.
			if (const auto area_kind = element_processing::relation_area(rel.tags)) {
				switch (*area_kind) {
				case element_processing::RelationArea::Building:
					if (args.mode == GenerationMode::Blueprint) {
						blueprint::generate_relation_outline(editor, rel);
					} else {
						BuildingReliefScope relief(editor);
						buildings::generate_building_from_relation(editor, rel, args,
								flood_fill_cache, clip_bbox, building_passages,
								interior_use_index ? &*interior_use_index : nullptr,
								&road_mask, &building_footprints, &building_group_members,
								&rail_passages, &party_tops,
								&building_data.relation_part_groups,
								building_era_index ? &*building_era_index : nullptr,
								&landmark_plan.entry_reliefs, &facade_street_ranks);
					}
					break;
				case element_processing::RelationArea::Water: {
					std::optional<int> surface_level;
					if (still_surfaces.has("relation", rel.id))
						surface_level = still_surfaces.get("relation", rel.id);
					water_areas::generate_water_areas_from_relation(editor, rel,
							clip_bbox, *big_water_field, road_mask,
							tunnel_footprint.is_empty() ? nullptr : &tunnel_footprint,
							bridge_surface, surface_level);
					break;
				}
				case element_processing::RelationArea::Golf:
					golf::generate_golf_from_relation(
							editor, rel, args, flood_fill_cache);
					break;
				case element_processing::RelationArea::Grounds: {
					InnerRings inners(rel);
					for (const auto &member : rel.members) {
						if (member.role != ProcessedMemberRole::Outer || !member.way)
							continue;
						const auto holes = flood_fill_cache.holes_in(
								*member.way, inners, args.timeout);
						ProcessedWay way_with_relation_tags;
						way_with_relation_tags.id = member.way->id;
						way_with_relation_tags.nodes = member.way->nodes;
						way_with_relation_tags.tags = rel.tags;
						if (camp_sites::claims(rel.tags))
							camp_sites::camp_area(editor, way_with_relation_tags,
									flood_fill_cache, building_footprints, road_mask,
									args.timeout, holes ? &*holes : nullptr);
						else
							cemetery::cemetery_area(editor, way_with_relation_tags, args,
									flood_fill_cache, building_footprints, road_mask,
									bridge_surface, holes ? &*holes : nullptr);
					}
					break;
				}
				case element_processing::RelationArea::Leisure:
					leisure::generate_leisure_from_relation(editor, rel, args,
							flood_fill_cache, building_footprints, bridge_surface,
							road_mask);
					break;
				case element_processing::RelationArea::Natural:
					natural::generate_natural_from_relation(editor, rel, args,
							flood_fill_cache, building_footprints, bridge_surface);
					break;
				case element_processing::RelationArea::Landuse:
					landuse::generate_landuse_from_relation(editor, rel, args,
							flood_fill_cache, building_footprints, road_mask,
							bridge_surface);
					break;
				case element_processing::RelationArea::Pool:
					swimming_pools::generate_relation(editor, rel, args, flood_fill_cache,
							building_footprints, road_mask);
					break;
				case element_processing::RelationArea::Parking: {
					const InnerRings inners(rel);
					for (const auto &member : rel.members) {
						if (member.role != ProcessedMemberRole::Outer || !member.way)
							continue;
						const auto holes = flood_fill_cache.holes_in(
								*member.way, inners, args.timeout);
						ProcessedWay lot = *member.way;
						lot.tags = rel.tags;
						element_processing::parking_lots::generate_parking_lot(editor,
								lot, args, flood_fill_cache, holes ? &*holes : nullptr);
						if (editor.signage_enabled())
							signage::generate_parking_signage(
									editor, lot, building_footprints, road_mask);
					}
					break;
				}
				case element_processing::RelationArea::ManMade:
					man_made::generate_man_made(editor, ProcessedElement(rel), args,
							flood_fill_cache, building_footprints);
					break;
				}
			}
		}
		// Run after processing: relation processors may consume fills for their ways.
		release_task_fills(task_index);
	};
	auto process_element_with_context = [&](WorldEditor &target,
												ElementDispatchState &state,
												std::size_t task_index,
												std::size_t element_index) {
		try {
			process_assigned_element(target, state, task_index, element_index);
		} catch (const std::out_of_range &error) {
			const auto &element = elements[element_index];
			// Keep the failure visible but identify the OSM feature; the STL's
			// unordered_map::at message alone cannot point to the bad input.
			throw std::runtime_error("OSM " + std::string(element.kind()) + " " +
									 std::to_string(element.id()) + ": " + error.what());
		}
	};
	// Rust notes plazas and pedestrian areas before any way is laid, so shared
	// paving grades and footway precedence do not depend on element order.
	element_processing::public_space::note_squares(
			editor, elements, flood_fill_cache, args);
	if (parallel_tile_workers) {
		using TileWorkerResult = std::pair<WorldEditor, ElementDispatchState>;
		bool tile_pipeline_ok = true;
		// Keep a bounded sliding window of tile jobs. Merge in the original
		// LPT/band order for deterministic first-writer semantics, but launch
		// the next tile as soon as its slot is freed so placement overlaps the
		// sequential merge instead of waiting for a whole batch to finish.
		const auto worker_count =
				std::min<std::size_t>(tile_batch_size, element_tiles.size());
		std::vector<std::future<TileWorkerResult>> workers(worker_count);
		auto launch_tile = [&](std::size_t slot, std::size_t tile_index) {
			// Snapshot the host editor on this thread: merging another completed
			// worker may mutate the host while the tile itself is being processed.
			auto tile_editor = editor.make_tile_worker();
			const auto tile_floor_state = world_editor::floor_state_snapshot();
			workers[slot] = std::async(std::launch::async,
					[&, tile_index, tile_editor = std::move(tile_editor),
							tile_floor_state]() mutable {
						world_editor::ScopedFloorState floor_state(tile_floor_state);
						ElementDispatchState tile_state;
						if (!begin_generation_tile(tile_editor, tile_index))
							throw std::runtime_error("failed to begin Arnis tile worker");
						for (const auto element_index : element_assignments[tile_index])
							process_element_with_context(tile_editor, tile_state,
									element_index, element_index);
						// Rust releases a tile's cached fills as soon as its element pass
						// finishes, before ground work and before ordered merge can stall it.
						// The shared reader counts need the helper's lock across workers.
						release_tile_fills_for(tile_index);
						if (!finish_ground_tile(
									tile_editor, tile_state, tile_index, true))
							throw std::runtime_error(
									"failed to finish Arnis tile worker");
						return TileWorkerResult{
								std::move(tile_editor), std::move(tile_state)};
					});
		};
		try {
			for (std::size_t i = 0; i < worker_count; ++i)
				launch_tile(i, i);
			for (std::size_t tile_index = 0; tile_index < element_tiles.size();
					++tile_index) {
				const auto slot = tile_index % worker_count;
				if (!workers[slot].valid())
					throw std::runtime_error("missing Arnis tile worker result");
				auto [tile_editor, tile_state] = workers[slot].get();
				const auto &tile = element_tiles[tile_index];
				if (!editor.merge_tile_worker(std::move(tile_editor), tile.min_x,
							tile.min_z, tile.max_x - 1, tile.max_z - 1,
							eviction_active && !keep_roads_for_style
									? &deferred_write_regions
									: nullptr))
					throw std::runtime_error("failed to merge Arnis tile worker");
				collect_tile_dispatch_state(tile_state, tile);
				if (deferred_placements_active) {
					deferred_tiles_in_batch = 0;
					if (!complete_deferred_tile(tile))
						throw std::runtime_error(
								"failed to flush completed placement region");
				} else if (++deferred_tiles_in_batch >= tile_batch_size) {
					deferred_tiles_in_batch = 0;
					if (!editor.flush_deferred_tile_merges())
						throw std::runtime_error("failed to merge tile overlay batch");
				}
				// Match Rust's sliding window: only free a worker slot after its
				// result has crossed the ordered merge frontier.
				const auto next_tile = tile_index + worker_count;
				if (next_tile < element_tiles.size())
					launch_tile(slot, next_tile);
			}
		} catch (const std::exception &error) {
			editor.report_generation_error(error.what());
			std::cerr << "Arnis tile worker failed: " << error.what() << '\n';
			tile_pipeline_ok = false;
		} catch (...) {
			// Rust's AbortOnPanic guard wakes the tile pipeline when a worker
			// unwinds. Match that failure path for non-std C++ exceptions too, so
			// the cleanup below always discards partial overlays and releases the
			// generation pass instead of leaving a half-open tile transaction.
			constexpr const char *message = "unknown exception in Arnis tile worker";
			editor.report_generation_error(message);
			std::cerr << "Arnis tile worker failed: " << message << '\n';
			tile_pipeline_ok = false;
		}
		if (!tile_pipeline_ok) {
			for (auto &worker : workers)
				if (worker.valid())
					worker.wait();
			if (editor.mg)
				editor.mg->discardTileOverlay();
			editor.flush_deferred_tile_merges();
			editor.set_defer_tile_merges(false);
			editor.finish_tile_pass();
			return false;
		}
		next_ground_tile = element_tiles.size();
	} else {
		for (std::size_t task_index = 0; task_index < element_tasks.size();
				++task_index) {
			const auto [element_index, tile_index] = element_tasks[task_index];
			if (tile_index != active_tile) {
				if (active_tile != std::numeric_limits<std::size_t>::max())
					release_tile_fills_for(active_tile);
				if (regional_ground_passes &&
						active_tile != std::numeric_limits<std::size_t>::max()) {
					WorldEditor &tile_editor =
							active_tile_worker ? *active_tile_worker : editor;
					ElementDispatchState &tile_state =
							active_tile_worker ? active_tile_dispatch_state
											   : dispatch_state;
					if (!finish_ground_tile(tile_editor, tile_state, active_tile)) {
						std::cerr << "Failed to merge generated Arnis tile\n";
						editor.flush_deferred_tile_merges();
						editor.set_defer_tile_merges(false);
						editor.finish_tile_pass();
						return false;
					}
					if (active_tile_worker)
						collect_tile_dispatch_state(
								active_tile_dispatch_state, element_tiles[active_tile]);
					active_tile_worker.reset();
					next_ground_tile = active_tile + 1;
				}
				while (regional_ground_passes && next_ground_tile < tile_index) {
					bool finished = false;
					if (parallel_tile_workers) {
						auto empty_worker = editor.make_tile_worker();
						ElementDispatchState empty_state;
						finished =
								begin_generation_tile(empty_worker, next_ground_tile) &&
								finish_ground_tile(
										empty_worker, empty_state, next_ground_tile);
					} else {
						finished = begin_generation_tile(editor, next_ground_tile) &&
								   finish_ground_tile(
										   editor, dispatch_state, next_ground_tile);
					}
					if (!finished) {
						std::cerr << "Failed to generate or merge empty Arnis tile\n";
						editor.flush_deferred_tile_merges();
						editor.set_defer_tile_merges(false);
						editor.finish_tile_pass();
						return false;
					}
					++next_ground_tile;
				}
				active_tile = tile_index;
				if (tiled_element_dispatch) {
					const auto &tile = element_tiles[tile_index];
					if (regional_ground_passes) {
						bool began = false;
						if (parallel_tile_workers) {
							active_tile_worker.emplace(editor.make_tile_worker());
							active_tile_dispatch_state = {};
							began = begin_generation_tile(
									*active_tile_worker, tile_index);
						} else {
							began = begin_generation_tile(editor, tile_index);
						}
						if (!began) {
							std::cerr << "Failed to begin Arnis tile generation\n";
							editor.flush_deferred_tile_merges();
							editor.set_defer_tile_merges(false);
							editor.finish_tile_pass();
							return false;
						}
					} else {
						editor.set_strict_bounds(std::max(tile.min_x, xzbbox.min_x()),
								std::max(tile.min_z, xzbbox.min_z()),
								std::min(tile.max_x - 1, xzbbox.max_x()),
								std::min(tile.max_z - 1, xzbbox.max_z()));
					}
				} else {
					editor.clear_strict_bounds();
				}
			}
			if (active_tile_worker)
				process_element_with_context(*active_tile_worker,
						active_tile_dispatch_state, task_index, element_index);
			else
				process_element_with_context(
						editor, dispatch_state, task_index, element_index);
			if (!regional_ground_passes)
				report_generation_work(task_index + 1);
		}
		if (active_tile != std::numeric_limits<std::size_t>::max())
			release_tile_fills_for(active_tile);
	}
	editor.clear_strict_bounds();
	// Tagged nodes precede ways in OSM input.  Defer address and POI facade
	// plates until every building wall exists; traffic/rail signs stay in the
	// normal node dispatcher because they do not depend on building hosts.
	if (editor.signage_enabled() && !regional_ground_passes) {
		if (tiled_element_dispatch) {
			for (std::size_t tile_index = 0; tile_index < element_tiles.size();
					++tile_index) {
				const auto &tile = element_tiles[tile_index];
				const int min_x = std::max(tile.min_x, xzbbox.min_x());
				const int max_x = std::min(tile.max_x - 1, xzbbox.max_x());
				const int min_z = std::max(tile.min_z, xzbbox.min_z());
				const int max_z = std::min(tile.max_z - 1, xzbbox.max_z());
				if (min_x > max_x || min_z > max_z)
					continue;
				editor.set_strict_bounds(min_x, min_z, max_x, max_z);
				for (const auto element_index : element_assignments[tile_index]) {
					const auto &element = elements[element_index];
					if (element.is_node())
						signage::generate_node_facade_signage(editor, element.as_node(),
								building_footprints, road_mask);
				}
			}
			editor.clear_strict_bounds();
		} else {
			for (const auto &element : elements)
				if (element.is_node())
					signage::generate_node_facade_signage(
							editor, element.as_node(), building_footprints, road_mask);
		}
	}

	if (regional_ground_passes) {
		if (active_tile != std::numeric_limits<std::size_t>::max()) {
			WorldEditor &tile_editor = active_tile_worker ? *active_tile_worker : editor;
			ElementDispatchState &tile_state =
					active_tile_worker ? active_tile_dispatch_state : dispatch_state;
			if (!finish_ground_tile(tile_editor, tile_state, active_tile)) {
				std::cerr << "Failed to merge generated Arnis tile\n";
				editor.flush_deferred_tile_merges();
				editor.set_defer_tile_merges(false);
				editor.finish_tile_pass();
				return false;
			}
			if (active_tile_worker)
				collect_tile_dispatch_state(
						active_tile_dispatch_state, element_tiles[active_tile]);
			active_tile_worker.reset();
			next_ground_tile = active_tile + 1;
		}
		while (next_ground_tile < element_tiles.size()) {
			bool finished = false;
			if (parallel_tile_workers) {
				auto empty_worker = editor.make_tile_worker();
				ElementDispatchState empty_state;
				finished =
						begin_generation_tile(empty_worker, next_ground_tile) &&
						finish_ground_tile(empty_worker, empty_state, next_ground_tile);
			} else {
				finished = begin_generation_tile(editor, next_ground_tile) &&
						   finish_ground_tile(editor, dispatch_state, next_ground_tile);
			}
			if (!finished) {
				std::cerr << "Failed to generate or merge empty Arnis tile\n";
				editor.flush_deferred_tile_merges();
				editor.set_defer_tile_merges(false);
				editor.finish_tile_pass();
				return false;
			}
			++next_ground_tile;
		}
		if (!editor.flush_deferred_tile_merges()) {
			std::cerr << "Failed to merge generated Arnis tile batch\n";
			editor.set_defer_tile_merges(false);
			editor.finish_tile_pass();
			return false;
		}
		if (deferred_placements_active)
			execute_deferred_placements(deferred_placements.drain());
		editor.set_defer_tile_merges(false);
		editor.finish_tile_pass();
		editor.clear_strict_bounds();
	}
	progress::emit_gui_progress_update_ex(70.0, "", eviction_active);
	editor.clear_strict_bounds();
	caves::CaveEllipsoids cave_ellipsoids;
	std::vector<stations::StationVoid> station_voids;
	if (!regional_ground_passes) {
		// Rust renders station surfaces and reserves hall/entrance voids in the
		// sequential path too; finish_ground_tile is only used by regional passes.
		stations::render_surface_platforms(editor, station_surface_groups, elements,
				station_mapped_covers, bridge_structures, road_mask, building_footprints,
				xzbbox.min_x(), xzbbox.min_z(), xzbbox.max_x(), xzbbox.max_z(),
				args.scale);
		stations::render_mapped_covers(editor, station_mapped_covers,
				station_surface_groups, elements, road_mask, rail_mask, xzbbox.min_x(),
				xzbbox.min_z(), xzbbox.max_x(), xzbbox.max_z(), args.scale);
		if (editor.piste_index)
			editor.piste_index->place(editor);
		if (editor.station_tunnel_pins)
			station_voids = stations::render_underground_halls(
					editor, *editor.station_tunnel_pins, args.post_apocalyptic);
		ground_generation::generate_ground_layer(editor, args, xzbbox,
				building_footprints,
				tunnel_footprint.is_empty() ? nullptr : &tunnel_footprint,
				&bridge_surface);
		railways::clear_rail_gauge(editor, building_footprints);
	}
	if (!regional_ground_passes) {
		if (args.caves) {
			progress::emit_gui_progress_update(89.0, "Carving caves...");
			std::unordered_set<std::int64_t> cave_air;
			const caves::CaveRect cave_world = cave_world_bounds();
			const caves::CaveRect cave_region{
					xzbbox.min_x(), xzbbox.max_x(), xzbbox.min_z(), xzbbox.max_z()};
			caves::carve_region(editor, cave_region, cave_world, cave_seed,
					world_editor::terrain_floor_y(), &cave_ellipsoids, &cave_air);
			std::unordered_set<std::int64_t> cave_basin_fluid;
			std::unordered_set<std::int64_t> cave_water_cells;
			caves::WaterPlan cave_water_plan;
			const caves::CaveShapeQuery cave_shape(editor, cave_world, cave_region,
					cave_seed, world_editor::terrain_floor_y(), cave_ellipsoids);
			caves::generate_water_features(editor, cave_world, cave_region, cave_seed,
					world_editor::terrain_floor_y(), args, cave_shape, &cave_basin_fluid,
					&cave_water_cells, &cave_air, &cave_water_plan);
			caves::generate_deep_lava_sea(editor, cave_region,
					world_editor::terrain_floor_y(), cave_air, cave_water_cells,
					&cave_basin_fluid);
			caves::stamp_schematics_region(editor, cave_region, cave_air, cave_seed,
					world_editor::terrain_floor_y(), args, &cave_basin_fluid);
			caves::place_ores_region(editor,
					{xzbbox.min_x(), xzbbox.max_x(), xzbbox.min_z(), xzbbox.max_z()},
					cave_seed, world_editor::terrain_floor_y(), more_cave_ores);
			caves::decorate_region(editor, cave_region, cave_world, cave_seed,
					world_editor::terrain_floor_y(), args, cave_shape, cave_water_plan,
					&cave_basin_fluid, &cave_water_cells, &cave_air, [&](int x, int z) {
						return tunnel_footprint.contains(x, z) ||
							   (editor.station_tunnel_pins &&
									   editor.station_tunnel_pins->digs(x, z));
					});
		} else if (args.fillground) {
			ore_generation::generate_ores(editor, xzbbox.min_x(), xzbbox.max_x(),
					xzbbox.min_z(), xzbbox.max_z(), true);
		}
	}
	// Cave geometry is only needed while carving and decorating the cave pass;
	// release it before the later model/landmark work, as Rust does when that
	// phase's local state goes out of scope.
	cave_ellipsoids = {};

	if (!regional_ground_passes)
		water_depth::carve_lc_water_pass(
				editor, *big_water_field, road_mask, tunnel_footprint, &bridge_surface);
	water_depth::pierce_support_columns(editor);
	if (!regional_ground_passes)
		amenities::drop_furniture_in_water(editor);
	if (!regional_ground_passes)
		highways::drop_lamps_in_water(editor);
	if (!regional_ground_passes)
		element_processing::fm_skylights::lay(editor, *ground_skylight_cells);
	// Keep the surface mask alive when the post-generation style pass needs to
	// distinguish roads/paving from natural ground; otherwise release it before
	// model placement, as Rust does after the ground/ore/water passes.
	const bool apply_world_style = world_style::is_active(args);
	if (!apply_world_style)
		editor.release_sealed_surface();
	// Tunnel interiors must be reopened after underground fill, but before
	// models: a late carve can cut holes into an already placed landmark.
	if (!(regional_ground_passes && eviction_active)) {
		std::vector<highways::TunnelLight> tunnel_lights;
		if (!dispatch_state.rail_tunnel_points.empty())
			tunnel_lights = railways::carve_rail_tunnel_interior(
					editor, dispatch_state.rail_tunnel_points);
		if (!dispatch_state.highway_tunnel_cells.empty()) {
			auto road_lights = highways::carve_highway_tunnel_interior(
					editor, dispatch_state.highway_tunnel_cells);
			tunnel_lights.insert(
					tunnel_lights.end(), road_lights.begin(), road_lights.end());
		}
		highways::finish_road_entrances(editor, dispatch_state.road_entrances);
		highways::finish_road_stripes(editor, dispatch_state.road_stripes);
		highways::finish_road_steps(editor, dispatch_state.road_steps);
		highways::light_tunnels(editor, tunnel_lights, args.post_apocalyptic);
	}
	if (regional_ground_passes && !eviction_active)
		stations::clear_underground_voids(editor, deferred_station_voids);
	if (!regional_ground_passes)
		stations::clear_underground_voids(editor, station_voids);
	if (args.caves && !(regional_ground_passes && eviction_active))
		caves::seal_floating_fluid_region(editor,
				{xzbbox.min_x(), xzbbox.max_x(), xzbbox.min_z(), xzbbox.max_z()},
				world_editor::terrain_floor_y());
	// Match Rust's final terrain-water pass: cave fluids have settled, but
	// deferred models and world styling have not yet changed the surface.
	if (deferred_placements_active && args.benchmark)
		bench.report("water_steps", std::chrono::nanoseconds(water_steps_elapsed_ns.load(
											std::memory_order_relaxed)));
	if (java_world && !args.winter && !deferred_placements_active) {
		const auto water_steps_start = Bench::Clock::now();
		water_steps::shape_world(editor, args.caves);
		const auto elapsed = Bench::Clock::now() - water_steps_start;
		bench.report("water_steps", elapsed);
		bench.exclude(elapsed);
	}
	// Rust's ChristmasPlan decorations are emitted after the terrain/water pass,
	// with whole-extract masks retained so placements avoid roads and tracks.
	element_processing::christmas::place_mapped_features(
			editor, elements, args, building_footprints, *carriageway_owner, rail_mask);
	// Rust drops the generation-only indexes and masks before model placement.
	// Keep the same lifetime boundary here: these can scale with the full area,
	// but every consumer (including regional tree placement and tunnel carving)
	// has finished by this point.
	editor.set_regional_tree_placer({});
	editor.set_mapped_regional_tree_placer({});
	editor.tree_crown_columns = {};
	editor.mapped_trunks.reset();
	shared_selector.reset();
	// The barrier index shares the road bitmap. Release it first, then drop the
	// road mask and the building-interior index, whose last consumers were the
	// completed element/tile passes above.
	barrier_clearance = {};
	interior_use_index.reset();
	road_mask_owner.reset();
	carriageway_owner.reset();
	editor.release_carriageway();
	editor.traffic_signal_index.reset();
	// Java has finished placing its cars, but Bedrock still needs the route
	// network when the vehicle behavior/resource packs are assembled below.
	if (!bedrock_world || !extras.cars)
		editor.car_network.reset();
	editor.set_water_field({});
	big_water_field.reset();
	tunnel_footprint = {};
	rail_mask = {};
	building_passages = {};
	highway_connectivity = {};
	marking_index = {};
	still_surfaces = {};
	decltype(tunnel_internal_endpoints){}.swap(tunnel_internal_endpoints);
	tunnel_portals = {};
	// fm: Retain the optional cache until this invocation ends. Shared storage
	// stays owned by the extract cache and is never cleared by a chunk.
	if (local_bridge_context)
		local_bridge_context.reset();
	// ===
	decltype(dispatch_state.rail_tunnel_points){}.swap(dispatch_state.rail_tunnel_points);
	decltype(dispatch_state.highway_tunnel_cells){}.swap(
			dispatch_state.highway_tunnel_cells);
	static const BuildingFootprintBitmap no_building_footprints;
	const BuildingFootprintBitmap *style_building_footprints = &no_building_footprints;
	if (args.post_apocalyptic) {
		style_building_footprints = &building_footprints;
	}
	building_part_groups = {};
	building_group_members = {};
	std::vector<TileBounds>{}.swap(element_tiles);
	decltype(element_assignments){}.swap(element_assignments);
	decltype(element_tasks){}.swap(element_tasks);
	decltype(dispatch_order){}.swap(dispatch_order);
	decltype(dispatch_rank){}.swap(dispatch_rank);
	tile_fill_reader_state.reset();
	expiring_fills = {};
	// No element pass reads signage placement masks after this point. Drop the
	// large carriageway bitmap before 3D models and finalization, as Rust does.
	auto signage_context = editor.take_signage_context();
	if (signage_context)
		signage_context->release_placement_masks();
	editor.set_signage_context(std::move(signage_context));
	if (model_pipeline && !deferred_placements_active) {
		model_pipeline->place(wikidata_provider, editor, args.scale);
	}
	// Rust places plane models after the other 3D providers and immediately
	// before landmarks; preserve that ordering for overlap and suppression.
	if (!deferred_placements_active) {
		structures::plane::place_plane_placements(editor, plane_candidates);
		std::vector<std::size_t> stadium_indices(stadium_unit_count);
		std::iota(stadium_indices.begin(), stadium_indices.end(), 0);
		element_processing::stadiums::place_stadiums(
				editor, stadium_plan, stadium_indices);
		landmarks::place_all(editor, landmark_plan, args.scale, args.rotation,
				&landmark_neighbours_kept);
	}

	railways::advtrains::finish_network(editor);
	// Rust styles each completed region before facade panels are finalized or
	// flushed. Keep that ordering so generated panels remain visible over winter
	// snow and post-apocalyptic block substitutions.
	if (deferred_placements_active)
		world_style::apply_remaining(
				editor, args, *style_building_footprints, styled_regions);
	else
		world_style::apply(editor, args, *style_building_footprints);
	// Carrier visibility metadata is generation-only and is consumed by winter
	// styling; discard any marks from regions styled by the final non-streaming pass.
	editor.release_transparent_to_snow();
	// Routes and footways sample the world after its final terrain/style pass, while
	// the generated voxel data is still resident in the editor.
	editor.probe_resident();
	if (walk_network && walk_probe) {
		walk_network->finish(*walk_probe);
		std::cout << "  Pedestrians: " << walk_network->lane_count()
				  << " footway lanes to walk\n";
		if (walk_network->is_empty())
			walk_network.reset();
		editor.set_walk_probe({});
	}
	extras.pedestrians = walk_network.has_value();
	if (ship_plan && water_probe && generation_train_network) {
		generation_train_network->add_ships(ship_plan->finish(*water_probe));
		const auto boats = generation_train_network->ship_count();
		if (boats > 0)
			std::cout << "  Moving vehicles: " << boats
					  << " ferries and boats on mapped crossings\n";
		// Keep the network only when finished-world probing left scheduled services.
		// A ship plan may exist even when every crossing proves unnavigable.
		if (generation_train_network->is_empty()) {
			generation_train_network.reset();
			editor.train_network.reset();
		} else {
			editor.train_network = generation_train_network;
		}
		extras.trains = generation_train_network != nullptr;
	}
	if (apply_world_style)
		editor.release_sealed_surface();
	// Retain road surfaces through the flood pass: its final fill boundary must
	// use the same road and sunk-street ground levels as Rust's region editor.
	// Resolve preset facade candidates only after all neighbouring building
	// blocks exist; party-wall panels are cropped from their finished rooflines.
	// The enabled registry preflights both sources together and flushes Mapillary
	// before writing preset panels, preserving Rust's display ordering.
	building_facades::finalize(editor);
	// Without a preset registry there was no joint preflight to flush photos.
	if (!building_facades::enabled())
		mapillary::facades::finalize_displays(editor);
	if (bedrock_world && extras.cars) {
		std::optional<element_processing::fm_police::Chase> chase;
		if (extras.police) {
			std::optional<std::pair<double, double>> spawn;
			if (spawn_point)
				spawn = std::pair{static_cast<double>(spawn_point->first),
						static_cast<double>(spawn_point->second)};
			chase = element_processing::fm_police::Chase{
					element_processing::fm_police::refuges_on_map(elements), spawn};
		}
		auto payload = bedrock_addon::vehicles(
				editor.car_network.get(), editor.train_network.get(),
				[&editor](std::uint64_t way, int x, int z) {
					return editor.rail_height(way, x, z);
				},
				chase);
		if (payload)
			editor.bedrock_vehicle_payload =
					std::make_shared<const bedrock_addon::Addon>(std::move(*payload));
		else
			editor.bedrock_vehicle_payload.reset();
	} else {
		editor.bedrock_vehicle_payload.reset();
	}
	// The Bedrock add-on now owns the serialized route data; release the
	// generation-only network before backend persistence finalization.
	if (bedrock_world)
		editor.car_network.reset();
	if (flood_map) {
		fm_flood::apply(editor, *flood_map, xzbbox);
		const double km2 = static_cast<double>(flood_map->wet_columns()) /
						   (args.scale * args.scale) / 1'000'000.0;
		const auto levels = flood_map->levels();
		std::cout << "  Flooding the area " << args.flood_level << " m (" << +levels
				  << " block" << (levels == 1 ? "" : "s") << ") above its water: about "
				  << km2 << " km² under water.\n";
	} else if (editor.ground && args.flood_level > 0.0) {
		std::cout
				<< "  Flood level: no river, lake or sea here is large enough to rise from, so the world stays dry.\n";
		progress::emit_gui_progress_update(progress::MESSAGE_ONLY, "flood_dry");
	}
	// No later pass reads road elevations; release the generation-only index
	// after flood fill has consumed it.
	editor.release_road_surface_overrides();
	// Match Rust's generation-time map/branding display. The entity and chest
	// payloads remain backend-neutral records for the host to persist.
	if (place_branding) {
		auto map_spawn = spawn_point;
		if (!map_spawn && !java_world_path.empty())
			map_spawn = map_item::read_spawn_xz(java_world_path);
		if (!map_spawn && editor.generation_outline)
			if (const auto point = editor.generation_outline->first_inside())
				map_spawn = std::pair{point->x, point->z};
		if (!map_spawn)
			map_spawn = std::pair{xzbbox.min_x() + 1, xzbbox.min_z() + 1};
		if (wants_map_item)
			editor.place_map_item_frame(
					map_spawn->first, map_spawn->second, first_map_id, first_map_id + 1);
		else
			editor.place_branding_map_only(
					map_spawn->first, map_spawn->second, first_map_id);
	}
	// Mark the completed generation for the format-specific persistence layer.
	// Java/Bedrock/Luanti writers consume these lifecycle requests when wired by
	// their respective WorldEditor backends.
	progress::emit_gui_progress_update(97.0, "Finalizing world...");
	editor.request_flush();
	editor.request_save();
	if (!editor.finalize_persistence()) {
		editor.report_generation_error("backend persistence finalization failed");
		std::cerr << "Arnis generation failed while finalizing backend persistence\n";
		return false;
	}
	std::vector<std::pair<std::string, std::string>> ride_functions;
	if (java_world && !java_world_path.empty()) {
		std::string error;
		std::vector<std::pair<std::string, std::vector<std::uint8_t>>> vehicle_pack;
		if (editor.train_network) {
			auto train_looks = editor.train_network->java_looks();
			car_model_looks.insert(
					car_model_looks.end(), train_looks.begin(), train_looks.end());
		}
		if (!car_model_looks.empty() || !parked_model_looks.empty())
			for (auto &file :
					vehicle_models::java_pack(car_model_looks, parked_model_looks))
				vehicle_pack.emplace_back(std::move(file.path), std::move(file.bytes));
		if (extras.police)
			for (auto &file : element_processing::fm_police::sound_files())
				vehicle_pack.emplace_back(std::move(file.first), std::move(file.second));
		if (ride_map) {
			auto finished_rides = ride_map->finish();
			ride_functions = datapack::ride_datapack_functions(finished_rides.rides);
			for (auto &asset : finished_rides.assets)
				vehicle_pack.emplace_back(std::move(asset));
		}
		if (!mapillary::displays::write_world_resource_pack(
					editor, java_world_path, extras.pause_menu, &error, vehicle_pack))
			std::cerr << "Warning: Failed to write facade resource pack: " << error
					  << '\n';
		mapillary::facades::clear();
	}
	if (args.one_world_run) {
		const auto &run = *args.one_world_run;
		// Rust moves the Java spawn only when an extension includes an explicit
		// marker. Derive Y from the generated ground, not the prior world's level.
		if (run.extending && spawn_point &&
				editor.get_generation_format() ==
						static_cast<int>(WorldFormat::JavaAnvil) &&
				spawn_point->first >= xzbbox.min_x() &&
				spawn_point->first <= xzbbox.max_x() &&
				spawn_point->second >= xzbbox.min_z() &&
				spawn_point->second <= xzbbox.max_z()) {
			const auto ground_point =
					editor.ground_point(spawn_point->first, spawn_point->second);
			const int spawn_y = (editor.ground ? editor.ground->level(ground_point)
											   : args.ground_level) +
								3;
			if (world_utils::set_spawn_in_level_dat(run.world_dir, spawn_point->first,
						spawn_y, spawn_point->second)) {
				std::cout << "Spawn point moved to " << spawn_point->first << ", "
						  << spawn_y << ", " << spawn_point->second << ".\n";
			} else {
				std::cerr << "Warning: Failed to move the Java world spawn point\n";
			}
		}
		const auto preview_path = run.preview_path();
		std::error_code preview_error;
		const auto preview = std::filesystem::is_regular_file(preview_path, preview_error)
									 ? std::optional<std::filesystem::path>(preview_path)
									 : std::nullopt;
		const auto geographic_bounds = editor.geographic_bounds();
		try {
			const geographic::LLBBox llbbox(geographic_bounds[0], geographic_bounds[2],
					geographic_bounds[1], geographic_bounds[3]);
			const auto manifest_bbox = cartesian::XZBBox::rect_from_min_max(
					xzbbox.min_x(), xzbbox.min_z(), xzbbox.max_x(), xzbbox.max_z());
			std::string error;
			const auto affine =
					editor.ground ? editor.ground->elevation_affine() : std::nullopt;
			if (!one_world::record_area(run, llbbox, manifest_bbox,
						affine ? std::optional<one_world::ElevationAffine>(
										 one_world_elevation(*affine))
							   : std::nullopt,
						preview, ARNIS_PACKAGE_VERSION, &error)) {
				const auto message =
						"The area was written but could not be recorded: " + error;
				editor.report_generation_error(message);
				std::cerr << "Arnis generation error: " << message << '\n';
				return false;
			}
		} catch (const std::exception &error) {
			const auto message =
					std::string{"The area was written but could not be recorded: "} +
					error.what();
			editor.report_generation_error(message);
			std::cerr << "Arnis generation error: " << message << '\n';
			return false;
		}
	}
	if (args.one_world_run) {
		std::string error;
		if (!world_utils::touch_last_played(args.one_world_run->world_dir, &error))
			std::cerr << "Warning: Failed to update LastPlayed: " << error << '\n';
	}
	if (args.world_border && java_world &&
			(!args.one_world_run || !args.one_world_run->unit)) {
		const auto border_world =
				args.one_world_run ? args.one_world_run->world_dir : java_world_path;
		if (!border_world.empty())
			one_world::apply_world_border(border_world, xzbbox.min_x(), xzbbox.min_z(),
					xzbbox.max_x(), xzbbox.max_z());
	}
	if (java_world && !extending_world && !java_world_path.empty()) {
		std::string error;
		if (!world_utils::apply_java_world_settings(java_world_path,
					java_game_type(args.gamemode), args.world_time,
					args.world_type == WorldType::Void, world_editor::base_chunk_y(),
					world_editor::min_y(), args.mob_spawning, &error))
			std::cerr << "Warning: Failed to apply Java world settings: " << error
					  << '\n';
	}
	// Rust installs this pack whenever extended Java heights are selected. The
	// generated sections are otherwise outside the vanilla dimension's bounds
	// and are discarded or inaccessible when Minecraft opens the world.
	if (java_world && extended_world_height && !extending_world &&
			!java_world_path.empty()) {
		std::string error;
		if (!world_utils::install_tall_datapack(java_world_path, world_editor::min_y(),
					world_editor::world_max_y(), &error)) {
			const auto message = "failed to install tall-world datapack: " + error;
			editor.report_generation_error(message);
			std::cerr << "Arnis generation error: " << message << '\n';
			return false;
		}
	}
	if (java_world && extras.any() && !java_world_path.empty()) {
		const auto red_amber_region = decals::detect_region(anchor_lat, anchor_lon);
		const bool red_amber = red_amber_region == decals::SignRegion::Germanic ||
							   red_amber_region == decals::SignRegion::UkIreland;
		std::string area = std::string(celestial_body_display_name(args.body));
		if (is_earth(args.body)) {
			area.clear();
			if (const auto name = world_utils::level_name(java_world_path)) {
				if (const auto separator = name->find(": ");
						separator != std::string::npos) {
					area = name->substr(separator + 2);
					const auto first = area.find_first_not_of(" \t\r\n");
					if (first == std::string::npos) {
						area.clear();
					} else {
						const auto last = area.find_last_not_of(" \t\r\n");
						area = area.substr(first, last - first + 1);
					}
				}
			}
			if (area.empty()) {
				area = retrieve_data::fetch_area_name(anchor_lat, anchor_lon)
							   .value_or(settlement.value_or("this area"));
			}
		}
		std::string error;
		std::optional<datapack::SpawnDestination> extra_spawn;
		auto spawn_xz = spawn_point;
		if (!spawn_xz)
			spawn_xz = world_utils::level_spawn_xz(java_world_path);
		if (spawn_xz) {
			const auto point = editor.ground_point(spawn_xz->first, spawn_xz->second);
			const std::optional<int> spawn_ground_y =
					editor.ground ? std::optional<int>(editor.ground->level(point))
								  : std::optional<int>(args.ground_level);
			extra_spawn = datapack::SpawnDestination{
					spawn_xz->first, spawn_xz->second, spawn_ground_y};
		}
		bool disaster_wooded = false;
		std::vector<std::pair<std::string, std::uint64_t>> disaster_biomes;
		std::optional<int> disaster_highest_surface;
		std::optional<datapack::disasters::Surface> disaster_surface;
		std::optional<int> disaster_sea_y;
		if (extras.disasters) {
			disaster_wooded = std::any_of(elements.begin(), elements.end(),
					[](const ProcessedElement &element) {
						const auto &tags = element.tags();
						const auto landuse = tags.find("landuse");
						const auto natural = tags.find("natural");
						return (landuse != tags.end() && landuse->second == "forest") ||
							   (natural != tags.end() &&
									   (natural->second == "wood" ||
											   natural->second == "scrub" ||
											   natural->second == "heath"));
					});
			if (!disaster_wooded && editor.ground && editor.ground->has_land_cover()) {
				constexpr int SIDE = 64;
				const auto width = std::int64_t(xzbbox.max_x()) - xzbbox.min_x();
				const auto height = std::int64_t(xzbbox.max_z()) - xzbbox.min_z();
				int tree_samples = 0;
				for (int iz = 0; iz < SIDE; ++iz) {
					for (int ix = 0; ix < SIDE; ++ix) {
						const int x = xzbbox.min_x() +
									  static_cast<int>(width * ix / (SIDE - 1));
						const int z = xzbbox.min_z() +
									  static_cast<int>(height * iz / (SIDE - 1));
						if (editor.ground->cover_class(editor.ground_point(x, z)) ==
								land_cover::LC_TREE_COVER)
							++tree_samples;
					}
				}
				disaster_wooded = double(tree_samples) / (SIDE * SIDE) >= 0.03;
			}
			if (args.body == CelestialBody::Earth && editor.ground) {
				disaster_surface.emplace(
						xzbbox.min_x(), xzbbox.min_z(), xzbbox.max_x(), xzbbox.max_z());
				std::unordered_map<content_t, datapack::disasters::SurfaceClass> classes;
				// ARNIS-PORT: datapack/disasters.rs Surface::record_chunk. WorldEditor
				// has no serialized Java-section callback, so collect the equivalent
				// committed surface from its written-cell sets at this boundary.
				auto record_surface = [&](const WorldEditor::WrittenCellSet &cells) {
					for (const auto &[x, y, z] : cells) {
						if (!disaster_surface->is_sample(x, z))
							continue;
						const auto block = editor.get_block_absolute(x, y, z);
						if (!block)
							continue;
						const auto content = block->getContent();
						auto found = classes.find(content);
						if (found == classes.end()) {
							const auto name = editor.block_name(*block);
							found = classes.emplace(content,
												   datapack::disasters::Surface::classify(
														   name.value_or(std::string{})))
											.first;
						}
						disaster_surface->observe(x, y, z, found->second);
					}
				};
				record_surface(editor.written_cells);
				record_surface(editor.tile_merged_written_cells);
				// The Rust Java backend records every chunk it serializes, including
				// columns that were already present in an extending world. The C++
				// library has no serialization callback, so written-cell sets alone
				// would omit untouched existing columns. Fill only those missing
				// samples from the editor's final world view; generated columns keep
				// the faster exact write-set path above.
				const int surface_min_y = world_editor::min_y();
				const int surface_max_y = world_editor::world_max_y();
				for (std::size_t iz = 0; iz < disaster_surface->height(); ++iz) {
					const auto z64 = std::int64_t(disaster_surface->z_origin()) +
									 std::int64_t(iz) * disaster_surface->step() +
									 disaster_surface->step() / 2;
					if (z64 < std::numeric_limits<int>::min() ||
							z64 > std::numeric_limits<int>::max())
						continue;
					const int z = static_cast<int>(z64);
					for (std::size_t ix = 0; ix < disaster_surface->width(); ++ix) {
						const auto x64 = std::int64_t(disaster_surface->x_origin()) +
										 std::int64_t(ix) * disaster_surface->step() +
										 disaster_surface->step() / 2;
						if (x64 < std::numeric_limits<int>::min() ||
								x64 > std::numeric_limits<int>::max())
							continue;
						const int x = static_cast<int>(x64);
						if (disaster_surface->column(x, z).kind !=
								datapack::disasters::ColumnKind::Outside)
							continue;
						for (int y = surface_max_y; y >= surface_min_y; --y) {
							const auto block = editor.get_block_absolute(x, y, z);
							if (!block)
								continue;
							const auto name = editor.block_name(*block);
							const auto block_class =
									datapack::disasters::Surface::classify(
											name.value_or(std::string{}));
							if (block_class == datapack::disasters::SurfaceClass::Pass)
								continue;
							disaster_surface->observe(x, y, z, block_class);
							break;
						}
					}
				}
				disaster_highest_surface = disaster_surface->highest();
				if (const auto affine = editor.ground->elevation_affine())
					disaster_sea_y =
							static_cast<int>(std::lround(affine->y_for_metres(0.0)));

				auto chunk_of = [](int coordinate) {
					return coordinate >= 0 ? coordinate / 16 : -((-coordinate + 15) / 16);
				};
				std::map<std::string, std::uint64_t> counts;
				const int min_cx = chunk_of(xzbbox.min_x());
				const int max_cx = chunk_of(xzbbox.max_x());
				const int min_cz = chunk_of(xzbbox.min_z());
				const int max_cz = chunk_of(xzbbox.max_z());
				for (int cz = min_cz; cz <= max_cz; ++cz) {
					for (int cx = min_cx; cx <= max_cx; ++cx) {
						for (const auto &name :
								biome::chunk_biome_names(cx, cz, editor.ground,
										centre_lat, ground_origin_x, ground_origin_z))
							++counts[name];
					}
				}
				disaster_biomes.assign(counts.begin(), counts.end());
			}
		}
		const auto crossing_functions =
				java_world && extras.crossings && editor.train_network
						? std::optional(
								  element_processing::level_crossings::pack_functions(
										  crossing_schedules, *editor.train_network,
										  [&editor](std::size_t service) {
											  return editor.train_network->runs(service,
													  [&editor](std::uint64_t way, int x,
															  int z) {
														  return editor.rail_height(
																  way, x, z);
													  });
										  },
										  std::max(2.0,
												  5.5 * std::max(args.scale, 0.6) - 0.5)))
						: std::nullopt;
		const auto walk_functions =
				walk_network ? std::optional(walk_network->pack_functions())
							 : std::nullopt;
		std::optional<element_processing::fm_police::Chase> java_police_chase;
		if (extras.police) {
			std::optional<std::pair<double, double>> police_spawn;
			if (spawn_point)
				police_spawn = std::pair{static_cast<double>(spawn_point->first),
						static_cast<double>(spawn_point->second)};
			java_police_chase = element_processing::fm_police::Chase{
					element_processing::fm_police::refuges_on_map(elements),
					police_spawn};
		}
		if (!datapack::install_runtime_extras(
					java_world_path, args, area, red_amber, editor.car_network.get(),
					editor.train_network.get(),
					[&editor](std::uint64_t way, int x, int z) {
						return editor.rail_height(way, x, z);
					},
					extra_places, extra_spawn, &error, disaster_wooded, disaster_biomes,
					disaster_highest_surface,
					disaster_surface ? &*disaster_surface : nullptr, disaster_sea_y,
					walk_functions ? &*walk_functions : nullptr,
					crossing_functions && !crossing_functions->empty()
							? &*crossing_functions
							: nullptr,
					ride_functions.empty() ? nullptr : &ride_functions,
					java_police_chase ? &*java_police_chase : nullptr)) {
			const auto message = "failed to install gameplay datapack: " + error;
			editor.report_generation_error(message);
			std::cerr << "Arnis generation error: " << message << '\n';
			return false;
		}
	}
	if (editor.signage_context) {
		std::cout << editor.signage_context->summary(args.debug) << '\n';
	}
	const auto missing_network_inputs =
			args.offline ? net::offline_misses() : decltype(net::offline_misses()){};
	if (!missing_network_inputs.empty()) {
		std::string message = "offline generation is missing cached network inputs:";
		for (const auto &[name, count] : missing_network_inputs)
			message += " " + name + " (" + std::to_string(count) + ")";
		editor.report_generation_error(message);
		std::cerr << "Arnis generation error: " << message << '\n';
		return false;
	}
	progress::emit_gui_progress_update(99.5, "Finalizing world...");

	return true;
}

bool generate_world_with_options(WorldEditor &editor,
		const std::vector<ProcessedElement> &elements, Args args,
		FloodFillCache &flood_fill_cache,
		BuildingFootprintBitmap const &building_footprints,
		const GenerationOptions &options, bool elements_prepared)
{
	args.bedrock = is_bedrock(options.format);
	args.luanti = is_luanti(options.format);
	args.hytale = options.format == WorldFormat::HytaleWorld;
	if (!valid_generation_options(options, args))
		return false;
	apply_generation_options(editor, options);
	args.ground_level = options.ground_level;
	args.overture_source = options.overture_source;
	args.world_name = options.world_name;
	if (!options.output_path.empty())
		args.path = options.output_path.string();
	args.scale = options.projection_scale;
	args.map_item = options.map_item;
	args.map_preview = options.map_preview;
	args.use_3d = options.use_3d;
	args.props = options.props;
	args.props_min_scale = options.props_min_scale;
	auto facade_job = options.facades;
	const auto geo = editor.geographic_bounds();
	if (!facade_job)
		facade_job = start_mapillary_facade_job(args, geo);
	return generate_world(editor, elements, args, flood_fill_cache, building_footprints,
			elements_prepared,
			options.prepared_buildings ? &*options.prepared_buildings : nullptr,
			facade_job.get(), options.spawn_point);
}
}
