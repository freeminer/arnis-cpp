#include "rotator.h"
#include "../../ecoregion.h"
#include "../../elevation/elevation.h"
#include "../../survey/roofs.h"
#include "../../rust_numeric.h"
#include "../../strict_parse.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cctype>
#include <exception>
#include <limits>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <variant>
#include <cstdint>
#include <utility>
#include <cstdlib>

namespace arnis::map_transformation::rotate
{

void Rotator::operate(
		std::vector<ProcessedElement> &elements, cartesian::XZBBox &bbox, Ground &ground)
{
	rotate_world(angle_degrees, elements, bbox, ground);
}

namespace
{

template <typename Function>
void parallel_rows(std::size_t row_count, Function &&function)
{
	if (row_count == 0)
		return;
	const auto workers = std::min<std::size_t>(
			row_count, std::max(1u, std::thread::hardware_concurrency() * 9 / 10));
	if (workers < 2) {
		for (std::size_t row = 0; row < row_count; ++row)
			function(row);
		return;
	}

	std::atomic_size_t next{0};
	std::exception_ptr failure;
	std::mutex failure_mutex;
	auto worker = [&] {
		try {
			for (;;) {
				const auto row = next.fetch_add(1, std::memory_order_relaxed);
				if (row >= row_count)
					return;
				function(row);
			}
		} catch (...) {
			std::lock_guard lock(failure_mutex);
			if (!failure)
				failure = std::current_exception();
			next.store(row_count, std::memory_order_relaxed);
		}
	};
	std::vector<std::thread> threads;
	threads.reserve(workers - 1);
	for (std::size_t i = 1; i < workers; ++i) {
		try {
			threads.emplace_back(worker);
		} catch (...) {
			break;
		}
	}
	worker();
	for (auto &thread : threads)
		thread.join();
	if (failure)
		std::rethrow_exception(failure);
}

std::pair<double, double> rotate_point(
		double x, double z, double cx, double cz, double sin_r, double cos_r)
{
	const double dx = x - cx;
	const double dz = z - cz;
	return {dx * cos_r + dz * sin_r + cx, -dx * sin_r + dz * cos_r + cz};
}

void rotate_node(ProcessedNode &node, double cx, double cz, double sin_r, double cos_r)
{
	auto [rx, rz] = rotate_point(node.x, node.z, cx, cz, sin_r, cos_r);
	node.x = rust_numeric::round_i32(rx);
	node.z = rust_numeric::round_i32(rz);
}

std::optional<double> parse_compass_bearing_degrees(std::string_view value)
{
	while (!value.empty() && std::isspace(static_cast<unsigned char>(value.front())))
		value.remove_prefix(1);
	while (!value.empty() && std::isspace(static_cast<unsigned char>(value.back())))
		value.remove_suffix(1);
	std::string lowered(value);
	std::transform(lowered.begin(), lowered.end(), lowered.begin(),
			[](unsigned char c) { return static_cast<char>(std::tolower(c)); });
	if (lowered == "n" || lowered == "north")
		return 0.0;
	if (lowered == "nne")
		return 22.5;
	if (lowered == "ne")
		return 45.0;
	if (lowered == "ene")
		return 67.5;
	if (lowered == "e" || lowered == "east")
		return 90.0;
	if (lowered == "ese")
		return 112.5;
	if (lowered == "se")
		return 135.0;
	if (lowered == "sse")
		return 157.5;
	if (lowered == "s" || lowered == "south")
		return 180.0;
	if (lowered == "ssw")
		return 202.5;
	if (lowered == "sw")
		return 225.0;
	if (lowered == "wsw")
		return 247.5;
	if (lowered == "w" || lowered == "west")
		return 270.0;
	if (lowered == "wnw")
		return 292.5;
	if (lowered == "nw")
		return 315.0;
	if (lowered == "nnw")
		return 337.5;
	const auto degrees = strict_parse::f64(lowered);
	if (!degrees || !std::isfinite(*degrees))
		return std::nullopt;
	return degrees;
}

void rotate_bearing_tags(tags_t &tags, double angle_degrees)
{
	// Bench direction is an absolute mapped bearing; most other uses of
	// direction and roof:orientation are relative or rotated by their consumer.
	const bool bench = tags.get("amenity") == "bench";
	const std::array<std::string_view, 3> keys = {"roof:direction",
			arnis::survey::roofs::DIRECTION_HINT, bench ? "direction" : ""};
	for (const auto key : keys) {
		if (key.empty())
			continue;
		auto it = tags.find(std::string(key));
		if (it == tags.end())
			continue;
		const auto bearing = compass_bearing_degrees(it->second);
		if (!bearing)
			continue;
		double turned = std::fmod(*bearing + angle_degrees, 360.0);
		if (!std::isfinite(turned))
			turned = 0.0;
		else if (turned < 0.0)
			turned += 360.0;
		const auto rounded = static_cast<std::int64_t>(std::llround(turned));
		it->second = std::to_string(rounded % 360);
	}
}

}

std::optional<double> compass_bearing_degrees(std::string_view value)
{
	return parse_compass_bearing_degrees(value);
}

std::pair<int, int> rotate_xz_point(
		int x, int z, double angle_degrees, const cartesian::XZBBox &xzbbox)
{
	if (std::abs(angle_degrees) < std::numeric_limits<double>::epsilon())
		return {x, z};
	const double rad = -angle_degrees * M_PI / 180.0;
	const double cx = (xzbbox.min_x() + xzbbox.max_x()) / 2.0;
	const double cz = (xzbbox.min_z() + xzbbox.max_z()) / 2.0;
	auto [rx, rz] = rotate_point(x, z, cx, cz, std::sin(rad), std::cos(rad));
	return {rust_numeric::round_i32(rx), rust_numeric::round_i32(rz)};
}

void rotate_world(double angle_degrees, std::vector<ProcessedElement> &elements,
		cartesian::XZBBox &xzbbox)
{
	if (std::abs(angle_degrees) < std::numeric_limits<double>::epsilon())
		return;
	const auto source_outline = xzbbox.outline();
	const int orig_min_x = xzbbox.min_x();
	const int orig_max_x = xzbbox.max_x();
	const int orig_min_z = xzbbox.min_z();
	const int orig_max_z = xzbbox.max_z();

	const double rad = -angle_degrees * M_PI / 180.0;
	const double sin_r = std::sin(rad);
	const double cos_r = std::cos(rad);
	const double cx = (xzbbox.min_x() + xzbbox.max_x()) / 2.0;
	const double cz = (xzbbox.min_z() + xzbbox.max_z()) / 2.0;

	const std::pair<double, double> corners[] = {
			{xzbbox.min_x(), xzbbox.min_z()},
			{xzbbox.min_x(), xzbbox.max_z()},
			{xzbbox.max_x(), xzbbox.min_z()},
			{xzbbox.max_x(), xzbbox.max_z()},
	};

	double min_x = std::numeric_limits<double>::infinity();
	double min_z = std::numeric_limits<double>::infinity();
	double max_x = -std::numeric_limits<double>::infinity();
	double max_z = -std::numeric_limits<double>::infinity();
	for (const auto &[x, z] : corners) {
		auto [rx, rz] = rotate_point(x, z, cx, cz, sin_r, cos_r);
		min_x = std::min(min_x, rx);
		min_z = std::min(min_z, rz);
		max_x = std::max(max_x, rx);
		max_z = std::max(max_z, rz);
	}

	for (auto &element : elements) {
		if (element.is_node()) {
			auto &node = std::get<ProcessedNode>(element);
			rotate_node(node, cx, cz, sin_r, cos_r);
			if (node.tags.contains("roof:direction") ||
					node.tags.contains(
							std::string(arnis::survey::roofs::DIRECTION_HINT)) ||
					(node.tags.get("amenity") == "bench" &&
							node.tags.contains("direction")))
				rotate_bearing_tags(node.tags.mutable_view(), angle_degrees);
		} else if (element.is_way()) {
			auto &way = std::get<ProcessedWay>(element);
			for (auto &node : way.nodes)
				rotate_node(node, cx, cz, sin_r, cos_r);
			rotate_bearing_tags(way.tags, angle_degrees);
		} else if (element.is_relation()) {
			auto &rel = std::get<ProcessedRelation>(element);
			for (auto &member : rel.members) {
				// Arc::make_mut in the Rust implementation: relation ways can be
				// shared with other relations until a transform changes their points.
				if (member.way.use_count() != 1)
					member.way = std::make_shared<ProcessedWay>(*member.way);
				for (auto &node : member.way->nodes)
					rotate_node(node, cx, cz, sin_r, cos_r);
				rotate_bearing_tags(member.way->tags, angle_degrees);
			}
			rotate_bearing_tags(rel.tags, angle_degrees);
		}
	}

	xzbbox = cartesian::XZBBox::rect_from_min_max(
			rust_numeric::saturating_i32(std::floor(min_x)),
			rust_numeric::saturating_i32(std::floor(min_z)),
			rust_numeric::saturating_i32(std::ceil(max_x)),
			rust_numeric::saturating_i32(std::ceil(max_z)));
	// An unoutlined rectangle must become an outline too. Otherwise features that
	// extend beyond the source area remain in the corners of the enlarged rotated AABB.
	XZBBoxShape::Polygons polygons =
			source_outline ? source_outline->polygons()
						   : XZBBoxShape::Polygons{{XZBBoxShape::Ring{
									 {double(orig_min_x), double(orig_min_z)},
									 {double(orig_max_x) + 1.0, double(orig_min_z)},
									 {double(orig_max_x) + 1.0, double(orig_max_z) + 1.0},
									 {double(orig_min_x), double(orig_max_z) + 1.0},
									 {double(orig_min_x), double(orig_min_z)}}}};
	for (auto &polygon : polygons)
		for (auto &ring : polygon)
			for (auto &[x, z] : ring) {
				// Match Rust's block-centre rotation so the outline raster follows the
				// same rounded columns as transformed OSM nodes and ground grids.
				auto [rx, rz] = rotate_point(x - 0.5, z - 0.5, cx, cz, sin_r, cos_r);
				x = rx + 0.5;
				z = rz + 0.5;
			}
	std::string error;
	auto rotated =
			XZBBoxShape::create(xzbbox.bounding_rect(), std::move(polygons), &error);
	if (!rotated)
		throw std::runtime_error("could not rotate generation outline: " + error);
	xzbbox =
			xzbbox.with_outline(std::make_shared<const XZBBoxShape>(std::move(*rotated)));
}

void rotate_world_with_ground(double angle_degrees,
		std::vector<ProcessedElement> &elements, cartesian::XZBBox &bbox, Ground &ground,
		std::optional<cartesian::XZBBoxRect> onto)
{
	if (std::abs(angle_degrees) < std::numeric_limits<double>::epsilon())
		return;
	const auto original_bbox = bbox;
	const bool had_elevation = ground.elevation_enabled;
	const bool had_land_cover = ground.has_land_cover();
	const bool had_canopy = ground.has_canopy();
	const bool had_survey = ground.has_laser();
	const auto *original_ecoregions = ground.ecoregion_map();
	std::optional<ecoregion::EcoMap> materialized_ecoregions;
	// Rust Ground always owns an area-local EcoMap and rotates that map with
	// the other ground grids. Freeminer may attach the global geographic raster
	// instead; materialize the current bbox into local coordinates first so the
	// same inverse-rotation resampling applies to both host configurations.
	if (original_ecoregions && !original_ecoregions->is_local() && ground.mg) {
		const auto source_width =
				static_cast<std::int64_t>(bbox.max_x()) - bbox.min_x() + 1;
		const auto source_height =
				static_cast<std::int64_t>(bbox.max_z()) - bbox.min_z() + 1;
		if (source_width > 0 && source_height > 0 &&
				source_width <= std::numeric_limits<std::int32_t>::max() &&
				source_height <= std::numeric_limits<std::int32_t>::max()) {
			const int source_min_x = bbox.min_x();
			const int source_min_z = bbox.min_z();
			if (auto local = ecoregion::EcoMap::build(
						static_cast<std::size_t>(source_width),
						static_cast<std::size_t>(source_height),
						{source_min_x, source_min_z},
						[&ground, source_min_x, source_min_z](double x, double z) {
							const auto ll = ground.mg->pos_to_ll(
									static_cast<pos_t>(source_min_x + std::floor(x)),
									static_cast<pos_t>(source_min_z + std::floor(z)));
							return std::pair{static_cast<double>(ll.lat),
									static_cast<double>(ll.lon)};
						})) {
				materialized_ecoregions = std::move(*local);
				original_ecoregions = &*materialized_ecoregions;
			}
		}
	}
	const double rad = -angle_degrees * M_PI / 180.0;
	const double cx = (bbox.min_x() + bbox.max_x()) / 2.0;
	const double cz = (bbox.min_z() + bbox.max_z()) / 2.0;
	const Ground::RotationMask mask{cx, cz, -std::sin(rad), std::cos(rad), bbox.min_x(),
			bbox.max_x(), bbox.min_z(), bbox.max_z()};
	rotate_world(angle_degrees, elements, bbox);
	if (onto) {
		const auto rotated_outline = bbox.outline();
		auto output = cartesian::XZBBox::rect_from_min_max(
				onto->min().x, onto->min().z, onto->max().x, onto->max().z);
		if (rotated_outline) {
			std::string error;
			auto clipped = XZBBoxShape::create(
					output.bounding_rect(), rotated_outline->polygons(), &error);
			if (!clipped)
				throw std::runtime_error(
						"could not fit rotated outline to output area: " + error);
			output = output.with_outline(
					std::make_shared<const XZBBoxShape>(std::move(*clipped)));
		}
		bbox = std::move(output);
	}
	const auto new_width = static_cast<std::size_t>(bbox.max_x() - bbox.min_x() + 1);
	const auto new_height = static_cast<std::size_t>(bbox.max_z() - bbox.min_z() + 1);
	if (new_width == 0 || new_height == 0)
		return;
	const auto grid_width =
			std::min<std::size_t>(new_width, elevation::MAX_ELEVATION_GRID_DIM);
	const auto grid_height =
			std::min<std::size_t>(new_height, elevation::MAX_ELEVATION_GRID_DIM);
	if (original_ecoregions && original_ecoregions->is_local()) {
		if (auto rotated = original_ecoregions->resample(
					new_width, new_height, [&](std::int32_t x, std::int32_t z) {
						const double wx = double(bbox.min_x()) + x;
						const double wz = double(bbox.min_z()) + z;
						const auto [ox, oz] = rotate_point(
								wx, wz, cx, cz, -std::sin(rad), std::cos(rad));
						return std::pair<std::int32_t, std::int32_t>{
								rust_numeric::round_i32(ox) - original_bbox.min_x(),
								rust_numeric::round_i32(oz) - original_bbox.min_z()};
					}))
			ground.set_ecoregion_map(std::move(*rotated));
	}

	// Re-sample every optional raster through the inverse rotation.  This is
	// the same source-coordinate mapping used by Rust's rotator: generated
	// columns are expressed in the enlarged output bbox, while Ground accessors
	// continue to receive coordinates relative to the original bbox.
	// Rust stores the rotated Minecraft-Y grid as f32; the source values are
	// already rounded to block heights, so f64 adds memory without useful data.
	std::vector<std::vector<float>> heights;
	if (had_elevation)
		heights.assign(grid_height, std::vector<float>(grid_width));
	const int original_width = original_bbox.max_x() - original_bbox.min_x() + 1;
	const int original_height = original_bbox.max_z() - original_bbox.min_z() + 1;
	std::vector<std::vector<std::uint8_t>> cover, water;
	std::vector<std::uint64_t> inland_water_bits;
	std::vector<std::vector<std::size_t>> inland_water_rows;
	if (had_land_cover) {
		cover.assign(grid_height, std::vector<std::uint8_t>(grid_width));
		water.assign(grid_height, std::vector<std::uint8_t>(grid_width));
		inland_water_rows.resize(grid_height);
		if (grid_height != 0 &&
				grid_width <= std::numeric_limits<std::size_t>::max() / grid_height) {
			const auto cells = grid_width * grid_height;
			inland_water_bits.resize(cells / 64 + (cells % 64 != 0));
		}
	}
	std::vector<std::uint8_t> canopy;
	if (had_canopy)
		canopy.assign(grid_width * grid_height, canopy::CANOPY_NODATA);
	std::vector<std::array<std::uint8_t, 5>> survey;
	if (had_survey)
		survey.resize(grid_width * grid_height);
	parallel_rows(grid_height, [&](std::size_t zi) {
		for (std::size_t xi = 0; xi < grid_width; ++xi) {
			const int wx = bbox.min_x() +
						   rust_numeric::round_i32(
								   double(xi) / std::max<std::size_t>(1, grid_width - 1) *
								   (new_width - 1));
			const int wz =
					bbox.min_z() +
					rust_numeric::round_i32(double(zi) /
											std::max<std::size_t>(1, grid_height - 1) *
											(new_height - 1));
			auto [ox, oz] = rotate_point(wx, wz, cx, cz, -std::sin(rad), std::cos(rad));
			const XZPoint source{rust_numeric::round_i32(ox) - original_bbox.min_x(),
					rust_numeric::round_i32(oz) - original_bbox.min_z()};
			const bool source_inside = source.x >= 0 && source.z >= 0 &&
									   source.x < original_width &&
									   source.z < original_height;
			if (had_elevation)
				heights[zi][xi] = ground.level(source);
			if (had_land_cover) {
				cover[zi][xi] = ground.cover_class(source);
				water[zi][xi] = ground.water_distance(source);
				if (ground.inland_water_mapped(source))
					inland_water_rows[zi].push_back(xi);
			}
			const auto index = zi * grid_width + xi;
			if (had_canopy) {
				canopy[index] =
						ground.canopy_height_m(source).value_or(canopy::CANOPY_NODATA);
			}
			if (had_survey)
				survey[index] = source_inside ? ground.survey_raw(source).value_or(
														std::array<std::uint8_t, 5>{})
											  : std::array<std::uint8_t, 5>{};
		}
	});
	for (std::size_t zi = 0; zi < inland_water_rows.size(); ++zi) {
		for (const auto xi : inland_water_rows[zi]) {
			const auto index = zi * grid_width + xi;
			if (index / 64 < inland_water_bits.size())
				inland_water_bits[index / 64] |= std::uint64_t{1} << (index % 64);
		}
	}
	// Integer coordinate resampling introduces stair-steps. Smooth the rotated
	// relief without a full grid copy per pass; two rows retain the exact values
	// needed by the previous-pass four-neighbour average.
	if (had_elevation && grid_width > 2 && grid_height > 2) {
		std::vector<float> above(grid_width), here(grid_width);
		for (int pass = 0; pass < 3; ++pass) {
			std::copy(heights.front().begin(), heights.front().end(), above.begin());
			for (std::size_t z = 1; z + 1 < grid_height; ++z) {
				std::copy(heights[z].begin(), heights[z].end(), here.begin());
				for (std::size_t x = 1; x + 1 < grid_width; ++x) {
					const int wx =
							bbox.min_x() +
							rust_numeric::round_i32(
									double(x) / std::max<std::size_t>(1, grid_width - 1) *
									(new_width - 1));
					const int wz = bbox.min_z() +
								   rust_numeric::round_i32(
										   double(z) /
										   std::max<std::size_t>(1, grid_height - 1) *
										   (new_height - 1));
					auto [ox, oz] =
							rotate_point(wx, wz, cx, cz, -std::sin(rad), std::cos(rad));
					const auto source_x =
							rust_numeric::round_i32(ox) - original_bbox.min_x();
					const auto source_z =
							rust_numeric::round_i32(oz) - original_bbox.min_z();
					if (source_x < 0 || source_z < 0 || source_x >= original_width ||
							source_z >= original_height)
						continue;
					if (had_land_cover &&
							(cover[z][x] == land_cover::LC_WATER ||
									cover[z - 1][x] == land_cover::LC_WATER ||
									cover[z + 1][x] == land_cover::LC_WATER ||
									cover[z][x - 1] == land_cover::LC_WATER ||
									cover[z][x + 1] == land_cover::LC_WATER))
						continue;
					const float average =
							(above[x] + heights[z + 1][x] + here[x - 1] + here[x + 1]) /
							4.0f;
					heights[z][x] = 0.7f * here[x] + 0.3f * average;
				}
				above.swap(here);
			}
		}
	}
	if (had_elevation)
		ground.set_elevation_data(
				heights, grid_width, grid_height, new_width, new_height);
	ground.set_world_dims(new_width, new_height);
	if (had_land_cover)
		ground.set_land_cover_data(
				cover, water, inland_water_bits, grid_width, grid_height);
	if (had_canopy)
		ground.set_canopy_data(
				canopy::CanopyData(std::move(canopy), grid_width, grid_height), new_width,
				new_height);
	if (had_survey)
		ground.rotate_survey(std::move(survey), grid_width, grid_height);
	if (had_survey)
		ground.apply_measured_canopy();
	// Ground's source grids remain in their original orientation; the mask
	// inverse-transforms generated points to that source footprint.  This is
	// the important safety half of Rust's rotation flow and prevents the
	// expanded AABB corners from generating terrain outside the original map.
	ground.set_rotation_mask(mask);
}

void rotate_world(double angle_degrees, std::vector<ProcessedElement> &elements,
		cartesian::XZBBox &bbox, Ground &ground)
{
	rotate_world_with_ground(angle_degrees, elements, bbox, ground);
}

void rotate_world_onto(double angle_degrees, std::vector<ProcessedElement> &elements,
		cartesian::XZBBox &bbox, Ground &ground,
		std::optional<cartesian::XZBBoxRect> onto)
{
	rotate_world_with_ground(angle_degrees, elements, bbox, ground, std::move(onto));
}

}
