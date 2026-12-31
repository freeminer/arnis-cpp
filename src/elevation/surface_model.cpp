#include "surface_model.h"

#include "../canopy/canopy.h"
#include "../coordinate_system/geographic/llbbox.h"
#include "../land_cover/land_cover.h"
#include "elevation.h"
#include "postprocess.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <iostream>
#include <limits>
#include <tuple>

namespace arnis::elevation
{
namespace
{
using Point = std::pair<double, double>;
constexpr double BUILDING_SEEN_SHARE = 0.75;
constexpr double COUNTED_HEIGHT_M = 45.0;
constexpr double CANOPY_SEEN_SHARE = 0.5;
constexpr double TREE_COVER_SEEN_M = 4.0;
constexpr double SPREAD_M = 15.0;
constexpr double BLOCK_M = 6.0;
constexpr std::size_t MAX_BLOCKS = 2048;
constexpr double BANK_M = 0.5;
constexpr double BANK_SLOPE = 0.1;
constexpr double BANK_REACH_M = 200.0;
constexpr double RESOLVED_WATER_M = 30.0;
constexpr double REFERENCE_M[] = {150.0, 500.0};
constexpr double REFERENCE_CELL_M = 32.0;
constexpr double REFERENCE_OPEN_SHARE = 0.5;
constexpr double REFERENCE_SEEN_M = 1.0;
constexpr double REFERENCE_WEIGHT = 0.05;
constexpr double EXCESS_SLACK_M = 1.0;

struct Banks
{
	std::vector<std::vector<std::uint8_t>> resolved;
	std::vector<std::vector<double>> floor;
};

double smoothstep(double edge0, double edge1, double value)
{
	const double t = std::clamp((value - edge0) / (edge1 - edge0), 0.0, 1.0);
	return t * t * (3.0 - 2.0 * t);
}

std::pair<std::size_t, std::size_t> bilinear_axis(
		std::size_t index, std::size_t block, std::size_t count, double &fraction)
{
	if (count <= 1) {
		fraction = 0.0;
		return {0, 0};
	}
	const double f = std::clamp((static_cast<double>(index) + 0.5) / block - 0.5, 0.0,
			static_cast<double>(count - 1));
	const auto i = std::min(static_cast<std::size_t>(f), count - 2);
	fraction = f - static_cast<double>(i);
	return {i, std::min(i + 1, count - 1)};
}

Banks make_banks(const std::vector<std::vector<double>> &level,
		const std::vector<std::vector<double>> &share, double block_m)
{
	const auto bh = level.size();
	const auto bw = bh ? level.front().size() : 0;
	Banks out{
			std::vector<std::vector<std::uint8_t>>(bh, std::vector<std::uint8_t>(bw, 0)),
			std::vector<std::vector<double>>(bh,
					std::vector<double>(bw, std::numeric_limits<double>::quiet_NaN()))};
	if (bh == 0 || bw == 0)
		return out;
	auto water = [&](std::size_t j, std::size_t i) {
		return share[j][i] >= 0.5 && std::isfinite(level[j][i]);
	};
	using Cell = std::pair<std::size_t, std::size_t>;
	const auto neighbours = [&](std::size_t j, std::size_t i, auto &&visit) {
		for (std::size_t jj = j ? j - 1 : 0; jj <= std::min(j + 1, bh - 1); ++jj)
			for (std::size_t ii = i ? i - 1 : 0; ii <= std::min(i + 1, bw - 1); ++ii)
				if (jj != j || ii != i)
					visit(jj, ii);
	};
	const auto core = static_cast<std::uint16_t>(
			std::max(1.0, std::ceil(RESOLVED_WATER_M / 2.0 / block_m)));
	const auto unset = std::numeric_limits<std::uint16_t>::max();
	std::vector<std::vector<std::uint16_t>> depth(
			bh, std::vector<std::uint16_t>(bw, unset));
	std::deque<Cell> queue;
	bool found_water = false;
	for (std::size_t j = 0; j < bh; ++j)
		for (std::size_t i = 0; i < bw; ++i) {
			if (water(j, i)) {
				found_water = true;
				continue;
			}
			depth[j][i] = 0;
			bool adjacent = false;
			neighbours(j, i, [&](auto jj, auto ii) { adjacent |= water(jj, ii); });
			if (adjacent)
				queue.emplace_back(j, i);
		}
	if (!found_water)
		return out;
	while (!queue.empty()) {
		const auto [j, i] = queue.front();
		queue.pop_front();
		const auto d = static_cast<std::uint16_t>(depth[j][i] + 1);
		if (d > core)
			continue;
		neighbours(j, i, [&](auto jj, auto ii) {
			if (depth[jj][ii] == unset) {
				depth[jj][ii] = d;
				queue.emplace_back(jj, ii);
			}
		});
	}
	std::vector<std::vector<double>> source(
			bh, std::vector<double>(bw, std::numeric_limits<double>::quiet_NaN()));
	for (std::size_t j = 0; j < bh; ++j)
		for (std::size_t i = 0; i < bw; ++i)
			if (water(j, i) && depth[j][i] >= core) {
				source[j][i] = level[j][i];
				out.resolved[j][i] = 1;
				queue.emplace_back(j, i);
			}
	while (!queue.empty()) {
		const auto [j, i] = queue.front();
		queue.pop_front();
		neighbours(j, i, [&](auto jj, auto ii) {
			if (water(jj, ii) && !out.resolved[jj][ii]) {
				out.resolved[jj][ii] = 1;
				source[jj][ii] = source[j][i];
				queue.emplace_back(jj, ii);
			}
		});
	}
	const auto reach =
			static_cast<std::uint16_t>(std::max(1.0, std::ceil(BANK_REACH_M / block_m)));
	std::vector<std::vector<std::uint16_t>> steps(
			bh, std::vector<std::uint16_t>(bw, unset));
	for (std::size_t j = 0; j < bh; ++j)
		for (std::size_t i = 0; i < bw; ++i)
			if (out.resolved[j][i]) {
				steps[j][i] = 0;
				out.floor[j][i] = source[j][i] + BANK_M;
				queue.emplace_back(j, i);
			}
	while (!queue.empty()) {
		const auto [j, i] = queue.front();
		queue.pop_front();
		const auto s = static_cast<std::uint16_t>(steps[j][i] + 1);
		if (s > reach)
			continue;
		neighbours(j, i, [&](auto jj, auto ii) {
			if (steps[jj][ii] == unset) {
				steps[jj][ii] = s;
				source[jj][ii] = source[j][i];
				const double away = static_cast<double>(s - 1) * block_m;
				out.floor[jj][ii] = source[j][i] + BANK_M - BANK_SLOPE * away;
				queue.emplace_back(jj, ii);
			}
		});
	}
	return out;
}

std::pair<std::vector<std::vector<double>>, std::vector<std::vector<double>>>
excess_over_open_ground(const std::vector<std::vector<double>> &ground,
		const std::vector<std::vector<std::uint8_t>> &reference, double block_m,
		double reach_m)
{
	const auto bh = ground.size(), bw = bh ? ground.front().size() : 0;
	const auto f = static_cast<std::size_t>(
			std::max(1.0, std::round(REFERENCE_CELL_M / block_m)));
	const auto cw = (bw + f - 1) / f, ch = (bh + f - 1) / f;
	std::vector<std::vector<double>> sum(ch, std::vector<double>(cw));
	std::vector<std::vector<double>> count(ch, std::vector<double>(cw));
	std::vector<std::vector<double>> all(ch, std::vector<double>(cw));
	for (std::size_t j = 0; j < bh; ++j)
		for (std::size_t i = 0; i < bw; ++i) {
			all[j / f][i / f] += 1.0;
			if (reference[j][i]) {
				sum[j / f][i / f] += ground[j][i];
				count[j / f][i / f] += 1.0;
			}
		}
	const double sigma = reach_m / (static_cast<double>(f) * block_m);
	sum = gaussian_blur_grid(sum, sigma);
	count = gaussian_blur_grid(count, sigma);
	all = gaussian_blur_grid(all, sigma);
	const auto at = [&](const std::vector<std::vector<double>> &g, std::size_t i,
							std::size_t j) {
		double tx{}, ty{};
		const auto [i0, i1] = bilinear_axis(i, f, cw, tx);
		const auto [j0, j1] = bilinear_axis(j, f, ch, ty);
		const double top = g[j0][i0] * (1.0 - tx) + g[j0][i1] * tx;
		const double bottom = g[j1][i0] * (1.0 - tx) + g[j1][i1] * tx;
		return top * (1.0 - ty) + bottom * ty;
	};
	std::vector<std::vector<double>> weight(bh, std::vector<double>(bw));
	std::vector<std::vector<double>> excess(bh, std::vector<double>(bw));
	for (std::size_t j = 0; j < bh; ++j)
		for (std::size_t i = 0; i < bw; ++i) {
			const double n = at(count, i, j), total = at(all, i, j);
			if (n <= 1e-9 || total <= 0.0 || !std::isfinite(ground[j][i]))
				continue;
			weight[j][i] = n / total;
			excess[j][i] = std::max(0.0, ground[j][i] - at(sum, i, j) / n);
		}
	excess = gaussian_blur_grid(excess, SPREAD_M / block_m);
	return {std::move(weight), std::move(excess)};
}

std::vector<std::vector<double>> capped_by_open_ground(
		std::vector<std::vector<double>> seen,
		const std::vector<std::vector<double>> &trees,
		const std::vector<std::vector<double>> &ground,
		const std::vector<std::vector<double>> &open_share, double block_m)
{
	const auto bh = seen.size(), bw = bh ? seen.front().size() : 0;
	std::vector<std::vector<std::uint8_t>> reference(
			bh, std::vector<std::uint8_t>(bw, 0));
	bool any = false;
	for (std::size_t j = 0; j < bh; ++j)
		for (std::size_t i = 0; i < bw; ++i) {
			reference[j][i] = std::isfinite(ground[j][i]) &&
							  open_share[j][i] >= REFERENCE_OPEN_SHARE &&
							  seen[j][i] + trees[j][i] < REFERENCE_SEEN_M;
			any |= reference[j][i] != 0;
		}
	if (!any)
		return seen;
	std::vector<std::vector<double>> left(bh, std::vector<double>(bw, 1.0));
	for (const double reach : REFERENCE_M) {
		auto [weight, excess] =
				excess_over_open_ground(ground, reference, block_m, reach);
		for (std::size_t j = 0; j < bh; ++j)
			for (std::size_t i = 0; i < bw; ++i) {
				const double t =
						left[j][i] * smoothstep(REFERENCE_WEIGHT / 2.0,
											 REFERENCE_WEIGHT * 2.0, weight[j][i]);
				seen[j][i] -=
						t * std::max(0.0, seen[j][i] - excess[j][i] - EXCESS_SLACK_M);
				left[j][i] -= t;
			}
	}
	return seen;
}
}

void SurfaceBuildings::push(
		const std::vector<std::vector<std::pair<double, double>>> &input, double height_m)
{
	const auto first = static_cast<std::uint32_t>(rings.size());
	for (const auto &ring : input) {
		if (ring.size() < 3)
			continue;
		const auto start = static_cast<std::uint32_t>(points.size());
		for (const auto &[lat, lon] : ring)
			points.emplace_back(static_cast<float>(lat), static_cast<float>(lon));
		rings.emplace_back(start, static_cast<std::uint32_t>(points.size()));
	}
	const auto end = static_cast<std::uint32_t>(rings.size());
	if (end > first)
		buildings.emplace_back(first, end, static_cast<float>(height_m));
}

std::size_t take_out_surface(std::vector<std::vector<double>> &heights,
		const geographic::LLBBox &bbox, const SurfaceBuildings &buildings,
		const canopy::CanopyData *canopy_data, const land_cover::LandCoverData *cover,
		const SourcePixels &source, double m_per_cell)
{
	const auto rows = heights.size();
	const auto cols = rows ? heights.front().size() : 0;
	if (rows < 2 || cols < 2 || m_per_cell <= 0.0 || source.height() != rows)
		return 0;
	if (canopy_data && (canopy_data->width != cols || canopy_data->height != rows))
		canopy_data = nullptr;
	const std::vector<std::vector<std::uint8_t>> *lc = cover ? &cover->grid : nullptr;
	if (lc && (lc->size() != rows ||
					  std::any_of(lc->begin(), lc->end(),
							  [cols](const auto &row) { return row.size() != cols; })))
		lc = nullptr;
	if (!source.any_surface_model() || (buildings.empty() && !canopy_data && !lc))
		return 0;
	const auto block = std::max<std::size_t>(
			std::max<std::size_t>(
					1, static_cast<std::size_t>(std::llround(BLOCK_M / m_per_cell))),
			(std::max(rows, cols) + MAX_BLOCKS - 1) / MAX_BLOCKS);
	const auto bw = (cols + block - 1) / block, bh = (rows + block - 1) / block;
	const auto min_lat = bbox.min().lat(), max_lat = bbox.max().lat();
	const auto min_lon = bbox.min().lng(), max_lon = bbox.max().lng();
	if (!(max_lat > min_lat && max_lon > min_lon))
		return 0;
	std::vector<Point> points;
	points.reserve(buildings.points.size());
	for (const auto &[lat, lon] : buildings.points)
		points.emplace_back((double(lon) - min_lon) / (max_lon - min_lon) * (cols - 1),
				(max_lat - double(lat)) / (max_lat - min_lat) * (rows - 1));
	std::vector<std::vector<std::uint32_t>> crossing(bh);
	for (std::size_t k = 0; k < buildings.buildings.size(); ++k) {
		const auto [first, end, _height] = buildings.buildings[k];
		double lo = std::numeric_limits<double>::infinity();
		double hi = -std::numeric_limits<double>::infinity();
		for (std::size_t r = first; r < end; ++r)
			for (std::size_t p = buildings.rings[r].first; p < buildings.rings[r].second;
					++p) {
				lo = std::min(lo, points[p].second);
				hi = std::max(hi, points[p].second);
			}
		if (hi < 0 || lo > static_cast<double>(rows - 1))
			continue;
		const auto begin = std::min(
				static_cast<std::size_t>(std::max(0.0, std::ceil(lo))) / block, bh - 1);
		const auto finish = std::min(
				static_cast<std::size_t>(
						std::max(0.0, std::floor(std::min(hi, double(rows - 1))))) /
						block,
				bh - 1);
		for (std::size_t j = begin; j <= finish; ++j)
			crossing[j].push_back(static_cast<std::uint32_t>(k));
	}
	auto tree = [&](std::size_t x, std::size_t y) -> double {
		if (canopy_data) {
			const auto h = canopy_data->at(x, y);
			if (h != canopy::CANOPY_NODATA)
				return CANOPY_SEEN_SHARE * h;
		}
		return lc && (*lc)[y][x] == land_cover::LC_TREE_COVER ? TREE_COVER_SEEN_M : 0.0;
	};
	auto is_water = [&](std::size_t x, std::size_t y) {
		return lc && (*lc)[y][x] == land_cover::LC_WATER;
	};
	auto is_open = [&](std::size_t x, std::size_t y) {
		return !lc || ((*lc)[y][x] != land_cover::LC_WATER &&
							  (*lc)[y][x] != land_cover::LC_TREE_COVER);
	};
	std::vector<std::vector<double>> built(bh, std::vector<double>(bw));
	std::vector<std::vector<double>> trees(bh, std::vector<double>(bw));
	std::vector<std::vector<double>> ground(
			bh, std::vector<double>(bw, std::numeric_limits<double>::quiet_NaN()));
	std::vector<std::vector<double>> open_share(bh, std::vector<double>(bw));
	std::vector<std::vector<double>> water_level(
			bh, std::vector<double>(bw, std::numeric_limits<double>::quiet_NaN()));
	std::vector<std::vector<double>> water_share(bh, std::vector<double>(bw));
	std::vector<double> line(cols), xs;
	for (std::size_t j = 0; j < bh; ++j) {
		const auto y0 = j * block, y1 = std::min((j + 1) * block, rows);
		std::vector<double> bsum(bw), tsum(bw), gsum(bw), wsum(bw);
		std::vector<std::size_t> finite(bw), water_count(bw), opens(bw);
		for (std::size_t y = y0; y < y1; ++y) {
			std::fill(line.begin(), line.end(), 0.0);
			const double yc = static_cast<double>(y);
			for (const auto k : crossing[j]) {
				const auto [first, end, height] = buildings.buildings[k];
				const double seen =
						BUILDING_SEEN_SHARE * std::min(double(height), COUNTED_HEIGHT_M);
				if (!(seen > 0) || !std::isfinite(seen))
					continue;
				xs.clear();
				for (std::size_t r = first; r < end; ++r) {
					const auto [start, stop] = buildings.rings[r];
					for (std::size_t p = start; p < stop; ++p) {
						const auto &[ax, az] = points[p];
						const auto &[bx, bz] = points[p + 1 == stop ? start : p + 1];
						if ((az <= yc) != (bz <= yc))
							xs.push_back(ax + (yc - az) * (bx - ax) / (bz - az));
					}
				}
				std::sort(xs.begin(), xs.end());
				for (std::size_t p = 0; p + 1 < xs.size(); p += 2) {
					if (xs[p + 1] < 0)
						continue;
					const auto from =
							static_cast<std::size_t>(std::max(0.0, std::ceil(xs[p])));
					const auto to = static_cast<std::size_t>(
							std::min(double(cols - 1), xs[p + 1]));
					if (from <= to)
						for (std::size_t x = from; x <= to; ++x)
							line[x] = std::max(line[x], seen);
				}
			}
			for (std::size_t x = 0; x < cols; ++x) {
				const auto i = x / block;
				bsum[i] += line[x];
				if (line[x] <= 0)
					tsum[i] += tree(x, y);
				if (std::isfinite(heights[y][x])) {
					gsum[i] += heights[y][x];
					++finite[i];
					if (is_water(x, y)) {
						wsum[i] += heights[y][x];
						++water_count[i];
					}
				}
				opens[i] += is_open(x, y);
			}
		}
		const double block_rows = static_cast<double>(y1 - y0);
		for (std::size_t i = 0; i < bw; ++i) {
			const double cells =
					block_rows *
					static_cast<double>(std::min((i + 1) * block, cols) - i * block);
			built[j][i] = bsum[i] / cells;
			trees[j][i] = tsum[i] / cells;
			if (finite[i])
				ground[j][i] = gsum[i] / finite[i];
			open_share[j][i] = opens[i] / cells;
			if (water_count[i])
				water_level[j][i] = wsum[i] / water_count[i];
			water_share[j][i] = water_count[i] / cells;
		}
	}
	const double block_m = block * m_per_cell;
	auto banks = make_banks(water_level, water_share, block_m);
	built = gaussian_blur_grid(built, SPREAD_M / block_m);
	trees = gaussian_blur_grid(trees, SPREAD_M / block_m);
	auto spread =
			capped_by_open_ground(std::move(built), trees, ground, open_share, block_m);
	for (std::size_t j = 0; j < bh; ++j)
		for (std::size_t i = 0; i < bw; ++i)
			spread[j][i] += trees[j][i];
	const auto keeps_water = [&](std::size_t x, std::size_t y) {
		if (!is_water(x, y))
			return false;
		const auto j = y / block, i = x / block;
		for (std::size_t jj = j ? j - 1 : 0; jj <= std::min(j + 1, bh - 1); ++jj)
			for (std::size_t ii = i ? i - 1 : 0; ii <= std::min(i + 1, bw - 1); ++ii)
				if (banks.resolved[jj][ii])
					return true;
		return false;
	};
	std::size_t lowered = 0;
	double total = 0;
	for (std::size_t y = 0; y < rows; ++y) {
		double ty{};
		const auto [j0, j1] = bilinear_axis(y, block, bh, ty);
		for (std::size_t x = 0; x < cols; ++x) {
			const double share = source.surface_share(x, y);
			if (share <= 0.0 || !std::isfinite(heights[y][x]) || keeps_water(x, y))
				continue;
			double tx{};
			const auto [i0, i1] = bilinear_axis(x, block, bw, tx);
			const double top = spread[j0][i0] * (1.0 - tx) + spread[j0][i1] * tx;
			const double bottom = spread[j1][i0] * (1.0 - tx) + spread[j1][i1] * tx;
			double seen = (top * (1.0 - ty) + bottom * ty) * share;
			const double ftop =
					banks.floor[j0][i0] * (1.0 - tx) + banks.floor[j0][i1] * tx;
			const double fbottom =
					banks.floor[j1][i0] * (1.0 - tx) + banks.floor[j1][i1] * tx;
			const double bank = ftop * (1.0 - ty) + fbottom * ty;
			if (std::isfinite(bank))
				seen = std::min(seen, std::max(heights[y][x] - bank, 0.0));
			if (seen > 0.01) {
				heights[y][x] -= seen;
				total += seen;
				++lowered;
			}
		}
	}
	if (lowered)
		std::clog << "Surface model: took buildings and trees out of " << lowered
				  << " cells, " << total / lowered << " m on average\n";
	return lowered;
}
}
