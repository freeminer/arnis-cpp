#include "fm_bridge_supports.h"

#include "block_palette.h"
#include "colors.h"
#include "element_processing/bridge_towers.h"
#include "../../arnis_world_editor.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <deque>
#include <functional>
#include <limits>
#include <map>
#include <optional>
#include <set>
#include <tuple>
#include <unordered_set>

namespace arnis::fm_bridge_supports
{
namespace
{
constexpr int ROAD_HEADROOM = 6;
constexpr int RAIL_HEADROOM = 8;
constexpr int APPROACH_GAP = 2;
constexpr int DECK_REACH = 6;
constexpr int CONCRETE_LIFT = 5;
constexpr int TOWER_RISE = 16;
constexpr int STRUT_FLOOR = 8;
constexpr int STRUT_PITCH = 28;
constexpr int STRUT_DEPTH = 2;
constexpr int TOP_STRUT_DEPTH = 3;
constexpr double MIN_LEG = 2.0;
constexpr double MIN_LEG_THICKNESS = 3.0;
constexpr double MAX_LEG_THICKNESS = 6.0;
constexpr int MAX_LEG_SHIFT = 16;
constexpr double RASTER_SLACK = 0.6;

using Cell = std::pair<int, int>;

struct Crossing
{
	std::optional<std::pair<int, int>> deck;
	std::optional<int> edge;
	std::optional<int> grade;

	std::optional<std::pair<int, int>> clear() const
	{
		const auto road = grade ? std::optional(std::pair{*grade, *grade + ROAD_HEADROOM})
								: std::nullopt;
		if (deck && road)
			return std::pair{std::min(deck->first, road->first),
					std::max(deck->second, road->second)};
		return deck ? deck : road;
	}
	std::optional<int> carried() const
	{
		return deck ? std::optional<int>(deck->first) : edge;
	}
};

struct Skin
{
	Block solid;
	bool concrete;

	Block body() const { return concrete ? LIGHT_GRAY_CONCRETE : solid; }
	Block at(int y, int top) const
	{
		if (!concrete)
			return solid;
		if (y == top)
			return SMOOTH_STONE;
		return y % CONCRETE_LIFT == 0 ? POLISHED_ANDESITE : LIGHT_GRAY_CONCRETE;
	}
};

Skin skin_for(const tags_t &tags)
{
	const auto building_colour = tags.find("building:colour");
	const auto colour =
			building_colour != tags.end() ? building_colour : tags.find("colour");
	const bool painted =
			colour != tags.end() && color_text_to_rgb_tuple(colour->second).has_value();
	const auto building_material = tags.find("building:material");
	const auto material =
			building_material != tags.end() ? building_material : tags.find("material");
	std::string normalized = material == tags.end() ? std::string{} : material->second;
	std::transform(normalized.begin(), normalized.end(), normalized.begin(),
			[](unsigned char c) { return static_cast<char>(std::tolower(c)); });
	const bool concrete =
			!painted && (material == tags.end() || normalized == "concrete" ||
								normalized == "reinforced_concrete");
	return {bridge_towers::support_block(tags), concrete};
}

Crossing crossing_at(const world_editor::WorldEditor &editor,
		const bridges::BridgeSurfaceMap *decks, const CoordinateBitmap *road_mask, int x,
		int z)
{
	Crossing result;
	if (decks) {
		auto add_deck = [&](int low, int high, int headroom) {
			const std::pair<int, int> span{low, high + headroom};
			if (!result.deck)
				result.deck = span;
			else {
				result.deck->first = std::min(result.deck->first, span.first);
				result.deck->second = std::max(result.deck->second, span.second);
			}
		};
		if (const auto road = decks->lane_span_at(x, z))
			add_deck(road->first, road->second, ROAD_HEADROOM);
		if (const auto rail = decks->rail_deck_at(x, z))
			add_deck(*rail, *rail, RAIL_HEADROOM);
		const auto curb = decks->curb_at(x, z);
		const auto fill = decks->fill_at(x, z);
		if (curb || fill)
			result.edge = curb && fill ? std::min(*curb, *fill) : (curb ? *curb : *fill);
		const bool under_deck = result.deck && decks->over_grade_way(x, z);
		const bool through = !result.deck && !result.edge && road_mask &&
							 road_mask->contains(x, z) &&
							 !decks->nearby_deck_y(x, z, APPROACH_GAP);
		if (under_deck || through)
			result.grade = editor.get_ground_level(x, z);
	} else if (road_mask && road_mask->contains(x, z)) {
		result.grade = editor.get_ground_level(x, z);
	}
	return result;
}

std::optional<std::vector<int>> carried_levels(const std::vector<Cell> &cells,
		const std::vector<Crossing> &crossings, const bridges::BridgeSurfaceMap *decks)
{
	std::map<Cell, std::size_t> index;
	for (std::size_t i = 0; i < cells.size(); ++i)
		index.emplace(cells[i], i);
	std::vector<std::optional<int>> levels;
	levels.reserve(cells.size());
	for (const auto &crossing : crossings)
		levels.push_back(crossing.carried());
	static constexpr std::array<Cell, 4> neighbours{{{1, 0}, {-1, 0}, {0, 1}, {0, -1}}};
	for (std::size_t i = 0; i < cells.size(); ++i) {
		const auto [x, z] = cells[i];
		const bool outline =
				std::any_of(neighbours.begin(), neighbours.end(), [&](const Cell &d) {
					return !index.contains({x + d.first, z + d.second});
				});
		if (!levels[i] && outline && decks)
			if (const auto deck = decks->nearest_deck_cell(x, z, DECK_REACH))
				levels[i] = deck->second;
	}
	std::deque<std::size_t> queue;
	for (std::size_t i = 0; i < levels.size(); ++i)
		if (levels[i])
			queue.push_back(i);
	if (queue.empty())
		return std::nullopt;
	while (!queue.empty()) {
		const auto i = queue.front();
		queue.pop_front();
		const auto [x, z] = cells[i];
		for (const auto &[dx, dz] : neighbours) {
			const auto it = index.find({x + dx, z + dz});
			if (it != index.end() && !levels[it->second]) {
				levels[it->second] = levels[i];
				queue.push_back(it->second);
			}
		}
	}
	std::optional<int> lowest;
	for (const auto &level : levels)
		if (level && (!lowest || *level < *lowest))
			lowest = level;
	if (!lowest)
		return std::nullopt;
	std::vector<int> result;
	result.reserve(levels.size());
	for (const auto &level : levels)
		result.push_back(level.value_or(*lowest));
	return result;
}

struct Axes
{
	double mx, mz;
	double ax, az, bx, bz;
	std::pair<double, double> uv(double x, double z) const
	{
		const double dx = x - mx, dz = z - mz;
		return {dx * ax + dz * az, dx * bx + dz * bz};
	}
};

struct Extent
{
	double u0, u1, v0, v1;
	double road_u0, road_u1, road_v0, road_v1;
	bool runs_across() const { return road_v1 - road_v0 >= v1 - v0 - 1.0; }
};

std::optional<Axes> long_axes(const std::vector<Cell> &cells)
{
	if (cells.size() < 4)
		return std::nullopt;
	double mx = 0, mz = 0;
	for (const auto &[x, z] : cells) {
		mx += x;
		mz += z;
	}
	mx /= cells.size();
	mz /= cells.size();
	double sxx = 0, szz = 0, sxz = 0;
	for (const auto &[x, z] : cells) {
		const double dx = x - mx, dz = z - mz;
		sxx += dx * dx;
		szz += dz * dz;
		sxz += dx * dz;
	}
	const double half = (sxx + szz) / 2.0;
	const double disc = std::sqrt(std::max(0.0, half * half - (sxx * szz - sxz * sxz)));
	if (half + disc < 2.25 * (half - disc))
		return std::nullopt;
	const double angle = 0.5 * std::atan2(2.0 * sxz, sxx - szz);
	return Axes{
			mx, mz, std::cos(angle), std::sin(angle), -std::sin(angle), std::cos(angle)};
}

std::optional<Extent> extent(const Axes &axes, const std::vector<Cell> &cells,
		const std::vector<Crossing> &crossings)
{
	Extent result{std::numeric_limits<double>::infinity(),
			-std::numeric_limits<double>::infinity(),
			std::numeric_limits<double>::infinity(),
			-std::numeric_limits<double>::infinity(),
			std::numeric_limits<double>::infinity(),
			-std::numeric_limits<double>::infinity(),
			std::numeric_limits<double>::infinity(),
			-std::numeric_limits<double>::infinity()};
	for (std::size_t i = 0; i < cells.size(); ++i) {
		const auto [u, v] = axes.uv(cells[i].first, cells[i].second);
		result.u0 = std::min(result.u0, u);
		result.u1 = std::max(result.u1, u);
		result.v0 = std::min(result.v0, v);
		result.v1 = std::max(result.v1, v);
		if (crossings[i].deck) {
			result.road_u0 = std::min(result.road_u0, u);
			result.road_u1 = std::max(result.road_u1, u);
			result.road_v0 = std::min(result.road_v0, v);
			result.road_v1 = std::max(result.road_v1, v);
		}
	}
	return result.road_u0 <= result.road_u1 ? std::optional<Extent>(result)
											: std::nullopt;
}

bool crosses_narrow_axis(
		const std::vector<Cell> &cells, const std::vector<Crossing> &crossings)
{
	const auto axes = long_axes(cells);
	if (!axes)
		return false;
	const auto bounds = extent(*axes, cells, crossings);
	return bounds && bounds->runs_across();
}

std::vector<Cell> straddle_cells(const std::vector<Cell> &cells,
		const std::vector<Crossing> &crossings,
		const std::function<Crossing(int, int)> &crossing)
{
	const auto axes = long_axes(cells);
	if (!axes)
		return {};
	const auto bounds = extent(*axes, cells, crossings);
	if (!bounds || !bounds->runs_across())
		return {};
	const auto own_left = bounds->road_u0 - bounds->u0;
	const auto own_right = bounds->u1 - bounds->road_u1;
	if (own_left >= MIN_LEG && own_right >= MIN_LEG)
		return {};
	const double thick =
			std::clamp(std::max(std::max(own_left >= MIN_LEG ? own_left : 0.0,
										own_right >= MIN_LEG ? own_right : 0.0),
							   std::round((bounds->u1 - bounds->u0 + 1.0) * 0.15)),
					MIN_LEG_THICKNESS, MAX_LEG_THICKNESS);
	const auto in_box = [&](double lo, double hi) {
		const std::array<std::pair<double, double>, 4> corners{
				{{axes->mx + lo * axes->ax + bounds->v0 * axes->bx,
						 axes->mz + lo * axes->az + bounds->v0 * axes->bz},
						{axes->mx + lo * axes->ax + bounds->v1 * axes->bx,
								axes->mz + lo * axes->az + bounds->v1 * axes->bz},
						{axes->mx + hi * axes->ax + bounds->v0 * axes->bx,
								axes->mz + hi * axes->az + bounds->v0 * axes->bz},
						{axes->mx + hi * axes->ax + bounds->v1 * axes->bx,
								axes->mz + hi * axes->az + bounds->v1 * axes->bz}}};
		double x0 = corners[0].first, x1 = x0, z0 = corners[0].second, z1 = z0;
		for (const auto &[x, z] : corners) {
			x0 = std::min(x0, x);
			x1 = std::max(x1, x);
			z0 = std::min(z0, z);
			z1 = std::max(z1, z);
		}
		std::vector<Cell> result;
		for (int x = static_cast<int>(std::floor(x0)) - 1;
				x <= static_cast<int>(std::ceil(x1)) + 1; ++x)
			for (int z = static_cast<int>(std::floor(z0)) - 1;
					z <= static_cast<int>(std::ceil(z1)) + 1; ++z) {
				const auto [u, v] = axes->uv(x, z);
				if (u >= lo - RASTER_SLACK && u <= hi + RASTER_SLACK &&
						v >= bounds->v0 - RASTER_SLACK && v <= bounds->v1 + RASTER_SLACK)
					result.emplace_back(x, z);
			}
		return result;
	};
	const std::set<Cell> have(cells.begin(), cells.end());
	std::set<Cell> added;
	std::vector<Cell> result;
	for (const auto &[side, own, edge, end] :
			{std::tuple{-1.0, own_left, bounds->road_u0, bounds->u0},
					std::tuple{1.0, own_right, bounds->road_u1, bounds->u1}}) {
		if (own >= MIN_LEG)
			continue;
		bool found = false;
		for (int k = 1; k <= MAX_LEG_SHIFT; ++k) {
			const double near = edge + side * k;
			const double far = near + side * (thick - 1.0);
			const double leg_lo = std::min(near, far), leg_hi = std::max(near, far);
			const auto probe = in_box(leg_lo, leg_hi);
			if (std::any_of(probe.begin(), probe.end(), [&](const Cell &p) {
					return crossing(p.first, p.second).deck.has_value();
				}))
				continue;
			const double bridge_lo = side < 0 ? far : end;
			const double bridge_hi = side < 0 ? end : far;
			for (const auto &cell : in_box(bridge_lo, bridge_hi))
				if (!have.contains(cell) && added.insert(cell).second)
					result.push_back(cell);
			found = true;
			break;
		}
		(void)found;
	}
	return result;
}

bool separate_legs(const std::vector<Cell> &cells, const std::vector<Crossing> &crossings)
{
	std::set<Cell> legs;
	for (std::size_t i = 0; i < cells.size(); ++i)
		if (!crossings[i].deck)
			legs.insert(cells[i]);
	if (legs.empty())
		return false;
	std::set<Cell> seen;
	std::deque<Cell> queue{*legs.begin()};
	seen.insert(queue.front());
	while (!queue.empty()) {
		const auto [x, z] = queue.front();
		queue.pop_front();
		for (const auto &next :
				{Cell{x + 1, z}, Cell{x - 1, z}, Cell{x, z + 1}, Cell{x, z - 1}})
			if (legs.contains(next) && seen.insert(next).second)
				queue.push_back(next);
	}
	return seen.size() < legs.size();
}

std::vector<std::pair<int, int>> strut_rows(int top, int clear_top)
{
	std::vector<std::pair<int, int>> rows{{top - TOP_STRUT_DEPTH + 1, top}};
	const int rise = top - (clear_top + STRUT_FLOOR);
	const int bays = std::max(
			1, static_cast<int>(std::lround(static_cast<float>(rise) / STRUT_PITCH)));
	for (int k = 1; k < bays; ++k) {
		const int y = top - rise * k / bays;
		rows.emplace_back(y - STRUT_DEPTH + 1, y);
	}
	std::sort(rows.begin(), rows.end());
	return rows;
}
} // namespace

void generate(world_editor::WorldEditor &editor, const tags_t &tags,
		const std::vector<std::pair<int, int>> &cells, int base_y, int height,
		bool grounded, bool mapped_height, const bridges::BridgeSurfaceMap *decks,
		const CoordinateBitmap *road_mask)
{
	if (cells.empty())
		return;
	const auto skin = skin_for(tags);
	const int guessed_top = base_y + std::max(1, height);
	std::vector<Cell> planned_cells = cells;
	std::vector<Crossing> crossings;
	crossings.reserve(cells.size());
	for (const auto &[x, z] : cells)
		crossings.push_back(crossing_at(editor, decks, road_mask, x, z));
	int clear_top = std::numeric_limits<int>::lowest();
	bool has_deck = false;
	for (const auto &crossing : crossings)
		if (crossing.deck)
			if (const auto clear = crossing.clear()) {
				has_deck = true;
				clear_top = std::max(clear_top, clear->second);
			}
	const bool tower = mapped_height && grounded && has_deck &&
					   guessed_top >= clear_top + TOWER_RISE;
	const bool straddles = tower && crosses_narrow_axis(planned_cells, crossings);
	if (straddles) {
		const auto extra = straddle_cells(planned_cells, crossings, [&](int x, int z) {
			return crossing_at(editor, decks, road_mask, x, z);
		});
		for (const auto &cell : extra) {
			planned_cells.push_back(cell);
			crossings.push_back(
					crossing_at(editor, decks, road_mask, cell.first, cell.second));
		}
	}
	const auto levels = !mapped_height ? carried_levels(planned_cells, crossings, decks)
									   : std::nullopt;
	const auto struts = straddles && separate_legs(planned_cells, crossings)
								? strut_rows(guessed_top, clear_top)
								: std::vector<std::pair<int, int>>{};
	for (std::size_t i = 0; i < planned_cells.size(); ++i) {
		const auto [x, z] = planned_cells[i];
		const int bottom =
				grounded ? std::min(editor.get_ground_level(x, z) + 1, base_y + 1)
						 : base_y + 1;
		const int top = levels ? (*levels)[i] - 1 : guessed_top;
		const auto clear = crossings[i].clear();
		std::vector<std::pair<int, int>> spans;
		if (!clear) {
			if (bottom <= top)
				spans.emplace_back(bottom, top);
		} else {
			if (bottom <= std::min(top, clear->first - 1))
				spans.emplace_back(bottom, std::min(top, clear->first - 1));
			if (top > clear->second && bottom <= top) {
				if (!grounded || !crossings[i].deck) {
					spans.emplace_back(std::max(bottom, clear->second + 1), top);
				} else {
					for (const auto &[lo, hi] : struts) {
						const int a = std::max({bottom, clear->second + 1, lo});
						const int b = std::min(top, hi);
						if (a <= b)
							spans.emplace_back(a, b);
					}
				}
			}
		}
		for (const auto &[lo, hi] : spans)
			for (int y = lo; y <= hi; ++y)
				editor.set_block_absolute(
						skin.at(y, hi), x, y, z, std::nullopt, std::nullopt);
		if (grounded && !spans.empty() && spans.front().first == bottom)
			editor.register_support_column(x, z, skin.body());
	}
}

} // namespace arnis::fm_bridge_supports
