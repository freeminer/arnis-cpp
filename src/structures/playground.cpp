#include "structures.h"

#include "../assets_root.h"
#include "../block_definitions.h"
#include "../land_cover/land_cover.h"
#include "schem_decoder.h"
#include "../bresenham.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdint>
#include <iostream>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace arnis::structures::playground
{
namespace
{
using Rect = Clutter::Rect;
constexpr int MARGIN = 1;
constexpr int GAP = 4;
constexpr int MAX_STEP = 2;
constexpr int SEAM = 16;
constexpr int BIN = 64;
constexpr std::size_t CELLS_PER_MODEL = 500;
constexpr std::size_t MAX_MODELS = 4;
constexpr std::size_t TRIES = 8;

std::optional<Rect> bounds_of(const std::vector<std::pair<int, int>> &points)
{
	if (points.empty())
		return std::nullopt;
	Rect bounds = Rect::at(points.front().first, points.front().second);
	for (const auto &[x, z] : points)
		bounds = bounds.united(Rect::at(x, z));
	return bounds;
}

struct Model
{
	std::shared_ptr<const StructureSchematic> schematic;
	std::array<Rect, 4> pads;
};

std::vector<Model> load_models_uncached(const std::filesystem::path &root)
{
	std::vector<Model> models;
	for (int i = 1; i <= 3; ++i) {
		const auto file = root / ("playground" + std::to_string(i) + ".schem");
		auto schematic = try_load_structure_cached(file);
		if (!schematic) {
			std::cerr << "Arnis: cannot load playground schematic " << file << '\n';
			continue;
		}
		Model model;
		model.schematic = std::move(schematic);
		bool valid = true;
		for (unsigned rotation = 0; rotation < model.pads.size(); ++rotation) {
			const auto base = structure_base(
					*model.schematic, 0, 0, rotation, std::numeric_limits<int>::max());
			const auto bounds = bounds_of(base);
			if (!bounds) {
				valid = false;
				break;
			}
			model.pads[rotation] = *bounds;
		}
		if (valid)
			models.push_back(std::move(model));
	}
	return models;
}

std::shared_ptr<const std::vector<Model>> load_models(const std::filesystem::path &root)
{
	static std::mutex mutex;
	static std::unordered_map<std::string, std::shared_ptr<const std::vector<Model>>>
			cache;
	const auto key = std::filesystem::absolute(root).lexically_normal().string();
	{
		std::lock_guard<std::mutex> lock(mutex);
		if (const auto it = cache.find(key); it != cache.end())
			return it->second;
	}
	auto parsed = std::make_shared<const std::vector<Model>>(load_models_uncached(root));
	std::lock_guard<std::mutex> lock(mutex);
	const auto [it, inserted] = cache.emplace(key, parsed);
	return inserted ? std::move(parsed) : it->second;
}

class OpenRoom
{
public:
	OpenRoom(const std::vector<std::pair<int, int>> &cells, const WorldEditor &editor,
			const CoordinateBitmap *roads, const CoordinateBitmap *buildings,
			const Clutter *clutter)
	{
		const auto bounds = bounds_of(cells);
		if (!bounds)
			return;
		bounds_ = *bounds;
		const auto width64 = std::int64_t(bounds_.x1) - bounds_.x0 + 2;
		const auto height64 = std::int64_t(bounds_.z1) - bounds_.z0 + 2;
		if (width64 <= 1 || height64 <= 1 ||
				static_cast<std::uint64_t>(width64) >
						std::numeric_limits<std::uint64_t>::max() /
								static_cast<std::uint64_t>(height64) ||
				static_cast<std::uint64_t>(width64) *
								static_cast<std::uint64_t>(height64) >
						std::numeric_limits<std::size_t>::max() / sizeof(std::uint32_t))
			return;
		width_ = static_cast<std::size_t>(width64);
		const auto height = static_cast<std::size_t>(height64);
		prefix_.assign(width_ * height, 0);
		for (const auto &[x, z] : cells) {
			if ((roads && roads->contains(x, z)) ||
					(buildings && buildings->contains(x, z)) || editor.water_at(x, z) ||
					(clutter && clutter->contains(x, z)))
				continue;
			const auto px = static_cast<std::size_t>(std::int64_t(x) - bounds_.x0 + 1);
			const auto pz = static_cast<std::size_t>(std::int64_t(z) - bounds_.z0 + 1);
			prefix_[pz * width_ + px] = 1;
		}
		for (std::size_t z = 1; z < height; ++z)
			for (std::size_t x = 1; x < width_; ++x) {
				const auto i = z * width_ + x;
				prefix_[i] +=
						prefix_[i - 1] + prefix_[i - width_] - prefix_[i - width_ - 1];
			}
		valid_ = true;
	}

	const Rect &bounds() const { return bounds_; }
	bool valid() const { return valid_; }

	bool is_open(const Rect &rect) const
	{
		if (!valid_ || !bounds_.holds(rect))
			return false;
		const auto at = [&](int x, int z) {
			const auto px = static_cast<std::size_t>(std::int64_t(x) - bounds_.x0);
			const auto pz = static_cast<std::size_t>(std::int64_t(z) - bounds_.z0);
			return prefix_[pz * width_ + px];
		};
		const auto sum = at(rect.x1 + 1, rect.z1 + 1) + at(rect.x0, rect.z0) -
						 at(rect.x0, rect.z1 + 1) - at(rect.x1 + 1, rect.z0);
		return sum == rect.area();
	}

private:
	Rect bounds_{};
	std::size_t width_ = 0;
	std::vector<std::uint32_t> prefix_;
	bool valid_ = false;
};

Rect centred(const Rect &around, int x, int z)
{
	const auto euclidean_half = [](std::int64_t value) {
		const auto quotient = value / 2;
		return quotient - (value < 0 && value % 2 != 0);
	};
	const auto mid_x = euclidean_half(std::int64_t(around.x0) + around.x1);
	const auto mid_z = euclidean_half(std::int64_t(around.z0) + around.z1);
	return around.moved(static_cast<int>(x - mid_x), static_cast<int>(z - mid_z));
}

struct Pick
{
	std::size_t model;
	int x, z;
	unsigned rotation;
	Rect pad;
	int top;
};

std::vector<Pick> plan(const WorldEditor &editor,
		const std::vector<std::pair<int, int>> &cells, const std::vector<Model> &models,
		const CoordinateBitmap *roads, const CoordinateBitmap *buildings,
		const Clutter *clutter)
{
	if (cells.empty() || models.empty())
		return {};
	std::size_t smallest = std::numeric_limits<std::size_t>::max();
	for (const auto &model : models)
		for (const auto &pad : model.pads)
			smallest = std::min(smallest, pad.grown(MARGIN).area());
	if (cells.size() < smallest)
		return {};

	const OpenRoom room(cells, editor, roads, buildings, clutter);
	if (!room.valid())
		return {};
	std::vector<std::array<std::vector<std::size_t>, 4>> fits(models.size());
	const auto target =
			std::clamp<std::size_t>(cells.size() / CELLS_PER_MODEL, 1, MAX_MODELS);
	std::vector<Pick> picks;
	for (std::size_t t = 0; t < target * TRIES && picks.size() < target; ++t) {
		const auto h = land_cover::coord_hash(room.bounds().x0 + static_cast<int>(t),
				room.bounds().z0 ^ static_cast<int>(cells.size()));
		for (std::size_t i = 0; i < models.size() * 4; ++i) {
			const auto model_index =
					(static_cast<std::size_t>(h >> 32) + i / 4) % models.size();
			const auto rotation = static_cast<unsigned>((h >> 40) + i) & 3u;
			const auto &around = models[model_index].pads[rotation];
			auto &model_fits = fits[model_index][rotation];
			if (model_fits.empty()) {
				for (std::size_t cell = 0; cell < cells.size(); ++cell) {
					const auto &[cx, cz] = cells[cell];
					if (room.is_open(centred(around, cx, cz).grown(MARGIN)))
						model_fits.push_back(cell);
				}
				// Distinguish an uncomputed empty result from a result computed once.
				if (model_fits.empty())
					model_fits.push_back(std::numeric_limits<std::size_t>::max());
			}
			if (model_fits.front() == std::numeric_limits<std::size_t>::max())
				continue;
			const auto cell_index =
					model_fits[static_cast<std::size_t>(h % model_fits.size())];
			const auto [cx, cz] = cells[cell_index];
			const auto pad = centred(around, cx, cz);
			if (std::any_of(picks.begin(), picks.end(), [&](const Pick &pick) {
					return pick.pad.grown(GAP).overlaps(pad);
				}))
				continue;

			int low = std::numeric_limits<int>::max();
			int top = std::numeric_limits<int>::min();
			for (int z = pad.z0; z <= pad.z1; ++z)
				for (int x = pad.x0; x <= pad.x1; ++x) {
					const int y = editor.terrain_level(x, z).value_or(
							editor.get_ground_level(x, z));
					low = std::min(low, y);
					top = std::max(top, y);
				}
			if (top - low <= MAX_STEP) {
				picks.push_back({model_index, pad.x0 - around.x0, pad.z0 - around.z0,
						rotation, pad, top});
				break;
			}
		}
	}
	return picks;
}
} // namespace

Clutter::Rect Clutter::Rect::united(const Rect &other) const
{
	return {std::min(x0, other.x0), std::min(z0, other.z0), std::max(x1, other.x1),
			std::max(z1, other.z1)};
}

Clutter::Rect Clutter::Rect::moved(int dx, int dz) const
{
	return {x0 + dx, z0 + dz, x1 + dx, z1 + dz};
}

Clutter::Rect Clutter::Rect::grown(int amount) const
{
	return {x0 - amount, z0 - amount, x1 + amount, z1 + amount};
}

bool Clutter::Rect::has(int x, int z) const
{
	return x0 <= x && x <= x1 && z0 <= z && z <= z1;
}

bool Clutter::Rect::holds(const Rect &other) const
{
	return x0 <= other.x0 && other.x1 <= x1 && z0 <= other.z0 && other.z1 <= z1;
}

bool Clutter::Rect::overlaps(const Rect &other) const
{
	return x0 <= other.x1 && other.x0 <= x1 && z0 <= other.z1 && other.z0 <= z1;
}

std::size_t Clutter::Rect::area() const
{
	if (x1 < x0 || z1 < z0)
		return 0;
	return static_cast<std::size_t>(std::int64_t(x1) - x0 + 1) *
		   static_cast<std::size_t>(std::int64_t(z1) - z0 + 1);
}

namespace
{
std::uint64_t packed_coord(int x, int z)
{
	return (std::uint64_t(static_cast<std::uint32_t>(x)) << 32) |
		   static_cast<std::uint32_t>(z);
}

int floor_div(int value, int divisor)
{
	const int quotient = value / divisor;
	return quotient - (value < 0 && value % divisor != 0);
}

bool is_playground_way(const ProcessedWay &way)
{
	return way.tags.get("leisure") == "playground";
}

bool is_built_node(const tags_t &tags)
{
	if (tags.contains("playground"))
		return false;
	static const std::array<const char *, 13> keys = {"amenity", "advertising", "aeroway",
			"attraction", "barrier", "door", "emergency", "entrance", "highway",
			"historic", "man_made", "power", "tourism"};
	if (std::any_of(keys.begin(), keys.end(),
				[&](const char *key) { return tags.contains(key); }))
		return true;
	const auto natural = tags.get("natural");
	return natural == "tree" || natural == "stone" || natural == "rock";
}
} // namespace

std::vector<std::size_t> Clutter::near_(const Rect &rect) const
{
	const int bx0 = floor_div(rect.x0, BIN), bz0 = floor_div(rect.z0, BIN);
	const int bx1 = floor_div(rect.x1, BIN), bz1 = floor_div(rect.z1, BIN);
	const auto span = (std::uint64_t(std::int64_t(bx1) - bx0 + 1) *
					   std::uint64_t(std::int64_t(bz1) - bz0 + 1));
	std::vector<std::size_t> found;
	if (span > grounds_.size()) {
		for (std::size_t i = 0; i < grounds_.size(); ++i)
			found.push_back(i);
	} else {
		for (int bz = bz0; bz <= bz1; ++bz)
			for (int bx = bx0; bx <= bx1; ++bx) {
				const auto it = bins_.find(packed_coord(bx, bz));
				if (it != bins_.end())
					found.insert(found.end(), it->second.begin(), it->second.end());
			}
	}
	std::sort(found.begin(), found.end());
	found.erase(std::unique(found.begin(), found.end()), found.end());
	std::erase_if(
			found, [&](std::size_t i) { return !grounds_[i].second.overlaps(rect); });
	return found;
}

bool Clutter::contains(int x, int z) const
{
	return cells_.contains(packed_coord(x, z));
}

bool Clutter::covers(int x, int z) const
{
	const auto it = bins_.find(packed_coord(floor_div(x, BIN), floor_div(z, BIN)));
	return it != bins_.end() &&
		   std::any_of(it->second.begin(), it->second.end(),
				   [&](std::size_t i) { return grounds_[i].second.has(x, z); });
}

std::vector<std::pair<int, int>> Clutter::way_cells(const ProcessedWay &way,
		const FloodFillCache &fills,
		const std::optional<std::chrono::milliseconds> &timeout) const
{
	if (way.nodes.empty())
		return {};
	Rect bounds = Rect::at(way.nodes.front().x, way.nodes.front().z);
	for (const auto &node : way.nodes)
		bounds = bounds.united(Rect::at(node.x, node.z));
	std::vector<Rect> nearby;
	for (const auto &i : near_(bounds))
		if (grounds_[i].first != way.id)
			nearby.push_back(grounds_[i].second);
	if (nearby.empty())
		return {};
	const auto tag = [&](const char *key) { return way.tags.get(key); };
	const bool closed = way.nodes.size() >= 4 &&
						way.nodes.front().x == way.nodes.back().x &&
						way.nodes.front().z == way.nodes.back().z;
	const bool paved =
			!is_playground_way(way) &&
			(::arnis::is_sealed_surface_way(way) || tag("leisure") == "swimming_pool" ||
					tag("amenity") == "fountain");
	const bool line = !paved && (!closed || way.tags.contains("barrier") ||
										tag("natural") == "tree_row");
	if (way.tags.empty() || way.tags.contains("building") ||
			way.tags.contains("building:part") || way.tags.contains("playground") ||
			(way.tags.contains("highway") && !paved) ||
			tag("location") == "underground" || !(line || paved) ||
			(paved && closed &&
					std::any_of(nearby.begin(), nearby.end(), [&](const Rect &rect) {
						return rect.x0 == bounds.x0 && rect.z0 == bounds.z0 &&
							   rect.x1 == bounds.x1 && rect.z1 == bounds.z1;
					})))
		return {};

	std::vector<std::pair<int, int>> result;
	for (std::size_t i = 1; i < way.nodes.size(); ++i) {
		const auto &a = way.nodes[i - 1];
		const auto &b = way.nodes[i];
		const Rect segment = Rect::at(a.x, a.z).united(Rect::at(b.x, b.z));
		if (std::none_of(nearby.begin(), nearby.end(),
					[&](const Rect &rect) { return rect.overlaps(segment); }))
			continue;
		for (const auto &[x, y, z] :
				bresenham::bresenham_line(a.x, 0, a.z, b.x, 0, b.z)) {
			(void)y;
			if (std::any_of(nearby.begin(), nearby.end(),
						[&](const Rect &rect) { return rect.has(x, z); }))
				result.emplace_back(x, z);
		}
	}
	if (paved && closed &&
			std::any_of(nearby.begin(), nearby.end(),
					[&](const Rect &rect) { return rect.holds(bounds); })) {
		if (const auto fill = fills.get_or_compute(way, timeout))
			result.insert(result.end(), fill->begin(), fill->end());
	}
	return result;
}

std::shared_ptr<const Clutter> Clutter::collect(
		const std::vector<ProcessedElement> &elements, const FloodFillCache &fills,
		const std::optional<std::chrono::milliseconds> &timeout, std::optional<Rect> own)
{
	auto result = std::make_shared<Clutter>();
	result->own_ = own;
	for (const auto &element : elements) {
		if (!element.is_way() || !is_playground_way(element.as_way()) ||
				element.as_way().nodes.empty())
			continue;
		const auto &way = element.as_way();
		Rect bounds = Rect::at(way.nodes.front().x, way.nodes.front().z);
		for (const auto &node : way.nodes)
			bounds = bounds.united(Rect::at(node.x, node.z));
		result->grounds_.emplace_back(way.id, bounds);
	}
	for (std::size_t i = 0; i < result->grounds_.size(); ++i) {
		const auto &rect = result->grounds_[i].second;
		for (int bz = floor_div(rect.z0, BIN); bz <= floor_div(rect.z1, BIN); ++bz)
			for (int bx = floor_div(rect.x0, BIN); bx <= floor_div(rect.x1, BIN); ++bx)
				result->bins_[packed_coord(bx, bz)].push_back(i);
	}
	if (result->grounds_.empty())
		return result;
	for (const auto &element : elements) {
		if (element.is_node()) {
			const auto &node = element.as_node();
			if (!is_built_node(node.tags))
				continue;
			const Rect spot = Rect::at(node.x, node.z).grown(1);
			if (result->near_(spot).empty())
				continue;
			for (int z = spot.z0; z <= spot.z1; ++z)
				for (int x = spot.x0; x <= spot.x1; ++x)
					result->cells_.insert(packed_coord(x, z));
		} else if (element.is_way()) {
			for (const auto &[x, z] : result->way_cells(element.as_way(), fills, timeout))
				result->cells_.insert(packed_coord(x, z));
		}
	}
	return result;
}

void scatter_playgrounds(WorldEditor &editor,
		const std::vector<std::pair<int, int>> &cells, const CoordinateBitmap *roads,
		const CoordinateBitmap *buildings)
{
	if (!editor.place_prop(Prop::Playground))
		return;
	const auto root = editor.get_schematic_asset_root().empty()
							  ? assets::path("structures")
							  : editor.get_schematic_asset_root();
	const auto models = load_models(root);
	if (models->empty())
		return;
	const Clutter *clutter = editor.playground_clutter.get();
	std::vector<std::pair<int, int>> owned_cells;
	const auto *placement_cells = &cells;
	if (clutter && clutter->own()) {
		auto inner = clutter->own()->grown(-SEAM);
		if (std::any_of(cells.begin(), cells.end(), [&](const auto &cell) {
				return !inner.has(cell.first, cell.second);
			})) {
			for (const auto &cell : cells)
				if (inner.has(cell.first, cell.second))
					owned_cells.push_back(cell);
			placement_cells = &owned_cells;
		}
	}
	const auto picks = plan(editor, *placement_cells, *models, roads, buildings, clutter);
	const std::vector<Block> no_replacements;
	for (const auto &pick : picks) {
		for (int z = pick.pad.z0; z <= pick.pad.z1; ++z)
			for (int x = pick.pad.x0; x <= pick.pad.x1; ++x) {
				const int terrain = editor.terrain_level(x, z).value_or(
						editor.get_ground_level(x, z));
				for (int y = terrain; y <= pick.top; ++y)
					editor.set_block_absolute(
							SAND, x, y, z, std::nullopt, no_replacements);
			}
		place_structure(editor, *(*models)[pick.model].schematic, pick.x, pick.top + 1,
				pick.z, pick.rotation);
	}
}
} // namespace arnis::structures::playground
