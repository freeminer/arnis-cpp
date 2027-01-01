#include "structures.h"

#include "../assets_root.h"
#include "../block_definitions.h"
#include "../land_cover/land_cover.h"
#include "../element_processing/bridges.h"
#include "schem_decoder.h"
#include "../bresenham.h"

#include <algorithm>
#include <array>
#include <charconv>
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

std::optional<Device> mapped_device(const ProcessedElement &element)
{
	const auto &tags = element.tags();
	if (tags.contains("leisure") || tags.get("indoor") == "yes" ||
			tags.get("location") == "underground" || tags.get("location") == "roof" ||
			tags.get("location") == "rooftop" ||
			(!tags.get("bridge").empty() && tags.get("bridge") != "no") ||
			(!tags.get("level").empty() && tags.get("level") != "0") ||
			(!tags.get("layer").empty() && tags.get("layer").front() == '-'))
		return std::nullopt;
	const auto kind = tags.get("playground");
	if (kind != "swing" && kind != "slide")
		return std::nullopt;
	Device result;
	result.piece = kind == "slide" ? Device::Piece::Slide : Device::Piece::Swing;
	if (kind == "swing") {
		if (const auto capacity = tags.get("capacity"); !capacity.empty()) {
			unsigned value{};
			const auto [end, error] = std::from_chars(
					capacity.data(), capacity.data() + capacity.size(), value);
			if (error == std::errc{} && end == capacity.data() + capacity.size() &&
					value >= 2)
				result.piece = Device::Piece::DoubleSwing;
		}
	}
	if (element.is_node()) {
		result.x = element.as_node().x;
		result.z = element.as_node().z;
		return result;
	}
	if (!element.is_way())
		return std::nullopt;
	const auto &way = element.as_way();
	if (way.nodes.empty())
		return std::nullopt;
	int min_x = way.nodes.front().x, max_x = min_x;
	int min_z = way.nodes.front().z, max_z = min_z;
	for (const auto &node : way.nodes) {
		min_x = std::min(min_x, node.x);
		max_x = std::max(max_x, node.x);
		min_z = std::min(min_z, node.z);
		max_z = std::max(max_z, node.z);
	}
	const auto centre = [](int a, int b) {
		const auto sum = std::int64_t(a) + b;
		return static_cast<int>(sum / 2 - (sum < 0 && sum % 2 != 0));
	};
	result.x = centre(min_x, max_x);
	result.z = centre(min_z, max_z);
	if (way.nodes.size() < 2) {
		// Rust treats a one-node way as a closed outline. Its zero-sized
		// bounds choose turn 0, rather than leaving this mapped piece free to
		// rotate during placement.
		result.turn = 0;
		return result;
	}
	const auto &a = way.nodes.front();
	const auto &b = way.nodes.back();
	unsigned turn{};
	if (a.x == b.x && a.z == b.z) {
		turn = max_z - min_z > max_x - min_x ? 1u : 0u;
	} else if (std::abs(b.x - a.x) >= std::abs(b.z - a.z)) {
		turn = b.x >= a.x ? 0u : 2u;
	} else {
		turn = b.z >= a.z ? 1u : 3u;
	}
	const auto incline = tags.get("incline");
	if (incline == "up") {
		turn ^= 2u;
	} else if (!incline.empty()) {
		double slope{};
		const auto numeric =
				incline.ends_with('%') ? incline.substr(0, incline.size() - 1) : incline;
		const auto [end, error] =
				std::from_chars(numeric.data(), numeric.data() + numeric.size(), slope);
		if (error == std::errc{} && end == numeric.data() + numeric.size() && slope > 0.0)
			turn ^= 2u;
	}
	result.turn = turn;
	return result;
}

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

Model equipment_model(Device::Piece piece)
{
	const int seats = piece == Device::Piece::DoubleSwing ? 2 : 1;
	const bool slide = piece == Device::Piece::Slide;
	StructureSchematic schematic;
	schematic.width = slide ? 6 : 3 * seats + 1;
	schematic.length = 3;
	const auto put = [&](int x, int y, int z, const BlockWithProperties &block) {
		schematic.voxels.push_back({x, y, z, {}, block.block, block.properties});
	};
	const auto simple = [&](int x, int y, int z, Block block) {
		put(x, y, z, BlockWithProperties::simple(block));
	};
	if (!slide) {
		const int end = 3 * seats;
		for (const int x : {0, end}) {
			for (const int z : {0, 2}) {
				simple(x, 0, z, SPRUCE_FENCE);
				simple(x, 1, z, SPRUCE_FENCE);
			}
			simple(x, 2, 1, SPRUCE_PLANKS);
		}
		for (int x = 0; x <= end; ++x) {
			simple(x, 3, 1, WARPED_SLAB);
			if (x % 3 != 0) {
				simple(x, 2, 1, CHAIN_Y);
				simple(x, 1, 1, CHAIN_Y);
				simple(x, 0, 1, OAK_SLAB_TOP);
			}
		}
		for (const auto [z, facing] :
				{std::pair{0, StairFacing::South}, std::pair{2, StairFacing::North}})
			for (const int x : {0, end})
				put(x, 2, z,
						create_stair_with_properties(
								SPRUCE_STAIRS, facing, StairShape::Straight));
	} else {
		for (const int z : {0, 2}) {
			simple(2, 0, z, SPRUCE_FENCE);
			simple(2, 1, z, SPRUCE_FENCE);
			simple(2, 2, z, CYAN_CONCRETE);
			simple(2, 3, z, SPRUCE_FENCE);
			simple(1, 1, z, SPRUCE_PLANKS);
			simple(1, 2, z, SPRUCE_FENCE);
			for (int x = 3; x <= 5; ++x)
				simple(x, 5 - x, z, YELLOW_CONCRETE);
		}
		for (int x = 1; x < 5; ++x)
			simple(x, std::min(x - 1, 4 - x), 1, SPRUCE_PLANKS);
		const auto brace = top_stair(create_stair_with_properties(
				BAMBOO_STAIRS, StairFacing::East, StairShape::Straight));
		for (const int z : {0, 2})
			for (int x = 3; x <= 4; ++x)
				put(x, 4 - x, z, brace);
		for (int x = 0; x < 3; ++x) {
			put(x, x, 1,
					create_stair_with_properties(
							SPRUCE_STAIRS, StairFacing::East, StairShape::Straight));
			put(5 - x, x, 1,
					create_stair_with_properties(SMOOTH_QUARTZ_STAIRS, StairFacing::West,
							StairShape::Straight));
		}
	}
	const auto centered = schematic.centered();
	Model model;
	model.schematic = std::make_shared<const StructureSchematic>(centered);
	for (unsigned rotation = 0; rotation < model.pads.size(); ++rotation) {
		const auto base = structure_base(
				*model.schematic, 0, 0, rotation, std::numeric_limits<int>::max());
		const auto pad = bounds_of(base);
		if (pad)
			model.pads[rotation] = *pad;
	}
	return model;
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
		const Clutter *clutter, const bridges::BridgeSurfaceMap *bridge_surface,
		int max_step = MAX_STEP)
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
			const auto margin = pad.grown(MARGIN);
			if (buildings) {
				const auto beyond_wall = margin.grown(1);
				if (buildings->any_in(beyond_wall.x0, beyond_wall.z0, beyond_wall.x1,
							beyond_wall.z1))
					continue;
			}
			if (bridge_surface) {
				bool blocked = false;
				for (int z = margin.z0; z <= margin.z1 && !blocked; ++z)
					for (int x = margin.x0; x <= margin.x1; ++x)
						if (bridge_surface->keeps_clear(x, z)) {
							blocked = true;
							break;
						}
				if (blocked)
					continue;
			}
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
			if (top - low <= max_step) {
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
	if (tags.get("leisure") == "picnic_table")
		return true;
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
	const bool splash_pad = closed && tag("playground") == "splash_pad";
	const bool paved = splash_pad || (!is_playground_way(way) &&
											 (::arnis::is_sealed_surface_way(way) ||
													 tag("leisure") == "swimming_pool" ||
													 tag("amenity") == "fountain"));
	const bool line = !paved && (!closed || way.tags.contains("barrier") ||
										tag("natural") == "tree_row");
	if (way.tags.empty() || way.tags.contains("building") ||
			way.tags.contains("building:part") ||
			(way.tags.contains("playground") && !splash_pad) ||
			(way.tags.contains("highway") && !paved) ||
			tag("location") == "underground" || !(line || paved) ||
			(paved && closed && !splash_pad &&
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
	for (const auto &element : elements) {
		const auto device = mapped_device(element);
		if (!device)
			continue;
		const auto nearby = result->near_(Rect::at(device->x, device->z));
		for (const auto i : nearby)
			result->devices_[result->grounds_[i].first].push_back(*device);
	}
	for (auto &[site, devices] : result->devices_) {
		(void)site;
		std::sort(devices.begin(), devices.end(), [](const auto &a, const auto &b) {
			return std::tie(a.x, a.z, a.piece, a.turn) <
				   std::tie(b.x, b.z, b.piece, b.turn);
		});
		devices.erase(std::unique(devices.begin(), devices.end(),
							  [](const auto &a, const auto &b) {
								  return a.x == b.x && a.z == b.z && a.piece == b.piece &&
										 a.turn == b.turn;
							  }),
				devices.end());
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

const std::vector<Device> &Clutter::devices(std::uint64_t site) const
{
	static const std::vector<Device> empty;
	const auto found = devices_.find(site);
	return found == devices_.end() ? empty : found->second;
}

void scatter_playgrounds(WorldEditor &editor,
		const std::vector<std::pair<int, int>> &cells, const CoordinateBitmap *roads,
		const CoordinateBitmap *buildings,
		const bridges::BridgeSurfaceMap *bridge_surface, std::uint64_t site,
		Block surface)
{
	if (!editor.place_prop(Prop::Playground))
		return;
	const Clutter *clutter = editor.playground_clutter.get();
	static const std::vector<Device> no_devices;
	const auto &devices = clutter ? clutter->devices(site) : no_devices;
	const auto root = editor.get_schematic_asset_root().empty()
							  ? assets::path("structures")
							  : editor.get_schematic_asset_root();
	const auto models = load_models(root);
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
	std::vector<Pick> picks = plan(
			editor, *placement_cells, *models, roads, buildings, clutter, bridge_surface);
	const std::vector<Block> no_replacements;
	for (const auto &pick : picks) {
		for (int z = pick.pad.z0; z <= pick.pad.z1; ++z)
			for (int x = pick.pad.x0; x <= pick.pad.x1; ++x) {
				const int terrain = editor.terrain_level(x, z).value_or(
						editor.get_ground_level(x, z));
				for (int y = terrain; y <= pick.top; ++y)
					editor.set_block_absolute(
							surface, x, y, z, std::nullopt, no_replacements);
			}
		place_structure(editor, *(*models)[pick.model].schematic, pick.x, pick.top + 1,
				pick.z, pick.rotation);
	}
	const OpenRoom room(*placement_cells, editor, roads, buildings, clutter);
	if (!room.valid())
		return;
	// Surveyed equipment has priority over invented compact pieces, but stays
	// behind the established full-sized playset placement.
	std::array<std::optional<Model>, 3> equipment;
	const auto get_equipment = [&](Device::Piece piece) -> const Model & {
		const auto index = static_cast<std::size_t>(piece);
		if (!equipment[index])
			equipment[index] = equipment_model(piece);
		return *equipment[index];
	};
	if (editor.scale() >= 0.75) {
		for (const auto &device : devices) {
			if (picks.size() >= MAX_MODELS)
				break;
			const auto &model = get_equipment(device.piece);
			for (unsigned rotation = 0; rotation < model.pads.size(); ++rotation) {
				if (device.turn && *device.turn != rotation)
					continue;
				const auto &around = model.pads[rotation];
				const auto pad = centred(around, device.x, device.z);
				const auto margin = pad.grown(MARGIN);
				bool bridge_blocked = false;
				if (bridge_surface)
					for (int z = margin.z0; z <= margin.z1 && !bridge_blocked; ++z)
						for (int x = margin.x0; x <= margin.x1; ++x)
							if (bridge_surface->keeps_clear(x, z)) {
								bridge_blocked = true;
								break;
							}
				if (!room.is_open(margin) || bridge_blocked)
					continue;
				if (buildings) {
					const auto beyond_wall = margin.grown(1);
					if (buildings->any_in(beyond_wall.x0, beyond_wall.z0, beyond_wall.x1,
								beyond_wall.z1))
						continue;
				}
				const auto step = [&](int x, int z) {
					return editor.terrain_level(x, z).value_or(
							editor.get_ground_level(x, z));
				};
				int low = std::numeric_limits<int>::max();
				int top = std::numeric_limits<int>::min();
				for (int z = pad.z0; z <= pad.z1; ++z)
					for (int x = pad.x0; x <= pad.x1; ++x) {
						const int y = step(x, z);
						low = std::min(low, y);
						top = std::max(top, y);
					}
				if (top - low > 1 ||
						std::any_of(picks.begin(), picks.end(), [&](const Pick &pick) {
							return margin.overlaps(pick.pad);
						}))
					continue;
				for (int z = pad.z0; z <= pad.z1; ++z)
					for (int x = pad.x0; x <= pad.x1; ++x)
						for (int y = step(x, z); y <= top; ++y)
							editor.set_block_absolute(
									surface, x, y, z, std::nullopt, no_replacements);
				place_structure(editor, *model.schematic, pad.x0 - around.x0, top + 1,
						pad.z0 - around.z0, rotation);
				picks.push_back({std::numeric_limits<std::size_t>::max(),
						pad.x0 - around.x0, pad.z0 - around.z0, rotation, pad, top});
				break;
			}
		}
	}

	// The mapped items are authoritative: if one belongs to this play area,
	// do not invent a replacement elsewhere when its surveyed pad cannot fit.
	const bool has_mapped_device =
			std::any_of(devices.begin(), devices.end(), [&](const Device &device) {
				return std::find(cells.begin(), cells.end(),
							   std::pair{device.x, device.z}) != cells.end();
			});
	if (editor.scale() >= 0.75 && picks.empty() && !has_mapped_device) {
		std::vector<Model> compact{equipment_model(Device::Piece::DoubleSwing),
				equipment_model(Device::Piece::Slide)};
		for (const auto &compact_pick : plan(editor, *placement_cells, compact, roads,
					 buildings, clutter, bridge_surface, 1)) {
			const auto &model = compact[compact_pick.model];
			for (int z = compact_pick.pad.z0; z <= compact_pick.pad.z1; ++z)
				for (int x = compact_pick.pad.x0; x <= compact_pick.pad.x1; ++x) {
					const int y = editor.terrain_level(x, z).value_or(
							editor.get_ground_level(x, z));
					for (int h = y; h <= compact_pick.top; ++h)
						editor.set_block_absolute(
								surface, x, h, z, std::nullopt, no_replacements);
				}
			place_structure(editor, *model.schematic, compact_pick.x,
					compact_pick.top + 1, compact_pick.z, compact_pick.rotation);
			picks.push_back(compact_pick);
		}
		if (picks.empty()) {
			const std::vector<Model> single{equipment_model(Device::Piece::Swing)};
			for (const auto &compact_pick : plan(editor, *placement_cells, single, roads,
						 buildings, clutter, bridge_surface, 1)) {
				const auto &model = single[compact_pick.model];
				for (int z = compact_pick.pad.z0; z <= compact_pick.pad.z1; ++z)
					for (int x = compact_pick.pad.x0; x <= compact_pick.pad.x1; ++x) {
						const int y = editor.terrain_level(x, z).value_or(
								editor.get_ground_level(x, z));
						for (int h = y; h <= compact_pick.top; ++h)
							editor.set_block_absolute(
									surface, x, h, z, std::nullopt, no_replacements);
					}
				place_structure(editor, *model.schematic, compact_pick.x,
						compact_pick.top + 1, compact_pick.z, compact_pick.rotation);
				picks.push_back(compact_pick);
			}
		}
	}
}
} // namespace arnis::structures::playground
