#include "fm_flood.h"

#include "block_definitions.h"
#include "land_cover/land_cover.h"
#include "world_editor/floor_state.h"
#include "../../arnis_ground.h"
#include "../../arnis_world_editor.h"

#include <algorithm>
#include <cmath>
#include <deque>
#include <iterator>
#include <limits>
#include <string>
#include <string_view>
#include <unordered_map>

namespace arnis::fm_flood
{
namespace
{
constexpr std::int16_t DRY = std::numeric_limits<std::int16_t>::min();
constexpr std::uint8_t LAND = 0, WATER = 1, OUTSIDE = 2, UNREACHED = 255;
constexpr std::size_t MAX_SAMPLES = 16'000'000;
constexpr std::int32_t MAX_RISE = 250;
constexpr std::int32_t MAX_DROP = 2;
constexpr std::int32_t SPILL_DEPTH = 3;
constexpr std::int32_t MAX_BELOW = 48;
constexpr std::int64_t MIN_SOURCE_AREA = 6'000;

int floor_div(int value, int divisor)
{
	const int quotient = value / divisor;
	const int remainder = value % divisor;
	return remainder < 0 ? quotient - 1 : quotient;
}

struct Grid
{
	int x0 = 0, z0 = 0, step = 1;
	std::size_t width = 0, height = 0;
	std::vector<std::int16_t> floor;
	std::vector<std::uint8_t> kind;

	template <typename Fn>
	void for_each_neighbour(std::size_t i, Fn &&fn) const
	{
		const auto x = i % width, z = i / width;
		if (x > 0)
			fn(i - 1);
		if (x + 1 < width)
			fn(i + 1);
		if (z > 0)
			fn(i - width);
		if (z + 1 < height)
			fn(i + width);
	}
};

Grid sample(const Ground &ground, const CoordinateBitmap &water, const XZBBox &world)
{
	const auto span_x = std::int64_t(world.max_x()) - world.min_x() + 1;
	const auto span_z = std::int64_t(world.max_z()) - world.min_z() + 1;
	const auto blocks = static_cast<std::uint64_t>(span_x * span_z);
	Grid g;
	while (g.step < 16 && blocks / std::uint64_t(g.step * g.step) > MAX_SAMPLES)
		g.step *= 2;
	g.x0 = floor_div(world.min_x(), g.step) * g.step;
	g.z0 = floor_div(world.min_z(), g.step) * g.step;
	g.width = static_cast<std::size_t>((world.max_x() - g.x0) / g.step + 1);
	g.height = static_cast<std::size_t>((world.max_z() - g.z0) / g.step + 1);
	g.floor.resize(g.width * g.height);
	g.kind.assign(g.width * g.height, OUTSIDE);
	for (std::size_t z = 0; z < g.height; ++z) {
		for (std::size_t x = 0; x < g.width; ++x) {
			const int wx = g.x0 + static_cast<int>(x) * g.step + g.step / 2;
			const int wz = g.z0 + static_cast<int>(z) * g.step + g.step / 2;
			if (!world.contains(wx, wz))
				continue;
			const auto point = XZPoint{wx - world.min_x(), wz - world.min_z()};
			const auto i = z * g.width + x;
			const bool wet = water.contains(wx, wz) ||
							 ground.cover_class(point) == land_cover::LC_WATER;
			const int y = wet ? ground.water_level(point) : ground.level(point);
			g.floor[i] = static_cast<std::int16_t>(
					std::clamp(y, int(std::numeric_limits<std::int16_t>::min() + 1),
							int(std::numeric_limits<std::int16_t>::max())));
			g.kind[i] = wet ? WATER : LAND;
		}
	}
	// Drop water standing well above nearby land (typically bridge or roof samples),
	// as the Rust disaster grid does before identifying flood sources.
	const auto radius = std::size_t(std::max(1, 3 / g.step));
	std::vector<std::int16_t> land(
			g.floor.size(), std::numeric_limits<std::int16_t>::max());
	for (std::size_t i = 0; i < g.floor.size(); ++i)
		if (g.kind[i] == LAND)
			land[i] = g.floor[i];
	std::vector<std::int16_t> row_min(
			g.floor.size(), std::numeric_limits<std::int16_t>::max());
	const auto window_min = [radius](std::size_t length, const auto &value,
									const auto &store) {
		std::deque<std::size_t> candidates;
		std::size_t next = 0;
		for (std::size_t i = 0; i < length; ++i) {
			const auto left = i > radius ? i - radius : 0;
			const auto right = std::min(length - 1, i + radius);
			while (next <= right) {
				while (!candidates.empty() && value(candidates.back()) >= value(next))
					candidates.pop_back();
				candidates.push_back(next++);
			}
			while (!candidates.empty() && candidates.front() < left)
				candidates.pop_front();
			store(i, value(candidates.front()));
		}
	};
	for (std::size_t z = 0; z < g.height; ++z) {
		const auto row = z * g.width;
		window_min(
				g.width, [&](std::size_t x) { return land[row + x]; },
				[&](std::size_t x, std::int16_t value) { row_min[row + x] = value; });
	}
	std::vector<std::int16_t> nearby_land(
			g.floor.size(), std::numeric_limits<std::int16_t>::max());
	for (std::size_t x = 0; x < g.width; ++x)
		window_min(
				g.height, [&](std::size_t z) { return row_min[z * g.width + x]; },
				[&](std::size_t z, std::int16_t value) {
					nearby_land[z * g.width + x] = value;
				});
	for (std::size_t z = 0; z < g.height; ++z)
		for (std::size_t x = 0; x < g.width; ++x) {
			const auto i = z * g.width + x;
			if (g.kind[i] != WATER)
				continue;
			const auto low = nearby_land[i];
			if (low != std::numeric_limits<std::int16_t>::max() && g.floor[i] > low + 1)
				g.kind[i] = LAND;
		}
	return g;
}

std::vector<bool> sources(const Grid &g)
{
	std::vector<bool> found(g.kind.size(), false), seen(g.kind.size(), false);
	std::vector<std::size_t> queue;
	for (std::size_t start = 0; start < g.kind.size(); ++start) {
		if (seen[start] || g.kind[start] != WATER)
			continue;
		seen[start] = true;
		queue.clear();
		queue.push_back(start);
		bool edge = false;
		for (std::size_t head = 0; head < queue.size(); ++head) {
			const auto i = queue[head];
			const auto x = i % g.width, z = i / g.width;
			edge = edge || x == 0 || z == 0 || x + 1 == g.width || z + 1 == g.height;
			g.for_each_neighbour(i, [&](std::size_t n) {
				if (!seen[n] && g.kind[n] == WATER) {
					seen[n] = true;
					queue.push_back(n);
				}
			});
		}
		const auto area = static_cast<std::int64_t>(queue.size()) * g.step * g.step;
		if (edge || area >= MIN_SOURCE_AREA)
			for (const auto i : queue)
				found[i] = true;
	}
	return found;
}

std::vector<std::int16_t> flood_tops(
		const Grid &g, const std::vector<bool> &source, std::uint8_t levels)
{
	const auto n = g.kind.size();
	std::vector<std::uint8_t> need(n, UNREACHED);
	std::vector<std::int16_t> from(n, 0), tops(n, DRY);
	std::vector<std::vector<std::size_t>> buckets(std::size_t(levels) + 1);
	for (std::size_t i = 0; i < n; ++i) {
		if (!source[i])
			continue;
		need[i] = 0;
		from[i] = g.floor[i];
		buckets[0].push_back(i);
	}
	for (int level = 0; level <= levels; ++level) {
		auto &bucket = buckets[std::size_t(level)];
		while (!bucket.empty()) {
			const auto i = bucket.back();
			bucket.pop_back();
			if (need[i] != level)
				continue;
			g.for_each_neighbour(i, [&](std::size_t j) {
				if (g.kind[j] == OUTSIDE || int(g.floor[j]) < int(from[i]) - MAX_DROP)
					return;
				const int rise = int(g.floor[j]) - int(from[i]) + 1;
				const int required = std::max(rise, level);
				if (required <= levels && required < need[j]) {
					need[j] = static_cast<std::uint8_t>(required);
					from[j] = from[i];
					buckets[std::size_t(required)].push_back(j);
				}
			});
		}
	}
	const int max_y = world_editor::world_max_y();
	for (std::size_t i = 0; i < n; ++i)
		if ((g.kind[i] == LAND || g.kind[i] == WATER) && need[i] <= levels)
			tops[i] = static_cast<std::int16_t>(std::min(max_y, int(from[i]) + levels));
	return tops;
}

void even_out(
		std::vector<std::int16_t> &tops, std::size_t w, std::size_t h, std::size_t radius)
{
	const auto stride = w + 1;
	std::vector<std::int64_t> sums((w + 1) * (h + 1), 0);
	std::vector<std::int32_t> counts((w + 1) * (h + 1), 0);
	for (std::size_t z = 0; z < h; ++z) {
		std::int64_t row_sum = 0;
		std::int32_t row_count = 0;
		for (std::size_t x = 0; x < w; ++x) {
			const auto t = tops[z * w + x];
			if (t != DRY) {
				row_sum += t;
				++row_count;
			}
			sums[(z + 1) * stride + x + 1] = sums[z * stride + x + 1] + row_sum;
			counts[(z + 1) * stride + x + 1] = counts[z * stride + x + 1] + row_count;
		}
	}
	const auto rect = [stride](const auto &v, std::size_t x0, std::size_t z0,
							  std::size_t x1, std::size_t z1) {
		return v[z1 * stride + x1] - v[z0 * stride + x1] - v[z1 * stride + x0] +
			   v[z0 * stride + x0];
	};
	auto smooth = tops;
	for (std::size_t z = 0; z < h; ++z)
		for (std::size_t x = 0; x < w; ++x) {
			const auto i = z * w + x;
			if (tops[i] == DRY)
				continue;
			const auto x0 = x > radius ? x - radius : 0;
			const auto z0 = z > radius ? z - radius : 0;
			const auto x1 = std::min(w, x + radius + 1), z1 = std::min(h, z + radius + 1);
			const auto count = rect(counts, x0, z0, x1, z1);
			if (count > 0)
				smooth[i] = static_cast<std::int16_t>(std::lround(
						static_cast<double>(rect(sums, x0, z0, x1, z1)) / count));
		}
	tops.swap(smooth);
}

void spill(std::vector<std::int16_t> &tops, const Grid &g)
{
	std::deque<std::size_t> queue;
	for (std::size_t i = 0; i < tops.size(); ++i)
		if (tops[i] != DRY)
			queue.push_back(i);
	while (!queue.empty()) {
		const auto i = queue.front();
		queue.pop_front();
		g.for_each_neighbour(i, [&](std::size_t j) {
			if (tops[j] != DRY || (g.kind[j] != LAND && g.kind[j] != WATER))
				return;
			const int floor = g.floor[j], top = tops[i];
			if (floor < top && floor >= top - SPILL_DEPTH) {
				tops[j] = tops[i];
				queue.push_back(j);
			}
		});
	}
}

std::string_view short_name(const std::string &name)
{
	const auto separator = name.find(':');
	return separator == std::string::npos ? std::string_view(name)
										  : std::string_view(name).substr(separator + 1);
}

enum class Kind
{
	Washed,
	Grass,
	TallGrass,
	TallPlant,
	Waterlogs,
	Water,
	Solid
};

struct NamedKind
{
	std::string name;
	Kind kind = Kind::Solid;
};

Kind kind_of(const std::string &full_name)
{
	const auto n = short_name(full_name);
	if (n == "water" || n == "bubble_column" || n == "kelp" || n == "kelp_plant" ||
			n == "seagrass" || n == "tall_seagrass" || n == "sea_pickle" ||
			n == "conduit" || n.ends_with("_coral") || n.ends_with("_coral_fan") ||
			n.ends_with("_coral_wall_fan"))
		return Kind::Water;
	if (n == "short_grass" || n == "grass" || n == "fern")
		return Kind::Grass;
	if (n == "tall_grass" || n == "large_fern" || n == "tallgrass" ||
			n == "double_grass" || n == "double_grass_top")
		return Kind::TallGrass;
	if (n == "sunflower" || n == "lilac" || n == "rose_bush" || n == "peony" ||
			n == "pitcher_plant" || n == "sunflower_top" || n == "lilac_top" ||
			n == "rose_bush_top" || n == "peony_top" || n == "sunflower_lower" ||
			n == "lilac_lower" || n == "rose_bush_lower" || n == "peony_lower")
		return Kind::TallPlant;
	static constexpr std::string_view washed[]{"torch", "wall_torch", "soul_torch",
			"soul_wall_torch", "redstone_torch", "redstone_wall_torch", "redstone_wire",
			"snow", "fire", "soul_fire", "cobweb", "lily_pad", "tripwire", "sugar_cane",
			"dead_bush", "bush", "firefly_bush", "sweet_berry_bush", "leaf_litter",
			"pink_petals", "wildflowers", "short_dry_grass", "tall_dry_grass", "vine",
			"wheat", "carrots", "potatoes", "beetroots", "melon_stem", "pumpkin_stem",
			"attached_melon_stem", "attached_pumpkin_stem", "torchflower_crop",
			"pitcher_crop", "brown_mushroom", "red_mushroom", "dandelion", "poppy",
			"blue_orchid", "allium", "azure_bluet", "oxeye_daisy", "cornflower",
			"lily_of_the_valley", "wither_rose", "torchflower", "open_eyeblossom",
			"closed_eyeblossom", "moss_carpet", "pale_moss_carpet", "pale_hanging_moss"};
	if (std::find(std::begin(washed), std::end(washed), n) != std::end(washed) ||
			n.ends_with("_tulip") || n.ends_with("_sapling") || n.ends_with("_carpet"))
		return Kind::Washed;
	static constexpr std::string_view waterlogged[]{"iron_bars", "chain", "iron_chain",
			"lantern", "soul_lantern", "ladder", "rail", "chest", "trapped_chest",
			"ender_chest", "scaffolding", "light", "lightning_rod", "mangrove_roots",
			"mangrove_propagule", "big_dripleaf", "big_dripleaf_stem", "small_dripleaf",
			"hanging_roots", "glow_lichen", "pointed_dripstone", "amethyst_cluster",
			"decorated_pot", "glass_pane"};
	if (std::find(std::begin(waterlogged), std::end(waterlogged), n) !=
					std::end(waterlogged) ||
			n.ends_with("_stairs") || n.ends_with("_slab") || n.ends_with("_fence") ||
			n.ends_with("_wall") || n.ends_with("_pane") || n.ends_with("_trapdoor") ||
			n.ends_with("_sign") || n.ends_with("_rail") || n.ends_with("_leaves") ||
			n.ends_with("_amethyst_bud"))
		return Kind::Waterlogs;
	return Kind::Solid;
}

std::optional<std::string> property(
		const BlockWithProperties &block, std::string_view key)
{
	if (block.properties) {
		const auto found = block.properties->find(std::string(key));
		if (found != block.properties->end())
			return found->second;
	}
	if (const auto defaults = block.block.properties()) {
		const auto found = defaults->find(std::string(key));
		if (found != defaults->end())
			return found->second;
	}
	return std::nullopt;
}

bool open(const world_editor::WorldEditor &editor, int x, int y, int z)
{
	const auto block = editor.get_block_absolute(x, y, z);
	return !block || block->id() == block_definitions::AIR.id() ||
		   block->id() == CONTENT_IGNORE;
}
} // namespace

std::shared_ptr<const FloodMap> FloodMap::build(const Ground &ground,
		const CoordinateBitmap &water, const XZBBox &world, double metres)
{
	if (std::isnan(metres) || metres <= 0.0)
		return {};
	const double bpm = ground.blocks_per_meter();
	if (!std::isfinite(bpm) || bpm <= 0.0)
		return {};
	const double scaled_levels = std::round(metres * bpm);
	const auto levels = static_cast<std::uint8_t>(
			std::clamp(scaled_levels, 1.0, static_cast<double>(MAX_RISE)));
	const Grid grid = sample(ground, water, world);
	const auto source = sources(grid);
	if (std::none_of(source.begin(), source.end(), [](bool b) { return b; }))
		return {};
	auto tops = flood_tops(grid, source, levels);
	if (std::none_of(tops.begin(), tops.end(), [](auto y) { return y != DRY; }))
		return {};
	even_out(tops, grid.width, grid.height,
			static_cast<std::size_t>(std::max(1, 10 / grid.step)));
	spill(tops, grid);
	auto map = std::make_shared<FloodMap>();
	map->x0_ = grid.x0;
	map->z0_ = grid.z0;
	map->step_ = grid.step;
	map->width_ = grid.width;
	map->height_ = grid.height;
	map->levels_ = levels;
	map->tops_ = std::move(tops);
	return map;
}

std::optional<int> FloodMap::top_at(int x, int z) const
{
	const int gx = floor_div(x - x0_, step_), gz = floor_div(z - z0_, step_);
	if (gx < 0 || gz < 0 || std::size_t(gx) >= width_ || std::size_t(gz) >= height_)
		return std::nullopt;
	const auto y = tops_[std::size_t(gz) * width_ + std::size_t(gx)];
	return y == DRY ? std::nullopt : std::optional<int>(y);
}

std::uint64_t FloodMap::wet_columns() const
{
	return std::uint64_t(std::count_if(
				   tops_.begin(), tops_.end(), [](auto y) { return y != DRY; })) *
		   std::uint64_t(step_) * step_;
}

void apply(world_editor::WorldEditor &editor, const FloodMap &flood, const XZBBox &world)
{
	if (!editor.ground)
		return;
	const int bottom = world_editor::min_y();
	// Like the Rust region editor, resolve a block's water behavior once per
	// flood pass. Large wet areas contain many repeated block ids, and looking
	// up each name through the backend for every cell is needlessly expensive.
	std::unordered_map<content_t, NamedKind> kinds;
	for (int z = world.min_z(); z <= world.max_z(); ++z) {
		for (int x = world.min_x(); x <= world.max_x(); ++x) {
			const auto top = flood.top_at(x, z);
			if (!top || !world.contains(x, z))
				continue;
			// Rust's region flood uses WorldEditor::get_ground_level here, not
			// the raw terrain sample: road decks and sunk streets have already
			// established the surface the final block pass will write against.
			const int floor = editor.get_ground_level(x, z);
			int y = *top;
			while (y >= bottom) {
				if (open(editor, x, y, z)) {
					if (y > floor) {
						editor.set_block_absolute(block_definitions::WATER, x, y, z,
								std::nullopt, std::nullopt);
						--y;
						continue;
					}
					const int limit = std::max(bottom, floor - MAX_BELOW);
					int below = y - 1;
					while (below >= limit && open(editor, x, below, z))
						--below;
					if (below < limit)
						break;
					for (int fill = below + 1; fill <= y; ++fill)
						editor.set_block_absolute(block_definitions::WATER, x, fill, z,
								std::nullopt, std::nullopt);
					y = below;
					continue;
				}
				const auto block = editor.get_block_absolute(x, y, z);
				if (!block)
					break;
				auto with_props =
						editor.get_block_with_properties_absolute(x, y, z).value_or(
								BlockWithProperties(*block));
				const auto [kind_it, inserted] = kinds.try_emplace(block->id());
				if (inserted) {
					kind_it->second.name =
							editor.block_name(*block).value_or(std::string{});
					kind_it->second.kind = kind_of(kind_it->second.name);
				}
				const auto &name = kind_it->second.name;
				const auto kind = kind_it->second.kind;
				const bool grass = kind == Kind::Grass;
				if (kind == Kind::Grass) {
					editor.set_block_absolute(block_definitions::SEAGRASS, x, y, z,
							std::nullopt, std::nullopt);
				} else if (kind == Kind::Washed) {
					editor.set_block_absolute(block_definitions::WATER, x, y, z,
							std::nullopt, std::nullopt);
				} else if (kind == Kind::TallGrass || kind == Kind::TallPlant) {
					const auto n = short_name(name);
					const bool upper =
							property(with_props, "half").value_or("") == "upper" ||
							n.ends_with("_top") || n.ends_with("_upper");
					const bool upper_dry = !upper && y >= *top;
					if (kind == Kind::TallGrass) {
						const auto replacement =
								upper ? block_definitions::TALL_SEAGRASS_TOP
									  : (upper_dry ? block_definitions::SEAGRASS
												   : block_definitions::
																TALL_SEAGRASS_BOTTOM);
						editor.set_block_absolute(
								replacement, x, y, z, std::nullopt, std::nullopt);
					} else {
						editor.set_block_absolute(block_definitions::WATER, x, y, z,
								std::nullopt, std::nullopt);
					}
					if (upper_dry) {
						const auto above = editor.get_block_absolute(x, y + 1, z);
						if (above) {
							const auto above_name =
									editor.block_name(*above).value_or(std::string{});
							if (kind_of(above_name) == kind) {
								const auto above_props =
										editor.get_block_with_properties_absolute(
													  x, y + 1, z)
												.value_or(BlockWithProperties(*above));
								const auto above_short = short_name(above_name);
								if (property(above_props, "half").value_or("") ==
												"upper" ||
										above_short.ends_with("_top") ||
										above_short.ends_with("_upper"))
									editor.set_block_absolute(
											AIR, x, y + 1, z, std::nullopt, std::nullopt);
							}
						}
					}
				} else if (kind == Kind::Waterlogs &&
						   !(short_name(name).ends_with("_slab") &&
								   property(with_props, "type").value_or("") ==
										   "double") &&
						   property(with_props, "waterlogged").value_or("") != "true") {
					BlockProperties props = with_props.properties ? *with_props.properties
																  : BlockProperties{};
					props.insert_or_assign("waterlogged", "true");
					editor.set_block_with_properties_absolute(
							BlockWithProperties(*block, std::move(props)), x, y, z);
				} else if (y <= floor) {
					break;
				}
				if (y <= floor && kind != Kind::Washed && !grass)
					break;
				--y;
			}
		}
	}
}

} // namespace arnis::fm_flood
