#include "palette.h"
#include "../block_definitions.h"
#include <algorithm>
#include <array>
#include <limits>
#include <tuple>

namespace arnis::models_3d
{
namespace
{
std::uint8_t usage_for(Block block)
{
	const std::array model_only = {WHITE_WOOL, SNOW_BLOCK, BLACK_WOOL, DIRT, COARSE_DIRT,
			RED_WOOL, ORANGE_WOOL, YELLOW_WOOL, GOLD_BLOCK, GREEN_WOOL, BLUE_WOOL};
	const std::array model_wall = {DIORITE, POLISHED_DIORITE, CHISELED_STONE_BRICKS,
			CRACKED_STONE_BRICKS, COBBLESTONE, COBBLED_DEEPSLATE, NETHERITE_BLOCK,
			OAK_LOG, SPRUCE_LOG, DARK_OAK_LOG, GRANITE, POLISHED_GRANITE,
			END_STONE_BRICKS, RED_CONCRETE, BLUE_CONCRETE};
	if (std::find(model_only.begin(), model_only.end(), block) != model_only.end())
		return USE_MODEL;
	if (block == HAY_BALE || block == MOSS_BLOCK || block == WAXED_COPPER_BLOCK ||
			block == WAXED_EXPOSED_COPPER || block == WAXED_OXIDIZED_COPPER)
		return USE_MODEL | USE_ROOF;
	if (block == ORANGE_CONCRETE || block == YELLOW_CONCRETE || block == LIME_CONCRETE ||
			block == MOSSY_COBBLESTONE || block == PURPLE_CONCRETE ||
			block == MAGENTA_CONCRETE)
		return USE_MODEL | USE_PAINT;
	if (block == PINK_TERRACOTTA || block == LIME_TERRACOTTA ||
			block == GREEN_STAINED_HARDENED_CLAY)
		return USE_WALL;
	if (std::find(model_wall.begin(), model_wall.end(), block) != model_wall.end())
		return USE_MODEL | USE_WALL;
	return USE_MODEL | USE_WALL | USE_ROOF;
}
struct E
{
	RGBTuple color;
	std::array<float, 3> lab;
	Block block;
	std::uint8_t usage;
	E(RGBTuple color_, Block block_) :
			color(color_), lab(oklab_components(color_)), block(block_),
			usage(usage_for(block_))
	{
	}
	E(RGBTuple color_, Block block_, std::uint8_t usage_) :
			color(color_), lab(oklab_components(color_)), block(block_), usage(usage_)
	{
	}
};
// Kept in the same order as palette.rs.  Order is significant for stable
// ties, so independently generated tiles choose the same material.
const auto &current_palette()
{
	static const auto palette = std::to_array<E>({{{207, 213, 214}, WHITE_CONCRETE, 7},
			{{210, 178, 161}, WHITE_TERRACOTTA}, {{234, 236, 237}, WHITE_WOOL},
			{{236, 230, 223}, QUARTZ_BLOCK}, {{235, 229, 222}, QUARTZ_BRICKS},
			{{249, 254, 254}, SNOW_BLOCK}, {{220, 220, 220}, IRON_BLOCK},
			{{125, 125, 115}, LIGHT_GRAY_CONCRETE},
			{{135, 107, 98}, LIGHT_GRAY_TERRACOTTA}, {{189, 188, 189}, DIORITE},
			{{193, 193, 195}, POLISHED_DIORITE}, {{132, 135, 134}, POLISHED_ANDESITE},
			{{159, 159, 159}, SMOOTH_STONE}, {{122, 122, 122}, STONE_BRICKS},
			{{120, 119, 120}, CHISELED_STONE_BRICKS},
			{{118, 118, 118}, CRACKED_STONE_BRICKS}, {{126, 126, 126}, STONE},
			{{128, 127, 128}, COBBLESTONE}, {{136, 136, 137}, ANDESITE},
			{{55, 58, 62}, GRAY_CONCRETE}, {{58, 42, 36}, GRAY_TERRACOTTA},
			{{80, 80, 83}, DEEPSLATE}, {{71, 71, 71}, DEEPSLATE_BRICKS},
			{{72, 73, 73}, POLISHED_DEEPSLATE}, {{77, 77, 81}, COBBLED_DEEPSLATE},
			{{42, 36, 41}, BLACKSTONE}, {{53, 49, 57}, POLISHED_BLACKSTONE},
			{{48, 43, 50}, POLISHED_BLACKSTONE_BRICKS}, {{8, 10, 15}, BLACK_CONCRETE},
			{{37, 23, 16}, BLACK_TERRACOTTA}, {{21, 21, 26}, BLACK_WOOL},
			{{67, 61, 64}, NETHERITE_BLOCK}, {{96, 60, 32}, BROWN_CONCRETE},
			{{77, 51, 36}, BROWN_TERRACOTTA}, {{137, 104, 79}, MUD_BRICKS},
			{{134, 96, 67}, DIRT}, {{119, 86, 59}, COARSE_DIRT},
			{{162, 131, 79}, OAK_PLANKS}, {{109, 85, 51}, OAK_LOG},
			{{115, 85, 49}, SPRUCE_PLANKS}, {{59, 38, 17}, SPRUCE_LOG},
			{{67, 43, 20}, DARK_OAK_PLANKS}, {{60, 47, 26}, DARK_OAK_LOG},
			{{149, 103, 86}, GRANITE}, {{154, 107, 89}, POLISHED_GRANITE},
			{{216, 203, 156}, SANDSTONE}, {{224, 214, 170}, SMOOTH_SANDSTONE},
			{{218, 224, 162}, END_STONE_BRICKS}, {{166, 136, 38}, HAY_BALE},
			{{151, 98, 83}, BRICK}, {{143, 61, 47}, RED_TERRACOTTA},
			{{162, 78, 79}, PINK_TERRACOTTA, USE_WALL}, {{161, 39, 35}, RED_WOOL},
			{{142, 33, 33}, RED_CONCRETE}, {{70, 7, 9}, RED_NETHER_BRICKS},
			{{44, 22, 26}, NETHER_BRICK}, {{152, 94, 68}, TERRACOTTA},
			{{162, 84, 38}, ORANGE_TERRACOTTA}, {{241, 118, 20}, ORANGE_WOOL},
			{{224, 97, 1}, ORANGE_CONCRETE}, {{192, 108, 80}, WAXED_COPPER_BLOCK},
			{{161, 126, 104}, WAXED_EXPOSED_COPPER}, {{241, 175, 21}, YELLOW_CONCRETE},
			{{186, 133, 35}, YELLOW_TERRACOTTA}, {{249, 198, 40}, YELLOW_WOOL},
			{{246, 208, 62}, GOLD_BLOCK}, {{73, 91, 36}, GREEN_CONCRETE},
			{{85, 110, 28}, GREEN_WOOL}, {{94, 169, 24}, LIME_CONCRETE},
			{{103, 117, 52}, LIME_TERRACOTTA, USE_WALL},
			{{76, 83, 42}, GREEN_STAINED_HARDENED_CLAY, USE_WALL},
			{{89, 110, 45}, MOSS_BLOCK}, {{110, 118, 95}, MOSSY_COBBLESTONE},
			{{82, 163, 133}, WAXED_OXIDIZED_COPPER}, {{45, 47, 143}, BLUE_CONCRETE},
			{{74, 60, 91}, BLUE_TERRACOTTA}, {{53, 57, 157}, BLUE_WOOL},
			{{77, 81, 85}, GRAY_CONCRETE_POWDER, USE_FACADE},
			{{126, 85, 54}, BROWN_CONCRETE_POWDER, USE_FACADE},
			{{36, 137, 199}, LIGHT_BLUE_CONCRETE},
			{{113, 109, 138}, LIGHT_BLUE_TERRACOTTA}, {{100, 32, 156}, PURPLE_CONCRETE},
			{{169, 48, 159}, MAGENTA_CONCRETE}, {{21, 119, 136}, CYAN_CONCRETE},
			{{87, 91, 91}, CYAN_TERRACOTTA}});
	return palette;
}

float oklab_distance(const std::array<float, 3> &a, const std::array<float, 3> &b)
{
	const float dl = a[0] - b[0], da = a[1] - b[1], db = a[2] - b[2];
	return dl * dl + da * da + db * db;
}

float tag_match_distance(const std::array<float, 3> &a, const E &b)
{
	const float dl = .5f * (a[0] - b.lab[0]);
	const float da = a[1] - b.lab[1], db = a[2] - b.lab[2];
	return dl * dl + da * da + db * db;
}

bool reads_as_warm_stone(RGBTuple color)
{
	const auto lab = oklab_components(color);
	const float l = lab[0], a = lab[1], b = lab[2];
	const float chroma = std::sqrt(a * a + b * b);
	const bool yellow_enough = a <= 0.0f || b > 1.73f * a;
	return b > .030f && a > -.05f && yellow_enough && b < .13f && l > .55f &&
		   chroma < .11f;
}
}
Block closest_block(RGBTuple color)
{
	const auto &palette = current_palette();
	const auto target = oklab_components(color);
	const E *best = nullptr;
	float best_distance = std::numeric_limits<float>::infinity();
	for (const auto &entry : palette) {
		if ((entry.usage & (USE_MODEL | USE_FACADE)) == 0)
			continue;
		const float distance = oklab_distance(target, entry.lab);
		if (distance < best_distance) {
			best = &entry;
			best_distance = distance;
		}
	}
	return best ? best->block : STONE_BRICKS;
}

Block paint_block_for_color(RGBTuple color)
{
	const auto target = oklab_components(color);
	const auto &palette = current_palette();
	const std::array metal_look = {WAXED_COPPER_BLOCK, WAXED_EXPOSED_COPPER,
			WAXED_OXIDIZED_COPPER, IRON_BLOCK, GOLD_BLOCK, NETHERITE_BLOCK};
	Block best = STONE_BRICKS;
	float best_distance = std::numeric_limits<float>::infinity();
	for (const auto &entry : palette) {
		if ((entry.usage & USE_MODEL) == 0 ||
				(entry.usage & (USE_WALL | USE_PAINT)) == 0 ||
				std::find(metal_look.begin(), metal_look.end(), entry.block) !=
						metal_look.end())
			continue;
		const float dl = .25f * (target[0] - entry.lab[0]);
		const float da = target[1] - entry.lab[1];
		const float db = target[2] - entry.lab[2];
		const float distance = dl * dl + da * da + db * db;
		if (distance < best_distance) {
			best = entry.block;
			best_distance = distance;
		}
	}
	return best;
}

Block facade_block_for_color(RGBTuple color)
{
	static const auto palette = [] {
		std::vector<std::pair<std::array<float, 3>, Block>> eligible;
		for (const auto &entry : current_palette()) {
			const Block block = entry.block;
			if ((entry.usage & (USE_MODEL | USE_FACADE)) == 0)
				continue;
			const bool excluded =
					block == WAXED_COPPER_BLOCK || block == WAXED_EXPOSED_COPPER ||
					block == WAXED_OXIDIZED_COPPER || block == HAY_BALE ||
					block == SNOW_BLOCK || block == IRON_BLOCK || block == GOLD_BLOCK ||
					block == NETHERITE_BLOCK || block == MOSS_BLOCK ||
					block == MOSSY_COBBLESTONE || block == DIRT || block == COARSE_DIRT;
			if (!excluded)
				eligible.emplace_back(entry.lab, block);
		}
		return eligible;
	}();
	const auto target = oklab_components(color);
	Block best = WHITE_CONCRETE;
	float best_distance = std::numeric_limits<float>::infinity();
	for (const auto &[lab, block] : palette) {
		const float dl = target[0] - lab[0];
		const float da = target[1] - lab[1];
		const float db = target[2] - lab[2];
		const float distance = dl * dl + 4.0f * (da * da + db * db);
		if (distance < best_distance) {
			best = block;
			best_distance = distance;
		}
	}
	return best;
}
std::vector<Block> closest_blocks(RGBTuple color, std::size_t k)
{
	const auto &palette = current_palette();
	const auto target = oklab_components(color);
	std::vector<std::pair<float, Block>> values;
	values.reserve(palette.size());
	for (const auto &entry : palette)
		if ((entry.usage & (USE_MODEL | USE_FACADE)) != 0)
			values.emplace_back(oklab_distance(target, entry.lab), entry.block);
	std::stable_sort(values.begin(), values.end(),
			[](const auto &a, const auto &b) { return a.first < b.first; });
	std::vector<Block> out;
	out.reserve(std::min(std::max<std::size_t>(1, k), values.size()));
	for (std::size_t i = 0; i < std::min(std::max<std::size_t>(1, k), values.size()); ++i)
		out.push_back(values[i].second);
	return out;
}

std::vector<Block> closest_blocks_for_usage(
		RGBTuple color, std::size_t k, std::uint8_t usage)
{
	const auto &palette = current_palette();
	const auto target = oklab_components(color);
	std::vector<std::pair<float, Block>> values;
	for (const auto &entry : palette)
		if ((entry.usage & usage) != 0)
			values.emplace_back(tag_match_distance(target, entry), entry.block);
	std::stable_sort(values.begin(), values.end(),
			[](const auto &a, const auto &b) { return a.first < b.first; });
	if (values.empty())
		return {STONE_BRICKS};
	const float cutoff = std::max(values.front().first, 1e-6f) * 1.5f;
	const std::size_t limit =
			std::min({std::max<std::size_t>(1, k), values.size(), std::size_t(3)});
	std::vector<Block> out;
	for (std::size_t i = 0; i < limit && values[i].first <= cutoff; ++i)
		out.push_back(values[i].second);
	return out;
}

Block wall_block_for_color(RGBTuple color, ChaCha8Rng &rng)
{
	const auto &palette = current_palette();
	const auto target = oklab_components(color);
	const bool warm_stone_color = reads_as_warm_stone(color);
	std::vector<std::pair<float, Block>> candidates;
	if (warm_stone_color) {
		const std::array warm_stone = {
				SANDSTONE, SMOOTH_SANDSTONE, END_STONE_BRICKS, WHITE_TERRACOTTA};
		for (const auto &entry : palette)
			if (std::find(warm_stone.begin(), warm_stone.end(), entry.block) !=
					warm_stone.end())
				candidates.emplace_back(tag_match_distance(target, entry), entry.block);
	} else {
		for (const auto &entry : palette)
			if ((entry.usage & USE_WALL) != 0)
				candidates.emplace_back(tag_match_distance(target, entry), entry.block);
	}
	std::stable_sort(candidates.begin(), candidates.end(),
			[](const auto &a, const auto &b) { return a.first < b.first; });
	if (candidates.size() > 3)
		candidates.resize(3);
	if (!warm_stone_color && !candidates.empty()) {
		const float cutoff = std::max(candidates.front().first, 1e-6f) * 1.5f;
		candidates.erase(std::remove_if(candidates.begin(), candidates.end(),
								 [cutoff](const auto &candidate) {
									 return candidate.first > cutoff;
								 }),
				candidates.end());
	}
	if (candidates.empty())
		return STONE_BRICKS;
	return candidates[rng.uniform(static_cast<std::uint32_t>(candidates.size()))].second;
}

std::vector<Block> all_blocks_for_usage(std::uint8_t usage)
{
	const auto &palette = current_palette();
	std::vector<Block> out;
	for (const auto &entry : palette)
		if ((entry.usage & usage) != 0)
			out.push_back(entry.block);
	return out;
}

Block block_for_usage(
		RGBTuple color, std::uint8_t usage, std::uint64_t deterministic_seed)
{
	auto candidates = closest_blocks_for_usage(color, 3, usage);
	return candidates[deterministic_seed % candidates.size()];
}

Block block_for_usage(RGBTuple color, std::uint8_t usage, ChaCha8Rng &rng)
{
	auto candidates = closest_blocks_for_usage(color, 3, usage);
	return candidates[rng.uniform(static_cast<std::uint32_t>(candidates.size()))];
}
}
