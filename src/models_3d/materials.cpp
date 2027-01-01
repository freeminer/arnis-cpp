#include "materials.h"

#include "../../block_palette.h"
#include <algorithm>
#include <map>
#include <mutex>
#include <unordered_map>
#include <utility>

namespace arnis::models_3d::catalogue
{
namespace
{
struct Unlisted
{
	std::mutex mutex;
	std::map<std::string, bool> names;

	void note(const std::string &name)
	{
		std::lock_guard lock(mutex);
		names.try_emplace(name, false);
	}

	std::vector<std::string> drain()
	{
		std::lock_guard lock(mutex);
		std::vector<std::string> out;
		for (auto &[name, told] : names)
			if (!std::exchange(told, true))
				out.push_back(name);
		return out;
	}
};

Unlisted unlisted;

const std::unordered_map<std::string, Material> &base_materials()
{
	static const std::unordered_map<std::string, Material> map = [] {
		std::unordered_map<std::string, Material> m;
		const auto add = [&](Block block, std::initializer_list<const char *> names) {
			for (const auto *name : names)
				m.emplace(name, Material::from_block(block));
		};
		const auto paint = [&](std::initializer_list<const char *> names) {
			for (const auto *name : names)
				m.emplace(name, Material::paint());
		};
		const auto glass = [&](Block block, std::initializer_list<const char *> names) {
			for (const auto *name : names)
				m.emplace(name, Material::glass(block));
		};
		add(BRICK, {"brick", "dark_brick", "red_brick", "pink_brick"});
		add(CUT_SANDSTONE, {"buff_brick", "stock_brick"});
		add(STONE_BRICKS, {"grey_brick", "stone"});
		add(TERRACOTTA, {"terracotta", "laterite", "red_earth", "pise", "brownstone",
								"mission_tile", "roof_tile"});
		add(ORANGE_TERRACOTTA, {"roof_orange"});
		add(RED_TERRACOTTA, {"red_roof", "tezontle"});
		add(MUD_BRICKS, {"adobe", "mud"});
		add(ANDESITE, {"andesite"});
		add(SMOOTH_BASALT, {"basalt"});
		add(TUFF, {"tuff"});
		add(POLISHED_ANDESITE, {"granite", "bluestone", "roof", "zinc", "lead"});
		add(POLISHED_GRANITE, {"pink_granite", "red_sandstone"});
		add(GRANITE, {"tuff_pink", "red_tuff"});
		add(SMOOTH_STONE, {"soapstone", "corrugated"});
		add(MUSHROOM_STEM, {"limestone"});
		add(CALCITE, {"portland", "coral_stone", "sillar"});
		add(WHITE_TERRACOTTA, {"cantera"});
		add(QUARTZ_BLOCK, {"marble", "sail_white"});
		add(SMOOTH_SANDSTONE,
				{"sandstone", "sand", "buff", "buff_sandstone", "bath_stone", "cut_stone",
						"golden_stone", "honey_stone", "jerusalem_stone", "travertine"});
		add(LIGHT_GRAY_CONCRETE, {"concrete"});
		add(WHITE_CONCRETE, {"white_concrete", "plaster", "stucco", "whitewash"});
		add(COBBLED_DEEPSLATE, {"slate", "roof_grey"});
		add(DEEPSLATE_TILES, {"kawara", "tar"});
		add(DARK_PRISMARINE,
				{"roof_green", "glazed_green", "green_tile", "zellige_green"});
		add(WAXED_OXIDIZED_COPPER, {"copper", "patina"});
		add(IRON_BLOCK, {"steel"});
		add(GRAY_CONCRETE, {"iron", "cast_iron"});
		add(GOLD_BLOCK, {"gold"});
		add(SPRUCE_PLANKS,
				{"wood", "timber", "cedar", "teak", "redwood", "shingle", "bark_roof"});
		add(OAK_PLANKS, {"cypress"});
		add(DARK_OAK_PLANKS, {"dark_wood"});
		add(HAY_BALE, {"thatch"});
		glass(GRAY_STAINED_GLASS, {"glass"});
		glass(LIGHT_BLUE_STAINED_GLASS, {"sky_glass"});
		paint({"white", "cream", "ivory", "beige", "butter", "yellow", "ochre", "peach",
				"salmon", "rose", "pink", "red", "dark_red", "orange", "brown", "tan",
				"khaki", "olive", "green", "dark_green", "pastel_green", "mint", "teal",
				"sky", "blue", "navy", "lilac", "purple", "grey", "light_grey",
				"dark_grey", "dark", "black", "aegean_blue", "albero", "azulejo",
				"blue_tile", "boca_blue", "boca_yellow", "cobalt", "colonial_blue",
				"colonial_green", "colonial_yellow", "dancheong_green", "dancheong_red",
				"deco_pink", "deco_teal", "emerald", "glazed_blue", "glazed_yellow",
				"green_marble", "iznik_blue", "jodhpur_blue", "lavender", "leaf_green",
				"majorelle", "mustard", "pale_blue", "pastel_blue", "pastel_pink",
				"pastel_yellow", "pink_marble", "rosa", "rust", "saffron", "sage",
				"shutter_blue", "sienna", "temple_red", "tile_blue", "tunis_blue",
				"turquoise", "vermilion", "weatherboard_green", "yellow_tile"});
		return m;
	}();
	return map;
}
} // namespace

Material material(const std::string &name)
{
	if (name == "rim")
		return Material::rim();
	if (name.compare(0, 3, "lm_") != 0)
		return Material::unknown();
	const auto rest = name.substr(3);
	const auto dot = rest.find('.');
	const auto base = rest.substr(0, dot);
	const auto variant = dot == std::string::npos ? std::string{} : rest.substr(dot + 1);
	if (variant == "glass")
		return Material::glass(GRAY_STAINED_GLASS);
	const auto &table = base_materials();
	if (const auto it = table.find(base); it != table.end())
		return it->second;
	unlisted.note(name);
	return Material::paint();
}

std::optional<Block> Material::block_for(std::array<std::uint8_t, 3> srgb) const
{
	switch (type) {
	case Type::Block:
	case Type::Glass:
		return block;
	case Type::Paint:
		return block_palette::facade_block_for_color(RGBTuple{srgb[0], srgb[1], srgb[2]});
	case Type::Rim:
	case Type::Unknown:
		return std::nullopt;
	}
	return std::nullopt;
}

std::vector<std::string> unlisted_to_report()
{
	return unlisted.drain();
}
} // namespace arnis::models_3d::catalogue
