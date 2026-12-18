#pragma once

#include "../../block_definitions.h"
#include "../../../../arnis_block.h"
#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace arnis::models_3d::catalogue
{
struct Material
{
	enum class Type : std::uint8_t
	{
		Block,
		Paint,
		Glass,
		Rim,
		Unknown
	};
	Type type = Type::Unknown;
	Block block{};
	static Material from_block(Block value) { return {Type::Block, value}; }
	static Material paint() { return {Type::Paint, {}}; }
	static Material glass(Block value) { return {Type::Glass, value}; }
	static Material rim() { return {Type::Rim, {}}; }
	static Material unknown() { return {}; }
	bool is_glass() const { return type == Type::Glass; }
	bool is_paint() const { return type == Type::Paint || type == Type::Unknown; }
	std::optional<Block> block_for(std::array<std::uint8_t, 3> srgb) const;
};

Material material(const std::string &name);
std::vector<std::string> unlisted_to_report();
} // namespace arnis::models_3d::catalogue
