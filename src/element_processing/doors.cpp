#include <string>
#include <optional>
#include <stdexcept>
#include <string_view>
#include "../strict_parse.h"
#include "../unicode_text.h"

#include "../../../arnis_adapter.h"
namespace arnis
{

namespace doors
{

void generate_doors(crate::world_editor::WorldEditor &editor,
		crate::osm_parser::ProcessedNode const &element)
{
	if (editor.door_replaced(element.id))
		return;
	if (element.tags.find("door") != element.tags.end() ||
			element.tags.find("entrance") != element.tags.end()) {
		const auto door = element.tags.get("door");
		const auto entrance = element.tags.get("entrance");
		if (door == "no" || entrance == "no")
			return;
		auto it = element.tags.find("level");
		if (it != element.tags.end()) {
			const auto [first, last] = unicode_text::trim_whitespace(it->second);
			const auto level = strict_parse::f64(
					std::string_view(it->second).substr(first, last - first));
			if (level && *level != 0)
				return;
		}

		int x = element.x;
		int z = element.z;
		if (editor.building_owns_door(x, z))
			return;
		editor.keep_door_way_around(x, z);

		editor.set_block(crate::block_definitions::GRAY_CONCRETE, x, 0, z, std::nullopt,
				std::nullopt);
		editor.set_block(crate::block_definitions::DARK_OAK_DOOR_LOWER, x, 1, z,
				std::nullopt, std::nullopt);
		editor.set_block(crate::block_definitions::DARK_OAK_DOOR_UPPER, x, 2, z,
				std::nullopt, std::nullopt);
	}
}

}
}
