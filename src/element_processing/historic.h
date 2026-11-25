#pragma once

#include "../../../arnis_adapter.h"
#include "../floodfill_cache.h"

namespace arnis
{
namespace historic
{
void generate_historic(WorldEditor &editor, const ProcessedNode &node);
bool is_artwork_figure(const tags_t &tags);
void generate_artwork_figure(WorldEditor &editor, const ProcessedNode &node);
void generate_artwork_figure(WorldEditor &editor, const ProcessedWay &way);
void generate_column(
		WorldEditor &editor, const ProcessedNode &node, int height, bool figure);
void generate_memorial(WorldEditor &editor, const ProcessedNode &node);
void generate_monument(WorldEditor &editor, const ProcessedNode &node);
void generate_wayside_cross(WorldEditor &editor, const ProcessedNode &node);
void generate_cross(WorldEditor &editor, int x, int z, int height);
void generate_pyramid(WorldEditor &editor, const ProcessedWay &element, const Args &args,
		const FloodFillCache &flood_fill_cache);

}
}
