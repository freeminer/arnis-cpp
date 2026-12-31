#pragma once

#include <utility>
#include <vector>

namespace arnis
{
struct Args;
struct ProcessedWay;
class ProcessedElement;
class FloodFillCache;
namespace world_editor
{
struct WorldEditor;
}
namespace element_processing::public_space
{
using Cell = std::pair<int, int>;

bool at_grade(const ProcessedWay &way);
void note_squares(world_editor::WorldEditor &editor,
		const std::vector<ProcessedElement> &elements, const FloodFillCache &cache,
		const Args &args);
void terrace(world_editor::WorldEditor &editor, const ProcessedWay &way,
		const FloodFillCache &cache, const Args &args);
void pond_walk(const world_editor::WorldEditor &editor, const ProcessedWay &way,
		const std::vector<Cell> &cells, int half_width, std::vector<double> &smooth);
bool bank_edge(const world_editor::WorldEditor &editor, int x, int z, int y);
} // namespace element_processing::public_space
} // namespace arnis
