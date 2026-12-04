#pragma once

#include "../../../arnis_adapter.h"

#include <functional>
#include <optional>
#include <string_view>
#include <utility>
#include <vector>

namespace arnis::fortifications
{

inline constexpr const char *CASTLE_GROUNDS_TAG = "arnis:castle_grounds";
inline constexpr const char *GROUNDS_AREA_TAG = "arnis:grounds_area";

bool is_castle_grounds(const tags_t &tags);
void mark_grounds_area(tags_t &tags, const std::vector<std::vector<ProcessedNode>> &outer,
		const std::vector<std::vector<ProcessedNode>> &inner);
void mark_castle_grounds(std::vector<ProcessedElement> &elements, double scale);

enum class Kind
{
	Wall,
	Gate
};

bool line_wall(const tags_t &tags);
std::optional<Kind> kind(const tags_t &tags);
bool crenellated(const tags_t &tags, Kind kind);
bool is_palace_type(std::string_view value);
bool is_defensive_tower_type(std::string_view value);

struct Mass
{
	const std::vector<std::pair<int, int>> &cells;
	Block block;
	int height{};
	std::optional<int> base;
	bool raised{};
	bool crenellated{};
	std::vector<std::pair<int, int>> passages;
	std::vector<std::pair<std::pair<int, int>, int>> footings;
	std::function<bool(int, int)> abutting;
	double scale{1.0};
};

void generate(WorldEditor &editor, const Mass &mass);

} // namespace arnis::fortifications
