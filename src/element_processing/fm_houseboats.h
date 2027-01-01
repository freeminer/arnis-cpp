#pragma once

#include "area_layout.h"
#include "building_inset.h"
#include "building_facade.h"
#include "../args.h"
#include "../floodfill_cache.h"
#include "../../arnis_world_editor.h"
#include "subprocessor/interior/index.h"

#include <optional>
#include <utility>

namespace arnis::element_processing::fm_houseboats
{

struct Hull
{
	area_layout::Frame frame;
	double deck{};
	building_inset::CellSet cells;
	building_inset::CellSet cabin;
	std::pair<int, int> door;
	std::pair<int, int> inward;
};

std::optional<Hull> fit(const ProcessedWay &way,
		const std::vector<std::pair<int, int>> &fill, double scale);

std::optional<building_facade::FacadeAnchor> generate(WorldEditor &editor,
		const ProcessedWay &way, const std::vector<std::pair<int, int>> &fill, int base,
		const Args &args, const CoordinateBitmap &building_passages, bool terrain_enabled,
		bool normal_condition, const interior_uses::InteriorUseIndex *interior_index);

} // namespace arnis::element_processing::fm_houseboats
