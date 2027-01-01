#pragma once

#include "peaks.h"

namespace arnis::elevation::measured_shores
{
bool usable(const SourcePixels &source, double metres_per_cell);
std::size_t restore(const MeasuredShores &shores,
		std::vector<std::vector<double>> &heights, land_cover::LandCoverData &cover,
		const SourcePixels &source, const geographic::LLBBox &bbox,
		double metres_per_cell);
}
