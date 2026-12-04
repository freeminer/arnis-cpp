#pragma once

#include "../../arnis_adapter.h"

namespace arnis
{
struct PreparedBuildingData;

// Prepare grouping/suppression while original geographic coordinates are still
// available, matching osm_parser.rs before map projection and clipping.
PreparedBuildingData prepare_building_data(const std::vector<ProcessedElement> &elements);
void apply_part_inheritance(
		std::vector<ProcessedElement> &elements, const PreparedBuildingData &prepared);

// Apply Rust's pre-source height reconciliation to outlines that remain beside
// their building:parts. The generated tag annotations constrain later survey
// and Overture height enrichment as well as ordinary building rendering.
void lower_outlines_under_parts(
		std::vector<ProcessedElement> &elements, const PreparedBuildingData &prepared);
} // namespace arnis
