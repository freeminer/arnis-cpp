#pragma once

#include "../args.h"

#include <optional>
#include <vector>

namespace arnis
{
class ProcessedElement;
}

namespace arnis::element_processing::christmas_filter
{

// Resolves Rust's Auto season against the current UTC date and applies the same
// Earth/terrain-mode gates as element_processing::christmas::active.
bool active(const Args &args);

// Match Rust's out-of-season preparation by discarding OSM objects fetched
// only for xmas:feature, while preserving objects that match the ordinary OSM
// query. Active seasonal elements remain available for the planner.
// Returns no value when the input needs no changes.
std::optional<std::vector<ProcessedElement>> without_seasonal_features(
		const std::vector<ProcessedElement> &elements, bool christmas_on);

} // namespace arnis::element_processing::christmas_filter
