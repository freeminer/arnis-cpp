#pragma once

#include "../coordinate_system/cartesian/xzbbox/xzbbox_enum.h"
#include "../coordinate_system/geographic/llbbox.h"
#include "../../arnis_adapter.h"

#include <optional>
#include <string>
#include <vector>

namespace arnis
{
struct Args;
}

namespace arnis::map_transformation::align
{

enum class Source
{
	Buildings,
	BuildingsAndRoads
};

struct Alignment
{
	// Clockwise angle in degrees that aligns the dominant wall direction.
	double turn = 0.0;
	// `turn` when the measured improvement is useful; otherwise zero.
	double rotation = 0.0;
	double before = 0.0;
	double after = 0.0;
	Source source = Source::Buildings;
};

struct Decision
{
	double rotation = 0.0;
	std::string full;
	std::string short_message;
};

/// Estimate the rotation that places the dominant building-wall direction on
/// the block grid. Returns no result when the area has too little geometry.
std::optional<Alignment> street_alignment(
		const std::vector<ProcessedElement> &elements, const cartesian::XZBBox &area);

/// Set Args::rotation from the complete, unturned map before rotate_world is called.
/// Do not call once per tile: a chunked job must settle once from its full parsed area.
void settle(Args &args, const std::vector<ProcessedElement> &elements,
		const cartesian::XZBBox &area);

/// Whether Rust's quiet tile-archive vote can decide rotation before data retrieval.
bool measures_before_fetch(const Args &args);

/// The bounded central window used to make a stable alignment vote for large selections.
geographic::LLBBox vote_window(const geographic::LLBBox &bbox);

/// Measure the selected area from the tile archive, reusing the last identical vote.
std::optional<Decision> measure_selection(
		const Args &args, const geographic::LLBBox &bbox, std::string *error = nullptr);

/// Apply the archive decision when available; the parsed PBF remains the fallback.
void settle_selection(Args &args, const geographic::LLBBox &bbox);

/// Report that no OSM map was available to measure, when alignment was requested.
void no_map(const Args &args);

} // namespace arnis::map_transformation::align
