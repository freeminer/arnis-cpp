#pragma once

#include "../block_definitions.h"
#include "../../../arnis_adapter.h"

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

struct XZBBox;

namespace arnis::raceways
{
using Tags = std::unordered_map<std::string, std::string>;
int default_half_width(const Tags &tags);
std::span<const Block> unsurfaced_palette(const Tags &tags);
std::optional<Block> track_area_block(const Tags &tags);
int deck(const Tags &tags);
bool is_paved(const Tags &tags);
bool is_pit_lane(const Tags &tags);

/// Localized clear-ground mask around paved motor circuits and pit lanes.
/// Uses small bitmap runs so distant ways do not allocate one huge raster.
class Runoff
{
	struct Impl;
	std::shared_ptr<const Impl> impl_;
	explicit Runoff(std::shared_ptr<const Impl> impl) : impl_(std::move(impl)) {}

public:
	Runoff() = default;
	static Runoff build(const std::vector<ProcessedElement> &elements,
			const ::XZBBox &world, double scale);
	bool contains(int x, int z) const;
	bool empty() const;
};

/// A stationary racing car position selected from a connected circuit.
struct GridSpot
{
	std::uint64_t way{};
	int x{}, z{};
	double yaw{};
	std::size_t slot{};
};

std::vector<GridSpot> starting_grid(const std::vector<ProcessedElement> &elements,
		double scale, const ::XZBBox &world);
}
