#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <vector>

#include "floodfill_cache.h"

namespace arnis
{
struct Ground;
namespace world_editor
{
struct WorldEditor;
}
namespace fm_flood
{

// Coarse, terrain-wide plan shared by the final write pass. A dry entry uses
// INT16_MIN, matching the Rust FloodMap representation.
class FloodMap
{
public:
	static std::shared_ptr<const FloodMap> build(const Ground &ground,
			const CoordinateBitmap &water, const XZBBox &world, double metres);
	std::optional<int> top_at(int x, int z) const;
	std::uint64_t wet_columns() const;
	std::uint8_t levels() const { return levels_; }

private:
	int x0_ = 0, z0_ = 0, step_ = 1;
	std::size_t width_ = 0, height_ = 0;
	std::uint8_t levels_ = 0;
	std::vector<std::int16_t> tops_;
};

void apply(world_editor::WorldEditor &editor, const FloodMap &flood, const XZBBox &world);

} // namespace arnis::fm_flood
} // namespace arnis
