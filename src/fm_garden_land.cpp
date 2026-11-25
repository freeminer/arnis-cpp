#include "fm_garden_land.h"
#include "floodfill_cache.h"

#include <algorithm>

namespace arnis
{

GardenLand::GardenLand(const XZBBox &bbox) :
		grounds(bbox), residential(bbox),
		streets(std::make_shared<CoordinateBitmap>(bbox))
{
}

int CoarseMask::cell_index(int v)
{
	const int q = v / CELL;
	return v % CELL < 0 ? q - 1 : q;
}

CoarseMask::CoarseMask(const XZBBox &bbox)
{
	min_x_ = cell_index(bbox.min_x());
	min_z_ = cell_index(bbox.min_z());
	width_ = cell_index(bbox.max_x()) - min_x_ + 1;
	height_ = cell_index(bbox.max_z()) - min_z_ + 1;
	if (width_ > 0 && height_ > 0) {
		const auto cells = static_cast<std::size_t>(width_) * height_;
		bits_.resize((cells + 63) / 64);
	}
}

std::size_t CoarseMask::index(int cx, int cz) const
{
	if (cx < 0 || cz < 0 || cx >= width_ || cz >= height_)
		return bits_.size() * 64;
	return static_cast<std::size_t>(cz) * width_ + cx;
}

void CoarseMask::set(int x, int z)
{
	const auto i = index(cell_index(x) - min_x_, cell_index(z) - min_z_);
	if (i >= bits_.size() * 64)
		return;
	std::lock_guard lock(mutex_);
	bits_[i / 64] |= std::uint64_t{1} << (i % 64);
}

void CoarseMask::set_span(int x0, int x1, int z)
{
	if (x1 < x0)
		std::swap(x0, x1);
	const int cz = cell_index(z) - min_z_;
	std::lock_guard lock(mutex_);
	for (int cx = cell_index(x0); cx <= cell_index(x1); ++cx) {
		const auto i = index(cx - min_x_, cz);
		if (i < bits_.size() * 64)
			bits_[i / 64] |= std::uint64_t{1} << (i % 64);
	}
}

void CoarseMask::set_points(
		const std::vector<std::pair<std::int32_t, std::int32_t>> &points)
{
	std::lock_guard lock(mutex_);
	for (const auto &[x, z] : points) {
		const auto i = index(cell_index(x) - min_x_, cell_index(z) - min_z_);
		if (i < bits_.size() * 64)
			bits_[i / 64] |= std::uint64_t{1} << (i % 64);
	}
}

bool CoarseMask::contains(int x, int z) const
{
	const auto i = index(cell_index(x) - min_x_, cell_index(z) - min_z_);
	if (i >= bits_.size() * 64)
		return false;
	std::lock_guard lock(mutex_);
	return (bits_[i / 64] & (std::uint64_t{1} << (i % 64))) != 0;
}

bool CoarseMask::any_in(
		int min_cell_x, int max_cell_x, int min_cell_z, int max_cell_z) const
{
	std::lock_guard lock(mutex_);
	for (int cz = min_cell_z; cz <= max_cell_z; ++cz)
		for (int cx = min_cell_x; cx <= max_cell_x; ++cx) {
			const auto i = index(cx - min_x_, cz - min_z_);
			if (i < bits_.size() * 64 && (bits_[i / 64] & (std::uint64_t{1} << (i % 64))))
				return true;
		}
	return false;
}

GroundMarks::GroundMarks(const XZBBox &bbox)
{
	for (auto &mask : masks_)
		mask = std::make_unique<CoarseMask>(bbox);
}

void GroundMarks::set(GroundMark kind, int x, int z)
{
	masks_[static_cast<std::size_t>(kind)]->set(x, z);
}

bool GroundMarks::contains(GroundMark kind, int x, int z) const
{
	return masks_[static_cast<std::size_t>(kind)]->contains(x, z);
}

bool GroundMarks::any_in(
		GroundMark kind, int min_x, int max_x, int min_z, int max_z) const
{
	return masks_[static_cast<std::size_t>(kind)]->any_in(min_x, max_x, min_z, max_z);
}

} // namespace arnis
