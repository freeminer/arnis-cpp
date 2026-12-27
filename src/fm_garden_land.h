#pragma once

#include <array>
#include <cstdint>
#include <memory>
#include <mutex>
#include <vector>

struct XZBBox;

namespace arnis
{

class CoordinateBitmap;

// Coarse, globally aligned mark grid used by Rust's garden-aware ground pass.
class CoarseMask
{
public:
	static constexpr int CELL = 4;
	explicit CoarseMask(const XZBBox &bbox);
	void set(int x, int z);
	void set_span(int x0, int x1, int z);
	void set_points(const std::vector<std::pair<std::int32_t, std::int32_t>> &points);
	bool contains(int x, int z) const;
	bool any_in(int min_cell_x, int max_cell_x, int min_cell_z, int max_cell_z) const;
	static int cell_index(int v);

private:
	std::size_t index(int cx, int cz) const;
	int min_x_{}, min_z_{}, width_{}, height_{};
	std::vector<std::uint64_t> bits_;
	mutable std::mutex mutex_;
};

enum class GroundMark : std::uint8_t
{
	Lawn,
	Wild,
	Dwelling,
	Tall,
	House,
	Scree,
	Count
};

struct GardenLand
{
	CoarseMask grounds;
	CoarseMask residential;
	std::shared_ptr<CoordinateBitmap> streets;
	explicit GardenLand(const XZBBox &bbox);
};

// Shared marks let tiled workers see nearby buildings and green-space marks before
// their ground pass, matching the immutable whole-extract Rust inputs.
class GroundMarks
{
public:
	explicit GroundMarks(const XZBBox &bbox);
	void set(GroundMark kind, int x, int z);
	bool contains(GroundMark kind, int x, int z) const;
	bool any_in(GroundMark kind, int min_x, int max_x, int min_z, int max_z) const;

private:
	std::array<std::unique_ptr<CoarseMask>, static_cast<std::size_t>(GroundMark::Count)>
			masks_;
};

} // namespace arnis
