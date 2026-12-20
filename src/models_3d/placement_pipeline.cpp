#include "placement_pipeline.h"
#include "placement.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <exception>
#include <limits>
#include <new>
namespace arnis::models_3d
{
bool place_model_asset(world_editor::WorldEditor &e, const ModelAsset &a, float x,
		float y, float z, float scale, float yaw)
{
	if (scale <= 0.0f || a.bytes.empty() || !valid_bounds(a))
		return false;
	if (!std::isfinite(yaw))
		yaw = 0.0f;
	if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z))
		return false;
	WorldTransform t(0, 1, {0, 0, 0}, {scale, scale, scale}, yaw, x, y, z);
	std::array<float, 3> low{}, high{};
	low.fill(std::numeric_limits<float>::infinity());
	high.fill(-std::numeric_limits<float>::infinity());
	std::array<int, 3> frame_offset{};
	const auto framed_transform = t.framed(frame_offset);
	for (int mask = 0; mask < 8; ++mask) {
		const auto p = framed_transform.apply({(mask & 1) ? a.max[0] : a.min[0],
				(mask & 2) ? a.max[1] : a.min[1], (mask & 4) ? a.max[2] : a.min[2]});
		for (int axis = 0; axis < 3; ++axis) {
			low[axis] = std::min(low[axis], p[axis]);
			high[axis] = std::max(high[axis], p[axis]);
		}
	}
	const float span = std::max({high[0] - low[0], high[1] - low[1], high[2] - low[2]});
	const Work work = Work::for_span(span, scale);
	std::vector<Voxel> v;
	try {
		v = a.format == ModelFormat::GLB
					? voxelize_glb(a.bytes, t, &work)
					: voxelize_stl(parse_binary_stl(a.bytes), t, &work);
	} catch (const std::bad_alloc &) {
		throw;
	} catch (const std::exception &) {
		return false;
	} catch (...) {
		return false;
	}
	place_voxels(e, v);
	return !v.empty();
}
}
