#include "pipeline.h"
#include "placement_pipeline.h"
#include "wikidata/prescan.h"
#include "wikidata/client.h"
#include "wikidata/wikidata_index.h"
#include "../args.h"
#include "../building_values.h"
#include "../../../arnis_adapter.h"
#include "../cache_root.h"
#include "../tile.h"
#include <array>
#include <cmath>
#include <exception>
#include <iostream>
#include <limits>
#include <span>
#include <unordered_map>
namespace arnis::models_3d
{
std::vector<std::filesystem::path> model_cache_roots()
{
	const auto cache_root = arnis::cache::base_directory();
	return {wikidata_client::cache_root(), cache_root / "model_catalogue",
			building_values::entries_cache_root(), cache_root / "custom_models"};
}

elevation::CacheClearStats clear_model_caches()
{
	const auto cache_root = arnis::cache::base_directory();
	return elevation::clear_cache_dir(wikidata_client::cache_root())
			.combined(elevation::clear_cache_dir(cache_root / "model_catalogue"))
			.combined(elevation::clear_cache_dir(building_values::entries_cache_root()))
			.combined(elevation::clear_cache_dir(cache_root / "custom_models"));
}

namespace
{
template <typename T>
void append_unique(std::vector<T> &to, const std::vector<T> &from)
{
	to.insert(to.end(), from.begin(), from.end());
	std::sort(to.begin(), to.end());
	to.erase(std::unique(to.begin(), to.end()), to.end());
}
}

Models3dPipeline Models3dPipeline::prescan(const std::vector<ProcessedElement> &elements,
		double scale, double world_rotation,
		const std::vector<std::pair<std::string, std::uint64_t>> &already_suppressed)
{
	Models3dPipeline out;
	out.suppressed_ = already_suppressed;
	// Stadiums are planned separately by element_processing::stadiums.
	out.pre_wikidata_suppressed_ = out.suppressed_;
	out.wikidata_ = wikidata::prescan(elements, world_rotation, scale, out.suppressed_);
	append_unique(out.suppressed_, out.wikidata_.suppressed);
	return out;
}

Models3dPipeline Models3dPipeline::prescan(const std::vector<ProcessedElement> &elements,
		const Args &args, ModelProvider &wikidata_provider,
		const std::vector<std::pair<std::string, std::uint64_t>> &already_suppressed,
		const std::vector<std::pair<std::string, std::uint64_t>> &held)
{
	Models3dPipeline out;
	out.suppressed_ = already_suppressed;
	out.pre_wikidata_suppressed_ = already_suppressed;
	out.held_ = held;
	auto blocked = already_suppressed;
	append_unique(blocked, held);
	out.wikidata_ = wikidata::prescan(elements, args.rotation, args.scale, blocked);
	std::unordered_map<std::string, std::optional<ModelAsset>> assets_by_url;
	wikidata::retain_convertible(out.wikidata_, [&](wikidata::Placement &placement) {
		try {
			const auto *entry = lookup_wikidata(placement.qid);
			if (!entry || entry->url.empty())
				return false;
			auto [asset, inserted] = assets_by_url.try_emplace(entry->url);
			if (inserted)
				asset->second = wikidata_provider.fetch(placement.qid);
			if (!asset->second)
				return false;
			auto voxels = convert_wikidata_model(*asset->second, placement, args.scale);
			if (voxels.empty())
				return false;
			placement.uses_context_palette =
					asset->second->format == ModelFormat::BinarySTL;
			placement.voxels =
					std::make_shared<const std::vector<Voxel>>(std::move(voxels));
			return true;
		} catch (const std::bad_alloc &) {
			throw;
		} catch (const std::exception &error) {
			std::cerr << "Warning: Wikidata model voxelization failed (" << placement.qid
					  << ", OSM " << placement.osm_kind << ' ' << placement.osm_id
					  << "): " << error.what() << '\n';
			return false;
		}
	});
	append_unique(out.suppressed_, out.wikidata_.suppressed);
	std::erase_if(out.suppressed_, [&](const auto &key) {
		return std::find(held.begin(), held.end(), key) != held.end() &&
			   std::find(already_suppressed.begin(), already_suppressed.end(), key) ==
					   already_suppressed.end();
	});
	std::sort(out.suppressed_.begin(), out.suppressed_.end());
	out.suppressed_.erase(std::unique(out.suppressed_.begin(), out.suppressed_.end()),
			out.suppressed_.end());
	return out;
}

Models3dPipeline Models3dPipeline::prescan_fetchable_wikidata(
		const std::vector<ProcessedElement> &elements, double scale,
		const std::function<bool(const std::string &)> &fetchable, double world_rotation,
		const std::vector<std::pair<std::string, std::uint64_t>> &already_suppressed)
{
	Models3dPipeline out;
	out.suppressed_ = already_suppressed;
	out.pre_wikidata_suppressed_ = out.suppressed_;
	out.wikidata_ = wikidata::prescan(elements, world_rotation, scale, out.suppressed_);
	wikidata::retain_fetchable(out.wikidata_, fetchable);
	append_unique(out.suppressed_, out.wikidata_.suppressed);
	return out;
}

void Models3dPipeline::retain_fetchable_wikidata(
		const std::function<bool(const std::string &)> &fetchable)
{
	wikidata::retain_fetchable(wikidata_, fetchable);
	// Release stale Wikidata claims after reevaluating fetchability.
	suppressed_ = pre_wikidata_suppressed_;
	append_unique(suppressed_, wikidata_.suppressed);
	std::erase_if(suppressed_, [&](const auto &key) {
		return std::find(held_.begin(), held_.end(), key) != held_.end() &&
			   std::find(pre_wikidata_suppressed_.begin(), pre_wikidata_suppressed_.end(),
					   key) == pre_wikidata_suppressed_.end();
	});
}

std::vector<std::pair<int, int>> Models3dPipeline::deferred_regions(double scale) const
{
	std::vector<std::pair<int, int>> out;
	append_unique(out, wikidata::deferred_regions(wikidata_, scale));
	std::sort(out.begin(), out.end());
	out.erase(std::unique(out.begin(), out.end()), out.end());
	return out;
}

std::vector<std::vector<std::pair<int, int>>> Models3dPipeline::placement_regions(
		double scale) const
{
	std::vector<std::vector<std::pair<int, int>>> out;
	out.reserve(wikidata_.placements.size());
	const int wikidata_radius = static_cast<int>(
			std::ceil(static_cast<double>(wikidata::MAX_XZ_EXTENT_M) * scale));
	for (const auto &placement : wikidata_.placements)
		out.push_back(region_keys_around(
				placement.anchor_x, placement.anchor_z, wikidata_radius));
	return out;
}

ModelDiscovery Models3dPipeline::discovery(double scale) const
{
	ModelDiscovery out;
	out.suppressed = suppressed_;
	out.wikidata_count = wikidata_.placements.size();
	out.deferred_regions = deferred_regions(scale);
	return out;
}

int lowest_ground_in_bbox(const world_editor::WorldEditor &editor, int min_x, int min_z,
		int max_x, int max_z)
{
	if (min_x > max_x)
		std::swap(min_x, max_x);
	if (min_z > max_z)
		std::swap(min_z, max_z);
	const int stride = std::clamp(std::max(max_x - min_x, max_z - min_z) / 16, 1, 8);
	int lowest = std::numeric_limits<int>::max();
	for (int x = min_x; x <= max_x; x += stride)
		for (int z = min_z; z <= max_z; z += stride)
			lowest = std::min(lowest, editor.get_ground_level(x, z));
	for (const auto &[x, z] : std::array<std::pair<int, int>, 4>{
				 {{min_x, min_z}, {max_x, min_z}, {min_x, max_z}, {max_x, max_z}}})
		lowest = std::min(lowest, editor.get_ground_level(x, z));
	return lowest == std::numeric_limits<int>::max()
				   ? editor.get_ground_level((min_x + max_x) / 2, (min_z + max_z) / 2)
				   : lowest;
}

std::vector<std::pair<int, int>> region_keys_around(int cx, int cz, int radius)
{
	radius = std::max(0, radius);
	const int rx0 = tiles::region_floor(cx - radius) - 1,
			  rx1 = tiles::region_floor(cx + radius) + 1;
	const int rz0 = tiles::region_floor(cz - radius) - 1,
			  rz1 = tiles::region_floor(cz + radius) + 1;
	std::vector<std::pair<int, int>> out;
	out.reserve(std::size_t(rx1 - rx0 + 1) * std::size_t(rz1 - rz0 + 1));
	for (int rx = rx0; rx <= rx1; ++rx)
		for (int rz = rz0; rz <= rz1; ++rz)
			out.emplace_back(rx, rz);
	return out;
}

ModelDiscovery discover_models(const std::vector<ProcessedElement> &elements,
		double scale, double world_rotation,
		const std::vector<std::pair<std::string, std::uint64_t>> &already_suppressed)
{
	return Models3dPipeline::prescan(elements, scale, world_rotation, already_suppressed)
			.discovery(scale);
}

ModelDiscovery discover_models_fetchable_wikidata(
		const std::vector<ProcessedElement> &elements, double scale,
		const std::function<bool(const std::string &)> &fetchable, double world_rotation,
		const std::vector<std::pair<std::string, std::uint64_t>> &already_suppressed)
{
	return Models3dPipeline::prescan_fetchable_wikidata(
			elements, scale, fetchable, world_rotation, already_suppressed)
			.discovery(scale);
}

ModelPlacementStats Models3dPipeline::place(ModelProvider &wikidata_provider,
		world_editor::WorldEditor &editor, double blocks_per_meter) const
{
	ModelPlacementStats stats;
	stats.add(place_wikidata_prescan(
			wikidata_provider, editor, wikidata_, blocks_per_meter));
	return stats;
}

ModelPlacementStats Models3dPipeline::place_selected(ModelProvider &wikidata_provider,
		world_editor::WorldEditor &editor, double blocks_per_meter,
		const std::vector<std::size_t> &indices) const
{
	ModelPlacementStats stats;
	std::vector<std::size_t> selected_wikidata;
	selected_wikidata.reserve(indices.size());
	for (const auto index : indices)
		if (index < wikidata_.placements.size())
			selected_wikidata.push_back(index);
	stats.add(place_wikidata_prescan(wikidata_provider, editor, wikidata_,
			blocks_per_meter, std::span<const std::size_t>(selected_wikidata)));
	return stats;
}

std::array<float, 3> rotated_center_offset(const ModelAsset &a, float s, float yaw)
{
	const float cx = (a.min[0] + a.max[0]) * 0.5f * s,
				cz = (a.min[2] + a.max[2]) * 0.5f * s,
				r = yaw * 3.141592653589793f / 180.0f;
	return {cx * std::cos(r) - cz * std::sin(r), 0.0f,
			cx * std::sin(r) + cz * std::cos(r)};
}
std::array<float, 2> rotated_footprint(const ModelAsset &a, float s, float yaw)
{
	const float r = std::abs(yaw) * 3.141592653589793f / 180.0f,
				w = (a.max[0] - a.min[0]) * s, d = (a.max[2] - a.min[2]) * s;
	return {std::abs(w * std::cos(r)) + std::abs(d * std::sin(r)),
			std::abs(w * std::sin(r)) + std::abs(d * std::cos(r))};
}
bool footprint_within(const ModelAsset &a, float s, float yaw, float mx, float mz)
{
	if (mx <= 0.0f || mz <= 0.0f)
		return false;
	auto f = rotated_footprint(a, s, yaw);
	return f[0] <= mx && f[1] <= mz;
}
bool provider_footprint_within(
		ModelProvider &p, const std::string &k, float s, float yaw, float mx, float mz)
{
	auto a = p.fetch(k);
	return a && footprint_within(*a, s, yaw, mx, mz);
}
bool place_provider_model_centered_limited(ModelProvider &p, world_editor::WorldEditor &e,
		const std::string &k, float x, float gy, float z, float s, float yaw, float mx,
		float mz)
{
	auto a = p.fetch(k);
	if (!a || !footprint_within(*a, s, yaw, mx, mz))
		return false;
	auto off = rotated_center_offset(*a, s, yaw);
	return place_model_asset(e, *a, x - off[0], gy - a->min[1] * s, z - off[2], s, yaw);
}
bool place_provider_model_height_centered_limited(ModelProvider &p,
		world_editor::WorldEditor &e, const std::string &k, float x, float gy, float z,
		float h, float yaw, float mx, float mz)
{
	auto a = p.fetch(k);
	if (!a || h <= 0.0f)
		return false;
	const float mh = a->max[1] - a->min[1];
	if (mh <= 0.0f)
		return false;
	const float s = h / mh;
	if (!footprint_within(*a, s, yaw, mx, mz))
		return false;
	auto off = rotated_center_offset(*a, s, yaw);
	return place_model_asset(e, *a, x - off[0], gy - a->min[1] * s, z - off[2], s, yaw);
}
bool place_provider_model(ModelProvider &provider, world_editor::WorldEditor &editor,
		const std::string &key, float x, float y, float z, float scale, float yaw)
{
	auto asset = provider.fetch(key);
	return asset && place_model_asset(editor, *asset, x, y, z, scale, yaw);
}
bool place_provider_model_height(ModelProvider &p, world_editor::WorldEditor &e,
		const std::string &k, float x, float y, float z, float h, float yaw)
{
	auto a = p.fetch(k);
	if (!a || h <= 0.0f)
		return false;
	const float model_h = a->max[1] - a->min[1];
	if (model_h <= 0.0f)
		return false;
	return place_model_asset(e, *a, x, y, z, h / model_h, yaw);
}
bool place_provider_model_rooted(ModelProvider &p, world_editor::WorldEditor &e,
		const std::string &k, float x, float gy, float z, float scale, float yaw)
{
	auto a = p.fetch(k);
	if (!a)
		return false;
	return place_model_asset(e, *a, x, gy - a->min[1] * scale, z, scale, yaw);
}
bool place_provider_model_height_rooted(ModelProvider &p, world_editor::WorldEditor &e,
		const std::string &k, float x, float gy, float z, float h, float yaw)
{
	auto a = p.fetch(k);
	if (!a || h <= 0.0f)
		return false;
	const float mh = a->max[1] - a->min[1];
	if (mh <= 0.0f)
		return false;
	const float s = h / mh;
	return place_model_asset(e, *a, x, gy - a->min[1] * s, z, s, yaw);
}
bool place_provider_model_centered(ModelProvider &p, world_editor::WorldEditor &e,
		const std::string &k, float x, float gy, float z, float scale, float yaw)
{
	auto a = p.fetch(k);
	if (!a)
		return false;
	auto off = rotated_center_offset(*a, scale, yaw);
	return place_model_asset(
			e, *a, x - off[0], gy - a->min[1] * scale, z - off[2], scale, yaw);
}
bool place_provider_model_height_centered(ModelProvider &p, world_editor::WorldEditor &e,
		const std::string &k, float x, float gy, float z, float h, float yaw)
{
	auto a = p.fetch(k);
	if (!a || h <= 0.0f)
		return false;
	const float mh = a->max[1] - a->min[1];
	if (mh <= 0.0f)
		return false;
	const float s = h / mh;
	auto off = rotated_center_offset(*a, s, yaw);
	return place_model_asset(e, *a, x - off[0], gy - a->min[1] * s, z - off[2], s, yaw);
}
}
