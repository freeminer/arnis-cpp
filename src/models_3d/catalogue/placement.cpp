#include "placement.h"

#include "../pipeline.h"
#include "../placement_executor.h"
#include "../../args.h"
#include "../../block_definitions.h"
#include "../../block_palette.h"
#include "../../coordinate_system/geographic/llbbox.h"
#include "../../coordinate_system/geographic/llpoint.h"
#include "../../coordinate_system/transformation.h"
#include "../../map_transformation/rotate/rotator.h"
#include "../../projection/projection_spec.h"
#include "../voxelize.h"
#include "gate.h"
#include "materials.h"
#include "../../osm_parser.h"
#include "../../net.h"
#include "../../../../fm_model_footprint.h"
#include "../../../../arnis_world_editor.h"
#include "../../../../../../util/hashing.h"

#include <nlohmann/json.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <limits>
#include <map>
#include <set>
#include <thread>
#include <unordered_map>
#include <unordered_set>

namespace arnis::models_3d::catalogue
{
namespace
{
using Key = std::pair<std::string, std::uint64_t>;
using json = nlohmann::json;

class JobDecisions
{
	std::optional<std::filesystem::path> directory_;

	std::optional<std::filesystem::path> path_for(std::string_view id) const
	{
		if (!directory_)
			return std::nullopt;
		const auto digest = hashing::sha256(id);
		static constexpr char hex[] = "0123456789abcdef";
		std::string name;
		name.reserve(24);
		for (std::size_t i = 0; i < std::min<std::size_t>(12, digest.size()); ++i) {
			const auto byte = static_cast<unsigned char>(digest[i]);
			name.push_back(hex[byte >> 4]);
			name.push_back(hex[byte & 15]);
		}
		if (name.size() != 24)
			return std::nullopt;
		return *directory_ / (name + ".json");
	}

public:
	JobDecisions()
	{
		if (net::prewarm())
			return;
		for (const char *variable : {"ARNIS_CATALOGUE_LIST", "ARNIS_BUILDING_ENTRIES"}) {
			const char *held = std::getenv(variable);
			if (held && *held) {
				directory_ =
						std::filesystem::path(held).parent_path() / "catalogue_models";
				return;
			}
		}
	}

	std::optional<bool> get(std::string_view id) const
	{
		const auto path = path_for(id);
		if (!path)
			return std::nullopt;
		for (int attempt = 0; attempt < 20; ++attempt) {
			std::error_code ec;
			if (std::filesystem::exists(*path, ec) && !ec) {
				std::ifstream input(*path, std::ios::binary);
				std::string raw((std::istreambuf_iterator<char>(input)), {});
				if (raw.size() <= 4096) {
					try {
						const auto decision = json::parse(raw);
						if (decision.is_object() &&
								decision.value("id", std::string{}) == id &&
								decision.contains("placed") &&
								decision["placed"].is_boolean())
							return decision["placed"].get<bool>();
					} catch (...) {
					}
				}
				if (attempt != 19)
					std::this_thread::sleep_for(std::chrono::milliseconds(10));
			} else {
				return std::nullopt;
			}
		}
		return std::nullopt;
	}

	bool settle(std::string_view id, bool placed, std::string_view why) const
	{
		const auto path = path_for(id);
		if (!path)
			return placed;
		if (const auto old = get(id))
			return *old;
		std::error_code ec;
		std::filesystem::create_directories(path->parent_path(), ec);
		if (ec)
			return placed;
		const json value{{"id", id}, {"placed", placed}, {"why", why}};
		const auto temporary =
				path->string() + "." +
				std::to_string(std::hash<std::thread::id>{}(std::this_thread::get_id())) +
				".tmp";
		{
			std::ofstream output(temporary, std::ios::binary | std::ios::trunc);
			if (!output)
				return placed;
			output << value.dump();
			if (!output)
				return placed;
		}
		std::filesystem::create_hard_link(temporary, *path, ec);
		std::error_code ignored;
		std::filesystem::remove(temporary, ignored);
		if (!ec)
			return placed;
		if (const auto old = get(id))
			return *old;
		// Some filesystems (notably a few network and sandboxed filesystems) do
		// not support hard links. Use an atomic directory claim there so separate
		// streamed pieces still agree on the first decision. The decision itself
		// is published by rename, so readers never observe a partially-written
		// JSON file.
		const auto claim = path->string() + ".claim";
		std::error_code claim_error;
		if (std::filesystem::create_directory(claim, claim_error)) {
			const auto fallback_temp = path->string() + ".claim.tmp";
			bool written = false;
			{
				std::ofstream output(fallback_temp, std::ios::binary | std::ios::trunc);
				if (output) {
					output << value.dump();
					written = bool(output);
				}
			}
			if (written) {
				std::error_code publish_error;
				std::filesystem::rename(fallback_temp, *path, publish_error);
				if (!publish_error) {
					std::filesystem::remove(claim, claim_error);
					return placed;
				}
			}
			std::filesystem::remove(fallback_temp, ignored);
			std::filesystem::remove(claim, claim_error);
		} else if (std::filesystem::exists(claim)) {
			// The owner may be writing the first decision now. Match the Rust
			// bounded wait and return its outcome if it becomes readable.
			for (int attempt = 0; attempt < 20; ++attempt) {
				if (const auto old = get(id))
					return *old;
				std::this_thread::sleep_for(std::chrono::milliseconds(10));
			}
		}
		return placed;
	}
};

struct PosHash
{
	std::size_t operator()(const std::array<int, 3> &p) const noexcept
	{
		std::size_t h = std::hash<int>{}(p[0]);
		for (const int v : {p[1], p[2]})
			h ^= std::hash<int>{}(v) + std::size_t(0x9e3779b9u) + (h << 6) + (h >> 2);
		return h;
	}
};

std::pair<int, int> anchor_at(double lat, double lon, const Args &args,
		const geographic::LLBBox &bbox,
		const coordinate_system::CoordTransformer &transformer,
		const cartesian::XZBBoxRect &before_rotation)
{
	const auto [px, pz] = transformer.transform_point_f64(geographic::LLPoint(lat, lon));
	const int x = args.projection == projection::ProjectionKind::Local
						  ? static_cast<int>(px)
						  : static_cast<int>(std::floor(px));
	const int z = args.projection == projection::ProjectionKind::Local
						  ? static_cast<int>(pz)
						  : static_cast<int>(std::floor(pz));
	const auto rotation_bbox = cartesian::XZBBox::rect_from_min_max(
			before_rotation.min().x, before_rotation.min().z, before_rotation.max().x,
			before_rotation.max().z);
	(void)bbox;
	return map_transformation::rotate::rotate_xz_point(
			x, z, args.rotation, rotation_bbox);
}

std::optional<double> blocks_per_metre(
		double lat, double lon, const coordinate_system::CoordTransformer &t)
{
	constexpr double step = 0.001;
	if (lat + step > 90.0 || lon + step > 180.0)
		return std::nullopt;
	const geographic::LLPoint here(lat, lon), east(lat, lon + step),
			north(lat + step, lon);
	const auto [x0, z0] = t.transform_point_f64(here);
	const auto [x1, unused_z] = t.transform_point_f64(east);
	const auto [unused_x, z1] = t.transform_point_f64(north);
	(void)unused_z;
	(void)unused_x;
	const auto [unused_north, east_m] = coordinate_system::geo_distance(here, east);
	const auto [north_m, unused_east] = coordinate_system::geo_distance(here, north);
	(void)unused_north;
	(void)unused_east;
	if (east_m <= 0.0 || north_m <= 0.0)
		return std::nullopt;
	return (std::abs(x1 - x0) / east_m + std::abs(z1 - z0) / north_m) * 0.5;
}

WorldTransform transform_for(
		const Entry &entry, const Args &args, int x, int z, float across)
{
	return WorldTransform::with_world_scale_xyz(0.0, 1.0, {0.0, 0.0, 0.0},
			{across, static_cast<float>(args.scale), across}, args.rotation,
			static_cast<float>(x), 0.0f, static_cast<float>(z));
}

std::vector<std::vector<std::array<double, 2>>> world_outline(
		const Entry &entry, const WorldTransform &transform)
{
	std::vector<std::vector<std::array<double, 2>>> out;
	for (const auto &ring : entry.outline) {
		auto &world = out.emplace_back();
		world.reserve(ring.size());
		for (const auto &point : ring) {
			const auto p = transform.apply(
					{static_cast<float>(point[0]), 0.0f, -static_cast<float>(point[1])});
			world.push_back({p[0], p[2]});
		}
	}
	return out;
}

bool intersects_area(
		const Entry &entry, const WorldTransform &t, const std::array<double, 4> &area)
{
	const auto &b = entry.bounds;
	const std::array<std::array<double, 2>, 4> corners{
			{{b[0], b[1]}, {b[3], b[1]}, {b[0], b[4]}, {b[3], b[4]}}};
	double min_x = std::numeric_limits<double>::max();
	double min_z = min_x;
	double max_x = std::numeric_limits<double>::lowest();
	double max_z = max_x;
	const auto add = [&](double e, double n) {
		const auto p = t.apply({static_cast<float>(e), 0.0f, -static_cast<float>(n)});
		min_x = std::min(min_x, double(p[0]));
		max_x = std::max(max_x, double(p[0]));
		min_z = std::min(min_z, double(p[2]));
		max_z = std::max(max_z, double(p[2]));
	};
	for (const auto &p : corners)
		add(p[0], p[1]);
	for (const auto &ring : entry.outline)
		for (const auto &p : ring)
			add(p[0], p[1]);
	return max_x >= area[0] && min_x <= area[2] && max_z >= area[1] && min_z <= area[3];
}

std::optional<std::pair<int, int>> element_anchor(const ProcessedElement &element)
{
	return model_element_anchor(element);
}

bool is_building(const ProcessedElement &element)
{
	const auto &tags = element.tags();
	return tags.contains("building") || tags.contains("building:part");
}

bool replaced_here(const Entry &entry, const WorldTransform &transform,
		const ProcessedElement &element)
{
	if (!element.is_node() && !is_building(element))
		return false;
	const auto anchor = element_anchor(element);
	if (!anchor)
		return false;
	constexpr double reach_m = 16.0;
	const auto &b = entry.bounds;
	double lo_x = std::numeric_limits<double>::max();
	double lo_z = lo_x;
	double hi_x = std::numeric_limits<double>::lowest();
	double hi_z = hi_x;
	for (const auto &corner :
			std::array<std::array<double, 2>, 4>{{{b[0] - reach_m, b[1] - reach_m},
					{b[3] + reach_m, b[1] - reach_m}, {b[0] - reach_m, b[4] + reach_m},
					{b[3] + reach_m, b[4] + reach_m}}}) {
		const auto p = transform.apply(
				{static_cast<float>(corner[0]), 0.0f, -static_cast<float>(corner[1])});
		lo_x = std::min(lo_x, double(p[0]));
		lo_z = std::min(lo_z, double(p[2]));
		hi_x = std::max(hi_x, double(p[0]));
		hi_z = std::max(hi_z, double(p[2]));
	}
	return anchor->first >= lo_x && anchor->first <= hi_x && anchor->second >= lo_z &&
		   anchor->second <= hi_z;
}

std::array<double, 4> world_area(const geographic::LLBBox &bbox, const Args &args,
		const coordinate_system::CoordTransformer &transformer,
		const cartesian::XZBBoxRect &before_rotation)
{
	std::array<double, 4> area{std::numeric_limits<double>::max(),
			std::numeric_limits<double>::max(), std::numeric_limits<double>::lowest(),
			std::numeric_limits<double>::lowest()};
	const auto &lo = bbox.min();
	const auto &hi = bbox.max();
	for (const auto &p : std::array<std::pair<double, double>, 4>{{{lo.lat(), lo.lng()},
				 {lo.lat(), hi.lng()}, {hi.lat(), lo.lng()}, {hi.lat(), hi.lng()}}}) {
		const auto [x, z] =
				anchor_at(p.first, p.second, args, bbox, transformer, before_rotation);
		area[0] = std::min(area[0], double(x));
		area[1] = std::min(area[1], double(z));
		area[2] = std::max(area[2], double(x));
		area[3] = std::max(area[3], double(z));
	}
	return area;
}

bool fits(const std::vector<std::uint8_t> &bytes, const Entry &entry, Scale scale,
		std::string *why)
{
	const auto [lo, hi] = glb_vertex_bounds(bytes);
	const auto &b = entry.bounds;
	const std::array<float, 3> expected_lo{static_cast<float>(b[0]),
			static_cast<float>(b[2]), -static_cast<float>(b[4])};
	const std::array<float, 3> expected_hi{static_cast<float>(b[3]),
			static_cast<float>(b[5]), -static_cast<float>(b[1])};
	float over = 0.0f, under = 0.0f;
	for (std::size_t i = 0; i < 3; ++i) {
		over = std::max({over, expected_lo[i] - lo[i], hi[i] - expected_hi[i]});
		under = std::max({under, lo[i] - expected_lo[i], expected_hi[i] - hi[i]});
	}
	if (over > 3.0f) {
		if (why)
			*why = "it reaches too far past its indexed bounds";
		return false;
	}
	if (under > 3.0f) {
		if (why)
			*why = "its indexed bounds reach too far past the model";
		return false;
	}
	if (-static_cast<float>(b[2]) > 10.0f) {
		if (why)
			*why = "it reaches too far below its origin";
		return false;
	}
	const std::array<float, 3> spans{static_cast<float>(b[3] - b[0]) * scale.across,
			static_cast<float>(b[5] - std::min(b[2], 0.0)) * scale.up,
			static_cast<float>(b[4] - b[1]) * scale.across};
	if (std::any_of(spans.begin(), spans.end(), [&](float s) {
			return !std::isfinite(s) || s + 6.0f * scale.across > 1024.0f;
		})) {
		if (why)
			*why = "it is too big for the world";
		return false;
	}
	return true;
}

struct Converted
{
	std::vector<Voxel> voxels;
	Measures measures;
	std::vector<std::vector<std::array<double, 2>>> outline;
};

std::optional<Converted> convert(const std::vector<std::uint8_t> &bytes,
		const WorldTransform &transform, const Entry &entry, Scale scale,
		std::string *why)
{
	// Match Rust's per-model budget: the catalogue verdict and conversion scale
	// together, so larger world scales get the square increase in work allowance.
	const Work work = Work::at_scale(std::max(scale.across, scale.up));
	auto [raw, glb_materials] = voxelize_glb_materials(bytes, transform, &work);
	if (raw.empty()) {
		if (why)
			*why = "the model has no voxels";
		return std::nullopt;
	}
	std::vector<Material> kinds;
	kinds.reserve(glb_materials.size());
	for (const auto &material_data : glb_materials)
		kinds.push_back(
				material_data.name ? material(*material_data.name) : Material::unknown());
	std::vector<float> totals(kinds.size(), 0.0f);
	for (const auto &[position, votes] : raw) {
		(void)position;
		for (const auto &[i, weight] : votes)
			if (i < totals.size())
				totals[i] += weight;
	}
	std::optional<std::size_t> wall;
	for (std::size_t i = 0; i < kinds.size(); ++i)
		if (kinds[i].type == Material::Type::Block ||
				kinds[i].type == Material::Type::Paint)
			if (!wall || totals[i] > totals[*wall])
				wall = i;
	Converted result;
	result.measures.kind = entry.kind;
	result.measures.glass_in_model = false;
	for (std::size_t i = 0; i < kinds.size(); ++i)
		result.measures.glass_in_model |= kinds[i].is_glass() && totals[i] > 0.0f;
	std::vector<bool> glass;
	std::vector<bool> painted;
	glass.reserve(raw.size());
	painted.reserve(raw.size());
	result.voxels.reserve(raw.size());
	for (auto &[position, votes] : raw) {
		std::optional<std::size_t> pick;
		float best = -1.0f;
		for (const auto &[material_index, vote] : votes) {
			if (material_index >= kinds.size() ||
					kinds[material_index].type == Material::Type::Rim)
				continue;
			const auto weighted = vote * (kinds[material_index].is_glass() ? 1.5f : 1.0f);
			if (!pick || weighted > best ||
					(weighted == best && material_index < *pick)) {
				pick = material_index;
				best = weighted;
			}
		}
		if (!pick)
			pick = wall;
		Block block = block_definitions::STONE_BRICKS;
		if (pick) {
			const auto &gm = glb_materials[*pick];
			if (const auto mapped = kinds[*pick].block_for(gm.factor))
				block = *mapped;
			else {
				block = block_palette::closest_block(
						RGBTuple{gm.factor[0], gm.factor[1], gm.factor[2]});
				++result.measures.unmapped;
			}
		} else {
			++result.measures.unmapped;
		}
		const bool is_glass = pick && kinds[*pick].is_glass();
		result.measures.glass_blocks += is_glass;
		glass.push_back(is_glass);
		painted.push_back(!pick || kinds[*pick].is_paint());
		result.voxels.push_back({position, block});
	}
	std::vector<std::array<int, 3>> positions;
	positions.reserve(result.voxels.size());
	for (const auto &v : result.voxels)
		positions.push_back(v.position);
	result.outline = world_outline(entry, transform);
	std::unordered_map<std::array<int, 3>, std::size_t, PosHash> at;
	at.reserve(positions.size());
	std::map<std::pair<int, int>, int> tops;
	std::map<std::pair<int, int>, std::vector<int>> glass_rows;
	int low = std::numeric_limits<int>::max(), high = std::numeric_limits<int>::min();
	for (std::size_t i = 0; i < positions.size(); ++i) {
		at.emplace(positions[i], i);
		const auto &[x, y, z] = positions[i];
		low = std::min(low, y);
		high = std::max(high, y);
		auto [top, inserted] = tops.try_emplace({x, z}, y);
		if (!inserted)
			top->second = std::max(top->second, y);
		if (glass[i])
			glass_rows[{y, z}].push_back(x);
	}
	for (auto &[row, xs] : glass_rows) {
		(void)row;
		std::sort(xs.begin(), xs.end());
		xs.erase(std::unique(xs.begin(), xs.end()), xs.end());
	}
	constexpr std::array<std::pair<int, int>, 4> sides{
			{{1, 0}, {-1, 0}, {0, 1}, {0, -1}}};
	const auto front = [&](const std::array<int, 3> &p) {
		const auto top = tops.find({p[0], p[2]});
		if (top == tops.end() || top->second <= p[1])
			return false;
		return std::any_of(sides.begin(), sides.end(), [&](const auto &d) {
			return !at.contains({p[0] + d.first, p[1], p[2] + d.second});
		});
	};
	std::vector<bool> is_front(positions.size(), false);
	for (std::size_t i = 0; i < positions.size(); ++i)
		is_front[i] = front(positions[i]);
	std::map<std::uint16_t, std::size_t> wall_kinds;
	std::size_t wall_fronts = 0;
	for (std::size_t i = 0; i < positions.size(); ++i) {
		const auto &p = positions[i];
		if (!is_front[i])
			continue;
		++result.measures.fronts.cells;
		if (glass[i]) {
			++result.measures.fronts.glass;
			const bool wide = std::any_of(sides.begin(), sides.end(), [&](const auto &d) {
				const auto it = at.find({p[0] + d.first, p[1], p[2] + d.second});
				return it != at.end() && glass[it->second] && is_front[it->second];
			});
			result.measures.fronts.wide_glass += wide;
			continue;
		}
		++wall_fronts;
		++wall_kinds[result.voxels[i].block.id()];
		result.measures.fronts.painted += painted[i];
	}
	result.measures.fronts.columns = tops.size();
	result.measures.fronts.high_columns =
			std::count_if(tops.begin(), tops.end(), [&](const auto &item) {
				return 3 * (item.second - low + 1) > 2 * (high - low + 1);
			});
	result.measures.fronts.wall_kinds = std::count_if(wall_kinds.begin(),
			wall_kinds.end(),
			[&](const auto &item) { return item.second * 100 >= wall_fronts * 3; });
	for (const auto &[kind, count] : wall_kinds) {
		(void)kind;
		result.measures.fronts.top_wall =
				std::max(result.measures.fronts.top_wall, count);
	}
	const int reach_x = scale.across_blocks(4.0f);
	const int reach_y = scale.up_blocks(2.0f);
	for (std::size_t i = 0; i < positions.size(); ++i) {
		const auto &p = positions[i];
		if (glass[i] || tops.at({p[0], p[2]}) <= p[1])
			continue;
		const bool exposed = std::any_of(sides.begin(), sides.end(), [&](const auto &d) {
			return !at.contains({p[0] + d.first, p[1], p[2] + d.second});
		});
		if (!exposed)
			continue;
		++result.measures.wall_cells;
		bool lit = false;
		for (int dy = -reach_y; dy <= reach_y && !lit; ++dy)
			for (int dz = -reach_x; dz <= reach_x && !lit; ++dz) {
				const auto row = glass_rows.find({p[1] + dy, p[2] + dz});
				if (row == glass_rows.end())
					continue;
				const auto it = std::lower_bound(
						row->second.begin(), row->second.end(), p[0] - reach_x);
				lit = it != row->second.end() && *it <= p[0] + reach_x;
			}
		result.measures.lit_wall_cells += lit;
	}
	result.measures.height = static_cast<std::size_t>(high - low + 1);
	if (!check(positions, result.outline, result.measures, scale, why))
		return std::nullopt;
	return result;
}

} // namespace

PrescanResult prescan(const std::vector<ProcessedElement> &elements, const Args &args,
		const geographic::LLBBox &bbox, Client &client,
		const std::vector<Key> &already_suppressed)
{
	if (elements.empty())
		return {};
	std::string error;
	auto index = load_seed_index(&error);
	if (!index) {
		if (!error.empty())
			std::cout << "    Catalogue not used: " << error << '\n';
		return {};
	}
	const auto [transformer, before_rotation] =
			projection::ProjectionSpec::from_args(args).transformer(bbox);
	const auto area = world_area(bbox, args, transformer, before_rotation);
	std::set<Key> present;
	for (const auto &element : elements)
		present.emplace(std::string(element.kind()), element.id());
	JobDecisions decisions;
	std::unordered_set<std::string> retried;
	for (int attempt = 0; attempt < 2; ++attempt) {
		PrescanResult result;
		std::vector<std::string> considered;
		std::set<Key> claimed(already_suppressed.begin(), already_suppressed.end());
		for (const auto &entry : index->models) {
			if (decisions.get(entry.id) == false)
				continue;
			bool candidate = false, blocked = false;
			for (const auto &key : entry.replaced) {
				if (present.contains(key))
					candidate = true;
				if (claimed.contains(key))
					blocked = true;
			}
			if (!candidate || blocked)
				continue;
			const auto [x, z] = anchor_at(
					entry.lat, entry.lon, args, bbox, transformer, before_rotation);
			if (std::uint32_t(std::max(std::abs(x), std::abs(z))) > (1u << 23))
				continue;
			const auto across = blocks_per_metre(entry.lat, entry.lon, transformer);
			if (!across || !std::isfinite(*across) || *across <= 0.0)
				continue;
			auto transform =
					transform_for(entry, args, x, z, static_cast<float>(*across));
			if (!intersects_area(entry, transform, area))
				continue;
			considered.push_back(entry.id);
			const Scale scale{
					static_cast<float>(*across), static_cast<float>(args.scale)};
			std::string reason;
			auto fetched = client.fetch(entry);
			if (!fetched.bytes) {
				if (fetched.miss && fetched.miss->kind != MissKind::Offline &&
						fetched.miss->kind != MissKind::HostDown &&
						fetched.miss->kind != MissKind::OutOfTime)
					std::cout << "    Left out catalogue model \"" << shown(entry.title)
							  << "\": " << fetched.miss->message << '\n';
				continue;
			}
			std::optional<Converted> converted;
			try {
				if (!fits(*fetched.bytes, entry, scale, &reason)) {
					std::cout << "    Left out catalogue model \"" << shown(entry.title)
							  << "\": " << reason << '\n';
					continue;
				}
				converted = convert(*fetched.bytes, transform, entry, scale, &reason);
			} catch (const std::bad_alloc &) {
				throw;
			} catch (const std::exception &error) {
				reason = error.what();
			} catch (...) {
				reason = "it could not be converted";
			}
			if (!converted) {
				if (!reason.empty())
					std::cout << "    Left out catalogue model \"" << shown(entry.title)
							  << "\": " << reason << '\n';
				continue;
			}
			std::array<int, 4> footprint{std::numeric_limits<int>::max(),
					std::numeric_limits<int>::max(), std::numeric_limits<int>::min(),
					std::numeric_limits<int>::min()};
			for (const auto &voxel : converted->voxels) {
				footprint[0] = std::min(footprint[0], voxel.position[0]);
				footprint[1] = std::min(footprint[1], voxel.position[2]);
				footprint[2] = std::max(footprint[2], voxel.position[0]);
				footprint[3] = std::max(footprint[3], voxel.position[2]);
			}
			const auto outline = world_outline(entry, transform);
			for (const auto &element : elements) {
				const Key key{std::string(element.kind()), element.id()};
				const bool listed =
						std::find(entry.replaced.begin(), entry.replaced.end(), key) !=
						entry.replaced.end();
				if (claimed.contains(key) || !is_building(element))
					continue;
				bool hide = listed && replaced_here(entry, transform, element);
				if (!hide)
					if (const auto at = element_anchor(element))
						hide = std::any_of(
								outline.begin(), outline.end(), [&](const auto &ring) {
									return ring.size() >= 3 &&
										   outline_contains(ring,
												   {double(at->first) + 0.5,
														   double(at->second) + 0.5});
								});
				if (hide) {
					claimed.insert(key);
					result.suppressed.push_back(key);
				}
			}
			result.placements.push_back({entry, std::move(converted->voxels), footprint});
		}
		std::unordered_set<std::string> placed;
		bool retry = false;
		for (const auto &placement : result.placements) {
			placed.insert(placement.entry.id);
			if (!decisions.settle(placement.entry.id, true, "placed"))
				retry |= retried.insert(placement.entry.id).second;
		}
		for (const auto &id : considered)
			if (!placed.contains(id))
				retry |= decisions.settle(id, false, "not built") &&
						 retried.insert(id).second;
		if (!retry || attempt == 1)
			return result;
	}
	return {};
}

std::vector<std::vector<std::pair<int, int>>> placement_regions(const PrescanResult &plan)
{
	std::vector<std::vector<std::pair<int, int>>> out;
	for (const auto &placement : plan.placements) {
		const auto &[x0, z0, x1, z1] = placement.footprint;
		out.push_back(region_keys_around(
				(x0 + x1) / 2, (z0 + z1) / 2, (std::max(x1 - x0, z1 - z0) / 2) + 1));
	}
	return out;
}

std::size_t place_catalogue_models(world_editor::WorldEditor &editor,
		const PrescanResult &plan, const std::vector<std::size_t> *indices)
{
	std::size_t placed = 0;
	const auto stamp = [&](const Placement &placement) {
		if (placement.voxels.empty())
			return;
		const auto [x0, z0, x1, z1] = placement.footprint;
		const int ground = lowest_ground_in_bbox(editor, x0, z0, x1, z1);
		auto voxels = placement.voxels;
		int min_y = voxels.front().position[1];
		for (const auto &v : voxels)
			min_y = std::min(min_y, v.position[1]);
		for (auto &v : voxels)
			v.position[1] += ground - min_y;
		if (place_model_voxels_grounded(editor, std::move(voxels), ground, true)) {
			++placed;
			std::cout << "    ImmersiveMap \"" << shown(placement.entry.title) << "\" ("
					  << license_name(placement.entry.license_url) << ") "
					  << shown(placement.entry.page) << '\n';
		}
	};
	if (indices) {
		for (const auto index : *indices)
			if (index < plan.placements.size())
				stamp(plan.placements[index]);
	} else {
		for (const auto &placement : plan.placements)
			stamp(placement);
	}
	return placed;
}
} // namespace arnis::models_3d::catalogue
