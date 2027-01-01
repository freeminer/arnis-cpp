#include "landmarks.h"
#include "args.h"
#include "assets_root.h"
#include "building_values.h"
#include "net.h"
#include "../../arnis_adapter.h"
#include "models_3d/pipeline.h"
#include "structures/schem_decoder.h"
#include "structures/elizabeth_tower.h"
#include "structures/hollywood_sign.h"
#include "structures/stonehenge.h"
#include "structures/colosseum.h"
#include "structures/brandenburger_tor.h"
#include "structures/elbphilharmonie.h"
#include "structures/sydney_opera_house.h"
#include "structures/reichstag.h"
#include "structures/september_11_memorial.h"
#include "element_processing/connected_blocks.h"
#include "element_processing/buildings.h"
#include "element_processing/way_segments.h"
#include "ground_decoration.h"
#include "unicode_text.h"
#include "world_editor/floor_state.h"
#include "projection/projection_spec.h"
#include "clipping.h"
#include "bresenham.h"
#include "../../fm_model_footprint.h"
#include "../../fm_entry_turn.h"
#include "models_3d/wikidata/wikidata_index.h"

#include <algorithm>
#include <array>
#include <charconv>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <exception>
#include <fstream>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <mutex>
#include <fstream>
#include <cstdlib>
#include <numeric>
#include <set>
#include <string_view>
#include <thread>
#include <tuple>
#include <unordered_map>
#include <unordered_set>

#include <nlohmann/json.hpp>
#include "../../../../util/hashing.h"

namespace arnis::landmarks
{

bool cut_allowed(int over, int height)
{
	return over <= 0 || (over <= 16 && static_cast<std::int64_t>(over) * 100 <=
											   static_cast<std::int64_t>(height) * 5);
}

int drawing_height(int height, double scale)
{
	if (!std::isfinite(scale) || scale <= 0.0)
		return std::max(height, 1);
	const auto layer = [scale](int y) {
		const double scaled = std::round(static_cast<double>(y) * scale);
		return static_cast<int>(
				std::clamp(scaled, static_cast<double>(std::numeric_limits<int>::min()),
						static_cast<double>(std::numeric_limits<int>::max())));
	};
	return std::max(layer(height), layer(height - 1) + 1);
}

int drawing_height_with_doors(
		int height, int ground_y, int top_y, int top_door, double scale)
{
	int result = drawing_height(height, scale);
	if (scale >= 1.0 || top_door == std::numeric_limits<int>::min())
		return result;
	const auto foot = [scale](int dy) {
		const auto offset = [scale](int y) {
			return static_cast<int>(std::lround(static_cast<double>(y) * scale));
		};
		return std::max(offset(dy), offset(dy - 1) + 1);
	};
	const int upper = top_door - ground_y;
	const int roof = top_y - ground_y;
	const int exposed = foot(upper - 1) + 2;
	const int covered = foot(std::min(upper, roof - 1) - 1) + 3;
	return std::max(result, std::max(exposed, covered));
}

int drawing_margin(int metres, double scale)
{
	if (!std::isfinite(scale) || scale <= 0.0)
		return 0;
	const double margin = std::ceil(static_cast<double>(metres) * std::min(scale, 1.0));
	return static_cast<int>(
			std::clamp(margin, static_cast<double>(std::numeric_limits<int>::min()),
					static_cast<double>(std::numeric_limits<int>::max())));
}

namespace
{
using Key = std::pair<std::string, std::uint64_t>;

bool falling_block_name(std::string_view name)
{
	return name == "anvil" || name == "chipped_anvil" || name == "damaged_anvil" ||
		   name == "sand" || name == "red_sand" || name == "gravel" ||
		   name.ends_with("_concrete_powder");
}

void say_entry_once(std::string key, std::string line)
{
	static std::mutex mutex;
	static std::uint64_t run = 0;
	static std::unordered_set<std::string> said;
	std::lock_guard lock(mutex);
	const auto current = net::run_number();
	if (run != current) {
		run = current;
		said.clear();
	}
	if (said.insert(std::move(key)).second)
		std::cout << line << '\n';
}

bool contains(const std::vector<Key> &keys, const Key &key)
{
	return std::find(keys.begin(), keys.end(), key) != keys.end();
}

std::string tag(const ProcessedElement &element, const char *name)
{
	auto it = element.tags().find(name);
	return it == element.tags().end() ? std::string{} : it->second;
}

std::string trim(std::string value)
{
	const auto [begin, end] = unicode_text::trim_whitespace(value);
	return value.substr(begin, end - begin);
}

std::vector<std::pair<int, int>> points(const ProcessedElement &element)
{
	std::vector<std::pair<int, int>> result;
	if (element.is_node())
		result.push_back({element.as_node().x, element.as_node().z});
	else if (element.is_way())
		for (const auto &node : element.as_way().nodes)
			result.push_back({node.x, node.z});
	else if (element.is_relation())
		for (const auto &member : element.as_relation().members) {
			if (!member.way)
				continue;
			for (const auto &node : member.way->nodes)
				result.push_back({node.x, node.z});
		}
	return result;
}

bool stands_on_a_roof(const tags_t &tags)
{
	if (tags.contains("building") || tags.contains("building:part"))
		return false;
	const auto kind = tags.get("man_made");
	if (kind == "mast" || kind == "antenna" || kind == "chimney")
		return true;
	if (!tags.contains("barrier"))
		return false;
	auto height = trim(tags.get("min_height"));
	if (height.empty())
		return false;
	if (height.back() == 'm')
		height.pop_back();
	height = trim(std::move(height));
	try {
		std::size_t parsed = 0;
		return std::stod(height, &parsed) > 0.0 && parsed == height.size();
	} catch (...) {
		return false;
	}
}

std::vector<std::pair<int, int>> whole_line(const ProcessedElement &element)
{
	const auto found = element.tags().find("arnis:whole_line");
	if (found != element.tags().end()) {
		std::vector<std::pair<int, int>> result;
		std::string_view text = found->second;
		bool valid = true;
		while (!text.empty()) {
			while (!text.empty() && text.front() == ' ')
				text.remove_prefix(1);
			if (text.empty())
				break;
			const auto end = text.find(' ');
			const auto token = text.substr(0, end);
			const auto comma = token.find(',');
			int x = 0, z = 0;
			if (comma == std::string_view::npos) {
				valid = false;
				break;
			}
			const auto [xp, xe] = std::from_chars(token.data(), token.data() + comma, x);
			const auto [zp, ze] = std::from_chars(
					token.data() + comma + 1, token.data() + token.size(), z);
			if (xe != std::errc{} || ze != std::errc{} || xp != token.data() + comma ||
					zp != token.data() + token.size()) {
				valid = false;
				break;
			}
			result.emplace_back(x, z);
			if (end == std::string_view::npos)
				break;
			text.remove_prefix(end + 1);
		}
		if (valid && !result.empty()) {
			if (result.size() > 1 && result.front() == result.back())
				result.pop_back();
			return result;
		}
	}
	auto result = points(element);
	if (result.size() > 1 && result.front() == result.back())
		result.pop_back();
	return result;
}

struct EntryGround
{
	std::optional<model_footprint::Area> area;
	std::set<std::pair<int, int>> walls;

	bool holds(const std::pair<int, int> &at) const
	{
		return walls.contains(at) || (area && area->holds(at.first + 0.5, at.second));
	}
};

std::vector<EntryGround> entry_grounds(const std::vector<const ProcessedElement *> &own)
{
	std::vector<EntryGround> result;
	for (const auto *element : own) {
		if (!element)
			continue;
		const auto rings = model_footprint::element_rings(*element);
		if (!rings)
			continue;
		const auto area = model_footprint::Area::of(*rings);
		if (!area)
			continue;
		EntryGround ground;
		ground.area = *area;
		for (const auto *ring : [&]() {
				 std::vector<const model_footprint::Ring *> all;
				 for (const auto &r : rings->outer)
					 all.push_back(&r);
				 for (const auto &r : rings->inner)
					 all.push_back(&r);
				 return all;
			 }()) {
			if (ring->size() < 2)
				continue;
			for (std::size_t i = 0; i < ring->size(); ++i) {
				const auto &a = (*ring)[i];
				const auto &b = (*ring)[(i + 1) % ring->size()];
				for (const auto &[x, unused_y, z] : bresenham::bresenham_line(
							 static_cast<int>(a.first), 0, static_cast<int>(a.second),
							 static_cast<int>(b.first), 0, static_cast<int>(b.second))) {
					(void)unused_y;
					ground.walls.emplace(x, z);
				}
			}
		}
		result.push_back(std::move(ground));
	}
	return result;
}

bool entry_element_modelled(const ProcessedElement &element)
{
	const auto qid = trim(tag(element, "wikidata"));
	return !qid.empty() && models_3d::lookup_wikidata(qid) != nullptr;
}

bool entry_relation_keeps_members_whole(const tags_t &tags)
{
	const bool water = tags.contains("water") || tags.get("natural") == "water" ||
					   tags.get("natural") == "bay" || tags.get("waterway") == "dock";
	const bool building_multipolygon =
			(tags.contains("building") || tags.contains("building:part")) &&
			tags.get("type") == "multipolygon";
	return water || building_multipolygon;
}

bool entry_way_touches_rect(
		const std::vector<ProcessedNode> &nodes, const cartesian::XZBBoxRect &rect)
{
	if (nodes.empty())
		return false;
	int min_x = nodes.front().x, max_x = min_x;
	int min_z = nodes.front().z, max_z = min_z;
	for (const auto &node : nodes) {
		min_x = std::min(min_x, node.x);
		max_x = std::max(max_x, node.x);
		min_z = std::min(min_z, node.z);
		max_z = std::max(max_z, node.z);
	}
	const auto min = rect.min();
	const auto max = rect.max();
	return max_x >= min.x && min_x <= max.x && max_z >= min.z && min_z <= max.z;
}

std::vector<ProcessedElement> entry_job_views(const std::vector<ProcessedElement> &local,
		const std::vector<ProcessedElement> &whole, const Args &args)
{
	if (!args.one_world_run || !args.one_world_run->unit)
		return local;
	const auto &job = args.one_world_run->unit->job;
	const cartesian::XZBBoxRect job_rect({job[0], job[1]}, {job[2], job[3]});
	const auto clip_rect =
			projection::ProjectionSpec::from_args(args).clip_bbox(job_rect);
	const XZBBox clip(
			clip_rect.min().x, clip_rect.min().z, clip_rect.max().x, clip_rect.max().z);
	std::set<Key> held;
	for (const auto &element : whole)
		held.emplace(element.kind(), element.id());
	std::vector<ProcessedElement> views;
	for (const auto &element : whole) {
		if (element.is_node()) {
			const auto &node = element.as_node();
			if (job_rect.contains({node.x, node.z}))
				views.emplace_back(node);
			continue;
		}
		if (element.is_way()) {
			const auto &way = element.as_way();
			auto nodes = clipping::clip_way_to_bbox(way.nodes, clip);
			if (!nodes.empty() && entry_way_touches_rect(nodes, job_rect)) {
				auto view = way;
				view.nodes = std::move(nodes);
				views.emplace_back(std::move(view));
			}
			continue;
		}
		auto relation = element.as_relation();
		if (!entry_relation_keeps_members_whole(relation.tags)) {
			std::vector<ProcessedMember> members;
			members.reserve(relation.members.size());
			for (const auto &member : relation.members) {
				if (!member.way)
					continue;
				auto nodes = clipping::clip_way_to_bbox(member.way->nodes, clip);
				if (nodes.empty())
					continue;
				auto way = std::make_shared<ProcessedWay>(*member.way);
				way->nodes = std::move(nodes);
				members.emplace_back(std::move(way), member.role);
			}
			relation.members = std::move(members);
		}
		if (!relation.members.empty())
			views.emplace_back(std::move(relation));
	}
	for (const auto &element : local)
		if (!held.contains({std::string(element.kind()), element.id()}))
			views.push_back(element);
	return views;
}

std::pair<geographic::LLBBox, std::optional<std::filesystem::path>> entry_area_for(
		const WorldEditor &editor, const Args &args)
{
	const auto geo = editor.geographic_bounds();
	geographic::LLBBox area(geo[0], geo[2], geo[1], geo[3]);
	std::optional<std::filesystem::path> pinned;
	if (args.one_world_run && args.one_world_run->unit &&
			!args.one_world_run->unit->job_dir.empty()) {
		const auto &job = args.one_world_run->unit->job;
		try {
			const cartesian::XZBBoxRect rect({job[0], job[1]}, {job[2], job[3]});
			const projection::WebMercatorProjection projected(
					args.one_world_run->origin_lat, args.one_world_run->origin_lon,
					args.scale);
			area = projection::llbbox_for_rect(projected, rect);
			pinned = args.one_world_run->unit->job_dir / "building_entries";
		} catch (const std::exception &) {
			// Use the current piece's bounds if a malformed job cannot be projected.
		}
	}
	return {std::move(area), std::move(pinned)};
}

std::array<int, 4> entry_piece_bounds(const WorldEditor &editor, const Args &args)
{
	if (args.one_world_run && args.one_world_run->unit)
		return args.one_world_run->unit->rect;
	const auto [min_x, min_z] = editor.get_min_coords();
	const auto [max_x, max_z] = editor.get_max_coords();
	return {min_x, min_z, max_x, max_z};
}

bool replaceable(const ProcessedElement &element)
{
	const auto tags = element.tags();
	if (tags.find("building") != tags.end() || tags.find("building:part") != tags.end())
		return true;
	const auto leisure = tag(element, "leisure");
	return leisure == "stadium" || leisure == "pitch" || leisure == "track" ||
		   leisure == "sports_centre";
}

bool sanitize_entry_drawing(
		structures::SchemDocument &document, int ground_y, std::string &error)
{
	static constexpr std::array<std::string_view, 21> acting{"lava", "barrier", "bedrock",
			"tnt", "command_block", "structure_", "jigsaw", "spawner", "portal",
			"gateway", "piston", "infested_", "frogspawn", "turtle_egg", "sniffer_egg",
			"dried_ghast", "_cauldron", "dragon_egg", "respawn_anchor", "sculk", "vault"};
	static constexpr std::array<std::string_view, 8> acting_named{"fire", "soul_fire",
			"frosted_ice", "redstone_block", "redstone_torch", "redstone_wall_torch",
			"observer", "sponge"};
	static constexpr std::array<std::string_view, 13> aged{"wheat", "carrots", "potatoes",
			"beetroots", "nether_wart", "cocoa", "sweet_berry_bush", "melon_stem",
			"pumpkin_stem", "torchflower_crop", "pitcher_crop", "chorus_flower",
			"bamboo"};
	static constexpr std::array<std::string_view, 28> kept_states{"facing", "axis",
			"half", "type", "shape", "hinge", "open", "part", "rotation", "north", "east",
			"south", "west", "up", "down", "attachment", "face", "layers", "hanging",
			"persistent", "waterlogged", "vertical_direction", "thickness", "in_wall",
			"candles", "pickles", "flower_amount", "bites"};
	static constexpr std::array<std::string_view, 16> gives_way{"water", "short_grass",
			"tall_grass", "fern", "large_fern", "dead_bush", "vine", "glow_lichen",
			"seagrass", "tall_seagrass", "snow", "light", "structure_void",
			"nether_sprouts", "crimson_roots", "warped_roots"};
	const auto word = [](std::string_view value, std::size_t limit) {
		return !value.empty() && value.size() <= limit &&
			   std::all_of(value.begin(), value.end(), [](unsigned char ch) {
				   return (ch >= 'a' && ch <= 'z') || (ch >= '0' && ch <= '9') ||
						  ch == '_';
			   });
	};
	const auto is_one_of = [](std::string_view value, const auto &values) {
		return std::find(values.begin(), values.end(), value) != values.end();
	};
	const auto base_name = [](std::string_view raw) {
		if (raw.starts_with("minecraft:"))
			raw.remove_prefix(std::string_view("minecraft:").size());
		return raw.substr(0, raw.find('['));
	};
	for (auto &voxel : document.voxels) {
		if (voxel.resolved_block == block_definitions::AIR)
			continue;
		std::string_view name = voxel.block;
		if (name.starts_with("minecraft:"))
			name.remove_prefix(std::string_view("minecraft:").size());
		const auto open = name.find('[');
		const auto base = name.substr(0, open);
		if (!word(base, 64)) {
			error = "drawing has a malformed block name";
			return false;
		}
		std::unordered_map<std::string, std::string> explicit_states;
		if (open != std::string_view::npos) {
			if (name.back() != ']' ||
					name.find('[', open + 1) != std::string_view::npos) {
				error = "drawing has malformed block states";
				return false;
			}
			auto state_text = name.substr(open + 1, name.size() - open - 2);
			while (!state_text.empty()) {
				const auto comma = state_text.find(',');
				const auto part = state_text.substr(0, comma);
				const auto equals = part.find('=');
				if (equals == std::string_view::npos ||
						part.find('=', equals + 1) != std::string_view::npos ||
						!word(part.substr(0, equals), 32) ||
						!word(part.substr(equals + 1), 32) ||
						explicit_states.size() >= 16) {
					error = "drawing has malformed block states";
					return false;
				}
				const auto key = part.substr(0, equals);
				const auto value = part.substr(equals + 1);
				if ((key == "facing" && value != "up" && value != "down" &&
							!is_one_of(value, std::array<std::string_view, 4>{"north",
													  "east", "south", "west"})) ||
						(key == "axis" &&
								!is_one_of(value, std::array<std::string_view, 3>{
														  "x", "y", "z"}))) {
					error = "drawing has an unsupported directional state";
					return false;
				}
				if (key == "rotation") {
					unsigned rotation = 0;
					const auto [end, ec] = std::from_chars(
							value.data(), value.data() + value.size(), rotation);
					if (ec != std::errc{} || end != value.data() + value.size() ||
							rotation >= 16) {
						error = "drawing has an unsupported rotation state";
						return false;
					}
				}
				if (key == "shape" && value.starts_with("ascending_") &&
						!is_one_of(value.substr(std::string_view("ascending_").size()),
								std::array<std::string_view, 4>{
										"north", "east", "south", "west"})) {
					error = "drawing has an unsupported rail shape";
					return false;
				}
				explicit_states.emplace(std::string(key), std::string(value));
				if (comma == std::string_view::npos)
					break;
				state_text.remove_prefix(comma + 1);
			}
		}
		if (base == "air" || base == "cave_air" || base == "void_air")
			continue;
		const auto state = [&](std::string_view key) -> std::string_view {
			const auto found = explicit_states.find(std::string(key));
			return found == explicit_states.end() ? std::string_view{} : found->second;
		};
		if (std::any_of(acting.begin(), acting.end(),
					[&](auto family) {
						return base.find(family) != std::string_view::npos;
					}) ||
				is_one_of(base, acting_named) || is_one_of(base, aged) ||
				explicit_states.contains("orientation") ||
				(base == "water" && !state("level").empty() && state("level") != "0")) {
			error = "drawing contains an active or unsupported block";
			return false;
		}
		if (base == "light" && !state("level").empty()) {
			unsigned level = 0;
			const auto value = state("level");
			const auto [end, ec] =
					std::from_chars(value.data(), value.data() + value.size(), level);
			if (ec != std::errc{} || end != value.data() + value.size() || level > 15) {
				error = "drawing has an unsupported light level";
				return false;
			}
		}
		auto safe = voxel.state_properties();
		BlockProperties filtered;
		const bool is_light = base == "light";
		const bool is_water = base == "water";
		const bool lit_as_drawn = base.find("lamp") != std::string_view::npos ||
								  base.find("candle") != std::string_view::npos;
		for (const auto &[key, value] : safe) {
			if (is_light	   ? key == "level"
					: is_water ? key == "level" || is_one_of(key, kept_states)
							   : is_one_of(key, kept_states) ||
										 (key == "lit" && lit_as_drawn))
				filtered.emplace(key, value);
		}
		const bool wet_by_default = base == "sea_pickle" || base.ends_with("coral") ||
									base.find("coral_") != std::string_view::npos;
		const bool coral_block = base.ends_with("coral_block");
		if (filtered.contains("waterlogged") || (wet_by_default && !coral_block))
			filtered["waterlogged"] = "false";
		const bool lit_by_default = base.ends_with("campfire") ||
									(base.starts_with("redstone_") &&
											base.find("torch") != std::string_view::npos);
		if (!lit_as_drawn && (filtered.contains("lit") || lit_by_default))
			filtered["lit"] = "false";
		if (base.ends_with("_leaves"))
			filtered["persistent"] = "true";
		voxel.properties = BlockWithProperties::intern_properties(std::move(filtered));
	}
	std::map<std::tuple<int, int, int>, std::size_t> at;
	std::map<std::pair<int, int>, int> lowest;
	for (std::size_t i = 0; i < document.voxels.size(); ++i) {
		const auto &voxel = document.voxels[i];
		if (voxel.resolved_block == block_definitions::AIR)
			continue;
		at.emplace(std::tuple{voxel.x, voxel.y, voxel.z}, i);
		auto [it, inserted] = lowest.emplace(std::pair{voxel.x, voxel.z}, voxel.y);
		if (!inserted)
			it->second = std::min(it->second, voxel.y);
	}
	for (const auto &voxel : document.voxels) {
		if (voxel.resolved_block == block_definitions::AIR)
			continue;
		const auto name = base_name(voxel.block);
		if (!falling_block_name(name))
			continue;
		const auto below = at.find(std::tuple{voxel.x, voxel.y - 1, voxel.z});
		const bool held =
				below != at.end() &&
				!is_one_of(base_name(document.voxels[below->second].block), gives_way);
		const bool borne =
				lowest.at({voxel.x, voxel.z}) == voxel.y && voxel.y <= ground_y;
		if (!held && !borne) {
			error = std::string(name) + " in drawing would fall";
			return false;
		}
	}
	return true;
}

std::shared_ptr<const structures::SchemDocument> load_entry_drawing_document(
		const std::filesystem::path &file)
{
	std::ifstream input(file, std::ios::binary);
	if (!input)
		throw std::runtime_error("unable to open entry drawing");
	std::vector<std::uint8_t> bytes((std::istreambuf_iterator<char>(input)), {});
	structures::SchemDecodeOptions options;
	options.include_entities = false;
	options.max_dimension = 512;
	options.max_side = 512;
	options.max_height = 384;
	options.max_uncompressed_bytes = 32 * 1024 * 1024;
	return std::make_shared<const structures::SchemDocument>(
			structures::decode_sponge_schem(bytes, options));
}

bool entry_drawing_block_supported(const std::string &name, std::string &error)
{
	const auto colon = name.find(':');
	if (colon != std::string::npos && name.substr(0, colon) != "minecraft") {
		error = "entry drawing names a non-Minecraft block: " + name;
		return false;
	}
	const auto base_start = colon == std::string::npos ? 0 : colon + 1;
	const auto state = name.find('[', base_start);
	const auto base = name.substr(base_start, state - base_start);
	const auto word = [](std::string_view value, std::size_t limit) {
		return !value.empty() && value.size() <= limit &&
			   std::all_of(value.begin(), value.end(), [](unsigned char ch) {
				   return (ch >= 'a' && ch <= 'z') || (ch >= '0' && ch <= '9') ||
						  ch == '_';
			   });
	};
	if (!word(base, 64)) {
		error = "entry drawing names a block in no form this build reads: " + name;
		return false;
	}
	std::unordered_map<std::string_view, std::string_view> states;
	std::size_t state_count = 0;
	if (state != std::string::npos) {
		if (name.back() != ']' || name.find('[', state + 1) != std::string::npos) {
			error = "entry drawing has malformed block states: " + name;
			return false;
		}
		std::string_view rest(name.data() + state + 1, name.size() - state - 2);
		while (!rest.empty()) {
			const auto comma = rest.find(',');
			const auto pair = rest.substr(0, comma);
			if (pair.empty()) {
				if (comma == std::string_view::npos)
					break;
				rest.remove_prefix(comma + 1);
				continue;
			}
			const auto equals = pair.find('=');
			if (equals == std::string_view::npos ||
					pair.find('=', equals + 1) != std::string_view::npos ||
					state_count >= 16 || !word(pair.substr(0, equals), 32) ||
					!word(pair.substr(equals + 1), 32)) {
				error = "entry drawing has malformed block states: " + name;
				return false;
			}
			++state_count;
			const auto key = pair.substr(0, equals);
			const auto value = pair.substr(equals + 1);
			const auto one_of = [](std::string_view item, auto values) {
				return std::find(values.begin(), values.end(), item) != values.end();
			};
			if ((key == "facing" && value != "up" && value != "down" &&
						!one_of(value, std::array<std::string_view, 4>{"north", "east",
											   "south", "west"})) ||
					(key == "axis" && !one_of(value, std::array<std::string_view, 3>{
															 "x", "y", "z"}))) {
				error = "entry drawing has an unsupported directional state: " + name;
				return false;
			}
			if (key == "rotation") {
				unsigned rotation = 0;
				const auto [end, ec] = std::from_chars(
						value.data(), value.data() + value.size(), rotation);
				if (ec != std::errc{} || end != value.data() + value.size() ||
						rotation >= 16) {
					error = "entry drawing has an unsupported rotation state: " + name;
					return false;
				}
			}
			if (key == "shape" && value.starts_with("ascending_") &&
					!one_of(value.substr(10), std::array<std::string_view, 4>{"north",
													  "east", "south", "west"})) {
				error = "entry drawing has an unsupported rail shape: " + name;
				return false;
			}
			states.emplace(pair.substr(0, equals), pair.substr(equals + 1));
			if (comma == std::string_view::npos)
				break;
			rest.remove_prefix(comma + 1);
		}
	}
	const auto has_state = [&](std::string_view key) {
		return states.find(key) != states.end();
	};
	static constexpr std::array<std::string_view, 21> acting{"lava", "barrier", "bedrock",
			"tnt", "command_block", "structure_", "jigsaw", "spawner", "portal",
			"gateway", "piston", "infested_", "frogspawn", "turtle_egg", "sniffer_egg",
			"dried_ghast", "_cauldron", "dragon_egg", "respawn_anchor", "sculk", "vault"};
	static constexpr std::array<std::string_view, 8> acting_named{"fire", "soul_fire",
			"frosted_ice", "redstone_block", "redstone_torch", "redstone_wall_torch",
			"observer", "sponge"};
	static constexpr std::array<std::string_view, 13> aged{"wheat", "carrots", "potatoes",
			"beetroots", "nether_wart", "cocoa", "sweet_berry_bush", "melon_stem",
			"pumpkin_stem", "torchflower_crop", "pitcher_crop", "chorus_flower",
			"bamboo"};
	const auto has_family = [&](const auto &families) {
		return std::any_of(families.begin(), families.end(),
				[&](auto family) { return base.find(family) != std::string::npos; });
	};
	const auto water_level = states.find("level");
	if (has_family(acting) || has_family(aged) ||
			std::find(acting_named.begin(), acting_named.end(), base) !=
					acting_named.end() ||
			has_state("orientation") ||
			(base == "water" && water_level != states.end() &&
					water_level->second != "0")) {
		error = "entry drawing names an active or unsupported block: " + name;
		return false;
	}
	if (base == "light" && water_level != states.end()) {
		unsigned level = 0;
		const auto [end, ec] = std::from_chars(water_level->second.data(),
				water_level->second.data() + water_level->second.size(), level);
		if (ec != std::errc{} ||
				end != water_level->second.data() + water_level->second.size() ||
				level > 15) {
			error = "entry drawing names a block in no form this build reads: " + name;
			return false;
		}
	}
	if (base == "air" || base == "cave_air" || base == "void_air")
		return true;
	if (structures::resolve_schem_block(name) == block_definitions::AIR) {
		error = "entry lists a block absent from the native block map: " + name;
		return false;
	}
	return true;
}

bool entry_drawing_listing_supported(
		const building_values::EntryDrawing &drawing, std::string &error)
{
	for (const auto &name : drawing.blocks) {
		if (entry_drawing_block_supported(name, error))
			continue;
		return false;
	}
	return true;
}

bool entry_drawing_blocks_supported(const structures::SchemDocument &document,
		const building_values::EntryDrawing &drawing, std::string &error)
{
	if (!entry_drawing_listing_supported(drawing, error))
		return false;
	std::unordered_set<std::string> checked;
	for (const auto &voxel : document.voxels) {
		if (voxel.resolved_block != block_definitions::AIR ||
				!checked.insert(voxel.block).second ||
				entry_drawing_block_supported(voxel.block, error))
			continue;
		return false;
	}
	return true;
}

std::optional<std::filesystem::path> entry_decisions_dir()
{
	if (net::prewarm())
		return std::nullopt;
	for (const char *variable : {"ARNIS_CATALOGUE_LIST", "ARNIS_BUILDING_ENTRIES"}) {
		const char *held = std::getenv(variable);
		if (held && *held)
			return std::filesystem::path(held).parent_path() / "catalogue_models";
	}
	return std::nullopt;
}

std::optional<std::filesystem::path> entry_decision_path(
		std::string_view id, const std::filesystem::path *override_dir = nullptr)
{
	const auto directory = override_dir ? override_dir : nullptr;
	const auto fallback =
			directory ? std::optional<std::filesystem::path>{} : entry_decisions_dir();
	if (!directory && !fallback)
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
	return (directory ? *directory : *fallback) / (name + ".json");
}

std::optional<bool> read_entry_decision(
		std::string_view id, const std::filesystem::path *decision_dir = nullptr)
{
	const auto path = entry_decision_path(id, decision_dir);
	if (!path)
		return std::nullopt;
	for (int attempt = 0; attempt < 20; ++attempt) {
		std::error_code ec;
		const auto size = std::filesystem::file_size(*path, ec);
		if (!ec && size <= 4096) {
			std::ifstream input(*path, std::ios::binary);
			nlohmann::json value;
			try {
				input >> value;
				if (value.is_object() && value.value("id", std::string{}) == id &&
						value.contains("placed") && value["placed"].is_boolean())
					return value["placed"].get<bool>();
			} catch (...) {
			}
		}
		if (attempt != 19 && !ec)
			std::this_thread::sleep_for(std::chrono::milliseconds(10));
	}
	return std::nullopt;
}

std::optional<int> read_entry_base(
		std::string_view id, const std::filesystem::path *decision_dir = nullptr)
{
	const auto path = entry_decision_path(id, decision_dir);
	if (!path)
		return std::nullopt;
	for (int attempt = 0; attempt < 20; ++attempt) {
		std::ifstream input(*path, std::ios::binary);
		if (input) {
			try {
				nlohmann::json value;
				input >> value;
				if (value.is_object() && value.value("id", std::string{}) == id) {
					// Rust's shared Decisions format calls this field `base`; accept
					// the older C++ spelling too so an in-flight job can be resumed.
					for (const auto key : {"base", "base_y"})
						if (value.contains(key) && value[key].is_number_integer())
							return value[key].get<int>();
					return std::nullopt;
				}
				if (value.is_object() && value.value("id", std::string{}) == id)
					return std::nullopt;
			} catch (...) {
			}
		}
		if (attempt != 19)
			std::this_thread::sleep_for(std::chrono::milliseconds(10));
	}
	return std::nullopt;
}

bool settle_entry_decision(std::string_view id, bool placed, std::string_view why,
		std::optional<int> base_y = std::nullopt,
		const std::filesystem::path *decision_dir = nullptr)
{
	if (const auto decision = read_entry_decision(id, decision_dir))
		return *decision;
	const auto path = entry_decision_path(id, decision_dir);
	if (!path)
		return placed;
	std::error_code ec;
	std::filesystem::create_directories(path->parent_path(), ec);
	if (ec)
		return placed;
	nlohmann::json decision{{"id", id}, {"placed", placed}, {"why", why}};
	if (base_y)
		decision["base"] = *base_y;
	const auto temp =
			path->string() + "." +
			std::to_string(std::hash<std::thread::id>{}(std::this_thread::get_id())) +
			".tmp";
	{
		std::ofstream output(temp, std::ios::binary | std::ios::trunc);
		if (!output)
			return placed;
		output << decision.dump();
		if (!output)
			return placed;
	}
	std::filesystem::create_hard_link(temp, *path, ec);
	std::error_code remove_error;
	std::filesystem::remove(temp, remove_error);
	if (!ec)
		return placed;
	if (const auto existing = read_entry_decision(id, decision_dir))
		return *existing;
	// Hard links are unavailable on some filesystems. Claim the decision
	// atomically with a directory and publish the completed JSON with rename;
	// this preserves first-writer-wins across streamed pieces without exposing
	// an incomplete decision file to readers.
	const auto claim = path->string() + ".claim";
	std::error_code claim_error;
	if (std::filesystem::create_directory(claim, claim_error)) {
		const auto fallback_temp = path->string() + ".claim.tmp";
		bool written = false;
		{
			std::ofstream output(fallback_temp, std::ios::binary | std::ios::trunc);
			if (output) {
				output << decision.dump();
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
		std::filesystem::remove(fallback_temp, remove_error);
		std::filesystem::remove(claim, claim_error);
	} else if (std::filesystem::exists(claim)) {
		for (int attempt = 0; attempt < 20; ++attempt) {
			if (const auto existing = read_entry_decision(id, decision_dir))
				return *existing;
			std::this_thread::sleep_for(std::chrono::milliseconds(10));
		}
	}
	return placed;
}

std::pair<double, double> rotate(double x, double z, double degrees)
{
	constexpr double pi = 3.14159265358979323846;
	const double radians = degrees * pi / 180.0;
	const double cosine = std::cos(radians);
	const double sine = std::sin(radians);
	return {x * cosine - z * sine, x * sine + z * cosine};
}

struct TurnedEntrySchematic
{
	std::shared_ptr<const structures::PalettizedSchematic> schematic;
	int anchor_x = 0;
	int anchor_z = 0;
	std::shared_ptr<const struct EntryPlannedImage> planned_columns;
};

struct EntryClaimedCells
{
	int min_x = 0;
	int min_y = 0;
	int min_z = 0;
	std::size_t width = 0;
	std::size_t height = 0;
	std::size_t length = 0;
	std::vector<std::uint64_t> bits;

	bool claim(int x, int y, int z)
	{
		const auto local_x = static_cast<std::int64_t>(x) - min_x;
		const auto local_y = static_cast<std::int64_t>(y) - min_y;
		const auto local_z = static_cast<std::int64_t>(z) - min_z;
		if (local_x < 0 || local_y < 0 || local_z < 0 ||
				local_x >= static_cast<std::int64_t>(width) ||
				local_y >= static_cast<std::int64_t>(height) ||
				local_z >= static_cast<std::int64_t>(length))
			return true;
		const auto index = static_cast<std::size_t>(local_x) +
						   (static_cast<std::size_t>(local_z) +
								   static_cast<std::size_t>(local_y) * length) *
								   width;
		const auto mask = std::uint64_t{1} << (index % 64);
		auto &word = bits[index / 64];
		if (word & mask)
			return false;
		word |= mask;
		return true;
	}
};

struct EntryPlannedImage
{
	int min_x = 0;
	int min_z = 0;
	int width = 0;
	int length = 0;
	std::vector<std::pair<int, int>> cells;

	std::optional<std::pair<int, int>> get(int x, int z) const
	{
		const int local_x = x - min_x, local_z = z - min_z;
		if (local_x < 0 || local_z < 0 || local_x >= width || local_z >= length)
			return std::nullopt;
		return cells[static_cast<std::size_t>(local_x) +
					 static_cast<std::size_t>(local_z) * width];
	}
};

bool sturdy_impl(const WorldEditor &editor, Block block);

struct EntryTurnFrame
{
	int world_x = 0;
	int world_z = 0;
	int source_origin_x = 0;
	int source_origin_z = 0;
	int source_shift_x = 0;
	int source_shift_z = 0;
	std::size_t group_key = 0;
	std::size_t group_rank = 0;
	std::shared_ptr<EntryClaimedCells> claimed_cells;
};

std::optional<std::set<detail::EntryColumn>> entry_drawing_columns(
		const building_values::EntryDrawing &drawing)
{
	std::string error;
	const auto file = building_values::fetch_entry_drawing(drawing, &error);
	if (!file)
		return std::nullopt;
	try {
		const auto document = load_entry_drawing_document(*file);
		if (!document || document->width != drawing.size[0] ||
				document->height != drawing.size[1] ||
				document->length != drawing.size[2])
			return std::nullopt;
		std::set<detail::EntryColumn> columns;
		for (const auto &voxel : document->voxels) {
			if (voxel.resolved_block != block_definitions::AIR)
				columns.emplace(voxel.x - drawing.origin[0], voxel.z - drawing.origin[2]);
		}
		return columns;
	} catch (const std::exception &) {
		return std::nullopt;
	}
}

struct EntryColumnTurn
{
	int quarter = 0;
	double sine = 0.0;
	double slant = 0.0;
	int sign_steps = 0;
	const EntryPlannedImage *planned_columns = nullptr;

	std::pair<int, int> apply(int x, int z, int origin_x, int origin_z) const
	{
		if (planned_columns) {
			if (const auto found = planned_columns->get(x, z))
				return *found;
		}
		int a = x - origin_x;
		int b = z - origin_z;
		switch (quarter) {
		case 1: {
			const int old_a = a;
			a = -b;
			b = old_a;
			break;
		}
		case 2:
			a = -a;
			b = -b;
			break;
		case 3: {
			const int old_a = a;
			a = b;
			b = -old_a;
			break;
		}
		default:
			break;
		}
		const auto rounded_shift = [](double value) {
			return static_cast<int>(std::floor(value + 0.5 + 1e-9));
		};
		a += rounded_shift(slant * b);
		b += rounded_shift(sine * a);
		a += rounded_shift(slant * b);
		return {a, b};
	}
};

using EntryCell = std::tuple<int, int, int>;

bool entry_shape_block(std::string_view name)
{
	if (const auto colon = name.find(':'); colon != std::string_view::npos)
		name.remove_prefix(colon + 1);
	constexpr std::string_view suffixes[]{"_stairs", "_slab", "_pane", "_wall", "_fence",
			"_trapdoor", "_fence_gate", "_bars"};
	return name == "water" ||
		   std::any_of(std::begin(suffixes), std::end(suffixes),
				   [&](std::string_view suffix) { return name.ends_with(suffix); });
}

using EntryStairQuarters = std::array<bool, 4>;

std::optional<int> entry_facing_index(const BlockWithProperties::Properties &props)
{
	const auto facing = props.find("facing");
	if (facing == props.end())
		return std::nullopt;
	constexpr std::array<std::string_view, 4> sides{"north", "east", "south", "west"};
	for (int i = 0; i < 4; ++i)
		if (facing->second == sides[i])
			return i;
	return std::nullopt;
}

std::optional<EntryStairQuarters> entry_stair_quarters(
		const BlockWithProperties::Properties &props)
{
	const auto facing = entry_facing_index(props);
	if (!facing)
		return std::nullopt;
	const int f = *facing;
	const int left = (f + 3) % 4, right = f;
	const int back_left = (f + 2) % 4, back_right = (f + 1) % 4;
	const auto shape = props.find("shape");
	const std::string_view value = shape == props.end() ? std::string_view("straight")
														: std::string_view(shape->second);
	EntryStairQuarters full{};
	if (value == "outer_left")
		full[left] = true;
	else if (value == "outer_right")
		full[right] = true;
	else if (value == "inner_left")
		full[left] = full[right] = full[back_left] = true;
	else if (value == "inner_right")
		full[left] = full[right] = full[back_right] = true;
	else
		full[left] = full[right] = true;
	return full;
}

std::optional<std::pair<int, std::string_view>> entry_faced_stair(
		const EntryStairQuarters &full)
{
	const int count = static_cast<int>(std::count(full.begin(), full.end(), true));
	if (count == 1) {
		for (int q = 0; q < 4; ++q)
			if (full[q])
				return std::pair{(q + 1) % 4, std::string_view("outer_left")};
	} else if (count == 2) {
		for (int f = 0; f < 4; ++f)
			if (full[f] && full[(f + 3) % 4])
				return std::pair{f, std::string_view("straight")};
	} else if (count == 3) {
		for (int q = 0; q < 4; ++q)
			if (!full[q])
				return std::pair{(q + 3) % 4, std::string_view("inner_left")};
	}
	return std::nullopt;
}

std::pair<double, double> entry_way_up(const EntryStairQuarters &full)
{
	constexpr std::array<std::pair<double, double>, 4> ways{
			{{1.0, -1.0}, {1.0, 1.0}, {-1.0, 1.0}, {-1.0, -1.0}}};
	std::pair<double, double> out{0.0, 0.0};
	for (std::size_t i = 0; i < full.size(); ++i)
		if (full[i]) {
			out.first += ways[i].first;
			out.second += ways[i].second;
		}
	return out;
}

double entry_agree(std::pair<double, double> a, std::pair<double, double> b)
{
	const double length = std::hypot(a.first, a.second) * std::hypot(b.first, b.second);
	return length > 0.0 ? (a.first * b.first + a.second * b.second) / length : -1.0;
}

int entry_rank(const WorldEditor &editor, Block block, std::string_view name)
{
	if (name.ends_with("_door"))
		return 1;
	if (name == "water" || entry_shape_block(name))
		return 2;
	if (name == "glass" || name.ends_with("_stained_glass"))
		return 3;
	if (sturdy_impl(editor, block) || name == "pumpkin" || name == "carved_pumpkin" ||
			name == "jack_o_lantern" || name == "melon" || name.ends_with("shulker_box"))
		return 4;
	return 0;
}

struct EntryWish
{
	double walls = 0.0;
	double shift = 0.0;
	void add(double weight, double wanted)
	{
		walls += weight;
		shift += weight * wanted;
	}
};

int entry_round(double value)
{
	return static_cast<int>(std::floor(value + 0.5 + 1e-9));
}

std::pair<std::vector<int>, double> entry_plan_shifts(
		const std::vector<EntryWish> &wishes, const std::vector<double> &cut,
		const std::function<double(std::size_t)> &line)
{
	if (wishes.empty())
		return {};
	const auto mean = [&](std::size_t i) {
		return wishes[i].walls > 0.0 ? wishes[i].shift / wishes[i].walls : line(i);
	};
	const bool falls = wishes.size() > 1 && line(wishes.size() - 1) < line(0);
	std::vector<int> base(wishes.size());
	for (std::size_t i = 0; i < base.size(); ++i)
		base[i] = entry_round(mean(i));
	std::vector<std::array<std::size_t, 3>> came(base.size());
	std::array<double, 3> costs{};
	for (std::size_t i = 0; i < base.size(); ++i) {
		std::array<double, 3> next;
		next.fill(std::numeric_limits<double>::infinity());
		std::array<std::size_t, 3> from{};
		for (std::size_t k = 0; k < 3; ++k) {
			const int shift = base[i] + static_cast<int>(k) - 1;
			const double off = shift - mean(i);
			const double own = 0.6 * (wishes[i].walls + 1.0) * off * off;
			for (std::size_t j = 0; j < costs.size(); ++j) {
				const int step =
						i == 0 ? 0 : shift - base[i - 1] - static_cast<int>(j) + 1;
				const double through = step ? cut[i - 1] : 0.0;
				const bool back = step != 0 && ((step < 0) != falls);
				const int jump = std::max(std::abs(step) - 1, 0) + (back ? 1 : 0);
				const double total = costs[j] + own + through + 1e4 * jump;
				if (total < next[k] - 1e-9) {
					next[k] = total;
					from[k] = j;
				}
			}
		}
		costs = next;
		came[i] = from;
	}
	std::size_t k = 1;
	for (std::size_t i = 0; i < costs.size(); ++i)
		if (costs[i] < costs[k] - 1e-9)
			k = i;
	const double cost = costs[k];
	std::vector<int> shifts(base.size());
	for (std::size_t i = base.size(); i-- > 0;) {
		shifts[i] = base[i] + static_cast<int>(k) - 1;
		k = came[i][k];
	}
	return {std::move(shifts), cost};
}

std::pair<std::vector<int>, double> entry_plan_rhythm(
		std::size_t count, double slope, int low, const std::vector<double> &cut)
{
	if (count == 0)
		return {};
	const double half = static_cast<double>(count) / 2.0;
	std::vector<double> slopes{slope};
	for (int treads = 1; treads <= 9; ++treads) {
		const double rise = slope * treads;
		const double snapped =
				std::copysign(static_cast<double>(entry_round(std::abs(rise))), rise) /
				treads;
		if (std::abs(snapped - slope) * half <= 1.0) {
			slopes.insert(slopes.begin(), snapped);
			break;
		}
	}
	const double middle = static_cast<double>(low) + half;
	std::optional<std::tuple<double, std::vector<int>, double>> best;
	for (std::size_t even = 0; even < slopes.size(); ++even) {
		for (const double phase : {0.0, -0.125, 0.125, -0.25, 0.25, -0.375, 0.375}) {
			std::vector<int> shifts(count);
			for (std::size_t i = 0; i < count; ++i) {
				const double value =
						slope * middle +
						slopes[even] * (static_cast<double>(i) + low - middle) + phase;
				shifts[i] = entry_round(value);
			}
			double through = 0.0;
			for (std::size_t i = 0; i + 1 < count; ++i)
				if (shifts[i] != shifts[i + 1] && i < cut.size())
					through += cut[i];
			const double cost = (through + 1.0) * (1.0 + 0.3 * even);
			if (!best || cost < std::get<0>(*best) - 1e-9)
				best.emplace(cost, std::move(shifts), through);
		}
	}
	return best ? std::pair{std::move(std::get<1>(*best)), std::get<2>(*best)}
				: std::pair<std::vector<int>, double>{};
}

struct EntryTurnPlan
{
	EntryPlannedImage planned;
	int min_x = 0;
	int min_z = 0;
	int max_x = 0;
	int max_z = 0;
};

// Small, vertically continuous round shafts and drums keep their own plan in
// Rust's free-turn pipeline instead of being sheared one column at a time.
// Preserve exact quarter-turn-symmetric slices and carry them by the planned
// centre; this is deliberately conservative so ordinary building footprints
// continue to use the three-shear planner unchanged.
std::vector<std::pair<EntryCell, std::uint8_t>> preserve_entry_round_parts(
		const structures::PalettizedSchematic &source, EntryPlannedImage &planned,
		unsigned quarter, const WorldEditor &editor)
{
	if (source.width <= 0 || source.length <= 0 || quarter > 3)
		return {};
	using Column = std::pair<int, int>;
	using Centre = std::pair<int, int>; // doubled coordinates, so half-block centres work
	struct Slice
	{
		int y = 0;
		std::vector<Column> columns;
	};
	std::map<int, std::set<Column>> layers;
	std::map<EntryCell, std::uint8_t> slots;
	std::vector<int> ranks;
	ranks.reserve(source.palette.size());
	for (const auto &state : source.palette) {
		auto name = editor.block_name(state.block).value_or(std::string{});
		if (const auto colon = name.find(':'); colon != std::string::npos)
			name.erase(0, colon + 1);
		ranks.push_back(entry_rank(editor, state.block, name));
	}
	for (const auto &voxel : source.voxels) {
		if (voxel.palette_slot >= source.palette.size() ||
				source.palette[voxel.palette_slot].block == block_definitions::AIR ||
				voxel.x < 0 || voxel.x >= source.width || voxel.z < 0 ||
				voxel.z >= source.length)
			continue;
		layers[voxel.y].emplace(voxel.x, voxel.z);
		slots.insert_or_assign(EntryCell{voxel.x, voxel.y, voxel.z}, voxel.palette_slot);
	}
	std::map<Centre, std::vector<Slice>> runs;
	for (const auto &[y, occupied] : layers) {
		std::set<Column> unseen = occupied;
		while (!unseen.empty()) {
			std::vector<Column> todo{*unseen.begin()}, cells;
			unseen.erase(todo.back());
			while (!todo.empty()) {
				const auto [x, z] = todo.back();
				todo.pop_back();
				cells.emplace_back(x, z);
				for (int dz = -1; dz <= 1; ++dz)
					for (int dx = -1; dx <= 1; ++dx) {
						const Column near{x + dx, z + dz};
						if (const auto found = unseen.find(near); found != unseen.end()) {
							todo.push_back(near);
							unseen.erase(found);
						}
					}
			}
			if (cells.size() < 3)
				continue;
			int low_x = cells.front().first, high_x = low_x;
			int low_z = cells.front().second, high_z = low_z;
			for (const auto &[x, z] : cells) {
				low_x = std::min(low_x, x);
				high_x = std::max(high_x, x);
				low_z = std::min(low_z, z);
				high_z = std::max(high_z, z);
			}
			const int width = high_x - low_x + 1, length = high_z - low_z + 1;
			if (width != length || width > 64)
				continue;
			const Centre centre{low_x + high_x, low_z + high_z};
			std::set<Column> slice(cells.begin(), cells.end());
			const auto stays = [&](double sine, double cosine) {
				std::size_t both = 0, either = 0;
				const double middle = static_cast<double>(width - 1) / 2.0;
				for (int z = -1; z <= length; ++z)
					for (int x = -1; x <= width; ++x) {
						const double a = x - middle, b = z - middle;
						const Column to{
								entry_round(a * cosine - b * sine + middle) + low_x,
								entry_round(a * sine + b * cosine + middle) + low_z};
						const bool here = slice.contains({x + low_x, z + low_z});
						const bool there = slice.contains(to);
						both += here && there;
						either += here || there;
					}
				return static_cast<double>(both) / std::max<std::size_t>(either, 1);
			};
			const double quarter_stays = stays(1.0, 0.0);
			const double even_floor = width < 12 ? 0.9 : 0.8;
			const double diagonal = std::sqrt(0.5);
			const bool round = width <= 7 || stays(diagonal, diagonal) >= 0.84;
			if (quarter_stays >= even_floor && round)
				runs[centre].push_back({y, std::move(cells)});
		}
	}
	std::vector<std::pair<EntryCell, std::uint8_t>> supports;
	for (auto &[centre, slices] : runs) {
		std::sort(slices.begin(), slices.end(),
				[](const Slice &a, const Slice &b) { return a.y < b.y; });
		for (std::size_t begin = 0; begin < slices.size();) {
			std::size_t end = begin + 1;
			while (end < slices.size() && slices[end].y == slices[end - 1].y + 1)
				++end;
			if (end - begin >= 3) {
				const auto &bottom = slices[begin];
				if (bottom.y > 0) {
					for (const auto &[x, z] : bottom.columns) {
						const auto base = slots.find({x, bottom.y, z});
						const auto under = slots.find({x, bottom.y - 1, z});
						if (base != slots.end() && under != slots.end() &&
								base->second < ranks.size() &&
								under->second < ranks.size() &&
								ranks[base->second] >= 2 && ranks[under->second] >= 2)
							supports.emplace_back(
									EntryCell{x, bottom.y - 1, z}, under->second);
					}
				}
				for (std::size_t i = begin; i < end; ++i) {
					const auto &slice = slices[i];
					long long sum_x = 0, sum_z = 0;
					for (const auto &[x, z] : slice.columns) {
						const auto at = static_cast<std::size_t>(x) +
										static_cast<std::size_t>(z) * source.width;
						if (at < planned.cells.size()) {
							sum_x += planned.cells[at].first;
							sum_z += planned.cells[at].second;
						}
					}
					const long long count = static_cast<long long>(slice.columns.size());
					const int target_x = static_cast<int>(
							std::floor(static_cast<double>(sum_x) / count + 0.5));
					const int target_z = static_cast<int>(
							std::floor(static_cast<double>(sum_z) / count + 0.5));
					for (const auto &[x, z] : slice.columns) {
						const int rx2 = 2 * x - centre.first;
						const int rz2 = 2 * z - centre.second;
						int dx2 = rx2, dz2 = rz2;
						for (unsigned q = 0; q < quarter; ++q) {
							const int old = dx2;
							dx2 = -dz2;
							dz2 = old;
						}
						const auto at = static_cast<std::size_t>(x) +
										static_cast<std::size_t>(z) * source.width;
						if (at < planned.cells.size())
							planned.cells[at] = {target_x + entry_round(dx2 / 2.0),
									target_z + entry_round(dz2 / 2.0)};
					}
				}
			}
			begin = end;
		}
	}
	return supports;
}

EntryTurnPlan plan_entry_columns(const structures::PalettizedSchematic &source,
		int source_height, int ground_y, int origin_x, int origin_z, int shift_x,
		int shift_z, const EntryColumnTurn &turn, const WorldEditor &editor)
{
	const auto quarter = [&](int x, int z) {
		int a = x + shift_x - origin_x;
		int b = z + shift_z - origin_z;
		switch (turn.quarter) {
		case 1: {
			const int old = a;
			a = -b;
			b = old;
			break;
		}
		case 2:
			a = -a;
			b = -b;
			break;
		case 3: {
			const int old = a;
			a = b;
			b = -old;
			break;
		}
		default:
			break;
		}
		return std::pair{a, b};
	};
	std::array<std::pair<int, int>, 4> corners{quarter(0, 0),
			quarter(source.width - 1, 0), quarter(0, source.length - 1),
			quarter(source.width - 1, source.length - 1)};
	int q_min_x = corners[0].first, q_max_x = corners[0].first;
	int q_min_z = corners[0].second, q_max_z = corners[0].second;
	for (const auto &[x, z] : corners) {
		q_min_x = std::min(q_min_x, x);
		q_max_x = std::max(q_max_x, x);
		q_min_z = std::min(q_min_z, z);
		q_max_z = std::max(q_max_z, z);
	}
	const int width = q_max_x - q_min_x + 1;
	const int length = q_max_z - q_min_z + 1;
	if (width <= 0 || length <= 0 ||
			static_cast<std::uint64_t>(width) * static_cast<std::uint64_t>(length) >
					16'000'000)
		throw std::runtime_error("drawing is too large to plan its turn");
	const auto index = [width](int x, int z) {
		return static_cast<std::size_t>(x) + static_cast<std::size_t>(z) * width;
	};
	std::vector<std::string> names;
	names.reserve(source.palette.size());
	for (const auto &state : source.palette) {
		auto name = editor.block_name(state.block).value_or(std::string{});
		if (const auto colon = name.find(':'); colon != std::string::npos)
			name.erase(0, colon + 1);
		names.push_back(std::move(name));
	}
	const auto rank = [&](std::optional<std::uint8_t> slot) {
		return slot && *slot < source.palette.size()
					   ? entry_rank(editor, source.palette[*slot].block, names[*slot])
					   : 0;
	};
	std::map<EntryCell, std::uint8_t> cells;
	std::vector<std::uint8_t> drawn(static_cast<std::size_t>(width) * length, 0);
	for (const auto &voxel : source.voxels) {
		if (voxel.palette_slot >= source.palette.size() || voxel.x < 0 ||
				voxel.x >= source.width || voxel.z < 0 || voxel.z >= source.length ||
				voxel.y < 0 || voxel.y >= source_height ||
				source.palette[voxel.palette_slot].block == block_definitions::AIR)
			continue;
		const auto [a, b] = quarter(voxel.x, voxel.z);
		const int x = a - q_min_x, z = b - q_min_z;
		cells.insert_or_assign(EntryCell{x, voxel.y, z}, voxel.palette_slot);
		drawn[index(x, z)] = 1;
	}
	const auto get = [&](int x, int y, int z) -> std::optional<std::uint8_t> {
		if (x < 0 || z < 0 || x >= width || z >= length || y < 0 || y >= source_height)
			return std::nullopt;
		const auto found = cells.find({x, y, z});
		return found == cells.end() ? std::nullopt
									: std::optional<std::uint8_t>(found->second);
	};
	const int first_layer = std::clamp(ground_y, 0, std::max(0, source_height));
	std::array<std::vector<double>, 2> walls, cuts;
	for (auto &values : walls)
		values.assign(drawn.size(), 0.0);
	for (auto &values : cuts)
		values.assign(drawn.size(), 0.0);
	std::vector<std::uint8_t> open(drawn.size());
	std::vector<std::pair<int, int>> queue;
	const auto open_at = [&](int x, int z) {
		if (x < 0 || z < 0 || x >= width || z >= length)
			return true;
		return open[index(x, z)] != 0;
	};
	for (int y = first_layer; y < source_height; ++y) {
		std::fill(open.begin(), open.end(), 0);
		queue.clear();
		for (int x = 0; x < width; ++x) {
			queue.emplace_back(x, 0);
			queue.emplace_back(x, length - 1);
		}
		for (int z = 0; z < length; ++z) {
			queue.emplace_back(0, z);
			queue.emplace_back(width - 1, z);
		}
		while (!queue.empty()) {
			const auto [x, z] = queue.back();
			queue.pop_back();
			if (x < 0 || z < 0 || x >= width || z >= length || open[index(x, z)] ||
					get(x, y, z))
				continue;
			open[index(x, z)] = 1;
			queue.emplace_back(x + 1, z);
			queue.emplace_back(x - 1, z);
			queue.emplace_back(x, z + 1);
			queue.emplace_back(x, z - 1);
		}
		const auto arch = [&](int x, int z) {
			if (!open_at(x, z))
				return false;
			for (int above = y + 1; above <= y + 6; ++above)
				if (rank(get(x, above, z)) >= 1)
					return true;
			return false;
		};
		for (int z = 0; z < length; ++z) {
			for (int x = 0; x < width; ++x) {
				if (!drawn[index(x, z)])
					continue;
				const auto id = get(x, y, z);
				const int id_rank = rank(id);
				for (int axis = 0; axis < 2; ++axis) {
					const int dx = axis == 0 ? 1 : 0;
					const int dz = axis == 0 ? 0 : 1;
					const int nx = x + dx, nz = z + dz;
					const auto other = get(nx, y, nz);
					if (!id) {
						if (!other && arch(x, z) && arch(nx, nz))
							cuts[axis][index(x, z)] += 1.0;
						continue;
					}
					const bool faces = axis == 0 ? open_at(x, z + 1) || open_at(x, z - 1)
												 : open_at(x + 1, z) || open_at(x - 1, z);
					const int other_rank = rank(other);
					if (id_rank < 1 || !other || !faces)
						continue;
					walls[axis][index(x, z)] += 1.0;
					const bool sees = id_rank == 1 || id_rank == 3;
					const bool other_sees = other_rank == 1 || other_rank == 3;
					if (sees && other_sees)
						cuts[axis][index(x, z)] += 3.0;
					else if (id != other || id_rank < 4)
						cuts[axis][index(x, z)] += 0.1;
				}
			}
		}
	}
	const auto phases = std::array{0.0, -0.125, 0.125, -0.25, 0.25, -0.375, 0.375};
	const auto best = [&](const std::vector<EntryWish> &wishes,
							  const std::vector<double> &cut, const auto &line) {
		std::vector<int> planned;
		double cost = std::numeric_limits<double>::infinity();
		for (const double phase : phases) {
			auto moved = wishes;
			for (auto &wish : moved)
				wish.shift += phase * wish.walls;
			auto candidate = entry_plan_shifts(
					moved, cut, [&](std::size_t i) { return line(i) + phase; });
			if (candidate.second < cost - 1e-9) {
				cost = candidate.second;
				planned = std::move(candidate.first);
			}
		}
		return planned;
	};
	const auto through = [&](const std::vector<int> &shifts,
								 const std::vector<double> &cut) {
		double total = 0.0;
		for (std::size_t i = 0; i + 1 < shifts.size() && i < cut.size(); ++i)
			if (shifts[i] != shifts[i + 1])
				total += cut[i];
		return total;
	};
	const auto choose = [&](std::pair<std::vector<int>, double> even,
								std::vector<int> planned,
								const std::vector<double> &cut) {
		return even.second <= 1.15 * through(planned, cut) + 1e-9 ? std::move(even.first)
																  : std::move(planned);
	};
	const int origin_q_x = -q_min_x, origin_q_z = -q_min_z;
	const auto first_line = [&](int z) { return turn.slant * (z - origin_q_z); };
	std::vector<EntryWish> wishes_first(length);
	std::vector<double> cuts_first(length);
	for (int z = 0; z < length; ++z)
		for (int x = 0; x < width; ++x) {
			const auto at_index = index(x, z);
			wishes_first[z].add(walls[1][at_index], first_line(z));
			cuts_first[z] += cuts[1][at_index];
		}
	const auto first_planned = best(wishes_first, cuts_first,
			[&](std::size_t z) { return first_line(static_cast<int>(z)); });
	const auto first =
			choose(entry_plan_rhythm(length, turn.slant, -origin_q_z, cuts_first),
					first_planned, cuts_first);
	const auto a1 = [&](int x, int z) { return x - origin_q_x + first[z]; };
	const auto ends = [&](const auto &f) {
		std::pair<int, int> out{
				std::numeric_limits<int>::max(), std::numeric_limits<int>::min()};
		for (int z = 0; z < length; ++z)
			for (int x = 0; x < width; ++x) {
				const int value = f(x, z);
				out.first = std::min(out.first, value);
				out.second = std::max(out.second, value);
			}
		return out;
	};
	const auto [low_a, high_a] = ends(a1);
	std::vector<EntryWish> wishes_second(static_cast<std::size_t>(high_a - low_a + 1));
	std::vector<double> cuts_second(wishes_second.size());
	const double cosine = std::sqrt(std::max(0.0, 1.0 - turn.sine * turn.sine));
	for (int z = 0; z < length; ++z)
		for (int x = 0; x < width; ++x) {
			const auto at_index = index(x, z);
			const auto i = static_cast<std::size_t>(a1(x, z) - low_a);
			const double exact_b =
					(x - origin_q_x) * turn.sine + (z - origin_q_z) * cosine;
			wishes_second[i].add(walls[0][at_index], exact_b - (z - origin_q_z));
			cuts_second[i] += cuts[0][at_index];
		}
	const auto second_planned = best(wishes_second, cuts_second,
			[&](std::size_t i) { return turn.sine * (static_cast<int>(i) + low_a); });
	const auto second =
			choose(entry_plan_rhythm(wishes_second.size(), turn.sine, low_a, cuts_second),
					second_planned, cuts_second);
	const auto b2 = [&](int x, int z) {
		return z - origin_q_z + second[static_cast<std::size_t>(a1(x, z) - low_a)];
	};
	const auto [low_b, high_b] = ends(b2);
	std::vector<EntryWish> wishes_third(static_cast<std::size_t>(high_b - low_b + 1));
	std::vector<double> cuts_third(wishes_third.size());
	for (int z = 0; z < length; ++z)
		for (int x = 0; x < width; ++x) {
			const auto at_index = index(x, z);
			const auto i = static_cast<std::size_t>(b2(x, z) - low_b);
			const double exact_a =
					(x - origin_q_x) * cosine - (z - origin_q_z) * turn.sine;
			wishes_third[i].add(walls[1][at_index], exact_a - a1(x, z));
			if (z + 1 < length && first[z] == first[z + 1])
				cuts_third[i] += cuts[1][at_index];
		}
	const auto third_planned = best(wishes_third, cuts_third,
			[&](std::size_t i) { return turn.slant * (static_cast<int>(i) + low_b); });
	const auto third =
			choose(entry_plan_rhythm(wishes_third.size(), turn.slant, low_b, cuts_third),
					third_planned, cuts_third);
	std::vector<std::pair<int, int>> image(drawn.size());
	EntryTurnPlan result;
	result.min_x = result.min_z = std::numeric_limits<int>::max();
	result.max_x = result.max_z = std::numeric_limits<int>::min();
	for (int z = 0; z < length; ++z)
		for (int x = 0; x < width; ++x) {
			const int b = b2(x, z);
			const std::pair<int, int> to{
					a1(x, z) + third[static_cast<std::size_t>(b - low_b)], b};
			image[index(x, z)] = to;
			result.min_x = std::min(result.min_x, to.first);
			result.max_x = std::max(result.max_x, to.first);
			result.min_z = std::min(result.min_z, to.second);
			result.max_z = std::max(result.max_z, to.second);
		}
	result.planned.min_x = shift_x;
	result.planned.min_z = shift_z;
	result.planned.width = source.width;
	result.planned.length = source.length;
	result.planned.cells.resize(static_cast<std::size_t>(source.width) * source.length);
	for (int z = 0; z < source.length; ++z)
		for (int x = 0; x < source.width; ++x) {
			const auto [a, b] = quarter(x, z);
			result.planned.cells[static_cast<std::size_t>(x) +
								 static_cast<std::size_t>(z) * source.width] =
					image[index(a - q_min_x, b - q_min_z)];
		}
	return result;
}

std::pair<int, int> entry_quarter_cell(
		int x, int z, int origin_x, int origin_z, int shift_x, int shift_z, int quarter)
{
	int a = x + shift_x - origin_x;
	int b = z + shift_z - origin_z;
	switch (quarter) {
	case 1: {
		const int old_a = a;
		a = -b;
		b = old_a;
		break;
	}
	case 2:
		a = -a;
		b = -b;
		break;
	case 3: {
		const int old_a = a;
		a = b;
		b = -old_a;
		break;
	}
	default:
		break;
	}
	return {a, b};
}

std::optional<EntryStairQuarters> entry_wanted_stair(const EntryCell &cell,
		const std::map<EntryCell, std::uint8_t> &cells,
		const std::vector<BlockWithProperties> &palette,
		const std::vector<std::string> &names, const WorldEditor &editor)
{
	const auto own = cells.find(cell);
	if (own == cells.end() || own->second >= palette.size())
		return std::nullopt;
	const auto own_properties = palette[own->second].properties
										? *palette[own->second].properties
										: BlockWithProperties::Properties{};
	const auto own_half = own_properties.find("half");
	const bool top = own_half != own_properties.end() && own_half->second == "top";
	const auto [x, y, z] = cell;
	constexpr std::array<std::pair<int, int>, 4> sides{
			{{0, -1}, {1, 0}, {0, 1}, {-1, 0}}};
	std::array<int, 4> strength{};
	for (std::size_t side = 0; side < sides.size(); ++side) {
		const auto [dx, dz] = sides[side];
		const auto neighbor = cells.find({x + dx, y, z + dz});
		if (neighbor == cells.end() || neighbor->second >= palette.size()) {
			strength[side] = -1;
			continue;
		}
		const auto slot = neighbor->second;
		const auto &name = names[slot];
		const auto props = palette[slot].properties ? *palette[slot].properties
													: BlockWithProperties::Properties{};
		if (name.ends_with("_stairs")) {
			const auto half = props.find("half");
			strength[side] =
					(half != props.end() && (half->second == "top") != top) ? 1 : 0;
		} else if (name.ends_with("_slab")) {
			const auto type = props.find("type");
			strength[side] =
					type != props.end() && (type->second == "double" ||
												   (type->second == "top" && !top) ||
												   (type->second == "bottom" && top))
							? 1
							: -1;
		} else {
			strength[side] = entry_rank(editor, palette[slot].block, name) >= 3 ? 1 : -1;
		}
	}
	const int total = std::accumulate(strength.begin(), strength.end(), 0);
	EntryStairQuarters full{};
	for (std::size_t q = 0; q < full.size(); ++q) {
		const int near = strength[q] + strength[(q + 1) % 4];
		const int far = strength[(q + 2) % 4] + strength[(q + 3) % 4];
		full[q] = near > far || (near == far && total > 0);
	}
	return entry_faced_stair(full) ? std::optional<EntryStairQuarters>(full)
								   : std::nullopt;
}

std::set<EntryCell> mark_entry_following_stairs(
		const structures::PalettizedSchematic &source,
		const structures::PalettizedSchematic &turned, int origin_x, int origin_z,
		int shift_x, int shift_z, const EntryColumnTurn &turn, const WorldEditor &editor)
{
	std::vector<std::string> names;
	names.reserve(turned.palette.size());
	for (const auto &state : turned.palette) {
		auto name = editor.block_name(state.block).value_or(std::string{});
		if (const auto colon = name.find(':'); colon != std::string::npos)
			name.erase(0, colon + 1);
		names.push_back(std::move(name));
	}
	std::map<EntryCell, std::uint8_t> cells;
	for (const auto &voxel : source.voxels) {
		if (voxel.palette_slot >= turned.palette.size() ||
				turned.palette[voxel.palette_slot].block == block_definitions::AIR)
			continue;
		const auto [x, z] = entry_quarter_cell(
				voxel.x, voxel.z, origin_x, origin_z, shift_x, shift_z, turn.quarter);
		cells.insert_or_assign(EntryCell{x, voxel.y, z}, voxel.palette_slot);
	}
	std::set<EntryCell> follows;
	for (const auto &[cell, slot] : cells) {
		if (!names[slot].ends_with("_stairs"))
			continue;
		const auto state = turned.palette[slot].properties
								   ? *turned.palette[slot].properties
								   : BlockWithProperties::Properties{};
		const auto drawn = entry_stair_quarters(state);
		const auto slope = entry_wanted_stair(cell, cells, turned.palette, names, editor);
		if (!drawn || !slope ||
				entry_agree(entry_way_up(*drawn), entry_way_up(*slope)) <= 0.7)
			continue;
		follows.insert(cell);
	}
	return follows;
}

std::pair<double, double> entry_exact_turn(
		double x, double z, int origin_x, int origin_z, const EntryColumnTurn &turn)
{
	double a = x - origin_x;
	double b = z - origin_z;
	switch (turn.quarter) {
	case 1: {
		const double old_a = a;
		a = -b;
		b = old_a;
		break;
	}
	case 2:
		a = -a;
		b = -b;
		break;
	case 3: {
		const double old_a = a;
		a = b;
		b = -old_a;
		break;
	}
	default:
		break;
	}
	const double cosine = std::sqrt(std::max(0.0, 1.0 - turn.sine * turn.sine));
	return {a * cosine - b * turn.sine, a * turn.sine + b * cosine};
}

std::vector<std::pair<int, int>> entry_seam_between(int x1, int z1, int x2, int z2,
		std::pair<double, double> true_start, std::pair<double, double> true_end)
{
	const int dx = x2 - x1, dz = z2 - z1;
	if (std::abs(dx) == 1 && std::abs(dz) == 1) {
		const std::pair<int, int> first{x1, z2}, second{x2, z1};
		const std::pair midpoint{(true_start.first + true_end.first) * 0.5,
				(true_start.second + true_end.second) * 0.5};
		const auto distance = [&](const auto &point) {
			const double x = point.first - midpoint.first;
			const double z = point.second - midpoint.second;
			return x * x + z * z;
		};
		return {distance(second) < distance(first) ? second : first};
	}
	const double ax = true_start.first, az = true_start.second;
	const double bx = true_end.first, bz = true_end.second;
	const double vx = bx - ax, vz = bz - az;
	const double length_sq = std::max(1e-9, vx * vx + vz * vz);
	const auto distance = [&](std::pair<int, int> point) {
		const double px = point.first - ax, pz = point.second - az;
		const double t = std::clamp((px * vx + pz * vz) / length_sq, 0.0, 1.0);
		const double ex = px - t * vx, ez = pz - t * vz;
		return ex * ex + ez * ez;
	};
	std::vector<std::pair<int, int>> path;
	int x = x1, z = z1;
	while (x != x2 || z != z2) {
		const std::pair<int, int> across{
				x + (x2 - x == 0 ? 0 : (x2 - x) / std::abs(x2 - x)), z};
		const std::pair<int, int> down{
				x, z + (z2 - z == 0 ? 0 : (z2 - z) / std::abs(z2 - z))};
		if (across == std::pair{x, z})
			std::tie(x, z) = down;
		else if (down == std::pair{x, z})
			std::tie(x, z) = across;
		else if (distance(down) < distance(across) - 1e-9)
			std::tie(x, z) = down;
		else
			std::tie(x, z) = across;
		if (x != x2 || z != z2)
			path.emplace_back(x, z);
	}
	return path;
}

void seal_entry_schematics(const structures::PalettizedSchematic &source,
		structures::PalettizedSchematic &turned, int source_height, int origin_x,
		int origin_z, int shift_x, int shift_z, const EntryColumnTurn &turn, int min_x,
		int min_z, const WorldEditor &editor)
{
	std::vector<std::string> names;
	names.reserve(source.palette.size());
	for (const auto &state : source.palette) {
		auto name = editor.block_name(state.block).value_or(std::string{});
		if (const auto colon = name.find(':'); colon != std::string::npos)
			name.erase(0, colon + 1);
		names.push_back(std::move(name));
	}
	const auto rank = [&](std::uint8_t slot) {
		return slot < source.palette.size()
					   ? entry_rank(editor, source.palette[slot].block, names[slot])
					   : 0;
	};
	std::map<EntryCell, std::uint8_t> original, cells;
	std::set<std::pair<int, int>> columns;
	std::map<EntryCell, EntryCell> image;
	for (const auto &voxel : source.voxels) {
		if (voxel.palette_slot >= source.palette.size() ||
				source.palette[voxel.palette_slot].block == block_definitions::AIR)
			continue;
		const EntryCell from{voxel.x, voxel.y, voxel.z};
		original.insert_or_assign(from, voxel.palette_slot);
		columns.emplace(voxel.x, voxel.z);
		const auto [x, z] =
				turn.apply(voxel.x + shift_x, voxel.z + shift_z, origin_x, origin_z);
		image.insert_or_assign(from, EntryCell{x - min_x, voxel.y, z - min_z});
	}
	for (const auto &voxel : turned.voxels)
		if (voxel.palette_slot < turned.palette.size() &&
				turned.palette[voxel.palette_slot].block != block_definitions::AIR)
			cells.insert_or_assign(
					EntryCell{voxel.x, voxel.y, voxel.z}, voxel.palette_slot);
	const auto at = [&](int x, int y, int z) -> std::optional<std::uint8_t> {
		const auto found = original.find({x, y, z});
		return found == original.end() ? std::nullopt
									   : std::optional<std::uint8_t>(found->second);
	};
	const auto rank_at = [&](int x, int y, int z) {
		const auto slot = at(x, y, z);
		return slot ? rank(*slot) : 0;
	};
	const auto output_rank = [&](const EntryCell &cell) {
		const auto found = cells.find(cell);
		if (found == cells.end() || found->second >= turned.palette.size())
			return 0;
		const auto slot = found->second;
		return entry_rank(editor, turned.palette[slot].block, names[slot]);
	};
	std::set<EntryCell> door_ways;
	for (const auto &[cell, slot] : original) {
		if (!names[slot].ends_with("_door"))
			continue;
		const auto props = turned.palette[slot].properties
								   ? *turned.palette[slot].properties
								   : BlockWithProperties::Properties{};
		const auto half = props.find("half");
		if (half != props.end() && half->second != "lower")
			continue;
		const auto facing = props.find("facing");
		const std::string_view direction =
				facing == props.end() ? "north" : std::string_view(facing->second);
		std::pair<int, int> side = direction == "east"	  ? std::pair{1, 0}
								   : direction == "south" ? std::pair{0, 1}
								   : direction == "west"  ? std::pair{-1, 0}
														  : std::pair{0, -1};
		const EntryCell source_door{
				std::get<0>(cell), std::get<1>(cell), std::get<2>(cell)};
		const auto mapped = image.find(source_door);
		if (mapped == image.end())
			continue;
		const auto [x, y, z] = mapped->second;
		door_ways.insert({x + side.first, y, z + side.second});
		door_ways.insert({x + side.first, y + 1, z + side.second});
	}
	const int height = std::max(0, source_height);
	const auto fill_pair = [&](std::pair<int, int> one, std::pair<int, int> two, int y,
								   int up, bool edge) {
		const auto first = at(one.first, y, one.second);
		const auto second = at(two.first, y + up, two.second);
		if (!first || !second)
			return;
		const auto low = rank(*first), high = rank(*second);
		if (!edge) {
			if (std::min(low, high) < 1 || std::max(low, high) <= 1)
				return;
		} else {
			if (std::min(low, high) < 2)
				return;
			const bool joined = up == 1 ? std::max(rank_at(one.first, y + 1, one.second),
												  rank_at(two.first, y, two.second)) >= 1
										: std::max(rank_at(one.first, y, two.second),
												  rank_at(two.first, y, one.second)) >= 1;
			if (joined)
				return;
		}
		const auto from = image.find({one.first, y, one.second});
		const auto to = image.find({two.first, y + up, two.second});
		if (from == image.end() || to == image.end())
			return;
		const auto [fx, fy, fz] = from->second;
		const auto [tx, ty, tz] = to->second;
		(void)ty;
		const int da = std::abs(tx - fx), db = std::abs(tz - fz);
		if (!edge && da == 1 && db == 1 &&
				(output_rank({fx, fy, tz}) >= 1 || output_rank({tx, fy, fz}) >= 1))
			return;
		const bool plain = up == 1 && std::min(low, high) >= 3;
		if (edge ? (std::max(da, db) < 2 && !(plain && da + db == 2)) : da + db < 2)
			return;
		const auto chosen = low >= high || up == 1 ? *first : *second;
		const auto true_start = entry_exact_turn(
				one.first + shift_x, one.second + shift_z, origin_x, origin_z, turn);
		const auto true_end = entry_exact_turn(
				two.first + shift_x, two.second + shift_z, origin_x, origin_z, turn);
		for (const auto &[x, z] : entry_seam_between(fx, fz, tx, tz,
					 {true_start.first - min_x, true_start.second - min_z},
					 {true_end.first - min_x, true_end.second - min_z})) {
			const EntryCell here{x, fy, z};
			if (edge) {
				const EntryCell above{x, fy + up, z};
				const auto occupied_above = cells.find(above);
				if (occupied_above != cells.end() &&
						entry_rank(editor, turned.palette[occupied_above->second].block,
								names[occupied_above->second]) >= 1)
					continue;
			}
			if (!edge && door_ways.contains(here))
				continue;
			const auto occupied = cells.find(here);
			if (occupied == cells.end() ||
					turned.palette[occupied->second].block == block_definitions::LIGHT ||
					names[occupied->second] == "light")
				cells.insert_or_assign(here, chosen);
		}
	};
	for (const auto &[x, z] : columns) {
		for (const auto &[dx, dz] : {std::pair{1, 0}, std::pair{0, 1}}) {
			if (!columns.contains({x + dx, z + dz}))
				continue;
			const std::pair<int, int> one{x, z}, two{x + dx, z + dz};
			for (int y = 0; y < height; ++y)
				fill_pair(one, two, y, 0, false);
		}
		for (const auto &[dx, dz, up] : {std::tuple{1, 1, 0}, std::tuple{1, -1, 0},
					 std::tuple{1, 0, 1}, std::tuple{-1, 0, 1}, std::tuple{0, 1, 1},
					 std::tuple{0, -1, 1}}) {
			if (!columns.contains({x + dx, z + dz}))
				continue;
			const std::pair<int, int> one{x, z}, two{x + dx, z + dz};
			for (int y = 0; y < height - up; ++y)
				fill_pair(one, two, y, up, true);
		}
	}
	turned.voxels.clear();
	turned.voxels.reserve(cells.size());
	for (const auto &[cell, slot] : cells) {
		const auto [x, y, z] = cell;
		turned.voxels.push_back({static_cast<std::int16_t>(x),
				static_cast<std::int16_t>(y), static_cast<std::int16_t>(z), slot});
	}
}

void step_entry_doors_out(
		structures::PalettizedSchematic &schematic, const WorldEditor &editor)
{
	if (schematic.palette.empty() || schematic.voxels.empty())
		return;
	std::vector<std::string> names;
	names.reserve(schematic.palette.size());
	for (const auto &state : schematic.palette) {
		auto name = editor.block_name(state.block).value_or(std::string{});
		if (const auto colon = name.find(':'); colon != std::string::npos)
			name.erase(0, colon + 1);
		names.push_back(std::move(name));
	}
	const auto properties =
			[&](std::uint8_t slot) -> const BlockWithProperties::Properties & {
		static const BlockWithProperties::Properties empty;
		const auto &state = schematic.palette[slot];
		return state.properties ? *state.properties : empty;
	};
	std::map<EntryCell, std::uint8_t> cells;
	for (const auto &voxel : schematic.voxels) {
		if (voxel.palette_slot >= schematic.palette.size() ||
				schematic.palette[voxel.palette_slot].block == block_definitions::AIR)
			continue;
		cells.insert_or_assign(EntryCell{voxel.x, voxel.y, voxel.z}, voxel.palette_slot);
	}
	const auto cell_name = [&](const EntryCell &cell) -> std::string_view {
		const auto found = cells.find(cell);
		return found == cells.end() ? std::string_view{} : names[found->second];
	};
	const auto is_door = [&](const EntryCell &cell) {
		if (cell_name(cell).ends_with("_door"))
			return true;
		const auto found = cells.find(cell);
		if (found == cells.end())
			return false;
		return properties(found->second).contains("hinge");
	};
	const auto rank = [&](const EntryCell &cell) -> int {
		const auto found = cells.find(cell);
		if (found == cells.end())
			return 0;
		const auto slot = found->second;
		if (is_door(cell))
			return 1;
		if (names[slot] == "glass" || names[slot].ends_with("_stained_glass"))
			return 3;
		const auto &state_properties = properties(slot);
		const auto type = state_properties.find("type");
		const bool slab = type != state_properties.end() &&
						  (type->second == "bottom" || type->second == "top" ||
								  type->second == "double");
		const bool stair = state_properties.contains("shape") &&
						   state_properties.contains("facing") &&
						   state_properties.contains("half");
		const bool connected_shape =
				state_properties.contains("north") || state_properties.contains("east") ||
				state_properties.contains("south") || state_properties.contains("west");
		if (entry_shape_block(names[slot]) ||
				schematic.palette[slot].block == block_definitions::WATER || slab ||
				stair || connected_shape)
			return 2;
		return sturdy_impl(editor, schematic.palette[slot].block) ? 4 : 0;
	};
	const auto is_free = [&](const EntryCell &cell) {
		const auto found = cells.find(cell);
		return found == cells.end() ||
			   schematic.palette[found->second].block == block_definitions::LIGHT ||
			   names[found->second] == "light";
	};
	const auto support_leaf = [&](const EntryCell &from, const EntryCell &to) {
		const auto [from_x, y, from_z] = from;
		const auto [to_x, to_y, to_z] = to;
		if (y <= 0 || to_y != y)
			return;
		const EntryCell below{to_x, y - 1, to_z};
		if (!is_free(below))
			return;
		const auto floor = cells.find({from_x, y - 1, from_z});
		if (floor != cells.end() && rank({from_x, y - 1, from_z}) == 4 &&
				!falling_block_name(names[floor->second]))
			cells.insert_or_assign(below, floor->second);
	};
	const auto lower_door = [&](const EntryCell &cell) {
		if (!is_door(cell))
			return false;
		const auto &props = properties(cells.at(cell));
		const auto half = props.find("half");
		return half == props.end() || half->second == "lower";
	};
	const auto facing = [&](const EntryCell &cell) {
		const auto &props = properties(cells.at(cell));
		const auto it = props.find("facing");
		const auto value = it == props.end() ? std::string_view("north")
											 : std::string_view(it->second);
		if (value == "east")
			return std::pair{1, 0};
		if (value == "south")
			return std::pair{0, 1};
		if (value == "west")
			return std::pair{-1, 0};
		return std::pair{0, -1};
	};
	std::vector<EntryCell> doors;
	for (const auto &[cell, slot] : cells) {
		(void)slot;
		if (lower_door(cell))
			doors.push_back(cell);
	}
	std::set<EntryCell> done;
	for (const auto &door : doors) {
		if (done.contains(door))
			continue;
		const auto [x, y, z] = door;
		const auto [dx, dz] = facing(door);
		const EntryCell front{x + dx, y, z + dz};
		const EntryCell front_top{x + dx, y + 1, z + dz};
		if (rank(front) < 2 && rank(front_top) < 2)
			continue;
		const std::pair<int, int> side = dx == 0 ? std::pair{1, 0} : std::pair{0, 1};
		std::vector<EntryCell> leaves{door};
		for (const int direction : {-1, 1}) {
			const EntryCell beside{
					x + direction * side.first, y, z + direction * side.second};
			if (lower_door(beside) && facing(beside) == std::pair{dx, dz})
				leaves.push_back(beside);
		}
		const auto can_step_out = [&](const EntryCell &leaf) {
			const auto [lx, ly, lz] = leaf;
			for (const int half : {0, 1}) {
				const EntryCell here{lx, ly + half, lz};
				if (!is_door(here))
					continue;
				if (rank({lx + dx, ly + half, lz + dz}) < 2 ||
						rank({lx + 2 * dx, ly + half, lz + 2 * dz}) >= 2)
					return false;
			}
			return true;
		};
		if (!std::all_of(leaves.begin(), leaves.end(), can_step_out))
			continue;
		for (const auto &leaf : leaves) {
			const auto [lx, ly, lz] = leaf;
			support_leaf(leaf, EntryCell{lx + dx, ly, lz + dz});
			for (const int half : {0, 1}) {
				const EntryCell here{lx, ly + half, lz};
				const auto door_block = cells.find(here);
				if (door_block == cells.end() || !is_door(here))
					continue;
				const EntryCell before{lx + dx, ly + half, lz + dz};
				const auto step = cells.find(before);
				if (step == cells.end())
					continue;
				const auto door_slot = door_block->second;
				const auto step_slot = step->second;
				cells.insert_or_assign(here, step_slot);
				cells.insert_or_assign(before, door_slot);
			}
			done.insert(leaf);
		}
	}
	int max_y = 0;
	for (const auto &[cell, slot] : cells) {
		(void)slot;
		max_y = std::max(max_y, std::get<1>(cell));
	}
	const auto still_joined = [&](const EntryCell &step) {
		const auto [x, y, z] = step;
		constexpr std::array<std::pair<int, int>, 4> sides{
				{{1, 0}, {-1, 0}, {0, 1}, {0, -1}}};
		std::vector<EntryCell> adjacent;
		for (const auto &[dx, dz] : sides) {
			const EntryCell next{x + dx, y, z + dz};
			if (rank(next) >= 1)
				adjacent.push_back(next);
		}
		if (adjacent.size() < 2)
			return true;
		std::set<EntryCell> seen{adjacent.front()};
		std::vector<EntryCell> todo{adjacent.front()};
		while (!todo.empty()) {
			const auto [cx, cy, cz] = todo.back();
			todo.pop_back();
			for (const auto &[dx, dz] : sides) {
				const EntryCell next{cx + dx, cy, cz + dz};
				if (std::abs(std::get<0>(next) - x) > 2 ||
						std::abs(std::get<2>(next) - z) > 2 || rank(next) < 1 ||
						!seen.insert(next).second)
					continue;
				todo.push_back(next);
			}
		}
		return std::all_of(adjacent.begin(), adjacent.end(),
				[&](const auto &cell) { return seen.contains(cell); });
	};
	std::vector<EntryCell> current_doors;
	for (const auto &[cell, slot] : cells) {
		(void)slot;
		if (lower_door(cell))
			current_doors.push_back(cell);
	}
	for (const auto &door : current_doors) {
		const auto [x, y, z] = door;
		const auto [dx, dz] = facing(door);
		std::vector<EntryCell> steps;
		for (const int half : {0, 1}) {
			if (y + half > max_y)
				continue;
			const EntryCell step{x + dx, y + half, z + dz};
			if (rank(step) >= 2)
				steps.push_back(step);
		}
		if (steps.empty())
			continue;
		const std::array<std::pair<int, int>, 2> sides =
				dx == 0 ? std::array<std::pair<int, int>, 2>{{{1, 0}, {-1, 0}}}
						: std::array<std::pair<int, int>, 2>{{{0, 1}, {0, -1}}};
		std::map<EntryCell, std::optional<std::uint8_t>> plan;
		for (const auto &step : steps) {
			const auto [sx, sy, sz] = step;
			for (const auto &[side_x, side_z] : sides) {
				const EntryCell beyond{sx + side_x, sy, sz + side_z};
				const EntryCell neighbor{x + side_x, sy, z + side_z};
				if (rank(beyond) >= 1 && rank(neighbor) < 1) {
					const auto block = cells.find(step);
					if (block != cells.end())
						plan.insert_or_assign(neighbor, block->second);
				}
			}
			plan.insert_or_assign(step, std::nullopt);
		}
		const bool has_blocked_destination = std::any_of(plan.begin(), plan.end(),
				[&](const auto &move) { return move.second && !is_free(move.first); });
		if (has_blocked_destination)
			continue;
		std::map<EntryCell, std::optional<std::uint8_t>> before;
		for (const auto &[cell, block] : plan) {
			(void)block;
			const auto old = cells.find(cell);
			before.emplace(cell, old == cells.end()
										 ? std::nullopt
										 : std::optional<std::uint8_t>(old->second));
		}
		for (const auto &[cell, block] : plan) {
			if (block)
				cells.insert_or_assign(cell, *block);
			else
				cells.erase(cell);
		}
		if (!std::all_of(steps.begin(), steps.end(), still_joined)) {
			for (const auto &[cell, block] : before) {
				if (block)
					cells.insert_or_assign(cell, *block);
				else
					cells.erase(cell);
			}
		}
	}
	// Rust's open_doors(true): clear any remaining shaped block immediately
	// in front of a door and put it beside the opening when that cell is free.
	// Use a snapshot because moving a block can change the set of occupied cells.
	std::vector<EntryCell> doors_to_open;
	for (const auto &[cell, slot] : cells) {
		(void)slot;
		if (lower_door(cell))
			doors_to_open.push_back(cell);
	}
	for (const auto &door : doors_to_open) {
		if (!cells.contains(door))
			continue;
		const auto [x, y, z] = door;
		const auto [dx, dz] = facing(door);
		for (const int way : {1, -1}) {
			for (const int half : {0, 1}) {
				const EntryCell step{x + way * dx, y + half, z + way * dz};
				if (rank(step) < 2)
					continue;
				const auto found = cells.find(step);
				if (found == cells.end())
					continue;
				const auto slot = found->second;
				cells.erase(found);
				for (const int side : {1, -1}) {
					const int sx = side * dz, sz = side * dx;
					const EntryCell beside{x + sx, y + half, z + sz};
					const EntryCell next{
							std::get<0>(step) + sx, y + half, std::get<2>(step) + sz};
					const bool new_jamb = is_free(beside);
					if (new_jamb)
						cells.insert_or_assign(beside, slot);
					const EntryCell far{std::get<0>(next) + way * dx, y + half,
							std::get<2>(next) + way * dz};
					const EntryCell mate{x - sx, y + half, z - sz};
					const EntryCell ahead{std::get<0>(step) + way * dx, y + half,
							std::get<2>(step) + way * dz};
					const auto beside_block = cells.find(beside);
					const auto ahead_block = cells.find(ahead);
					const bool bends_back =
							entry_rank(editor, schematic.palette[slot].block,
									names[slot]) >= 3 &&
							beside_block != cells.end() && beside_block->second == slot &&
							ahead_block != cells.end() && ahead_block->second == slot &&
							is_door(mate) && facing(mate) == std::pair{dx, dz};
					if (((new_jamb && rank(far) >= 2) || bends_back) && is_free(next) &&
							!falling_block_name(names[slot]) && !still_joined(step))
						cells.insert_or_assign(next, slot);
				}
			}
		}
	}
	schematic.voxels.clear();
	schematic.voxels.reserve(cells.size());
	for (const auto &[cell, slot] : cells) {
		const auto [x, y, z] = cell;
		schematic.voxels.push_back({static_cast<std::int16_t>(x),
				static_cast<std::int16_t>(y), static_cast<std::int16_t>(z), slot});
	}
}

void pair_entry_doors(const structures::PalettizedSchematic &source,
		structures::PalettizedSchematic &turned, int origin_x, int origin_z, int shift_x,
		int shift_z, const EntryColumnTurn &turn, int min_x, int min_z,
		const WorldEditor &editor)
{
	if (source.voxels.empty() || turned.palette.empty())
		return;
	std::vector<std::string> names;
	names.reserve(turned.palette.size());
	for (const auto &state : turned.palette) {
		auto name = editor.block_name(state.block).value_or(std::string{});
		if (const auto colon = name.find(':'); colon != std::string::npos)
			name.erase(0, colon + 1);
		names.push_back(std::move(name));
	}
	std::map<EntryCell, std::uint8_t> original, cells;
	std::map<EntryCell, EntryCell> image;
	for (const auto &voxel : source.voxels) {
		if (voxel.palette_slot >= turned.palette.size() ||
				turned.palette[voxel.palette_slot].block == block_definitions::AIR)
			continue;
		const EntryCell from{voxel.x, voxel.y, voxel.z};
		original.insert_or_assign(from, voxel.palette_slot);
		const auto [x, z] =
				turn.apply(voxel.x + shift_x, voxel.z + shift_z, origin_x, origin_z);
		image.insert_or_assign(from, EntryCell{x - min_x, voxel.y, z - min_z});
	}
	for (const auto &voxel : turned.voxels) {
		if (voxel.palette_slot < turned.palette.size() &&
				turned.palette[voxel.palette_slot].block != block_definitions::AIR)
			cells.insert_or_assign(
					EntryCell{voxel.x, voxel.y, voxel.z}, voxel.palette_slot);
	}
	const auto properties = [&](std::uint8_t slot) {
		return source.palette[slot].properties ? *source.palette[slot].properties
											   : BlockWithProperties::Properties{};
	};
	const auto is_door = [&](const EntryCell &cell, const auto &grid) {
		const auto found = grid.find(cell);
		return found != grid.end() && names[found->second].ends_with("_door");
	};
	const auto intact_leaf = [&](const EntryCell &cell) -> std::optional<EntryCell> {
		const auto lower = original.find(cell);
		if (lower == original.end() || !is_door(cell, original))
			return std::nullopt;
		const auto [x, y, z] = cell;
		const EntryCell top_cell{x, y + 1, z};
		const auto upper = original.find(top_cell);
		if (upper == original.end() || !is_door(top_cell, original))
			return std::nullopt;
		const auto lower_props = properties(lower->second);
		const auto upper_props = properties(upper->second);
		const auto lower_half = lower_props.find("half");
		const auto upper_half = upper_props.find("half");
		const auto lower_hinge = lower_props.find("hinge");
		const auto upper_hinge = upper_props.find("hinge");
		const auto lower_facing = lower_props.find("facing");
		const auto upper_facing = upper_props.find("facing");
		if ((lower_half != lower_props.end() && lower_half->second != "lower") ||
				upper_half == upper_props.end() || upper_half->second != "upper" ||
				names[lower->second] != names[upper->second] ||
				lower_facing == lower_props.end() || upper_facing == upper_props.end() ||
				lower_facing->second != upper_facing->second ||
				lower_hinge == lower_props.end() || upper_hinge == upper_props.end() ||
				lower_hinge->second != upper_hinge->second)
			return std::nullopt;
		const auto image_lower = image.find(cell);
		const auto image_upper = image.find(top_cell);
		if (image_lower == image.end() || image_upper == image.end())
			return std::nullopt;
		const auto [to_x, to_y, to_z] = image_lower->second;
		if (image_upper->second != EntryCell{to_x, to_y + 1, to_z})
			return std::nullopt;
		const auto turned_lower = cells.find(image_lower->second);
		const auto turned_upper = cells.find(image_upper->second);
		if (turned_lower == cells.end() || turned_upper == cells.end() ||
				turned_lower->second != lower->second ||
				turned_upper->second != upper->second)
			return std::nullopt;
		return image_lower->second;
	};
	const auto support_leaf = [&](const EntryCell &from, const EntryCell &to) {
		const auto [from_x, y, from_z] = from;
		const auto [to_x, to_y, to_z] = to;
		if (y <= 0 || to_y != y)
			return;
		const EntryCell below{to_x, y - 1, to_z};
		if (const auto occupied = cells.find(below); occupied != cells.end()) {
			const auto block = turned.palette[occupied->second].block;
			if (block != block_definitions::LIGHT && names[occupied->second] != "light")
				return;
		}
		const auto floor = cells.find({from_x, y - 1, from_z});
		if (floor != cells.end() &&
				entry_rank(editor, turned.palette[floor->second].block,
						names[floor->second]) == 4 &&
				!falling_block_name(names[floor->second]))
			cells.insert_or_assign(below, floor->second);
	};
	const auto facing = [&](std::uint8_t slot) {
		const auto props = properties(slot);
		const auto found = props.find("facing");
		if (found == props.end())
			return std::pair{0, 0};
		if (found->second == "east")
			return std::pair{1, 0};
		if (found->second == "south")
			return std::pair{0, 1};
		if (found->second == "west")
			return std::pair{-1, 0};
		return std::pair{0, -1};
	};
	std::set<EntryCell> paired;
	std::vector<std::pair<EntryCell, std::optional<std::uint8_t>>> moves;
	constexpr std::array<std::pair<int, int>, 4> beside{
			{{1, 0}, {-1, 0}, {0, 1}, {0, -1}}};
	for (const auto &[leaf, slot] : original) {
		if (!is_door(leaf, original))
			continue;
		const auto leaf_props = properties(slot);
		const auto half = leaf_props.find("half");
		if (half != leaf_props.end() && half->second != "lower")
			continue;
		const auto [x, y, z] = leaf;
		const auto [dx, dz] = facing(slot);
		std::pair<int, int> side = dx == 0 ? std::pair{1, 0} : std::pair{0, 1};
		std::pair<int, int> turned_side = side;
		switch (turn.quarter) {
		case 1:
			turned_side = {-side.second, side.first};
			break;
		case 2:
			turned_side = {-side.first, -side.second};
			break;
		case 3:
			turned_side = {side.second, -side.first};
			break;
		default:
			break;
		}
		// Rust scans the positive side in the quarter-turned grid. Choose the
		// equivalent source-side neighbour so a rotated pair is visited once.
		if (turned_side.first < 0 || (turned_side.first == 0 && turned_side.second < 0)) {
			side = {-side.first, -side.second};
			turned_side = {-turned_side.first, -turned_side.second};
		}
		const EntryCell other{x + side.first, y, z + side.second};
		if (paired.contains(leaf) || !is_door(other, original))
			continue;
		const auto one = intact_leaf(leaf);
		const auto two = intact_leaf(other);
		if (!one || !two)
			continue;
		const auto other_props = properties(original.at(other));
		const auto face_value = [](const auto &props) -> std::optional<std::string_view> {
			const auto found = props.find("facing");
			return found == props.end() ? std::nullopt
										: std::optional<std::string_view>(found->second);
		};
		if (names[slot] != names[original.at(other)] ||
				face_value(other_props) != face_value(leaf_props))
			continue;
		paired.insert(other);
		const auto [one_x, one_y, one_z] = *one;
		const auto [two_x, two_y, two_z] = *two;
		const EntryCell wanted{
				one_x + turned_side.first, one_y, one_z + turned_side.second};
		if (*two == wanted)
			continue;
		bool already_door = false;
		for (const auto &[cell, id] : original) {
			(void)id;
			if (std::get<0>(cell) != std::get<0>(other) ||
					std::get<2>(cell) != std::get<2>(other) || !is_door(cell, original))
				continue;
			const auto layer = std::get<1>(cell);
			already_door = already_door || is_door(EntryCell{std::get<0>(wanted), layer,
														   std::get<2>(wanted)},
												   cells);
		}
		if (already_door)
			continue;
		support_leaf(*two, wanted);
		std::vector<EntryCell> layers;
		for (const auto &[cell, id] : original) {
			(void)id;
			if (std::get<0>(cell) == std::get<0>(other) &&
					std::get<2>(cell) == std::get<2>(other) && is_door(cell, original))
				layers.push_back(cell);
		}
		for (const auto &source_cell : layers) {
			const auto target = image.find(source_cell);
			if (target == image.end())
				continue;
			const auto [old_x, old_y, old_z] = target->second;
			std::vector<std::pair<std::uint8_t, int>> counts;
			for (const auto &[side_x, side_z] : beside) {
				const auto found = cells.find({old_x + side_x, old_y, old_z + side_z});
				if (found == cells.end() ||
						entry_rank(editor, turned.palette[found->second].block,
								names[found->second]) < 3)
					continue;
				auto count = std::find_if(counts.begin(), counts.end(),
						[&](const auto &entry) { return entry.first == found->second; });
				if (count == counts.end())
					counts.emplace_back(found->second, 1);
				else
					++count->second;
			}
			const auto wall = std::max_element(counts.begin(), counts.end(),
					[](const auto &a, const auto &b) { return a.second < b.second; });
			moves.emplace_back(target->second,
					wall == counts.end() ? std::nullopt
										 : std::optional<std::uint8_t>(wall->first));
			const auto original_slot = original.find(source_cell);
			if (original_slot != original.end())
				moves.emplace_back(EntryCell{std::get<0>(wanted),
										   std::get<1>(source_cell), std::get<2>(wanted)},
						original_slot->second);
		}
	}
	for (const auto &[cell, slot] : moves) {
		if (slot)
			cells.insert_or_assign(cell, *slot);
		else
			cells.erase(cell);
	}
	turned.voxels.clear();
	turned.voxels.reserve(cells.size());
	for (const auto &[cell, slot] : cells) {
		const auto [x, y, z] = cell;
		turned.voxels.push_back({static_cast<std::int16_t>(x),
				static_cast<std::int16_t>(y), static_cast<std::int16_t>(z), slot});
	}
}

void clear_entry_door_ways(
		structures::PalettizedSchematic &schematic, const WorldEditor &editor)
{
	std::vector<std::string> names;
	for (const auto &state : schematic.palette) {
		auto name = editor.block_name(state.block).value_or(std::string{});
		if (const auto colon = name.find(':'); colon != std::string::npos)
			name.erase(0, colon + 1);
		names.push_back(std::move(name));
	}
	std::map<EntryCell, std::uint8_t> cells;
	for (const auto &voxel : schematic.voxels)
		if (voxel.palette_slot < schematic.palette.size() &&
				schematic.palette[voxel.palette_slot].block != block_definitions::AIR)
			cells.insert_or_assign(
					EntryCell{voxel.x, voxel.y, voxel.z}, voxel.palette_slot);
	std::vector<EntryCell> doors;
	for (const auto &[cell, slot] : cells) {
		const auto props = schematic.palette[slot].properties
								   ? *schematic.palette[slot].properties
								   : BlockWithProperties::Properties{};
		const auto half = props.find("half");
		if (names[slot].ends_with("_door") &&
				(half == props.end() || half->second == "lower"))
			doors.push_back(cell);
	}
	for (const auto &door : doors) {
		const auto found = cells.find(door);
		if (found == cells.end())
			continue;
		const auto props = schematic.palette[found->second].properties
								   ? *schematic.palette[found->second].properties
								   : BlockWithProperties::Properties{};
		const auto face = props.find("facing");
		const std::string_view direction = face == props.end()
												   ? std::string_view("north")
												   : std::string_view(face->second);
		const std::pair<int, int> step = direction == "east"	? std::pair{1, 0}
										 : direction == "south" ? std::pair{0, 1}
										 : direction == "west"	? std::pair{-1, 0}
																: std::pair{0, -1};
		const auto [x, y, z] = door;
		for (const int way : {1, -1})
			for (const int half : {0, 1}) {
				const EntryCell cell{
						x + way * step.first, y + half, z + way * step.second};
				const auto obstacle = cells.find(cell);
				if (obstacle == cells.end() ||
						entry_rank(editor, schematic.palette[obstacle->second].block,
								names[obstacle->second]) < 2)
					continue;
				cells.erase(obstacle);
			}
	}
	schematic.voxels.clear();
	schematic.voxels.reserve(cells.size());
	for (const auto &[cell, slot] : cells) {
		const auto [x, y, z] = cell;
		schematic.voxels.push_back({static_cast<std::int16_t>(x),
				static_cast<std::int16_t>(y), static_cast<std::int16_t>(z), slot});
	}
}

void join_entry_blocks(
		structures::PalettizedSchematic &schematic, const WorldEditor &editor)
{
	using JoinKey = std::tuple<std::uint8_t, bool, bool, bool, bool>;
	std::vector<std::string> names;
	names.reserve(schematic.palette.size());
	for (const auto &state : schematic.palette) {
		auto name = editor.block_name(state.block).value_or(std::string{});
		if (const auto colon = name.find(':'); colon != std::string::npos)
			name.erase(0, colon + 1);
		names.push_back(std::move(name));
	}
	const auto properties = [&](std::uint8_t slot) {
		return schematic.palette[slot].properties ? *schematic.palette[slot].properties
												  : BlockWithProperties::Properties{};
	};
	const auto family = [&](std::uint8_t slot) {
		const auto &name = names[slot];
		if (name.ends_with("_pane") || name.ends_with("_bars") || name.ends_with("_wall"))
			return 1;
		if (name.ends_with("_fence"))
			return 2;
		return 0;
	};
	std::map<EntryCell, std::uint8_t> cells;
	std::map<EntryCell, std::size_t> voxel_indices;
	for (const auto &voxel : schematic.voxels) {
		if (voxel.palette_slot < schematic.palette.size() &&
				schematic.palette[voxel.palette_slot].block != block_definitions::AIR)
			cells.insert_or_assign(
					EntryCell{voxel.x, voxel.y, voxel.z}, voxel.palette_slot);
	}
	for (std::size_t i = 0; i < schematic.voxels.size(); ++i) {
		const auto &voxel = schematic.voxels[i];
		voxel_indices.insert_or_assign(EntryCell{voxel.x, voxel.y, voxel.z}, i);
	}
	const auto add_state = [&](BlockWithProperties state) -> std::optional<std::uint8_t> {
		for (std::size_t i = 0; i < schematic.palette.size(); ++i) {
			const auto &known = schematic.palette[i];
			const bool same_properties = (!known.properties && !state.properties) ||
										 (known.properties && state.properties &&
												 *known.properties == *state.properties);
			if (known.block == state.block && same_properties)
				return static_cast<std::uint8_t>(i);
		}
		if (schematic.palette.size() >=
				static_cast<std::size_t>(std::numeric_limits<std::uint8_t>::max()) + 1)
			return std::nullopt;
		schematic.palette.push_back(std::move(state));
		const auto &added = schematic.palette.back();
		auto name = editor.block_name(added.block).value_or(std::string{});
		if (const auto colon = name.find(':'); colon != std::string::npos)
			name.erase(0, colon + 1);
		names.push_back(std::move(name));
		return static_cast<std::uint8_t>(schematic.palette.size() - 1);
	};
	std::map<JoinKey, std::uint8_t> joined;
	const std::array<std::pair<int, int>, 4> offsets{{{0, -1}, {1, 0}, {0, 1}, {-1, 0}}};
	std::vector<std::pair<EntryCell, std::uint8_t>> changes;
	for (const auto &[cell, slot] : cells) {
		const int own_family = family(slot);
		if (own_family == 0)
			continue;
		const auto [x, y, z] = cell;
		const bool thin = own_family == 1 && !names[slot].ends_with("_wall");
		std::array<bool, 4> sides{};
		for (std::size_t side = 0; side < offsets.size(); ++side) {
			const auto [dx, dz] = offsets[side];
			const auto neighbor = cells.find({x + dx, y, z + dz});
			if (neighbor == cells.end())
				continue;
			const auto other = neighbor->second;
			const bool gate = names[other].ends_with("_fence_gate");
			sides[side] = family(other) == own_family || (!thin && gate) ||
						  sturdy_impl(editor, schematic.palette[other].block);
		}
		const JoinKey key{slot, sides[0], sides[1], sides[2], sides[3]};
		if (const auto found = joined.find(key); found != joined.end()) {
			changes.emplace_back(cell, found->second);
			continue;
		}
		BlockWithProperties state = schematic.palette[slot];
		if (own_family == 1 && names[slot].ends_with("_pane") &&
				!std::any_of(
						sides.begin(), sides.end(), [](bool side) { return side; })) {
			const std::string glass_name = names[slot].substr(0, names[slot].size() - 5);
			const auto existing = std::find(names.begin(), names.end(), glass_name);
			if (existing != names.end()) {
				const auto glass_slot =
						static_cast<std::size_t>(existing - names.begin());
				state = BlockWithProperties{schematic.palette[glass_slot].block,
						BlockWithProperties::Properties{}};
			} else {
				const Block glass = structures::resolve_schem_block(glass_name);
				if (glass != block_definitions::AIR)
					state = BlockWithProperties{glass, BlockWithProperties::Properties{}};
			}
		} else {
			auto props = properties(slot);
			constexpr std::array<std::string_view, 4> side_names{
					"north", "east", "south", "west"};
			if (names[slot].ends_with("_wall")) {
				for (std::size_t side = 0; side < side_names.size(); ++side) {
					const auto old = props.find(std::string(side_names[side]));
					props.insert_or_assign(std::string(side_names[side]),
							sides[side] ? (old != props.end() && old->second == "tall"
														  ? "tall"
														  : "low")
										: "none");
				}
				const bool straight = sides[0] == sides[2] && sides[1] == sides[3] &&
									  sides[0] != sides[1];
				const auto old_up = props.find("up");
				props.insert_or_assign("up",
						!straight || (old_up != props.end() && old_up->second == "true")
								? "true"
								: "false");
			} else {
				for (std::size_t side = 0; side < side_names.size(); ++side)
					props.insert_or_assign(std::string(side_names[side]),
							sides[side] ? "true" : "false");
			}
			props.insert_or_assign("waterlogged", "false");
			state = BlockWithProperties{state.block, std::move(props)};
		}
		if (const auto id = add_state(std::move(state))) {
			joined.emplace(key, *id);
			changes.emplace_back(cell, *id);
		}
	}
	for (const auto &[cell, slot] : changes) {
		const auto found = voxel_indices.find(cell);
		if (found != voxel_indices.end())
			schematic.voxels[found->second].palette_slot = slot;
	}
}

void hold_entry_blocks(const structures::PalettizedSchematic &source,
		structures::PalettizedSchematic &turned, int origin_x, int origin_z, int shift_x,
		int shift_z, const EntryColumnTurn &turn, int min_x, int min_z,
		const WorldEditor &editor)
{
	std::vector<std::string> source_names, names;
	const auto fill_names = [&](const auto &palette, auto &out) {
		out.reserve(palette.size());
		for (const auto &state : palette) {
			auto name = editor.block_name(state.block).value_or(std::string{});
			if (const auto colon = name.find(':'); colon != std::string::npos)
				name.erase(0, colon + 1);
			out.push_back(std::move(name));
		}
	};
	fill_names(source.palette, source_names);
	fill_names(turned.palette, names);
	const auto props = [](const auto &palette, std::uint8_t slot) {
		return palette[slot].properties ? *palette[slot].properties
										: BlockWithProperties::Properties{};
	};
	std::map<EntryCell, std::uint8_t> source_cells, cells;
	std::map<EntryCell, EntryCell> source_of;
	for (const auto &voxel : source.voxels) {
		if (voxel.palette_slot < source.palette.size() &&
				source.palette[voxel.palette_slot].block != block_definitions::AIR)
			source_cells.insert_or_assign(
					EntryCell{voxel.x, voxel.y, voxel.z}, voxel.palette_slot);
	}
	for (const auto &voxel : turned.voxels) {
		if (voxel.palette_slot < turned.palette.size() &&
				turned.palette[voxel.palette_slot].block != block_definitions::AIR)
			cells.insert_or_assign(
					EntryCell{voxel.x, voxel.y, voxel.z}, voxel.palette_slot);
	}
	for (const auto &voxel : source.voxels) {
		if (voxel.palette_slot >= source.palette.size() ||
				source.palette[voxel.palette_slot].block == block_definitions::AIR ||
				voxel.x < 0 || voxel.x >= source.width || voxel.z < 0 ||
				voxel.z >= source.length)
			continue;
		const auto [x, z] =
				turn.apply(voxel.x + shift_x, voxel.z + shift_z, origin_x, origin_z);
		source_of.insert_or_assign(EntryCell{x - min_x, voxel.y, z - min_z},
				EntryCell{voxel.x, voxel.y, voxel.z});
	}
	const auto is_door = [&](const EntryCell &cell) {
		const auto it = cells.find(cell);
		if (it == cells.end())
			return false;
		const auto state = props(turned.palette, it->second);
		return names[it->second].ends_with("_door") || state.contains("hinge");
	};
	const auto facing = [&](const EntryCell &cell) -> std::optional<int> {
		const auto it = cells.find(cell);
		if (it == cells.end())
			return std::nullopt;
		const auto state = props(turned.palette, it->second);
		const auto face = state.find("facing");
		if (face == state.end())
			return std::nullopt;
		if (face->second == "north")
			return 0;
		if (face->second == "east")
			return 1;
		if (face->second == "south")
			return 2;
		if (face->second == "west")
			return 3;
		return std::nullopt;
	};
	constexpr std::array<std::pair<int, int>, 4> directions{
			{{0, -1}, {1, 0}, {0, 1}, {-1, 0}}};
	std::set<EntryCell> door_ways;
	for (const auto &[cell, slot] : cells) {
		(void)slot;
		if (!is_door(cell))
			continue;
		const auto door_facing = facing(cell);
		if (!door_facing)
			continue;
		const auto &state = props(turned.palette, cells.at(cell));
		const auto half = state.find("half");
		if (half != state.end() && half->second != "lower")
			continue;
		const auto [x, y, z] = cell;
		const auto [dx, dz] = directions[*door_facing];
		door_ways.insert({x + dx, y, z + dz});
		door_ways.insert({x + dx, y + 1, z + dz});
	}
	const auto add_state = [&](BlockWithProperties state) -> std::optional<std::uint8_t> {
		for (std::size_t i = 0; i < turned.palette.size(); ++i) {
			const auto &known = turned.palette[i];
			const bool same_properties = (!known.properties && !state.properties) ||
										 (known.properties && state.properties &&
												 *known.properties == *state.properties);
			if (known.block == state.block && same_properties)
				return static_cast<std::uint8_t>(i);
		}
		if (turned.palette.size() >=
				static_cast<std::size_t>(std::numeric_limits<std::uint8_t>::max()) + 1)
			return std::nullopt;
		turned.palette.push_back(std::move(state));
		const auto &added = turned.palette.back();
		auto name = editor.block_name(added.block).value_or(std::string{});
		if (const auto colon = name.find(':'); colon != std::string::npos)
			name.erase(0, colon + 1);
		names.push_back(std::move(name));
		return static_cast<std::uint8_t>(turned.palette.size() - 1);
	};
	struct Update
	{
		EntryCell cell;
		std::optional<std::uint8_t> slot;
	};
	std::vector<Update> updates;
	for (const auto &[cell, slot] : cells) {
		const auto &name = names[slot];
		const auto state = props(turned.palette, slot);
		const auto face_property = state.find("face");
		const bool hanging =
				name == "ladder" || name.ends_with("wall_torch") ||
				name.ends_with("_wall_sign") || name.ends_with("_wall_banner") ||
				(face_property != state.end() && face_property->second == "wall");
		if (!hanging)
			continue;
		const auto side = facing(cell);
		if (!side)
			continue;
		const auto original = source_of.find(cell);
		if (original == source_of.end())
			continue;
		const auto [ox, oy, oz] = original->second;
		const auto [back_x, back_z] = directions[(*side + 2) % 4];
		const auto support = source_cells.find({ox + back_x, oy, oz + back_z});
		if (support == source_cells.end())
			continue;
		const auto support_slot = support->second;
		const auto support_name = source_names[support_slot];
		const auto [x, y, z] = cell;
		const auto beside = [&](int direction) {
			const auto [dx, dz] = directions[(static_cast<std::size_t>(direction) % 4)];
			return EntryCell{x + dx, y, z + dz};
		};
		const auto holds = [&](int direction) {
			const auto found = cells.find(beside(direction));
			return found != cells.end() &&
				   (sturdy_impl(editor, turned.palette[found->second].block) ||
						   names[found->second] == support_name);
		};
		if (holds(*side + 2))
			continue;
		std::optional<int> turn_side;
		for (const int offset : {1, 3, 2}) {
			if (holds(*side + offset + 2)) {
				turn_side = offset;
				break;
			}
		}
		if (turn_side) {
			auto repaired = state;
			repaired.insert_or_assign(
					"facing", std::string(std::array<std::string_view, 4>{"north", "east",
									  "south", "west"}[(*side + *turn_side) % 4]));
			if (const auto repaired_slot = add_state(BlockWithProperties{
						turned.palette[slot].block, std::move(repaired)}))
				updates.push_back({cell, *repaired_slot});
			continue;
		}
		const auto face = state.find("face");
		const bool worth_moving = face == state.end() || face->second != "wall";
		std::optional<int> move_side;
		if (worth_moving) {
			const auto [wall_x, wall_z] = turn.apply(
					ox + back_x + shift_x, oz + back_z + shift_z, origin_x, origin_z);
			const std::array<int, 4> preference{0, 1, 3, 2};
			int best_distance = std::numeric_limits<int>::max();
			for (const int offset : preference) {
				const int direction = (*side + offset + 2) % 4;
				const auto destination = beside(direction);
				const auto occupied = cells.find(destination);
				const bool free = occupied == cells.end() ||
								  turned.palette[occupied->second].block ==
										  block_definitions::LIGHT ||
								  names[occupied->second] == "light";
				if (!free || door_ways.contains(destination))
					continue;
				const auto [dx, dz] = directions[direction];
				const auto distance =
						(wall_x - min_x - (x + dx)) * (wall_x - min_x - (x + dx)) +
						(wall_z - min_z - (z + dz)) * (wall_z - min_z - (z + dz));
				if (distance < best_distance) {
					best_distance = distance;
					move_side = direction;
				}
			}
		}
		if (!move_side) {
			updates.push_back({cell, std::nullopt});
			continue;
		}
		const auto destination = beside(*move_side);
		const int offset = (*move_side - *side - 2 + 8) % 4;
		auto repaired = state;
		repaired.insert_or_assign(
				"facing", std::string(std::array<std::string_view, 4>{"north", "east",
								  "south", "west"}[(*side + offset) % 4]));
		if (const auto repaired_slot = add_state(BlockWithProperties{
					turned.palette[slot].block, std::move(repaired)})) {
			updates.push_back({destination, support_slot});
			updates.push_back({cell, *repaired_slot});
		}
	}
	for (const auto &update : updates) {
		if (update.slot)
			cells.insert_or_assign(update.cell, *update.slot);
		else
			cells.erase(update.cell);
	}
	turned.voxels.clear();
	turned.voxels.reserve(cells.size());
	for (const auto &[cell, slot] : cells) {
		const auto [x, y, z] = cell;
		turned.voxels.push_back({static_cast<std::int16_t>(x),
				static_cast<std::int16_t>(y), static_cast<std::int16_t>(z), slot});
	}
}

void lay_entry_roof_slopes(const structures::PalettizedSchematic &source,
		structures::PalettizedSchematic &turned, int source_height, int origin_x,
		int origin_z, int shift_x, int shift_z, const EntryColumnTurn &turn, int min_x,
		int min_z, const std::set<EntryCell> &follows,
		std::set<EntryCell> &turned_follows, const WorldEditor &editor)
{
	using Column = std::pair<int, int>;
	struct RoofTop
	{
		int twice = 0;
		std::array<int, 2> made{-1, -1};
		bool stair = false;
	};
	std::vector<std::string> names;
	names.reserve(source.palette.size());
	for (const auto &state : source.palette) {
		auto name = editor.block_name(state.block).value_or(std::string{});
		if (const auto colon = name.find(':'); colon != std::string::npos)
			name.erase(0, colon + 1);
		names.push_back(std::move(name));
	}
	const auto properties = [&](std::uint8_t slot) {
		return source.palette[slot].properties ? *source.palette[slot].properties
											   : BlockWithProperties::Properties{};
	};
	const auto find_state = [&](std::string_view name, bool bottom_slab) {
		for (std::size_t i = 0; i < source.palette.size(); ++i) {
			if (names[i] != name)
				continue;
			if (bottom_slab) {
				const auto props = properties(static_cast<std::uint8_t>(i));
				const auto type = props.find("type");
				if (type == props.end() || type->second != "bottom")
					continue;
			}
			return static_cast<int>(i);
		}
		return -1;
	};
	std::map<Column, std::map<int, std::uint8_t>> old_columns;
	std::map<Column, Column> image;
	for (const auto &voxel : source.voxels) {
		if (voxel.palette_slot >= source.palette.size() ||
				source.palette[voxel.palette_slot].block == block_definitions::AIR ||
				voxel.x < 0 || voxel.x >= source.width || voxel.z < 0 ||
				voxel.z >= source.length)
			continue;
		int a = voxel.x + shift_x - origin_x;
		int b = voxel.z + shift_z - origin_z;
		switch (turn.quarter) {
		case 1: {
			const int old_a = a;
			a = -b;
			b = old_a;
			break;
		}
		case 2:
			a = -a;
			b = -b;
			break;
		case 3: {
			const int old_a = a;
			a = b;
			b = -old_a;
			break;
		}
		default:
			break;
		}
		const Column from{a, b};
		const auto [turned_x, turned_z] =
				turn.apply(voxel.x + shift_x, voxel.z + shift_z, origin_x, origin_z);
		old_columns[from].insert_or_assign(voxel.y, voxel.palette_slot);
		image.insert_or_assign(from, Column{turned_x - min_x, turned_z - min_z});
	}
	for (const auto &[x, y, z] : follows) {
		const auto destination = image.find({x, z});
		if (destination != image.end())
			turned_follows.insert(
					{destination->second.first, y, destination->second.second});
	}
	std::map<Column, RoofTop> tops;
	for (const auto &[column, layers] : old_columns) {
		if (layers.empty())
			continue;
		const auto [y, slot] = *layers.rbegin();
		const auto &name = names[slot];
		const auto state_props = properties(slot);
		const auto half = state_props.find("half");
		if (follows.contains({column.first, y, column.second}) &&
				name.ends_with("_stairs") &&
				(half == state_props.end() || half->second == "bottom")) {
			tops.emplace(column, RoofTop{2 * y + 2, {static_cast<int>(slot), -1}, true});
		} else if (name.ends_with("_slab")) {
			const auto props = properties(slot);
			const auto type = props.find("type");
			if (type == props.end() || type->second != "bottom")
				continue;
			const auto base = name.substr(0, name.size() - 5);
			tops.emplace(column,
					RoofTop{2 * y + 1, {find_state(base, false), static_cast<int>(slot)},
							false});
		} else if (sturdy_impl(editor, source.palette[slot].block)) {
			const auto slab_name = name + "_slab";
			tops.emplace(
					column, RoofTop{2 * y + 2,
									{static_cast<int>(slot), find_state(slab_name, true)},
									false});
		}
	}
	const auto roof_slope =
			[&](const RoofTop &at, Column from,
					Column axis) -> std::optional<std::pair<double, double>> {
		for (const int reach : {2, 1}) {
			std::vector<int> heights;
			bool complete = true;
			for (int i = -reach; i <= reach; ++i) {
				const Column near{
						from.first + i * axis.first, from.second + i * axis.second};
				const auto found = tops.find(near);
				if (found == tops.end() || found->second.made != at.made ||
						found->second.stair != at.stair) {
					complete = false;
					break;
				}
				heights.push_back(found->second.twice);
			}
			if (!complete)
				continue;
			int nonzero = 0;
			bool rising = true, falling = true;
			for (std::size_t i = 1; i < heights.size(); ++i) {
				const int step = heights[i] - heights[i - 1];
				rising &= step >= 0 && step <= 5;
				falling &= step <= 0 && step >= -5;
				nonzero += step != 0;
			}
			if ((!rising && !falling) || nonzero < 2)
				continue;
			const double mean =
					std::accumulate(heights.begin(), heights.end(), 0.0) / heights.size();
			const double rise =
					static_cast<double>(heights.back() - heights.front()) / (2.0 * reach);
			return std::pair{rise, mean - at.twice};
		}
		return std::nullopt;
	};
	std::map<EntryCell, std::uint8_t> cells;
	for (const auto &voxel : turned.voxels) {
		if (voxel.palette_slot < turned.palette.size() &&
				turned.palette[voxel.palette_slot].block != block_definitions::AIR)
			cells.insert_or_assign(
					EntryCell{voxel.x, voxel.y, voxel.z}, voxel.palette_slot);
	}
	std::set<Column> door_columns;
	for (const auto &[cell, slot] : cells) {
		const auto &state = turned.palette[slot];
		if (names[slot].ends_with("_door") ||
				(state.properties && state.properties->contains("hinge")))
			door_columns.emplace(std::get<0>(cell), std::get<2>(cell));
	}
	const int height = std::max(source_height, 1);
	const double cosine = std::sqrt(std::max(0.0, 1.0 - turn.sine * turn.sine));
	const auto old_column_has_door = [&](const Column &column) {
		const auto found = old_columns.find(column);
		if (found == old_columns.end())
			return false;
		return std::any_of(
				found->second.begin(), found->second.end(), [&](const auto &layer) {
					const auto slot = layer.second;
					const auto &state = source.palette[slot];
					return names[slot].ends_with("_door") ||
						   (state.properties && state.properties->contains("hinge"));
				});
	};
	struct LaidRoof
	{
		Column from;
		int y = 0;
		RoofTop top;
		int twice = 0;
	};
	std::vector<LaidRoof> laid;
	for (const auto &[from, at] : tops) {
		const auto image_it = image.find(from);
		if (image_it == image.end())
			continue;
		const auto along_x = roof_slope(at, from, {1, 0});
		const auto along_z = roof_slope(at, from, {0, 1});
		const int sloped = int(along_x.has_value()) + int(along_z.has_value());
		if (sloped == 0)
			continue;
		const auto [to_x, to_z] = image_it->second;
		if (old_column_has_door(from) || door_columns.contains({to_x, to_z}))
			continue;
		const auto layers = old_columns.find(from);
		if (layers == old_columns.end() || layers->second.empty())
			continue;
		const int y = layers->second.rbegin()->first;
		const double a = to_x + min_x;
		const double b = to_z + min_z;
		const double truly_x = a * cosine + b * turn.sine - from.first;
		const double truly_z = b * cosine - a * turn.sine - from.second;
		double lift = 0.0;
		if (along_x)
			lift += along_x->first * truly_x + along_x->second / sloped;
		if (along_z)
			lift += along_z->first * truly_z + along_z->second / sloped;
		int twice = static_cast<int>(std::floor(at.twice + lift + 0.5 + 1e-9));
		if (at.stair || at.made[0] < 0 || at.made[1] < 0)
			twice = at.twice + 2 * static_cast<int>(std::floor(lift / 2.0 + 0.5 + 1e-9));
		twice = std::clamp(twice, at.twice - 6, at.twice + 6);
		laid.push_back({from, y, at, twice});
	}
	for (const auto &roof : laid) {
		const auto image_it = image.find(roof.from);
		const auto layers_it = old_columns.find(roof.from);
		if (image_it == image.end() || layers_it == old_columns.end())
			continue;
		const auto [to_x, to_z] = image_it->second;
		const auto &layers = layers_it->second;
		int thick = 0;
		for (int y = roof.y; y >= 0; --y) {
			if (!layers.contains(y))
				break;
			++thick;
		}
		if (thick == 0)
			continue;
		const auto [block, slab] = roof.top.made;
		int top;
		int head;
		if (roof.top.stair) {
			top = roof.y + (roof.twice - roof.top.twice) / 2;
			head = block;
		} else if (roof.twice % 2 == 0) {
			top = roof.twice / 2 - 1;
			head = block >= 0 ? block : slab;
		} else {
			top = roof.twice / 2;
			head = slab >= 0 ? slab : block;
		}
		if (head < 0)
			continue;
		const int lift = top - roof.y;
		std::vector<int> body;
		body.reserve(static_cast<std::size_t>(std::max(0, thick - 1)));
		for (int y = roof.y - thick + 1; y < roof.y; ++y) {
			const auto it = layers.find(y);
			body.push_back(it == layers.end() ? -1 : it->second);
		}
		const int low = roof.y + 1 - thick;
		const bool shell = thick <= 6;
		const int least = shell ? thick - 1 : low + 1;
		if (top < least || top + 1 >= height)
			continue;
		const auto inner = [&](int y) -> int {
			const int index = shell ? y - lift - low : y - low;
			if (index >= 0 && static_cast<std::size_t>(index) < body.size())
				return body[static_cast<std::size_t>(index)];
			return index >= 0 ? block : -1;
		};
		const int foot = shell ? low + std::min(lift, 0) : low;
		for (int y = foot; y <= std::min(std::max(roof.y, top) + 8, height - 1); ++y) {
			const EntryCell cell{to_x, y, to_z};
			const auto current = cells.find(cell);
			const int current_slot = current == cells.end() ? -1 : current->second;
			if (y > top && current_slot != block && current_slot != slab)
				continue;
			int next = -1;
			if (y < top)
				next = inner(y);
			else if (y == top)
				next = head;
			if (next < 0)
				cells.erase(cell);
			else
				cells.insert_or_assign(cell, static_cast<std::uint8_t>(next));
		}
		if (roof.top.stair) {
			turned_follows.erase({to_x, roof.y, to_z});
			turned_follows.insert({to_x, top, to_z});
		}
	}
	turned.voxels.clear();
	turned.voxels.reserve(cells.size());
	for (const auto &[cell, slot] : cells) {
		const auto [x, y, z] = cell;
		turned.voxels.push_back({static_cast<std::int16_t>(x),
				static_cast<std::int16_t>(y), static_cast<std::int16_t>(z), slot});
	}
}

void dress_entry_steps(const structures::PalettizedSchematic &source,
		structures::PalettizedSchematic &turned, int source_height, int origin_x,
		int origin_z, int shift_x, int shift_z, const EntryColumnTurn &turn, int min_x,
		int min_z, const WorldEditor &editor)
{
	using Column = std::pair<int, int>;
	constexpr std::array<std::pair<int, int>, 4> cardinal{
			{{0, -1}, {1, 0}, {0, 1}, {-1, 0}}};
	std::vector<std::string> names;
	names.reserve(source.palette.size());
	for (const auto &state : source.palette) {
		auto name = editor.block_name(state.block).value_or(std::string{});
		if (const auto colon = name.find(':'); colon != std::string::npos)
			name.erase(0, colon + 1);
		names.push_back(std::move(name));
	}
	const auto properties = [&](const auto &palette, std::uint8_t slot) {
		return palette[slot].properties ? *palette[slot].properties
										: BlockWithProperties::Properties{};
	};
	std::map<EntryCell, std::uint8_t> old_cells, cells;
	std::map<Column, Column> image, came;
	int source_min_x = std::numeric_limits<int>::max();
	int source_min_z = source_min_x;
	int source_max_x = std::numeric_limits<int>::min();
	int source_max_z = source_max_x;
	for (int x = 0; x < source.width; ++x) {
		for (int z = 0; z < source.length; ++z) {
			int a = x + shift_x - origin_x;
			int b = z + shift_z - origin_z;
			switch (turn.quarter) {
			case 1: {
				const int old_a = a;
				a = -b;
				b = old_a;
				break;
			}
			case 2:
				a = -a;
				b = -b;
				break;
			case 3: {
				const int old_a = a;
				a = b;
				b = -old_a;
				break;
			}
			default:
				break;
			}
			const Column from{a, b};
			const auto [target_x, target_z] =
					turn.apply(x + shift_x, z + shift_z, origin_x, origin_z);

			const Column to{target_x - min_x, target_z - min_z};
			image.insert_or_assign(from, to);
			came.insert_or_assign(to, from);
			source_min_x = std::min(source_min_x, a);
			source_min_z = std::min(source_min_z, b);
			source_max_x = std::max(source_max_x, a);
			source_max_z = std::max(source_max_z, b);
		}
	}
	for (const auto &voxel : source.voxels) {
		if (voxel.palette_slot < source.palette.size() &&
				source.palette[voxel.palette_slot].block != block_definitions::AIR) {
			int a = voxel.x + shift_x - origin_x;
			int b = voxel.z + shift_z - origin_z;
			switch (turn.quarter) {
			case 1: {
				const int old_a = a;
				a = -b;
				b = old_a;
				break;
			}
			case 2:
				a = -a;
				b = -b;
				break;
			case 3: {
				const int old_a = a;
				a = b;
				b = -old_a;
				break;
			}
			default:
				break;
			}
			old_cells.insert_or_assign(EntryCell{a, voxel.y, b}, voxel.palette_slot);
		}
	}
	for (const auto &voxel : turned.voxels) {
		if (voxel.palette_slot < turned.palette.size() &&
				turned.palette[voxel.palette_slot].block != block_definitions::AIR)
			cells.insert_or_assign(
					EntryCell{voxel.x, voxel.y, voxel.z}, voxel.palette_slot);
	}
	const auto get_old = [&](int x, int y, int z) -> std::optional<std::uint8_t> {
		const auto found = old_cells.find({x, y, z});
		return found == old_cells.end() ? std::nullopt
										: std::optional<std::uint8_t>(found->second);
	};
	const auto get_new = [&](int x, int y, int z) -> std::optional<std::uint8_t> {
		const auto found = cells.find({x, y, z});
		return found == cells.end() ? std::nullopt
									: std::optional<std::uint8_t>(found->second);
	};
	const auto open_cells = [&](int y, bool target) {
		std::set<Column> open;
		std::vector<Column> todo;
		const int low_x = target ? -1 : source_min_x;
		const int low_z = target ? -1 : source_min_z;
		const int high_x = target ? turned.width : source_max_x;
		const int high_z = target ? turned.length : source_max_z;
		for (int x = low_x; x <= high_x; ++x) {
			todo.emplace_back(x, low_z);
			todo.emplace_back(x, high_z);
		}
		for (int z = low_z; z <= high_z; ++z) {
			todo.emplace_back(low_x, z);
			todo.emplace_back(high_x, z);
		}
		while (!todo.empty()) {
			const auto [x, z] = todo.back();
			todo.pop_back();
			if (x < low_x || x > high_x || z < low_z || z > high_z ||
					open.contains({x, z}) ||
					(target ? get_new(x, y, z).has_value()
							: get_old(x, y, z).has_value()))
				continue;
			open.emplace(x, z);
			for (const auto &[dx, dz] : cardinal)
				todo.emplace_back(x + dx, z + dz);
		}
		return open;
	};
	const auto beside_open = [&](const std::set<Column> &open, int x, int z) {
		return std::any_of(cardinal.begin(), cardinal.end(), [&](const auto &offset) {
			return open.contains({x + offset.first, z + offset.second});
		});
	};
	const auto is_glassy = [&](std::uint8_t slot) {
		const auto &name = names[slot];
		return name == "glass" || name == "iron_bars" ||
			   name.ends_with("_stained_glass") || name.ends_with("_pane");
	};
	const auto is_door = [&](std::uint8_t slot) {
		const auto &state = turned.palette[slot];
		return names[slot].ends_with("_door") ||
			   (state.properties && state.properties->contains("hinge"));
	};
	const auto add_state = [&](BlockWithProperties state) -> std::optional<std::uint8_t> {
		for (std::size_t i = 0; i < turned.palette.size(); ++i) {
			const auto &known = turned.palette[i];
			const bool same_properties = (!known.properties && !state.properties) ||
										 (known.properties && state.properties &&
												 *known.properties == *state.properties);
			if (known.block == state.block && same_properties)
				return static_cast<std::uint8_t>(i);
		}
		if (turned.palette.size() >=
				static_cast<std::size_t>(std::numeric_limits<std::uint8_t>::max()) + 1)
			return std::nullopt;
		turned.palette.push_back(std::move(state));
		auto name =
				editor.block_name(turned.palette.back().block).value_or(std::string{});
		if (const auto colon = name.find(':'); colon != std::string::npos)
			name.erase(0, colon + 1);
		names.push_back(std::move(name));
		return static_cast<std::uint8_t>(turned.palette.size() - 1);
	};
	const int height = std::max(1, source_height);
	for (int y = 0; y < height; ++y) {
		const auto was_open = open_cells(y, false);
		const auto now_open = open_cells(y, true);
		const auto lines = [&](Column column) {
			const auto [x, z] = column;
			const auto here = get_old(x, y, z);
			return x > source_min_x && x < source_max_x && z > source_min_z &&
				   z < source_max_z && here &&
				   sturdy_impl(editor, source.palette[*here].block) &&
				   get_old(x, y + 1, z).has_value();
		};
		const auto behind = [&](Column column) {
			const auto [x, z] = column;
			const auto here = get_old(x, y, z);
			if (!here || is_glassy(*here) || is_door(*here) ||
					beside_open(was_open, x, z))
				return false;
			const bool beside_glass = std::any_of(
					cardinal.begin(), cardinal.end(), [&](const auto &offset) {
						const auto neighbor =
								get_old(x + offset.first, y, z + offset.second);
						return neighbor && is_glassy(*neighbor);
					});
			return beside_glass || lines(column);
		};
		const auto came_from_behind = [&](Column column) {
			const auto from = came.find(column);
			return from != came.end() && behind(from->second);
		};
		std::vector<std::pair<EntryCell, std::uint8_t>> changed;
		for (const auto &[from, to] : image) {
			const auto [x, z] = to;
			const auto moved = get_new(x, y, z);
			if (!moved || !beside_open(now_open, x, z) || !behind(from))
				continue;
			const auto original = get_old(from.first, y, from.second);
			if (!original || *moved != *original)
				continue;
			std::vector<std::uint8_t> neighbors;
			for (int dx = -1; dx <= 1; ++dx) {
				for (int dz = -1; dz <= 1; ++dz) {
					if (dx == 0 && dz == 0)
						continue;
					const int nx = x + dx, nz = z + dz;
					const auto neighbor = get_new(nx, y, nz);
					if (neighbor &&
							sturdy_impl(editor, turned.palette[*neighbor].block) &&
							beside_open(now_open, nx, nz) && !came_from_behind({nx, nz}))
						neighbors.push_back(*neighbor);
				}
			}
			if (neighbors.empty())
				continue;
			std::vector<std::pair<std::uint8_t, int>> counts;
			for (const auto neighbor : neighbors) {
				const auto found = std::find_if(counts.begin(), counts.end(),
						[&](const auto &count) { return count.first == neighbor; });
				if (found == counts.end())
					counts.emplace_back(neighbor, 1);
				else
					++found->second;
			}
			const auto wall = std::max_element(counts.begin(), counts.end(),
					[](const auto &a, const auto &b) { return a.second < b.second; });
			changed.emplace_back(EntryCell{x, y, z}, wall->first);
		}
		for (const auto &[cell, slot] : changed)
			cells.insert_or_assign(cell, slot);

		std::vector<std::pair<EntryCell, std::uint8_t>> stair_ends;
		for (const auto &[cell, slot] : cells) {
			const auto &name = names[slot];
			if (!name.ends_with("_stairs"))
				continue;
			const auto state = properties(turned.palette, slot);
			const auto shape = state.find("shape");
			if (shape != state.end() && shape->second != "straight")
				continue;
			const auto face = state.find("facing");
			if (face == state.end())
				continue;
			int faces = -1;
			for (int side = 0; side < 4; ++side) {
				constexpr std::array<std::string_view, 4> side_names{
						"north", "east", "south", "west"};
				if (face->second == side_names[side])
					faces = side;
			}
			if (faces < 0)
				continue;
			const auto [x, cy, z] = cell;
			if (cy != y)
				continue;
			if (!beside_open(now_open, x, z))
				continue;
			const auto from = came.find({x, z});
			if (from == came.end())
				continue;
			const auto old_stair = get_old(from->second.first, y, from->second.second);
			if (!old_stair)
				continue;
			const auto bared = [&](int side) {
				const auto [dx, dz] = cardinal[static_cast<std::size_t>(side % 4)];
				const int ox = from->second.first + dx;
				const int oz = from->second.second + dz;
				const auto old_neighbor = get_old(ox, y, oz);
				if (ox < source_min_x || ox > source_max_x || oz < source_min_z ||
						oz > source_max_z || !old_neighbor || *old_neighbor != *old_stair)
					return false;
				return now_open.contains({x + dx, z + dz});
			};
			const bool left = bared(faces + 1);
			const bool right = bared(faces + 3);
			if (left == right)
				continue;
			auto adjusted = state;
			adjusted.insert_or_assign("shape", left ? "outer_left" : "outer_right");
			if (const auto adjusted_slot = add_state(BlockWithProperties{
						turned.palette[slot].block, std::move(adjusted)}))
				stair_ends.emplace_back(cell, *adjusted_slot);
		}
		for (const auto &[cell, slot] : stair_ends)
			cells.insert_or_assign(cell, slot);
	}
	turned.voxels.clear();
	turned.voxels.reserve(cells.size());
	for (const auto &[cell, slot] : cells) {
		const auto [x, y, z] = cell;
		turned.voxels.push_back({static_cast<std::int16_t>(x),
				static_cast<std::int16_t>(y), static_cast<std::int16_t>(z), slot});
	}
}

void face_entry_slopes(structures::PalettizedSchematic &turned,
		const std::set<EntryCell> &follows, const EntryColumnTurn &turn,
		const WorldEditor &editor)
{
	std::vector<std::string> names;
	names.reserve(turned.palette.size());
	for (const auto &state : turned.palette) {
		auto name = editor.block_name(state.block).value_or(std::string{});
		if (const auto colon = name.find(':'); colon != std::string::npos)
			name.erase(0, colon + 1);
		names.push_back(std::move(name));
	}
	const auto properties = [&](std::uint8_t slot) {
		return turned.palette[slot].properties ? *turned.palette[slot].properties
											   : BlockWithProperties::Properties{};
	};
	std::map<EntryCell, std::uint8_t> cells;
	for (const auto &voxel : turned.voxels) {
		if (voxel.palette_slot < turned.palette.size() &&
				turned.palette[voxel.palette_slot].block != block_definitions::AIR)
			cells.insert_or_assign(
					EntryCell{voxel.x, voxel.y, voxel.z}, voxel.palette_slot);
	}
	const auto add_state = [&](BlockWithProperties state) -> std::optional<std::uint8_t> {
		for (std::size_t i = 0; i < turned.palette.size(); ++i) {
			const auto &known = turned.palette[i];
			const bool same_properties = (!known.properties && !state.properties) ||
										 (known.properties && state.properties &&
												 *known.properties == *state.properties);
			if (known.block == state.block && same_properties)
				return static_cast<std::uint8_t>(i);
		}
		if (turned.palette.size() >=
				static_cast<std::size_t>(std::numeric_limits<std::uint8_t>::max()) + 1)
			return std::nullopt;
		turned.palette.push_back(std::move(state));
		auto name =
				editor.block_name(turned.palette.back().block).value_or(std::string{});
		if (const auto colon = name.find(':'); colon != std::string::npos)
			name.erase(0, colon + 1);
		names.push_back(std::move(name));
		return static_cast<std::uint8_t>(turned.palette.size() - 1);
	};
	const double cosine = std::sqrt(std::max(0.0, 1.0 - turn.sine * turn.sine));
	std::vector<std::pair<EntryCell, std::uint8_t>> changed;
	for (const auto &cell : follows) {
		const auto found = cells.find(cell);
		if (found == cells.end() || !names[found->second].ends_with("_stairs"))
			continue;
		const auto state = properties(found->second);
		const auto drawn = entry_stair_quarters(state);
		const auto slope = entry_wanted_stair(cell, cells, turned.palette, names, editor);
		if (!drawn || !slope)
			continue;
		const auto up = entry_way_up(*drawn);
		const auto truly = std::pair{up.first * cosine - up.second * turn.sine,
				up.first * turn.sine + up.second * cosine};
		if (entry_agree(truly, entry_way_up(*slope)) < 0.35)
			continue;
		const auto faced = entry_faced_stair(*slope);
		if (!faced)
			continue;
		const auto [facing, shape] = *faced;
		const auto old_shape = state.find("shape");
		const bool ends =
				old_shape != state.end() && old_shape->second.starts_with("outer");
		const auto old_facing = entry_facing_index(state);
		if (ends && shape == "straight" && old_facing && *old_facing == facing)
			continue;
		auto adjusted = state;
		constexpr std::array<std::string_view, 4> side_names{
				"north", "east", "south", "west"};
		adjusted.insert_or_assign("facing", std::string(side_names[facing]));
		adjusted.insert_or_assign("shape", std::string(shape));
		if (const auto slot = add_state(BlockWithProperties{
					turned.palette[found->second].block, std::move(adjusted)}))
			changed.emplace_back(cell, *slot);
	}
	for (const auto &[cell, slot] : changed)
		cells.insert_or_assign(cell, slot);
	turned.voxels.clear();
	turned.voxels.reserve(cells.size());
	for (const auto &[cell, slot] : cells) {
		const auto [x, y, z] = cell;
		turned.voxels.push_back({static_cast<std::int16_t>(x),
				static_cast<std::int16_t>(y), static_cast<std::int16_t>(z), slot});
	}
}

void drop_entry_hanging(const structures::PalettizedSchematic &source,
		structures::PalettizedSchematic &turned, int ground_y)
{
	const auto hanging = [&](const structures::PalettizedSchematic &schematic) {
		std::map<EntryCell, std::uint8_t> cells;
		for (const auto &voxel : schematic.voxels) {
			if (voxel.palette_slot < schematic.palette.size() &&
					schematic.palette[voxel.palette_slot].block != block_definitions::AIR)
				cells.insert_or_assign(
						EntryCell{voxel.x, voxel.y, voxel.z}, voxel.palette_slot);
		}
		std::set<EntryCell> held;
		std::vector<EntryCell> todo;
		for (const auto &[cell, slot] : cells) {
			(void)slot;
			if (std::get<1>(cell) <= ground_y && held.insert(cell).second)
				todo.push_back(cell);
		}
		while (!todo.empty()) {
			const auto [x, y, z] = todo.back();
			todo.pop_back();
			for (int dy = -1; dy <= 1; ++dy) {
				for (int dz = -1; dz <= 1; ++dz) {
					for (int dx = -1; dx <= 1; ++dx) {
						const EntryCell next{x + dx, y + dy, z + dz};
						if (cells.contains(next) && held.insert(next).second)
							todo.push_back(next);
					}
				}
			}
		}
		return std::pair{std::move(cells), std::move(held)};
	};

	const auto [source_cells, source_held] = hanging(source);
	if (source_held.size() != source_cells.size())
		return;
	auto [turned_cells, turned_held] = hanging(turned);
	(void)turned_cells;
	turned.voxels.erase(std::remove_if(turned.voxels.begin(), turned.voxels.end(),
								[&](const structures::ColumnVoxel &voxel) {
									if (voxel.palette_slot >= turned.palette.size() ||
											turned.palette[voxel.palette_slot].block ==
													block_definitions::AIR)
										return false;
									return !turned_held.contains(
											EntryCell{voxel.x, voxel.y, voxel.z});
								}),
			turned.voxels.end());
}

EntryColumnTurn entry_column_turn(double degrees)
{
	const double normalized = std::remainder(degrees, 360.0);
	const double nearest_quarters = std::nearbyint(normalized / 90.0);
	const double rest = normalized - nearest_quarters * 90.0;
	const double radians = rest * 3.14159265358979323846 / 180.0;
	const int quarter = (static_cast<int>(nearest_quarters) % 4 + 4) % 4;
	const int sign_steps = static_cast<int>(std::floor(rest / 22.5 + 0.5 + 1e-9));
	return {quarter, std::sin(radians), -std::tan(radians * 0.5), sign_steps};
}

TurnedEntrySchematic turn_entry_schematic(const structures::PalettizedSchematic &source,
		int origin_x, int origin_z, int shift_x, int shift_z, int ground_y,
		int source_height, const EntryColumnTurn &turn, const WorldEditor &editor)
{
	if (source.width <= 0 || source.length <= 0 ||
			static_cast<std::uint64_t>(source.width) *
							static_cast<std::uint64_t>(source.length) >
					16'000'000)
		throw std::runtime_error("drawing is too large to turn");
	auto plan = plan_entry_columns(source, source_height, ground_y, origin_x, origin_z,
			shift_x, shift_z, turn, editor);
	const auto part_supports = preserve_entry_round_parts(
			source, plan.planned, static_cast<unsigned>(turn.quarter), editor);
	plan.min_x = plan.min_z = std::numeric_limits<int>::max();
	plan.max_x = plan.max_z = std::numeric_limits<int>::min();
	for (const auto &[x, z] : plan.planned.cells) {
		plan.min_x = std::min(plan.min_x, x);
		plan.min_z = std::min(plan.min_z, z);
		plan.max_x = std::max(plan.max_x, x);
		plan.max_z = std::max(plan.max_z, z);
	}
	EntryColumnTurn planned_turn = turn;
	planned_turn.planned_columns = &plan.planned;
	const int min_x = plan.min_x, min_z = plan.min_z;
	const int max_x = plan.max_x, max_z = plan.max_z;
	auto result = std::make_shared<structures::PalettizedSchematic>();
	result->width = max_x - min_x + 1;
	result->length = max_z - min_z + 1;
	if (result->width > std::numeric_limits<std::int16_t>::max() ||
			result->length > std::numeric_limits<std::int16_t>::max())
		throw std::runtime_error("turned drawing exceeds the block-coordinate range");
	result->palette = source.palette;
	if (turn.quarter) {
		for (auto &entry : result->palette) {
			if (entry.properties)
				entry.properties = BlockWithProperties::intern_properties(
						structures::rotate_drawing_schem_properties(
								*entry.properties, static_cast<unsigned>(turn.quarter)));
		}
	}
	if (turn.sign_steps) {
		for (auto &entry : result->palette) {
			if (!entry.properties)
				continue;
			auto properties = *entry.properties;
			auto rotation = properties.find("rotation");
			if (rotation == properties.end())
				continue;
			unsigned value = 0;
			const auto [end, error] = std::from_chars(rotation->second.data(),
					rotation->second.data() + rotation->second.size(), value);
			if (error != std::errc{} ||
					end != rotation->second.data() + rotation->second.size() ||
					value >= 16)
				continue;
			const int turned = (static_cast<int>(value) + turn.sign_steps % 16 + 32) % 16;
			rotation->second = std::to_string(turned);
			entry.properties =
					BlockWithProperties::intern_properties(std::move(properties));
		}
	}
	result->voxels.reserve(source.voxels.size());
	for (const auto &voxel : source.voxels) {
		if (voxel.x < 0 || voxel.x >= source.width || voxel.z < 0 ||
				voxel.z >= source.length)
			continue;
		const auto [x, z] = planned_turn.apply(
				voxel.x + shift_x, voxel.z + shift_z, origin_x, origin_z);
		result->voxels.push_back({static_cast<std::int16_t>(x - min_x), voxel.y,
				static_cast<std::int16_t>(z - min_z), voxel.palette_slot});
	}
	if (!part_supports.empty()) {
		std::set<EntryCell> occupied;
		for (const auto &voxel : result->voxels)
			occupied.emplace(voxel.x, voxel.y, voxel.z);
		for (const auto &[source_cell, slot] : part_supports) {
			const auto [x, y, z] = source_cell;
			if (slot >= source.palette.size() ||
					y < std::numeric_limits<std::int16_t>::min() ||
					y > std::numeric_limits<std::int16_t>::max())
				continue;
			const auto mapped = plan.planned.get(x + shift_x, z + shift_z);
			if (!mapped)
				continue;
			const auto [to_x, to_z] = *mapped;
			const EntryCell cell{to_x - min_x, y, to_z - min_z};
			if (std::get<0>(cell) < 0 || std::get<0>(cell) >= result->width ||
					std::get<2>(cell) < 0 || std::get<2>(cell) >= result->length ||
					occupied.contains(cell))
				continue;
			occupied.insert(cell);
			result->voxels.push_back({static_cast<std::int16_t>(std::get<0>(cell)),
					static_cast<std::int16_t>(std::get<1>(cell)),
					static_cast<std::int16_t>(std::get<2>(cell)), slot});
		}
	}
	const auto follows = mark_entry_following_stairs(
			source, *result, origin_x, origin_z, shift_x, shift_z, planned_turn, editor);
	std::set<EntryCell> turned_follows;
	seal_entry_schematics(source, *result, source_height, origin_x, origin_z, shift_x,
			shift_z, planned_turn, min_x, min_z, editor);
	pair_entry_doors(source, *result, origin_x, origin_z, shift_x, shift_z, planned_turn,
			min_x, min_z, editor);
	step_entry_doors_out(*result, editor);
	lay_entry_roof_slopes(source, *result, source_height, origin_x, origin_z, shift_x,
			shift_z, planned_turn, min_x, min_z, follows, turned_follows, editor);
	dress_entry_steps(source, *result, source_height, origin_x, origin_z, shift_x,
			shift_z, planned_turn, min_x, min_z, editor);
	face_entry_slopes(*result, turned_follows, planned_turn, editor);
	clear_entry_door_ways(*result, editor);
	hold_entry_blocks(source, *result, origin_x, origin_z, shift_x, shift_z, planned_turn,
			min_x, min_z, editor);
	join_entry_blocks(*result, editor);
	drop_entry_hanging(source, *result, ground_y);
	auto planned_columns =
			std::make_shared<const EntryPlannedImage>(std::move(plan.planned));
	return {std::move(result), -min_x, -min_z, std::move(planned_columns)};
}

std::vector<EntryTurnFrame> entry_turn_frames(
		const std::vector<building_values::EntryDrawing> &drawings, WorldEditor &editor,
		const Args &args)
{
	std::vector<EntryTurnFrame> frames(drawings.size());
	if (!editor.mg)
		return frames;
	std::vector<std::pair<int, int>> anchors;
	anchors.reserve(drawings.size());
	for (std::size_t i = 0; i < drawings.size(); ++i) {
		const auto &drawing = drawings[i];
		const auto pos = editor.mg->ll_to_pos({drawing.lat, drawing.lon});
		anchors.emplace_back(static_cast<int>(pos.X), static_cast<int>(pos.Y));
		frames[i].world_x = anchors.back().first;
		frames[i].world_z = anchors.back().second;
		frames[i].source_origin_x = drawing.origin[0];
		frames[i].source_origin_z = drawing.origin[2];
		frames[i].group_key = i;
	}
	const auto free_and_unaligned = [&](std::size_t i) {
		const auto &drawing = drawings[i];
		const double relative = args.rotation - drawing.turn;
		const double quarter = std::round(relative / 90.0);
		return drawing.turns_freely && std::abs(relative - quarter * 90.0) > 3.0;
	};
	std::map<std::pair<int, int>, std::vector<std::size_t>> buckets;
	for (std::size_t i = 0; i < drawings.size(); ++i) {
		if (free_and_unaligned(i))
			buckets[{static_cast<int>(std::floor(drawings[i].lat / .02)),
							static_cast<int>(std::floor(drawings[i].lon / .05))}]
					.push_back(i);
	}
	std::vector<std::vector<std::size_t>> adjacent(drawings.size());
	for (std::size_t i = 0; i < drawings.size(); ++i) {
		if (!free_and_unaligned(i))
			continue;
		const auto &a = drawings[i];
		const auto lat_cell = static_cast<int>(std::floor(a.lat / .02));
		const auto lon_cell = static_cast<int>(std::floor(a.lon / .05));
		const double relative = args.rotation - a.turn;
		for (int dy = -1; dy <= 1; ++dy) {
			for (int dx = -1; dx <= 1; ++dx) {
				auto it = buckets.find({lat_cell + dy, lon_cell + dx});
				if (it == buckets.end())
					continue;
				for (const auto j : it->second) {
					if (j <= i)
						continue;
					const auto &b = drawings[j];
					if (a.turn != b.turn || std::abs(a.lat - b.lat) >= .02 ||
							std::abs(a.lon - b.lon) >= .05)
						continue;
					const double dx_world =
							(anchors[j].first - anchors[i].first) / args.scale;
					const double dz_world =
							(anchors[j].second - anchors[i].second) / args.scale;
					const auto [dx_source, dz_source] =
							rotate(dx_world, dz_world, -relative);
					const double ax0 = -a.origin[0], ax1 = ax0 + a.size[0];
					const double az0 = -a.origin[2], az1 = az0 + a.size[2];
					const double bx0 = dx_source - b.origin[0];
					const double bx1 = bx0 + b.size[0];
					const double bz0 = dz_source - b.origin[2];
					const double bz1 = bz0 + b.size[2];
					const double gap_x = std::max(ax0 - bx1, bx0 - ax1);
					const double gap_z = std::max(az0 - bz1, bz0 - az1);
					if (gap_x <= 2.0 && gap_z <= 2.0) {
						adjacent[i].push_back(j);
						adjacent[j].push_back(i);
					}
				}
			}
		}
	}
	std::vector<bool> seen(drawings.size(), false);
	for (std::size_t root = 0; root < drawings.size(); ++root) {
		if (seen[root] || adjacent[root].empty())
			continue;
		std::vector<std::size_t> group{root};
		seen[root] = true;
		for (std::size_t cursor = 0; cursor < group.size(); ++cursor) {
			for (const auto next : adjacent[group[cursor]]) {
				if (!seen[next]) {
					seen[next] = true;
					group.push_back(next);
				}
			}
		}
		if (group.size() < 2 || group.size() > 6)
			continue;
		// Keep the first drawing as the common anchor, as Rust's Group does.
		const auto primary = group.front();
		const auto &first = drawings[primary];
		const double relative = args.rotation - first.turn;
		std::map<std::size_t, std::pair<int, int>> source_at;
		std::map<std::size_t, std::pair<double, double>> precise_at;
		for (const auto i : group) {
			const double dx_world =
					(anchors[i].first - anchors[primary].first) / args.scale;
			const double dz_world =
					(anchors[i].second - anchors[primary].second) / args.scale;
			const auto [dx_source, dz_source] = rotate(dx_world, dz_world, -relative);
			precise_at[i] = {dx_source, dz_source};
			source_at[i] = {static_cast<int>(std::lround(dx_source)),
					static_cast<int>(std::lround(dz_source))};
		}
		const auto bounds = [&] {
			int min_x = std::numeric_limits<int>::max();
			int min_z = min_x;
			int max_x = std::numeric_limits<int>::min();
			int max_z = max_x;
			int above = 0, below = 0;
			for (const auto i : group) {
				const auto &member = drawings[i];
				const auto [member_x, member_z] = source_at[i];
				min_x = std::min(min_x, member_x - member.origin[0]);
				min_z = std::min(min_z, member_z - member.origin[2]);
				max_x = std::max(max_x, member_x - member.origin[0] + member.size[0]);
				max_z = std::max(max_z, member_z - member.origin[2] + member.size[2]);
				above = std::max(above, member.size[1] - member.origin[1]);
				below = std::max(below, member.origin[1]);
			}
			return std::array<int, 6>{min_x, min_z, max_x, max_z, above, below};
		};
		auto [min_x, min_z, max_x, max_z, above, below] = bounds();
		const auto too_large = [&] {
			const auto span_x = static_cast<std::int64_t>(max_x) - min_x;
			const auto span_z = static_cast<std::int64_t>(max_z) - min_z;
			const auto volume = span_x * span_z * std::max(0, above + below);
			return std::max(span_x, span_z) > 512 || volume > (32LL << 20);
		};
		if (too_large())
			continue;
		std::map<std::size_t, std::set<detail::EntryColumn>> member_columns;
		bool columns_loaded = true;
		for (const auto i : group) {
			if (const auto columns = entry_drawing_columns(drawings[i]))
				member_columns.emplace(i, *columns);
			else
				columns_loaded = false;
		}
		if (columns_loaded) {
			std::set<detail::EntryColumn> taken;
			for (const auto i : group) {
				const auto &columns = member_columns.at(i);
				const auto to =
						detail::apart_drawing_columns(taken, columns, precise_at.at(i));
				source_at[i] = to;
				for (const auto &[x, z] : columns)
					taken.emplace(x + to.first, z + to.second);
			}
			const auto adjusted = bounds();
			min_x = adjusted[0];
			min_z = adjusted[1];
			max_x = adjusted[2];
			max_z = adjusted[3];
			above = adjusted[4];
			below = adjusted[5];
		}
		if (too_large())
			continue;
		const auto span_x = static_cast<std::int64_t>(max_x) - min_x;
		const auto span_z = static_cast<std::int64_t>(max_z) - min_z;
		auto claimed_cells = std::make_shared<EntryClaimedCells>();
		claimed_cells->min_x = min_x;
		claimed_cells->min_y = -below;
		claimed_cells->min_z = min_z;
		claimed_cells->width = static_cast<std::size_t>(span_x);
		claimed_cells->height = static_cast<std::size_t>(std::max(0, above + below));
		claimed_cells->length = static_cast<std::size_t>(span_z);
		const auto bit_count =
				claimed_cells->width * claimed_cells->height * claimed_cells->length;
		claimed_cells->bits.resize((bit_count + 63) / 64);
		for (std::size_t rank = 0; rank < group.size(); ++rank) {
			const auto i = group[rank];
			const auto [member_x, member_z] = source_at[i];
			frames[i].world_x = anchors[primary].first;
			frames[i].world_z = anchors[primary].second;
			frames[i].source_origin_x = first.origin[0];
			frames[i].source_origin_z = first.origin[2];
			frames[i].source_shift_x = first.origin[0] + member_x - drawings[i].origin[0];
			frames[i].source_shift_z = first.origin[2] + member_z - drawings[i].origin[2];
			frames[i].group_key = primary;
			frames[i].group_rank = rank;
			frames[i].claimed_cells = claimed_cells;
		}
	}
	return frames;
}

std::filesystem::path asset_path(const Landmark &landmark)
{
	const std::filesystem::path path(
			landmark.schematic_path ? landmark.schematic_path : "");
	if (path.is_absolute())
		return path;
	return assets::path(landmark.schematic_path);
}

std::shared_ptr<const structures::PalettizedSchematic> elizabeth_tower_model()
{
	static const auto model = std::make_shared<const structures::PalettizedSchematic>(
			structures::elizabeth_tower::build());
	return model;
}

std::shared_ptr<const structures::PalettizedSchematic> hollywood_sign_model()
{
	static const auto model = std::make_shared<const structures::PalettizedSchematic>(
			structures::hollywood_sign::build());
	return model;
}

std::shared_ptr<const structures::PalettizedSchematic> stonehenge_model()
{
	static const auto model = std::make_shared<const structures::PalettizedSchematic>(
			structures::stonehenge::build());
	return model;
}

std::shared_ptr<const structures::PalettizedSchematic> colosseum_model()
{
	static const auto model = std::make_shared<const structures::PalettizedSchematic>(
			structures::colosseum::build());
	return model;
}

std::shared_ptr<const structures::PalettizedSchematic> brandenburger_tor_model()
{
	static const auto model = std::make_shared<const structures::PalettizedSchematic>(
			structures::brandenburger_tor::build());
	return model;
}

std::shared_ptr<const structures::PalettizedSchematic> elbphilharmonie_model()
{
	static const auto model = std::make_shared<const structures::PalettizedSchematic>(
			structures::elbphilharmonie::build());
	return model;
}

std::shared_ptr<const structures::PalettizedSchematic> sydney_opera_house_model()
{
	static const auto model = std::make_shared<const structures::PalettizedSchematic>(
			structures::sydney_opera_house::build());
	return model;
}

std::shared_ptr<const structures::PalettizedSchematic> reichstag_model()
{
	static const auto model = std::make_shared<const structures::PalettizedSchematic>(
			structures::reichstag::build());
	return model;
}

std::shared_ptr<const structures::PalettizedSchematic> memorial_square_model()
{
	static const auto model = std::make_shared<const structures::PalettizedSchematic>(
			structures::september_11_memorial::build_square());
	return model;
}

std::shared_ptr<const structures::PalettizedSchematic> memorial_bearing_model()
{
	static const auto model = std::make_shared<const structures::PalettizedSchematic>(
			structures::september_11_memorial::build());
	return model;
}

int scaled_ground_offset(const Landmark &landmark, double scale)
{
	return static_cast<int>(std::lround(landmark.ground_offset * scale));
}

int median_base_y(WorldEditor &editor, const Placement &placement, double scale,
		double rotation_degrees)
{
	std::vector<int> levels;
	levels.reserve(289);
	const auto &landmark = *placement.landmark;
	for (int ix = 0; ix <= 16; ++ix)
		for (int iz = 0; iz <= 16; ++iz) {
			const double mx = landmark.anchor_x +
							  landmark.suppress_half_x * (2.0 * ix / 16.0 - 1.0);
			const double mz = landmark.anchor_z +
							  landmark.suppress_half_z * (2.0 * iz / 16.0 - 1.0);
			auto [dx, dz] = rotate((mx - landmark.anchor_x) * scale,
					(mz - landmark.anchor_z) * scale, rotation_degrees);
			levels.push_back(
					editor.get_ground_level(int(std::lround(placement.world_x + dx)),
							int(std::lround(placement.world_z + dz))));
		}
	std::nth_element(levels.begin(), levels.begin() + levels.size() / 2, levels.end());
	return std::max(levels[levels.size() / 2] + 1 + scaled_ground_offset(landmark, scale),
			world_editor::min_y() + 2);
}

using ModelVoxel = structures::ColumnVoxel;

struct LandmarkModel
{
	std::shared_ptr<structures::PalettizedSchematic> schematic;
	std::shared_ptr<structures::PalettizedSchematic> shared_schematic;
	// Sorted indices make columns contiguous without duplicating the compact
	// palette-indexed voxel records held by the shared asset cache.
	std::vector<std::uint32_t> voxel_order;
	std::vector<std::pair<std::uint32_t, std::uint32_t>> columns;
	std::vector<std::uint32_t> shared_voxel_order;
	std::vector<std::pair<std::uint32_t, std::uint32_t>> shared_columns;
	std::vector<std::uint8_t> excavated;
	std::vector<std::uint32_t> terrain_parts;
	std::size_t terrain_part_count = 0;
	int min_x = 0, max_x = -1, min_z = 0, max_z = -1, max_y = 0;

	std::size_t slot(int x, int z) const
	{
		return static_cast<std::size_t>(x - min_x) +
			   static_cast<std::size_t>(z - min_z) * (max_x - min_x + 1);
	}
	std::pair<const std::uint32_t *, std::size_t> column(int x, int z) const
	{
		if (!schematic || x < min_x || x > max_x || z < min_z || z > max_z)
			return {nullptr, 0};
		const auto &[start, count] = columns[slot(x, z)];
		if (!count)
			return {nullptr, 0};
		return {voxel_order.data() + start, static_cast<std::size_t>(count)};
	}
	const ModelVoxel &voxel(std::uint32_t order_index) const
	{
		return schematic->voxels[voxel_order[order_index]];
	}
	const ModelVoxel &shared_voxel(std::uint32_t order_index) const
	{
		return shared_schematic->voxels[shared_voxel_order[order_index]];
	}
	std::pair<const std::uint32_t *, std::size_t> shared_column(int x, int z) const
	{
		if (!shared_schematic || x < min_x || x > max_x || z < min_z || z > max_z)
			return {nullptr, 0};
		const auto &[start, count] = shared_columns[slot(x, z)];
		if (!count)
			return {nullptr, 0};
		return {shared_voxel_order.data() + start, static_cast<std::size_t>(count)};
	}
};

constexpr std::uint32_t DRAPED_COLUMN = std::numeric_limits<std::uint32_t>::max();
constexpr double LANDMARK_TURN_TOLERANCE_DEG = 3.0;

struct ModelColumn
{
	const std::uint32_t *indices = nullptr;
	std::size_t count = 0;
	bool shared = false;
};

const ModelVoxel &column_voxel(
		const LandmarkModel &model, const ModelColumn &column, std::size_t index)
{
	return column.shared ? model.shared_voxel(column.indices[index])
						 : model.voxel(column.indices[index]);
}

struct CoveredColumns
{
	std::vector<ModelColumn> columns;
	std::uint32_t part = DRAPED_COLUMN;
};

std::pair<double, double> to_model_xz(const Placement &placement, double scale,
		double rotation_degrees, double wx, double wz)
{
	const double dx = (wx - placement.world_x) / scale;
	const double dz = (wz - placement.world_z) / scale;
	const auto [rx, rz] = rotate(dx, dz, -rotation_degrees);
	return {placement.landmark->anchor_x + rx, placement.landmark->anchor_z + rz};
}

std::pair<double, double> to_world_xz(const Placement &placement, double scale,
		double rotation_degrees, double mx, double mz)
{
	const auto [dx, dz] = rotate((mx - placement.landmark->anchor_x) * scale,
			(mz - placement.landmark->anchor_z) * scale, rotation_degrees);
	return {placement.world_x + dx, placement.world_z + dz};
}

std::optional<CoveredColumns> covering_columns(const LandmarkModel &model,
		const Placement &placement, double scale, double rotation_degrees, int wx, int wz)
{
	auto at = [&](int x, int z) -> std::optional<std::pair<ModelColumn, std::uint32_t>> {
		auto [indices, count] = model.column(x, z);
		if (!indices || count == 0)
			return std::nullopt;
		return std::pair{
				ModelColumn{indices, count}, model.terrain_parts[model.slot(x, z)]};
	};
	auto [mx, mz] = to_model_xz(placement, scale, rotation_degrees,
			static_cast<double>(wx) + 0.5, static_cast<double>(wz) + 0.5);
	auto centre = [&]() -> std::optional<CoveredColumns> {
		auto value =
				at(static_cast<int>(std::floor(mx)), static_cast<int>(std::floor(mz)));
		if (!value)
			return std::nullopt;
		return CoveredColumns{{value->first}, value->second};
	};
	if (scale >= 1.0)
		return centre();

	const std::array<std::pair<double, double>, 4> corners{
			{{0.0, 0.0}, {1.0, 0.0}, {0.0, 1.0}, {1.0, 1.0}}};
	std::array<std::pair<double, double>, 4> source_corners;
	for (std::size_t i = 0; i < corners.size(); ++i)
		source_corners[i] = to_model_xz(placement, scale, rotation_degrees,
				wx + corners[i].first, wz + corners[i].second);
	auto span = [&](bool x_axis) {
		double low = std::numeric_limits<double>::infinity();
		double high = -std::numeric_limits<double>::infinity();
		for (const auto &[x, z] : source_corners) {
			const double value = x_axis ? x : z;
			low = std::min(low, value);
			high = std::max(high, value);
		}
		return std::pair{
				static_cast<int>(std::floor(low)), static_cast<int>(std::ceil(high))};
	};
	const auto [x0, x1] = span(true);
	const auto [z0, z1] = span(false);
	CoveredColumns covered;
	std::vector<std::pair<ModelColumn, std::uint32_t>> ranked;
	bool found = false;
	for (int z = z0; z <= z1; ++z)
		for (int x = x0; x <= x1; ++x) {
			auto [cx, cz] = to_world_xz(placement, scale, rotation_degrees,
					static_cast<double>(x) + 0.5, static_cast<double>(z) + 0.5);
			if (static_cast<int>(std::floor(cx)) != wx ||
					static_cast<int>(std::floor(cz)) != wz)
				continue;
			// Rust distinguishes an empty model cell from a world cell that no
			// model-cell centre reaches. The latter may use the centre-sample
			// fallback; the former must remain empty.
			found = true;
			if (auto column = at(x, z))
				ranked.push_back(*column);
		}
	if (ranked.empty()) {
		if (found)
			return std::nullopt;
		return centre();
	}
	auto rank = [&](const auto &entry) {
		const auto &column = entry.first;
		const auto highest = model.voxel(column.indices[column.count - 1]).y;
		return std::pair{highest, column.count};
	};
	std::stable_sort(ranked.begin(), ranked.end(),
			[&](const auto &a, const auto &b) { return rank(a) < rank(b); });
	covered.part = ranked.back().second;
	covered.columns.reserve(ranked.size());
	for (const auto &[column, part] : ranked) {
		(void)part;
		covered.columns.push_back(column);
	}
	return covered;
}

struct ComposedColumn
{
	int low = 0;
	std::vector<std::optional<std::uint8_t>> layers;
};

ComposedColumn compose_columns(const LandmarkModel &model,
		const std::vector<ModelColumn> &columns, int ground_y, double scale,
		const std::vector<BlockWithProperties> &palette)
{
	const auto offset = [scale](int dy) {
		return static_cast<int>(std::lround(dy * scale));
	};
	ComposedColumn out;
	out.low = std::numeric_limits<int>::max();
	for (const auto &column : columns)
		out.low = std::min(out.low, offset(column_voxel(model, column, 0).y - ground_y));
	if (out.low == std::numeric_limits<int>::max())
		out.low = 0;
	std::vector<std::uint8_t> classes;
	for (const auto &column : columns)
		for (std::size_t i = 0; i < column.count; ++i) {
			const auto &voxel = column_voxel(model, column, i);
			const int dy = voxel.y - ground_y;
			const int start = offset(dy);
			const int end = std::max(start + 1, offset(dy + 1));
			const auto &block = palette[voxel.palette_slot];
			const auto &loose = ground_decoration::loose_plant_blocks();
			const std::uint8_t block_class =
					block.block == block_definitions::AIR ? 0
					: std::find(loose.begin(), loose.end(), block.block) != loose.end()
							? 1
					: block.properties ? 2
									   : 3;
			for (int y = start; y < end; ++y) {
				const auto index = static_cast<std::size_t>(y - out.low);
				if (out.layers.size() <= index) {
					out.layers.resize(index + 1);
					classes.resize(index + 1, 0);
				}
				if (!out.layers[index] || block_class >= classes[index]) {
					out.layers[index] = voxel.palette_slot;
					classes[index] = block_class;
				}
			}
		}
	return out;
}

int landmark_door_foot(int dy, double scale)
{
	const auto offset = [scale](int y) {
		return static_cast<int>(std::lround(static_cast<double>(y) * scale));
	};
	return std::max(offset(dy), offset(dy - 1) + 1);
}

ComposedColumn compose_columns_with_doors(const WorldEditor &editor,
		const LandmarkModel &model, const std::vector<ModelColumn> &columns, int ground_y,
		double scale, const std::vector<BlockWithProperties> &palette)
{
	std::vector<std::uint8_t> door_slots(palette.size(), 0);
	for (std::size_t slot = 0; slot < palette.size(); ++slot) {
		auto name = editor.block_name(palette[slot].block).value_or(std::string{});
		if (const auto colon = name.find(':'); colon != std::string::npos)
			name.erase(0, colon + 1);
		door_slots[slot] = name.ends_with("_door");
	}
	const auto is_door = [&](std::uint8_t slot) {
		return slot < door_slots.size() && door_slots[slot] != 0;
	};
	bool has_door = false;
	for (const auto &column : columns)
		for (std::size_t i = 0; i < column.count; ++i)
			has_door = has_door || is_door(column_voxel(model, column, i).palette_slot);
	if (scale == 1.0 || !has_door)
		return compose_columns(model, columns, ground_y, scale, palette);

	std::vector<std::vector<std::uint32_t>> bare_indices(columns.size());
	std::vector<ModelColumn> bare_columns;
	bare_columns.reserve(columns.size());
	for (std::size_t c = 0; c < columns.size(); ++c) {
		const auto &column = columns[c];
		auto &indices = bare_indices[c];
		indices.reserve(column.count);
		for (std::size_t i = 0; i < column.count; ++i) {
			const auto index = column.indices[i];
			if (!is_door(column_voxel(model, column, i).palette_slot))
				indices.push_back(index);
		}
		if (!indices.empty())
			bare_columns.push_back({indices.data(), indices.size(), column.shared});
	}
	auto out = compose_columns(model, bare_columns, ground_y, scale, palette);
	const auto open = [&](std::optional<std::uint8_t> slot) {
		return !slot || palette[*slot].block == block_definitions::AIR ||
			   palette[*slot].block == block_definitions::LIGHT;
	};
	std::vector<int> feet;
	for (const auto &column : columns) {
		for (std::size_t i = 0; i + 1 < column.count; ++i) {
			const auto &lower = column_voxel(model, column, i);
			const auto &upper = column_voxel(model, column, i + 1);
			if (!is_door(lower.palette_slot) || !is_door(upper.palette_slot) ||
					upper.y != lower.y + 1)
				continue;
			if (i > 0) {
				const auto &previous = column_voxel(model, column, i - 1);
				if (is_door(previous.palette_slot) && previous.y + 1 == lower.y)
					continue;
			}
			const int dy = static_cast<int>(lower.y) - ground_y;
			const int foot = landmark_door_foot(dy, scale);
			if (std::any_of(feet.begin(), feet.end(), [&](int existing) {
					return std::abs(foot - existing) == 1 ||
						   std::abs(foot - existing) == 2;
				}))
				continue;
			feet.push_back(foot);
			const ModelVoxel *over = nullptr;
			if (i + 2 < column.count) {
				const auto &candidate = column_voxel(model, column, i + 2);
				if (candidate.y == upper.y + 1)
					over = &candidate;
			}
			if (out.layers.empty() || foot < out.low) {
				const int gap = out.layers.empty() ? 0 : out.low - foot;
				out.layers.insert(
						out.layers.begin(), static_cast<std::size_t>(gap), std::nullopt);
				out.low = foot;
			}
			const auto at = static_cast<std::size_t>(foot - out.low);
			const auto offset = [scale](int y) {
				return static_cast<int>(std::lround(static_cast<double>(y) * scale));
			};
			std::size_t head =
					static_cast<std::size_t>(std::max(offset(dy + 2) - out.low, 0));
			head = std::max(head, at + 2);
			if (over && (at + 2 >= out.layers.size() || open(out.layers[at + 2])))
				head = std::max(head, at + 3);
			out.layers.resize(std::max(out.layers.size(), head));
			if (i > 0 && at > 0) {
				const auto &under = column_voxel(model, column, i - 1);
				if (under.y + 1 == lower.y)
					out.layers[at - 1] = under.palette_slot;
			}
			out.layers[at] = lower.palette_slot;
			out.layers[at + 1] = upper.palette_slot;
			for (std::size_t layer = at + 2; layer < head; ++layer)
				out.layers[layer] = over ? std::optional<std::uint8_t>(over->palette_slot)
										 : std::nullopt;
		}
	}
	return out;
}

bool sturdy_impl(const WorldEditor &editor, Block block)
{
	static constexpr std::string_view thin[] = {"air", "light", "water", "lava", "fire",
			"soul_fire", "ladder", "rail", "snow", "scaffolding", "anvil", "hopper",
			"grindstone", "lectern", "chain", "iron_chain", "cobweb", "vine", "cauldron",
			"chest", "bell", "short_grass", "tall_grass", "fern", "large_fern",
			"dead_bush", "lantern", "soul_lantern", "torch", "end_rod", "lightning_rod",
			"flower_pot", "cactus", "bamboo", "sugar_cane", "lily_pad", "kelp",
			"seagrass", "poppy", "dandelion", "allium", "cornflower", "sunflower",
			"lilac", "peony", "lily_of_the_valley", "barrier", "carved_pumpkin",
			"jack_o_lantern", "melon", "pumpkin"};
	static constexpr std::string_view thin_kinds[] = {"slab", "stairs", "wall", "fence",
			"gate", "pane", "bars", "trapdoor", "door", "carpet", "button", "plate",
			"torch", "banner", "sign", "leaves", "head", "skull", "bed", "candle",
			"pickle", "sapling", "tulip", "orchid", "bluet", "daisy", "bush", "flower",
			"box"};
	// Also recognize backend blocks not represented by a canonical Arnis constant.
	// Do not return "sturdy" here: backend aliases can obscure the canonical type
	// checked by the block-ID tables below.
	if (const auto name = editor.block_name(block)) {
		std::string_view short_name(*name);
		if (const auto colon = short_name.find(':'); colon != std::string_view::npos)
			short_name.remove_prefix(colon + 1);
		if (short_name.starts_with("potted_"))
			return false;
		if (std::find(std::begin(thin), std::end(thin), short_name) != std::end(thin))
			return false;
		const auto underscore = short_name.rfind('_');
		const auto kind = underscore == std::string_view::npos
								  ? short_name
								  : short_name.substr(underscore + 1);
		if (std::find(std::begin(thin_kinds), std::end(thin_kinds), kind) !=
				std::end(thin_kinds))
			return false;
	}
	using namespace block_definitions;
	static const Block thin_blocks[] = {AIR, WATER, LAVA, FIRE, LIGHT, RAIL, POWERED_RAIL,
			IRON_BARS, CHAIN_X, OAK_LEAVES, BIRCH_LEAVES, SPRUCE_LEAVES, DARK_OAK_LEAVES,
			JUNGLE_LEAVES, ACACIA_LEAVES, CHERRY_LEAVES, LADDER, SNOW_LAYER, SCAFFOLDING,
			ANVIL, HOPPER, GRINDSTONE, LECTERN, COBWEB, VINE, CAULDRON, CHEST, GRASS,
			FERN, DEAD_BUSH, LANTERN, SOUL_LANTERN, END_ROD, LIGHTNING_ROD, FLOWER_POT,
			CACTUS, SUGAR_CANE, LILY_PAD, KELP, SEAGRASS, BLUE_FLOWER, CORNFLOWER, ALLIUM,
			LILY_OF_THE_VALLEY, RED_FLOWER, YELLOW_FLOWER, BARRIER, MELON, PUMPKIN,
			REDSTONE_TORCH, TALL_GRASS_BOTTOM, TALL_GRASS_TOP, SUNFLOWER_LOWER,
			SUNFLOWER_UPPER, LILAC_LOWER, LILAC_UPPER, PEONY_LOWER, PEONY_UPPER,
			ORANGE_TULIP, RED_TULIP, OXEYE_DAISY};
	static const Block thin_shapes[] = {ACACIA_TRAPDOOR, ANDESITE_SLAB, ANDESITE_STAIRS,
			BAMBOO_SLAB, BAMBOO_STAIRS, BIRCH_BUTTON, BIRCH_DOOR, BIRCH_FENCE,
			BIRCH_FENCE_GATE, BIRCH_PRESSURE_PLATE, BIRCH_TRAPDOOR, BLACKSTONE_SLAB,
			BLACKSTONE_STAIRS, BRICK_SLAB, BRICK_STAIRS, CHERRY_SLAB, CHERRY_STAIRS,
			COBBLED_DEEPSLATE_SLAB, COBBLED_DEEPSLATE_STAIRS, COBBLESTONE_SLAB,
			COBBLESTONE_STAIRS, CRIMSON_SLAB, CRIMSON_STAIRS, CUT_SANDSTONE_SLAB,
			CYAN_CARPET, DARK_OAK_BUTTON, DARK_OAK_DOOR_LOWER, DARK_OAK_DOOR_UPPER,
			DARK_OAK_FENCE, DARK_OAK_FENCE_GATE, DARK_OAK_PRESSURE_PLATE, DARK_OAK_SLAB,
			DARK_OAK_STAIRS, DARK_OAK_TRAPDOOR, DARK_PRISMARINE_SLAB,
			DARK_PRISMARINE_STAIRS, DEEPSLATE_BRICK_STAIRS, DEEPSLATE_TILE_SLAB,
			DEEPSLATE_TILE_STAIRS, DIORITE_STAIRS, EARTH_FENCE_BARBED,
			EARTH_FENCE_CHAINLINK, EARTH_FENCE_PICKET, EARTH_FENCE_WROUGHT,
			END_STONE_BRICK_SLAB, END_STONE_BRICK_STAIRS, GRANITE_STAIRS, GREEN_CARPET,
			IRON_DOOR, IRON_TRAPDOOR, JUNGLE_FENCE, JUNGLE_SLAB, JUNGLE_STAIRS,
			JUNGLE_TRAPDOOR, LIGHT_BLUE_CARPET, LIGHT_GRAY_CARPET, MANGROVE_SLAB,
			MANGROVE_STAIRS, MOSSY_COBBLESTONE_SLAB, MOSSY_COBBLESTONE_STAIRS,
			MOSSY_STONE_BRICK_SLAB, MOSSY_STONE_BRICK_STAIRS, MUD_BRICK_SLAB,
			MUD_BRICK_STAIRS, NETHER_BRICK_FENCE, NETHER_BRICK_SLAB, NETHER_BRICK_STAIRS,
			OAK_BUTTON, OAK_DOOR, OAK_DOOR_UPPER, OAK_FENCE, OAK_FENCE_GATE,
			OAK_PRESSURE_PLATE, OAK_SLAB, OAK_SLAB_TOP, OAK_STAIRS, OAK_TRAPDOOR,
			OAK_TRAPDOOR_OPEN_EAST, OAK_TRAPDOOR_OPEN_NORTH, OAK_TRAPDOOR_OPEN_SOUTH,
			OAK_TRAPDOOR_OPEN_WEST, PALE_OAK_TRAPDOOR, POLISHED_ANDESITE_SLAB,
			POLISHED_ANDESITE_STAIRS, POLISHED_BLACKSTONE_BRICK_STAIRS,
			POLISHED_BLACKSTONE_BUTTON, POLISHED_BLACKSTONE_PRESSURE_PLATE,
			POLISHED_BLACKSTONE_SLAB, POLISHED_DEEPSLATE_SLAB, POLISHED_DEEPSLATE_STAIRS,
			POLISHED_DIORITE_SLAB, POLISHED_DIORITE_STAIRS, POLISHED_GRANITE_SLAB,
			POLISHED_GRANITE_STAIRS, PURPUR_SLAB, PURPUR_STAIRS, QUARTZ_SLAB_TOP,
			QUARTZ_STAIRS, RED_NETHER_BRICK_SLAB, RED_NETHER_BRICK_STAIRS, SEA_PICKLE,
			SMOOTH_QUARTZ_SLAB, SMOOTH_QUARTZ_STAIRS, SMOOTH_RED_SANDSTONE_SLAB,
			SMOOTH_SANDSTONE_STAIRS, SMOOTH_STONE_SLAB, SPRUCE_BUTTON, SPRUCE_DOOR_LOWER,
			SPRUCE_DOOR_UPPER, SPRUCE_FENCE, SPRUCE_FENCE_GATE, SPRUCE_SLAB,
			SPRUCE_STAIRS, SPRUCE_TRAPDOOR, STONE_BLOCK_SLAB, STONE_BRICK_SLAB,
			STONE_BRICK_STAIRS, STONE_BUTTON, STONE_PRESSURE_PLATE, STONE_STAIRS,
			WARPED_SLAB, WARPED_STAIRS, WARPED_TRAPDOOR, WAXED_CUT_COPPER_STAIRS,
			WAXED_EXPOSED_CUT_COPPER_SLAB, WAXED_EXPOSED_CUT_COPPER_STAIRS,
			WAXED_OXIDIZED_CUT_COPPER_SLAB, WAXED_OXIDIZED_CUT_COPPER_STAIRS, WHITE_BED};
	static const Block thin_walls[] = {ANDESITE_WALL, BLACKSTONE_WALL, BRICK_WALL,
			COBBLESTONE_WALL, DEEPSLATE_TILE_WALL, DIORITE_WALL, END_STONE_BRICK_WALL,
			MOSSY_COBBLESTONE_WALL, MOSSY_STONE_BRICK_WALL, NETHER_BRICK_WALL,
			POLISHED_DEEPSLATE_WALL, SANDSTONE_WALL, STONE_BRICK_WALL};
	const auto listed = [block](const Block *begin, const Block *end) {
		return std::find(begin, end, block) != end;
	};
	return !listed(std::begin(thin_blocks), std::end(thin_blocks)) &&
		   !listed(std::begin(thin_shapes), std::end(thin_shapes)) &&
		   !listed(std::begin(thin_walls), std::end(thin_walls));
}

LandmarkModel make_model(const WorldEditor &editor,
		std::shared_ptr<const structures::PalettizedSchematic> schematic,
		const Landmark &landmark,
		std::shared_ptr<const structures::PalettizedSchematic> shared_schematic = {})
{
	LandmarkModel model;
	if (schematic)
		model.schematic = std::make_shared<structures::PalettizedSchematic>(*schematic);
	if (shared_schematic) {
		if (!model.schematic || shared_schematic->width != model.schematic->width ||
				shared_schematic->length != model.schematic->length)
			throw std::runtime_error("shared walls are not drawn in the model's box");
		if (model.schematic->palette.size() + shared_schematic->palette.size() > 256)
			throw std::runtime_error("more than 256 blocks with the shared walls");
		model.shared_schematic =
				std::make_shared<structures::PalettizedSchematic>(*shared_schematic);
		const auto palette_base = model.schematic->palette.size();
		model.schematic->palette.insert(model.schematic->palette.end(),
				model.shared_schematic->palette.begin(),
				model.shared_schematic->palette.end());
		for (auto &voxel : model.shared_schematic->voxels)
			voxel.palette_slot =
					static_cast<std::uint8_t>(voxel.palette_slot + palette_base);
	}
	if (!model.schematic || model.schematic->voxels.empty())
		return model;
	const auto &voxels = model.schematic->voxels;
	model.min_x = model.max_x = voxels.front().x;
	model.min_z = model.max_z = voxels.front().z;
	for (const auto &voxel : voxels) {
		model.min_x = std::min(model.min_x, int(voxel.x));
		model.max_x = std::max(model.max_x, int(voxel.x));
		model.min_z = std::min(model.min_z, int(voxel.z));
		model.max_z = std::max(model.max_z, int(voxel.z));
		model.max_y = std::max(model.max_y, int(voxel.y));
	}
	if (model.shared_schematic && !model.shared_schematic->voxels.empty())
		for (const auto &voxel : model.shared_schematic->voxels) {
			model.min_x = std::min(model.min_x, int(voxel.x));
			model.max_x = std::max(model.max_x, int(voxel.x));
			model.min_z = std::min(model.min_z, int(voxel.z));
			model.max_z = std::max(model.max_z, int(voxel.z));
			model.max_y = std::max(model.max_y, int(voxel.y));
		}
	// Sponge schematics preserve authored palettes, but most viewers do not
	// recalculate fence/wall/pane states. Rebuild those states from neighboring
	// schematic voxels before indexing columns, matching Rust's model pass.
	{
		using Cell = std::tuple<std::int16_t, std::int16_t, std::int16_t>;
		std::map<Cell, std::uint8_t> cells;
		for (const auto &voxel : voxels)
			cells.insert_or_assign(Cell{voxel.x, voxel.y, voxel.z}, voxel.palette_slot);
		if (model.shared_schematic)
			for (const auto &voxel : model.shared_schematic->voxels)
				cells.insert_or_assign(
						Cell{voxel.x, voxel.y, voxel.z}, voxel.palette_slot);
		std::map<std::pair<std::uint8_t, std::array<bool, 4>>, std::uint8_t> joined_slots;
		const std::array<std::pair<int, int>, 4> sides{
				{{0, -1}, {0, 1}, {1, 0}, {-1, 0}}};
		const auto join_voxel = [&](ModelVoxel &voxel) {
			const auto authored_slot = voxel.palette_slot;
			const auto block = model.schematic->palette[authored_slot].block;
			if (!connected_blocks::is_connectable(editor, block))
				return;
			std::array<bool, 4> joined{};
			for (std::size_t i = 0; i < sides.size(); ++i) {
				const auto [dx, dz] = sides[i];
				auto neighbour = cells.find(Cell{voxel.x + dx, voxel.y, voxel.z + dz});
				if (neighbour == cells.end())
					continue;
				const auto other = model.schematic->palette[neighbour->second].block;
				joined[i] = connected_blocks::joins(editor, block, other) ||
							sturdy_impl(editor, other);
			}
			auto key = std::make_pair(authored_slot, joined);
			auto found = joined_slots.find(key);
			if (found != joined_slots.end()) {
				voxel.palette_slot = found->second;
				return;
			}
			if (model.schematic->palette.size() >= 256)
				return;
			auto fresh = connected_blocks::joined(editor, block, joined);
			const auto &authored = model.schematic->palette[authored_slot];
			if (authored.properties) {
				auto properties =
						fresh.properties ? *fresh.properties : BlockProperties{};
				for (const auto *side : {"north", "south", "east", "west"}) {
					auto old = authored.properties->find(side);
					auto current = properties.find(side);
					if (old != authored.properties->end() && old->second == "tall" &&
							current != properties.end() && current->second == "low")
						current->second = "tall";
				}
				for (const auto *key_name : {"up", "waterlogged"}) {
					auto old = authored.properties->find(key_name);
					if (old != authored.properties->end() && old->second == "true" &&
							properties.contains(key_name))
						properties[key_name] = "true";
				}
				fresh.properties =
						BlockWithProperties::intern_properties(std::move(properties));
			}
			const auto next_slot =
					static_cast<std::uint8_t>(model.schematic->palette.size());
			model.schematic->palette.push_back(std::move(fresh));
			joined_slots.emplace(std::move(key), next_slot);
			voxel.palette_slot = next_slot;
		};
		for (auto &voxel : model.schematic->voxels)
			join_voxel(voxel);
		if (model.shared_schematic)
			for (auto &voxel : model.shared_schematic->voxels)
				join_voxel(voxel);
	}
	const auto width = static_cast<std::size_t>(model.max_x - model.min_x + 1);
	const auto length = static_cast<std::size_t>(model.max_z - model.min_z + 1);
	const auto cell_count = width * length;
	model.columns.assign(cell_count, {0, 0});
	if (model.shared_schematic)
		model.shared_columns.assign(cell_count, {0, 0});
	model.voxel_order.resize(voxels.size());
	std::iota(model.voxel_order.begin(), model.voxel_order.end(), 0);
	std::sort(model.voxel_order.begin(), model.voxel_order.end(), [&](auto a, auto b) {
		const auto &lhs = voxels[a];
		const auto &rhs = voxels[b];
		return std::tie(lhs.x, lhs.z, lhs.y) < std::tie(rhs.x, rhs.z, rhs.y);
	});
	std::vector<std::uint8_t> marker(cell_count, 0);
	std::vector<Block> marker_blocks;
	for (const auto &name : landmark.interior_markers)
		marker_blocks.push_back(structures::resolve_schem_block(name));
	for (std::size_t start = 0; start < model.voxel_order.size();) {
		const auto &first = model.voxel(static_cast<std::uint32_t>(start));
		const auto x = first.x;
		const auto z = first.z;
		std::size_t end = start + 1;
		while (end < model.voxel_order.size() &&
				model.voxel(static_cast<std::uint32_t>(end)).x == x &&
				model.voxel(static_cast<std::uint32_t>(end)).z == z)
			++end;
		const auto index = model.slot(x, z);
		model.columns[index] = {static_cast<std::uint32_t>(start),
				static_cast<std::uint32_t>(end - start)};
		for (std::size_t i = start; i < end; ++i) {
			const auto &voxel = model.voxel(static_cast<std::uint32_t>(i));
			if (std::find(marker_blocks.begin(), marker_blocks.end(),
						model.schematic->palette[voxel.palette_slot].block) !=
					marker_blocks.end())
				marker[index] = 1;
		}
		start = end;
	}
	if (model.shared_schematic) {
		model.shared_voxel_order.resize(model.shared_schematic->voxels.size());
		std::iota(model.shared_voxel_order.begin(), model.shared_voxel_order.end(), 0);
		std::sort(model.shared_voxel_order.begin(), model.shared_voxel_order.end(),
				[&](auto a, auto b) {
					const auto &lhs = model.shared_schematic->voxels[a];
					const auto &rhs = model.shared_schematic->voxels[b];
					return std::tie(lhs.x, lhs.z, lhs.y) < std::tie(rhs.x, rhs.z, rhs.y);
				});
		for (std::size_t start = 0; start < model.shared_voxel_order.size();) {
			const auto &first = model.shared_voxel(static_cast<std::uint32_t>(start));
			const auto x = first.x;
			const auto z = first.z;
			std::size_t end = start + 1;
			while (end < model.shared_voxel_order.size() &&
					model.shared_voxel(static_cast<std::uint32_t>(end)).x == x &&
					model.shared_voxel(static_cast<std::uint32_t>(end)).z == z)
				++end;
			model.shared_columns[model.slot(x, z)] = {static_cast<std::uint32_t>(start),
					static_cast<std::uint32_t>(end - start)};
			start = end;
		}
	}
	if (landmark.on_terrain) {
		model.terrain_parts.assign(cell_count, DRAPED_COLUMN);
		std::vector<std::uint8_t> standing(cell_count, 0);
		for (std::size_t slot = 0; slot < cell_count; ++slot) {
			const auto [first, count] = model.columns[slot];
			if (count == 0)
				continue;
			const auto &highest =
					model.voxel(static_cast<std::uint32_t>(first + count - 1));
			standing[slot] = highest.y > landmark.ground_y + 1;
		}
		std::vector<std::size_t> stack;
		for (std::size_t start = 0; start < cell_count; ++start) {
			if (!standing[start] || model.terrain_parts[start] != DRAPED_COLUMN)
				continue;
			const auto part = static_cast<std::uint32_t>(model.terrain_part_count++);
			model.terrain_parts[start] = part;
			stack.push_back(start);
			while (!stack.empty()) {
				const auto current = stack.back();
				stack.pop_back();
				const auto x = static_cast<int>(current % width);
				const auto z = static_cast<int>(current / width);
				for (int dz = -1; dz <= 1; ++dz)
					for (int dx = -1; dx <= 1; ++dx) {
						const int nx = x + dx, nz = z + dz;
						if (nx < 0 || nz < 0 || nx >= static_cast<int>(width) ||
								nz >= static_cast<int>(length))
							continue;
						const auto next = static_cast<std::size_t>(nz) * width + nx;
						if (!standing[next] || model.terrain_parts[next] != DRAPED_COLUMN)
							continue;
						model.terrain_parts[next] = part;
						stack.push_back(next);
					}
			}
		}
	}

	// Flood the non-marker cells from the model boundary; enclosed space is the
	// landmark interior. This mirrors Rust's marker-ring excavation semantics.
	if (marker_blocks.empty()) {
		model.excavated.assign(cell_count, 1);
	} else {
		model.excavated = fill_enclosed(marker, width, length);
		const auto radius =
				static_cast<std::size_t>(std::max(0, landmark.ground_overlap));
		if (radius) {
			std::vector<std::uint8_t> eroded(cell_count, 0), second(cell_count, 0);
			for (std::size_t z = 0; z < length; ++z)
				for (std::size_t x = radius; x + radius < width; ++x) {
					bool inside = true;
					for (std::size_t k = x - radius; k <= x + radius && inside; ++k)
						inside = model.excavated[z * width + k] != 0;
					eroded[z * width + x] = inside;
				}
			for (std::size_t z = radius; z + radius < length; ++z)
				for (std::size_t x = 0; x < width; ++x) {
					bool inside = true;
					for (std::size_t k = z - radius; k <= z + radius && inside; ++k)
						inside = eroded[k * width + x] != 0;
					second[z * width + x] = inside;
				}
			model.excavated.swap(second);
		}
	}
	return model;
}
} // namespace

std::vector<std::pair<int, int>> drawn_columns(
		const PrescanResult &plan, double scale, double rotation_degrees)
{
	std::set<std::pair<int, int>> cells;
	if (scale <= 0.0 || !std::isfinite(scale) || !std::isfinite(rotation_degrees))
		return {};
	for (const auto &placement : plan.placements) {
		if (!placement.landmark)
			continue;
		const auto &landmark = *placement.landmark;
		const double model_rotation = landmark.drawing_rotation
											  ? *landmark.drawing_rotation
									  : landmark.turn ? 0.0
													  : rotation_degrees;
		std::shared_ptr<const structures::PalettizedSchematic> schematic;
		try {
			if (landmark.prepared_schematic)
				schematic = landmark.prepared_schematic;
			else if (landmark.built_model)
				schematic = landmark.built_model();
			else
				schematic = structures::load_palettized_cached(asset_path(landmark));
		} catch (...) {
			continue;
		}
		if (!schematic)
			continue;
		const auto add = [&](const structures::PalettizedSchematic &model) {
			for (const auto &voxel : model.voxels) {
				const auto [dx, dz] = rotate(
						(static_cast<double>(voxel.x) + 0.5 - landmark.anchor_x) * scale,
						(static_cast<double>(voxel.z) + 0.5 - landmark.anchor_z) * scale,
						model_rotation);
				cells.emplace(static_cast<int>(std::floor(placement.world_x + dx)),
						static_cast<int>(std::floor(placement.world_z + dz)));
			}
		};
		add(*schematic);
		if (landmark.shared_schematic_path) {
			try {
				if (const auto shared = structures::load_palettized_cached(
							assets::path(landmark.shared_schematic_path)))
					add(*shared);
			} catch (...) {
				// The model placement reports a shared-schematic error separately.
			}
		}
	}
	const auto occupied = cells;
	for (const auto &[x, z] : occupied)
		for (int dz = -1; dz <= 1; ++dz)
			for (int dx = -1; dx <= 1; ++dx)
				cells.emplace(x + dx, z + dz);
	return {cells.begin(), cells.end()};
}

NeighbourColumns neighbours_kept(const PrescanResult &plan,
		const std::vector<ProcessedElement> &elements, double scale,
		double rotation_degrees, const std::function<bool(const Key &)> &standing)
{
	NeighbourColumns result(plan.placements.size());
	if (scale <= 0.0 || !std::isfinite(scale) || !std::isfinite(rotation_degrees))
		return result;
	struct DrawnModel
	{
		model_footprint::Bounds bounds;
		std::set<std::pair<int, int>> cells;
	};
	std::vector<std::optional<DrawnModel>> drawings(plan.placements.size());
	for (std::size_t placement_index = 0; placement_index < plan.placements.size();
			++placement_index) {
		const auto &placement = plan.placements[placement_index];
		// Rust's Source::Drawing is represented by a prepared dynamic landmark in
		// C++; authored catalogue schematics do not preserve neighbouring walls.
		if (!placement.landmark || !placement.dynamic_owner ||
				!placement.landmark->prepared_schematic)
			continue;
		const auto &landmark = *placement.landmark;
		const double model_rotation_degrees = landmark.drawing_rotation
													  ? *landmark.drawing_rotation
											  : landmark.turn ? 0.0
															  : rotation_degrees;
		std::set<std::pair<int, int>> drawn;
		auto add_drawing = [&](const structures::PalettizedSchematic &schematic) {
			for (const auto &voxel : schematic.voxels) {
				const auto [dx, dz] = rotate(
						(static_cast<double>(voxel.x) + 0.5 - landmark.anchor_x) * scale,
						(static_cast<double>(voxel.z) + 0.5 - landmark.anchor_z) * scale,
						model_rotation_degrees);
				drawn.emplace(static_cast<int>(std::floor(placement.world_x + dx)),
						static_cast<int>(std::floor(placement.world_z + dz)));
			}
		};
		add_drawing(*landmark.prepared_schematic);
		if (landmark.shared_schematic_path) {
			try {
				if (const auto shared = structures::load_palettized_cached(
							assets::path(landmark.shared_schematic_path)))
					add_drawing(*shared);
			} catch (...) {
				// The placement path reports shared-schematic load errors.
			}
		}
		if (drawn.empty())
			continue;
		DrawnModel model;
		model.bounds = {std::numeric_limits<int>::max(), std::numeric_limits<int>::max(),
				std::numeric_limits<int>::min(), std::numeric_limits<int>::min()};
		model.cells = std::move(drawn);
		for (const auto &[x, z] : model.cells) {
			model.bounds.min_x = std::min(model.bounds.min_x, x);
			model.bounds.min_z = std::min(model.bounds.min_z, z);
			model.bounds.max_x = std::max(model.bounds.max_x, x);
			model.bounds.max_z = std::max(model.bounds.max_z, z);
		}
		drawings[placement_index] = std::move(model);
	}
	const int deep = std::max(1, static_cast<int>(std::round(scale)));
	const auto cleared = [&](const std::pair<int, int> &cell) {
		return std::any_of(drawings.begin(), drawings.end(), [&](const auto &drawing) {
			return drawing && drawing->bounds.contains(cell.first, cell.second) &&
				   drawing->cells.contains(cell);
		});
	};
	for (std::size_t placement_index = 0; placement_index < plan.placements.size();
			++placement_index) {
		if (!drawings[placement_index])
			continue;
		const auto &drawing = *drawings[placement_index];
		const auto drawn = [&](const std::pair<int, int> &cell) {
			return drawing.bounds.contains(cell.first, cell.second) &&
				   drawing.cells.contains(cell);
		};
		for (const auto &element : elements) {
			const auto &tags = element.tags();
			if ((!tags.contains("building") && !tags.contains("building:part")) ||
					buildings::is_underground_building(tags))
				continue;
			const Key key{std::string(element.kind()), element.id()};
			if (!standing(key))
				continue;
			const auto element_bounds = model_footprint::element_bounds(element);
			if (!element_bounds)
				continue;
			const model_footprint::Bounds overlap{
					std::max(element_bounds->min_x, drawing.bounds.min_x),
					std::max(element_bounds->min_z, drawing.bounds.min_z),
					std::min(element_bounds->max_x, drawing.bounds.max_x),
					std::min(element_bounds->max_z, drawing.bounds.max_z)};
			if (overlap.min_x > overlap.max_x || overlap.min_z > overlap.max_z)
				continue;
			auto &kept = result[placement_index];
			const auto neighbours =
					model_footprint::walls_among(element, overlap, drawn, cleared, deep);
			kept.insert(kept.end(), neighbours.begin(), neighbours.end());
		}
		std::sort(result[placement_index].begin(), result[placement_index].end());
		result[placement_index].erase(std::unique(result[placement_index].begin(),
											  result[placement_index].end()),
				result[placement_index].end());
	}
	return result;
}

bool sturdy(const WorldEditor &editor, Block block)
{
	return sturdy_impl(editor, block);
}

std::unordered_set<std::uint64_t> replaced_doors(
		const std::vector<ProcessedElement> &elements,
		const std::vector<std::pair<std::string, std::uint64_t>> &suppressed,
		const std::function<bool(const std::pair<std::string, std::uint64_t> &)> &drawn)
{
	std::unordered_set<std::uint64_t> doors;
	if (suppressed.empty())
		return doors;
	const auto is_suppressed = [&](const ProcessedElement &element) {
		return contains(suppressed, {element.kind(), element.id()});
	};
	const auto collect_entrances = [&](const ProcessedElement &element, auto &&found) {
		const auto collect_way = [&](const ProcessedWay &way) {
			for (const auto &node : way.nodes)
				if (node.tags.contains("door") || node.tags.contains("entrance"))
					found(node.id);
		};
		if (element.is_way()) {
			collect_way(element.as_way());
		} else if (element.is_relation()) {
			const auto &relation = element.as_relation();
			const bool is_building_relation = relation.tags.contains("type") &&
											  relation.tags.at("type") == "building";
			for (const auto &member : relation.members) {
				if (!member.way)
					continue;
				const auto &tags = member.way->tags;
				const bool member_is_building =
						tags.contains("building") || tags.contains("building:part");
				if (!is_building_relation || !member_is_building)
					collect_way(*member.way);
			}
		}
	};
	for (const auto &element : elements) {
		if (!is_suppressed(element))
			continue;
		collect_entrances(element, [&](std::uint64_t id) { doors.insert(id); });
	}
	if (doors.empty())
		return doors;
	for (const auto &element : elements) {
		const auto &tags = element.tags();
		if ((!tags.contains("building") && !tags.contains("building:part")) ||
				!drawn({element.kind(), element.id()}))
			continue;
		collect_entrances(element, [&](std::uint64_t id) { doors.erase(id); });
	}
	return doors;
}

const std::vector<Landmark> &catalogue()
{
	static const std::vector<Landmark> entries = [] {
		std::vector<Landmark> result = {
				{"Olympiastadion M\xC3\xBCnchen", "Q131610",
						{{"way", 419656920}, {"way", 117479842}, {"way", 117479843},
								{"way", 117479845}, {"way", 117479850},
								{"way", 117479852}, {"way", 117479855},
								{"way", 117479856}, {"way", 117479858}},
						"assets/structures/landmarks/olympiastadion_munich.schem",
						48.1731023, 11.5464961, 189.5, 201.5, 3, -9,
						{"light_gray_concrete"}, 1, 135., 145., 217, 84},
				{"Olympiahalle", "Q48849",
						{{"way", 303099272}, {"way", 15805226}, {"way", 302726370},
								{"way", 117477621}, {"way", 117470701},
								{"way", 117468801}, {"way", 117468806},
								{"way", 117470696}, {"way", 117470697},
								{"way", 117470698}, {"way", 117470700},
								{"way", 117470703}, {"way", 117470705},
								{"way", 117470707}, {"way", 117470708},
								{"way", 117470709}, {"way", 117470711},
								{"way", 117470712}, {"way", 117470713},
								{"way", 117470714}, {"way", 117477617},
								{"way", 117479853}, {"way", 117523417},
								{"way", 117523419}, {"way", 117524350},
								{"way", 118239000}, {"way", 118241446},
								{"way", 118241447}, {"way", 118241448},
								{"way", 118241449}, {"way", 118241450},
								{"way", 118241451}, {"way", 360117190},
								{"way", 360117191}, {"way", 360117192},
								{"way", 360117193}, {"way", 360117194},
								{"way", 360341546}, {"way", 360341549},
								{"way", 360341552}, {"way", 360341554},
								{"way", 360341560}, {"way", 360341561},
								{"way", 360341564}},
						"assets/structures/landmarks/olympiahalle_munich.schem",
						48.1749248, 11.5500614, 222.2, 176.3, 13, 0, {"polished_basalt"},
						0, 60., 50., 238, 61},
				{"Olympia-Schwimmhalle", "Q3882013",
						{{"way", 227012665}, {"way", 15805217}, {"way", 117468809},
								{"way", 117470710}, {"way", 117479859},
								{"way", 118153987}, {"way", 118153988},
								{"way", 118153989}, {"way", 118153990},
								{"way", 118153991}, {"way", 118153992},
								{"way", 118153993}, {"way", 118161792},
								{"way", 118161796}, {"way", 269819552},
								{"way", 117468804}, {"way", 117468800},
								{"way", 117468805}, {"way", 117468808},
								{"way", 117468810}, {"way", 360117188},
								{"way", 360117189}, {"way", 360341557}},
						"assets/structures/landmarks/olympia_schwimmhalle_munich.schem",
						48.1735528, 11.5515367, 97.9, 114.9, 12, 0, {"polished_basalt"},
						0, 40., 55., 135, 69},
				{"Olympiaturm", "Q599148", {{"way", 164084344}},
						"assets/structures/landmarks/olympiaturm_munich.schem",
						48.1744171, 11.5537557, 15.5, 15.5, 0, 0, {}, 0, 22., 22., 22,
						291},
				{"Elizabeth Tower", "Q41225", {{"way", 123557148}}, nullptr, 51.5007012,
						-0.1245730, 8.5, 8.5, 0, 0, {}, 0, 8.0, 8.0, 13, 96,
						&elizabeth_tower_model},
				{"Hollywood Sign", "Q180376",
						{{"way", 125433362}, {"way", 125433363}, {"way", 125433364},
								{"way", 125433365}, {"way", 125433366},
								{"way", 125433367}, {"way", 125433369},
								{"way", 125433370}, {"way", 125433372}},
						nullptr, 34.1340991, -118.3216520,
						structures::hollywood_sign::ANCHOR_X,
						structures::hollywood_sign::ANCHOR_Z,
						structures::hollywood_sign::GROUND, 0, {}, 0, 56.0, 10.0, 58, 14,
						&hollywood_sign_model, true},
				{"Stonehenge", "Q39671",
						{{"node", 11959515807}, {"node", 11959515808},
								{"node", 11959515809}, {"node", 11959515810}},
						nullptr, 51.1788604, -1.8262036, structures::stonehenge::CENTRE_X,
						structures::stonehenge::CENTRE_Z, structures::stonehenge::GROUND,
						0, {}, 0, 62.0, 62.0, 162, 8, &stonehenge_model, true},
				{"Colosseum", "Q10285", {{"relation", 1834818}}, nullptr, 41.8902368,
						12.4923291, structures::colosseum::CX, structures::colosseum::CZ,
						structures::colosseum::GROUND, -1, {"tuff"}, 0, 92.0, 80.0, 100,
						49, &colosseum_model},
				{"Brandenburger Tor", "Q82425",
						{{"way", 518071791}, {"relation", 7288267}}, nullptr, 52.5162719,
						13.3777022, structures::brandenburger_tor::GATE_X + 0.5,
						structures::brandenburger_tor::GATE_Z + 0.5, 0, 0, {}, 0, 30.0,
						38.0, 46, 26, &brandenburger_tor_model},
				{"Elbphilharmonie", "Q673223", {{"way", 24981342}}, nullptr, 53.5412506,
						9.9841032, 60.0, 44.5, structures::elbphilharmonie::GROUND, 0, {},
						0, 57.5, 41.5, 72, 100, &elbphilharmonie_model},
				{"Sydney Opera House", "Q45178", {{"relation", 9596872}}, nullptr,
						-33.8570246, 151.2151918, 90.0, 105.0,
						structures::sydney_opera_house::GROUND, -1, {}, 0, 72.0, 102.0,
						155, 64, &sydney_opera_house_model},
				{"Reichstagsgebäude", "Q151897", {{"relation", 2201742}}, nullptr,
						52.5185957, 13.3760984, structures::reichstag::ANCHOR_X,
						structures::reichstag::ANCHOR_Z, structures::reichstag::GROUND, 0,
						{}, 0, 64.0, 74.0, 92, 53, &reichstag_model},
				{"Cristo Redentor", "Q79961",
						{{"node", 4919986733}, {"relation", 16147269}, {"way", 105667349},
								{"way", 1447517217}, {"way", 1447517218},
								{"way", 1447517219}, {"way", 1447517220},
								{"way", 1021319646}, {"way", 1021319647},
								{"way", 1021319651}, {"way", 1021319652},
								{"way", 1021319653}, {"way", 274557377},
								{"way", 274562791}},
						"assets/structures/landmarks/christ_the_redeemer.schem",
						-22.9519173, -43.2104585, 21.5, 24.5, 1, -38, {}, 0, 20., 18., 32,
						76, nullptr, true, false},
				{"Taj Mahal", "Q9141", {{"way", 375257537}, {"relation", 11089173}},
						"assets/structures/landmarks/taj_mahal.schem", 27.1735380,
						78.0421000, 154.5, 223.5, 7, -1, {}, 0, 155., 224., 275, 76},
				{"Parthenon", "Q10288",
						{{"way", 910010406}, {"relation", 4423249}, {"way", 386428494},
								{"way", 386428497}, {"way", 386428499},
								{"way", 386428502}, {"way", 386428503},
								{"way", 386428506}, {"way", 386428509},
								{"way", 386428510}, {"way", 386428512},
								{"way", 386428519}, {"way", 386428521},
								{"way", 386428524}, {"way", 386428527},
								{"way", 386428530}, {"way", 386428540},
								{"way", 386428542}, {"way", 386428543},
								{"way", 386428547}, {"way", 386428549},
								{"way", 386428552}, {"way", 386428562},
								{"way", 386428564}, {"way", 386428579},
								{"way", 386428580}, {"way", 386428590},
								{"way", 386428591}, {"way", 386428598},
								{"way", 386428600}, {"way", 386428602},
								{"way", 386428632}, {"way", 386428644},
								{"way", 386428651}, {"way", 386428654},
								{"way", 386428655}, {"way", 386428686},
								{"way", 386428693}, {"way", 386428708},
								{"way", 386428711}, {"way", 386428713},
								{"way", 386428720}, {"way", 386428737},
								{"way", 386428741}, {"way", 386428742}},
						"assets/structures/landmarks/parthenon.schem", 37.9715034,
						23.7266177, 41.0, 27.0, 3, 0, {}, 0, 37.5, 20.5, 50, 18},
				{"Arc de Triomphe", "Q64436", {{"way", 226413508}},
						"assets/structures/landmarks/arc_de_triomphe.schem", 48.8737788,
						2.2950387, 23.784, 29.451, 2, 0, {}, 0, 26., 28., 40, 50},
				{"Mount Rushmore", "Q83497",
						{{"way", 550692883}, {"node", 357100300}, {"way", 823076723},
								{"node", 11872642649}, {"node", 11872642650},
								{"node", 11872642651}, {"node", 11872642652}},
						"assets/structures/landmarks/mount_rushmore.schem", 43.8786493,
						-103.4587754, 68., 93., 41, 0, {}, 0, 64., 89., 116, 85, nullptr,
						false, true},
				{"Eiffel Tower", "Q243",
						{{"way", 5013364}, {"way", 69034127}, {"way", 69034135},
								{"way", 69034179}, {"way", 69034180},
								{"relation", 4114839}, {"relation", 4114842},
								{"way", 308021389}, {"way", 308145239},
								{"way", 308145258}, {"way", 308145259},
								{"way", 308687744}, {"way", 308687745},
								{"way", 308687748}, {"way", 308687752},
								{"way", 308687753}, {"way", 308689164},
								{"way", 308689165}, {"way", 308689166},
								{"way", 308689167}, {"way", 1462597762},
								{"way", 1462597763}, {"way", 1462597764},
								{"way", 1462597765}},
						"assets/structures/landmarks/eiffel_tower.schem", 48.8582600,
						2.2944998, 92., 92., 2, 0, {}, 0, 66., 66., 90, 330},
				{"Gateway Arch", "Q2027162",
						{{"node", 4004558403}, {"relation", 12813920}},
						"assets/structures/landmarks/gateway_arch.schem", 38.6246080,
						-90.1849757, 37.5, 95.5, 3, 0, {}, 0, 37., 95., 98, 192},
				{"Space Needle", "Q5317", {{"way", 12903132}, {"relation", 19745997}},
						"assets/structures/landmarks/space_needle.schem", 47.6205039,
						-122.3492839, 25.5, 25.5, 2, 0, {}, 0, 22., 22., 23, 186},
		};
		const std::vector<Key> chelsea{{"way", 264650642}};
		const std::vector<Key> nypl{{"way", 265302076}, {"way", 292055454},
				{"way", 292055455}, {"way", 292055456}, {"way", 292055457},
				{"way", 292055458}, {"way", 292055802}, {"way", 292055803},
				{"way", 292055804}, {"way", 292055805}, {"way", 292055806},
				{"way", 292055807}};
		const std::vector<Key> grand_central{{"way", 265947358}};
		const std::vector<Key> stock_exchange{{"way", 278053530}, {"relation", 11519485},
				{"way", 378259074}, {"way", 378259075}, {"way", 378259076},
				{"way", 378259077}, {"way", 378259078}, {"way", 378259079},
				{"way", 378259080}, {"way", 378259081}, {"way", 378259082},
				{"way", 378259083}, {"way", 378259084}};
		const std::vector<Key> federal_hall{{"way", 109337830}, {"relation", 11519481},
				{"way", 276177584}, {"way", 276177585}, {"way", 276177586},
				{"way", 276177587}, {"way", 276177588}, {"way", 276177589},
				{"way", 276177590}, {"way", 276177593}, {"way", 276177595},
				{"way", 276177598}, {"way", 276177602}, {"way", 276177605},
				{"way", 276177607}, {"way", 276177610}, {"way", 276177614},
				{"way", 276177616}, {"way", 276177619}};
		const std::vector<Key> st_pauls{{"way", 277904752}, {"relation", 11518959},
				{"way", 290510522}, {"way", 290510523}, {"way", 290510524},
				{"way", 290510525}, {"way", 290510526}, {"way", 290510527},
				{"way", 290510528}, {"way", 290510529}, {"way", 290510530},
				{"way", 290510531}, {"way", 290510532}, {"way", 290510533},
				{"way", 290510534}, {"way", 290510535}};
		const std::vector<Key> washington_row{{"way", 248166215}, {"way", 248166214},
				{"way", 248166216}, {"way", 248166252}, {"way", 248166217},
				{"way", 248166213}, {"way", 248166273}};
		const std::vector<Key> neues_rathaus{{"relation", 147095}, {"way", 105070991},
				{"way", 219431689}, {"way", 222518027}, {"way", 222518028},
				{"way", 222518030}, {"way", 223907239}, {"way", 223907241},
				{"way", 223907242}, {"way", 223907278}, {"way", 223907279},
				{"way", 223907281}, {"way", 223907284}, {"way", 223907285},
				{"way", 224138001}, {"way", 224138002}, {"way", 224138003},
				{"way", 224138004}, {"way", 224138007}, {"way", 224138008},
				{"way", 224138009}, {"way", 224138010}, {"way", 224138012},
				{"way", 224253363}, {"way", 224253364}, {"way", 224253365},
				{"way", 224253366}, {"way", 224253367}, {"way", 224253368},
				{"way", 224253369}, {"way", 224253371}, {"way", 224253373},
				{"way", 224253375}, {"way", 224253377}, {"way", 224253378},
				{"way", 224253380}, {"way", 224253381}, {"way", 224253383},
				{"way", 224253385}, {"way", 224253386}, {"way", 224253387},
				{"way", 497647021}};
		auto add_oriented_pair = [&](const char *name, const char *qid,
										 const std::vector<Key> &ids,
										 const char *turned_asset,
										 const char *unturned_asset,
										 const char *turned_shared_asset,
										 const char *unturned_shared_asset, double lat,
										 double lon, double turned_anchor_x,
										 double turned_anchor_z, int turned_ground_y,
										 int turned_offset, double turned_half_x,
										 double turned_half_z, int turned_reach,
										 int height, double turn,
										 double unturned_anchor_x,
										 double unturned_anchor_z, int unturned_ground_y,
										 int unturned_offset, double unturned_half_x,
										 double unturned_half_z, int unturned_reach) {
			result.push_back({name, qid, ids, turned_asset, lat, lon, turned_anchor_x,
					turned_anchor_z, turned_ground_y, turned_offset, {}, 0, turned_half_x,
					turned_half_z, turned_reach, height, nullptr, false, false, turn,
					turned_shared_asset});
			result.push_back({name, qid, ids, unturned_asset, lat, lon, unturned_anchor_x,
					unturned_anchor_z, unturned_ground_y, unturned_offset, {}, 0,
					unturned_half_x, unturned_half_z, unturned_reach, height, nullptr,
					false, false, 0.0, unturned_shared_asset});
		};
		add_oriented_pair("Hotel Chelsea", "Q240711", chelsea,
				"assets/structures/landmarks/hotel_chelsea.schem",
				"assets/structures/landmarks/hotel_chelsea_unturned.schem",
				"assets/structures/landmarks/hotel_chelsea_shared.schem",
				"assets/structures/landmarks/hotel_chelsea_unturned_shared.schem",
				40.7443135, -73.9968774, 28.0, 15.0, 1, 0, 27.0, 12.0, 34, 58, -29.0,
				22.0, 22.0, 1, 0, 15.0, 9.0, 49);
		add_oriented_pair("New York Public Library", "Q7013887", nypl,
				"assets/structures/landmarks/new_york_public_library.schem",
				"assets/structures/landmarks/new_york_public_library_unturned.schem",
				"assets/structures/landmarks/new_york_public_library_shared.schem",
				"assets/structures/landmarks/new_york_public_library_unturned_shared.schem",
				40.7532155, -73.9822338, 43.0, 59.0, 2, 0, 40.0, 56.0, 92, 35, -29.0,
				70.0, 66.0, 1, -1, 29.0, 38.0, 107);
		add_oriented_pair("Grand Central Terminal", "Q11290", grand_central,
				"assets/structures/landmarks/grand_central_terminal.schem",
				"assets/structures/landmarks/grand_central_terminal_unturned.schem",
				"assets/structures/landmarks/grand_central_terminal_shared.schem",
				"assets/structures/landmarks/grand_central_terminal_unturned_shared.schem",
				40.752655, -73.9772606, 63.0, 54.0, 3, 0, 59.0, 52.0, 83, 57, -29.1, 77.0,
				74.0, 3, 0, 50.0, 32.0, 111);
		add_oriented_pair("New York Stock Exchange", "Q24084031", stock_exchange,
				"assets/structures/landmarks/new_york_stock_exchange.schem",
				"assets/structures/landmarks/new_york_stock_exchange_unturned.schem",
				"assets/structures/landmarks/new_york_stock_exchange_shared.schem",
				"assets/structures/landmarks/new_york_stock_exchange_unturned_shared.schem",
				40.707012, -74.0112119, 24.0, 38.0, 2, -1, 21.0, 27.0, 45, 96, -25.6,
				33.0, 42.0, 2, -1, 13.0, 25.0, 54);
		result.push_back({"Federal Hall", "Q858689", federal_hall,
				"assets/structures/landmarks/federal_hall.schem", 40.707321, -74.01025,
				18.0, 31.0, 1, -1, {}, 0, 14.0, 28.0, 38, 21, nullptr, false, false,
				-36.3, "assets/structures/landmarks/federal_hall_shared.schem"});
		add_oriented_pair("St. Paul's Chapel", "Q1325500", st_pauls,
				"assets/structures/landmarks/st_pauls_chapel.schem",
				"assets/structures/landmarks/st_pauls_chapel_unturned.schem", nullptr,
				nullptr, 40.711309, -74.0091881, 27.0, 12.0, 1, 0, 19.0, 11.0, 30, 67,
				-32.8, 25.0, 19.0, 1, 0, 13.0, 7.0, 39);
		add_oriented_pair("The Row, Washington Square North", "", washington_row,
				"assets/structures/landmarks/washington_square_north_row.schem",
				"assets/structures/landmarks/washington_square_north_row_unturned.schem",
				"assets/structures/landmarks/washington_square_north_row_shared.schem",
				"assets/structures/landmarks/washington_square_north_row_unturned_shared.schem",
				40.731187, -73.9961313, 61.0, 42.0, 2, 0, 59.0, 4.0, 75, 20, -33.1, 71.0,
				56.0, 2, 0, 14.0, 6.0, 91);
		add_oriented_pair("Neues Rathaus", "Q152979", neues_rathaus,
				"assets/structures/landmarks/neues_rathaus.schem",
				"assets/structures/landmarks/neues_rathaus_unturned.schem", nullptr,
				nullptr, 48.1377637, 11.5759211, 60.0, 56.0, 0, 0, 48.0, 40.0, 76, 85,
				-18.4, 74.0, 74.0, 0, 0, 42.0, 30.0, 94);
		const std::vector<Key> memorial_north{{"way", 697722178}, {"way", 697722177},
				{"relation", 11034000}, {"relation", 6104490}, {"relation", 11034002},
				{"way", 407696183}, {"way", 697619011}, {"way", 697722176}};
		const std::vector<Key> memorial_south{{"way", 697722181}, {"way", 697722180},
				{"relation", 11033999}, {"relation", 6104489}, {"relation", 11034001},
				{"way", 407696184}, {"way", 697619010}, {"way", 407696181}};
		result.push_back(
				{"9/11 Memorial North Pool", "", memorial_north, nullptr, 40.7121392,
						-74.0131756, structures::september_11_memorial::SQUARE_SIDE / 2.0,
						structures::september_11_memorial::SQUARE_SIDE / 2.0,
						structures::september_11_memorial::GROUND, 0, {}, 0, 31.0, 31.0,
						43, 1, memorial_square_model, false, false, -29.1});
		result.push_back(
				{"9/11 Memorial North Pool", "", memorial_north, nullptr, 40.7121392,
						-74.0131756, structures::september_11_memorial::NORTH_SIDE / 2.0,
						structures::september_11_memorial::NORTH_SIDE / 2.0,
						structures::september_11_memorial::GROUND, 0, {}, 0, 42.0, 42.0,
						53, 1, memorial_bearing_model, false, false, 0.0});
		result.push_back(
				{"9/11 Memorial South Pool", "", memorial_south, nullptr, 40.7110296,
						-74.0130805, structures::september_11_memorial::SQUARE_SIDE / 2.0,
						structures::september_11_memorial::SQUARE_SIDE / 2.0,
						structures::september_11_memorial::GROUND, 0, {}, 0, 31.0, 31.0,
						43, 1, memorial_square_model, false, false, -29.1});
		result.push_back(
				{"9/11 Memorial South Pool", "", memorial_south, nullptr, 40.7110296,
						-74.0130805, structures::september_11_memorial::NORTH_SIDE / 2.0,
						structures::september_11_memorial::NORTH_SIDE / 2.0,
						structures::september_11_memorial::GROUND, 0, {}, 0, 42.0, 42.0,
						53, 1, memorial_bearing_model, false, false, 0.0});
		return result;
	}();
	return entries;
}

bool has_landmark(const std::string &qid)
{
	if (qid.empty())
		return false;
	return std::any_of(catalogue().begin(), catalogue().end(),
			[&](const Landmark &landmark) { return qid == landmark.qid; });
}

bool placed(const Args &args)
{
	return args.resolved_props().has(structures::Prop::Landmark) &&
		   !args.skip_objects() && args.buildings;
}

bool builds(const Args &args, const std::string &kind, std::uint64_t id)
{
	if (!placed(args))
		return false;
	return std::any_of(
			catalogue().begin(), catalogue().end(), [&](const Landmark &landmark) {
				if (landmark.turn && std::abs(args.rotation - *landmark.turn) >
											 LANDMARK_TURN_TOLERANCE_DEG)
					return false;
				return std::find(landmark.osm_ids.begin(), landmark.osm_ids.end(),
							   std::pair<std::string, std::uint64_t>{kind, id}) !=
					   landmark.osm_ids.end();
			});
}

std::vector<std::uint8_t> fill_enclosed(
		const std::vector<std::uint8_t> &mask, std::size_t span_x, std::size_t span_z)
{
	if (!span_x || !span_z || span_x > mask.size() / span_z ||
			mask.size() != span_x * span_z)
		return {};
	std::vector<std::uint8_t> outside(mask.size(), 0);
	std::vector<std::size_t> stack;
	stack.reserve(mask.size());
	auto push = [&](std::size_t i) {
		if (!mask[i] && !outside[i]) {
			outside[i] = 1;
			stack.push_back(i);
		}
	};
	for (std::size_t x = 0; x < span_x; ++x) {
		push(x);
		push((span_z - 1) * span_x + x);
	}
	for (std::size_t z = 0; z < span_z; ++z) {
		push(z * span_x);
		push(z * span_x + span_x - 1);
	}
	while (!stack.empty()) {
		const auto i = stack.back();
		stack.pop_back();
		const auto x = i % span_x, z = i / span_x;
		if (x > 0)
			push(i - 1);
		if (x + 1 < span_x)
			push(i + 1);
		if (z > 0)
			push(i - span_x);
		if (z + 1 < span_z)
			push(i + span_x);
	}
	std::vector<std::uint8_t> filled(mask.size());
	for (std::size_t i = 0; i < mask.size(); ++i)
		filled[i] = mask[i] || !outside[i];
	return filled;
}

PrescanResult prescan(const std::vector<ProcessedElement> &elements,
		const std::vector<WorldAnchor> &anchors, const WorldBounds &world_bounds,
		double scale, double rotation_degrees, const std::vector<Key> &already_suppressed,
		std::optional<double> relief_blocks_per_meter)
{
	PrescanResult result;
	if (scale <= 0.0 || !std::isfinite(scale) || !std::isfinite(rotation_degrees))
		return result;
	for (const auto &landmark : catalogue()) {
		if (landmark.turn &&
				std::abs(rotation_degrees - *landmark.turn) > LANDMARK_TURN_TOLERANCE_DEG)
			continue;
		auto anchor = std::find_if(
				anchors.begin(), anchors.end(), [&](const WorldAnchor &value) {
					if (value.landmark)
						return value.landmark == &landmark;
					return std::string(value.qid ? value.qid : "") == landmark.qid;
				});
		if (anchor == anchors.end())
			continue;
		const int radius = static_cast<int>(std::ceil(landmark.reach_m * scale));
		if (anchor->x + radius < world_bounds.min_x ||
				anchor->x - radius > world_bounds.max_x ||
				anchor->z + radius < world_bounds.min_z ||
				anchor->z - radius > world_bounds.max_z)
			continue;
		if (landmark.requires_true_relief &&
				(!relief_blocks_per_meter || !std::isfinite(*relief_blocks_per_meter) ||
						std::abs(*relief_blocks_per_meter / scale - 1.0) > 0.02)) {
			std::cout << "  Left out " << landmark.name
					  << ": it needs the terrain at its real height\n";
			continue;
		}
		const Placement placement{&landmark, anchor->x, anchor->z};
		const double model_rotation_degrees = landmark.turn ? 0.0 : rotation_degrees;
		constexpr double pi = 3.14159265358979323846;
		const double model_rotation = model_rotation_degrees * pi / 180.0;
		const double sin_rotation = std::sin(model_rotation);
		const double cos_rotation = std::cos(model_rotation);
		result.placements.push_back(placement);
		auto regions = models_3d::region_keys_around(anchor->x, anchor->z, radius);
		result.deferred_regions.insert(
				result.deferred_regions.end(), regions.begin(), regions.end());
		for (const auto &element : elements) {
			const Key key{std::string(element.kind()), element.id()};
			if (contains(already_suppressed, key) || contains(result.suppressed, key))
				continue;
			const bool is_landmark = trim(tag(element, "wikidata")) == landmark.qid ||
									 contains(landmark.osm_ids, key);
			if (is_landmark) {
				result.suppressed.push_back(key);
				continue;
			}
			if (!replaceable(element))
				continue;
			const auto geometry = points(element);
			if (geometry.empty())
				continue;
			long long sum_x = 0, sum_z = 0;
			for (const auto &[x, z] : geometry) {
				sum_x += x;
				sum_z += z;
			}
			// Rust centroid_xz returns integer coordinates, truncating the mean
			// toward zero before transforming it back into model space.
			const auto centroid_x = sum_x / static_cast<long long>(geometry.size());
			const auto centroid_z = sum_z / static_cast<long long>(geometry.size());
			const double dx = (static_cast<double>(centroid_x) - anchor->x) / scale;
			const double dz = (static_cast<double>(centroid_z) - anchor->z) / scale;
			// Rust maps world-space feature centres back into the schematic's
			// coordinate frame before testing its replacement rectangle. This
			// inverse rotation is essential for rotated Arnis maps; an axis-aligned
			// world-space test can otherwise miss the building the model covers.
			const double model_dx = dx * cos_rotation + dz * sin_rotation;
			const double model_dz = -dx * sin_rotation + dz * cos_rotation;
			if (std::abs(model_dx) <= landmark.suppress_half_x &&
					std::abs(model_dz) <= landmark.suppress_half_z)
				result.suppressed.push_back(key);
		}
	}
	std::sort(result.suppressed.begin(), result.suppressed.end());
	result.suppressed.erase(
			std::unique(result.suppressed.begin(), result.suppressed.end()),
			result.suppressed.end());
	std::sort(result.deferred_regions.begin(), result.deferred_regions.end());
	result.deferred_regions.erase(
			std::unique(result.deferred_regions.begin(), result.deferred_regions.end()),
			result.deferred_regions.end());
	return result;
}

std::vector<std::vector<std::pair<int, int>>> placement_regions(
		const PrescanResult &result, double scale)
{
	std::vector<std::vector<std::pair<int, int>>> regions;
	regions.reserve(result.placements.size());
	for (const auto &placement : result.placements) {
		if (!placement.landmark || !std::isfinite(scale) || scale <= 0.0) {
			regions.emplace_back();
			continue;
		}
		const auto radius =
				static_cast<int>(std::ceil(placement.landmark->reach_m * scale));
		regions.push_back(models_3d::region_keys_around(
				placement.world_x, placement.world_z, radius));
	}
	return regions;
}

void add_entry_drawings(PrescanResult &plan,
		const std::vector<ProcessedElement> &elements, WorldEditor &editor,
		const Args &args, const std::filesystem::path &entries_seed,
		const std::vector<ProcessedElement> *whole_extract_elements)
{
	if (!placed(args) || !std::isfinite(args.scale) || args.scale <= 0.0 ||
			!std::isfinite(args.rotation))
		return;
	const bool has_whole_job =
			whole_extract_elements && args.one_world_run && args.one_world_run->unit;
	std::vector<ProcessedElement> job_views;
	if (has_whole_job)
		job_views = entry_job_views(elements, *whole_extract_elements, args);
	const auto &drawing_elements =
			has_whole_job ? job_views
						  : (whole_extract_elements ? *whole_extract_elements : elements);
	auto [area, pin] = entry_area_for(editor, args);
	const bool pin_unknown_squares = args.one_world_run && args.one_world_run->unit;
	const auto drawings =
			building_values::entry_drawings_in(drawing_elements, entries_seed,
					args.rotation, &area, pin ? &*pin : nullptr, pin_unknown_squares);
	const auto turn_frames = entry_turn_frames(drawings, editor, args);
	std::vector<std::size_t> drawing_order(drawings.size());
	std::iota(drawing_order.begin(), drawing_order.end(), 0);
	std::stable_sort(drawing_order.begin(), drawing_order.end(),
			[&](std::size_t a, std::size_t b) {
				return std::tie(turn_frames[a].group_key, turn_frames[a].group_rank, a) <
					   std::tie(turn_frames[b].group_key, turn_frames[b].group_rank, b);
			});
	std::filesystem::path shared_decision_dir;
	const std::filesystem::path *decision_dir = nullptr;
	if (args.one_world_run && args.one_world_run->unit &&
			!args.one_world_run->unit->job_dir.empty()) {
		shared_decision_dir =
				args.one_world_run->unit->job_dir / "building_entries" / "decisions";
		decision_dir = &shared_decision_dir;
	}
	std::size_t kept_bytes = 0;
	constexpr std::size_t max_kept_bytes = 64 * 1024 * 1024;
	std::map<std::size_t, std::string> grouped_drawing_errors;
	std::map<std::size_t, std::size_t> grouped_drawing_bytes;
	std::set<std::size_t> checked_groups;
	std::set<std::size_t> reserved_groups;
	for (const auto drawing_index : drawing_order) {
		const auto &frame = turn_frames[drawing_index];
		if (!frame.claimed_cells || !checked_groups.insert(frame.group_key).second)
			continue;
		std::size_t group_bytes = 0;
		std::string group_error;
		for (std::size_t member_index = 0; member_index < drawings.size();
				++member_index) {
			if (turn_frames[member_index].group_key != frame.group_key ||
					!turn_frames[member_index].claimed_cells)
				continue;
			const auto &member = drawings[member_index];
			if (!entry_drawing_listing_supported(member, group_error))
				break;
			const auto file = building_values::fetch_entry_drawing(member, &group_error);
			if (!file) {
				if (group_error.empty())
					group_error = "drawing file is unavailable";
				break;
			}
			std::error_code ec;
			const auto bytes = std::filesystem::file_size(*file, ec);
			if (ec || bytes > max_kept_bytes - group_bytes) {
				group_error = "group drawings exceed the per-process memory bound";
				break;
			}
			group_bytes += static_cast<std::size_t>(bytes);
			std::shared_ptr<const structures::SchemDocument> document;
			try {
				document = load_entry_drawing_document(*file);
			} catch (const std::exception &error) {
				group_error = error.what();
				break;
			}
			if (!document || document->width != member.size[0] ||
					document->height != member.size[1] ||
					document->length != member.size[2]) {
				group_error = "group drawing size does not match its listing";
				break;
			}
			if (!entry_drawing_blocks_supported(*document, member, group_error))
				break;
			auto safe_document = *document;
			if (!sanitize_entry_drawing(safe_document, member.origin[1], group_error))
				break;
			try {
				(void)structures::ColumnSchematic::from_document(safe_document);
			} catch (const std::exception &error) {
				group_error = error.what();
				break;
			}
		}
		if (!group_error.empty())
			grouped_drawing_errors.emplace(frame.group_key, std::move(group_error));
		else
			grouped_drawing_bytes.emplace(frame.group_key, group_bytes);
	}
	for (const std::size_t drawing_index : drawing_order) {
		const auto &drawing = drawings[drawing_index];
		const auto &turn_frame = turn_frames[drawing_index];
		const std::string decision_id = "entry/" + drawing.id;
		const auto existing_decision = read_entry_decision(decision_id, decision_dir);
		if (existing_decision == false)
			continue;
		// In a streamed One World job, only a piece whose write area can reach
		// the replacement may publish the shared placement decision. Nearby
		// pieces still need to validate/place the same drawing, but must not
		// claim the entry based on terrain they cannot write.
		bool decides_entry = decision_dir == nullptr;
		// A whole-extract entry list is shared by all streamed chunks, but only
		// chunks near one of its replacement outlines need to fetch or retain it.
		if (has_whole_job) {
			int x0 = std::numeric_limits<int>::max();
			int z0 = x0;
			int x1 = std::numeric_limits<int>::min();
			int z1 = x1;
			for (const auto &[kind, id] : drawing.replaces) {
				for (const auto &element : drawing_elements) {
					if (element.kind() != kind || element.id() != id)
						continue;
					for (const auto &[x, z] : points(element)) {
						x0 = std::min(x0, x);
						z0 = std::min(z0, z);
						x1 = std::max(x1, x);
						z1 = std::max(z1, z);
					}
					break;
				}
			}
			if (x0 > x1 || z0 > z1)
				continue;
			const auto own = entry_piece_bounds(editor, args);
			const auto [own_x0, own_z0, own_x1, own_z1] = own;
			constexpr int entry_reach = 64;
			if (std::int64_t(x1) + entry_reach < own_x0 ||
					std::int64_t(x0) - entry_reach > own_x1 ||
					std::int64_t(z1) + entry_reach < own_z0 ||
					std::int64_t(z0) - entry_reach > own_z1)
				continue;
			if (decision_dir) {
				constexpr int entry_blocks = one_world::PIECE_HALO_BLOCKS;
				decides_entry = std::int64_t(x1) + entry_blocks >= own_x0 &&
								std::int64_t(x0) - entry_blocks <= own_x1 &&
								std::int64_t(z1) + entry_blocks >= own_z0 &&
								std::int64_t(z0) - entry_blocks <= own_z1;
			}
		}
		if (decision_dir && !has_whole_job) {
			int x0 = std::numeric_limits<int>::max();
			int z0 = x0;
			int x1 = std::numeric_limits<int>::min();
			int z1 = x1;
			for (const auto &[kind, id] : drawing.replaces) {
				for (const auto &element : drawing_elements) {
					if (element.kind() != kind || element.id() != id)
						continue;
					for (const auto &[x, z] : points(element)) {
						x0 = std::min(x0, x);
						z0 = std::min(z0, z);
						x1 = std::max(x1, x);
						z1 = std::max(z1, z);
					}
					break;
				}
			}
			const auto own = entry_piece_bounds(editor, args);
			const auto [own_x0, own_z0, own_x1, own_z1] = own;
			constexpr int entry_blocks = one_world::PIECE_HALO_BLOCKS;
			decides_entry = x0 <= x1 && z0 <= z1 &&
							std::int64_t(x1) + entry_blocks >= own_x0 &&
							std::int64_t(x0) - entry_blocks <= own_x1 &&
							std::int64_t(z1) + entry_blocks >= own_z0 &&
							std::int64_t(z0) - entry_blocks <= own_z1;
		}
		const auto reject = [&](std::string_view why) {
			if (decides_entry && existing_decision != true)
				(void)settle_entry_decision(
						decision_id, false, why, std::nullopt, decision_dir);
		};
		if (turn_frame.claimed_cells &&
				reserved_groups.insert(turn_frame.group_key).second) {
			const auto bytes = grouped_drawing_bytes.find(turn_frame.group_key);
			if (bytes == grouped_drawing_bytes.end() ||
					bytes->second > max_kept_bytes - kept_bytes)
				grouped_drawing_errors.insert_or_assign(turn_frame.group_key,
						"group drawings exceed the remaining per-process memory bound");
		}
		if (const auto failed_group = grouped_drawing_errors.find(turn_frame.group_key);
				failed_group != grouped_drawing_errors.end()) {
			reject("a drawing turned with this one is invalid: " + failed_group->second);
			continue;
		}
		const bool already_replaced = std::any_of(
				drawing.replaces.begin(), drawing.replaces.end(), [&](const auto &key) {
					return std::find(plan.suppressed.begin(), plan.suppressed.end(),
								   key) != plan.suppressed.end();
				});
		if (already_replaced)
			continue;
		std::string error;
		// The manifest's block list is authoritative enough to reject an
		// unsupported drawing before downloading its schematic, matching Rust's
		// pre-fetch validation. The decoded voxel palette is still checked below.
		if (!entry_drawing_listing_supported(drawing, error)) {
			reject(error);
			continue;
		}
		const auto file = building_values::fetch_entry_drawing(drawing, &error);
		if (!file) {
			reject("drawing file is unavailable");
			continue;
		}
		std::error_code ec;
		const auto file_bytes = std::filesystem::file_size(*file, ec);
		if (ec || file_bytes > max_kept_bytes - kept_bytes) {
			reject("drawing exceeds the per-process memory bound");
			continue;
		}
		kept_bytes += static_cast<std::size_t>(file_bytes);
		std::shared_ptr<const structures::SchemDocument> schematic;
		try {
			schematic = load_entry_drawing_document(*file);
		} catch (const std::exception &e) {
			reject(e.what());
			continue;
		}
		if (!schematic || schematic->width != drawing.size[0] ||
				schematic->height != drawing.size[1] ||
				schematic->length != drawing.size[2]) {
			reject("drawing size does not match its listing");
			continue;
		}
		std::string block_error;
		if (!entry_drawing_blocks_supported(*schematic, drawing, block_error)) {
			reject(block_error);
			continue;
		}
		auto safe_document = *schematic;
		std::string safety_error;
		if (!sanitize_entry_drawing(safe_document, drawing.origin[1], safety_error)) {
			reject(safety_error);
			continue;
		}
		std::shared_ptr<const structures::PalettizedSchematic> prepared_schematic;
		try {
			auto columns = structures::ColumnSchematic::from_document(safe_document);
			auto prepared = std::make_shared<structures::PalettizedSchematic>();
			prepared->width = columns.width;
			prepared->length = columns.length;
			prepared->palette = std::move(columns.palette);
			prepared->voxels = std::move(columns.voxels);
			prepared_schematic = std::move(prepared);
		} catch (const std::exception &e) {
			reject(e.what());
			continue;
		}

		const double relative_turn = args.rotation - drawing.turn;
		const double quarter_value = std::round(relative_turn / 90.0);
		const bool quarter_aligned =
				std::abs(relative_turn - quarter_value * 90.0) <= 3.0;
		if (!quarter_aligned && !drawing.turns_freely)
			continue;
		if (!editor.mg) {
			reject("world projection is unavailable");
			continue;
		}
		const double geometry_rotation =
				quarter_aligned ? quarter_value * 90.0 : relative_turn;
		double drawing_rotation = geometry_rotation;
		int drawing_origin_x = drawing.origin[0];
		int drawing_origin_z = drawing.origin[2];
		std::optional<EntryColumnTurn> free_turn;
		std::shared_ptr<const EntryPlannedImage> free_turn_columns;
		if (!quarter_aligned && drawing.turns_freely) {
			try {
				free_turn = entry_column_turn(relative_turn);
				auto turned = turn_entry_schematic(*prepared_schematic,
						turn_frame.source_origin_x, turn_frame.source_origin_z,
						turn_frame.source_shift_x, turn_frame.source_shift_z,
						drawing.origin[1], safe_document.height, *free_turn, editor);
				prepared_schematic = std::move(turned.schematic);
				drawing_origin_x = turned.anchor_x;
				drawing_origin_z = turned.anchor_z;
				free_turn_columns = std::move(turned.planned_columns);
				free_turn->planned_columns = free_turn_columns.get();
				// The sheared lattice is already aligned with world axes; avoid
				// applying a second continuous transform in the landmark writer.
				drawing_rotation = 0.0;
			} catch (const std::exception &e) {
				reject(e.what());
				continue;
			}
		}
		const auto anchor_pos = editor.mg->ll_to_pos({drawing.lat, drawing.lon});
		const int member_anchor_x = static_cast<int>(anchor_pos.X);
		const int member_anchor_z = static_cast<int>(anchor_pos.Y);
		const int anchor_x = turn_frame.world_x;
		const int anchor_z = turn_frame.world_z;

		std::vector<std::pair<int, int>> outline;
		std::vector<Key> replacements;
		for (const auto &[kind, id] : drawing.replaces) {
			replacements.emplace_back(kind, id);
			for (const auto &element : drawing_elements) {
				if (element.id() == id && element.kind() == kind) {
					auto geometry = points(element);
					outline.insert(outline.end(), geometry.begin(), geometry.end());
					break;
				}
			}
		}
		if (outline.empty()) {
			reject("replacement outline is unavailable");
			continue;
		}
		// Match Rust's centroid/bounds over distinct outline nodes (closed OSM
		// ways repeat their first node at the end).
		std::sort(outline.begin(), outline.end());
		outline.erase(std::unique(outline.begin(), outline.end()), outline.end());

		// Match the Rust anchor-on-outline guard: the outline's centre must sit
		// inside the drawing, and at least half the outline's bounding box must
		// overlap the drawing's turned footprint.
		std::int64_t sum_x = 0, sum_z = 0;
		int min_x = std::numeric_limits<int>::max(), min_z = min_x;
		int max_x = std::numeric_limits<int>::min(), max_z = max_x;
		for (const auto &[x, z] : outline) {
			sum_x += x;
			sum_z += z;
			min_x = std::min(min_x, x);
			min_z = std::min(min_z, z);
			max_x = std::max(max_x, x);
			max_z = std::max(max_z, z);
		}
		const auto mean_x = sum_x / static_cast<std::int64_t>(outline.size());
		const auto mean_z = sum_z / static_cast<std::int64_t>(outline.size());
		const auto model_point = [&](double x, double z) {
			const auto [dx, dz] = rotate((x - member_anchor_x) / args.scale,
					(z - member_anchor_z) / args.scale, -geometry_rotation);
			return std::pair{drawing.origin[0] + dx, drawing.origin[2] + dz};
		};
		const auto world_point = [&](int x, int z) {
			const auto scaled = [&](double value) {
				return static_cast<int>(std::floor(value * args.scale + 0.5));
			};
			if (free_turn) {
				const auto [dx, dz] = free_turn->apply(x + turn_frame.source_shift_x,
						z + turn_frame.source_shift_z, turn_frame.source_origin_x,
						turn_frame.source_origin_z);
				return std::pair{anchor_x + scaled(dx), anchor_z + scaled(dz)};
			}
			const int dx = x - drawing.origin[0];
			const int dz = z - drawing.origin[2];
			const auto [rx, rz] = rotate(dx, dz, geometry_rotation);
			return std::pair{anchor_x + scaled(rx), anchor_z + scaled(rz)};
		};
		const auto [middle_x, middle_z] = model_point(mean_x, mean_z);
		if (middle_x < 0 || middle_z < 0 || middle_x >= drawing.size[0] ||
				middle_z >= drawing.size[2]) {
			reject("drawing anchor does not lie on its replacement");
			continue;
		}
		std::array<std::pair<double, double>, 4> corners{};
		// Use the drawing's outer edges here, not the centres of its first and
		// last cells. At non-unit scale the placed footprint grows/shrinks from
		// those edges, just as landmarks::place() does for the schematic.
		const std::array<std::pair<double, double>, 4> model_corners{
				{{0.0, 0.0}, {static_cast<double>(drawing.size[0]), 0.0},
						{0.0, static_cast<double>(drawing.size[2])},
						{static_cast<double>(drawing.size[0]),
								static_cast<double>(drawing.size[2])}}};
		for (std::size_t i = 0; i < corners.size(); ++i) {
			if (free_turn) {
				const auto [wx, wz] =
						world_point(static_cast<int>(model_corners[i].first),
								static_cast<int>(model_corners[i].second));
				corners[i] = {static_cast<double>(wx), static_cast<double>(wz)};
			} else {
				const auto [rx, rz] = rotate(model_corners[i].first,
						model_corners[i].second, geometry_rotation);
				corners[i] = {anchor_x + rx * args.scale, anchor_z + rz * args.scale};
			}
		}
		double draw_min_x = corners[0].first, draw_max_x = corners[0].first;
		double draw_min_z = corners[0].second, draw_max_z = corners[0].second;
		for (const auto &[x, z] : corners) {
			draw_min_x = std::min(draw_min_x, x);
			draw_max_x = std::max(draw_max_x, x);
			draw_min_z = std::min(draw_min_z, z);
			draw_max_z = std::max(draw_max_z, z);
		}
		const auto overlap = [](int a0, int a1, int b0, int b1) -> std::int64_t {
			return std::max(0, std::min(a1, b1) - std::max(a0, b0) + 1);
		};
		const auto shared =
				overlap(min_x, max_x, static_cast<int>(std::floor(draw_min_x)),
						static_cast<int>(std::ceil(draw_max_x))) *
				overlap(min_z, max_z, static_cast<int>(std::floor(draw_min_z)),
						static_cast<int>(std::ceil(draw_max_z)));
		const auto outline_area =
				static_cast<std::int64_t>(max_x - min_x + 1) * (max_z - min_z + 1);
		if (outline_area <= 0 || shared * 2 < outline_area) {
			reject("drawing does not cover its replacement outline");
			continue;
		}

		// Reject a drawing whose support columns span cliffs; otherwise the same
		// median anchoring used for landmarks can leave a cellar exposed.
		std::map<std::pair<int, int>, int> lowest;
		for (const auto &voxel : schematic->voxels) {
			if (voxel.resolved_block == block_definitions::AIR)
				continue;
			auto [it, inserted] = lowest.emplace(std::pair{voxel.x, voxel.z}, voxel.y);
			if (!inserted)
				it->second = std::min(it->second, voxel.y);
		}
		std::vector<std::pair<int, int>> footing;
		for (const auto &[cell, low] : lowest) {
			if (low > drawing.origin[1])
				continue;
			footing.push_back(cell);
		}
		// Match the bounded, spatially scattered Rust sample. Sampling every
		// occupied column makes large 512x512 drawings allocate and probe far
		// more terrain than the placement decision needs.
		constexpr std::size_t footing_samples = 512;
		if (footing.size() > footing_samples) {
			const auto sample_key = [](const std::pair<int, int> &cell) {
				const auto x = static_cast<std::uint32_t>(
						static_cast<std::int32_t>(static_cast<std::int16_t>(cell.first)));
				const auto z = static_cast<std::uint32_t>(static_cast<std::int32_t>(
						static_cast<std::int16_t>(cell.second)));
				const auto mixed = x * 0x9E3779B1u ^ z * 0x85EBCA6Bu;
				return std::tuple{mixed * 0xC2B2AE35u, cell.first, cell.second};
			};
			std::sort(footing.begin(), footing.end(), [&](const auto &a, const auto &b) {
				return sample_key(a) < sample_key(b);
			});
			footing.resize(footing_samples);
			std::sort(footing.begin(), footing.end());
		}
		std::vector<int> grounds;
		grounds.reserve(footing.size());
		for (const auto &[x, z] : footing) {
			const auto [wx, wz] = world_point(x, z);
			grounds.push_back(editor.get_ground_level(wx, wz));
		}
		// A schematic must sit on its replacement, not merely overlap its
		// bounding box: most occupied columns must be close to the building and
		// none may be far enough away to bury a neighbour.
		std::size_t drawn_columns = 0;
		std::size_t beyond_near = 0;
		bool too_far = false;
		for (const auto &[cell, low] : lowest) {
			(void)low;
			const auto [wx, wz] = world_point(cell.first, cell.second);
			const int off = std::max({min_x - wx, wx - max_x, min_z - wz, wz - max_z});
			if (off > 24) {
				too_far = true;
				break;
			}
			++drawn_columns;
			if (off > 6)
				++beyond_near;
		}
		if (too_far || drawn_columns == 0 || beyond_near * 100 > drawn_columns * 15) {
			reject("drawing extends too far beyond its replacement");
			continue;
		}
		if (grounds.empty()) {
			reject("drawing has no support columns on its ground layer");
			continue;
		}
		std::sort(grounds.begin(), grounds.end());
		const auto tenth = grounds.size() / 10;
		const int max_ground_spread = static_cast<int>(std::floor(2.0 * args.scale)) + 1;
		if (grounds[grounds.size() - 1 - tenth] - grounds[tenth] >
						(drawing.levelled ? 16 : max_ground_spread) &&
				existing_decision != true) {
			reject("ground under the drawing is too uneven");
			continue;
		}
		const auto base_rank =
				drawing.levelled ? grounds.size() - 1 - tenth : grounds.size() / 2;
		const int sampled_base =
				std::max(grounds[base_rank] + 1, world_editor::min_y() + 2);
		const int drawing_base =
				read_entry_base(decision_id, decision_dir).value_or(sampled_base);
		std::vector<Key> drawing_suppression = replacements;
		std::vector<const ProcessedElement *> replacement_elements;
		for (const auto &element : drawing_elements)
			if (contains(replacements, Key{std::string(element.kind()), element.id()}))
				replacement_elements.push_back(&element);
		const auto replacement_grounds = entry_grounds(replacement_elements);
		const auto drawn_at = [&](const std::pair<int, int> &at) {
			const auto [mx, mz] = model_point(at.first, at.second);
			return lowest.contains({static_cast<int>(std::lround(mx)),
					static_cast<int>(std::lround(mz))});
		};
		const auto on_building = [&](const std::pair<int, int> &at) {
			if (drawn_at(at))
				return true;
			for (const EntryGround &ground : replacement_grounds)
				if (ground.holds(at))
					return true;
			return false;
		};
		for (const auto &element : drawing_elements) {
			const Key key{std::string(element.kind()), element.id()};
			const bool listed = contains(replacements, key);
			bool goes = false;
			if (element.tags().contains("building:part")) {
				const auto geometry = points(element);
				if (!geometry.empty()) {
					std::int64_t sx = 0, sz = 0;
					for (const auto &[x, z] : geometry) {
						sx += x;
						sz += z;
					}
					goes = drawn_at({static_cast<int>(sx / static_cast<std::int64_t>(
																   geometry.size())),
							static_cast<int>(
									sz / static_cast<std::int64_t>(geometry.size()))});
				}
			}
			if (!goes && stands_on_a_roof(element.tags())) {
				const auto line = whole_line(element);
				const int reach = element.tags().contains("barrier") ? 1 : 0;
				std::size_t near_count = 0;
				for (const auto &[x, z] : line) {
					bool near = false;
					for (int dx = -reach; dx <= reach && !near; ++dx)
						for (int dz = -reach; dz <= reach && !near; ++dz)
							near = on_building({x + dx, z + dz});
					near_count += near;
				}
				goes = !line.empty() && 2 * near_count > line.size();
			}
			if (goes && !listed)
				drawing_suppression.push_back(key);
		}
		for (const auto &element : drawing_elements) {
			if (!entry_element_modelled(element))
				continue;
			const auto qid = trim(tag(element, "wikidata"));
			const auto anchor = model_element_anchor(element);
			const bool same_building =
					qid == drawing.id || (anchor && on_building(*anchor));
			const Key key{std::string(element.kind()), element.id()};
			if (same_building && !contains(drawing_suppression, key))
				drawing_suppression.push_back(key);
		}
		if (decides_entry && !settle_entry_decision(decision_id, true, "placed",
									 drawing_base, decision_dir))
			continue;

		auto dynamic = std::make_shared<Landmark>();
		dynamic->owned_name = std::make_shared<const std::string>(drawing.name);
		dynamic->owned_qid = std::make_shared<const std::string>("entry/" + drawing.id);
		dynamic->owned_schematic_path =
				std::make_shared<const std::string>(file->string());
		if (turn_frame.claimed_cells && prepared_schematic) {
			auto owned = std::make_shared<structures::PalettizedSchematic>(
					*prepared_schematic);
			std::vector<structures::ColumnVoxel> first_owned;
			first_owned.reserve(owned->voxels.size());
			for (const auto &voxel : owned->voxels) {
				if (turn_frame.claimed_cells->claim(int(voxel.x) - drawing_origin_x,
							int(voxel.y) - drawing.origin[1],
							int(voxel.z) - drawing_origin_z))
					first_owned.push_back(voxel);
			}
			owned->voxels = std::move(first_owned);
			prepared_schematic = std::move(owned);
		}
		dynamic->prepared_schematic = std::move(prepared_schematic);
		dynamic->name = dynamic->owned_name->c_str();
		dynamic->qid = dynamic->owned_qid->c_str();
		dynamic->schematic_path = dynamic->owned_schematic_path->c_str();
		dynamic->osm_ids = std::move(replacements);
		dynamic->latitude = drawing.lat;
		dynamic->longitude = drawing.lon;
		dynamic->anchor_x = drawing_origin_x;
		dynamic->anchor_z = drawing_origin_z;
		dynamic->ground_y = drawing.origin[1];
		dynamic->fixed_base_y =
				read_entry_base(decision_id, decision_dir).value_or(drawing_base);
		dynamic->suppress_half_x = dynamic->prepared_schematic->width / 2.0;
		dynamic->suppress_half_z = dynamic->prepared_schematic->length / 2.0;
		dynamic->reach_m = std::max(
				dynamic->prepared_schematic->width, dynamic->prepared_schematic->length);
		int top_y = std::numeric_limits<int>::min();
		int top_door = std::numeric_limits<int>::min();
		for (const auto &voxel : dynamic->prepared_schematic->voxels) {
			top_y = std::max(top_y, static_cast<int>(voxel.y));
			if (voxel.palette_slot >= dynamic->prepared_schematic->palette.size())
				continue;
			auto block_name = editor.block_name(dynamic->prepared_schematic
														->palette[voxel.palette_slot]
														.block)
									  .value_or(std::string{});
			if (const auto colon = block_name.find(':'); colon != std::string::npos)
				block_name.erase(0, colon + 1);
			bool is_door = block_name.ends_with("_door");
			if (block_name.empty()) {
				const auto &states =
						dynamic->prepared_schematic->palette[voxel.palette_slot]
								.properties;
				if (states) {
					const auto half = states->find("half");
					is_door = half != states->end() &&
							  (half->second == "lower" || half->second == "upper");
				}
			}
			if (is_door)
				top_door = std::max(top_door, static_cast<int>(voxel.y));
		}
		if (top_y == std::numeric_limits<int>::min())
			top_y = drawing.size[1] - 1;
		dynamic->height = drawing_height_with_doors(top_y - drawing.origin[1] + 1,
				drawing.origin[1], top_y, top_door, args.scale);
		dynamic->turn = args.rotation;
		dynamic->drawing_rotation = drawing_rotation;
		Placement placement;
		placement.landmark = dynamic.get();
		placement.world_x = anchor_x;
		placement.world_z = anchor_z;
		placement.dynamic_owner = std::move(dynamic);
		plan.placements.push_back(std::move(placement));
		std::string line = "  Built " + drawing.name + " from its building entry";
		if (!drawing.credits.empty())
			line += ": " + drawing.credits;
		say_entry_once("entry/" + drawing.id, std::move(line));
		for (const auto &key : drawing_suppression)
			plan.suppressed.push_back(key);
		const auto regions = models_3d::region_keys_around(
				anchor_x, anchor_z, plan.placements.back().landmark->reach_m);
		plan.deferred_regions.insert(
				plan.deferred_regions.end(), regions.begin(), regions.end());
	}
	std::sort(plan.suppressed.begin(), plan.suppressed.end());
	plan.suppressed.erase(std::unique(plan.suppressed.begin(), plan.suppressed.end()),
			plan.suppressed.end());
	std::sort(plan.deferred_regions.begin(), plan.deferred_regions.end());
	plan.deferred_regions.erase(
			std::unique(plan.deferred_regions.begin(), plan.deferred_regions.end()),
			plan.deferred_regions.end());
}

void add_entry_relief_assets(PrescanResult &plan,
		const std::vector<ProcessedElement> &elements, WorldEditor &editor,
		const Args &args, const std::filesystem::path &entries_seed,
		const std::vector<ProcessedElement> *whole_extract_elements)
{
	if (!placed(args) || args.scale != 1.0 || !editor.mg)
		return;
	const bool has_whole_job =
			whole_extract_elements && args.one_world_run && args.one_world_run->unit;
	std::vector<ProcessedElement> job_views;
	if (has_whole_job)
		job_views = entry_job_views(elements, *whole_extract_elements, args);
	const auto &drawing_elements =
			has_whole_job ? job_views
						  : (whole_extract_elements ? *whole_extract_elements : elements);
	auto [area, pin] = entry_area_for(editor, args);
	const bool pin_unknown_squares = args.one_world_run && args.one_world_run->unit;
	const auto entries = building_values::entry_reliefs_in(drawing_elements, entries_seed,
			&area, pin ? &*pin : nullptr, pin_unknown_squares);
	std::filesystem::path shared_decision_dir;
	const std::filesystem::path *decision_dir = nullptr;
	if (args.one_world_run && args.one_world_run->unit &&
			!args.one_world_run->unit->job_dir.empty()) {
		shared_decision_dir =
				args.one_world_run->unit->job_dir / "building_entries" / "decisions";
		decision_dir = &shared_decision_dir;
	}
	for (const auto &entry : entries) {
		bool decides_entry = decision_dir == nullptr;
		if (has_whole_job) {
			int x0 = std::numeric_limits<int>::max();
			int z0 = x0;
			int x1 = std::numeric_limits<int>::min();
			int z1 = x1;
			for (const auto &[kind, id] : entry.replaces) {
				for (const auto &element : drawing_elements) {
					if (element.kind() != kind || element.id() != id)
						continue;
					for (const auto &[x, z] : points(element)) {
						x0 = std::min(x0, x);
						z0 = std::min(z0, z);
						x1 = std::max(x1, x);
						z1 = std::max(z1, z);
					}
					break;
				}
			}
			if (x0 > x1 || z0 > z1)
				continue;
			const auto own = entry_piece_bounds(editor, args);
			const auto [own_x0, own_z0, own_x1, own_z1] = own;
			constexpr int entry_reach = 64;
			if (std::int64_t(x1) + entry_reach < own_x0 ||
					std::int64_t(x0) - entry_reach > own_x1 ||
					std::int64_t(z1) + entry_reach < own_z0 ||
					std::int64_t(z0) - entry_reach > own_z1)
				continue;
			if (decision_dir) {
				constexpr int entry_blocks = one_world::PIECE_HALO_BLOCKS;
				decides_entry = std::int64_t(x1) + entry_blocks >= own_x0 &&
								std::int64_t(x0) - entry_blocks <= own_x1 &&
								std::int64_t(z1) + entry_blocks >= own_z0 &&
								std::int64_t(z0) - entry_blocks <= own_z1;
			}
		}
		if (decision_dir && !has_whole_job) {
			int x0 = std::numeric_limits<int>::max();
			int z0 = x0;
			int x1 = std::numeric_limits<int>::min();
			int z1 = x1;
			for (const auto &[kind, id] : entry.replaces) {
				for (const auto &element : drawing_elements) {
					if (element.kind() != kind || element.id() != id)
						continue;
					for (const auto &[x, z] : points(element)) {
						x0 = std::min(x0, x);
						z0 = std::min(z0, z);
						x1 = std::max(x1, x);
						z1 = std::max(z1, z);
					}
					break;
				}
			}
			const auto own = entry_piece_bounds(editor, args);
			const auto [own_x0, own_z0, own_x1, own_z1] = own;
			constexpr int entry_blocks = one_world::PIECE_HALO_BLOCKS;
			decides_entry = x0 <= x1 && z0 <= z1 &&
							std::int64_t(x1) + entry_blocks >= own_x0 &&
							std::int64_t(x0) - entry_blocks <= own_x1 &&
							std::int64_t(z1) + entry_blocks >= own_z0 &&
							std::int64_t(z0) - entry_blocks <= own_z1;
		}
		// A drawing already accepted for this entry takes precedence. Refused
		// drawings leave the relief as the Rust pipeline's next candidate.
		if (read_entry_decision("entry/" + entry.id, decision_dir) == true ||
				read_entry_decision("relief/" + entry.id, decision_dir) == false)
			continue;
		const bool overlap = std::any_of(
				entry.replaces.begin(), entry.replaces.end(), [&](const auto &key) {
					return std::find(plan.suppressed.begin(), plan.suppressed.end(),
								   key) != plan.suppressed.end();
				});
		if (overlap)
			continue;
		std::vector<std::pair<double, double>> front_world;
		std::vector<std::pair<int, int>> front_nodes;
		double anchor_x = 0.0, anchor_z = 0.0;
		try {
			const auto anchor = editor.mg->ll_to_pos({entry.lat, entry.lon});
			anchor_x = static_cast<double>(anchor.X);
			anchor_z = static_cast<double>(anchor.Y);
		} catch (...) {
			continue;
		}
		front_world.reserve(entry.front.size());
		front_nodes.reserve(entry.front.size());
		bool projected = true;
		for (const auto &[lat, lon] : entry.front) {
			try {
				const auto pos = editor.mg->ll_to_pos({lat, lon});
				const double x = static_cast<double>(pos.X);
				const double z = static_cast<double>(pos.Y);
				if (!std::isfinite(x) || !std::isfinite(z)) {
					projected = false;
					break;
				}
				front_world.emplace_back(x, z);
				front_nodes.emplace_back(
						static_cast<int>(std::floor(x)), static_cast<int>(std::floor(z)));
			} catch (...) {
				projected = false;
				break;
			}
		}
		if (!projected || front_world.size() < 2 || !std::isfinite(anchor_x) ||
				!std::isfinite(anchor_z))
			continue;
		double chain_length = 0.0;
		bool near_anchor = true;
		for (std::size_t i = 0; i < front_world.size(); ++i) {
			const auto &[x, z] = front_world[i];
			near_anchor &= std::hypot(x - anchor_x, z - anchor_z) <= 600.0;
			if (i > 0)
				chain_length += std::hypot(
						x - front_world[i - 1].first, z - front_world[i - 1].second);
		}
		const double off_grid = building_values::entry_relief_off_grid(
				front_world.front(), front_world.back());
		if (!near_anchor || chain_length < 1.0 || chain_length > 1100.0 ||
				!std::isfinite(off_grid) || off_grid > 45.0)
			continue;
		const auto wall_columns = entry.span ? building_values::entry_relief_wall_columns(
													   front_world, *entry.span)
											 : std::size_t{0};
		const building_values::EntryReliefVariant *variant = nullptr;
		for (const auto &candidate : entry.variants) {
			if (candidate.columns && entry.span && *candidate.columns < wall_columns)
				continue;
			if (!variant || candidate.columns.value_or(0) < variant->columns.value_or(0))
				variant = &candidate;
		}
		if (!variant)
			continue;
		// Do not fetch or retain a relief unless one of the replaced building
		// outlines in this extract contains its complete ordered front.
		bool has_front_outline = false;
		std::vector<std::pair<int, int>> matched_ring;
		for (const auto &[kind, id] : entry.replaces) {
			for (const auto &element : drawing_elements) {
				if (element.kind() != kind || element.id() != id)
					continue;
				const auto holds = [&](const std::vector<ProcessedNode> &nodes) {
					std::vector<std::pair<int, int>> ring;
					ring.reserve(nodes.size());
					for (const auto &node : nodes)
						ring.emplace_back(node.x, node.z);
					const bool on_ring =
							building_values::entry_relief_on_ring(front_nodes, ring);
					if (on_ring)
						matched_ring = std::move(ring);
					return on_ring;
				};
				if (element.is_way()) {
					has_front_outline = holds(element.as_way().nodes);
				} else if (element.is_relation()) {
					std::vector<std::vector<ProcessedNode>> outer;
					for (const auto &member : element.as_relation().members)
						if (member.role == ProcessedMemberRole::Outer && member.way)
							outer.push_back(member.way->nodes);
					merge_way_segments(outer);
					for (const auto &ring : outer)
						if (holds(ring)) {
							has_front_outline = true;
							break;
						}
				}
				if (has_front_outline)
					break;
			}
			if (has_front_outline)
				break;
		}
		if (!has_front_outline)
			continue;
		std::string error;
		const auto file = building_values::fetch_entry_relief(*variant, &error);
		if (!file)
			continue;
		const auto data = building_values::read_entry_relief(*file);
		if (!data || (variant->columns && *variant->columns != data->columns))
			continue;
		// The manifest's span is authoritative; the payload's along_m endpoints
		// are only a fallback for older entry lists.
		auto adjusted_data = std::make_shared<building_values::EntryReliefData>(*data);
		if (entry.span)
			adjusted_data->span = *entry.span;
		std::string plan_error;
		auto relief_plan = building_values::plan_entry_relief(
				adjusted_data, front_world, front_nodes, matched_ring, &plan_error);
		const std::string decision_id = "relief/" + entry.id;
		if (!relief_plan) {
			if (decides_entry)
				(void)settle_entry_decision(
						decision_id, false, plan_error, std::nullopt, decision_dir);
			continue;
		}
		std::vector<int> shown_ground;
		shown_ground.reserve(relief_plan->shown.size());
		for (const auto &shown : relief_plan->shown) {
			const int x = relief_plan->along_x ? shown.c : relief_plan->out * shown.t;
			const int z = relief_plan->along_x ? relief_plan->out * shown.t : shown.c;
			shown_ground.push_back(editor.get_ground_level(x, z));
		}
		if (!shown_ground.empty()) {
			std::sort(shown_ground.begin(), shown_ground.end());
			const auto tenth = shown_ground.size() / 10;
			if (shown_ground[shown_ground.size() - 1 - tenth] - shown_ground[tenth] > 2) {
				if (decides_entry)
					(void)settle_entry_decision(decision_id, false,
							"the ground under its front is too uneven", std::nullopt,
							decision_dir);
				continue;
			}
		}
		if (decides_entry && !settle_entry_decision(decision_id, true, "placed",
									 std::nullopt, decision_dir))
			continue;
		building_values::EntryReliefAsset asset;
		asset.entry = entry;
		asset.variant = *variant;
		asset.file = *file;
		asset.data = adjusted_data;
		asset.plan = std::make_shared<const building_values::EntryReliefPlan>(
				std::move(*relief_plan));
		asset.eave = adjusted_data->eave;
		asset.front_world = std::move(front_world);
		asset.front_nodes = std::move(front_nodes);
		plan.entry_reliefs.push_back(std::move(asset));
		std::string line = "  Built " + entry.name +
						   " from the values and the front relief of its building entry";
		if (!entry.credits.empty())
			line += ": " + entry.credits;
		say_entry_once("relief/" + entry.id, std::move(line));
	}
}

bool place(WorldEditor &editor, const Placement &placement, double scale,
		double rotation_degrees, const std::vector<std::pair<int, int>> *neighbours_kept)
{
	if (!placement.landmark || scale <= 0.0 || !std::isfinite(scale) ||
			!std::isfinite(rotation_degrees) ||
			!editor.place_prop(structures::Prop::Landmark))
		return false;
	// Rust's turned catalogue assets are already authored square to the world
	// when their `turn` matches the requested rotation; free-turn assets follow
	// the map rotation as before.
	const double model_rotation_degrees = placement.landmark->drawing_rotation
												  ? *placement.landmark->drawing_rotation
										  : placement.landmark->turn ? 0.0
																	 : rotation_degrees;
	std::shared_ptr<const structures::PalettizedSchematic> schematic;
	std::shared_ptr<const structures::PalettizedSchematic> shared_schematic;
	try {
		if (placement.landmark->prepared_schematic) {
			schematic = placement.landmark->prepared_schematic;
		} else if (placement.landmark->built_model) {
			schematic = placement.landmark->built_model();
		} else {
			schematic =
					structures::load_palettized_cached(asset_path(*placement.landmark));
		}
		if (placement.landmark->shared_schematic_path) {
			shared_schematic = structures::load_palettized_cached(
					assets::path(placement.landmark->shared_schematic_path));
			if (placement.landmark->built_model)
				throw std::runtime_error("shared walls require a schematic model");
			const auto model_doc =
					structures::load_schem_cached(asset_path(*placement.landmark));
			const auto shared_doc = structures::load_schem_cached(
					assets::path(placement.landmark->shared_schematic_path));
			if (!model_doc || !shared_doc || model_doc->width != shared_doc->width ||
					model_doc->height != shared_doc->height ||
					model_doc->length != shared_doc->length)
				throw std::runtime_error("shared walls are not drawn in the model's box");
			auto lowest_mapped_y = [](const structures::SchemDocument &document) {
				int lowest = std::numeric_limits<int>::max();
				for (const auto &voxel : document.voxels)
					if (voxel.resolved_block != block_definitions::AIR)
						lowest = std::min(lowest, voxel.y);
				if (lowest == std::numeric_limits<int>::max())
					throw std::runtime_error("shared schematic has no mapped blocks");
				return lowest;
			};
			const auto model_min_y = lowest_mapped_y(*model_doc);
			const auto shared_min_y = lowest_mapped_y(*shared_doc);
			const auto common_min_y = std::min(model_min_y, shared_min_y);
			auto aligned_model =
					std::make_shared<structures::PalettizedSchematic>(*schematic);
			auto aligned_shared =
					std::make_shared<structures::PalettizedSchematic>(*shared_schematic);
			for (auto &voxel : aligned_model->voxels)
				voxel.y = static_cast<std::int16_t>(voxel.y + model_min_y - common_min_y);
			for (auto &voxel : aligned_shared->voxels)
				voxel.y =
						static_cast<std::int16_t>(voxel.y + shared_min_y - common_min_y);
			schematic = std::move(aligned_model);
			shared_schematic = std::move(aligned_shared);
		}
	} catch (const std::exception &e) {
		std::cerr << "Warning: " << placement.landmark->name
				  << " model failed to load: " << e.what() << '\n';
		return false;
	}
	if (!schematic) {
		std::cerr << "Warning: " << placement.landmark->name
				  << " model failed to load: no schematic was returned\n";
		return false;
	}
	LandmarkModel model;
	try {
		model = make_model(editor, std::move(schematic), *placement.landmark,
				std::move(shared_schematic));
	} catch (const std::exception &e) {
		std::cerr << "Warning: " << placement.landmark->name
				  << " model failed to load: " << e.what() << '\n';
		return false;
	}
	if (!model.schematic || model.schematic->voxels.empty() || model.columns.empty()) {
		std::cerr << "Warning: " << placement.landmark->name
				  << " model failed to load: no mapped blocks\n";
		return false;
	}
	const int base = placement.landmark->fixed_base_y.value_or(
			median_base_y(editor, placement, scale, model_rotation_degrees));
	const auto [min_x, min_z] = editor.get_min_coords();
	const auto [max_x, max_z] = editor.get_max_coords();
	int world_min_x = std::numeric_limits<int>::max();
	int world_max_x = std::numeric_limits<int>::min();
	int world_min_z = std::numeric_limits<int>::max();
	int world_max_z = std::numeric_limits<int>::min();
	for (const auto &[mx, mz] :
			{std::pair{model.min_x, model.min_z}, std::pair{model.max_x + 1, model.min_z},
					std::pair{model.min_x, model.max_z + 1},
					std::pair{model.max_x + 1, model.max_z + 1}}) {
		auto [dx, dz] = rotate((mx - placement.landmark->anchor_x) * scale,
				(mz - placement.landmark->anchor_z) * scale, model_rotation_degrees);
		world_min_x = std::min(
				world_min_x, static_cast<int>(std::floor(placement.world_x + dx)));
		world_max_x = std::max(
				world_max_x, static_cast<int>(std::ceil(placement.world_x + dx)));
		world_min_z = std::min(
				world_min_z, static_cast<int>(std::floor(placement.world_z + dz)));
		world_max_z = std::max(
				world_max_z, static_cast<int>(std::ceil(placement.world_z + dz)));
	}
	world_min_x = std::max(world_min_x, min_x);
	world_max_x = std::min(world_max_x, max_x);
	world_min_z = std::max(world_min_z, min_z);
	world_max_z = std::min(world_max_z, max_z);
	const auto [writable_min_y, world_ceiling] = editor.writable_y_bounds();
	const int world_floor = std::max(writable_min_y, world_editor::min_y() + 1);
	const int clear_top =
			base + static_cast<int>(std::lround(
						   (model.max_y - placement.landmark->ground_y + 1) * scale));
	constexpr int max_foundation_depth = 64;
	const unsigned property_rotation = static_cast<unsigned>(
			(std::llround(model_rotation_degrees / 90.0) % 4 + 4) % 4);
	const auto rotate_properties = placement.landmark->drawing_rotation
										   ? structures::rotate_drawing_schem_properties
										   : structures::rotate_schem_properties;
	std::vector<BlockWithProperties> rotated_palette;
	rotated_palette.reserve(model.schematic->palette.size());
	for (const auto &block : model.schematic->palette) {
		auto properties = block.properties;
		if (property_rotation && properties)
			properties = BlockWithProperties::intern_properties(
					rotate_properties(*properties, property_rotation));
		rotated_palette.emplace_back(block.block, std::move(properties));
	}
	const std::optional<std::vector<Block>> empty_replacements{std::vector<Block>{}};
	if (placement.landmark->on_terrain) {
		std::vector<std::pair<int, int>> part_ground(model.terrain_part_count,
				{std::numeric_limits<int>::min(), std::numeric_limits<int>::min()});
		for (int wz = world_min_z; wz <= world_max_z; ++wz)
			for (int wx = world_min_x; wx <= world_max_x; ++wx) {
				auto covered = covering_columns(
						model, placement, scale, model_rotation_degrees, wx, wz);
				if (!covered || covered->columns.empty() ||
						covered->part == DRAPED_COLUMN)
					continue;
				const auto &column = covered->columns.back();
				auto &ground = part_ground[covered->part];
				const int terrain = editor.get_ground_level(wx, wz);
				ground.second = std::max(ground.second, terrain);
				for (std::size_t i = 0; i < column.count; ++i)
					if (model.voxel(column.indices[i]).y ==
							placement.landmark->ground_y) {
						ground.first = std::max(ground.first, terrain);
						break;
					}
			}
		std::size_t terrain_placed = 0;
		const int terrain_height = model.max_y - placement.landmark->ground_y + 1;
		for (int wz = world_min_z; wz <= world_max_z; ++wz)
			for (int wx = world_min_x; wx <= world_max_x; ++wx) {
				auto covered = covering_columns(
						model, placement, scale, model_rotation_degrees, wx, wz);
				if (!covered || covered->columns.empty())
					continue;
				const auto &bearing_column = covered->columns.back();
				const int terrain = editor.get_ground_level(wx, wz);
				int ground = terrain;
				if (covered->part != DRAPED_COLUMN) {
					const auto [bearing, any] = part_ground[covered->part];
					ground = bearing != std::numeric_limits<int>::min() ? bearing : any;
					if (ground == std::numeric_limits<int>::min())
						ground = terrain;
				}
				const int column_base =
						ground + 1 + scaled_ground_offset(*placement.landmark, scale);
				auto composed =
						compose_columns_with_doors(editor, model, covered->columns,
								placement.landmark->ground_y, scale, rotated_palette);
				const int bottom = column_base + composed.low;
				const int top = bottom + static_cast<int>(composed.layers.size());
				const int clear_top = std::max(top,
						column_base +
								static_cast<int>(std::lround(terrain_height * scale)));
				for (int y = std::max(terrain + 1, world_floor);
						y <= clear_top && y <= world_ceiling; ++y)
					if (editor.get_block_absolute(wx, y, wz))
						editor.set_block_absolute(
								AIR, wx, y, wz, std::nullopt, empty_replacements);

				std::optional<std::uint8_t> footing;
				if (covered->part != DRAPED_COLUMN &&
						model.voxel(bearing_column.indices[0]).y <
								placement.landmark->ground_y)
					footing = static_cast<std::uint8_t>(
							model.voxel(bearing_column.indices[0]).palette_slot);
				const int below = footing ? std::max(bottom - terrain - 1, 0) : 0;
				const int first_y = bottom - below;
				for (int layer = -below; layer < static_cast<int>(composed.layers.size());
						++layer) {
					const int y = first_y + layer + below;
					const auto slot =
							layer < 0 ? footing
									  : composed.layers[static_cast<std::size_t>(layer)];
					if (!slot || y < world_floor || y > world_ceiling)
						continue;
					editor.set_block_with_properties_absolute(rotated_palette[*slot], wx,
							y, wz, std::nullopt, empty_replacements);
					++terrain_placed;
				}
			}
		return terrain_placed > 0;
	}
	std::size_t placed = 0;
	for (int wz = world_min_z; wz <= world_max_z; ++wz)
		for (int wx = world_min_x; wx <= world_max_x; ++wx) {
			auto [mx, mz] = to_model_xz(
					placement, scale, model_rotation_degrees, wx + 0.5, wz + 0.5);
			const int model_x = static_cast<int>(std::floor(mx));
			const int model_z = static_cast<int>(std::floor(mz));
			auto [column, count] = model.column(model_x, model_z);
			auto [shared_column, shared_count] = model.shared_column(model_x, model_z);
			if ((!column || !count) && (!shared_column || !shared_count))
				continue;
			const int column_low = column && count ? model.voxel(column[0]).y
												   : placement.landmark->ground_y + 3;
			const auto index = model.slot(model_x, model_z);
			const int terrain = editor.get_ground_level(wx, wz);
			const int column_base = base;
			const int column_clear_top = clear_top;
			const int column_bottom =
					column && count
							? column_base +
									  static_cast<int>(std::lround(
											  (column_low -
													  placement.landmark->ground_y) *
											  scale))
							: column_base;
			const int column_top =
					(column && count)
							? column_base +
									  static_cast<int>(std::lround(
											  (model.voxel(column[count - 1]).y + 1 -
													  placement.landmark->ground_y) *
											  scale))
							: column_base;
			const bool span =
					column && count && column_low > placement.landmark->ground_y + 2;
			const int clear_from =
					column && count
							? model.excavated[index]
									  ? (span ? column_bottom
											  : std::min(column_bottom, terrain + 1))
							  : column_top > terrain
									  ? (span ? std::max(column_bottom, terrain + 1)
											  : terrain + 1)
									  : clear_top
							: clear_top;
			const int own_clear_top = shared_column && shared_count
											  ? std::min(column_clear_top, column_top)
											  : column_clear_top;
			const bool beside =
					neighbours_kept && std::binary_search(neighbours_kept->begin(),
											   neighbours_kept->end(), std::pair{wx, wz});
			auto own_draws_y = [&](int y) {
				for (std::size_t i = 0; column && i < count; ++i) {
					const auto &voxel = model.schematic->voxels[column[i]];
					const int y0 =
							column_base +
							static_cast<int>(std::lround(
									(voxel.y - placement.landmark->ground_y) * scale));
					const int y1 = std::max(y0 + 1,
							column_base +
									static_cast<int>(std::lround(
											(voxel.y + 1 - placement.landmark->ground_y) *
											scale)));
					if (y >= y0 && y < y1)
						return true;
				}
				return false;
			};
			if (column && count) {
				for (int y = std::max(clear_from, world_floor);
						y < own_clear_top && y <= world_ceiling; ++y) {
					if (beside && y > terrain && !own_draws_y(y))
						continue;
					if (editor.get_block_absolute(wx, y, wz))
						editor.set_block_absolute(
								AIR, wx, y, wz, std::nullopt, empty_replacements);
				}
			}

			if (column && count && column_low <= placement.landmark->ground_y + 2) {
				const int foundation_floor =
						std::max(world_floor, column_bottom - max_foundation_depth);
				for (int y = column_bottom - 1;
						y >= foundation_floor && y >= world_floor &&
						!editor.get_block_absolute(wx, y, wz);
						--y)
					editor.set_block_absolute(
							STONE, wx, y, wz, std::nullopt, empty_replacements);
			}
			for (std::size_t i = 0; column && i < count; ++i) {
				const auto &voxel = model.schematic->voxels[column[i]];
				const int y0 = column_base +
							   static_cast<int>(std::lround(
									   (voxel.y - placement.landmark->ground_y) * scale));
				const int y1 = std::max(y0 + 1,
						column_base +
								static_cast<int>(std::lround(
										(voxel.y + 1 - placement.landmark->ground_y) *
										scale)));
				const auto &block = rotated_palette[voxel.palette_slot];
				for (int y = std::max(y0, world_floor); y < y1 && y <= world_ceiling;
						++y) {
					editor.set_block_with_properties_absolute(
							block, wx, y, wz, std::nullopt, empty_replacements);
					++placed;
				}
			}
			// Rust's shared-wall schematic is an overlay: never overwrite the
			// landmark's own voxel or any neighboring structure already present.
			for (std::size_t i = 0; shared_column && i < shared_count; ++i) {
				const auto &voxel = model.shared_voxel(shared_column[i]);
				const int y0 = column_base +
							   static_cast<int>(std::lround(
									   (voxel.y - placement.landmark->ground_y) * scale));
				const int y1 = std::max(y0 + 1,
						column_base +
								static_cast<int>(std::lround(
										(voxel.y + 1 - placement.landmark->ground_y) *
										scale)));
				const auto &block = rotated_palette[voxel.palette_slot];
				for (int y = std::max(y0, world_floor); y < y1 && y <= world_ceiling;
						++y) {
					if (editor.get_block_absolute(wx, y, wz))
						continue;
					editor.set_block_with_properties_absolute(
							block, wx, y, wz, std::nullopt, empty_replacements);
					++placed;
				}
			}
		}
	return placed > 0;
}

std::size_t place_all(WorldEditor &editor, const PrescanResult &prescan, double scale,
		double rotation_degrees, const NeighbourColumns *neighbours)
{
	std::size_t placed = 0;
	for (std::size_t i = 0; i < prescan.placements.size(); ++i) {
		const auto *kept =
				neighbours && i < neighbours->size() ? &(*neighbours)[i] : nullptr;
		placed += place(editor, prescan.placements[i], scale, rotation_degrees, kept) ? 1
																					  : 0;
	}
	return placed;
}
} // namespace arnis::landmarks
