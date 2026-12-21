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
#include "element_processing/way_segments.h"
#include "ground_decoration.h"
#include "unicode_text.h"
#include "world_editor/floor_state.h"
#include "projection/projection_spec.h"
#include "clipping.h"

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
namespace
{
using Key = std::pair<std::string, std::uint64_t>;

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
	const auto falls = [&](std::string_view name) {
		return name == "anvil" || name == "chipped_anvil" || name == "damaged_anvil" ||
			   name == "sand" || name == "red_sand" || name == "gravel" ||
			   name.ends_with("_concrete_powder");
	};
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
		if (!falls(name))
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
	if (!placed(args) || args.scale != 1.0 || !std::isfinite(args.rotation))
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
	for (const auto &drawing : drawings) {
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

		const double quarter_value = std::round((args.rotation - drawing.turn) / 90.0);
		if (std::abs(args.rotation - drawing.turn - quarter_value * 90.0) > 3.0)
			continue;
		const int quarters = (static_cast<int>(quarter_value) % 4 + 4) % 4;
		if (!editor.mg) {
			reject("world projection is unavailable");
			continue;
		}
		const auto anchor_pos = editor.mg->ll_to_pos({drawing.lat, drawing.lon});
		const int anchor_x = static_cast<int>(anchor_pos.X);
		const int anchor_z = static_cast<int>(anchor_pos.Y);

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
			const double dx = x - anchor_x, dz = z - anchor_z;
			switch (quarters) {
			case 1:
				return std::pair{drawing.origin[0] + dz, drawing.origin[2] - dx};
			case 2:
				return std::pair{drawing.origin[0] - dx, drawing.origin[2] - dz};
			case 3:
				return std::pair{drawing.origin[0] - dz, drawing.origin[2] + dx};
			default:
				return std::pair{drawing.origin[0] + dx, drawing.origin[2] + dz};
			}
		};
		const auto world_point = [&](int x, int z) {
			const int dx = x - drawing.origin[0];
			const int dz = z - drawing.origin[2];
			switch (quarters) {
			case 1:
				return std::pair{anchor_x - dz, anchor_z + dx};
			case 2:
				return std::pair{anchor_x - dx, anchor_z - dz};
			case 3:
				return std::pair{anchor_x + dz, anchor_z - dx};
			default:
				return std::pair{anchor_x + dx, anchor_z + dz};
			}
		};
		const auto [middle_x, middle_z] = model_point(mean_x, mean_z);
		if (middle_x < 0 || middle_z < 0 || middle_x >= drawing.size[0] ||
				middle_z >= drawing.size[2]) {
			reject("drawing anchor does not lie on its replacement");
			continue;
		}
		std::array<std::pair<int, int>, 4> corners{};
		const std::array<std::pair<int, int>, 4> model_corners{
				{{0, 0}, {drawing.size[0] - 1, 0}, {0, drawing.size[2] - 1},
						{drawing.size[0] - 1, drawing.size[2] - 1}}};
		for (std::size_t i = 0; i < corners.size(); ++i) {
			const int dx = model_corners[i].first - drawing.origin[0];
			const int dz = model_corners[i].second - drawing.origin[2];
			switch (quarters) {
			case 1:
				corners[i] = {anchor_x - dz, anchor_z + dx};
				break;
			case 2:
				corners[i] = {anchor_x - dx, anchor_z - dz};
				break;
			case 3:
				corners[i] = {anchor_x + dz, anchor_z - dx};
				break;
			default:
				corners[i] = {anchor_x + dx, anchor_z + dz};
				break;
			}
		}
		int draw_min_x = corners[0].first, draw_max_x = corners[0].first;
		int draw_min_z = corners[0].second, draw_max_z = corners[0].second;
		for (const auto &[x, z] : corners) {
			draw_min_x = std::min(draw_min_x, x);
			draw_max_x = std::max(draw_max_x, x);
			draw_min_z = std::min(draw_min_z, z);
			draw_max_z = std::max(draw_max_z, z);
		}
		const auto overlap = [](int a0, int a1, int b0, int b1) -> std::int64_t {
			return std::max(0, std::min(a1, b1) - std::max(a0, b0) + 1);
		};
		const auto shared = overlap(min_x, max_x, draw_min_x, draw_max_x) *
							overlap(min_z, max_z, draw_min_z, draw_max_z);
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
		if (grounds[grounds.size() - 1 - tenth] - grounds[tenth] >
						(drawing.levelled ? 16 : 2) &&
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
		for (const auto &element : drawing_elements) {
			// Rust only suppresses building parts that the non-empty drawing
			// actually covers. Other replaceable features (for example pitches
			// or nearby buildings) must remain in the world unless explicitly
			// listed by the drawing's replacement manifest.
			if (!element.tags().contains("building:part") ||
					std::find(replacements.begin(), replacements.end(),
							Key{std::string(element.kind()), element.id()}) !=
							replacements.end())
				continue;
			const auto geometry = points(element);
			if (geometry.empty())
				continue;
			std::int64_t sx = 0, sz = 0;
			for (const auto &[x, z] : geometry) {
				sx += x;
				sz += z;
			}
			const auto [mx, mz] = model_point(
					static_cast<double>(sx / static_cast<std::int64_t>(geometry.size())),
					static_cast<double>(sz / static_cast<std::int64_t>(geometry.size())));
			if (lowest.contains({static_cast<int>(mx), static_cast<int>(mz)}))
				drawing_suppression.emplace_back(
						std::string(element.kind()), element.id());
		}
		if (decides_entry && !settle_entry_decision(decision_id, true, "placed",
									 drawing_base, decision_dir))
			continue;

		auto dynamic = std::make_shared<Landmark>();
		dynamic->owned_name = std::make_shared<const std::string>(drawing.name);
		dynamic->owned_qid = std::make_shared<const std::string>("entry/" + drawing.id);
		dynamic->owned_schematic_path =
				std::make_shared<const std::string>(file->string());
		dynamic->prepared_schematic = std::move(prepared_schematic);
		dynamic->name = dynamic->owned_name->c_str();
		dynamic->qid = dynamic->owned_qid->c_str();
		dynamic->schematic_path = dynamic->owned_schematic_path->c_str();
		dynamic->osm_ids = std::move(replacements);
		dynamic->latitude = drawing.lat;
		dynamic->longitude = drawing.lon;
		dynamic->anchor_x = drawing.origin[0];
		dynamic->anchor_z = drawing.origin[2];
		dynamic->ground_y = drawing.origin[1];
		dynamic->fixed_base_y =
				read_entry_base(decision_id, decision_dir).value_or(drawing_base);
		dynamic->suppress_half_x = drawing.size[0] / 2.0;
		dynamic->suppress_half_z = drawing.size[2] / 2.0;
		dynamic->reach_m = std::max(drawing.size[0], drawing.size[2]);
		dynamic->height = drawing.size[1] - drawing.origin[1];
		dynamic->turn = args.rotation;
		dynamic->drawing_rotation = quarters * 90.0;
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
		double rotation_degrees)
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
				auto composed = compose_columns(model, covered->columns,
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
			if (column && count)
				for (int y = std::max(clear_from, world_floor);
						y < own_clear_top && y <= world_ceiling; ++y)
					if (editor.get_block_absolute(wx, y, wz))
						editor.set_block_absolute(
								AIR, wx, y, wz, std::nullopt, empty_replacements);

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
		double rotation_degrees)
{
	std::size_t placed = 0;
	for (const auto &placement : prescan.placements)
		placed += place(editor, placement, scale, rotation_degrees) ? 1 : 0;
	return placed;
}
} // namespace arnis::landmarks
