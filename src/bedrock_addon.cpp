#include "bedrock_addon.h"

#include "assets_root.h"
#include "element_processing/cars.h"
#include "element_processing/plane_bodies.h"
#include "element_processing/trains.h"

#include <algorithm>
#include <array>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <iterator>
#include <numbers>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string_view>
#include <unordered_set>

namespace arnis::bedrock_addon
{
namespace
{
constexpr std::string_view SERVER_MODULE = "2.3.0";
constexpr std::array<int, 3> MIN_ENGINE{1, 21, 120};
constexpr std::string_view ENTITY_FORMAT = "1.21.90";
constexpr std::array<std::string_view, 7> SCRIPTS{"main.js", "cars.js", "trains.js",
		"flight.js", "util.js", "wheel.js", "police.js"};
constexpr int SPEED_MAX = 255;
constexpr int PITCH_MAX = 450;
constexpr std::string_view PITCH_ANIMATION = "animation.arnis.pitch";
constexpr std::string_view PITCH_BONE = "air";
constexpr std::string_view SIREN_PROPERTY = "arnis:siren";

std::string new_uuid()
{
	std::array<std::uint8_t, 16> bytes{};
	std::random_device source;
	for (auto &byte : bytes)
		byte = static_cast<std::uint8_t>(source());
	bytes[6] = (bytes[6] & 0x0f) | 0x40;
	bytes[8] = (bytes[8] & 0x3f) | 0x80;
	std::ostringstream out;
	for (std::size_t i = 0; i < bytes.size(); ++i) {
		if (i == 4 || i == 6 || i == 8 || i == 10)
			out << '-';
		out << std::hex << std::setfill('0') << std::setw(2)
			<< static_cast<unsigned>(bytes[i]);
	}
	return out.str();
}

std::vector<std::uint8_t> read_file(const std::filesystem::path &path)
{
	std::ifstream input(path, std::ios::binary);
	if (!input)
		throw std::runtime_error("could not read Bedrock add-on asset: " + path.string());
	return {std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>()};
}

void add_json(Pack &pack, std::string path, const nlohmann::json &value, int indent = 2)
{
	// serde_json::to_vec[_pretty] emits no trailing newline.
	const auto text = value.dump(indent);
	pack.files.emplace_back(
			std::move(path), std::vector<std::uint8_t>(text.begin(), text.end()));
}

void add_text(Pack &pack, std::string path, std::string text)
{
	pack.files.emplace_back(
			std::move(path), std::vector<std::uint8_t>(text.begin(), text.end()));
}

std::string data_module(const nlohmann::json &data)
{
	const auto text = data.dump();
	std::string quoted;
	quoted.reserve(text.size() + 2);
	for (std::size_t i = 0; i < text.size(); ++i) {
		const auto c = static_cast<unsigned char>(text[i]);
		if (c == '\\')
			quoted += "\\\\";
		else if (c == '\'')
			quoted += "\\'";
		else if (c == '\n')
			quoted += "\\n";
		else if (c == '\r')
			quoted += "\\r";
		else if (i + 2 < text.size() && c == 0xe2 &&
				 static_cast<unsigned char>(text[i + 1]) == 0x80 &&
				 (static_cast<unsigned char>(text[i + 2]) == 0xa8 ||
						 static_cast<unsigned char>(text[i + 2]) == 0xa9)) {
			quoted += static_cast<unsigned char>(text[i + 2]) == 0xa8 ? "\\u2028"
																	  : "\\u2029";
			i += 2;
		} else {
			quoted.push_back(static_cast<char>(c));
		}
	}
	return "export const DATA = JSON.parse('" + quoted + "');\n";
}

nlohmann::json behavior_entity(const Body &body)
{
	nlohmann::json description{{"identifier", "arnis:" + body.name},
			{"is_spawnable", false}, {"is_summonable", true}};
	if (body.fleet == Fleet::Car) {
		description["properties"] = {
				{"arnis:brake",
						{{"type", "bool"}, {"default", false}, {"client_sync", true}}},
				{"arnis:speed", {{"type", "int"}, {"range", {0, SPEED_MAX}},
										{"default", 0}, {"client_sync", true}}}};
	} else if (body.fleet == Fleet::Plane) {
		description["properties"] = {{"arnis:gear", {{"type", "bool"}, {"default", true},
															{"client_sync", true}}},
				{"arnis:pitch", {{"type", "int"}, {"range", {-PITCH_MAX, PITCH_MAX}},
										{"default", 0}, {"client_sync", true}}}};
		description["properties"]["arnis:bank"] = {{"type", "int"},
				{"range", {-PITCH_MAX, PITCH_MAX}}, {"default", 0},
				{"client_sync", true}};
	}
	if (body.fleet == Fleet::Car && !body.parts.empty())
		description["properties"][std::string(SIREN_PROPERTY)] = {
				{"type", "bool"}, {"default", false}, {"client_sync", true}};
	nlohmann::json components = nlohmann::json::object();
	nlohmann::json families = {std::string(family(body.fleet)), "inanimate"};
	if (!body.parts.empty())
		families.push_back("arnis_police");
	components["minecraft:type_family"] = {{"family", std::move(families)}};
	components["minecraft:collision_box"] = {{"width", 0.0001}, {"height", 0.0001}};
	nlohmann::json hitbox{{"width", 0.0}, {"height", 0.0},
			{"pivot", nlohmann::json::array({0.0, 100.0, 0.0})}};
	if (body.ride) {
		hitbox["width"] = body.ride->width;
		hitbox["height"] = body.ride->height;
		hitbox["pivot"] = {0.0, body.ride->height / 2.0 - vehicle_models::LIFT, 0.0};
	}
	components["minecraft:custom_hit_test"] = {
			{"hitboxes", nlohmann::json::array({std::move(hitbox)})}};
	if (body.ride) {
		nlohmann::json seat{{"position", {0.0, body.ride->up, body.ride->ahead}}};
		if (body.ride->camera_radius)
			seat["third_person_camera_radius"] = *body.ride->camera_radius;
		components["minecraft:rideable"] = {{"seat_count", 1},
				{"family_types", {"player"}},
				{"interact_text", "action.interact.ride.minecart"},
				{"pull_in_entities", false}, {"seats", {std::move(seat)}}};
	}
	components["minecraft:physics"] = {{"has_gravity", false}, {"has_collision", false}};
	components["minecraft:pushable"] = {
			{"is_pushable", false}, {"is_pushable_by_piston", false}};
	components["minecraft:damage_sensor"] = {
			{"triggers", {{"cause", "all"}, {"deals_damage", "no"}}}};
	components["minecraft:fire_immune"] = nlohmann::json::object();
	components["minecraft:persistent"] = nlohmann::json::object();
	components["minecraft:body_rotation_always_follows_head"] = nlohmann::json::object();
	return {{"format_version", std::string(ENTITY_FORMAT)},
			{"minecraft:entity", {{"description", std::move(description)},
										 {"components", std::move(components)}}}};
}

std::string texture_path(const Body &body);
std::string geometry_name(const vehicle_models::Look &look, double body_size);

nlohmann::json client_entity(const Body &body, const std::string &geometry)
{
	const std::string controller =
			body.fleet == Fleet::Car	 ? "controller.render.arnis.car"
			: body.fleet == Fleet::Plane ? "controller.render.arnis.plane"
										 : "controller.render.arnis.vehicle";
	nlohmann::json description{{"identifier", "arnis:" + body.name},
			{"materials", {{"default", "entity_alphatest"}, {"lit", "entity_emissive"}}},
			{"textures", {{"default", texture_path(body)}}},
			{"geometry", {{"default", geometry}}}, {"render_controllers", {controller}}};
	if (body.fleet == Fleet::Plane) {
		description["scripts"] = {{"animate", {"pitch"}}};
		description["animations"] = {{"pitch", PITCH_ANIMATION}};
	} else if (body.fleet == Fleet::Car) {
		const auto wheels = vehicle_models::model(body.look.model).wheels();
		if (!wheels.empty()) {
			const auto animation = "animation.arnis.wheels." + body.look.model;
			const double radius_blocks = wheels.front().second / 16.0 * body.size;
			const double per_unit = 0.5 / radius_blocks * 180.0 / std::numbers::pi;
			std::ostringstream spin;
			spin << "v.spin = math.mod((v.spin ?? 0) + q.property('arnis:speed') * "
				 << "q.delta_time * " << std::fixed << std::setprecision(3) << per_unit
				 << ", 360);";
			description["scripts"] = {
					{"pre_animation", {spin.str()}}, {"animate", {"wheels"}}};
			description["animations"] = {{"wheels", animation}};
		}
	}
	for (const auto &part : body.parts) {
		const auto part_geometry = geometry_name(part.look, body.size);
		description["geometry"][part.key] = part_geometry;
		description["textures"][part.key] = "textures/entity/arnis/" + part.look.name();
		description["render_controllers"].push_back(
				{{"controller.render.arnis.part." + part.key, part.shown}});
	}
	return {{"format_version", "1.10.0"},
			{"minecraft:client_entity", {{"description", std::move(description)}}}};
}

std::string geometry_name(const Body &body)
{
	return geometry_name(body.look, body.size);
}

std::string geometry_name(const vehicle_models::Look &look, double body_size)
{
	const auto size = static_cast<std::int64_t>(std::llround(body_size * 1000.0));
	return "geometry.arnis." + look.model + (look.backward ? ".back" : "") + ".s" +
		   std::to_string(size);
}

void hang_from_pitch_bone(nlohmann::json &geometry)
{
	auto &bones = geometry["minecraft:geometry"][0]["bones"];
	if (!bones.is_array())
		return;
	for (auto &bone : bones)
		if (!bone.contains("parent"))
			bone["parent"] = PITCH_BONE;
	bones.insert(bones.begin(), nlohmann::json{{"name", PITCH_BONE},
										{"pivot", {0, -vehicle_models::LIFT * 16.0, 0}}});
}

std::string texture_path(const Body &body)
{
	return "textures/entity/arnis/" + body.name;
}

std::string wheel_animation(std::string_view model)
{
	return "animation.arnis.wheels." + std::string(model);
}

nlohmann::json render_controllers()
{
	nlohmann::json materials = nlohmann::json::array();
	materials.push_back({{"*", "Material.default"}});
	materials.push_back({{"lit*", "Material.lit"}});
	nlohmann::json controllers = nlohmann::json::object();
	controllers["controller.render.arnis.vehicle"] = {{"geometry", "Geometry.default"},
			{"materials", materials}, {"textures", {"Texture.default"}}};
	nlohmann::json brake_off = nlohmann::json::object();
	brake_off["brake_off"] = "!q.property('arnis:brake')";
	nlohmann::json lit_brake = nlohmann::json::object();
	lit_brake["lit_brake"] = "q.property('arnis:brake')";
	nlohmann::json part_visibility =
			nlohmann::json::array({std::move(brake_off), std::move(lit_brake)});
	controllers["controller.render.arnis.car"] = {{"geometry", "Geometry.default"},
			{"materials", materials}, {"textures", {"Texture.default"}},
			{"part_visibility", std::move(part_visibility)}};
	controllers["controller.render.arnis.plane"] = {{"geometry", "Geometry.default"},
			{"materials", materials}, {"textures", {"Texture.default"}},
			{"part_visibility", {{{"gear*", "q.property('arnis:gear')"}},
										{{"lit_gear*", "q.property('arnis:gear')"}}}}};
	for (const auto key : PART_KEYS)
		controllers["controller.render.arnis.part." + std::string(key)] = {
				{"geometry", "Geometry." + std::string(key)}, {"materials", materials},
				{"textures", {"Texture." + std::string(key)}}};
	return {{"format_version", "1.8.0"}, {"render_controllers", std::move(controllers)}};
}

nlohmann::json pack_manifest(const std::string &header_id,
		const std::vector<std::string> &module_ids, bool behavior,
		std::optional<std::string> resource_id)
{
	nlohmann::json modules = nlohmann::json::array();
	if (behavior) {
		modules.push_back(
				{{"type", "data"}, {"uuid", module_ids.at(0)}, {"version", {1, 0, 0}}});
		modules.push_back({{"type", "script"}, {"language", "javascript"},
				{"uuid", module_ids.at(1)}, {"version", {1, 0, 0}},
				{"entry", "scripts/main.js"}});
	} else {
		modules.push_back({{"type", "resources"}, {"uuid", module_ids.at(0)},
				{"version", {1, 0, 0}}});
	}
	nlohmann::json manifest{{"format_version", 2},
			{"header",
					{{"name", "Arnis Vehicles"},
							{"description",
									behavior
											? "Cars and trains that drive this world's streets and tracks."
											: "What this world's cars and trains look like."},
							{"uuid", header_id}, {"version", {1, 0, 0}},
							{"min_engine_version", MIN_ENGINE}}},
			{"modules", std::move(modules)}};
	if (behavior) {
		manifest["dependencies"] =
				nlohmann::json::array({{{"module_name", "@minecraft/server"},
											   {"version", std::string(SERVER_MODULE)}},
						{{"uuid", *resource_id}, {"version", {1, 0, 0}}}});
	}
	return manifest;
}
Addon build(const nlohmann::json &data, const std::vector<Body> &bodies)
{
	const std::string behavior_id = new_uuid();
	const std::string resources_id = new_uuid();
	const std::vector<std::string> behavior_module_ids{new_uuid(), new_uuid()};
	const std::vector<std::string> resources_module_ids{new_uuid()};
	const auto icon = read_file(assets::path("minecraft/icon.png"));

	Addon addon;
	addon.behavior.id = behavior_id;
	addon.behavior.folder = "arnis_vehicles";
	addon.resources.id = resources_id;
	addon.resources.folder = "arnis_vehicles";
	add_json(addon.behavior, "manifest.json",
			pack_manifest(behavior_id, behavior_module_ids, true, resources_id));
	addon.behavior.files.emplace_back("pack_icon.png", icon);
	add_text(addon.behavior, "scripts/data.js", data_module(data));
	for (const auto script : SCRIPTS) {
		const auto path = std::string("scripts/") + std::string(script);
		addon.behavior.files.emplace_back(
				path, read_file(assets::path(
							  std::filesystem::path("minecraft/bedrock_addon") / path)));
	}

	add_json(addon.resources, "manifest.json",
			pack_manifest(resources_id, resources_module_ids, false, std::nullopt));
	addon.resources.files.emplace_back("pack_icon.png", icon);
	add_json(addon.resources, "render_controllers/arnis_vehicles.render_controllers.json",
			render_controllers());
	add_json(addon.resources, "texts/languages.json", nlohmann::json::array({"en_US"}));
	std::string language;
	std::unordered_set<std::string> geometries;
	nlohmann::json animations = nlohmann::json::object();
	for (const auto &body : bodies) {
		const auto &model = vehicle_models::model(body.look.model);
		if (model.id.empty())
			continue;
		auto texture = vehicle_models::texture(body.look, true);
		if (texture.empty())
			continue;
		const std::string geometry = geometry_name(body);
		if (!geometries.contains(geometry)) {
			nlohmann::json geo;
			try {
				geo = vehicle_models::bedrock_geometry(
						body.look.model, geometry, body.size, body.look.backward);
				if (body.fleet == Fleet::Plane)
					hang_from_pitch_bone(geo);
			} catch (const std::exception &error) {
				std::cerr << "Warning: skipping Bedrock vehicle model " << body.look.model
						  << ": " << error.what() << '\n';
				continue;
			}
			if (!geo.is_object() || geo.empty())
				continue;
			geometries.insert(geometry);
			const std::string resource_name =
					geometry_name(body).substr(std::string("geometry.").size());
			add_json(addon.resources, "models/entity/" + resource_name + ".geo.json", geo,
					-1);
		}
		add_json(
				addon.behavior, "entities/" + body.name + ".json", behavior_entity(body));
		if (body.fleet == Fleet::Plane &&
				!animations.contains(std::string(PITCH_ANIMATION)))
			animations[std::string(PITCH_ANIMATION)] = {{"loop", true},
					{"bones",
							{{std::string(PITCH_BONE),
									{{"rotation",
											{"-0.1 * q.property('arnis:pitch')", 0,
													"-0.1 * q.property('arnis:bank')"}}}}}}};
		const auto wheels = model.wheels();
		if (body.fleet == Fleet::Car && !wheels.empty()) {
			const std::string animation_name = wheel_animation(body.look.model);
			if (!animations.contains(animation_name)) {
				nlohmann::json bones = nlohmann::json::object();
				for (const auto &[bone, radius] : wheels) {
					(void)radius;
					bones[bone] = {{"rotation", {"v.spin", 0, 0}}};
				}
				animations[animation_name] = {
						{"loop", true}, {"bones", std::move(bones)}};
			}
		}
		addon.resources.files.emplace_back(
				texture_path(body) + ".png", std::move(texture));
		for (const auto &part : body.parts) {
			const auto &part_model = vehicle_models::model(part.look.model);
			if (part_model.id.empty())
				continue;
			const auto part_geometry = geometry_name(part.look, body.size);
			if (geometries.insert(part_geometry).second) {
				auto part_geo = vehicle_models::bedrock_geometry(
						part.look.model, part_geometry, body.size, part.look.backward);
				const auto resource_name =
						part_geometry.substr(std::string("geometry.").size());
				add_json(addon.resources, "models/entity/" + resource_name + ".geo.json",
						part_geo, -1);
			}
			auto part_texture = vehicle_models::texture(part.look, true);
			if (!part_texture.empty())
				addon.resources.files.emplace_back(
						"textures/entity/arnis/" + part.look.name() + ".png",
						std::move(part_texture));
		}
		add_json(addon.resources, "entity/" + body.name + ".entity.json",
				client_entity(body, geometry));
		const char *label = body.fleet == Fleet::Car	 ? "Car"
							: body.fleet == Fleet::Plane ? "Aircraft"
														 : "Train";
		language += "entity.arnis:" + body.name + ".name=" + label + "\n";
	}
	if (std::any_of(bodies.begin(), bodies.end(),
				[](const Body &body) { return !body.parts.empty(); })) {
		add_json(addon.resources, "sounds/sound_definitions.json",
				{{"format_version", "1.14.0"},
						{"sound_definitions",
								{{"arnis.police.siren",
										{{"category", "neutral"}, {"min_distance", 8.0},
												{"max_distance", 96.0},
												{"sounds",
														{{{"name",
																  "sounds/arnis/police_siren"},
																{"volume", 1.0}}}}}}}}});
		addon.resources.files.emplace_back("sounds/arnis/police_siren.ogg",
				read_file(assets::path("minecraft/sounds/police_siren.ogg")));
	}
	if (!animations.empty())
		add_json(addon.resources, "animations/arnis_vehicles.animation.json",
				{{"format_version", "1.8.0"}, {"animations", std::move(animations)}});
	add_text(addon.resources, "texts/en_US.lang", std::move(language));
	return addon;
}
} // namespace

std::pair<Body::Ride, nlohmann::json> pilot(
		element_processing::plane_bodies::Airframe frame, double size)
{
	using namespace element_processing::plane_bodies;
	const auto controls = handling(frame);
	const double height = (seats(frame).eye_height_m + 0.4 * cabin_m(frame)) * size;
	const auto [length, unused_span] = size_m(frame);
	(void)unused_span;
	Body::Ride ride{0.0, height - vehicle_models::LIFT,
			std::max(cabin_m(frame) * size + 1.0, 2.0), std::max(height, 1.5),
			std::clamp(length * size * 1.3, 6.0, 64.0)};
	nlohmann::json data{{"takeoff", controls.takeoff_mps}, {"top", controls.max_mps},
			{"accel", controls.accel_mps2}, {"brake", controls.brake_mps2},
			{"turn", controls.turn_dps}, {"fixedGear", !retracts(frame)},
			{"seat", height}, {"nose", reach_m(frame).first * size},
			{"tail", reach_m(frame).second * size},
			{"wing", size_m(frame).second * size * 0.5}};
	return {ride, std::move(data)};
}

std::optional<Addon> vehicles(const highways::cars::CarNetwork *cars,
		const trains::TrainRouteNetwork *trains,
		const std::function<std::optional<int>(std::uint64_t, int, int)> &rail_y,
		const std::optional<element_processing::fm_police::Chase> &chase)
{
	const bool has_cars = cars && (cars->car_count() > 0 || cars->has_parked_cars());
	nlohmann::json data{{"cars", nullptr}, {"trains", nullptr}};
	std::vector<Body> bodies;
	bool has_trains = false;
	if (has_cars) {
		data["cars"] = cars->bedrock_data();
		data["cars"]["drive"] = cars->bedrock_drive(chase);
		bodies = cars->bedrock_bodies(chase.has_value());
	}
	if (trains && !trains->is_empty()) {
		auto [train_data, train_bodies] = trains->bedrock_data(rail_y);
		const auto &services = train_data["services"];
		if (services.is_array() && !services.empty()) {
			has_trains = true;
			data["trains"] = std::move(train_data);
			bodies.insert(bodies.end(), std::make_move_iterator(train_bodies.begin()),
					std::make_move_iterator(train_bodies.end()));
		}
	}
	if (!has_cars && !has_trains)
		return std::nullopt;
	return build(data, bodies);
}

} // namespace arnis::bedrock_addon
