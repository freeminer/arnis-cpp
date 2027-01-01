#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>
#include <utility>
#include <variant>
#include <vector>
#include "ship_bodies.h"
#include "plane_bodies_types.h"

namespace arnis::vehicle_models
{
struct Look;
}

namespace arnis::train_bodies
{
/// What a mapped rail route's trains are.
enum class Kind : std::uint8_t
{
	Tram,
	Metro,
	SBahn,
	Regional,
	DoubleDeck,
	Intercity,
	Freight,
	Shunt
};

enum class CoachKind : std::uint8_t
{
	TramCab,
	TramMid,
	TramShort,
	MetroCab,
	MetroMid,
	SBahnCab,
	SBahnMid,
	RegioCab,
	RegioMid,
	DeckCab,
	DeckMid,
	Loco,
	Shunter,
	IceCab,
	IceMid,
	Container,
	Tank,
	Boxcar,
	Ship,
	Plane
};

struct TramCab
{
	bool front{};
};
struct TramMid
{
};
struct TramShort
{
};
struct MetroCab
{
	bool front{};
};
struct MetroMid
{
};
struct SBahnCab
{
	bool front{};
};
struct SBahnMid
{
};
struct RegioCab
{
	bool front{};
};
struct RegioMid
{
};
struct DeckCab
{
	bool front{};
};
struct DeckMid
{
};
struct Loco
{
};
struct Shunter
{
};
struct IceCab
{
	bool front{};
};
struct IceMid
{
};
struct Container
{
	std::uint8_t variant{};
};
struct Tank
{
	std::uint8_t variant{};
};
struct Boxcar
{
	std::uint8_t variant{};
};
struct Ship
{
	ship_bodies::Vessel vessel{ship_bodies::Vessel::WaterBus};
	bool low{};
};
struct Plane
{
	element_processing::plane_bodies::Airframe frame{
			element_processing::plane_bodies::Airframe::Light};
};

/// One carriage, mirroring the Rust enum: payloads exist only on variants that use them.
using Coach = std::variant<TramCab, TramMid, TramShort, MetroCab, MetroMid, SBahnCab,
		SBahnMid, RegioCab, RegioMid, DeckCab, DeckMid, Loco, Shunter, IceCab, IceMid,
		Container, Tank, Boxcar, Ship, Plane>;

/// A train's colours and deterministic freight palette seed.
struct Livery
{
	std::string body;
	std::string lower;
	std::string stripe;
	std::string door;
	std::string roof;
	std::string name;
	std::uint8_t seed{};
};

/// One axis-aligned carriage component in a coordinate frame centred on the rail.
/// The frame's +Z axis points towards the front of the carriage.
struct Part
{
	std::string block;
	std::array<float, 3> size{};
	std::array<float, 3> corner{};
	float tilt{};
	bool glow{};
};

std::pair<std::vector<Coach>, std::function<Livery(std::size_t)>> compose(
		Kind kind, std::uint64_t seed, bool short_train);
double length_m(const Coach &coach);
inline constexpr const char *NO_DOORS = "none";
/// Passenger interaction locations and the dimensions/height of each clickable seat.
/// The deck flag puts the seat directly above its interaction, as on a vessel.
struct Doors
{
	std::vector<float> spots;
	std::vector<float> view;
	double eye{2.12};
	float width{4.4f};
	float height{3.8f};
	bool deck{};
	bool empty() const { return spots.empty() && view.empty(); }
};
Doors doors(const Coach &coach);
std::string door_key(const Coach &coach);
std::pair<std::string, std::string> door_functions(
		const std::string &key, const Doors &doors, double size);
/// Compatibility overload for clients that only have the former list of door positions.
std::pair<std::string, std::string> door_functions(
		const std::string &key, const std::vector<float> &spots, double size);
std::vector<Part> parts(const Coach &coach, const Livery &livery);
vehicle_models::Look look(const Coach &coach, const Livery &livery);
std::vector<std::pair<std::size_t, bool>> shared_faces(const Part &a, const Part &b);
void apart(std::vector<Part> &parts);
std::string key(const Coach &coach, const Livery &livery);
/// Emit the macro body that summons a carriage's block displays at its centre.
std::string summon_function(const std::vector<Part> &parts, double size, bool bare);
std::string summon_function(const Coach &coach, const Livery &livery, double size);
} // namespace arnis::train_bodies
