#pragma once

#include "region.h"
#include "../map_item.h"
#include "guide.h"

#include <cstdint>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <tuple>
#include <variant>
#include <vector>

namespace arnis::decals
{
enum class TextStyleKind
{
	Fascia,
	StreetName,
	HouseNumber,
	StationBoard,
	StopName,
	Plaque
};
struct TextStyle
{
	TextStyleKind kind{TextStyleKind::Fascia};
	BladeStyle blade{BladeStyle::Blue};
	bool operator==(const TextStyle &) const = default;
	bool operator<(const TextStyle &other) const
	{
		return std::tie(kind, blade) < std::tie(other.kind, other.blade);
	}
};
enum class TrafficSign
{
	Stop,
	GiveWay,
	NoEntry,
	PriorityRoad,
	Crossing,
	OneWay,
	NoParking,
	DeadEnd,
	LevelCrossing,
	HighVoltage,
	Bicycle,
	Motorway,
	MotorwayEnd
};
enum class ShieldStyle
{
	Blue,
	Yellow,
	Green,		// UK and Irish primary routes: yellow number on green.
	GreenWhite, // International and Italian route plates: white number on green.
	Red,
	Orange,
	Oval, // White oval route marker, as used for many Canadian and Mexican routes.
	Interstate,
	White,
	WhitePlate
};

enum class PisteColour
{
	Green,
	Blue,
	Red,
	Black,
	Orange,
	Yellow
};
enum class PisteSymbol
{
	GreenCircle,
	BlueSquare,
	BlackDiamond,
	DoubleBlackDiamond,
	OrangeOval
};
struct PisteMark
{
	enum class Kind
	{
		Plate,
		Symbol
	};
	Kind kind{Kind::Plate};
	PisteColour colour{PisteColour::Blue};
	PisteSymbol symbol{PisteSymbol::BlueSquare};
	static PisteMark plate(PisteColour value) { return {Kind::Plate, value, {}}; }
	static PisteMark rating(PisteSymbol value) { return {Kind::Symbol, {}, value}; }
	bool operator==(const PisteMark &) const = default;
	bool operator<(const PisteMark &other) const
	{
		return std::tie(kind, colour, symbol) <
			   std::tie(other.kind, other.colour, other.symbol);
	}
};

struct PictogramKey
{
	std::string name;
	bool operator==(const PictogramKey &) const = default;
	bool operator<(const PictogramKey &other) const { return name < other.name; }
};
struct MachineKey
{
	std::string name;
	bool operator==(const MachineKey &) const = default;
	bool operator<(const MachineKey &other) const { return name < other.name; }
};
struct TextKey
{
	TextStyle style;
	std::string text;
	std::uint8_t cols{1};
	bool operator==(const TextKey &) const = default;
	bool operator<(const TextKey &other) const
	{
		return std::tie(style, text, cols) <
			   std::tie(other.style, other.text, other.cols);
	}
};
struct TrafficKey
{
	TrafficSign sign;
	bool operator==(const TrafficKey &) const = default;
	bool operator<(const TrafficKey &other) const { return sign < other.sign; }
};
struct SpeedLimitKey
{
	std::uint16_t value;
	bool mph;
	SpeedStyle style;
	bool operator==(const SpeedLimitKey &) const = default;
	bool operator<(const SpeedLimitKey &other) const
	{
		return std::tie(value, mph, style) <
			   std::tie(other.value, other.mph, other.style);
	}
};
struct RouteShieldKey
{
	ShieldStyle style;
	std::string text;
	bool operator==(const RouteShieldKey &) const = default;
	bool operator<(const RouteShieldKey &other) const
	{
		return std::tie(style, text) < std::tie(other.style, other.text);
	}
};
struct PosterKey
{
	std::uint8_t variant;
	bool operator==(const PosterKey &) const = default;
	bool operator<(const PosterKey &other) const { return variant < other.variant; }
};
struct ColumnPosterKey
{
	std::uint8_t variant;
	bool operator==(const ColumnPosterKey &) const = default;
	bool operator<(const ColumnPosterKey &other) const { return variant < other.variant; }
};
struct LocalMapKey
{
	int x;
	int z;
	bool operator==(const LocalMapKey &) const = default;
	bool operator<(const LocalMapKey &other) const
	{
		return std::tie(x, z) < std::tie(other.x, other.z);
	}
};
struct PisteBoardKey
{
	PisteMark mark;
	std::string number;
	std::string name;
	bool operator==(const PisteBoardKey &) const = default;
	bool operator<(const PisteBoardKey &other) const
	{
		return std::tie(mark, number, name) <
			   std::tie(other.mark, other.number, other.name);
	}
};
struct PisteMarkerKey
{
	PisteColour colour;
	std::string number;
	bool operator==(const PisteMarkerKey &) const = default;
	bool operator<(const PisteMarkerKey &other) const
	{
		return std::tie(colour, number) < std::tie(other.colour, other.number);
	}
};

struct GuideKey
{
	GuidePanel panel;
	bool operator==(const GuideKey &) const = default;
	bool operator<(const GuideKey &other) const { return panel < other.panel; }
};

class DecalKey : public std::variant<PictogramKey, TextKey, TrafficKey, SpeedLimitKey,
						 RouteShieldKey, PosterKey, ColumnPosterKey, MachineKey,
						 LocalMapKey, PisteBoardKey, PisteMarkerKey, GuideKey>
{
public:
	using variant::variant;
	static DecalKey text(TextStyle style, std::string text, std::uint8_t cols);
	std::pair<std::uint32_t, std::uint32_t> dims() const;
	bool operator==(const DecalKey &other) const
	{
		return static_cast<const variant &>(*this) == static_cast<const variant &>(other);
	}
	bool operator<(const DecalKey &other) const
	{
		return static_cast<const variant &>(*this) < static_cast<const variant &>(other);
	}
};

struct DecalEntry
{
	int base_id{0};
	std::uint32_t cols{0};
	std::uint32_t rows{0};
	int tile_id(std::uint32_t col, std::uint32_t row) const;
	bool operator==(const DecalEntry &) const = default;
};

class DecalRegistry
{
public:
	static constexpr int FIRST_ID = map_item::FIRST_MAP_ID + 2;

private:
	std::map<DecalKey, DecalEntry> entries_;
	std::vector<DecalKey> ordered_;
	int next_id_{FIRST_ID};
	int first_id_{FIRST_ID};

public:
	static DecalRegistry from_keys(const std::set<DecalKey> &keys);
	static DecalRegistry from_keys_starting_at(
			const std::set<DecalKey> &keys, int first_id);
	std::optional<DecalEntry> get(const DecalKey &key) const;
	bool contains(const DecalKey &key) const;
	std::size_t size() const;
	bool empty() const;
	int max_id() const;
	int tile_count() const;
	const std::vector<DecalKey> &ordered() const;
	std::optional<std::tuple<DecalKey, std::uint32_t, std::uint32_t>> tile(
			int map_id) const;
};
}
