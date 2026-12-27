#pragma once

#include "draw.h"

#include <cstdint>
#include <optional>
#include <string>
#include <tuple>
#include <vector>

namespace arnis::decals
{
enum class GuideTint : std::uint8_t
{
	White,
	Black,
	Blue,
	Green,
	Yellow,
	Orange,
	Red,
	Brown
};

enum class GuideLayout : std::uint8_t
{
	NorthAmerica,
	Europe,
	Britain
};

enum class GuideSide : std::uint8_t
{
	Left,
	Right
};

struct GuideMark
{
	enum class Shape : std::uint8_t
	{
		Interstate,
		UsRoute,
		Oval,
		Plate
	};
	Shape shape{Shape::Plate};
	std::string text;
	GuideTint background{GuideTint::White};
	GuideTint foreground{GuideTint::Black};
	bool operator==(const GuideMark &) const = default;
	bool operator<(const GuideMark &other) const
	{
		return std::tie(shape, text, background, foreground) <
			   std::tie(other.shape, other.text, other.background, other.foreground);
	}
};

struct GuideRoute
{
	GuideMark mark;
	std::optional<std::string> label;
	bool operator==(const GuideRoute &) const = default;
	bool operator<(const GuideRoute &other) const
	{
		return std::tie(mark, label) < std::tie(other.mark, other.label);
	}
};

struct GuideLine
{
	std::string text;
	std::optional<GuideTint> tint;
	bool operator==(const GuideLine &) const = default;
	bool operator<(const GuideLine &other) const
	{
		return std::tie(text, tint) < std::tie(other.text, other.tint);
	}
};

struct GuideKind
{
	enum class Type : std::uint8_t
	{
		Advance,
		Direction,
		Gore,
		Tab,
		Place
	};
	Type type{Type::Direction};
	std::string distance;
	GuideTint border{GuideTint::White};
	bool ended{false};
	static GuideKind advance(std::string distance);
	static GuideKind direction();
	static GuideKind gore();
	static GuideKind tab();
	static GuideKind place(GuideTint border, bool ended);
	bool operator==(const GuideKind &) const = default;
	bool operator<(const GuideKind &other) const
	{
		return std::tie(type, distance, border, ended) <
			   std::tie(other.type, other.distance, other.border, other.ended);
	}
};

struct GuidePanel
{
	GuideLayout layout{GuideLayout::Europe};
	GuideTint tint{GuideTint::Blue};
	GuideKind kind;
	GuideSide side{GuideSide::Right};
	std::optional<std::string> exit;
	std::vector<GuideRoute> routes;
	std::vector<GuideLine> lines;
	std::uint8_t cols{1};
	std::uint8_t rows{1};
	bool folded{false};

	static std::optional<GuidePanel> make(GuideLayout layout, GuideTint tint,
			GuideKind kind, GuideSide side, std::optional<std::string> exit,
			std::vector<GuideRoute> routes, std::vector<GuideLine> lines);
	GuidePanel folded_panel() const;
	bool is_advance() const { return kind.type == GuideKind::Type::Advance; }
	std::pair<std::uint32_t, std::uint32_t> dims() const { return {cols, rows}; }
	bool is_folded() const { return folded; }
	bool operator==(const GuidePanel &) const = default;
	bool operator<(const GuidePanel &other) const
	{
		return std::tie(layout, tint, kind, side, exit, routes, lines, cols, rows,
					   folded) <
			   std::tie(other.layout, other.tint, other.kind, other.side, other.exit,
					   other.routes, other.lines, other.cols, other.rows, other.folded);
	}
};

std::uint8_t guide_color(GuideTint tint);
Canvas render_guide_panel(const GuidePanel &panel);
} // namespace arnis::decals
