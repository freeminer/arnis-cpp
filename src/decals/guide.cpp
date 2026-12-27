#include "guide.h"

#include "font.h"
#include "../map_item_palette.h"

#include <algorithm>
#include <array>
#include <cmath>

namespace arnis::decals
{
namespace
{
constexpr int MARGIN = 34;
constexpr int BORDER_INSET = 10;
constexpr int BORDER = 6;
constexpr int GAP = 16;
constexpr std::uint32_t MAX_COLS = 12;
constexpr std::uint32_t MAX_ROWS = 5;
constexpr int SHIELD_H = 118;
constexpr int PLATE_H = 74;
constexpr int ARROW = 104;
constexpr int GORE_ARROW = 88;
constexpr int PLACE_MARGIN = 16;
constexpr int GORE_MARGIN = 18;
constexpr int PLACE_RADIUS = 14;
constexpr int PICTOGRAM = 84;

std::uint8_t ink(GuideTint tint)
{
	return tint == GuideTint::White || tint == GuideTint::Yellow ||
						   tint == GuideTint::Orange
				   ? colors::BLACK
				   : colors::WHITE;
}

font::RoadSize largest_font(int width, int height, const std::string &text)
{
	for (const auto size : {font::RoadSize::S104, font::RoadSize::S76,
				 font::RoadSize::S56, font::RoadSize::S40}) {
		const auto &face = font::Font::road_face(size, text);
		if (face.width(text) <= std::max(width, 1) &&
				face.cap_height() <= std::max(height, 1))
			return size;
	}
	return font::RoadSize::S40;
}

int text_width(const std::string &text)
{
	return font::Font::road_face(font::RoadSize::S40, text).width(text);
}

int road_text_width(font::RoadSize size, const std::string &text)
{
	return font::Font::road_face(size, text).width(text);
}

font::RoadSize plate_size(int height)
{
	return height >= 100  ? font::RoadSize::S76
		   : height >= 64 ? font::RoadSize::S56
						  : font::RoadSize::S40;
}

int mark_width(const GuideMark &mark, int height)
{
	const auto text = road_text_width(plate_size(height), mark.text);
	switch (mark.shape) {
	case GuideMark::Shape::Interstate:
	case GuideMark::Shape::UsRoute:
		return std::max(height, text + height / 3);
	case GuideMark::Shape::Oval:
		return std::max(height * 5 / 4, text + height / 2);
	case GuideMark::Shape::Plate:
		return text + height * 2 / 3;
	}
	return text + height / 2;
}

void centered(Canvas &canvas, int x, int y, int width, int height,
		const std::string &text, std::uint8_t foreground)
{
	const auto size = largest_font(width, height, text);
	const auto &face = font::Font::road_face(size, text);
	const int top = y + std::max(0, (height - face.cap_height()) / 2) - face.cap_top();
	face.draw_centered(canvas, x + width / 2, top, text, foreground);
}

int road_text_height(font::RoadSize size)
{
	switch (size) {
	case font::RoadSize::S40:
		return 34;
	case font::RoadSize::S56:
		return 48;
	case font::RoadSize::S76:
		return 66;
	case font::RoadSize::S104:
		return 90;
	}
	return 34;
}

void draw_text(Canvas &canvas, int x, int y, font::RoadSize size, const std::string &text,
		std::uint8_t foreground)
{
	const auto &face = font::Font::road_face(size, text);
	face.draw(canvas, x, y - face.cap_top(), text, foreground);
}

void arrow(
		Canvas &canvas, int x, int y, int side, GuideSide direction, std::uint8_t color)
{
	const float s = static_cast<float>(side);
	const std::array<std::pair<float, float>, 9> shape{
			{{0.0f, .84f}, {.56f, .28f}, {.36f, .28f}, {.36f, .06f}, {.94f, .06f},
					{.94f, .64f}, {.72f, .64f}, {.72f, .44f}, {.16f, 1.0f}}};
	std::vector<std::pair<float, float>> points;
	points.reserve(shape.size());
	for (const auto &[px, py] : shape) {
		const float mirrored = direction == GuideSide::Left ? 1.0f - px : px;
		points.emplace_back(x + mirrored * s, y + py * s);
	}
	canvas.polygon(points, color);
}

void exit_glyph(Canvas &canvas, int x, int y, int side, std::uint8_t color)
{
	const int stem = std::max(2, side * 16 / 100);
	const int sx = x + side * 24 / 100;
	canvas.fill_rect(sx, y + side / 10, stem, side * 9 / 10, color);
	canvas.polygon(
			{{float(sx - side * 12 / 100), float(y + side * 22 / 100)},
					{float(sx + stem / 2), float(y)},
					{float(sx + stem + side * 12 / 100), float(y + side * 22 / 100)}},
			color);
	const int bx = sx + stem / 2;
	const int by = y + side * 72 / 100;
	const int ex = x + side * 86 / 100;
	const int ey = y + side * 28 / 100;
	canvas.line(bx, by, ex, ey, stem, color);
	canvas.polygon({{float(ex - side * 20 / 100), float(ey - side * 6 / 100)},
						   {float(x + side), float(y + side * 12 / 100)},
						   {float(ex + side * 6 / 100), float(ey + side * 20 / 100)}},
			color);
}

void route_mark(
		Canvas &canvas, const GuideMark &mark, int x, int y, int width, int height)
{
	const auto fg = guide_color(mark.foreground);
	const auto bg = guide_color(mark.background);
	const int radius = std::max(5, height / 7);
	if (mark.shape == GuideMark::Shape::Oval) {
		canvas.rounded_rect(x, y, width, height, height / 2, colors::BLACK);
		canvas.rounded_rect(x + 4, y + 4, width - 8, height - 8,
				std::max(2, height / 2 - 4), colors::WHITE);
	} else if (mark.shape == GuideMark::Shape::Interstate) {
		canvas.rounded_rect(x, y, width, height, radius, colors::WHITE);
		canvas.rounded_rect(
				x + 4, y + 4, width - 8, height - 8, radius - 3, colors::BLUE);
		canvas.fill_rect(x + 6, y + 6, width - 12, std::max(8, height / 4), colors::RED);
	} else if (mark.shape == GuideMark::Shape::UsRoute) {
		canvas.rounded_rect(x, y, width, height, radius, colors::BLACK);
		canvas.rounded_rect(
				x + 4, y + 4, width - 8, height - 8, radius - 3, colors::WHITE);
	} else {
		canvas.rounded_rect(x, y, width, height, radius, ink(mark.background));
		canvas.rounded_rect(
				x + 4, y + 4, width - 8, height - 8, std::max(2, radius - 3), bg);
	}
	centered(canvas, x + 7, y + 5, width - 14, height - 10, mark.text, fg);
}

int minimum_width(const GuidePanel &panel)
{
	if (panel.kind.type == GuideKind::Type::Place && !panel.lines.empty()) {
		const int pad = BORDER_INSET + BORDER + PLACE_MARGIN;
		const auto &name = panel.lines.front().text;
		font::RoadSize size = font::RoadSize::S40;
		for (const auto candidate :
				{font::RoadSize::S104, font::RoadSize::S76, font::RoadSize::S56})
			if (font::Font::road_face(candidate, name).width(name) + 2 * pad <=
					5 * int(TILE)) {
				size = candidate;
				break;
			}
		const int name_width = font::Font::road_face(size, name).width(name);
		const int sub_width =
				panel.lines.size() > 1
						? font::Font::road_face(font::RoadSize::S40, panel.lines[1].text)
								  .width(panel.lines[1].text)
						: 0;
		return std::max(2 * int(TILE) - 2 * pad, std::max(name_width, sub_width));
	}
	if (panel.kind.type == GuideKind::Type::Tab) {
		const int inner = road_text_width(font::RoadSize::S56, "EXIT") + 22 +
						  road_text_width(font::RoadSize::S76, panel.exit.value_or(""));
		return inner;
	}
	if (panel.kind.type == GuideKind::Type::Gore) {
		int inner = PICTOGRAM + 2 * GAP + GORE_ARROW;
		if (panel.exit)
			inner += road_text_width(font::RoadSize::S104, *panel.exit) + 2 * GAP;
		if (panel.layout == GuideLayout::NorthAmerica)
			inner = std::max(road_text_width(font::RoadSize::S56, "EXIT"),
					road_text_width(font::RoadSize::S104, panel.exit.value_or("")) +
							2 * GAP + GORE_ARROW);
		return inner;
	}
	if (panel.layout == GuideLayout::NorthAmerica) {
		int shield_row = 0;
		for (const auto &route : panel.routes)
			shield_row += std::max(mark_width(route.mark, SHIELD_H),
								  route.label ? road_text_width(
														font::RoadSize::S40, *route.label)
											  : 0) +
						  GAP * 3;
		if (!panel.routes.empty())
			shield_row -= GAP * 3;
		int line_width = 0;
		for (const auto &line : panel.lines)
			line_width =
					std::max(line_width, road_text_width(font::RoadSize::S76, line.text) +
												 (line.tint ? 2 * 12 : 0));
		int block_width = std::max(shield_row, line_width);
		if (panel.kind.type == GuideKind::Type::Advance)
			block_width = std::max(block_width,
					road_text_width(font::RoadSize::S56, panel.kind.distance));
		if (panel.kind.type == GuideKind::Type::Direction)
			block_width += GAP * 3 + ARROW;
		return std::max<int>(TILE - 2 * (BORDER_INSET + BORDER + MARGIN), block_width);
	}
	int width = 0;
	for (const auto &line : panel.lines)
		width = std::max(width, text_width(line.text) + (line.tint ? 28 : 0));
	int routes = 0;
	for (const auto &route : panel.routes) {
		const int label = route.label ? text_width(*route.label) : 0;
		const int mark = mark_width(route.mark, PLATE_H);
		routes += std::max(label, mark) + GAP;
	}
	width = std::max(width, routes - (routes ? GAP : 0));
	if (panel.kind.type == GuideKind::Type::Tab) {
		width = std::max(width,
				road_text_width(font::RoadSize::S56, "EXIT") +
						road_text_width(font::RoadSize::S76, panel.exit.value_or("")) +
						48);
	}
	if (panel.kind.type == GuideKind::Type::Gore)
		width = std::max(width, text_width(panel.exit.value_or("EXIT")) + 144);
	if (panel.kind.type == GuideKind::Type::Direction)
		width += 120;
	return std::max<int>(TILE - 2 * (BORDER_INSET + BORDER + MARGIN), width);
}

int content_height(const GuidePanel &panel)
{
	if (panel.kind.type == GuideKind::Type::Place)
		return 2 * int(TILE) - 2 * (BORDER_INSET + BORDER + PLACE_MARGIN);
	if (panel.kind.type == GuideKind::Type::Tab)
		return static_cast<int>(TILE) - 2 * (BORDER_INSET + BORDER + 22);
	if (panel.kind.type == GuideKind::Type::Gore)
		return 120;
	int height = 0;
	if (panel.layout == GuideLayout::NorthAmerica) {
		if (!panel.routes.empty()) {
			const bool labels = std::any_of(panel.routes.begin(), panel.routes.end(),
					[](const auto &route) { return route.label.has_value(); });
			height +=
					SHIELD_H + (labels ? road_text_height(font::RoadSize::S40) + 10 : 0);
		}
		if (!panel.lines.empty()) {
			if (height)
				height += GAP * 2;
			height += static_cast<int>(panel.lines.size()) *
							  road_text_height(font::RoadSize::S76) +
					  int(panel.lines.size() - 1) * 20;
		}
		if (panel.kind.type == GuideKind::Type::Advance)
			height += road_text_height(font::RoadSize::S56) + (height ? GAP * 2 : 0);
		height = std::max(
				height, panel.kind.type == GuideKind::Type::Direction ? ARROW : 0);
	} else {
		if (panel.exit || panel.kind.type == GuideKind::Type::Advance ||
				panel.kind.type == GuideKind::Type::Direction)
			height = std::max(road_text_height(font::RoadSize::S56) + 48, ARROW);
		if (!panel.lines.empty()) {
			if (height)
				height += GAP * 2;
			height += static_cast<int>(panel.lines.size()) *
							  road_text_height(font::RoadSize::S76) +
					  int(panel.lines.size() - 1) * 26;
		}
		if (!panel.routes.empty())
			height += PLATE_H + (height ? GAP * 2 : 0);
	}
	return std::max<int>(TILE - 2 * (BORDER_INSET + BORDER + MARGIN), height);
}
} // namespace

GuideKind GuideKind::advance(std::string value)
{
	return {Type::Advance, std::move(value), GuideTint::White, false};
}
GuideKind GuideKind::direction()
{
	return {Type::Direction};
}
GuideKind GuideKind::gore()
{
	return {Type::Gore};
}
GuideKind GuideKind::tab()
{
	return {Type::Tab};
}
GuideKind GuideKind::place(GuideTint value, bool has_ended)
{
	return {Type::Place, {}, value, has_ended};
}

std::uint8_t guide_color(GuideTint tint)
{
	switch (tint) {
	case GuideTint::White:
		return colors::WHITE;
	case GuideTint::Black:
		return colors::BLACK;
	case GuideTint::Blue:
		return map_palette::map_color_id(25, 1);
	case GuideTint::Green:
		return map_palette::map_color_id(58, 0);
	case GuideTint::Yellow:
		return map_palette::map_color_id(30, 2);
	case GuideTint::Orange:
		return colors::ORANGE;
	case GuideTint::Red:
		return map_palette::map_color_id(52, 2);
	case GuideTint::Brown:
		return map_palette::map_color_id(37, 0);
	}
	return colors::WHITE;
}

std::optional<GuidePanel> GuidePanel::make(GuideLayout layout, GuideTint tint,
		GuideKind kind, GuideSide side, std::optional<std::string> exit,
		std::vector<GuideRoute> routes, std::vector<GuideLine> lines)
{
	const bool says_something =
			kind.type == GuideKind::Type::Gore ||
			(kind.type == GuideKind::Type::Tab ? exit.has_value()
											   : !routes.empty() || !lines.empty());
	if (!says_something)
		return std::nullopt;
	GuidePanel panel{layout, tint, std::move(kind), side, std::move(exit),
			std::move(routes), std::move(lines)};
	int pad = BORDER_INSET + BORDER + MARGIN;
	if (panel.kind.type == GuideKind::Type::Tab)
		pad = BORDER_INSET + BORDER + 22;
	else if (panel.kind.type == GuideKind::Type::Gore)
		pad = BORDER_INSET + BORDER + GORE_MARGIN;
	else if (panel.kind.type == GuideKind::Type::Place)
		pad = BORDER_INSET + BORDER + PLACE_MARGIN;
	const auto width = static_cast<std::uint32_t>(minimum_width(panel) + 2 * pad);
	const auto height = static_cast<std::uint32_t>(content_height(panel) + 2 * pad);
	const auto cols = std::max<std::uint32_t>(1, (width + TILE - 1) / TILE);
	const auto rows = std::max<std::uint32_t>(1, (height + TILE - 1) / TILE);
	if (cols > MAX_COLS || rows > MAX_ROWS)
		return std::nullopt;
	panel.cols = static_cast<std::uint8_t>(cols);
	panel.rows = static_cast<std::uint8_t>(rows);
	return panel;
}

GuidePanel GuidePanel::folded_panel() const
{
	if (folded)
		return *this;
	GuidePanel result = *this;
	const int pad =
			kind.type == GuideKind::Type::Tab	  ? BORDER_INSET + BORDER + 22
			: kind.type == GuideKind::Type::Gore  ? BORDER_INSET + BORDER + GORE_MARGIN
			: kind.type == GuideKind::Type::Place ? BORDER_INSET + BORDER + PLACE_MARGIN
												  : BORDER_INSET + BORDER + MARGIN;
	const double width = minimum_width(*this) + 2.0 * pad;
	const auto blocks = std::ceil(width / (double(TILE) * std::sqrt(2.0)));
	result.cols = static_cast<std::uint8_t>(2 * std::max(1.0, blocks));
	result.folded = true;
	return result;
}

namespace
{
Canvas render_flat_guide_panel(const GuidePanel &panel, Canvas canvas)
{
	const int width = static_cast<int>(canvas.width);
	const int height = static_cast<int>(canvas.height);
	const auto background = guide_color(panel.tint);
	const auto foreground = ink(panel.tint);
	const bool place = panel.kind.type == GuideKind::Type::Place;
	const int radius = place ? PLACE_RADIUS : 26;
	canvas.rounded_rect(0, 0, width, height, radius, background);
	canvas.stroke_rounded_rect(BORDER_INSET, BORDER_INSET, width - 2 * BORDER_INSET,
			height - 2 * BORDER_INSET, radius - BORDER_INSET / 2, BORDER,
			place ? guide_color(panel.kind.border) : foreground);

	const int pad = BORDER_INSET + BORDER + MARGIN;
	if (panel.kind.type == GuideKind::Type::Tab) {
		const auto number = panel.exit.value_or("");
		const int word_width =
				font::Font::road_face(font::RoadSize::S56, "EXIT").width("EXIT");
		const int number_width =
				font::Font::road_face(font::RoadSize::S76, number).width(number);
		const int total = word_width + 22 + number_width;
		const int x = (width - total) / 2;
		const int top = (height - road_text_height(font::RoadSize::S76)) / 2;
		draw_text(canvas, x,
				top + road_text_height(font::RoadSize::S76) -
						road_text_height(font::RoadSize::S56),
				font::RoadSize::S56, "EXIT", foreground);
		draw_text(canvas, x + word_width + 22, top, font::RoadSize::S76, number,
				foreground);
		return canvas;
	}

	if (place) {
		if (panel.lines.empty())
			return canvas;
		const auto &name = panel.lines.front().text;
		font::RoadSize name_size = font::RoadSize::S40;
		for (const auto size :
				{font::RoadSize::S104, font::RoadSize::S76, font::RoadSize::S56}) {
			if (font::Font::road_face(size, name).width(name) +
							2 * (BORDER_INSET + BORDER + PLACE_MARGIN) <=
					5 * int(TILE)) {
				name_size = size;
				break;
			}
		}
		const int name_h = road_text_height(name_size);
		const bool has_sub = panel.lines.size() > 1;
		const int sub_h = has_sub ? road_text_height(font::RoadSize::S40) : 0;
		const int gap = has_sub ? GAP : 0;
		const int block_h = name_h + gap + sub_h;
		const int first_y = (height - block_h) / 2;
		const int name_width = font::Font::road_face(name_size, name).width(name);
		draw_text(canvas, (width - name_width) / 2, first_y, name_size, name, foreground);
		if (has_sub)
			draw_text(canvas, (width - text_width(panel.lines[1].text)) / 2,
					first_y + name_h + gap, font::RoadSize::S40, panel.lines[1].text,
					foreground);
		if (panel.kind.ended) {
			const int m = BORDER_INSET + BORDER + 8;
			canvas.line(m, height - m, width - m, m, 14, guide_color(GuideTint::Red));
		}
		return canvas;
	}

	if (panel.kind.type == GuideKind::Type::Gore) {
		const int y = (height - PICTOGRAM) / 2;
		const bool north_american = panel.layout == GuideLayout::NorthAmerica;
		const int arrow_x =
				panel.side == GuideSide::Left ? pad : width - pad - GORE_ARROW;
		const int arrow_y = (height - GORE_ARROW) / 2;
		if (north_american) {
			const int label_w = text_width("EXIT");
			const int row_w = label_w + GAP * 2 + GORE_ARROW;
			const int row_x = (width - row_w) / 2;
			centered(canvas, pad, pad, width - 2 * pad,
					road_text_height(font::RoadSize::S56), "EXIT", foreground);
			if (panel.exit && !panel.exit->empty())
				centered(canvas, row_x, height / 2 - 48, label_w, 96, *panel.exit,
						foreground);
			arrow(canvas, arrow_x, arrow_y, GORE_ARROW, panel.side, foreground);
		} else {
			int x = pad;
			if (panel.side == GuideSide::Left) {
				arrow(canvas, x, arrow_y, GORE_ARROW, panel.side, foreground);
				x += GORE_ARROW + GAP;
			}
			exit_glyph(canvas, x, y, PICTOGRAM, foreground);
			x += PICTOGRAM + GAP;
			if (panel.exit)
				centered(canvas, x, y, std::max(1, width - x - pad - GORE_ARROW),
						PICTOGRAM, *panel.exit, foreground);
			if (panel.side == GuideSide::Right)
				arrow(canvas, arrow_x, arrow_y, GORE_ARROW, panel.side, foreground);
		}
		return canvas;
	}

	int y = pad + 8;
	if (panel.layout == GuideLayout::NorthAmerica) {
		const int label_h = road_text_height(font::RoadSize::S40);
		const int cell_gap = GAP * 3;
		int total = 0;
		for (const auto &route : panel.routes) {
			const int label_width = route.label ? text_width(*route.label) : 0;
			const int mark_width = text_width(route.mark.text) + 32;
			total += std::max(label_width, mark_width) + cell_gap;
		}
		if (!panel.routes.empty())
			total -= cell_gap;
		int x = std::max(pad, (width - total) / 2);
		for (const auto &route : panel.routes) {
			const int cell_width = std::max(route.label ? text_width(*route.label) : 0,
					text_width(route.mark.text) + 32);
			if (route.label)
				centered(canvas, x, y, cell_width, label_h, *route.label, foreground);
			route_mark(canvas, route.mark,
					x + (cell_width - text_width(route.mark.text) - 32) / 2,
					y + (route.label ? label_h + 10 : 0), cell_width - 8, SHIELD_H);
			x += cell_width + cell_gap;
		}
		y += panel.routes.empty() ? 0 : SHIELD_H + label_h + GAP;
		for (const auto &line : panel.lines) {
			const int w = std::min(width - 2 * pad, text_width(line.text) + 24);
			const int x = (width - w) / 2;
			if (line.tint)
				canvas.rounded_rect(x, y, w, road_text_height(font::RoadSize::S76) + 12,
						8, guide_color(*line.tint));
			centered(canvas, x + 8, y + 4, w - 16,
					road_text_height(font::RoadSize::S76) + 4, line.text,
					line.tint ? ink(*line.tint) : foreground);
			y += road_text_height(font::RoadSize::S76) + 20;
		}
		if (panel.kind.type == GuideKind::Type::Advance) {
			const auto distance = panel.kind.distance;
			centered(canvas, pad, height - pad - road_text_height(font::RoadSize::S56),
					width - 2 * pad, road_text_height(font::RoadSize::S56), distance,
					foreground);
		} else if (panel.kind.type == GuideKind::Type::Direction) {
			const int ax = panel.side == GuideSide::Left ? pad : width - pad - ARROW;
			arrow(canvas, ax, (height - ARROW) / 2, ARROW, panel.side, foreground);
		}
	} else {
		// Europe and Britain put the exit information at the top, legends at the left,
		// and route plates along the foot of the panel.
		int x = pad;
		if (panel.exit) {
			const bool britain = panel.layout == GuideLayout::Britain;
			const int box_w = text_width(*panel.exit) + (britain ? 28 : 124);
			const int box_h = road_text_height(font::RoadSize::S56) + 32;
			const auto box_color = britain ? guide_color(GuideTint::Black) : background;
			canvas.rounded_rect(x, y, box_w, box_h, 8, box_color);
			if (!britain)
				canvas.stroke_rounded_rect(x, y, box_w, box_h, 8, 4, foreground);
			else
				exit_glyph(canvas, x + 10, y + 6, 54, colors::WHITE);
			centered(canvas, x + (britain ? 62 : 54), y + 4, box_w - (britain ? 68 : 60),
					box_h - 8, *panel.exit, britain ? colors::WHITE : foreground);
			x += box_w + GAP;
		}
		if (panel.kind.type == GuideKind::Type::Advance) {
			const int box_w = text_width(panel.kind.distance) + 32;
			const int box_h = road_text_height(font::RoadSize::S56) + 32;
			canvas.rounded_rect(x, y, box_w, box_h, 8, background);
			canvas.stroke_rounded_rect(x, y, box_w, box_h, 8, 4, foreground);
			centered(canvas, x + 8, y + 4, box_w - 16, box_h - 8, panel.kind.distance,
					foreground);
			x += box_w + GAP;
		}
		if (panel.kind.type == GuideKind::Type::Direction) {
			const int ax = panel.side == GuideSide::Left ? pad : width - pad - ARROW;
			arrow(canvas, ax, y, ARROW, panel.side, foreground);
		}
		y += road_text_height(font::RoadSize::S56) + 48;
		for (const auto &line : panel.lines) {
			const int line_width = text_width(line.text);
			if (line.tint) {
				canvas.rounded_rect(pad, y - 6, line_width + 24,
						road_text_height(font::RoadSize::S76) + 16, 8,
						guide_color(*line.tint));
				draw_text(canvas, pad + 12, y, font::RoadSize::S76, line.text,
						ink(*line.tint));
			} else {
				draw_text(canvas, pad, y, font::RoadSize::S76, line.text, foreground);
			}
			y += road_text_height(font::RoadSize::S76) + 26;
		}
		if (!panel.routes.empty()) {
			int total = 0;
			for (const auto &route : panel.routes)
				total += text_width(route.mark.text) + 42 + GAP;
			int rx = (width - total + GAP) / 2;
			for (const auto &route : panel.routes) {
				const int rw = text_width(route.mark.text) + 42;
				route_mark(canvas, route.mark, rx, height - pad - PLATE_H, rw, PLATE_H);
				rx += rw + GAP;
			}
		}
	}
	return canvas;
}
} // namespace

Canvas render_guide_panel(const GuidePanel &panel)
{
	Canvas canvas(panel.cols, panel.rows);
	if (!panel.folded)
		return render_flat_guide_panel(panel, std::move(canvas));
	const auto seen_width = static_cast<std::uint32_t>(
			std::lround(double(canvas.width) / std::sqrt(2.0)));
	Canvas flat = render_flat_guide_panel(panel,
			Canvas::with_size(std::max<std::uint32_t>(1, seen_width), canvas.height));
	for (std::uint32_t x = 0; x < canvas.width; ++x) {
		const auto from = static_cast<int>(
				(std::uint64_t(x) * flat.width + canvas.width - 1) / canvas.width);
		for (std::uint32_t y = 0; y < canvas.height; ++y)
			canvas.set(static_cast<int>(x), static_cast<int>(y), flat.get(from, y));
	}
	return canvas;
}
} // namespace arnis::decals
