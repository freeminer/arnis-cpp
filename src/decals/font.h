#pragma once
#include "draw.h"
#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>
namespace arnis::decals::font
{
enum class FontSize
{
	S12,
	S18,
	S28,
	S44,
	S64
};
enum class RoadSize
{
	S40,
	S56,
	S76,
	S104
};
struct Glyph
{
	std::uint16_t x{};
	std::uint8_t width{};
	std::int8_t cursor_offset{};
	std::uint8_t advance{};
};
class Font
{
	std::vector<std::uint8_t> atlas_;
	int atlas_width_{};
	int atlas_height_{};
	std::uint8_t line_height_{};
	std::uint8_t cap_top_{};
	std::uint8_t ascent_{};
	std::unordered_map<char32_t, Glyph> glyphs_;
	static std::optional<Font> load_named(
			const std::string &stem, const std::filesystem::path &root);

public:
	static std::optional<Font> load(
			FontSize size, const std::filesystem::path &root = {});
	static std::optional<Font> load_road(
			RoadSize size, const std::filesystem::path &root = {});
	static const Font &get(FontSize size);
	static const Font &road_face(RoadSize size, const std::string &text);
	int line_height() const { return line_height_; }
	int cap_top() const { return cap_top_; }
	int cap_height() const { return ascent_ - cap_top_; }
	bool covers(const std::string &text) const;
	int width(const std::string &text, int scale = 1) const;
	int draw(Canvas &canvas, int x, int y, const std::string &text,
			std::uint8_t foreground, int scale = 1) const;
	void draw_centered(Canvas &canvas, int center_x, int y, const std::string &text,
			std::uint8_t foreground, int scale = 1) const;
};
struct TextLayout
{
	FontSize size{FontSize::S12};
	int scale{1};
	std::vector<std::string> lines;
	int line_height() const;
	int height() const;
	int width() const;
	void draw_centered(
			Canvas &canvas, int center_x, int center_y, std::uint8_t foreground) const;
};
bool supports(const std::string &text);
bool road_supports(const std::string &text);
std::optional<TextLayout> fit_text(const std::string &text, int max_width, int max_height,
		FontSize largest, bool allow_wrap);
}
