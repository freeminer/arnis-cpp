#include <string>
#include <string_view>
#include <optional>
#include <tuple>
#include <cctype>
#include <algorithm>
#include <cstdint>
#include <charconv>
#include <array>
#include <cmath>
#include <numbers>
#include <string_view>

#include "colors.h"
#include "unicode_text.h"

namespace
{
std::optional<RGBTuple> hex_rgb(std::string_view digits)
{
	if (digits.size() != 6 ||
			!std::all_of(digits.begin(), digits.end(),
					[](unsigned char c) { return std::isxdigit(c) != 0; }))
		return std::nullopt;
	std::array<std::uint8_t, 3> channels{};
	for (std::size_t i = 0; i < channels.size(); ++i) {
		unsigned int value = 0;
		const auto result = std::from_chars(
				digits.data() + i * 2, digits.data() + i * 2 + 2, value, 16);
		if (result.ec != std::errc{})
			return std::nullopt;
		channels[i] = static_cast<std::uint8_t>(value);
	}
	return RGBTuple{channels[0], channels[1], channels[2]};
}

std::optional<RGBTuple> bare_hex_color_to_rgb_tuple(std::string_view text)
{
	const bool prefixed = !text.empty() && text.front() == '#';
	const auto digits = prefixed ? text.substr(1) : text;
	if (digits.size() == 6)
		return prefixed ? std::nullopt : hex_rgb(digits);
	if (digits.size() != 8 ||
			!std::all_of(digits.begin(), digits.end(),
					[](unsigned char c) { return std::isxdigit(c) != 0; }))
		return std::nullopt;
	const auto is_ff = [](std::string_view pair) {
		return pair.size() == 2 &&
			   static_cast<char>(std::tolower(static_cast<unsigned char>(pair[0]))) ==
					   'f' &&
			   static_cast<char>(std::tolower(static_cast<unsigned char>(pair[1]))) ==
					   'f';
	};
	const bool front_alpha = is_ff(digits.substr(0, 2));
	const bool back_alpha = is_ff(digits.substr(6, 2));
	// CSS-style prefixed RGBA puts alpha last; bare mapper hex commonly puts it first.
	if (prefixed && back_alpha)
		return hex_rgb(digits.substr(0, 6));
	if (front_alpha)
		return hex_rgb(digits.substr(2, 6));
	if (back_alpha)
		return hex_rgb(digits.substr(0, 6));
	return std::nullopt;
}

bool is_unicode_whitespace(std::uint32_t codepoint)
{
	return (codepoint >= 0x0009 && codepoint <= 0x000d) || codepoint == 0x0020 ||
		   codepoint == 0x0085 || codepoint == 0x00a0 || codepoint == 0x1680 ||
		   (codepoint >= 0x2000 && codepoint <= 0x200a) || codepoint == 0x2028 ||
		   codepoint == 0x2029 || codepoint == 0x202f || codepoint == 0x205f ||
		   codepoint == 0x3000;
}

std::string_view trim_unicode_whitespace(std::string_view text)
{
	std::size_t begin = 0;
	while (begin < text.size()) {
		const auto [codepoint, length] = arnis::unicode_text::codepoint_at(text, begin);
		if (!is_unicode_whitespace(codepoint))
			break;
		begin += length;
	}
	std::size_t end = text.size();
	while (end > begin) {
		std::size_t start = end - 1;
		while (start > begin && (static_cast<unsigned char>(text[start]) & 0xc0) == 0x80)
			--start;
		const auto [codepoint, length] = arnis::unicode_text::codepoint_at(text, start);
		if (start + length != end || !is_unicode_whitespace(codepoint))
			break;
		end = start;
	}
	return text.substr(begin, end - begin);
}

std::string normalize_color_name(std::string_view text)
{
	const auto lower = arnis::unicode_text::lowercase(text);
	std::string normalized;
	normalized.reserve(lower.size());
	for (std::size_t offset = 0; offset < lower.size();) {
		const auto [codepoint, length] = arnis::unicode_text::codepoint_at(lower, offset);
		if (!is_unicode_whitespace(codepoint) && codepoint != '_' && codepoint != '-')
			normalized.append(lower, offset, length);
		offset += length;
	}
	return normalized;
}
} // namespace

std::optional<RGBTuple> color_text_to_rgb_tuple(std::string_view text)
{
	text = trim_unicode_whitespace(text);
	if (auto rgb = full_hex_color_to_rgb_tuple(text))
		return rgb;
	if (auto rgb = short_hex_color_to_rgb_tuple(text))
		return rgb;
	if (auto rgb = bare_hex_color_to_rgb_tuple(text))
		return rgb;
	if (auto rgb = color_name_to_rgb_tuple(text))
		return rgb;
	return std::nullopt;
}

namespace
{
std::optional<std::string_view> vivid_family(std::string_view text)
{
	const auto rgb = color_name_to_rgb_tuple(text);
	if (!rgb)
		return std::nullopt;
	const auto lab = oklab_components(*rgb);
	const double l = lab[0], a = lab[1], b = lab[2];
	const double chroma = std::hypot(a, b);
	const double hue =
			std::fmod(std::atan2(b, a) * 180.0 / std::numbers::pi + 360.0, 360.0);
	const bool warm = !(hue >= 60.0 && hue < 345.0);
	const bool cool = hue >= 165.0 && hue < 345.0;
	const bool pale = (l >= .86 && chroma < .2) || (warm && l >= .7 && chroma < .18);
	if (pale || (chroma < .135 && !(cool && l < .7 && chroma >= .085)))
		return std::nullopt;
	if (hue < 42.0 || hue >= 345.0)
		return "red";
	if (hue < 75.0)
		return l < .6 ? "brown" : "orange";
	if (hue < 115.0)
		return "yellow";
	if (hue < 165.0)
		return "green";
	return "blue";
}
} // namespace

bool is_colour_word(std::string_view text)
{
	return color_name_to_rgb_tuple(trim_unicode_whitespace(text)).has_value();
}

std::optional<RGBTuple> wall_colour_to_rgb_tuple(std::string_view text)
{
	const auto name = normalize_color_name(trim_unicode_whitespace(text));
	if (name == "yellow" || name == "gold" || name == "goldenrod")
		return RGBTuple{224, 214, 170};
	if (name == "orange")
		return RGBTuple{152, 94, 68};
	if (name == "red" || name == "maroon" || name == "darkred")
		return RGBTuple{146, 68, 54};
	if (name == "brown")
		return RGBTuple{146, 96, 64};
	if (name == "green" || name == "olive")
		return GREEN_PAINT;
	if (name == "blue" || name == "purple" || name == "violet" || name == "cyan" ||
			name == "aqua" || name == "turquoise")
		return BLUE_PAINT;
	if (name == "beige")
		return RGBTuple{207, 197, 176};
	if (name == "cream")
		return RGBTuple{232, 221, 182};
	if (const auto family = vivid_family(text))
		return wall_colour_to_rgb_tuple(*family);
	return color_text_to_rgb_tuple(text);
}

std::optional<RGBTuple> roof_colour_to_rgb_tuple(std::string_view text)
{
	const auto name = normalize_color_name(trim_unicode_whitespace(text));
	if (name == "red")
		return RGBTuple{143, 61, 46};
	if (name == "orange")
		return RGBTuple{152, 94, 68};
	if (name == "brown")
		return RGBTuple{112, 64, 46};
	if (name == "yellow")
		return RGBTuple{250, 225, 150};
	if (name == "blue")
		return RGBTuple{80, 86, 98};
	if (name == "green" || name == "olive" || name == "cyan" || name == "aqua")
		return RGBTuple{82, 163, 133};
	if (name == "black")
		return RGBTuple{34, 31, 36};
	if (const auto family = vivid_family(text))
		return roof_colour_to_rgb_tuple(*family);
	return color_text_to_rgb_tuple(text);
}

std::uint32_t rgb_distance(const RGBTuple &from, const RGBTuple &to)
{
	std::int32_t dr = static_cast<std::int32_t>(std::get<0>(from)) -
					  static_cast<std::int32_t>(std::get<0>(to));
	std::int32_t dg = static_cast<std::int32_t>(std::get<1>(from)) -
					  static_cast<std::int32_t>(std::get<1>(to));
	std::int32_t db = static_cast<std::int32_t>(std::get<2>(from)) -
					  static_cast<std::int32_t>(std::get<2>(to));
	std::int32_t dist = dr * dr + dg * dg + db * db;
	return static_cast<std::uint32_t>(dist);
}
std::array<float, 3> oklab_components(const RGBTuple &c)
{
	auto linear = [](std::uint8_t v) {
		const float x = float(v) / 255.f;
		return x <= .04045f ? x / 12.92f : std::pow((x + .055f) / 1.055f, 2.4f);
	};
	const float r = linear(std::get<0>(c)), g = linear(std::get<1>(c)),
				b = linear(std::get<2>(c));
	const float l = std::cbrt(.41222147f * r + .53633255f * g + .051445995f * b);
	const float m = std::cbrt(.2119035f * r + .6806995f * g + .10739696f * b);
	const float s = std::cbrt(.08830246f * r + .28171884f * g + .6299787f * b);
	return {.21045426f * l + .7936178f * m - .004072047f * s,
			1.9779985f * l - 2.4285922f * m + .4505937f * s,
			.025904037f * l + .78277177f * m - .80867577f * s};
}
float oklab_distance(const RGBTuple &from, const RGBTuple &to)
{
	const auto a = oklab_components(from), b = oklab_components(to);
	return oklab_distance_lab(a, b);
}
float oklab_distance_lab(const std::array<float, 3> &from, const std::array<float, 3> &to)
{
	const float dl = from[0] - to[0], da = from[1] - to[1], db = from[2] - to[2];
	return dl * dl + da * da + db * db;
}
std::array<float, 3> rgb_to_oklab(std::uint8_t red, std::uint8_t green, std::uint8_t blue)
{
	return oklab_components(RGBTuple{red, green, blue});
}
std::optional<RGBTuple> color_name_to_rgb_tuple(std::string_view text)
{
	const std::string normalized = normalize_color_name(text);
	text = normalized;
	if (text == "aqua" || text == "cyan")
		return std::make_optional(
				std::make_tuple<std::uint8_t, std::uint8_t, std::uint8_t>(0, 255, 255));
	if (text == "beige")
		return std::make_optional(
				std::make_tuple<std::uint8_t, std::uint8_t, std::uint8_t>(187, 173, 142));
	if (text == "black")
		return std::make_optional(
				std::make_tuple<std::uint8_t, std::uint8_t, std::uint8_t>(0, 0, 0));
	if (text == "blue")
		return std::make_optional(
				std::make_tuple<std::uint8_t, std::uint8_t, std::uint8_t>(0, 0, 255));
	if (text == "brown")
		return std::make_optional(
				std::make_tuple<std::uint8_t, std::uint8_t, std::uint8_t>(128, 64, 0));
	if (text == "darkgray" || text == "darkgrey")
		return RGBTuple{96, 96, 96};
	if (text == "darkbrown")
		return RGBTuple{90, 50, 20};
	if (text == "darkred")
		return RGBTuple{139, 0, 0};
	if (text == "dimgray" || text == "dimgrey")
		return RGBTuple{105, 105, 105};
	if (text == "firebrick")
		return RGBTuple{178, 34, 34};
	if (text == "fuchsia" || text == "magenta")
		return std::make_optional(
				std::make_tuple<std::uint8_t, std::uint8_t, std::uint8_t>(255, 0, 255));
	if (text == "gold")
		return RGBTuple{255, 215, 0};
	if (text == "gray" || text == "grey")
		return std::make_optional(
				std::make_tuple<std::uint8_t, std::uint8_t, std::uint8_t>(128, 128, 128));
	if (text == "green")
		return std::make_optional(
				std::make_tuple<std::uint8_t, std::uint8_t, std::uint8_t>(0, 128, 0));
	if (text == "ivory")
		return RGBTuple{255, 255, 240};
	if (text == "khaki")
		return RGBTuple{240, 230, 140};
	if (text == "lightblue")
		return RGBTuple{173, 216, 230};
	if (text == "lightgray" || text == "lightgrey")
		return RGBTuple{211, 211, 211};
	if (text == "lightgreen")
		return RGBTuple{144, 238, 144};
	if (text == "lightyellow")
		return RGBTuple{255, 255, 224};
	if (text == "lime")
		return std::make_optional(
				std::make_tuple<std::uint8_t, std::uint8_t, std::uint8_t>(0, 255, 0));
	if (text == "limestone")
		return RGBTuple{246, 240, 208};
	if (text == "maroon")
		return std::make_optional(
				std::make_tuple<std::uint8_t, std::uint8_t, std::uint8_t>(128, 0, 0));
	if (text == "navy")
		return std::make_optional(
				std::make_tuple<std::uint8_t, std::uint8_t, std::uint8_t>(0, 0, 128));
	if (text == "olive")
		return std::make_optional(
				std::make_tuple<std::uint8_t, std::uint8_t, std::uint8_t>(128, 128, 0));
	if (text == "orange")
		return std::make_optional(
				std::make_tuple<std::uint8_t, std::uint8_t, std::uint8_t>(255, 128, 0));
	if (text == "pink")
		return RGBTuple{255, 192, 203};
	if (text == "purple")
		return std::make_optional(
				std::make_tuple<std::uint8_t, std::uint8_t, std::uint8_t>(128, 0, 128));
	if (text == "red")
		return std::make_optional(
				std::make_tuple<std::uint8_t, std::uint8_t, std::uint8_t>(255, 0, 0));
	if (text == "salmon")
		return RGBTuple{250, 128, 114};
	if (text == "sandstone")
		return RGBTuple{215, 188, 138};
	if (text == "silver")
		return std::make_optional(
				std::make_tuple<std::uint8_t, std::uint8_t, std::uint8_t>(192, 192, 192));
	if (text == "tan")
		return RGBTuple{210, 180, 140};
	if (text == "teal")
		return std::make_optional(
				std::make_tuple<std::uint8_t, std::uint8_t, std::uint8_t>(0, 128, 128));
	if (text == "white")
		return std::make_optional(
				std::make_tuple<std::uint8_t, std::uint8_t, std::uint8_t>(255, 255, 255));
	if (text == "yellow")
		return std::make_optional(
				std::make_tuple<std::uint8_t, std::uint8_t, std::uint8_t>(255, 255, 0));
	struct NamedColor
	{
		std::string_view name;
		RGBTuple rgb;
	};
	static constexpr NamedColor additional[]{
			{"aliceblue", {240, 248, 255}},
			{"antiquewhite", {250, 235, 215}},
			{"aquamarine", {127, 255, 212}},
			{"azure", {240, 255, 255}},
			{"bisque", {255, 228, 196}},
			{"blanchedalmond", {255, 235, 205}},
			{"blueviolet", {138, 43, 226}},
			{"burlywood", {222, 184, 135}},
			{"cadetblue", {95, 158, 160}},
			{"chartreuse", {127, 255, 0}},
			{"chocolate", {210, 105, 30}},
			{"coral", {255, 127, 80}},
			{"cornflowerblue", {100, 149, 237}},
			{"cornsilk", {255, 248, 220}},
			{"cream", {255, 253, 208}},
			{"crimson", {220, 20, 60}},
			{"darkblue", {0, 0, 139}},
			{"darkcyan", {0, 139, 139}},
			{"darkgoldenrod", {184, 134, 11}},
			{"darkgreen", {0, 100, 0}},
			{"darkkhaki", {189, 183, 107}},
			{"darkmagenta", {139, 0, 139}},
			{"darkolivegreen", {85, 107, 47}},
			{"darkorange", {255, 140, 0}},
			{"darkorchid", {153, 50, 204}},
			{"darksalmon", {233, 150, 122}},
			{"darkseagreen", {143, 188, 143}},
			{"darkslateblue", {72, 61, 139}},
			{"darkslategray", {47, 79, 79}},
			{"darkslategrey", {47, 79, 79}},
			{"darkturquoise", {0, 206, 209}},
			{"darkviolet", {148, 0, 211}},
			{"deeppink", {255, 20, 147}},
			{"deepskyblue", {0, 191, 255}},
			{"dodgerblue", {30, 144, 255}},
			{"floralwhite", {255, 250, 240}},
			{"forestgreen", {34, 139, 34}},
			{"gainsboro", {220, 220, 220}},
			{"ghostwhite", {248, 248, 255}},
			{"goldenrod", {218, 165, 32}},
			{"greenyellow", {173, 255, 47}},
			{"honeydew", {240, 255, 240}},
			{"hotpink", {255, 105, 180}},
			{"indianred", {205, 92, 92}},
			{"indigo", {75, 0, 130}},
			{"lavender", {230, 230, 250}},
			{"lavenderblush", {255, 240, 245}},
			{"lawngreen", {124, 252, 0}},
			{"lemonchiffon", {255, 250, 205}},
			{"lightcoral", {240, 128, 128}},
			{"lightcyan", {224, 255, 255}},
			{"lightgoldenrodyellow", {250, 250, 210}},
			{"lightpink", {255, 182, 193}},
			{"lightsalmon", {255, 160, 122}},
			{"lightseagreen", {32, 178, 170}},
			{"lightskyblue", {135, 206, 250}},
			{"lightslategray", {119, 136, 153}},
			{"lightslategrey", {119, 136, 153}},
			{"lightsteelblue", {176, 196, 222}},
			{"limegreen", {50, 205, 50}},
			{"linen", {250, 240, 230}},
			{"mediumaquamarine", {102, 205, 170}},
			{"mediumblue", {0, 0, 205}},
			{"mediumorchid", {186, 85, 211}},
			{"mediumpurple", {147, 112, 219}},
			{"mediumseagreen", {60, 179, 113}},
			{"mediumslateblue", {123, 104, 238}},
			{"mediumspringgreen", {0, 250, 154}},
			{"mediumturquoise", {72, 209, 204}},
			{"mediumvioletred", {199, 21, 133}},
			{"midnightblue", {25, 25, 112}},
			{"mintcream", {245, 255, 250}},
			{"mistyrose", {255, 228, 225}},
			{"moccasin", {255, 228, 181}},
			{"navajowhite", {255, 222, 173}},
			{"oldlace", {253, 245, 230}},
			{"olivedrab", {107, 142, 35}},
			{"orangered", {255, 69, 0}},
			{"orchid", {218, 112, 214}},
			{"palegoldenrod", {238, 232, 170}},
			{"palegreen", {152, 251, 152}},
			{"paleturquoise", {175, 238, 238}},
			{"palevioletred", {219, 112, 147}},
			{"papayawhip", {255, 239, 213}},
			{"peachpuff", {255, 218, 185}},
			{"peru", {205, 133, 63}},
			{"plum", {221, 160, 221}},
			{"powderblue", {176, 224, 230}},
			{"rebeccapurple", {102, 51, 153}},
			{"rosybrown", {188, 143, 143}},
			{"royalblue", {65, 105, 225}},
			{"saddlebrown", {139, 69, 19}},
			{"sandybrown", {244, 164, 96}},
			{"seagreen", {46, 139, 87}},
			{"seashell", {255, 245, 238}},
			{"sienna", {160, 82, 45}},
			{"skyblue", {135, 206, 235}},
			{"slateblue", {106, 90, 205}},
			{"slategray", {112, 128, 144}},
			{"slategrey", {112, 128, 144}},
			{"snow", {255, 250, 250}},
			{"springgreen", {0, 255, 127}},
			{"steelblue", {70, 130, 180}},
			{"thistle", {216, 191, 216}},
			{"tomato", {255, 99, 71}},
			{"turquoise", {64, 224, 208}},
			{"violet", {238, 130, 238}},
			{"wheat", {245, 222, 179}},
			{"whitesmoke", {245, 245, 245}},
			{"yellowgreen", {154, 205, 50}},
	};
	for (const auto &color : additional)
		if (text == color.name)
			return color.rgb;
	return std::nullopt;
}
std::optional<RGBTuple> short_hex_color_to_rgb_tuple(std::string_view text)
{
	if (text.size() != 4 || text.front() != '#' ||
			!std::all_of(text.begin() + 1, text.end(), [](char c) {
				return std::isxdigit(static_cast<unsigned char>(c)) != 0;
			})) {
		return std::nullopt;
	}

	unsigned int v;
	auto res = std::from_chars(text.data() + 1, text.data() + 2, v, 16);
	if (res.ec != std::errc())
		return std::nullopt;
	std::uint8_t r = static_cast<std::uint8_t>(v);
	r = static_cast<std::uint8_t>(r | (r << 4));

	res = std::from_chars(text.data() + 2, text.data() + 3, v, 16);
	if (res.ec != std::errc())
		return std::nullopt;
	std::uint8_t g = static_cast<std::uint8_t>(v);
	g = static_cast<std::uint8_t>(g | (g << 4));

	res = std::from_chars(text.data() + 3, text.data() + 4, v, 16);
	if (res.ec != std::errc())
		return std::nullopt;
	std::uint8_t b = static_cast<std::uint8_t>(v);
	b = static_cast<std::uint8_t>(b | (b << 4));

	return std::make_optional(std::make_tuple(r, g, b));
}
std::optional<RGBTuple> full_hex_color_to_rgb_tuple(std::string_view text)
{
	if (text.size() != 7 || text.front() != '#' ||
			!std::all_of(text.begin() + 1, text.end(), [](char c) {
				return std::isxdigit(static_cast<unsigned char>(c)) != 0;
			})) {
		return std::nullopt;
	}

	unsigned int v;
	auto res = std::from_chars(text.data() + 1, text.data() + 3, v, 16);
	if (res.ec != std::errc())
		return std::nullopt;
	std::uint8_t r = static_cast<std::uint8_t>(v);

	res = std::from_chars(text.data() + 3, text.data() + 5, v, 16);
	if (res.ec != std::errc())
		return std::nullopt;
	std::uint8_t g = static_cast<std::uint8_t>(v);

	res = std::from_chars(text.data() + 5, text.data() + 7, v, 16);
	if (res.ec != std::errc())
		return std::nullopt;
	std::uint8_t b = static_cast<std::uint8_t>(v);

	return std::make_optional(std::make_tuple(r, g, b));
}
