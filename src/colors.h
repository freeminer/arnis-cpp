#pragma once

#include <cstdint>
#include <optional>
#include <string_view>
#include <array>
#include <tuple>

using RGBTuple = std::tuple<std::uint8_t, std::uint8_t, std::uint8_t>;
using RGB = RGBTuple;

std::optional<RGBTuple> full_hex_color_to_rgb_tuple(std::string_view text);

std::optional<RGBTuple> short_hex_color_to_rgb_tuple(std::string_view text);

std::optional<RGBTuple> color_name_to_rgb_tuple(std::string_view text);

std::optional<RGBTuple> color_text_to_rgb_tuple(std::string_view text);
bool is_colour_word(std::string_view text);
std::optional<RGBTuple> wall_colour_to_rgb_tuple(std::string_view text);
std::optional<RGBTuple> roof_colour_to_rgb_tuple(std::string_view text);
inline constexpr RGBTuple GREEN_PAINT{104, 114, 58};
inline constexpr RGBTuple BLUE_PAINT{102, 100, 138};

std::uint32_t rgb_distance(const RGBTuple &from, const RGBTuple &to);
// Squared perceptual distance in Oklab; used by 3D model material mapping.
float oklab_distance(const RGBTuple &from, const RGBTuple &to);
std::array<float, 3> oklab_components(const RGBTuple &color);
// Rust-compatible helpers for callers that already have Oklab components or
// prefer the explicit RGB-to-Oklab function name.
float oklab_distance_lab(
		const std::array<float, 3> &from, const std::array<float, 3> &to);
std::array<float, 3> rgb_to_oklab(
		std::uint8_t red, std::uint8_t green, std::uint8_t blue);
