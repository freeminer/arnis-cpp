#pragma once

#include <optional>
#include <string_view>

namespace arnis::fm_country
{

// ISO 3166-1 alpha-2 country code for a point, including the nearest mapped
// border within 1.5 degrees; points farther offshore return no country.
std::optional<std::string_view> country_at(double latitude, double longitude);

} // namespace arnis::fm_country
