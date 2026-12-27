#pragma once

#include <optional>
#include <string>
#include <string_view>

namespace arnis::tile_mirror
{
// Route Arnis tile-host URLs through the mirror while the primary host is
// unavailable. Failures are shared by tile archives and other tile-host data.
std::string route(std::string_view url);
bool failed(std::string_view target, std::optional<long> status, std::string_view why);
} // namespace arnis::tile_mirror
