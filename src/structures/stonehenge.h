#pragma once

#include "schem_decoder.h"

namespace arnis::structures::stonehenge
{
inline constexpr int CENTRE_X = 64;
inline constexpr int CENTRE_Z = 107;
inline constexpr int GROUND = 2;
inline constexpr std::pair<const char *, std::uint64_t> MAPPED[] = {
		{"node", 11959515807ULL}, {"node", 11959515808ULL}, {"node", 11959515809ULL},
		{"node", 11959515810ULL}};

PalettizedSchematic build();

} // namespace arnis::structures::stonehenge
