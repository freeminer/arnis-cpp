#pragma once

#include "schem_decoder.h"

namespace arnis::structures::september_11_memorial
{
inline constexpr int SQUARE_SIDE = 62;
inline constexpr int NORTH_SIDE = 84;
inline constexpr int PLAZA = 9 + 6 + 1;
inline constexpr int GROUND = PLAZA + 1;

PalettizedSchematic build_square();
PalettizedSchematic build();
} // namespace arnis::structures::september_11_memorial
