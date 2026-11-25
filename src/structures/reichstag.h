#pragma once

#include "schem_decoder.h"

namespace arnis::structures::reichstag
{
inline constexpr double ANCHOR_X = 60.0;
inline constexpr double ANCHOR_Z = 70.0;
inline constexpr int GROUND = 0;

PalettizedSchematic build();
} // namespace arnis::structures::reichstag
