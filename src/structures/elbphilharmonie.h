#pragma once

#include "schem_decoder.h"

namespace arnis::structures::elbphilharmonie
{
inline constexpr int GROUND = 3;
inline constexpr int ORIGIN_X = 66;
inline constexpr int ORIGIN_Z = 26;

PalettizedSchematic build();
}
