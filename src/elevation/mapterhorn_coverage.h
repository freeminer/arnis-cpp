#pragma once

#include "elevation.h"
#include "providers.h"
#include <filesystem>

namespace arnis::elevation::providers
{
// Fetches Mapterhorn's source-coverage polygons and marks GLO-30-only cells.
// Coverage is advisory: on network/cache failure, elevation generation proceeds
// without surface-model adjustment.
void mark_mapterhorn_surface_model(const GeoBBox &bbox,
		const std::filesystem::path &cache_root, SourcePixels &source, std::size_t width,
		std::size_t height);
}
