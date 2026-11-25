#pragma once

#include "copc.h"

#include <filesystem>
#include <functional>
#include <optional>
#include <span>
#include <string>
#include <vector>

namespace arnis::survey::laz_decoder
{
using Visit =
		std::function<void(const copc::PointLayout &, std::span<const std::uint8_t>)>;

// Decode a complete LAS/LAZ stream and visit its normalized point records.
// Only fields consumed by survey::laser::Measure are materialized.
std::optional<std::string> decode_file(
		const std::filesystem::path &path, const Visit &visit);
std::optional<std::string> decode_bytes(
		std::span<const std::uint8_t> bytes, const Visit &visit);
// Decode a single COPC node's layered LAZ chunk using the file's LASzip VLR.
std::optional<std::string> decode_copc_chunk(const copc::Header &header,
		std::span<const std::uint8_t> chunk, std::uint64_t point_count,
		const Visit &visit);
bool available();
} // namespace arnis::survey::laz_decoder
