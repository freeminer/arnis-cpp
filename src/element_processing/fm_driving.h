#pragma once

#include <string>
#include <utility>
#include <vector>

namespace arnis::element_processing::fm_driving
{

struct Body
{
	std::string name;
	double length{};
	double width{};
	double radius{};
};

// Java datapack files for player-controlled cars. Kept in a Freeminer-owned
// module so the gameplay-pack writer can consume the same backend-neutral list
// as the Rust implementation.
std::vector<std::pair<std::string, std::string>> pack_files(
		const std::vector<Body> &kinds, double size, double scale, bool police);

// Non-required block tags used by the runtime car collision and step probes.
// Older game versions ignore entries they do not know while retaining the rest.
std::vector<std::pair<std::string, std::string>> block_tags();

} // namespace arnis::element_processing::fm_driving
