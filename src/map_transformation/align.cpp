#include "align.h"
#include "../args.h"
#include "../progress.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <iomanip>
#include <numbers>
#include <sstream>
#include <string_view>

namespace arnis::map_transformation::align
{
namespace
{
constexpr double BIN_DEG = 0.5;
constexpr std::size_t BINS = 180;
constexpr double ON_GRID_DEG = 3.0;
constexpr std::size_t ON_GRID_BINS = 6;
constexpr double SETTLE_DEG = 8.0;
constexpr double MIN_TURN_DEG = 2.0;
constexpr std::int64_t MIN_PIECE = 4;
constexpr double MIN_LENGTH = 400.0;
constexpr double MIN_GAIN = 0.15;

struct Directions
{
	std::array<double, BINS> length{};
	std::array<double, BINS> cos4{};
	std::array<double, BINS> sin4{};
	double total = 0.0;

	void add_line(const std::vector<ProcessedNode> &nodes, const cartesian::XZBBox &area)
	{
		for (std::size_t i = 1; i < nodes.size(); ++i) {
			const auto &a = nodes[i - 1];
			const auto &b = nodes[i];
			const auto dx = static_cast<std::int64_t>(b.x) - a.x;
			const auto dz = static_cast<std::int64_t>(b.z) - a.z;
			if (dx * dx + dz * dz < MIN_PIECE * MIN_PIECE)
				continue;
			const cartesian::XZPoint mid{
					static_cast<int>((static_cast<std::int64_t>(a.x) + b.x) / 2),
					static_cast<int>((static_cast<std::int64_t>(a.z) + b.z) / 2)};
			if (!area.contains(mid))
				continue;

			const double len =
					std::hypot(static_cast<double>(dx), static_cast<double>(dz));
			double deg = std::atan2(static_cast<double>(dz), static_cast<double>(dx)) *
						 (180.0 / std::numbers::pi);
			deg = std::fmod(deg, 90.0);
			if (deg < 0.0)
				deg += 90.0;
			const auto bin = std::min(static_cast<std::size_t>(deg / BIN_DEG), BINS - 1);
			const double radians = 4.0 * deg * (std::numbers::pi / 180.0);
			length[bin] += len;
			cos4[bin] += len * std::cos(radians);
			sin4[bin] += len * std::sin(radians);
			total += len;
		}
	}

	void merge(const Directions &other)
	{
		for (std::size_t i = 0; i < BINS; ++i) {
			length[i] += other.length[i];
			cos4[i] += other.cos4[i];
			sin4[i] += other.sin4[i];
		}
		total += other.total;
	}

	double strongest() const
	{
		const auto ring = [](std::int64_t i) {
			const auto n = static_cast<std::int64_t>(BINS);
			return static_cast<std::size_t>((i % n + n) % n);
		};
		const auto k = static_cast<std::int64_t>(ON_GRID_BINS);
		double best = -1.0;
		std::size_t peak = 0;
		for (std::size_t i = 0; i < BINS; ++i) {
			double smooth = 0.0;
			for (std::int64_t d = -k; d <= k; ++d)
				smooth += static_cast<double>(k + 1 - std::abs(d)) *
						  length[ring(static_cast<std::int64_t>(i) + d)];
			// Rust's Iterator::max_by keeps the last item when the ordering is
			// equal. Retaining that tie-break makes symmetric direction histograms
			// choose the same alignment bin.
			if (smooth >= best) {
				best = smooth;
				peak = i;
			}
		}

		double centre = (static_cast<double>(peak) + 0.5) * BIN_DEG;
		for (int iteration = 0; iteration < 20; ++iteration) {
			double c = 0.0, s = 0.0;
			for (std::size_t i = 0; i < BINS; ++i) {
				const double raw =
						(static_cast<double>(i) + 0.5) * BIN_DEG - centre + 45.0;
				const double off = std::fmod(std::fmod(raw, 90.0) + 90.0, 90.0) - 45.0;
				const double weight = std::max(0.0, 1.0 - std::abs(off) / SETTLE_DEG);
				c += weight * cos4[i];
				s += weight * sin4[i];
			}
			const double next =
					std::fmod(std::atan2(s, c) * (45.0 / std::numbers::pi) + 90.0, 90.0);
			const double delta = std::fmod(next - centre + 135.0, 90.0) - 45.0;
			centre = next;
			if (std::abs(delta) < 0.01)
				break;
		}
		return centre;
	}

	double on_grid(double rotation, double tolerance) const
	{
		if (total <= 0.0)
			return 0.0;
		double on = 0.0;
		for (std::size_t i = 0; i < BINS; ++i) {
			double deg =
					std::fmod((static_cast<double>(i) + 0.5) * BIN_DEG + rotation, 90.0);
			if (deg < 0.0)
				deg += 90.0;
			if (std::min(deg, 90.0 - deg) <= tolerance)
				on += length[i];
		}
		return on / total;
	}
};

bool is_building(const tags_t &tags)
{
	const auto it = tags.find("building");
	return it != tags.end() && it->second != "no";
}

bool is_road(const tags_t &tags)
{
	static constexpr std::array<std::string_view, 9> types{"motorway", "trunk", "primary",
			"secondary", "tertiary", "unclassified", "residential", "living_street",
			"pedestrian"};
	const auto it = tags.find("highway");
	return it != tags.end() &&
		   std::find(types.begin(), types.end(), it->second) != types.end();
}
} // namespace

std::optional<Alignment> street_alignment(
		const std::vector<ProcessedElement> &elements, const cartesian::XZBBox &area)
{
	Directions walls, roads;
	for (const auto &element : elements) {
		if (element.is_way()) {
			const auto &way = element.as_way();
			if (is_building(way.tags))
				walls.add_line(way.nodes, area);
			else if (is_road(way.tags))
				roads.add_line(way.nodes, area);
		} else if (element.is_relation()) {
			const auto &relation = element.as_relation();
			if (!is_building(relation.tags))
				continue;
			for (const auto &member : relation.members)
				if (member.role == ProcessedMemberRole::Outer && member.way)
					walls.add_line(member.way->nodes, area);
		}
	}

	Source source = Source::Buildings;
	Directions directions = walls;
	if (walls.total < MIN_LENGTH) {
		directions.merge(roads);
		source = Source::BuildingsAndRoads;
	}
	if (directions.total < MIN_LENGTH)
		return std::nullopt;

	double turn = -directions.strongest();
	if (turn <= -45.0)
		turn += 90.0;
	turn = std::round(turn * 10.0) / 10.0;
	const double tolerance = std::clamp(std::abs(turn) / 2.0, 1.0, ON_GRID_DEG);
	const double before = directions.on_grid(0.0, tolerance);
	const double after = directions.on_grid(turn, tolerance);
	const bool worthwhile = after - before >= MIN_GAIN && std::abs(turn) >= MIN_TURN_DEG;
	return Alignment{turn, worthwhile ? turn : 0.0, before, after, source};
}

void settle(Args &args, const std::vector<ProcessedElement> &elements,
		const cartesian::XZBBox &area)
{
	if (!args.align_to_streets)
		return;
	if (args.skip_osm()) {
		no_map(args);
		return;
	}
	const auto pct = [](double share) { return std::round(share * 100.0); };
	std::string full;
	std::string short_message;
	if (args.climate_mode == climate::ClimateMode::PerPosition) {
		full = "Align to streets: not with the per-position climate, not turned";
		short_message = "Not turned: per-position climate";
	} else if (const auto alignment = street_alignment(elements, area); !alignment) {
		full = "Align to streets: too few buildings or streets to measure, not turned";
		short_message = "Not turned: too few buildings";
	} else if (std::abs(alignment->turn) < MIN_TURN_DEG) {
		full = "Align to streets: the buildings' main direction already follows the block grid, not turned";
		short_message = "Not turned: already on the grid";
	} else if (alignment->rotation == 0.0) {
		std::ostringstream message;
		message << "Align to streets: turning " << std::fixed << std::setprecision(1)
				<< alignment->turn << "° would put only "
				<< static_cast<int>(pct(alignment->after))
				<< "% of walls on the block grid instead of "
				<< static_cast<int>(pct(alignment->before)) << "%, not turned";
		full = message.str();
		short_message = "Not turned: no clear direction";
	} else {
		args.rotation = alignment->rotation;
		const char *what =
				alignment->source == Source::Buildings ? "walls" : "walls and streets";
		std::ostringstream message;
		message << "Align to streets: turned " << std::fixed << std::setprecision(1)
				<< alignment->rotation << "°, " << static_cast<int>(pct(alignment->after))
				<< "% of " << what << " on the block grid (was "
				<< static_cast<int>(pct(alignment->before)) << "%)";
		full = message.str();
		std::ostringstream short_out;
		short_out << "Aligned to streets: " << std::fixed << std::setprecision(1)
				  << alignment->rotation << "°";
		short_message = short_out.str();
	}
	std::cout << full << '\n';
	progress::emit_gui_progress_update(progress::MESSAGE_ONLY, short_message);
}

void no_map(const Args &args)
{
	if (!args.align_to_streets)
		return;
	constexpr auto message =
			"Align to streets: no buildings or streets are loaded at this scale, not turned";
	std::cout << message << '\n';
	progress::emit_gui_progress_update(
			progress::MESSAGE_ONLY, "Not turned: no map at this scale");
}

} // namespace arnis::map_transformation::align
