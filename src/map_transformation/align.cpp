#include "align.h"
#include "../args.h"
#include "../mode_filter.h"
#include "../osm_parser.h"
#include "../osm_tiles.h"
#include "../projection/projection_spec.h"
#include "../progress.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <iomanip>
#include <numbers>
#include <sstream>
#include <string_view>
#include <mutex>
#include <unordered_map>
#include <memory>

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
constexpr double VOTE_SPAN_M = 2500.0;
constexpr const char *FEW = "too few buildings in the tile archive";

using Measured = std::pair<std::string, std::optional<Decision>>;
std::mutex measured_mutex;
std::optional<Measured> last_measured;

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

Decision decide(const Args &args, const std::optional<Alignment> &alignment)
{
	const auto pct = [](double share) { return std::round(share * 100.0); };
	if (args.climate_mode == climate::ClimateMode::PerPosition)
		return {0.0, "Align to streets: not with the per-position climate, not turned",
				"Not turned: per-position climate"};
	if (!alignment)
		return {0.0,
				"Align to streets: too few buildings or streets to measure, not turned",
				"Not turned: too few buildings"};
	const auto &a = *alignment;
	if (std::abs(a.turn) < MIN_TURN_DEG)
		return {0.0,
				"Align to streets: the buildings' main direction already follows the block grid, not turned",
				"Not turned: already on the grid"};
	if (a.rotation == 0.0) {
		std::ostringstream message;
		message << "Align to streets: turning " << std::fixed << std::setprecision(1)
				<< a.turn << "° would put only " << static_cast<int>(pct(a.after))
				<< "% of walls on the block grid instead of "
				<< static_cast<int>(pct(a.before)) << "%, not turned";
		return {0.0, message.str(), "Not turned: no clear direction"};
	}
	const char *what = a.source == Source::Buildings ? "walls" : "walls and streets";
	std::ostringstream message;
	message << "Align to streets: turned " << std::fixed << std::setprecision(1)
			<< a.rotation << "°, " << static_cast<int>(pct(a.after)) << "% of " << what
			<< " on the block grid (was " << static_cast<int>(pct(a.before)) << "%)";
	std::ostringstream short_message;
	short_message << "Aligned to streets: " << std::fixed << std::setprecision(1)
				  << a.rotation << "°";
	return {a.rotation, message.str(), short_message.str()};
}

std::string measure_key(const Args &args, const geographic::LLBBox &bbox)
{
	std::ostringstream out;
	out << std::setprecision(17) << bbox.min().lat() << ',' << bbox.min().lng() << ','
		<< bbox.max().lat() << ',' << bbox.max().lng() << ':'
		<< static_cast<int>(args.projection) << ':' << args.scale << ':'
		<< static_cast<int>(args.mode) << ':' << args.buildings << ':'
		<< args.osm_tiles_url << ':' << static_cast<int>(args.climate_mode);
	return out.str();
}

std::vector<ProcessedElement> raw_elements(const Args &args,
		const coordinate_system::CoordTransformer &transformer,
		const osm_parser::RawOsmDocument &data)
{
	std::unordered_map<std::uint64_t, std::pair<int, int>> nodes;
	std::unordered_map<std::uint64_t, const osm_parser::RawWay *> ways;
	nodes.reserve(data.nodes.size());
	ways.reserve(data.ways.size());
	for (const auto &node : data.nodes) {
		if (!node.lat || !node.lon || !std::isfinite(*node.lat) ||
				!std::isfinite(*node.lon) || *node.lat < -90.0 || *node.lat > 90.0 ||
				*node.lon < -180.0 || *node.lon > 180.0)
			continue;
		const auto point =
				transformer.transform_point(geographic::LLPoint(*node.lat, *node.lon));
		nodes.emplace(node.id, std::pair{point.x, point.z});
	}
	for (const auto &way : data.ways)
		ways.emplace(way.id, &way);

	const auto make_way = [&](std::uint64_t id, const std::vector<std::uint64_t> &refs,
								  const tags_t &tags) {
		ProcessedWay way;
		way.id = id;
		way.tags = tags;
		way.nodes.reserve(refs.size());
		for (const auto ref : refs) {
			const auto it = nodes.find(ref);
			if (it != nodes.end())
				way.nodes.push_back({ref, {}, it->second.first, it->second.second});
		}
		return way;
	};

	std::vector<ProcessedElement> elements;
	elements.reserve(data.ways.size() + data.relations.size());
	for (const auto &way : data.ways) {
		if (!is_building(way.tags) && !is_road(way.tags))
			continue;
		elements.emplace_back(make_way(way.id, way.node_refs, way.tags));
	}
	for (const auto &relation : data.relations) {
		if (!is_building(relation.tags))
			continue;
		ProcessedRelation processed{};
		processed.id = relation.id;
		processed.tags = relation.tags;
		for (const auto &member : relation.members) {
			if (member.type != "way" || member.role != "outer")
				continue;
			const auto way = ways.find(member.ref);
			if (way != ways.end())
				processed.members.emplace_back(
						make_way(member.ref, way->second->node_refs, {}),
						ProcessedMemberRole::Outer);
		}
		elements.emplace_back(std::move(processed));
	}
	mode_filter::retain_for_mode(elements, args.mode, args.buildings);
	return elements;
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
	if (!args.align_to_streets || args.turn_measured)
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

bool measures_before_fetch(const Args &args)
{
	return args.align_to_streets && !args.shapes && !args.one_world_enabled() &&
		   !args.file && !args.skip_osm() && !args.no_tile_archive &&
		   !args.osm_tiles_url.empty();
}

geographic::LLBBox vote_window(const geographic::LLBBox &bbox)
{
	const auto &lo = bbox.min();
	const auto &hi = bbox.max();
	const double lat = (lo.lat() + hi.lat()) * 0.5;
	const double lng = (lo.lng() + hi.lng()) * 0.5;
	const double half_lat =
			std::min(VOTE_SPAN_M * 0.5 / 111'195.0, (hi.lat() - lo.lat()) * 0.5);
	const double metres_per_lng =
			111'195.0 * std::max(1e-6, std::cos(lat * (std::numbers::pi / 180.0)));
	const double half_lng =
			std::min(VOTE_SPAN_M * 0.5 / metres_per_lng, (hi.lng() - lo.lng()) * 0.5);
	return geographic::LLBBox(
			lat - half_lat, lng - half_lng, lat + half_lat, lng + half_lng);
}

std::optional<Decision> measure_selection(
		const Args &args, const geographic::LLBBox &bbox, std::string *error)
{
	const auto key = measure_key(args, bbox);
	{
		std::lock_guard lock(measured_mutex);
		if (last_measured && last_measured->first == key) {
			if (!last_measured->second && error)
				*error = FEW;
			return last_measured->second;
		}
	}
	if (args.offline) {
		if (error)
			*error = "offline mode does not permit an alignment archive fetch";
		return std::nullopt;
	}
	const auto window = vote_window(bbox);
	std::string fetch_error;
	const auto data = osm_tiles::fetch_data_from_tiles_quietly(
			window, args.osm_tiles_url, args.scale, &fetch_error);
	if (!data) {
		if (error)
			*error = fetch_error.empty() ? "tile archive is unavailable" : fetch_error;
		return std::nullopt;
	}
	std::optional<Decision> decision;
	try {
		const auto [transformer, rect] =
				projection::ProjectionSpec::from_args(args).transformer(window);
		const auto area = cartesian::XZBBox::rect_from_min_max(
				rect.min().x, rect.min().z, rect.max().x, rect.max().z);
		const auto elements = raw_elements(args, transformer, *data);
		if (const auto alignment = street_alignment(elements, area))
			decision = decide(args, alignment);
	} catch (const std::exception &e) {
		if (error)
			*error = e.what();
		return std::nullopt;
	}
	{
		std::lock_guard lock(measured_mutex);
		last_measured = Measured{key, decision};
	}
	if (!decision && error)
		*error = FEW;
	else if (error)
		error->clear();
	return decision;
}

void settle_selection(Args &args, const geographic::LLBBox &bbox)
{
	if (!measures_before_fetch(args))
		return;
	std::string error;
	const auto decision = measure_selection(args, bbox, &error);
	if (!decision) {
		std::cout << "Align to streets: not measured ahead of the download (" << error
				  << "); the downloaded map decides\n";
		return;
	}
	args.turn_measured = true;
	args.rotation = decision->rotation;
	std::cout << decision->full << '\n';
	progress::emit_gui_progress_update(progress::MESSAGE_ONLY, decision->short_message);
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
