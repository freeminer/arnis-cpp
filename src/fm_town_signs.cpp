#include "fm_town_signs.h"

#include "block_definitions.h"
#include "decals/font.h"
#include "element_processing/highways.h"
#include "element_processing/signage.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <deque>
#include <limits>
#include <map>
#include <numbers>
#include <set>
#include <tuple>
#include <unordered_set>

namespace arnis::fm_town_signs
{
namespace
{
using Point = std::pair<double, double>;
struct Place
{
	Point p;
	std::string name;
	double reach = 0.0;
	double radius = 0.0;
	std::optional<std::uint64_t> population;
};
struct Sample
{
	Point p;
	std::size_t road = 0;
	std::optional<bool> built;
	bool forward = true;
	bool backward = true;
	bool signable = true;
	Point direction{1.0, 0.0};
};
struct Road
{
	const ProcessedWay *way = nullptr;
	std::string highway;
	bool forward = true;
	bool backward = true;
};

std::string tag(const tags_t &tags, std::string_view key)
{
	return tags.get(std::string(key));
}

std::optional<std::string> name_for(const tags_t &tags)
{
	for (const auto key : {"name", "name:en", "int_name", "name:latn"}) {
		auto text = tag(tags, key);
		if (text.find_first_not_of(" \t\r\n") != std::string::npos &&
				decals::font::road_supports(text))
			return text;
	}
	return std::nullopt;
}

std::optional<std::uint64_t> population_for(const tags_t &tags)
{
	auto text = tag(tags, "population");
	text.erase(std::remove_if(text.begin(), text.end(),
					   [](unsigned char c) {
						   return c == ',' || c == '.' || std::isspace(c);
					   }),
			text.end());
	if (text.empty())
		return std::nullopt;
	try {
		std::size_t used = 0;
		const auto n = std::stoull(text, &used);
		return used == text.size() ? std::optional<std::uint64_t>(n) : std::nullopt;
	} catch (...) {
		return std::nullopt;
	}
}

std::optional<Place> as_place(const ProcessedNode &node, double scale)
{
	const auto kind = tag(node.tags, "place");
	const auto name = name_for(node.tags);
	if (!name)
		return std::nullopt;
	double reach_m, radius_m;
	const auto population = population_for(node.tags);
	if (kind == "city") {
		reach_m = population && *population >= 1'000'000 ? 25'000.0 : 12'000.0;
		radius_m = population && *population >= 1'000'000 ? 15'000.0 : 4'000.0;
	} else if (kind == "town") {
		reach_m = 5'000.0;
		radius_m = 1'500.0;
	} else if (kind == "village") {
		reach_m = 2'500.0;
		radius_m = 400.0;
	} else {
		return std::nullopt;
	}
	if (population)
		radius_m = std::clamp(std::sqrt(static_cast<double>(*population) /
										(2'500.0 * std::numbers::pi)) *
									  1'000.0,
				250.0, 25'000.0);
	return Place{{static_cast<double>(node.x), static_cast<double>(node.z)}, *name,
			reach_m * scale, radius_m * scale, population};
}

bool signable(const ProcessedWay &way)
{
	const auto highway = tag(way.tags, "highway");
	if (highway != "trunk" && highway != "primary" && highway != "secondary" &&
			highway != "tertiary" && highway != "unclassified")
		return false;
	return tag(way.tags, "motorroad") != "yes" && tag(way.tags, "area") != "yes" &&
		   way.nodes.size() >= 2;
}

bool way_carries_signs(const ProcessedWay &way)
{
	const auto tunnel = tag(way.tags, "tunnel");
	const auto covered = tag(way.tags, "covered");
	const auto layer = tag(way.tags, "layer");
	int parsed_layer = 0;
	if (!layer.empty()) {
		try {
			parsed_layer = std::stoi(layer);
		} catch (...) {
		}
	}
	return (tunnel.empty() || tunnel == "no") && (covered.empty() || covered == "no") &&
		   tag(way.tags, "location") != "underground" && parsed_layer >= 0;
}

bool town_limit_value(std::string_view value)
{
	return value.find("city_limit") != std::string_view::npos ||
		   value.find("DE:310") != std::string_view::npos ||
		   value.find("DE:311") != std::string_view::npos;
}

bool town_limit(const tags_t &tags)
{
	return town_limit_value(tag(tags, "traffic_sign")) ||
		   town_limit_value(tag(tags, "traffic_sign:forward")) ||
		   town_limit_value(tag(tags, "traffic_sign:backward"));
}

std::optional<bool> mapped_entry(const tags_t &tags)
{
	const auto forward_value = tag(tags, "traffic_sign:forward");
	const auto backward_value = tag(tags, "traffic_sign:backward");
	const bool forward_sign = town_limit_value(forward_value);
	const bool backward_sign = town_limit_value(backward_value);
	std::optional<bool> along;
	if (forward_sign != backward_sign)
		along = forward_sign;
	else if (tag(tags, "traffic_sign:direction") == "forward" ||
			 tag(tags, "direction") == "forward")
		along = true;
	else if (tag(tags, "traffic_sign:direction") == "backward" ||
			 tag(tags, "direction") == "backward")
		along = false;
	if (!along)
		return std::nullopt;
	bool only_end = true;
	bool has_limit = false;
	for (const auto key :
			{"traffic_sign", "traffic_sign:forward", "traffic_sign:backward"}) {
		const auto value = tag(tags, key);
		if (!town_limit_value(value))
			continue;
		has_limit = true;
		only_end = only_end && value.find("DE:311") != std::string::npos &&
				   value.find("DE:310") == std::string::npos &&
				   value.find("city_limit") == std::string::npos;
	}
	only_end = has_limit && only_end;
	const auto end = tag(tags, "city_limit") == "end" || only_end;
	return end ? !*along : *along;
}

double distance(Point a, Point b)
{
	return std::hypot(a.first - b.first, a.second - b.second);
}

std::optional<Place> nearest_place(
		const std::vector<Place> &places, Point from, Point ahead, double scale)
{
	std::vector<std::pair<double, const Place *>> found;
	for (const auto &place : places) {
		const auto d0 = distance(from, place.p), d1 = distance(ahead, place.p);
		if (d0 <= place.reach && (d1 < d0 - 30.0 * scale || d1 < 400.0 * scale))
			found.emplace_back(d0 / place.reach, &place);
	}
	if (found.empty())
		return std::nullopt;
	std::sort(found.begin(), found.end(),
			[](const auto &a, const auto &b) { return a.first < b.first; });
	return *found.front().second;
}

std::string thousands(std::uint64_t n)
{
	const auto digits = std::to_string(n);
	std::string out;
	for (std::size_t i = 0; i < digits.size(); ++i) {
		if (i && (digits.size() - i) % 3 == 0)
			out.push_back(',');
		out.push_back(digits[i]);
	}
	return out;
}

std::pair<decals::GuideTint, decals::GuideTint> colours(std::string_view country)
{
	if (country == "DE")
		return {decals::GuideTint::Yellow, decals::GuideTint::Black};
	if (country == "AT")
		return {decals::GuideTint::White, decals::GuideTint::Blue};
	if (country == "CH" || country == "LI" || country == "NL")
		return {decals::GuideTint::Blue, decals::GuideTint::White};
	if (country == "FR" || country == "MC")
		return {decals::GuideTint::White, decals::GuideTint::Red};
	if (country == "US" || country == "CA" || country == "PR")
		return {decals::GuideTint::Green, decals::GuideTint::White};
	return {decals::GuideTint::White, decals::GuideTint::Black};
}

bool ended_name(std::string_view country)
{
	static constexpr std::string_view european[]{"DE", "AT", "FR", "NL", "BE", "LU", "ES",
			"PT", "GB", "IE", "PL", "SE", "NO", "HU", "EE", "LV", "BY", "IS", "AD", "MC",
			"IT", "CH", "LI", "SM", "CZ", "SK", "SI", "HR", "RS", "BA", "ME", "MK", "AL",
			"XK", "GR", "BG", "RO", "MD", "TR", "RU", "UA", "LT", "DK", "FI", "CY"};
	return std::find(std::begin(european), std::end(european), country) !=
		   std::end(european);
}

bool left_hand(std::string_view country, decals::SignRegion region)
{
	if (!country.empty()) {
		static constexpr std::string_view countries[]{"GB", "IE", "JP", "AU", "NZ", "IN",
				"PK", "BD", "LK", "NP", "TH", "MY", "SG", "ID", "ZA", "KE", "TZ", "UG",
				"ZM", "ZW", "MZ", "BW", "NA", "MW", "CY", "MT", "HK", "MO", "BN", "JM",
				"TT", "BS", "GY", "SR", "FJ", "PG", "TL", "SZ", "LS", "BT", "FK", "SB",
				"MU", "BB", "MV", "SC", "WS", "TO", "KI", "LC", "VC", "GD", "AG", "DM",
				"KN"};
		return std::find(std::begin(countries), std::end(countries), country) !=
			   std::end(countries);
	}
	return decals::drives_on_left(region);
}

std::optional<std::pair<decals::DecalKey, std::optional<decals::DecalKey>>> panels(
		const Place &place, std::string_view country)
{
	auto make = [&](bool ended) -> std::optional<decals::DecalKey> {
		std::vector<decals::GuideLine> lines{{place.name, std::nullopt}};
		if ((country == "US" || country == "CA" || country == "PR") && place.population)
			lines.push_back({"POP " + thousands(*place.population), std::nullopt});
		auto panel = decals::GuidePanel::make(decals::GuideLayout::Europe,
				colours(country).first,
				decals::GuideKind::place(colours(country).second, ended),
				decals::GuideSide::Right, std::nullopt, {}, std::move(lines));
		return panel ? std::optional<decals::DecalKey>(decals::GuideKey{*panel})
					 : std::nullopt;
	};
	auto front = make(false);
	if (!front)
		return std::nullopt;
	auto back = ended_name(country) ? make(true) : std::nullopt;
	return std::pair{*front, back};
}

bool free_cell(const world_editor::WorldEditor &editor, int x, int y, int z)
{
	return editor.cell_open_at(x, y, z) && !editor.cell_has_frame(x, y, z);
}
} // namespace

bool is_town_limit(const tags_t &tags)
{
	return town_limit(tags);
}

std::vector<decals::DecalKey> Plan::keys() const
{
	std::set<decals::DecalKey> unique;
	for (const auto &[way, entries] : sites) {
		(void)way;
		for (const auto &site : entries) {
			unique.insert(site.front);
			if (site.back)
				unique.insert(*site.back);
		}
	}
	return {unique.begin(), unique.end()};
}

void Plan::trim(std::uint32_t max_tiles)
{
	const auto tile_cost = [](const decals::DecalKey &key) {
		const auto [cols, rows] = key.dims();
		return cols * rows;
	};
	auto unique = keys();
	std::uint64_t total = 0;
	for (const auto &key : unique)
		total += tile_cost(key);
	if (total <= max_tiles)
		return;
	for (auto &[way, entries] : sites) {
		(void)way;
		for (auto &site : entries)
			site.back.reset();
	}
	std::set<decals::DecalKey> fronts;
	for (const auto &[way, entries] : sites) {
		(void)way;
		for (const auto &site : entries)
			fronts.insert(site.front);
	}
	std::uint64_t left = 0;
	for (const auto &key : fronts)
		left += tile_cost(key);
	std::set<decals::DecalKey> dropped;
	while (left > max_tiles && !fronts.empty()) {
		auto it = std::prev(fronts.end());
		left -= tile_cost(*it);
		dropped.insert(*it);
		fronts.erase(it);
	}
	for (auto &[way, entries] : sites) {
		(void)way;
		std::erase_if(
				entries, [&](const Site &site) { return dropped.contains(site.front); });
	}
	std::erase_if(sites, [](const auto &entry) { return entry.second.empty(); });
}

Plan plan(const std::vector<ProcessedElement> &elements, decals::SignRegion region,
		std::string_view country, double scale, const XZBBox &bounds)
{
	Plan result;
	result.drives_on_left = left_hand(country, region);
	scale = std::max(scale, 0.05);
	const double step = std::max(16.0 * scale, 2.0);
	const double cell = std::max(32.0 * scale, 4.0);
	std::map<std::pair<int, int>, std::uint16_t> density;
	std::vector<Place> places;
	std::vector<Road> roads;
	std::vector<const ProcessedNode *> mapped;
	for (const auto &element : elements) {
		if (element.is_way()) {
			const auto &way = element.as_way();
			if (way.nodes.size() >= 3 && way.tags.contains("building")) {
				double x = 0.0, z = 0.0;
				for (const auto &node : way.nodes) {
					x += node.x;
					z += node.z;
				}
				x /= way.nodes.size();
				z /= way.nodes.size();
				auto &count = density[{static_cast<int>(std::floor(x / cell)),
						static_cast<int>(std::floor(z / cell))}];
				if (count != std::numeric_limits<std::uint16_t>::max())
					++count;
			}
			if (!signable(way))
				continue;
			const auto oneway = tag(way.tags, "oneway");
			const bool forward = oneway != "-1" && oneway != "reverse";
			const bool backward = oneway != "yes" && oneway != "true" && oneway != "1" &&
								  tag(way.tags, "junction") != "roundabout";
			roads.push_back({&way, tag(way.tags, "highway"), forward, backward});
		} else if (element.is_node()) {
			const auto &node = element.as_node();
			if (town_limit(node.tags))
				mapped.push_back(&node);
			else if (auto p = as_place(node, scale))
				places.push_back(std::move(*p));
		}
	}
	if (roads.empty())
		return result;
	const auto built_at = [&](double x, double z) -> std::optional<bool> {
		const double edge = 64.0 * scale;
		if (x < bounds.min_x() + edge || x > bounds.max_x() - edge ||
				z < bounds.min_z() + edge || z > bounds.max_z() - edge)
			return std::nullopt;
		const int cx = static_cast<int>(std::floor(x / cell));
		const int cz = static_cast<int>(std::floor(z / cell));
		unsigned around = 0;
		for (int dz = -1; dz <= 1; ++dz)
			for (int dx = -1; dx <= 1; ++dx)
				if (const auto it = density.find({cx + dx, cz + dz}); it != density.end())
					around += it->second;
		return around >= 4;
	};
	// Join through-roads at degree-two endpoints, or where their ref/name agrees.
	std::unordered_map<std::uint64_t, std::vector<std::size_t>> ends;
	for (std::size_t r = 0; r < roads.size(); ++r) {
		const auto &nodes = roads[r].way->nodes;
		ends[nodes.front().id].push_back(r);
		ends[nodes.back().id].push_back(r);
	}
	const auto same_road = [&](std::size_t a, std::size_t b) {
		const auto &atags = roads[a].way->tags;
		const auto &btags = roads[b].way->tags;
		const auto ref = tag(atags, "ref"), other_ref = tag(btags, "ref");
		const auto name = tag(atags, "name"), other_name = tag(btags, "name");
		return (!ref.empty() && ref == other_ref) ||
			   (!name.empty() && name == other_name);
	};
	std::vector<bool> used(roads.size(), false);
	std::vector<std::vector<std::pair<std::size_t, bool>>> runs;
	for (std::size_t start = 0; start < roads.size(); ++start) {
		if (used[start])
			continue;
		used[start] = true;
		std::vector<std::pair<std::size_t, bool>> run{{start, true}};
		for (const bool tail : {true, false}) {
			for (;;) {
				const auto &[r, fwd] = tail ? run.back() : run.front();
				const auto &nodes = roads[r].way->nodes;
				const bool at_end = fwd == tail;
				const auto node = at_end ? nodes.back().id : nodes.front().id;
				const auto &incident = ends[node];
				auto next = std::find_if(
						incident.begin(), incident.end(), [&](std::size_t other) {
							return other != r && !used[other] &&
								   (incident.size() == 2 || same_road(r, other));
						});
				if (next == incident.end())
					break;
				const auto other = *next;
				used[other] = true;
				const bool starts_here = roads[other].way->nodes.front().id == node;
				if (tail)
					run.emplace_back(other, starts_here);
				else
					run.insert(run.begin(), {other, !starts_here});
			}
		}
		runs.push_back(std::move(run));
	}
	std::vector<std::vector<Sample>> sampled;
	sampled.reserve(runs.size());
	for (const auto &run : runs) {
		std::vector<Sample> samples;
		double carry = 0.0;
		for (const auto &[r, fwd] : run) {
			const auto &road = roads[r];
			const bool along = fwd ? road.forward : road.backward;
			const bool against = fwd ? road.backward : road.forward;
			// Rust avoids town-limit boards on bridge decks even when their other
			// tags describe an otherwise signable road.
			const auto bridge = tag(road.way->tags, "bridge");
			const bool can_sign =
					way_carries_signs(*road.way) && (bridge.empty() || bridge == "no");
			const auto &nodes = road.way->nodes;
			for (std::size_t seg = 1; seg < nodes.size(); ++seg) {
				const auto &a = fwd ? nodes[seg - 1] : nodes[nodes.size() - seg];
				const auto &b = fwd ? nodes[seg] : nodes[nodes.size() - 1 - seg];
				const double dx = b.x - a.x, dz = b.z - a.z;
				const double length = std::hypot(dx, dz);
				if (length < 1e-6)
					continue;
				const Point dir{dx / length, dz / length};
				double t = carry;
				for (; t < length; t += step) {
					const Point p{a.x + dir.first * t, a.z + dir.second * t};
					samples.push_back({p, r, built_at(p.first, p.second), along, against,
							can_sign, dir});
				}
				carry = t - length;
			}
		}
		sampled.push_back(std::move(samples));
	}
	struct Found
	{
		Point p;
		Point dir;
		std::string name;
		std::size_t road;
	};
	std::vector<Found> found;
	std::unordered_map<std::uint64_t, std::pair<std::size_t, bool>> node_run;
	std::unordered_set<std::uint64_t> mapped_ids;
	for (const auto *node : mapped)
		mapped_ids.insert(node->id);
	for (std::size_t s = 0; s < runs.size(); ++s)
		for (const auto &[r, fwd] : runs[s])
			for (const auto &node : roads[r].way->nodes)
				if (mapped_ids.contains(node.id))
					node_run[node.id] = {s, fwd};
	constexpr double mapped_cell = 64.0;
	struct Ref
	{
		std::size_t run, index;
	};
	std::map<std::pair<int, int>, std::vector<Ref>> spatial;
	for (std::size_t s = 0; s < sampled.size(); ++s)
		for (std::size_t i = 0; i < sampled[s].size(); ++i) {
			const auto &p = sampled[s][i].p;
			spatial[{static_cast<int>(std::floor(p.first / mapped_cell)),
							static_cast<int>(std::floor(p.second / mapped_cell))}]
					.push_back({s, i});
		}
	const auto snap = std::max(25.0 * scale, 4.0);
	const auto look_ahead = static_cast<std::size_t>(std::ceil(300.0 * scale / step));
	for (const auto *node : mapped) {
		const Point np{static_cast<double>(node->x), static_cast<double>(node->z)};
		const auto cx = static_cast<int>(std::floor(np.first / mapped_cell));
		const auto cz = static_cast<int>(std::floor(np.second / mapped_cell));
		std::optional<std::tuple<double, std::size_t, std::size_t>> nearest;
		for (int dz = -1; dz <= 1; ++dz)
			for (int dx = -1; dx <= 1; ++dx) {
				auto it = spatial.find({cx + dx, cz + dz});
				if (it == spatial.end())
					continue;
				for (const auto &ref : it->second) {
					const auto d = distance(np, sampled[ref.run][ref.index].p);
					if (d > snap)
						continue;
					if (auto wr = node_run.find(node->id);
							wr != node_run.end() && wr->second.first != ref.run)
						continue;
					if (!nearest || d < std::get<0>(*nearest))
						nearest = {d, ref.run, ref.index};
				}
			}
		if (!nearest)
			continue;
		const auto [unused_distance, s, i] = *nearest;
		(void)unused_distance;
		const auto &samples = sampled[s];
		const auto ahead_sum = [&](bool forward) {
			unsigned sum = 0;
			for (std::size_t k = 1; k <= look_ahead; ++k) {
				const auto j = forward ? i + k : (i >= k ? i - k : samples.size());
				if (j < samples.size()) {
					const auto &p = samples[j].p;
					const auto cx2 = static_cast<int>(std::floor(p.first / cell));
					const auto cz2 = static_cast<int>(std::floor(p.second / cell));
					for (int dz = -1; dz <= 1; ++dz)
						for (int dx = -1; dx <= 1; ++dx)
							if (auto it = density.find({cx2 + dx, cz2 + dz});
									it != density.end())
								sum += it->second;
				}
			}
			return sum;
		};
		const auto named = name_for(node->tags);
		bool along;
		if (const auto direction = mapped_entry(node->tags);
				direction && node_run.contains(node->id)) {
			along = *direction == node_run.at(node->id).second;
		} else {
			const auto a = ahead_sum(true), b = ahead_sum(false);
			if (a != b)
				along = a > b;
			else if (named) {
				auto p = std::find_if(places.begin(), places.end(),
						[&](const Place &v) { return v.name == *named; });
				if (p == places.end())
					continue;
				const auto ahead = samples[std::min(i + 1, samples.size() - 1)].p;
				along = distance(ahead, p->p) < distance(samples[i].p, p->p);
			} else
				continue;
		}
		const auto &sample = samples[i];
		if (!(along ? sample.forward : sample.backward) || !sample.signable)
			continue;
		const auto dir = along ? sample.direction
							   : Point{-sample.direction.first, -sample.direction.second};
		std::string name;
		if (named)
			name = *named;
		else {
			const auto j = along ? std::min(i + look_ahead, samples.size() - 1)
								 : (i > look_ahead ? i - look_ahead : 0);
			auto candidates = nearest_place(places, sample.p, samples[j].p, scale);
			if (!candidates)
				continue;
			name = candidates->name;
		}
		found.push_back({sample.p, dir, std::move(name), sample.road});
	}
	const auto mapped_count = found.size();
	const auto open_n = static_cast<std::size_t>(std::ceil(400.0 * scale / step));
	const auto built_n = static_cast<std::size_t>(std::ceil(300.0 * scale / step));
	const auto gap_n = static_cast<std::size_t>(std::ceil(64.0 * scale / step));
	const auto long_gap_n = static_cast<std::size_t>(std::ceil(250.0 * scale / step));
	for (const auto &samples : sampled) {
		if (samples.size() < open_n + built_n)
			continue;
		for (const bool along : {true, false}) {
			const auto at = [&](std::size_t k) -> const Sample & {
				return along ? samples[k] : samples[samples.size() - 1 - k];
			};
			const auto reaches = [&](std::size_t start, const Place &place) {
				const double near = std::max(place.radius, 400.0 * scale);
				std::size_t gap = 0;
				for (std::size_t j = start; j < samples.size(); ++j) {
					const auto &q = at(j);
					if (distance(q.p, place.p) <= near)
						return true;
					if (!q.built.has_value())
						return distance(q.p, place.p) <= near * 2.0;
					if (*q.built)
						gap = 0;
					else if (++gap > long_gap_n)
						return false;
				}
				return distance(at(samples.size() - 1).p, place.p) <= near * 2.0;
			};
			std::vector<std::string> entered;
			std::size_t open = 0;
			for (std::size_t k = 0; k < samples.size();) {
				const auto &p = at(k);
				if (p.built && !*p.built) {
					++open;
					++k;
					continue;
				}
				if (!p.built) {
					open = 0;
					++k;
					continue;
				}
				const bool entrance = open >= open_n;
				open = 0;
				if (!entrance) {
					++k;
					continue;
				}
				std::size_t gap = 0;
				bool holds = k + built_n <= samples.size();
				for (std::size_t j = k; holds && j < k + built_n; ++j) {
					const auto &q = at(j);
					if (!q.built) {
						holds = false;
						break;
					}
					if (*q.built)
						gap = 0;
					else if (++gap > gap_n)
						holds = false;
				}
				const bool passable = along ? p.forward : p.backward;
				if (holds && passable && p.signable) {
					const auto ahead = at(k + built_n - 1).p;
					const Place *place = nullptr;
					double best = std::numeric_limits<double>::infinity();
					for (const auto &candidate : places) {
						const double d0 = distance(p.p, candidate.p);
						const double d1 = distance(ahead, candidate.p);
						if (d0 > candidate.reach ||
								!(d1 < d0 - 30.0 * scale || d1 < 400.0 * scale) ||
								d0 < candidate.radius * 0.5 ||
								std::find(entered.begin(), entered.end(),
										candidate.name) != entered.end() ||
								!reaches(k, candidate))
							continue;
						const double score = d0 / candidate.reach;
						if (score < best) {
							best = score;
							place = &candidate;
						}
					}
					if (place) {
						entered.push_back(place->name);
						found.push_back({p.p,
								{along ? p.direction.first : -p.direction.first,
										along ? p.direction.second : -p.direction.second},
								place->name, p.road});
					}
				}
				k += std::max<std::size_t>(built_n, 1);
			}
		}
	}
	std::vector<Found> kept;
	for (std::size_t n = 0; n < found.size(); ++n) {
		const auto &sign = found[n];
		const bool worked = n >= mapped_count;
		const bool duplicate =
				std::any_of(kept.begin(), kept.end(), [&](const Found &other) {
					const auto d = distance(sign.p, other.p);
					const bool same = sign.name == other.name &&
									  sign.dir.first * other.dir.first +
													  sign.dir.second * other.dir.second >
											  0.5;
					const auto other_index =
							static_cast<std::size_t>(&other - kept.data());
					const bool other_mapped = other_index < mapped_count;
					if (worked && other_mapped)
						return d < 300.0 * scale;
					if (worked)
						return d < 300.0 * scale && same;
					return d < 80.0 * scale && same;
				});
		if (!duplicate)
			kept.push_back(sign);
	}
	for (const auto &sign : kept) {
		const auto &road = roads[sign.road];
		const auto place = std::find_if(places.begin(), places.end(),
				[&](const Place &p) { return p.name == sign.name; });
		const Place display = place == places.end()
									  ? Place{sign.p, sign.name, 0.0, 0.0, std::nullopt}
									  : *place;
		const auto panel = panels(display, country);
		if (!panel)
			continue;
		result.sites[road.way->id].push_back({static_cast<int>(std::lround(sign.p.first)),
				static_cast<int>(std::lround(sign.p.second)), sign.dir,
				highways::highway_block_range(road.highway, road.way->tags, scale),
				panel->first, panel->second});
	}
	return result;
}

void place(world_editor::WorldEditor &editor, const ProcessedWay &way,
		const BuildingFootprintBitmap &footprints,
		const bridges::BridgeSurfaceMap &bridges)
{
	if (!editor.signage_context || !editor.signage_context->town ||
			!editor.decal_registry)
		return;
	const auto found = editor.signage_context->town->sites.find(way.id);
	if (found == editor.signage_context->town->sites.end())
		return;
	for (const auto &site : found->second) {
		if (!editor.owns(site.x, site.z) || !editor.signage_context->has(site.front))
			continue;
		const auto entry = editor.decal_registry->get(site.front);
		if (!entry)
			continue;
		const auto facing = world_editor::WorldEditor::facing_for_normal(
				static_cast<int>(std::lround(-site.direction.first * 1000)),
				static_cast<int>(std::lround(-site.direction.second * 1000)));
		const auto [rx, rz, down_y, floor_z] =
				world_editor::WorldEditor::panel_axes(facing);
		(void)down_y;
		(void)floor_z;
		const int normal_x = facing == 5 ? 1 : facing == 4 ? -1 : 0;
		const int normal_z = facing == 3 ? 1 : facing == 2 ? -1 : 0;
		const double kerb_x = site.direction.second *
							  (editor.signage_context->town->drives_on_left ? 1.0 : -1.0);
		const double kerb_z = -site.direction.first *
							  (editor.signage_context->town->drives_on_left ? 1.0 : -1.0);
		const int cols = static_cast<int>(entry->cols);
		const int rows = static_cast<int>(entry->rows);
		const int out = kerb_x * rx + kerb_z * rz >= 0.0 ? 1 : -1;
		for (int offset = site.half_width + 2; offset <= site.half_width + 6; ++offset) {
			const int x0 = site.x + static_cast<int>(std::lround(kerb_x * offset));
			const int z0 = site.z + static_cast<int>(std::lround(kerb_z * offset));
			std::vector<std::pair<int, int>> cells;
			for (int col = 0; col < cols; ++col)
				cells.emplace_back(x0 + rx * out * col, z0 + rz * out * col);
			bool ground_ok = true;
			std::vector<int> grounds;
			for (const auto &[x, z] : cells) {
				if (!editor.in_bounds(x, z) || editor.on_carriageway(x, z) ||
						editor.on_mapped_path(x, z) || editor.on_rail_bed(x, z) ||
						editor.on_sunk_street(x, z) || footprints.contains(x, z) ||
						bridges.contains(x, z) || editor.is_lc_water(x, z)) {
					ground_ok = false;
					break;
				}
				grounds.push_back(editor.get_ground_level(x, z));
			}
			if (!ground_ok || grounds.empty())
				continue;
			const auto [min_it, max_it] =
					std::minmax_element(grounds.begin(), grounds.end());
			if (*max_it - *min_it > 1)
				continue;
			const int bottom = *max_it + 1 + 2;
			const int top = bottom + rows - 1;
			bool roomy = true;
			for (std::size_t col = 0; col < cells.size() && roomy; ++col) {
				const auto [x, z] = cells[col];
				const bool post = col == 0 || col + 1 == cells.size();
				const int from = post ? grounds[col] + 1 : bottom;
				for (int y = from; y <= top; ++y)
					if (!free_cell(editor, x, y, z)) {
						roomy = false;
						break;
					}
				for (int y = bottom; y <= top && roomy; ++y)
					if (!free_cell(editor, x + normal_x, y, z + normal_z) ||
							!free_cell(editor, x - normal_x, y, z - normal_z))
						roomy = false;
			}
			if (!roomy)
				continue;
			const auto first = cells.front(), last = cells.back();
			const auto front_left = out == 1 ? first : last;
			const auto back_left = out == 1 ? last : first;
			if (!editor.decal_panel_fits(
						front_left.first, top, front_left.second, facing, site.front))
				continue;
			const auto back_facing = world_editor::WorldEditor::facing_for_normal(
					static_cast<int>(std::lround(site.direction.first * 1000)),
					static_cast<int>(std::lround(site.direction.second * 1000)));
			const bool place_back =
					site.back && editor.decal_panel_fits(back_left.first, top,
										 back_left.second, back_facing, *site.back);
			for (std::size_t col : {std::size_t{0}, cells.size() - 1}) {
				const auto [x, z] = cells[col];
				for (int y = grounds[col] + 1; y < bottom; ++y)
					editor.set_block_absolute(
							block_definitions::STONE_BRICK_WALL, x, y, z);
			}
			for (const auto &[x, z] : cells)
				for (int y = bottom; y <= top; ++y)
					editor.set_block_absolute(
							block_definitions::LIGHT_GRAY_CONCRETE, x, y, z);
			if (!editor.place_decal_panel(front_left.first, top, front_left.second,
						facing, site.front, false, true))
				continue;
			if (place_back)
				editor.place_decal_panel(back_left.first, top, back_left.second,
						back_facing, *site.back, false, true);
			editor.signage_context->note(
					"town signs", front_left.first, top, front_left.second);
			break;
		}
	}
}
} // namespace arnis::fm_town_signs

namespace arnis::signage
{
void generate_town_signage(world_editor::WorldEditor &editor, const ProcessedWay &way,
		const BuildingFootprintBitmap &footprints,
		const bridges::BridgeSurfaceMap &bridges)
{
	arnis::fm_town_signs::place(editor, way, footprints, bridges);
}
} // namespace arnis::signage
