#pragma once

#include "../../../arnis_adapter.h"
#include "../decals/region.h"

#include <cstdint>
#include <functional>
#include <map>
#include <optional>
#include <span>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>
#include <tuple>

namespace arnis::road_markings
{
int oneway_sign(const std::string &highway, const tags_t &tags);
bool is_roundabout(const tags_t &tags);

struct TransverseMark
{
	enum class Kind
	{
		Stop,
		GiveWay,
		Zebra,
		CrossingLines
	};
	std::uint32_t t{0};
	Kind kind{Kind::Stop};
	bool broken{false};
	std::int8_t side{0};

	bool covers(std::uint32_t path_index) const
	{
		// Rust stores every transverse row as its own mark; width is not inferred
		// from the kind. Zebra bars and paired edge lines therefore cover only
		// the path indices explicitly emitted by RoadMarkingIndex::build.
		return path_index == t;
	}
};

struct WayMarks
{
	std::vector<std::pair<std::uint32_t, std::uint32_t>> gaps;
	std::vector<TransverseMark> marks;
	std::int64_t phase{0};
	std::int8_t phase_step{0};

	bool in_gap(std::uint32_t t) const;
	std::int64_t dash_phase(std::uint32_t t) const;
};

/// A painted stop line: its centreline cell, direction along the road, and
/// which side of a two-way carriageway the line belongs to.
struct StopLine
{
	int x{}, z{};
	float dir_x{}, dir_z{};
	std::int8_t side{};
};

struct CrossingPaint
{
	enum class Kind
	{
		Zebra,
		Lines
	};
	Kind kind{Kind::Zebra};
	bool broken{false};
};

struct IslandRow
{
	std::uint32_t t{0};
	int half{0};
};

struct CarriagewayClip
{
	std::vector<std::pair<int, int>> centreline;
	int half_width{0};
	bool square{false};
	int kerb{0};
	std::pair<int, int> sides{0, 0};
	std::optional<std::pair<float, float>> along;
	const ProcessedWay *way{nullptr};
	double scale{1.0};
	std::span<const Block> surface;

	std::span<const Block> palette() const { return surface; }
	std::optional<int> kept_core(const std::function<bool(int, int)> &on_path) const;
	bool in_core(int core, int x, int z) const;
	std::optional<std::pair<int, int>> nearest_centre(int x, int z) const;
	bool verges() const;
	bool contains(int x, int z) const;
};

class RoadMarkingIndex
{
public:
	bool drives_on_left{false};
	bool yellow_centre{false};
	bool signal_crossing_lines{false};

	static RoadMarkingIndex build(const std::vector<ProcessedElement> &elements,
			double scale, decals::SignRegion region);
	static RoadMarkingIndex build_with(const std::vector<ProcessedElement> &elements,
			double scale, decals::SignRegion region, bool drives_on_left, bool crossings,
			bool vote);
	const WayMarks *way(std::uint64_t id) const;
	const std::vector<StopLine> *stop_lines(std::uint64_t id) const;
	const std::vector<IslandRow> *islands(std::uint64_t id) const;
	std::optional<CrossingPaint> crossing_way_paint(const ProcessedWay &way) const;
	const std::vector<CarriagewayClip> *crossing_clips(std::uint64_t id) const;
	const CarriagewayClip *carriageway_at(std::uint64_t id, int x, int z) const;
	std::optional<Block> raceway_at(int deck, int x, int z) const;

private:
	std::unordered_map<std::uint64_t, WayMarks> ways_;
	std::unordered_map<std::uint64_t, std::vector<StopLine>> stop_lines_;
	std::unordered_map<std::uint64_t, std::vector<IslandRow>> islands_;
	std::unordered_map<std::uint64_t, std::vector<CarriagewayClip>> crossings_;
	std::unordered_set<std::uint64_t> crossing_road_nodes_;
	std::map<std::tuple<int, int, int>, Block> raceway_paint_;
};
} // namespace arnis::road_markings
