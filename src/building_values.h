#pragma once

#include "osm_parser.h"

#include <filesystem>
#include <array>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <tuple>
#include <utility>
#include <vector>

namespace arnis
{
namespace geographic
{
class LLBBox;
}
namespace building_values
{
inline constexpr std::string_view ENTRY = "arnis:entry";

/// Shared cache for the entries manifest, per-area shards, drawings and reliefs.
/// Development feeds use their own root, matching the entries reader's source.
std::filesystem::path entries_cache_root();

struct EntryDrawing
{
	std::string id;
	std::string name;
	// Sanitized attribution text, joined as the entries list presents it.
	std::string credits;
	std::vector<std::pair<std::string, std::uint64_t>> replaces;
	double lat{};
	double lon{};
	double turn{};
	bool turns_freely{};
	std::array<std::int32_t, 3> size{};
	std::array<std::int32_t, 3> origin{};
	bool levelled{};
	std::vector<std::string> blocks;
	std::string url;
	std::string sha256;
	std::uint64_t bytes{};
};

struct EntryReliefVariant
{
	std::optional<std::size_t> columns;
	std::string url;
	std::string sha256;
	std::uint64_t bytes{};
};

struct EntryRelief
{
	std::string id;
	std::string name;
	std::string credits;
	std::vector<std::pair<std::string, std::uint64_t>> replaces;
	double lat{};
	double lon{};
	std::vector<std::pair<double, double>> front;
	std::optional<std::pair<double, double>> span;
	std::vector<EntryReliefVariant> variants;
};

struct EntryReliefPart
{
	int u0{}, y0{}, d_front{};
	std::array<std::size_t, 3> size{};
	std::vector<std::uint16_t> cells;
	std::uint16_t at(std::size_t u, std::size_t y, std::size_t d) const
	{
		return cells[(u * size[1] + y) * size[2] + d];
	}
};

// Validated, expanded entry-relief payload. Palette strings are kept until
// generation so the active backend can resolve each authored state.
struct EntryReliefData
{
	std::size_t columns{}, rows{}, margin{};
	int d_min{}, d_max{}, eave{}, top{};
	double front_m{};
	std::pair<double, double> span{};
	std::vector<double> along_m;
	std::vector<int> plane, jog;
	std::vector<std::string> palette;
	std::vector<std::uint16_t> cells;
	std::vector<EntryReliefPart> parts;
	std::string wall;
	std::optional<std::pair<std::string, int>> band;
	bool flat{};
	bool beyond_table{};
	std::size_t layers() const { return std::size_t(d_max - d_min + 1); }
	std::size_t strip() const { return columns + 2 * margin; }
	std::uint16_t at(std::size_t a, std::size_t y, int d) const
	{
		return cells[(a * rows + y) * layers() + std::size_t(d - d_min)];
	}
};

struct EntryReliefShown
{
	int c{};
	std::size_t u{};
	int t{};
};

struct EntryReliefClosure
{
	int x{}, z{}, row{};
	std::uint16_t cell{};
	unsigned extra_turns{};
	bool wall_fallback{};
};

struct EntryReliefPlan
{
	std::shared_ptr<const EntryReliefData> relief;
	bool along_x{};
	int dir{1}, out{1};
	unsigned turns{};
	std::vector<EntryReliefShown> shown;
	std::vector<EntryReliefClosure> closures;
	std::vector<std::tuple<int, int, std::size_t>> margins;
	std::vector<std::pair<int, int>> raised_parts;
	std::vector<std::pair<int, int>> plain_cells, protected_sides;
	std::size_t wall_columns{}, shown_columns{}, left_out_open{};
	std::size_t steps{}, steps_of_two{}, torn_rows{};
	bool exact{};
	// Union of the world columns written by the relief strip and raised parts.
	std::vector<std::pair<int, int>> columns() const;
};

struct EntryReliefPiece
{
	std::vector<int> columns;
	std::vector<double> along, offset;
	std::vector<int> base;
	std::vector<std::optional<int>> wall;
};

struct EntryReliefAsset
{
	EntryRelief entry;
	EntryReliefVariant variant;
	std::filesystem::path file;
	std::shared_ptr<const EntryReliefData> data;
	std::shared_ptr<const EntryReliefPlan> plan;
	int eave{};
	std::vector<std::pair<double, double>> front_world;
	std::vector<std::pair<int, int>> front_nodes;
};

/// Listed entry drawings present in raw OSM input. A missing rotation means the run's
/// turn has not yet been settled (for example by street alignment), so every turn is kept.
std::vector<EntryDrawing> entry_drawings_in(const osm_parser::RawOsmDocument &data,
		const std::filesystem::path &entries_seed, std::optional<double> rotation,
		const geographic::LLBBox *area = nullptr,
		const std::filesystem::path *pinned_dir = nullptr,
		bool pin_unknown_squares = true);
std::vector<EntryDrawing> entry_drawings_in(const std::vector<ProcessedElement> &elements,
		const std::filesystem::path &entries_seed, std::optional<double> rotation,
		const geographic::LLBBox *area = nullptr,
		const std::filesystem::path *pinned_dir = nullptr,
		bool pin_unknown_squares = true);
std::vector<EntryRelief> entry_reliefs_in(const std::vector<ProcessedElement> &elements,
		const std::filesystem::path &entries_seed,
		const geographic::LLBBox *area = nullptr,
		const std::filesystem::path *pinned_dir = nullptr,
		bool pin_unknown_squares = true);
// Relief front geometry helpers ported from entries/relief/lay.rs. Coordinates
// are world X/Z in blocks; span is in metres along the listed front.
double entry_relief_off_grid(std::pair<double, double> a, std::pair<double, double> b);
std::size_t entry_relief_wall_columns(const std::vector<std::pair<double, double>> &front,
		std::pair<double, double> span);
bool entry_relief_on_ring(const std::vector<std::pair<int, int>> &front,
		const std::vector<std::pair<int, int>> &ring);

/// Fetch an entry's checksummed schematic into the shared building-entry cache.
/// The returned file is usable only after both the manifest length and SHA-256 match.
std::optional<std::filesystem::path> fetch_entry_drawing(
		const EntryDrawing &drawing, std::string *error = nullptr);
std::optional<std::filesystem::path> fetch_entry_relief(
		const EntryReliefVariant &variant, std::string *error = nullptr);
std::optional<int> entry_relief_eave(const std::filesystem::path &file);
std::shared_ptr<const EntryReliefData> read_entry_relief(
		const std::filesystem::path &file);
std::optional<EntryReliefPlan> plan_entry_relief(
		std::shared_ptr<const EntryReliefData> relief,
		const std::vector<std::pair<double, double>> &front,
		const std::vector<std::pair<int, int>> &front_nodes,
		const std::vector<std::pair<int, int>> &ring, std::string *error = nullptr);

// Side-file building facts are applied in two stages: values that participate
// in source precedence before survey measurements, then measured-stage details.
class Run
{
	struct Record;
	std::vector<Record> records_;
	std::vector<std::optional<std::pair<std::string, std::uint64_t>>> targets_;
	std::vector<std::vector<std::string_view>> map_keys_;
	std::vector<bool> matched_in_map_;
	double scale_{1.0};

public:
	Run();
	~Run();
	Run(Run &&) noexcept;
	Run &operator=(Run &&) noexcept;
	Run(const Run &) = delete;
	Run &operator=(const Run &) = delete;
	static std::optional<Run> load(const std::filesystem::path &path);
	static std::optional<Run> load_for_elements(
			const std::optional<std::filesystem::path> &path,
			const std::filesystem::path &entries_path,
			const std::vector<ProcessedElement> &elements, bool include_entries = true,
			const geographic::LLBBox *area = nullptr,
			const std::filesystem::path *pinned_dir = nullptr,
			bool pin_unknown_squares = true);
	void apply_map(
			std::vector<ProcessedElement> &elements, WorldEditor &editor, double scale);
	void apply_measured(std::vector<ProcessedElement> &elements, WorldEditor &editor);
};
} // namespace building_values
} // namespace arnis
