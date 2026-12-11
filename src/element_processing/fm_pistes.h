#pragma once

#include "../floodfill_cache.h"
#include "../decals/region.h"
#include "../decals/registry.h"

#include <array>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

namespace arnis::element_processing::pistes
{

enum class Kind : std::uint8_t
{
	Downhill,
	Nordic,
	Sled,
	Connection,
	Playground
};
enum class Difficulty : std::uint8_t
{
	Novice,
	Easy,
	Intermediate,
	Advanced,
	Expert,
	Freeride,
	Unknown
};
enum class Grooming : std::uint8_t
{
	Groomed,
	Classic,
	Skating,
	ClassicSkating,
	Scooter,
	Mogul,
	Backcountry
};
enum class Ground : std::uint8_t
{
	Groomed,
	Groove,
	Rough
};

struct Spec
{
	Kind kind{Kind::Downhill};
	Difficulty difficulty{Difficulty::Unknown};
	Grooming grooming{Grooming::Groomed};
	std::optional<double> width_m;
	std::optional<std::string> name;
	std::optional<std::string> number;
	bool indoor{false};
	bool off_ground{false};
	bool car_road{false};
	bool on_road{false};
	double width() const;
	bool rough() const;
	bool keeps_trees() const;
	double aisle_margin() const;
	decals::PisteColour colour(decals::SignRegion region) const;
	decals::PisteMark mark(decals::SignRegion region) const;
	std::optional<decals::DecalKey> board_key(decals::SignRegion region) const;
	std::optional<decals::DecalKey> marker_key(decals::SignRegion region) const;
	std::optional<std::pair<decals::PisteColour, decals::PisteColour>> pole(
			decals::SignRegion region, bool right) const;
	double pole_spacing() const;
};

std::optional<Spec> spec(const tags_t &tags);
using KeptLine = std::pair<std::vector<ProcessedNode>,
		std::optional<std::pair<std::string, std::string>>>;
std::optional<KeptLine> recut_line(
		const tags_t &tags, const std::vector<ProcessedNode> &nodes, const XZBBox &clip);
std::optional<std::pair<std::string, std::string>> clipped_along_tag(const tags_t &tags,
		const std::vector<ProcessedNode> &whole, const std::vector<ProcessedNode> &kept);
std::vector<decals::DecalKey> decal_keys(
		const ProcessedElement &element, decals::SignRegion region, bool winter);
void lay_snow(WorldEditor &editor, int x, int ground_y, int z, std::optional<double> rise,
		Ground kind);

// Sparse 64x64 tiles keep memory proportional to piste coverage, not the
// rectangle between remote ski areas.
class PisteIndex
{
	struct Marker
	{
		Block plate;
		std::int8_t facing{0};
		std::optional<decals::DecalKey> key;
	};
	struct Pole
	{
		int x{0}, z{0};
		Block lower, upper;
		std::optional<Marker> marker;
	};
	struct Board
	{
		int x{0}, z{0};
		std::int8_t facing{0};
		Block colour;
		std::optional<decals::DecalKey> key;
	};
	struct Cells
	{
		std::unordered_map<std::uint64_t, std::array<std::uint64_t, 64>> tiles;
		void set(int x, int z);
		void clear(int x, int z);
		bool contains(int x, int z) const;
		bool empty() const { return tiles.empty(); }
	};
	std::shared_ptr<Cells> surface_, groove_, rough_, aisle_;
	std::vector<std::pair<int, int>> indoor_;
	std::vector<Pole> poles_;
	std::vector<Board> boards_;

public:
	static std::shared_ptr<const PisteIndex> build(
			const std::vector<ProcessedElement> &elements, const XZBBox &bounds,
			double scale, decals::SignRegion region, bool winter,
			const CoordinateBitmap &carriageway, const CoordinateBitmap &footprints,
			const CoordinateBitmap &water, const std::function<int(int, int)> &height);
	bool empty() const;
	bool in_aisle(int x, int z) const;
	std::optional<Ground> ground(int x, int z) const;
	void place(WorldEditor &editor) const;
};

} // namespace arnis::element_processing::pistes
