#pragma once
#include <string>
#include <vector>
#include <cstdint>
#include "tree_library.h"
#include "tree_pack.h"
#include "size_weights.h"
#include "schematic.h"
#include "../ecoregion.h"
#include <filesystem>
#include <memory>
#include <optional>
#include <functional>
namespace arnis::trees
{
struct Species
{
	std::string name;
	std::vector<std::string> w1, w2, w3;
};
struct Community
{
	std::string name;
	Habitat habitat;
	std::vector<Species> species;
	unsigned density = 20;
};
bool is_palm(const std::string &name);
bool subtropical_latitude(double latitude);
Habitat habitat_for_land_cover(std::uint8_t land_cover);
const std::vector<std::string> &width_candidates(const Species &, unsigned width);
const Species *choose_species(
		const Community &, unsigned width, std::uint64_t seed, bool subtropical);
std::string choose_schematic(
		const Community &, unsigned width, std::uint64_t seed, bool subtropical);
std::vector<Community> load_communities(const std::filesystem::path &manifest);
class RegionLibrary
{
	std::vector<Community> communities_;

public:
	static RegionLibrary load(const std::filesystem::path &manifest);
	static RegionLibrary combine(
			const std::filesystem::path &first, const std::filesystem::path &second);
	std::string choose(
			Habitat habitat, unsigned width, std::uint64_t seed, bool subtropical) const;
	bool accepts(std::uint64_t seed) const;
	bool place(world_editor::WorldEditor &, const TreePackSource &, Habitat, unsigned,
			std::uint64_t, bool, int, int, int, unsigned rotation = 0) const;
};

// Full region-pack selector matching the Rust `trees/region.rs` path.  The
// older RegionLibrary remains as a lightweight name-only compatibility API.
struct SlotRequest
{
	std::optional<int> want_height;
	bool density_decided = false;
	// Rust's selector receives these context hints from the mapped-tree and
	// ground passes.  Keep them in the C++ request even when a caller has no
	// ecoregion grid available.
	std::optional<ecoregion::Ecoregion> eco;
	bool tagged = false;
	bool wet_ground = false;
	bool beach = false;
	std::optional<std::string> genus;
	std::optional<bool> conifer;
	// Optional orientation-aware footprint predicate. It lets a tree give way
	// to a species/model that clears roads or roofs without changing the normal
	// deterministic pick when the first choice already fits.
	std::function<bool(std::size_t, unsigned)> fits;
};
struct MappedRequest
{
	Habitat habitat = Habitat::Lowland;
	std::optional<std::string> genus;
	std::optional<bool> conifer;
	std::optional<int> want_height;
	std::optional<ecoregion::Ecoregion> eco;
	bool beach = false;
	std::function<bool(std::size_t, unsigned)> fits;
};
struct SlotSelection
{
	int x = 0, z = 0;
	std::size_t schematic_index = 0;
	unsigned rotation = 0;
};
/// Ordered schematic candidates for a mapped tree. Rust first tries the selected
/// model at its mapped coordinate, then the same species/genus/type near it, and
/// only then the selected habitat community.
struct MappedSelection
{
	SlotSelection selected;
	int wanted_height = 0;
	std::vector<std::size_t> own_models;
	std::vector<std::size_t> community_models;
};
class RegionSelector
{
	struct Data;
	std::shared_ptr<Data> data_;
	explicit RegionSelector(std::shared_ptr<Data> data) : data_(std::move(data)) {}
	std::optional<SlotSelection> pick_slot_impl(int x, int z, Habitat, int elevation_y,
			SlotRequest request, bool mapped_selection,
			MappedSelection *mapped_candidates = nullptr) const;

public:
	RegionSelector() = default;
	static std::optional<RegionSelector> load(const TreePackSource &, double scale,
			int ground_level, const SizeFilter &sizes = SizeFilter{},
			bool exclude_palms = false, double blocks_per_meter = 0.0,
			// Mixes are attached only for tree-pack ecoregions in the current area.
			const std::vector<std::uint16_t> &ecoregion_ids = {},
			const std::optional<SizeWeights> &size_weights = std::nullopt);
	static std::optional<RegionSelector> load_for_location(double latitude,
			double longitude, const std::filesystem::path &root, double scale,
			int ground_level, const SizeFilter &sizes = SizeFilter{},
			double blocks_per_meter = 0.0,
			const std::optional<std::string> &preferred_realm = std::nullopt,
			const std::vector<std::uint16_t> &ecoregion_ids = {},
			bool exclude_palms = false,
			const std::optional<SizeWeights> &size_weights = std::nullopt,
			std::shared_ptr<const PackDir> pack_dir = {});
	bool empty() const;
	std::size_t entry_count() const;
	int base_spacing() const;
	int slot_spacing(bool density_decided) const;
	double crown_columns(int height) const;
	void report() const;
	std::optional<SlotSelection> pick_slot(
			int x, int z, Habitat, int elevation_y, SlotRequest request = {}) const;
	std::optional<SlotSelection> pick_mapped(
			int x, int z, Habitat, int elevation_y, const MappedRequest &) const;
	std::optional<MappedSelection> pick_mapped_candidates(
			int x, int z, Habitat, int elevation_y, const MappedRequest &) const;
	const Schematic *schematic(std::size_t index) const;
};
}
