#pragma once

#include "../building_values.h"
#include "building_facade.h"
#include "building_region.h"
#include "building_inset.h"
#include "buildings.h"
#include "../osm_parser.h"

#include <optional>
#include <string_view>
#include <vector>

namespace arnis::element_processing::fm_building_porches
{

enum class Kind
{
	Porch,
	Veranda,
	Engawa
};

enum class Roof
{
	Other,
	Gabled,
	Hipped,
	Pyramidal
};

struct Plan
{
	Kind kind{Kind::Porch};
	std::vector<bool> edges;
};

struct Inputs
{
	const ProcessedWay &element;
	buildings::BuildingCategory category;
	buildings::ArchEra era;
	building_style::MaterialRegion materials;
	const building_facade::FacadePlan &facade;
	std::string_view building_type;
	double storeys{};
	double footprint_m2{};
	bool attached{};
	std::optional<int> start_year;
	bool residential_land{};
	Roof roof{Roof::Other};
	bool own_roof{};
};

std::optional<Plan> pick(const Inputs &inputs);
bool door_on_porch(const ProcessedWay &outline, const Plan &porch,
		const ProcessedWay &stepped, const building_facade::FacadePlan &facade);
std::vector<std::pair<std::vector<std::pair<int, int>>, std::pair<int, int>>> rows(
		const std::vector<ProcessedNode> &outline, const Plan &porch,
		const building_inset::CellSet &strip);
std::vector<std::pair<int, int>> outer_cells(const std::vector<ProcessedNode> &outline,
		const Plan &porch, const building_inset::CellSet &strip);

} // namespace arnis::element_processing::fm_building_porches
