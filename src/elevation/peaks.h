#pragma once

#include <cstddef>
#include <future>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <vector>
#include "surface_model.h"

namespace arnis
{
struct tags_t;
class ProcessedElement;
}

namespace arnis::geographic
{
class LLBBox;
}

namespace arnis::land_cover
{
struct LandCoverData;
}

namespace arnis::osm_parser
{
struct RawOsmDocument;
}

namespace arnis::overture
{
class OvertureHints;
struct OvertureData;
}

namespace arnis::elevation
{
struct PeakHint
{
	double lat{};
	double lon{};
	double ele_m{};
};

struct TallModel
{
	double lat{};
	double lon{};
	double height_m{};
};

struct StationHint
{
	double lat{};
	double lon{};
	int depth{};
};

struct TerrainWays
{
	std::vector<std::pair<double, double>> bores;
	std::vector<std::vector<std::pair<double, double>>> graded;
};

struct MeasuredShores
{
	std::vector<std::vector<std::pair<double, double>>> canals;
	std::vector<std::vector<std::pair<double, double>>> beaches;
};

struct TerrainHints
{
	std::vector<PeakHint> peaks;
	std::vector<TallModel> tall_models;
	std::vector<TallModel> tall_structures;
	std::vector<std::vector<std::pair<double, double>>> graded;
	std::vector<std::pair<double, double>> bores;
	// Dry-ground tunnels also need vertical room under the terrain floor.
	bool bore_lift{};
	std::vector<StationHint> stations;
	bool overture_follows{};
	SurfaceBuildings buildings;
	MeasuredShores shores;
};

struct PeakChannel;

class PeakSender
{
public:
	PeakSender() = default;
	PeakSender(const PeakSender &) = delete;
	PeakSender &operator=(const PeakSender &) = delete;
	PeakSender(PeakSender &&) noexcept = default;
	PeakSender &operator=(PeakSender &&) noexcept = default;
	bool send(TerrainHints hints);
	bool send_overture(TerrainHints hints);

private:
	explicit PeakSender(std::shared_ptr<std::promise<TerrainHints>> promise,
			std::shared_ptr<std::promise<TerrainHints>> overture_promise) :
			promise_(std::move(promise)), overture_promise_(std::move(overture_promise))
	{
	}
	std::shared_ptr<std::promise<TerrainHints>> promise_;
	std::shared_ptr<std::promise<TerrainHints>> overture_promise_;
	friend class PeakSource;
	friend struct PeakChannel;
};

class PeakSource
{
public:
	PeakSource() = default;
	static PeakChannel channel();
	static PeakSource none();
	TerrainHints take() const;
	std::vector<TallModel> take_overture() const;

private:
	explicit PeakSource(std::shared_future<TerrainHints> future,
			std::shared_future<TerrainHints> overture_future) :
			future_(std::move(future)), overture_future_(std::move(overture_future))
	{
	}
	std::shared_future<TerrainHints> future_;
	std::shared_future<TerrainHints> overture_future_;
	mutable std::mutex take_mutex_;
	mutable bool taken_{};
	mutable bool overture_allowed_{};
	mutable bool overture_taken_{};
	friend struct PeakChannel;
};

struct PeakChannel
{
	PeakSender sender;
	PeakSource source;
};

std::optional<PeakHint> peak_from_tags(
		double latitude, double longitude, const tags_t &tags);
std::vector<PeakHint> peaks_in(const osm_parser::RawOsmDocument &data);
std::vector<PeakHint> peaks_in(const std::vector<ProcessedElement> &elements);
std::vector<TallModel> tall_models_in(
		const osm_parser::RawOsmDocument &data, bool include_buildings = true);
std::vector<TallModel> landmark_tall_models_in(const osm_parser::RawOsmDocument &data,
		const geographic::LLBBox &bbox, std::optional<double> rotation = std::nullopt);
// Tall OSM buildings and masts that can exceed the vanilla build ceiling.
std::vector<TallModel> tall_structures_in(const osm_parser::RawOsmDocument &data,
		double scale, const overture::OvertureHints *overture_hints = nullptr,
		bool include_buildings = true);
std::vector<std::vector<std::pair<double, double>>> graded_ways_in(
		const osm_parser::RawOsmDocument &data, bool include_roads);
TerrainWays terrain_ways_in(
		const osm_parser::RawOsmDocument &data, bool include_graded, bool include_roads);
MeasuredShores measured_shores_in(const osm_parser::RawOsmDocument &data);
std::vector<std::pair<double, double>> bored_ways_in(
		const osm_parser::RawOsmDocument &data);
std::vector<StationHint> station_hints_in(const osm_parser::RawOsmDocument &data);
TerrainHints terrain_hints_in(const osm_parser::RawOsmDocument &data);
TerrainHints terrain_hints_in(const osm_parser::RawOsmDocument &data, double scale,
		bool include_models, bool include_structures, bool overture_follows = false);
TerrainHints terrain_hints_in(const osm_parser::RawOsmDocument &data, double scale,
		bool include_models, bool include_structures, bool overture_follows,
		bool include_graded, bool include_roads, bool include_buildings = true);
TerrainHints overture_terrain_hints_in(const osm_parser::RawOsmDocument &data,
		double scale, const ::arnis::overture::OvertureData &overture_data,
		bool include_buildings = true);
bool may_pass_vanilla(double height_m, double scale);
std::vector<std::pair<std::size_t, std::size_t>> bore_water_cells(
		const ::arnis::land_cover::LandCoverData &cover, const geographic::LLBBox &bbox,
		const std::vector<std::pair<double, double>> &bores);
// East-west and north-south extent in metres of geographic (latitude, longitude)
// points, matching Rust elevation::peaks::extent_m.
std::pair<double, double> extent_m(const std::vector<std::pair<double, double>> &points);

void raise_peaks(std::vector<std::vector<double>> &grid, const geographic::LLBBox &bbox,
		const std::vector<PeakHint> &peaks, double meters_per_cell,
		std::optional<std::size_t> seam_pad = std::nullopt);

std::vector<std::pair<double, double>> model_cells(
		const std::vector<std::vector<double>> &grid, const geographic::LLBBox &bbox,
		const std::vector<TallModel> &models);
}
