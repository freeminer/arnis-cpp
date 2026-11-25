#include "mosaic.h"

#include "classify.h"
#include "fetch.h"
#include "laser.h"
#include "laser_cache.h"
#include "photo.h"
#include "plan.h"

#include "../net.h"
#include "../progress.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <limits>
#include <map>
#include <atomic>
#include <condition_variable>
#include <deque>
#include <mutex>
#include <thread>
#include <utility>

namespace arnis::survey
{
namespace
{
constexpr double MAX_AREA_KM2 = 16.0;
constexpr double MARGIN_M = 40.0;
constexpr std::uint64_t ZIP_MB = 200;
constexpr std::size_t HEAD_THREADS = 8;
constexpr std::size_t TILES_AT_ONCE = 4;
constexpr std::size_t PHOTO_THREADS = 4;

std::uint64_t estimate_tile_bytes(const std::filesystem::path &root, const Plan &plan,
		const source::Tile &tile, bool zipped)
{
	const auto [east, north] = tile;
	const double missing = laser_cache::missing_km2(root, plan.sheet, east, north,
			laser_cache::blocks_for(east, north, plan.rect));
	if (missing <= 0.0)
		return 0;
	auto whole = [&](std::uint64_t typical_mb) {
		return laser_cache::noted_size(root, plan.sheet, east, north)
				.value_or(typical_mb * 1'000'000);
	};
	switch (plan.sheet.source->laser.kind) {
	case source::Laser::Kind::Whole:
		return whole(plan.sheet.source->laser.tile_mb);
	case source::Laser::Kind::Copc:
		if (zipped)
			return whole(ZIP_MB);
		[[fallthrough]];
	case source::Laser::Kind::Ept:
		return static_cast<std::uint64_t>(
				std::ceil(missing * plan.sheet.source->laser.mb_per_km2 * 1'000'000.0));
	}
	return 0;
}

std::vector<std::pair<source::Tile, std::uint64_t>> planned_bytes(
		const std::filesystem::path &root, const Plan &plan,
		const std::map<source::Tile, std::vector<std::string>> &urls)
{
	std::vector<std::pair<source::Tile, std::uint64_t>> result(plan.missing.size());
	std::atomic_size_t next{0};
	const auto worker = [&] {
		for (;;) {
			const auto i = next.fetch_add(1, std::memory_order_relaxed);
			if (i >= plan.missing.size())
				return;
			const auto tile = plan.missing[i];
			const auto found = urls.find(tile);
			const std::vector<std::string> *tile_urls =
					found == urls.end() ? nullptr : &found->second;
			const std::string *whole_url = nullptr;
			bool zipped = false;
			if (plan.sheet.source->laser.kind == source::Laser::Kind::Whole &&
					plan.sheet.source->laser.locate.kind == source::Locate::Kind::Urls &&
					tile_urls && !tile_urls->empty()) {
				whole_url = &tile_urls->front();
			} else if (plan.sheet.source->laser.kind == source::Laser::Kind::Copc &&
					   tile_urls) {
				for (const auto &url : *tile_urls)
					if (laser_cache::is_zip(url)) {
						whole_url = &url;
						zipped = true;
						break;
					}
			}
			if (whole_url && !net::offline()) {
				if (const auto size = fetch::content_length(*whole_url)) {
					laser_cache::note_size(
							root, plan.sheet, tile.first, tile.second, *size);
					result[i] = {tile, *size};
					continue;
				}
			}
			result[i] = {tile, estimate_tile_bytes(root, plan, tile, zipped)};
		}
	};
	const auto count = std::min(HEAD_THREADS, plan.missing.size());
	std::vector<std::thread> workers;
	workers.reserve(count);
	for (std::size_t i = 0; i < count; ++i)
		workers.emplace_back(worker);
	for (auto &thread : workers)
		thread.join();
	return result;
}

std::uint32_t ceil_megabytes(std::uint64_t bytes)
{
	const auto mb = bytes / 1'000'000 + (bytes % 1'000'000 != 0);
	return static_cast<std::uint32_t>(
			std::min<std::uint64_t>(mb, std::numeric_limits<std::uint32_t>::max()));
}

void over_limit(std::uint32_t need_mb, std::uint32_t max_mb)
{
	const auto rounded = (static_cast<std::uint64_t>(need_mb) + 999) / 1000 * 1000;
	std::uint32_t suggested = static_cast<std::uint32_t>(
			std::min<std::uint64_t>(rounded, std::numeric_limits<std::uint32_t>::max()));
	for (const auto step : {250U, 500U, 1000U, 2000U, 5000U})
		if (step >= need_mb) {
			suggested = step;
			break;
		}
	std::cerr << "Laser data skipped: the area needs about " << need_mb
			  << " MB of laser scans and photos, more than the " << max_mb
			  << " MB allowed. Allow it with --lidar-max-mb " << suggested << ".\n";
	progress::emit_gui_progress_update(
			progress::MESSAGE_ONLY, "laser_over_limit: " + std::to_string(need_mb) + " " +
											std::to_string(max_mb));
	net::note_uncached("laser scans");
}

std::uint64_t add_saturated(std::uint64_t a, std::uint64_t b)
{
	return b > std::numeric_limits<std::uint64_t>::max() - a
				   ? std::numeric_limits<std::uint64_t>::max()
				   : a + b;
}

bool sliver_tile(const source::Tile &tile, const source::Rect &rect)
{
	const auto [east, north] = tile;
	const double x = static_cast<double>(east) * laser::TILE;
	const double y = static_cast<double>(north) * laser::TILE;
	const double width = std::min(rect[2], x + laser::TILE) - std::max(rect[0], x);
	const double height = std::min(rect[3], y + laser::TILE) - std::max(rect[1], y);
	return std::min(width, height) <= MARGIN_M;
}

bool copy_tile(classify::Inputs &input, const Plan &plan, const source::Tile &position,
		const laser::Tile &scan)
{
	const auto [east, north] = position;
	const double west = static_cast<double>(east) * laser::TILE;
	const double north_edge = static_cast<double>(north + 1) * laser::TILE;
	const auto width = input.w;
	const auto height = input.h;
	const double e0 = plan.rect[0];
	const double n1 = plan.rect[3];
	bool copied = false;
	for (std::size_t z = 0; z < laser::TILE; ++z) {
		const auto row = static_cast<std::int64_t>(std::floor(n1 - (north_edge - z)));
		if (row < 0 || row >= static_cast<std::int64_t>(height))
			continue;
		for (std::size_t x = 0; x < laser::TILE; ++x) {
			const auto column = static_cast<std::int64_t>(std::floor(west + x - e0));
			if (column < 0 || column >= static_cast<std::int64_t>(width))
				continue;
			const auto source_index = z * laser::TILE + x;
			const auto target_index = static_cast<std::size_t>(row) * width +
									  static_cast<std::size_t>(column);
			input.n_all[target_index] = scan.n_all[source_index];
			input.n_gnd[target_index] = scan.n_gnd[source_index];
			input.n_obj[target_index] = scan.n_obj[source_index];
			input.n_bld[target_index] = scan.n_bld[source_index];
			input.n_veg[target_index] = scan.n_veg[source_index];
			input.h_obj_q[target_index] = scan.h_obj[source_index];
			input.h_bld_q[target_index] = scan.h_bld[source_index];
			input.i_gnd_q[target_index] = scan.i_gnd[source_index];
			copied = true;
		}
	}
	return copied;
}

bool copy_photo(classify::Inputs &input, const Plan &plan, const source::Tile &position,
		const photo::Tile &image)
{
	if (!image.valid())
		return false;
	const auto [east, north] = position;
	const double west = static_cast<double>(east) * laser::TILE;
	const double north_edge = static_cast<double>(north + 1) * laser::TILE;
	const double e0 = plan.rect[0];
	const double n1 = plan.rect[3];
	bool copied = false;
	for (std::size_t z = 0; z < laser::TILE; ++z) {
		const auto row = static_cast<std::int64_t>(std::floor(n1 - (north_edge - z)));
		if (row < 0 || row >= static_cast<std::int64_t>(input.h))
			continue;
		for (std::size_t x = 0; x < laser::TILE; ++x) {
			const auto column = static_cast<std::int64_t>(std::floor(west + x - e0));
			if (column < 0 || column >= static_cast<std::int64_t>(input.w))
				continue;
			const auto source_index = z * laser::TILE + x;
			if (source_index >= image.cells.size() || !image.cells[source_index].present)
				continue;
			const auto target_index = static_cast<std::size_t>(row) * input.w +
									  static_cast<std::size_t>(column);
			input.photo[target_index] = image.cells[source_index];
			copied = true;
		}
	}
	return copied;
}
} // namespace

std::optional<SurveyData> fetch_cached_survey_data(const geographic::LLBBox &bbox,
		std::size_t grid_width, std::size_t grid_height, Features features,
		std::uint32_t max_megabytes, const std::filesystem::path &root)
{
	if (grid_width < 2 || grid_height < 2 ||
			grid_height > std::numeric_limits<std::size_t>::max() / grid_width)
		return std::nullopt;
	auto plan = plan_in(root, bbox);
	if (!plan)
		return std::nullopt;
	if (plan->too_large() || plan->area_km2() > MAX_AREA_KM2) {
		std::cout << "Laser data skipped: the area is " << std::lround(plan->area_km2())
				  << " km², it is used for up to " << std::lround(MAX_AREA_KM2) << '\n';
		return std::nullopt;
	}
	laser_cache::sweep_leftovers(root, plan->sheet);
	const auto width_value = plan->rect[2] - plan->rect[0];
	const auto height_value = plan->rect[3] - plan->rect[1];
	if (!(width_value > 0.0) || !(height_value > 0.0) ||
			width_value > static_cast<double>(std::numeric_limits<std::size_t>::max()) ||
			height_value > static_cast<double>(std::numeric_limits<std::size_t>::max()))
		return std::nullopt;
	const auto width = static_cast<std::size_t>(width_value);
	const auto height = static_cast<std::size_t>(height_value);
	if (height > std::numeric_limits<std::size_t>::max() / width)
		return std::nullopt;
	classify::Inputs input(width, height);
	if (input.w != width || input.h != height)
		return std::nullopt;
	input.laser_plants = plan->sheet.source->laser_plants;
	input.strict_pools = plan->sheet.source->strict_pools;
	input.paving_brighter = plan->sheet.source->paving_brighter;
	const bool with_photo = features.garden || features.trees;
	std::map<source::Tile, std::vector<std::string>> tile_urls;
	bool lookup_failed = false;
	const auto &locate = plan->sheet.source->laser.locate;
	if (locate.kind == source::Locate::Kind::Urls) {
		if (locate.urls) {
			for (const auto &tile : plan->tiles)
				tile_urls[tile] = locate.urls(tile.first, tile.second);
		}
	} else {
		const auto has_uncached = std::any_of(
				plan->tiles.begin(), plan->tiles.end(), [&](const auto &tile) {
					return !laser_cache::is_cached(
							root, plan->sheet, tile.first, tile.second, plan->want(tile));
				});
		const bool recheck = !has_uncached && !net::offline() &&
							 std::any_of(plan->tiles.begin(), plan->tiles.end(),
									 [&](const auto &tile) {
										 return laser_cache::due_recheck(root,
												 plan->sheet, tile.first, tile.second);
									 });
		if ((has_uncached || recheck) && locate.lookup) {
			try {
				auto answer = locate.lookup(plan->sheet, plan->rect);
				if (const auto *error = std::get_if<std::string>(&answer)) {
					if (!recheck) {
						std::cerr << "Warning: laser scan index unavailable: " << *error
								  << '\n';
						net::note_uncached("laser scans");
						lookup_failed = true;
					}
				} else {
					auto found = std::get<source::TileUrls>(std::move(answer));
					for (auto &[tile, url] : found) {
						tile_urls[tile].push_back(std::move(url));
					}
					for (auto &[tile, urls] : tile_urls) {
						std::sort(urls.begin(), urls.end());
						urls.erase(std::unique(urls.begin(), urls.end()), urls.end());
						std::string joined;
						for (const auto &url : urls) {
							if (!joined.empty())
								joined.push_back('\n');
							joined += url;
						}
						laser_cache::note_whole(root, plan->sheet, tile.first,
								tile.second, laser_cache::is_zip(joined));
						if (std::find(plan->tiles.begin(), plan->tiles.end(), tile) !=
								plan->tiles.end())
							laser_cache::supersede(
									root, plan->sheet, tile.first, tile.second, joined);
					}
					if (!recheck)
						for (const auto &tile : plan->tiles) {
							if (tile_urls.contains(tile))
								continue;
							laser_cache::mark_absent(root, plan->sheet, tile.first,
									tile.second,
									laser_cache::lacking_blocks(root, plan->sheet,
											tile.first, tile.second, plan->want(tile)));
						}
					if (!recheck && tile_urls.empty())
						return std::nullopt;
				}
			} catch (const std::exception &error) {
				if (!recheck) {
					std::cerr << "Warning: laser scan index unavailable: " << error.what()
							  << '\n';
					net::note_uncached("laser scans");
					lookup_failed = true;
				}
			}
		}
	}
	if (lookup_failed)
		return std::nullopt;
	// A zipped COPC tile has to be downloaded and decompressed whole. Once its
	// URL is known, match Rust's second sliver filter and omit it when only the
	// context margin reaches the tile; otherwise a thin border can cost a full
	// 50-200 MB archive for no world-grid samples.
	const auto grazed_zip = [&](const source::Tile &tile) {
		if (!sliver_tile(tile, plan->rect))
			return false;
		const auto found = tile_urls.find(tile);
		return found != tile_urls.end() &&
			   std::any_of(found->second.begin(), found->second.end(),
					   [](const auto &url) { return laser_cache::is_zip(url); });
	};
	std::erase_if(plan->tiles, grazed_zip);
	std::erase_if(plan->missing, grazed_zip);
	plan->recount(root);
	const auto planned = planned_bytes(root, *plan, tile_urls);
	std::uint64_t planned_laser_bytes = 0;
	for (const auto &[tile, bytes] : planned) {
		(void)tile;
		planned_laser_bytes = add_saturated(planned_laser_bytes, bytes);
	}
	const auto photos_planned = with_photo ? plan->photo_bytes(root) : 0;
	const auto need_mb =
			ceil_megabytes(add_saturated(planned_laser_bytes, photos_planned));
	if (need_mb > max_megabytes) {
		over_limit(need_mb, max_megabytes);
		return std::nullopt;
	}
	std::cout << "Fetching laser data (" << plan->sheet.source->name << " laser scans, "
			  << plan->tiles.size() << " tile" << (plan->tiles.size() == 1 ? "" : "s")
			  << ")...\n";
	const auto laser_bytes_before = fetch::laser_bytes();
	const auto photo_bytes_before = fetch::photo_bytes();
	const auto laser_area_before = fetch::laser_area_m2();
	fetch::limit_laser_bytes(static_cast<std::uint64_t>(max_megabytes) * 1'000'000);
	std::atomic_bool photos_down{false};
	std::vector<std::thread> photo_workers;
	const bool photo_tiles_known_absent =
			with_photo &&
			std::all_of(plan->tiles.begin(), plan->tiles.end(), [&](const auto &tile) {
				return laser_cache::known_absent(
						root, plan->sheet, tile.first, tile.second, plan->want(tile));
			});
	if (with_photo && !photo_tiles_known_absent) {
		std::atomic_size_t next_photo{0};
		const auto photo_worker_count = std::min(PHOTO_THREADS, plan->tiles.size());
		photo_workers.reserve(photo_worker_count);
		for (std::size_t i = 0; i < photo_worker_count; ++i) {
			photo_workers.emplace_back([&] {
				for (;;) {
					const auto index = next_photo.fetch_add(1, std::memory_order_relaxed);
					if (index >= plan->tiles.size() ||
							photos_down.load(std::memory_order_relaxed))
						break;
					if (fetch::past_laser_limit()) {
						photos_down.store(true, std::memory_order_relaxed);
						break;
					}
					const auto position = plan->tiles[index];
					const double west = static_cast<double>(position.first) * laser::TILE;
					const double north =
							static_cast<double>(position.second + 1) * laser::TILE;
					const auto c0 = static_cast<std::size_t>(
							std::clamp(plan->rect[0] - west, 0.0, 1000.0));
					const auto c1 = static_cast<std::size_t>(
							std::clamp(plan->rect[2] - west, 0.0, 1000.0));
					const auto r0 = static_cast<std::size_t>(
							std::clamp(north - plan->rect[3], 0.0, 1000.0));
					const auto r1 = static_cast<std::size_t>(
							std::clamp(north - plan->rect[1], 0.0, 1000.0));
					auto image = photo::tile(root, plan->sheet, position.first,
							position.second, c0, r0, c1, r1, photos_down);
					if (image && image->valid())
						copy_photo(input, *plan, position, *image);
				}
			});
		}
	}
	bool any_scan = false;
	bool budget_exhausted = false;
	using TileResult = std::variant<std::optional<laser::Tile>, fetch::Failure>;
	std::vector<std::optional<TileResult>> tile_results(plan->tiles.size());
	std::deque<std::size_t> completed;
	std::mutex result_mutex;
	std::condition_variable result_ready;
	std::atomic_size_t next_tile{0};
	const auto worker_count = std::min(TILES_AT_ONCE, plan->tiles.size());
	std::size_t workers_left = worker_count;
	std::vector<std::thread> workers;
	workers.reserve(worker_count);
	for (std::size_t i = 0; i < worker_count; ++i) {
		workers.emplace_back([&] {
			for (;;) {
				const auto index = next_tile.fetch_add(1, std::memory_order_relaxed);
				if (index >= plan->tiles.size())
					break;
				const auto position = plan->tiles[index];
				TileResult result;
				try {
					const auto wanted = plan->want(position);
					const auto cache = laser_cache::cache_path(
							root, plan->sheet, position.first, position.second);
					auto scan = laser::Tile::read(cache);
					if (!scan || !scan->valid() || !scan->has(wanted)) {
						const auto urls = tile_urls.find(position);
						static const std::vector<std::string> no_urls;
						auto fetched = laser::fetch_tile(root, plan->sheet,
								position.first, position.second, wanted,
								urls == tile_urls.end() ? no_urls : urls->second);
						if (const auto *failure = std::get_if<fetch::Failure>(&fetched))
							result = *failure;
						else
							scan = std::get<std::optional<laser::Tile>>(
									std::move(fetched));
					}
					if (!std::holds_alternative<fetch::Failure>(result))
						result = std::move(scan);
				} catch (const std::exception &error) {
					result = fetch::Failure{fetch::Failure::Kind::Other, error.what()};
				} catch (...) {
					result = fetch::Failure{
							fetch::Failure::Kind::Other, "survey tile processing failed"};
				}
				{
					std::lock_guard lock(result_mutex);
					tile_results[index].emplace(std::move(result));
					completed.push_back(index);
				}
				result_ready.notify_one();
			}
			{
				std::lock_guard lock(result_mutex);
				--workers_left;
			}
			result_ready.notify_one();
		});
	}
	std::size_t consumed = 0;
	while (consumed < plan->tiles.size()) {
		std::size_t index;
		TileResult result;
		{
			std::unique_lock lock(result_mutex);
			result_ready.wait(
					lock, [&] { return !completed.empty() || workers_left == 0; });
			if (completed.empty())
				break;
			index = completed.front();
			completed.pop_front();
			result = std::move(*tile_results[index]);
		}
		++consumed;
		const auto position = plan->tiles[index];
		if (const auto *failure = std::get_if<fetch::Failure>(&result)) {
			std::cerr << "Warning: survey tile " << position.first << '_'
					  << position.second << " unavailable: " << failure->message << '\n';
			net::note_uncached("laser scans");
			budget_exhausted |= failure->message == fetch::PAST_LIMIT;
			continue;
		}
		auto scan = std::get<std::optional<laser::Tile>>(std::move(result));
		if (scan && scan->valid() && scan->has(plan->want(position)))
			any_scan |= copy_tile(input, *plan, position, *scan);
	}
	for (auto &worker : workers)
		worker.join();
	if (!any_scan || budget_exhausted || fetch::past_laser_limit())
		photos_down.store(true, std::memory_order_relaxed);
	for (auto &worker : photo_workers)
		worker.join();
	if (budget_exhausted || fetch::past_laser_limit()) {
		const auto photos_came = fetch::photo_bytes() - photo_bytes_before;
		const auto came =
				add_saturated(fetch::laser_bytes() - laser_bytes_before, photos_came);
		std::uint64_t rest = 0;
		for (const auto &[tile, bytes] : planned)
			if (!laser_cache::is_cached(
						root, plan->sheet, tile.first, tile.second, plan->want(tile)))
				rest = add_saturated(rest, bytes);
		const auto photos_left =
				photos_planned > photos_came ? photos_planned - photos_came : 0;
		over_limit(ceil_megabytes(add_saturated(add_saturated(came, rest), photos_left)),
				max_megabytes);
		return std::nullopt;
	}
	if (!any_scan)
		return std::nullopt;
	const auto downloaded_laser_bytes = fetch::laser_bytes() - laser_bytes_before;
	const auto downloaded_laser_area = fetch::laser_area_m2() - laser_area_before;
	if (downloaded_laser_bytes > 0 && downloaded_laser_area > 0.0) {
		std::cout << "Laser data: downloaded "
				  << static_cast<double>(downloaded_laser_bytes) / 1'000'000
				  << " MB of laser points for " << downloaded_laser_area / 1'000'000
				  << " km² ("
				  << static_cast<double>(downloaded_laser_bytes) / downloaded_laser_area
				  << " MB per km²)\n";
	}
	const auto downloaded_photo_bytes = fetch::photo_bytes() - photo_bytes_before;
	if (downloaded_photo_bytes > 0)
		std::cout << "Laser data: downloaded "
				  << static_cast<double>(downloaded_photo_bytes) / 1'000'000
				  << " MB of aerial photos\n";
	if (!plan->sheet.source->classes.unsorted.empty())
		classify::crowns_not_roofs(input);
	classify::Calibration calibration = classify::Calibration::Defaults;
	const auto thresholds = classify::calibrate(
			input, plan->sheet.source->intensity_defaults, &calibration);
	const auto calibration_name = calibration == classify::Calibration::Photo ? "photo"
								  : calibration == classify::Calibration::Laser
										  ? "laser alone"
										  : "source's defaults";
	std::cout << "Laser data: " << classify::median_density(input)
			  << " points a square metre, lawn intensity from the " << calibration_name
			  << '\n';
	const auto classes = classify::classify(input, thresholds);
	if (classes.size() != width * height)
		return std::nullopt;

	const double lat_step =
			(bbox.min().lat() - bbox.max().lat()) / static_cast<double>(grid_height - 1);
	const double lon_step =
			(bbox.max().lng() - bbox.min().lng()) / static_cast<double>(grid_width - 1);
	std::vector<std::array<std::uint8_t, 5>> cells(grid_width * grid_height);
	std::atomic_size_t next_row{0};
	auto sample_rows = [&] {
		for (;;) {
			const auto z = next_row.fetch_add(1, std::memory_order_relaxed);
			if (z >= grid_height)
				return;
			const double latitude = bbox.max().lat() + lat_step * z;
			for (std::size_t x = 0; x < grid_width; ++x) {
				const double longitude = bbox.min().lng() + lon_step * x;
				const auto [east, north] =
						plan->sheet.projection.forward(latitude, longitude);
				const double column = std::floor(east - plan->rect[0]);
				const double row = std::floor(plan->rect[3] - north);
				if (column < 0.0 || row < 0.0 || column >= width || row >= height)
					continue;
				const auto &value = classes[static_cast<std::size_t>(row) * width +
											static_cast<std::size_t>(column)];
				cells[z * grid_width + x] = {value.cls, value.height_q, value.color[0],
						value.color[1], value.color[2]};
			}
		}
	};
	const auto available = std::max(1U, std::thread::hardware_concurrency());
	const auto sample_workers = std::min<std::size_t>(available, grid_height);
	if (sample_workers <= 1) {
		sample_rows();
	} else {
		std::vector<std::thread> samplers;
		samplers.reserve(sample_workers);
		for (std::size_t i = 0; i < sample_workers; ++i)
			samplers.emplace_back(sample_rows);
		for (auto &sampler : samplers)
			sampler.join();
	}
	std::cout << "Laser data: " << plan->sheet.source->attribution << '\n';
	auto survey =
			SurveyData::from_cells(std::move(cells), grid_width, grid_height, features);
	const auto counts = survey.counts();
	std::cout << "Laser data: " << counts[1] << " lawn, " << counts[2] << " paving, "
			  << counts[11] << " open ground, " << counts[3] << " hedge, " << counts[4]
			  << " bush, " << counts[9] << " bed, " << counts[6] << " shed, " << counts[7]
			  << " pool, " << counts[10] << " fence, " << counts[5] << " tree blocks\n";
	return survey;
}
} // namespace arnis::survey
