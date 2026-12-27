#include "fm_tile_mirror.h"

#include "cache_root.h"

#include <atomic>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <mutex>

namespace arnis::tile_mirror
{
namespace
{
constexpr std::string_view HOST = "https://tiles.arnisproject.com/";
constexpr std::string_view MIRROR = "https://api.arnismc.com/tiles/";
constexpr std::uint64_t REMEMBERED_SECS = 24 * 60 * 60;

std::atomic_bool on_mirror{false};
std::atomic_bool from_note{false};
std::atomic<std::uint64_t> since{0};
std::once_flag note_read;

std::uint64_t now_secs()
{
	return static_cast<std::uint64_t>(std::chrono::duration_cast<std::chrono::seconds>(
			std::chrono::system_clock::now().time_since_epoch())
											  .count());
}

std::filesystem::path note_path()
{
	return cache::base_directory() / "tile-mirror";
}

std::optional<std::string> mirrored(std::string_view url)
{
	if (!url.starts_with(HOST))
		return std::nullopt;
	return std::string(MIRROR) + std::string(url.substr(HOST.size()));
}

bool using_mirror()
{
	std::call_once(note_read, [] {
		std::ifstream input(note_path());
		std::uint64_t failed_at = 0;
		if (input >> failed_at && now_secs() >= failed_at &&
				now_secs() - failed_at < REMEMBERED_SECS) {
			since.store(failed_at, std::memory_order_relaxed);
			from_note.store(true, std::memory_order_relaxed);
			on_mirror.store(true, std::memory_order_relaxed);
		}
	});
	if (on_mirror.load(std::memory_order_relaxed)) {
		const auto started = since.load(std::memory_order_relaxed);
		if (now_secs() >= started && now_secs() - started >= REMEMBERED_SECS) {
			on_mirror.store(false, std::memory_order_relaxed);
			from_note.store(false, std::memory_order_relaxed);
		}
	}
	return on_mirror.load(std::memory_order_relaxed);
}

bool host_out_of_reach(std::optional<long> status)
{
	return !status || *status == 403;
}

bool mirror_failed(std::optional<long> status)
{
	return !status || *status == 403 || *status == 429 || *status >= 500;
}
} // namespace

std::string route(std::string_view url)
{
	if (const auto alternate = mirrored(url); alternate && using_mirror())
		return *alternate;
	return std::string(url);
}

bool failed(std::string_view target, std::optional<long> status, std::string_view why)
{
	if (mirrored(target)) {
		if (!host_out_of_reach(status))
			return false;
		if (!on_mirror.exchange(true, std::memory_order_relaxed)) {
			const auto now = now_secs();
			since.store(now, std::memory_order_relaxed);
			std::cerr << "Note: tiles.arnisproject.com failed (" << why
					  << "); reading through api.arnismc.com instead.\n";
			std::error_code ec;
			const auto path = note_path();
			std::filesystem::create_directories(path.parent_path(), ec);
			std::ofstream output(path, std::ios::trunc);
			if (output)
				output << now;
		}
		from_note.store(false, std::memory_order_relaxed);
		return true;
	}
	if (target.starts_with(MIRROR) && mirror_failed(status) &&
			from_note.exchange(false, std::memory_order_relaxed)) {
		on_mirror.store(false, std::memory_order_relaxed);
		std::error_code ec;
		std::filesystem::remove(note_path(), ec);
		return true;
	}
	return false;
}
} // namespace arnis::tile_mirror
