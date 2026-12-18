#pragma once

#include "index.h"

#include <filesystem>
#include <functional>
#include <chrono>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

namespace arnis::models_3d::catalogue
{
enum class MissKind
{
	Offline,
	HostDown,
	Changed,
	OutOfTime,
	Fetch
};

struct Miss
{
	MissKind kind = MissKind::Fetch;
	std::string message;
};

struct FetchResult
{
	std::optional<std::vector<std::uint8_t>> bytes;
	std::optional<Miss> miss;
};

using FetchBytes = std::function<std::optional<std::vector<std::uint8_t>>(
		const std::string &, std::size_t)>;

std::filesystem::path cache_root();
std::filesystem::path cache_path(const std::filesystem::path &, const Entry &);
std::string sha256_hex(const std::vector<std::uint8_t> &);
bool valid_glb(const std::vector<std::uint8_t> &);
std::optional<Index> load_seed_index(std::string *error = nullptr);

class Client
{
	std::filesystem::path cache_;
	FetchBytes fetch_;
	// Per-generation host circuit breaker and the Rust-compatible two-minute
	// budget. A Client is constructed once for a generation pass.
	mutable std::mutex state_mutex_;
	mutable bool host_down_ = false;
	mutable bool reported_out_of_time_ = false;
	mutable std::optional<std::chrono::steady_clock::time_point> downloads_end_;

public:
	explicit Client(std::filesystem::path cache = {}, FetchBytes fetch = {});
	const std::filesystem::path &cache_directory() const { return cache_; }
	FetchResult fetch(const Entry &) const;
};
} // namespace arnis::models_3d::catalogue
