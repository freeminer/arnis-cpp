#include "client.h"

#include "../../assets_root.h"
#include "../../cache_root.h"
#include "../../fm_tile_mirror.h"
#include "../../net.h"
#include "../../../../../../util/hashing.h"

#include <curl/curl.h>
#include <nlohmann/json.hpp>

#include <algorithm>
#include <array>
#include <cctype>
#include <condition_variable>
#include <cstdlib>
#include <fstream>
#include <iterator>
#include <limits>
#include <mutex>
#include <thread>
#include <chrono>

namespace arnis::models_3d::catalogue
{
namespace
{
constexpr std::size_t MAX_LIST_BYTES = 8 * 1024 * 1024;
constexpr long STEP_TIMEOUT_SECONDS = 10;
constexpr auto RUN_ALLOWANCE = std::chrono::seconds(120);
constexpr auto REQUEST_GAP = std::chrono::milliseconds(500);

std::timed_mutex host_turn_mutex;
std::chrono::steady_clock::time_point next_host_turn{};

struct Response
{
	std::vector<std::uint8_t> bytes;
	std::size_t cap = 0;
	bool too_large = false;
};

bool catalogue_url(std::string_view text);

std::size_t receive(char *data, std::size_t size, std::size_t count, void *context)
{
	auto &response = *static_cast<Response *>(context);
	const auto bytes = size * count;
	if (bytes > response.cap - std::min(response.cap, response.bytes.size())) {
		response.too_large = true;
		return 0;
	}
	response.bytes.insert(response.bytes.end(), data, data + bytes);
	return bytes;
}

std::optional<std::vector<std::uint8_t>> request(
		const std::string &url, std::size_t cap, std::uint64_t expected_bytes)
{
	const long transfer_seconds = std::clamp<long>(
			static_cast<long>(expected_bytes / (100 * 1024)) + 10, 10, 60);
	const auto deadline =
			std::chrono::steady_clock::now() + std::chrono::seconds(transfer_seconds);
	std::string current = url;
	for (int redirects = 0; redirects <= 5; ++redirects) {
		CURL *curl = curl_easy_init();
		if (!curl)
			return std::nullopt;
		Response response;
		response.cap = cap;
		const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(
				deadline - std::chrono::steady_clock::now());
		if (remaining <= std::chrono::milliseconds::zero()) {
			curl_easy_cleanup(curl);
			return std::nullopt;
		}
		curl_easy_setopt(curl, CURLOPT_URL, current.c_str());
		// Resolve and validate each hop before making another request; this avoids
		// contacting a foreign host even when it redirects back to the catalogue.
		curl_easy_setopt(curl, CURLOPT_FOLLOWLOCATION, 0L);
		curl_easy_setopt(curl, CURLOPT_PROTOCOLS, CURLPROTO_HTTPS);
		curl_easy_setopt(curl, CURLOPT_CONNECTTIMEOUT, STEP_TIMEOUT_SECONDS);
		curl_easy_setopt(curl, CURLOPT_TIMEOUT_MS, static_cast<long>(remaining.count()));
		curl_easy_setopt(curl, CURLOPT_NOSIGNAL, 1L);
		curl_easy_setopt(curl, CURLOPT_USERAGENT, "Arnis-Cpp (+https://arnismc.com)");
		curl_easy_setopt(curl, CURLOPT_ACCEPT_ENCODING, "identity");
		curl_easy_setopt(curl, CURLOPT_WRITEFUNCTION, receive);
		curl_easy_setopt(curl, CURLOPT_WRITEDATA, &response);
		const auto result = curl_easy_perform(curl);
		long status = 0;
		char *redirect_url = nullptr;
		curl_easy_getinfo(curl, CURLINFO_RESPONSE_CODE, &status);
		curl_easy_getinfo(curl, CURLINFO_REDIRECT_URL, &redirect_url);
		if (result == CURLE_OK && status >= 300 && status < 400 && redirect_url) {
			const std::string next = redirect_url;
			curl_easy_cleanup(curl);
			if (redirects == 5 || !catalogue_url(next))
				return std::nullopt;
			current = next;
			continue;
		}
		curl_easy_cleanup(curl);
		if (result != CURLE_OK || response.too_large || status < 200 || status >= 300 ||
				!catalogue_url(current))
			return std::nullopt;
		return std::move(response.bytes);
	}
	return std::nullopt;
}

bool write_atomic(
		const std::filesystem::path &path, const std::vector<std::uint8_t> &bytes)
{
	std::error_code ec;
	std::filesystem::create_directories(path.parent_path(), ec);
	if (ec)
		return false;
	auto temporary = path;
	temporary +=
			"." +
			std::to_string(std::hash<std::thread::id>{}(std::this_thread::get_id())) +
			".tmp";
	{
		std::ofstream out(temporary, std::ios::binary | std::ios::trunc);
		if (!out)
			return false;
		out.write(reinterpret_cast<const char *>(bytes.data()),
				static_cast<std::streamsize>(bytes.size()));
		if (!out)
			return false;
	}
	std::filesystem::rename(temporary, path, ec);
	if (!ec)
		return true;
	// Another worker may have filled the same content-addressed target first.
	std::filesystem::remove(temporary, ec);
	return std::filesystem::exists(path);
}

std::optional<std::vector<std::uint8_t>> read_file(
		const std::filesystem::path &path, std::size_t cap)
{
	std::ifstream in(path, std::ios::binary);
	if (!in)
		return std::nullopt;
	in.seekg(0, std::ios::end);
	const auto length = in.tellg();
	if (length < 0 || static_cast<std::uint64_t>(length) > cap)
		return std::nullopt;
	in.seekg(0, std::ios::beg);
	std::vector<std::uint8_t> bytes(static_cast<std::size_t>(length));
	in.read(reinterpret_cast<char *>(bytes.data()),
			static_cast<std::streamsize>(bytes.size()));
	if (!in)
		return std::nullopt;
	return bytes;
}

std::string safe_key(std::string_view key)
{
	std::string result;
	result.reserve(key.size());
	for (unsigned char c : key)
		result.push_back(std::isalnum(c) ? static_cast<char>(c) : '_');
	return result;
}

bool listed_file(const Entry &entry, const std::vector<std::uint8_t> &bytes)
{
	return bytes.size() == entry.bytes && sha256_hex(bytes) == entry.sha256 &&
		   valid_glb(bytes);
}

bool catalogue_url(std::string_view text)
{
	CURLU *url = curl_url();
	if (!url)
		return false;
	const std::string owned(text);
	const bool parsed = curl_url_set(url, CURLUPART_URL, owned.c_str(), 0) == CURLUE_OK;
	char *scheme = nullptr;
	char *host = nullptr;
	char *port = nullptr;
	const bool valid =
			parsed && curl_url_get(url, CURLUPART_SCHEME, &scheme, 0) == CURLUE_OK &&
			curl_url_get(url, CURLUPART_HOST, &host, 0) == CURLUE_OK &&
			std::string_view(scheme) == "https" &&
			std::string_view(host) == "immersivemap.dev" &&
			(curl_url_get(url, CURLUPART_PORT, &port, CURLU_DEFAULT_PORT) != CURLUE_OK ||
					std::string_view(port) == "443");
	if (scheme)
		curl_free(scheme);
	if (host)
		curl_free(host);
	if (port)
		curl_free(port);
	curl_url_cleanup(url);
	return valid;
}

bool marker_holds(const std::filesystem::path &path)
{
	std::error_code ec;
	if (!std::filesystem::exists(path, ec) || ec)
		return false;
	const auto modified = std::filesystem::last_write_time(path, ec);
	if (ec)
		return true;
	const auto age = decltype(modified)::clock::now() - modified;
	return age >= decltype(age)::zero() && age < std::chrono::hours(24);
}
} // namespace

std::filesystem::path cache_root()
{
	return arnis::cache::provider_cache_root("model_catalogue");
}

std::filesystem::path cache_path(const std::filesystem::path &root, const Entry &entry)
{
	return root / (safe_key(entry.sha256) + ".glb");
}

std::string sha256_hex(const std::vector<std::uint8_t> &bytes)
{
	const auto digest = hashing::sha256(
			std::string_view(reinterpret_cast<const char *>(bytes.data()), bytes.size()));
	constexpr char digits[] = "0123456789abcdef";
	std::string hex;
	hex.reserve(digest.size() * 2);
	for (unsigned char byte : digest) {
		hex.push_back(digits[byte >> 4]);
		hex.push_back(digits[byte & 15]);
	}
	return hex;
}

bool valid_glb(const std::vector<std::uint8_t> &bytes)
{
	if (bytes.size() < 12 || bytes.size() > MAX_BYTES ||
			std::string_view(reinterpret_cast<const char *>(bytes.data()), 4) != "glTF")
		return false;
	const auto read_u32 = [&](std::size_t at) {
		return std::uint32_t(bytes[at]) | (std::uint32_t(bytes[at + 1]) << 8) |
			   (std::uint32_t(bytes[at + 2]) << 16) |
			   (std::uint32_t(bytes[at + 3]) << 24);
	};
	return read_u32(4) == 2 && read_u32(8) == bytes.size();
}

std::optional<Index> load_seed_index(std::string *error)
{
	// Like Rust's list snapshot, a coordinator may pin one immutable list for
	// every piece of a streamed generation job. Never let a malformed held list
	// suppress buildings; fall back to this build's validated seed instead.
	if (const char *held = std::getenv("ARNIS_CATALOGUE_LIST"); held && *held) {
		const auto held_path = std::filesystem::path(held);
		if (const auto bytes = read_file(held_path, MAX_LIST_BYTES)) {
			const auto list = JudgedList::parse(std::string_view(
					reinterpret_cast<const char *>(bytes->data()), bytes->size()));
			if (!list.models.empty())
				return Index::of(list);
			if (error)
				*error = "held catalogue list is not usable: " + held_path.string();
		} else if (error) {
			*error = "held catalogue list is missing or too large: " + held_path.string();
		}
	}
	const auto path = arnis::assets::path("model_catalogue.json");
	const auto bytes = read_file(path, MAX_LIST_BYTES);
	if (!bytes) {
		if (error)
			*error = "model catalogue seed is missing or too large: " + path.string();
		return std::nullopt;
	}
	const auto list = JudgedList::parse(std::string_view(
			reinterpret_cast<const char *>(bytes->data()), bytes->size()));
	if (list.models.empty()) {
		if (error)
			*error = list.notes.empty() ? "model catalogue seed has no usable models"
										: list.notes.front();
		return std::nullopt;
	}
	if (!list.notes.empty() && error)
		*error = list.notes.front();
	return Index::of(list);
}

Client::Client(std::filesystem::path cache, FetchBytes fetch) :
		cache_(cache.empty() ? cache_root() : std::move(cache)), fetch_(std::move(fetch))
{
}

FetchResult Client::fetch(const Entry &entry) const
{
	static std::array<std::mutex, 127> request_locks;
	auto &stripe =
			request_locks[std::hash<std::string>{}(entry.sha256) % request_locks.size()];
	const std::lock_guard<std::mutex> serialise_same_model(stripe);
	const auto path = cache_path(cache_, entry);
	if (auto cached = read_file(path, MAX_BYTES)) {
		if (listed_file(entry, *cached))
			return {std::move(cached), std::nullopt};
		std::error_code ignored;
		std::filesystem::remove(path, ignored);
	}
	const auto changed_marker = path.string() + ".changed";
	if (marker_holds(changed_marker))
		return {std::nullopt,
				Miss{MissKind::Changed,
						"the catalogue host previously returned a different file"}};
	if (entry.bytes == 0 || entry.bytes > MAX_BYTES || entry.sha256.size() != 64 ||
			!catalogue_url(entry.url))
		return {std::nullopt, Miss{MissKind::Changed, "invalid model listing"}};
	const auto now = std::chrono::steady_clock::now();
	std::chrono::steady_clock::time_point deadline;
	{
		std::lock_guard lock(state_mutex_);
		if (host_down_)
			return {std::nullopt,
					Miss{MissKind::HostDown,
							"the ImmersiveMap host already failed in this generation"}};
		if (!downloads_end_)
			downloads_end_ = now + RUN_ALLOWANCE;
		deadline = *downloads_end_;
	}
	if (now >= deadline) {
		std::lock_guard lock(state_mutex_);
		const bool first = !reported_out_of_time_;
		reported_out_of_time_ = true;
		return {std::nullopt,
				Miss{MissKind::OutOfTime,
						first ? "catalogue model downloads exceeded the generation time budget"
							  : "catalogue model download time budget exhausted"}};
	}
	std::unique_lock<std::timed_mutex> host_turn(host_turn_mutex, std::defer_lock);
	if (!host_turn.try_lock_until(deadline)) {
		std::lock_guard lock(state_mutex_);
		const bool first = !reported_out_of_time_;
		reported_out_of_time_ = true;
		return {std::nullopt,
				Miss{MissKind::OutOfTime,
						first ? "no catalogue request turn was available before the generation deadline"
							  : "catalogue model download time budget exhausted"}};
	}
	const auto turn = std::max(next_host_turn, std::chrono::steady_clock::now());
	if (turn >= deadline) {
		std::lock_guard lock(state_mutex_);
		const bool first = !reported_out_of_time_;
		reported_out_of_time_ = true;
		return {std::nullopt,
				Miss{MissKind::OutOfTime,
						first ? "no catalogue request turn was available before the generation deadline"
							  : "catalogue model download time budget exhausted"}};
	}
	std::this_thread::sleep_until(turn);

	std::optional<std::vector<std::uint8_t>> bytes;
	try {
		auto permit = arnis::net::request_permit("3D models (ImmersiveMap)");
		const auto target = tile_mirror::route(entry.url);
		bytes = fetch_ ? fetch_(target, MAX_BYTES)
					   : request(target, MAX_BYTES, entry.bytes);
	} catch (const std::exception &e) {
		next_host_turn = std::chrono::steady_clock::now() + REQUEST_GAP;
		const std::string message = e.what();
		if (message.find("offline mode:") != std::string::npos)
			return {std::nullopt, Miss{MissKind::Offline, message}};
		{
			std::lock_guard lock(state_mutex_);
			host_down_ = true;
		}
		return {std::nullopt, Miss{MissKind::Fetch, message}};
	}
	next_host_turn = std::chrono::steady_clock::now() + REQUEST_GAP;
	if (!bytes) {
		std::lock_guard lock(state_mutex_);
		host_down_ = true;
		return {std::nullopt, Miss{MissKind::Fetch, "model request failed"}};
	}
	if (!listed_file(entry, *bytes)) {
		std::vector<std::uint8_t> marker;
		write_atomic(changed_marker, marker);
		return {std::nullopt,
				Miss{MissKind::Changed,
						"downloaded file does not match the listed size, checksum, or GLB header"}};
	}
	write_atomic(path, *bytes);
	return {std::move(bytes), std::nullopt};
}
} // namespace arnis::models_3d::catalogue
