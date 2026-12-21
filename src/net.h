#pragma once
#include <cstddef>
#include <cstdint>
#include <chrono>
#include <map>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <string_view>
#include <vector>
namespace arnis::net
{
inline constexpr std::size_t MAX_CONCURRENT_REQUESTS = 16;
// Runtime ceiling corresponding to Rust's --max-downloads setting.
void set_max_requests(std::size_t count);
std::size_t max_requests();
class RequestPermit
{
	bool held_{false};

public:
	explicit RequestPermit(const std::string &resource = "network request");
	RequestPermit(const std::string &resource, std::chrono::milliseconds timeout);
	~RequestPermit();
	RequestPermit(const RequestPermit &) = delete;
	RequestPermit &operator=(const RequestPermit &) = delete;
	RequestPermit(RequestPermit &&other) noexcept;
	RequestPermit &operator=(RequestPermit &&) = delete;
	explicit operator bool() const { return held_; }
};
RequestPermit request_permit(const std::string &resource = "network request");
std::optional<RequestPermit> request_permit_within(std::chrono::milliseconds timeout,
		const std::string &resource = "network request");
std::size_t in_flight_requests();
// A generation run can disable only network requests that are reached after a
// cache miss. Providers should acquire a permit only after checking their cache.
void set_offline(bool enabled);
bool offline();
std::vector<std::pair<std::string, std::size_t>> offline_misses();
void clear_offline_misses();
// A prewarm permits network access but records source data that cannot be
// retained in the cache, so callers do not report an incomplete warmup as ready.
void set_prewarm(bool enabled);
bool prewarm();
void note_uncached(const std::string &resource);
std::vector<std::string> uncached();
// Persistent front-end setting; unlike `offline()`, this does not itself
// prevent requests and is combined only for telemetry/update policy.
void set_offline_mode(bool enabled);
bool offline_mode();
// Monotonic generation-run id used to clear run-scoped caches and notices.
std::uint64_t run_number();
class RunScope
{
	bool active_{false};
	std::optional<std::size_t> previous_request_limit_;

public:
	explicit RunScope(bool offline_run, bool prewarm_run = false,
			std::optional<std::size_t> request_limit = std::nullopt);
	~RunScope();
	RunScope(const RunScope &) = delete;
	RunScope &operator=(const RunScope &) = delete;
};
// Held while a map preview may fetch network inputs. An offline run closes
// admission to new previews and waits for existing ones before clearing its
// missing-input report, so an earlier preview cannot contaminate that report.
class PreviewScope
{
	bool held_{false};

public:
	PreviewScope();
	~PreviewScope();
	PreviewScope(const PreviewScope &) = delete;
	PreviewScope &operator=(const PreviewScope &) = delete;
	PreviewScope(PreviewScope &&other) noexcept;
	PreviewScope &operator=(PreviewScope &&) = delete;
	explicit operator bool() const { return held_; }
};
// Returns no scope once an offline run has started. Call before a preview
// begins any cache-miss network fetches and retain the scope through completion.
std::optional<PreviewScope> preview(std::string *error = nullptr);
// Coordinate-free category matching Rust's reqwest failure tags.
std::string failure_kind(int transport_error, long http_status);
bool is_failure_kind(const std::string &tag);
std::optional<std::string> kind_in_text(std::string_view error);
std::string error_kind(std::string_view error);
}
