#include "client.h"
#include "../../cache_root.h"
#include "../../world_utils.h"
#include <fstream>
#include <cstdio>
namespace arnis::models_3d::wikidata_client
{
std::filesystem::path cache_root(const std::filesystem::path &b)
{
	if (!b.empty())
		return b;
	return arnis::cache::base_directory() / "wikidata_models";
}
std::string url_hash(const std::string &u)
{
	// Rust's `url.hash(&mut FnvHasher)` invokes `Hash for str`, which writes
	// the UTF-8 bytes followed by the 0xff string terminator. Preserve that
	// marker as well as FNV-1a so both implementations share cache filenames.
	std::uint64_t hash = 0xcbf29ce484222325ULL;
	auto add = [&hash](unsigned char c) {
		hash ^= c;
		hash *= 0x100000001b3ULL;
	};
	for (const unsigned char c : u)
		add(c);
	add(0xff);
	char b[17];
	std::snprintf(b, sizeof(b), "%016llx", static_cast<unsigned long long>(hash));
	return b;
}
std::filesystem::path cache_path(const std::filesystem::path &b, const std::string &u)
{
	return cache_root(b) / (url_hash(u) + ".bin");
}
bool valid_model_bytes(const std::vector<std::uint8_t> &b)
{
	return b.size() >= 12;
}
std::optional<std::vector<std::uint8_t>> load_cached(
		const std::filesystem::path &b, const std::string &u)
{
	auto p = cache_path(b, u);
	std::ifstream in(p, std::ios::binary);
	if (!in)
		return std::nullopt;
	in.seekg(0, std::ios::end);
	auto n = in.tellg();
	if (n < 12 || std::uint64_t(n) > MAX_MODEL_BYTES)
		return std::nullopt;
	in.seekg(0);
	std::vector<std::uint8_t> v(static_cast<std::size_t>(n));
	in.read(reinterpret_cast<char *>(v.data()), std::streamsize(v.size()));
	return in ? std::optional<std::vector<std::uint8_t>>(std::move(v)) : std::nullopt;
}
bool save_cached(const std::filesystem::path &b, const std::string &u,
		const std::vector<std::uint8_t> &v)
{
	if (!valid_model_bytes(v) || v.size() > MAX_MODEL_BYTES)
		return false;
	auto p = cache_path(b, u);
	std::filesystem::create_directories(p.parent_path());
	return arnis::world_utils::replace_file_atomically(p, v);
}
std::size_t clear_cache(const std::filesystem::path &b)
{
	auto d = cache_root(b);
	if (!std::filesystem::exists(d))
		return 0;
	std::size_t n = 0;
	for (auto &e : std::filesystem::directory_iterator(d)) {
		const auto filename = e.path().filename().string();
		if (e.path().extension() == ".bin" ||
				filename.find(".bin.tmp") != std::string::npos ||
				e.path().extension() == ".tmp") {
			std::error_code ec;
			std::filesystem::remove(e.path(), ec);
			if (!ec)
				++n;
		}
	}
	return n;
}
}
