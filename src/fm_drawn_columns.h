#pragma once

#include <array>
#include <cstdint>
#include <unordered_map>

namespace arnis::fm
{

// Sparse 16x16 bitmaps for columns held by placed drawings and entry reliefs.
// Tile workers share this immutable index; worlds without drawings allocate no
// per-column nodes and large drawings use four machine words per covered chunk.
class DrawnColumns
{
	std::unordered_map<std::uint64_t, std::array<std::uint64_t, 4>> chunks_;

	static int chunk(int coordinate)
	{
		int result = coordinate / 16;
		if (coordinate % 16 < 0)
			--result;
		return result;
	}

	static std::uint64_t chunk_key(int x, int z)
	{
		return (std::uint64_t(static_cast<std::uint32_t>(x)) << 32) |
			   static_cast<std::uint32_t>(z);
	}

public:
	bool empty() const { return chunks_.empty(); }

	void set(int x, int z)
	{
		const int cx = chunk(x), cz = chunk(z);
		const auto lx = static_cast<unsigned>(x - cx * 16);
		const auto lz = static_cast<unsigned>(z - cz * 16);
		const unsigned bit = lz * 16 + lx;
		chunks_[chunk_key(cx, cz)][bit / 64] |= std::uint64_t{1} << (bit % 64);
	}

	bool contains(int x, int z) const
	{
		const int cx = chunk(x), cz = chunk(z);
		const auto it = chunks_.find(chunk_key(cx, cz));
		if (it == chunks_.end())
			return false;
		const auto lx = static_cast<unsigned>(x - cx * 16);
		const auto lz = static_cast<unsigned>(z - cz * 16);
		const unsigned bit = lz * 16 + lx;
		return (it->second[bit / 64] & (std::uint64_t{1} << (bit % 64))) != 0;
	}
};

} // namespace arnis::fm
