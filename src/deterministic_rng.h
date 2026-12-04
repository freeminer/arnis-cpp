#pragma once

#include <array>
#include <atomic>
#include <bit>
#include <cmath>
#include <cstdint>
#include <limits>

namespace arnis
{

namespace building_facades
{
std::uint64_t hash64(std::uint64_t);
}

// Rust mixes the configured world seed into every deterministic stream.
// Generation options are process-wide in the Freeminer adapter, matching
// Rust's one-seed-per-run model.
inline std::atomic<std::uint64_t> WORLD_SEED{0};

inline void set_world_seed(std::uint64_t seed)
{
	WORLD_SEED.store(seed, std::memory_order_relaxed);
}

inline std::uint64_t world_seed()
{
	return WORLD_SEED.load(std::memory_order_relaxed);
}

inline std::uint64_t seeded(std::uint64_t value)
{
	const auto seed = world_seed();
	return seed == 0 ? value : value ^ building_facades::hash64(seed);
}

class ChaCha8Rng
{
	std::array<std::uint32_t, 16> state_{};
	std::array<std::uint32_t, 16> block_{};
	std::size_t next_ = 16;
	static void quarter_round(
			std::uint32_t &a, std::uint32_t &b, std::uint32_t &c, std::uint32_t &d)
	{
		a += b;
		d ^= a;
		d = (d << 16) | (d >> 16);
		c += d;
		b ^= c;
		b = (b << 12) | (b >> 20);
		a += b;
		d ^= a;
		d = (d << 8) | (d >> 24);
		c += d;
		b ^= c;
		b = (b << 7) | (b >> 25);
	}
	void refill()
	{
		block_ = state_;
		auto work = state_;
		for (int i = 0; i < 4; ++i) {
			quarter_round(work[0], work[4], work[8], work[12]);
			quarter_round(work[1], work[5], work[9], work[13]);
			quarter_round(work[2], work[6], work[10], work[14]);
			quarter_round(work[3], work[7], work[11], work[15]);
			quarter_round(work[0], work[5], work[10], work[15]);
			quarter_round(work[1], work[6], work[11], work[12]);
			quarter_round(work[2], work[7], work[8], work[13]);
			quarter_round(work[3], work[4], work[9], work[14]);
		}
		for (std::size_t i = 0; i < 16; ++i)
			block_[i] += work[i];
		if (++state_[12] == 0)
			++state_[13];
		next_ = 0;
	}

public:
	using result_type = std::uint32_t;
	ChaCha8Rng() = default;
	explicit ChaCha8Rng(std::uint64_t seed)
	{
		state_ = {0x61707865, 0x3320646e, 0x79622d32, 0x6b206574};
		// rand_core 0.9's SeedableRng::seed_from_u64 fills the ChaCha seed
		// with eight little-endian PCG32 outputs (not SplitMix64).
		for (std::size_t i = 0; i < 8; ++i) {
			seed = seed * 6364136223846793005ULL + 11634580027462260723ULL;
			const auto xorshifted =
					static_cast<std::uint32_t>(((seed >> 18) ^ seed) >> 27);
			const auto rotation = static_cast<int>(seed >> 59);
			state_[4 + i] = std::rotr(xorshifted, rotation);
		}
	}
	static constexpr result_type min() { return std::numeric_limits<result_type>::min(); }
	static constexpr result_type max() { return std::numeric_limits<result_type>::max(); }
	result_type operator()()
	{
		if (next_ == 16)
			refill();
		return block_[next_++];
	}
	std::uint64_t random_u64()
	{
		return std::uint64_t((*this)()) | (std::uint64_t((*this)()) << 32);
	}
	bool random_bool(double probability = 0.5)
	{
		// rand::Rng::random_bool delegates to random::<f64>(); the standard
		// f64 sampler consumes a u64 and keeps its top 53 bits.  Consuming two
		// ChaCha words here preserves both the Rust sequence and probability.
		// rand_core::next_u64_from_u32 treats the first generated word as
		// the low half, then the second as the high half.
		const std::uint64_t raw = random_u64();
		const std::uint64_t mantissa = raw >> 11;
		return static_cast<long double>(mantissa) / 9007199254740992.0L < probability;
	}
	float random_f32()
	{
		// rand 0.9's StandardUniform<f32> uses the top 24 bits of one
		// next_u32() draw. Converting the full word to float first rounds
		// several values differently (and can produce 1.0f).
		return static_cast<float>((*this)() >> 8) * (1.0f / 16777216.0f);
	}
	double uniform_real(double lower, double upper)
	{
		// Match rand 0.9's StandardUniform f64 path: consume a u64, keep its top
		// 53 bits, then scale into the half-open range. Clamp the rounded upper
		// endpoint back into the range, as UniformFloat does.
		const std::uint64_t raw =
				std::uint64_t((*this)()) | (std::uint64_t((*this)()) << 32);
		const double unit = static_cast<double>(raw >> 11) / 9007199254740992.0;
		const double value = lower + (upper - lower) * unit;
		return value < upper ? value : std::nextafter(upper, lower);
	}
	std::uint32_t uniform(std::uint32_t upper_exclusive)
	{
		// rand 0.9's random_range uses UniformInt::sample_single (Canon's
		// method), not UniformInt::sample (Lemire's rejection sampler). Match
		// its widening multiply and one-step correction, including the rare
		// second draw, so later values in the RNG stream stay aligned too.
		// A valid Rust range 0..1 still samples one u32 (and yields zero),
		// which matters because the draw advances the stream.
		if (upper_exclusive == 0)
			return 0;
		const std::uint64_t product = std::uint64_t((*this)()) * upper_exclusive;
		std::uint32_t result = static_cast<std::uint32_t>(product >> 32);
		const std::uint32_t low = static_cast<std::uint32_t>(product);
		if (low > std::uint32_t(0 - upper_exclusive)) {
			const std::uint32_t next_high = static_cast<std::uint32_t>(
					(std::uint64_t((*this)()) * upper_exclusive) >> 32);
			if (low > std::numeric_limits<std::uint32_t>::max() - next_high)
				++result;
		}
		return result;
	}
};

inline ChaCha8Rng element_rng(std::uint64_t id)
{
	return ChaCha8Rng(seeded(id));
}
inline ChaCha8Rng element_rng_salted(std::uint64_t id, std::uint64_t salt)
{
	return ChaCha8Rng(seeded(id ^ ((salt << 32) | (salt >> 32))));
}
inline ChaCha8Rng coord_rng(std::int32_t x, std::int32_t z, std::uint64_t id)
{
	return ChaCha8Rng(
			seeded((std::uint64_t(std::uint32_t(x)) << 32 | std::uint32_t(z)) ^ id));
}

}
