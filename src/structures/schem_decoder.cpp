#include "schem_decoder.h"
#include "../assets_root.h"
#include "../ground_decoration.h"
#include "../tile.h"
#include "../../../arnis_adapter.h"

#include <cstring>
#include <exception>
#include <stdexcept>
#include <unordered_map>
#include <algorithm>
#include <charconv>
#include <cmath>
#include <fstream>
#include <iostream>
#include <limits>
#include <map>
#include <mutex>
#include <tuple>
#include <unordered_set>
#include <zlib.h>

namespace arnis::structures
{
namespace
{
std::string trim_state_component(std::string value)
{
	constexpr const char *whitespace = " \t\r\n\f\v";
	const auto begin = value.find_first_not_of(whitespace);
	if (begin == std::string::npos)
		return {};
	const auto end = value.find_last_not_of(whitespace);
	return value.substr(begin, end - begin + 1);
}

SchemProperties parse_schem_properties(const std::string &name)
{
	SchemProperties properties;
	const auto open = name.find('['), close = name.rfind(']');
	if (open != std::string::npos && close != std::string::npos && close > open + 1) {
		for (std::size_t start = open + 1; start < close;) {
			std::size_t end = start;
			int depth = 0;
			bool quoted = false;
			for (; end < close; ++end) {
				const char ch = name[end];
				if (ch == '"' && (end == start || name[end - 1] != '\\'))
					quoted = !quoted;
				if (!quoted && (ch == '[' || ch == '{'))
					++depth;
				else if (!quoted && (ch == ']' || ch == '}') && depth)
					--depth;
				else if (!quoted && ch == ',' && depth == 0)
					break;
			}
			const auto equals = name.find('=', start);
			if (equals != std::string::npos && equals < end)
				properties.insert_or_assign(
						trim_state_component(name.substr(start, equals - start)),
						trim_state_component(name.substr(equals + 1, end - equals - 1)));
			start = end < close ? end + 1 : close;
		}
	}

	// Rust leaves an absent/empty state unset here; the world editor then falls
	// back to Block::properties() when serializing the palette. Resolve that same
	// complete default state now so both the generic document and compact
	// palettized schematic paths retain every block default, not just the handful
	// that older C++ schematics handled specially.
	if (properties.empty())
		properties = default_block_properties(resolve_schem_block(name));
	return properties;
}

void index_schematic_columns(ColumnSchematic &schematic)
{
	std::sort(schematic.voxels.begin(), schematic.voxels.end(),
			[](const auto &a, const auto &b) {
				return std::tie(a.x, a.z, a.y) < std::tie(b.x, b.z, b.y);
			});
	schematic.columns.assign(
			static_cast<std::size_t>(schematic.width) * schematic.length, {});
	for (std::size_t i = 0; i < schematic.voxels.size();) {
		const auto &first = schematic.voxels[i];
		std::size_t end = i + 1;
		while (end < schematic.voxels.size() && schematic.voxels[end].x == first.x &&
				schematic.voxels[end].z == first.z)
			++end;
		schematic.columns[static_cast<std::size_t>(first.z) * schematic.width + first.x] =
				{static_cast<std::uint32_t>(i), static_cast<std::uint32_t>(end - i)};
		i = end;
	}
}

std::string schematic_cache_key(const std::filesystem::path &file)
{
	std::error_code path_error;
	auto normalized = std::filesystem::absolute(file, path_error);
	if (path_error)
		normalized = file;
	return normalized.lexically_normal().string();
}

template <typename T>
struct SchematicCacheEntry
{
	std::shared_ptr<const T> value;
	std::exception_ptr error;
};

template <typename T, typename Decode>
std::shared_ptr<const T> load_cached_schematic(const std::filesystem::path &file,
		std::mutex &mutex, std::unordered_map<std::string, SchematicCacheEntry<T>> &cache,
		Decode decode)
{
	const auto key = schematic_cache_key(file);
	std::lock_guard lock(mutex);
	auto [it, inserted] = cache.try_emplace(key);
	if (inserted) {
		try {
			std::ifstream input(key, std::ios::binary);
			if (!input)
				throw std::runtime_error("unable to open schematic: " + key);
			std::vector<std::uint8_t> bytes((std::istreambuf_iterator<char>(input)), {});
			it->second.value = std::make_shared<const T>(decode(bytes));
		} catch (...) {
			// Immutable assets follow Rust's OnceLock lifetime on failure too.
			it->second.error = std::current_exception();
		}
	}
	if (it->second.error)
		std::rethrow_exception(it->second.error);
	return it->second.value;
}

std::shared_ptr<const SchemProperties> properties_for_rotation(const SchemVoxel &voxel,
		unsigned rotation,
		std::unordered_map<const SchemProperties *,
				std::shared_ptr<const SchemProperties>> &cache)
{
	if (!rotation || !voxel.properties || voxel.properties->empty())
		return voxel.properties;
	auto [it, inserted] = cache.try_emplace(voxel.properties.get());
	if (inserted)
		it->second = BlockWithProperties::intern_properties(
				rotate_schem_properties(*voxel.properties, rotation & 3u));
	return it->second;
}

void place_native_entity(world_editor::WorldEditor &editor, int x, int y, int z,
		const SchemEntity &entity);

void update_structure_extent(StructureSchematic &structure)
{
	structure.max_extent = 0;
	const auto include = [&](int x, int z) {
		structure.max_extent =
				std::max(structure.max_extent, std::max(std::abs(x - structure.anchor_x),
													   std::abs(z - structure.anchor_z)));
	};
	for (const auto &voxel : structure.voxels)
		include(voxel.x, voxel.z);
	for (const auto &entity : structure.entities)
		include(entity.x, entity.z);
}

void anchor_structure(StructureSchematic &structure)
{
	int tallest = std::numeric_limits<int>::min();
	for (const auto &voxel : structure.voxels)
		if (voxel.y > tallest) {
			tallest = voxel.y;
			structure.anchor_x = voxel.x;
			structure.anchor_z = voxel.z;
		}
	update_structure_extent(structure);
}
} // namespace

StructureSchematic structure_schematic(const SchemDocument &document)
{
	StructureSchematic out;
	out.width = document.width;
	out.length = document.length;
	int min_y = std::numeric_limits<int>::max();
	for (const auto &voxel : document.voxels)
		if (voxel.resolved_block != block_definitions::AIR) {
			min_y = std::min(min_y, voxel.y);
			out.voxels.push_back(voxel);
		}
	if (min_y != std::numeric_limits<int>::max())
		for (auto &voxel : out.voxels)
			voxel.y -= min_y;
	out.entities = document.entities;
	if (min_y != std::numeric_limits<int>::max())
		for (auto &entity : out.entities)
			entity.y -= min_y;
	anchor_structure(out);
	return out;
}
namespace
{
SchemDocument document_from_structure(const StructureSchematic &structure)
{
	SchemDocument document;
	document.width = structure.width;
	document.length = structure.length;
	document.height = 1;
	document.offset_x = -structure.anchor_x;
	document.offset_z = -structure.anchor_z;
	document.voxels = structure.voxels;
	document.entities = structure.entities;
	for (const auto &voxel : document.voxels)
		document.height = std::max(document.height, voxel.y + 1);
	return document;
}
}
bool place_structure_yaw(world_editor::WorldEditor &editor,
		const StructureSchematic &structure, int base_x, int base_y, int base_z,
		double yaw_degrees, double pitch_degrees)
{
	const auto document = document_from_structure(structure);
	return place_schem_document_yaw(
			editor, document, base_x, base_y, base_z, yaw_degrees, pitch_degrees);
}

bool place_structure_yaw(world_editor::WorldEditor &editor,
		const ColumnSchematic &schematic, int base_x, int base_y, int base_z,
		double yaw_degrees, double pitch_degrees)
{
	if (schematic.width <= 0 || schematic.length <= 0 || schematic.voxels.empty())
		return false;
	const double quarters = yaw_degrees / 90.0;
	const auto nearest_quarter = std::llround(quarters);
	const unsigned rotation = static_cast<unsigned>((nearest_quarter % 4 + 4) % 4);
	double sine, cosine;
	if (std::abs(quarters - double(nearest_quarter)) < 1e-9) {
		switch (rotation) {
		case 0:
			sine = 0;
			cosine = 1;
			break;
		case 1:
			sine = 1;
			cosine = 0;
			break;
		case 2:
			sine = 0;
			cosine = -1;
			break;
		default:
			sine = -1;
			cosine = 0;
			break;
		}
	} else {
		sine = std::sin(yaw_degrees * M_PI / 180.0);
		cosine = std::cos(yaw_degrees * M_PI / 180.0);
	}
	std::vector<BlockWithProperties> palette = schematic.palette;
	if (rotation)
		for (auto &state : palette)
			state = BlockWithProperties{state.block,
					rotate_schem_properties(state.property_values(), rotation)};
	const auto pitch_lift = [&](int z) {
		if (pitch_degrees == 0.0)
			return 0;
		return static_cast<int>(std::lround((double(schematic.length - 1) * .5 - z) *
											std::tan(pitch_degrees * M_PI / 180.0)));
	};
	int lift_floor = std::numeric_limits<int>::max();
	for (const auto &voxel : schematic.voxels)
		lift_floor =
				std::min(lift_floor, static_cast<int>(voxel.y) + pitch_lift(voxel.z));
	const double cx = double(schematic.width) * .5;
	const double cz = double(schematic.length) * .5;
	int min_x = std::numeric_limits<int>::max(), max_x = std::numeric_limits<int>::min();
	int min_z = std::numeric_limits<int>::max(), max_z = std::numeric_limits<int>::min();
	const std::vector<Block> replace_all;
	for (const auto &[mx, mz] : {std::pair{0.0, 0.0}, {double(schematic.width), 0.0},
				 {0.0, double(schematic.length)},
				 {double(schematic.width), double(schematic.length)}}) {
		const double dx = mx - cx, dz = mz - cz;
		const double wx = base_x + dx * cosine - dz * sine;
		const double wz = base_z + dx * sine + dz * cosine;
		min_x = std::min(min_x, static_cast<int>(std::floor(wx)));
		max_x = std::max(max_x, static_cast<int>(std::ceil(wx)));
		min_z = std::min(min_z, static_cast<int>(std::floor(wz)));
		max_z = std::max(max_z, static_cast<int>(std::ceil(wz)));
	}
	bool placed = false;
	for (int wz = min_z; wz <= max_z; ++wz)
		for (int wx = min_x; wx <= max_x; ++wx) {
			const double dx = wx - base_x, dz = wz - base_z;
			const int mx = static_cast<int>(std::floor(cx + dx * cosine + dz * sine));
			const int mz = static_cast<int>(std::floor(cz - dx * sine + dz * cosine));
			const auto [column, count] = schematic.column(mx, mz);
			if (!column)
				continue;
			const int lift = pitch_lift(mz) - lift_floor;
			for (std::size_t i = 0; i < count; ++i) {
				const auto &voxel = column[i];
				editor.set_block_with_properties_absolute(palette[voxel.palette_slot], wx,
						base_y + static_cast<int>(voxel.y) + lift, wz, nullptr,
						&replace_all);
				placed = true;
			}
		}
	return placed;
}
bool place_structure(world_editor::WorldEditor &editor,
		const StructureSchematic &structure, int base_x, int base_y, int base_z,
		unsigned rotation, const Block *ground)
{
	if (structure.max_extent > TILE_EDITOR_HALO) {
		std::cerr << "structure extent " << structure.max_extent << " exceeds tile halo "
				  << TILE_EDITOR_HALO << "; skipping to avoid seam clipping\n";
		return false;
	}
	const unsigned k = rotation & 3u;
	const auto rotate_cell = [&](int x, int z) {
		switch (k) {
		case 1:
			return std::pair{structure.length - 1 - z, x};
		case 2:
			return std::pair{structure.width - 1 - x, structure.length - 1 - z};
		case 3:
			return std::pair{z, structure.width - 1 - x};
		default:
			return std::pair{x, z};
		}
	};
	const auto [anchor_x, anchor_z] = rotate_cell(structure.anchor_x, structure.anchor_z);
	const std::vector<Block> replace_all;
	std::unordered_map<const SchemProperties *, std::shared_ptr<const SchemProperties>>
			rotated_properties;
	struct DeferredPlant
	{
		int x, y, z;
		BlockWithProperties block;
	};
	std::vector<DeferredPlant> plants;
	for (const auto &voxel : structure.voxels) {
		const auto [rx, rz] = rotate_cell(voxel.x, voxel.z);
		const int wx = base_x + rx - anchor_x;
		const int wz = base_z + rz - anchor_z;
		BlockWithProperties block{voxel.resolved_block,
				properties_for_rotation(voxel, k, rotated_properties)};
		if (ground)
			editor.set_block_absolute(*ground, wx, base_y - 1, wz, nullptr, &replace_all);
		if (ground_decoration::is_undergrowth(block.block)) {
			plants.push_back({wx, base_y + voxel.y, wz, std::move(block)});
			continue;
		}
		editor.set_block_with_properties_absolute(
				std::move(block), wx, base_y + voxel.y, wz, nullptr, &replace_all);
	}
	std::sort(plants.begin(), plants.end(),
			[](const auto &a, const auto &b) { return a.y < b.y; });
	for (auto &plant : plants) {
		const auto existing = editor.get_block_absolute(plant.x, plant.y, plant.z);
		if (existing && !ground_decoration::is_undergrowth(*existing))
			continue;

		const auto below = editor.get_block_absolute(plant.x, plant.y - 1, plant.z);
		const auto &lower_halves = ground_decoration::plant_lower_half_blocks();
		const auto &stacked_parts = ground_decoration::stacked_plant_parts();
		bool holds = true;
		bool already_supported_stack = false;
		if (std::find(lower_halves.begin(), lower_halves.end(), plant.block.block) !=
				lower_halves.end()) {
			const auto above = editor.get_block_absolute(plant.x, plant.y + 1, plant.z);
			if (above && !ground_decoration::is_undergrowth(*above))
				holds = false;
		}
		if (holds && std::find(stacked_parts.begin(), stacked_parts.end(),
							 plant.block.block) != stacked_parts.end()) {
			const bool stacked_on_plant =
					below && (*below == plant.block.block ||
									 std::find(lower_halves.begin(), lower_halves.end(),
											 *below) != lower_halves.end());
			already_supported_stack = stacked_on_plant;
			if (!stacked_on_plant && plant.block.block != block_definitions::SUGAR_CANE &&
					plant.block.block != block_definitions::CACTUS)
				holds = false;
		}
		if (holds && !already_supported_stack && below) {
			const auto &loose = ground_decoration::loose_plant_blocks();
			holds = std::find(loose.begin(), loose.end(), *below) == loose.end() &&
					*below != block_definitions::WATER &&
					*below != block_definitions::LAVA;
		} else if (holds && !already_supported_stack) {
			holds = plant.y - 1 == editor.get_ground_level(plant.x, plant.z);
		}
		if (!holds)
			continue;
		editor.set_block_with_properties_absolute(
				std::move(plant.block), plant.x, plant.y, plant.z, nullptr, &replace_all);
	}
	for (const auto &entity : structure.entities) {
		const auto [rx, rz] = rotate_cell(entity.x, entity.z);
		place_native_entity(editor, base_x + rx - anchor_x, base_y + entity.y,
				base_z + rz - anchor_z, entity);
	}
	return true;
}

std::vector<std::pair<int, int>> structure_base(const StructureSchematic &structure,
		int base_x, int base_z, unsigned rotation, int storey)
{
	const unsigned k = rotation & 3u;
	const auto rotate_cell = [&](int x, int z) {
		switch (k) {
		case 1:
			return std::pair{structure.length - 1 - z, x};
		case 2:
			return std::pair{structure.width - 1 - x, structure.length - 1 - z};
		case 3:
			return std::pair{z, structure.width - 1 - x};
		default:
			return std::pair{x, z};
		}
	};
	const auto [anchor_x, anchor_z] = rotate_cell(structure.anchor_x, structure.anchor_z);
	std::vector<std::pair<int, int>> columns;
	for (const auto &voxel : structure.voxels) {
		if (voxel.y >= storey || voxel.resolved_block == block_definitions::AIR)
			continue;
		const auto [rx, rz] = rotate_cell(voxel.x, voxel.z);
		columns.emplace_back(base_x + rx - anchor_x, base_z + rz - anchor_z);
	}
	std::sort(columns.begin(), columns.end());
	columns.erase(std::unique(columns.begin(), columns.end()), columns.end());
	return columns;
}

std::vector<std::pair<int, int>> structure_footing(const StructureSchematic &structure,
		int base_x, int base_z, unsigned rotation, int storey)
{
	const unsigned k = rotation & 3u;
	const auto rotate_cell = [&](int x, int z) {
		switch (k) {
		case 1:
			return std::pair{structure.length - 1 - z, x};
		case 2:
			return std::pair{structure.width - 1 - x, structure.length - 1 - z};
		case 3:
			return std::pair{z, structure.width - 1 - x};
		default:
			return std::pair{x, z};
		}
	};
	const auto [anchor_x, anchor_z] = rotate_cell(structure.anchor_x, structure.anchor_z);
	std::vector<std::pair<int, int>> columns;
	for (const auto &voxel : structure.voxels) {
		if (voxel.y >= storey || voxel.resolved_block == block_definitions::AIR ||
				ground_decoration::is_undergrowth(voxel.resolved_block))
			continue;
		const auto [rx, rz] = rotate_cell(voxel.x, voxel.z);
		columns.emplace_back(base_x + rx - anchor_x, base_z + rz - anchor_z);
	}
	std::sort(columns.begin(), columns.end());
	columns.erase(std::unique(columns.begin(), columns.end()), columns.end());
	return columns;
}
StructureSchematic StructureSchematic::centered() const &
{
	auto out = *this;
	return std::move(out).centered();
}
StructureSchematic StructureSchematic::centered() &&
{
	anchor_x = width / 2;
	anchor_z = length / 2;
	update_structure_extent(*this);
	return std::move(*this);
}
StructureSchematic StructureSchematic::base_anchored() const &
{
	auto out = *this;
	return std::move(out).base_anchored();
}
StructureSchematic StructureSchematic::base_anchored() &&
{
	long long sx = 0, sz = 0, count = 0;
	for (const auto &v : voxels)
		if (v.y == 0) {
			sx += v.x;
			sz += v.z;
			++count;
		}
	if (count) {
		anchor_x = int(sx / count);
		anchor_z = int(sz / count);
	}
	update_structure_extent(*this);
	return std::move(*this);
}
namespace
{
struct Reader
{
	const std::vector<std::uint8_t> &b;
	std::size_t p = 0;
	std::uint8_t u8()
	{
		if (p >= b.size())
			throw std::runtime_error("truncated NBT");
		return b[p++];
	}
	std::uint16_t u16() { return (u16be(u8()) << 8) | u8(); }
	std::int32_t i32()
	{
		const auto v = u32();
		return static_cast<std::int32_t>(v);
	}
	std::uint32_t u32()
	{
		u32_last = (static_cast<std::uint32_t>(u8()) << 24) |
				   (static_cast<std::uint32_t>(u8()) << 16) |
				   (static_cast<std::uint32_t>(u8()) << 8) | u8();
		return u32_last;
	}
	std::int64_t i64()
	{
		std::uint64_t v = 0;
		for (int i = 0; i < 8; i++)
			v = (v << 8) | u8();
		return static_cast<std::int64_t>(v);
	}
	std::string str()
	{
		const auto n = u16();
		if (p + n > b.size())
			throw std::runtime_error("truncated NBT string");
		std::string s(reinterpret_cast<const char *>(b.data() + p), n);
		p += n;
		return s;
	}
	std::uint32_t u32_last = 0;

private:
	static std::uint16_t u16be(std::uint8_t v) { return v; }
};

void skip_payload(Reader &r, std::uint8_t type)
{
	switch (type) {
	case 1:
		r.u8();
		break;
	case 2:
		r.u16();
		break;
	case 3:
		r.u32();
		break;
	case 4:
		r.i64();
		break;
	case 5:
		r.u32();
		r.u32();
		break;
	case 6:
		r.i64();
		r.i64();
		break;
	case 7: {
		auto n = r.u32();
		for (std::uint32_t i = 0; i < n; i++)
			r.u8();
		break;
	}
	case 8:
		r.str();
		break;
	case 9: {
		auto t = r.u8();
		auto n = r.u32();
		for (std::uint32_t i = 0; i < n; i++)
			skip_payload(r, t);
		break;
	}
	case 10:
		for (;;) {
			auto t = r.u8();
			if (!t)
				break;
			r.str();
			skip_payload(r, t);
		}
		break;
	case 11: {
		auto n = r.u32();
		for (std::uint32_t i = 0; i < n; i++)
			r.u32();
		break;
	}
	case 12: {
		auto n = r.u32();
		for (std::uint32_t i = 0; i < n; i++)
			r.i64();
		break;
	}
	default:
		throw std::runtime_error("unsupported NBT type");
	}
}

std::vector<std::uint8_t> ungzip(
		const std::vector<std::uint8_t> &in, std::size_t max_uncompressed_bytes = 0)
{
	constexpr std::size_t initial_slack = 1024;
	std::size_t initial_size = initial_slack;
	if (in.size() <= (std::numeric_limits<std::size_t>::max() - initial_slack) / 8)
		initial_size = std::max(initial_size, in.size() * 8 + initial_slack);
	else
		initial_size = std::numeric_limits<std::size_t>::max();
	const std::size_t growth_limit =
			max_uncompressed_bytes == 0
					? 0
					: (max_uncompressed_bytes == std::numeric_limits<std::size_t>::max()
									  ? max_uncompressed_bytes
									  : max_uncompressed_bytes + 1);
	if (max_uncompressed_bytes > 0)
		initial_size = std::min(initial_size, growth_limit);
	std::vector<std::uint8_t> out(initial_size);
	z_stream z{};
	if (inflateInit2(&z, 15 + 16) != Z_OK)
		throw std::runtime_error("gzip init failed");
	z.next_in = const_cast<Bytef *>(in.data());
	z.avail_in = static_cast<uInt>(in.size());
	for (;;) {
		if (z.total_out == out.size()) {
			if (max_uncompressed_bytes > 0 && z.total_out > max_uncompressed_bytes) {
				inflateEnd(&z);
				throw std::runtime_error(
						"schem unpacks beyond the configured byte limit");
			}
			const auto next_size =
					out.size() > std::numeric_limits<std::size_t>::max() / 2
							? std::numeric_limits<std::size_t>::max()
							: out.size() * 2;
			const auto bounded_size = max_uncompressed_bytes > 0
											  ? std::min(next_size, growth_limit)
											  : next_size;
			if (bounded_size <= out.size()) {
				inflateEnd(&z);
				throw std::runtime_error(
						"schem unpacks beyond the configured byte limit");
			}
			out.resize(bounded_size);
		}
		z.next_out = out.data() + z.total_out;
		z.avail_out = static_cast<uInt>(out.size() - z.total_out);
		int rc = inflate(&z, Z_NO_FLUSH);
		if (max_uncompressed_bytes > 0 && z.total_out > max_uncompressed_bytes) {
			inflateEnd(&z);
			throw std::runtime_error("schem unpacks beyond the configured byte limit");
		}
		if (rc == Z_STREAM_END) {
			out.resize(z.total_out);
			inflateEnd(&z);
			return out;
		}
		if (rc != Z_OK) {
			inflateEnd(&z);
			throw std::runtime_error("invalid gzip schem");
		}
	}
}

void decode_block_data(
		Reader &r, std::vector<std::pair<std::size_t, std::size_t>> &ranges)
{
	const auto byte_count = r.u32();
	if (byte_count > r.b.size() - r.p)
		throw std::runtime_error("truncated schem BlockData");
	ranges.emplace_back(r.p, byte_count);
	r.p += byte_count;
}

void decode_palette(Reader &r, std::unordered_map<int, std::string> &palette)
{
	for (;;) {
		const auto type = r.u8();
		if (!type)
			return;
		const auto name = r.str();
		if (type == 3)
			palette[static_cast<int>(r.u32())] = name;
		else
			skip_payload(r, type);
	}
}

void decode_block_entities(Reader &r, SchemDocument &doc)
{
	const auto element_type = r.u8();
	const auto count = r.u32();
	if (element_type != 10)
		throw std::runtime_error("schem block entities are not compounds");
	for (std::uint32_t i = 0; i < count; ++i) {
		const auto begin = r.p;
		SchemEntity entity;
		for (;;) {
			const auto type = r.u8();
			if (!type)
				break;
			const auto name = r.str();
			if (type == 3 && (name == "x" || name == "y" || name == "z")) {
				const auto value = r.i32();
				if (name == "x")
					entity.x = value;
				else if (name == "y")
					entity.y = value;
				else
					entity.z = value;
			} else {
				skip_payload(r, type);
			}
		}
		entity.nbt.assign(r.b.begin() + begin, r.b.begin() + r.p);
		doc.entities.push_back(std::move(entity));
	}
}

std::vector<std::tuple<std::string, int, int>> entity_items(
		const std::vector<std::uint8_t> &bytes)
{
	std::vector<std::tuple<std::string, int, int>> out;
	try {
		Reader r{bytes};
		std::string id;
		for (;;) {
			const auto type = r.u8();
			if (!type)
				break;
			const auto name = r.str();
			if (type == 8) {
				const auto value = r.str();
				if (name == "id")
					id = value;
			} else if (type == 9 && name == "Items") {
				const auto item_type = r.u8();
				const auto count = r.u32();
				if (item_type != 10) {
					skip_payload(r, item_type);
					continue;
				}
				for (std::uint32_t i = 0; i < count; ++i) {
					std::string item_id;
					int slot = static_cast<int>(i), amount = 1;
					for (;;) {
						const auto t = r.u8();
						if (!t)
							break;
						const auto n = r.str();
						if (t == 8 && n == "id")
							item_id = r.str();
						else if (t == 1 && n == "Count")
							amount = static_cast<int>(r.u8());
						else if (t == 1 && n == "Slot")
							slot = static_cast<int>(r.u8());
						else
							skip_payload(r, t);
					}
					if (!item_id.empty())
						out.emplace_back(item_id, slot, amount);
				}
			} else {
				skip_payload(r, type);
			}
		}
	} catch (...) {
	}
	return out;
}

std::string entity_string(
		const std::vector<std::uint8_t> &bytes, const std::string &wanted)
{
	try {
		Reader r{bytes};
		for (;;) {
			const auto type = r.u8();
			if (!type)
				break;
			const auto name = r.str();
			if (type == 8) {
				auto value = r.str();
				if (name == wanted)
					return value;
			} else
				skip_payload(r, type);
		}
	} catch (...) {
	}
	return {};
}

std::vector<std::pair<std::string, std::string>> entity_banner_patterns(
		const std::vector<std::uint8_t> &bytes)
{
	std::vector<std::pair<std::string, std::string>> out;
	try {
		Reader r{bytes};
		for (;;) {
			const auto type = r.u8();
			if (!type)
				break;
			const auto name = r.str();
			if (type != 9 || name != "Patterns") {
				skip_payload(r, type);
				continue;
			}
			const auto element_type = r.u8();
			const auto count = r.u32();
			if (element_type != 10)
				continue;
			for (std::uint32_t i = 0; i < count; ++i) {
				std::string pattern, color;
				for (;;) {
					const auto t = r.u8();
					if (!t)
						break;
					const auto n = r.str();
					if (t == 8 && n == "Pattern")
						pattern = r.str();
					else if (t == 3 && n == "Color")
						color = std::to_string(r.u32());
					else
						skip_payload(r, t);
				}
				if (!pattern.empty())
					out.emplace_back(pattern, color);
			}
		}
	} catch (...) {
	}
	return out;
}

std::string entity_item_id(const std::vector<std::uint8_t> &bytes)
{
	try {
		Reader r{bytes};
		for (;;) {
			const auto type = r.u8();
			if (!type)
				break;
			const auto name = r.str();
			if (type == 10 && name == "Item") {
				for (;;) {
					const auto t = r.u8();
					if (!t)
						break;
					const auto n = r.str();
					if (t == 8 && n == "id")
						return r.str();
					skip_payload(r, t);
				}
			} else
				skip_payload(r, type);
		}
	} catch (...) {
	}
	return {};
}

void place_native_entity(
		world_editor::WorldEditor &editor, int x, int y, int z, const SchemEntity &entity)
{
	// Preserve the complete source payload for backends that understand native
	// schematic NBT. The built-in interpretations below are compatibility
	// fallbacks for hosts without that capability.
	if (editor.schem_entity_sink) {
		editor.retain_schematic_entity(x, y, z, entity.nbt);
		return;
	}
	const auto items = entity_items(entity.nbt);
	const auto id = entity_string(entity.nbt, "id");
	if (id.find("chest") != std::string::npos) {
		editor.set_chest_with_items_absolute(x, y, z, items);
		editor.retain_schematic_entity(x, y, z, entity.nbt);
		return;
	}
	if (id.find("barrel") != std::string::npos) {
		editor.set_barrel_with_items_absolute(x, y, z, items);
		editor.retain_schematic_entity(x, y, z, entity.nbt);
		return;
	}
	if (id.find("sign") != std::string::npos ||
			id.find("hanging_sign") != std::string::npos) {
		std::string text;
		for (int line = 1; line <= 4; ++line) {
			const auto value = entity_string(entity.nbt, "Text" + std::to_string(line));
			if (!value.empty()) {
				if (!text.empty())
					text += '\n';
				text += value;
			}
		}
		if (editor.place_sign_node(block_definitions::SIGN, x, y, z, 0, text)) {
			editor.retain_schematic_entity(x, y, z, entity.nbt);
			return;
		}
	}
	if (id.find("item_frame") != std::string::npos) {
		if (editor.item_frame_sink) {
			editor.item_frame_sink(x, y, z, entity_item_id(entity.nbt));
			editor.retain_schematic_entity(x, y, z, entity.nbt);
			return;
		}
	}
	if (id.find("banner") != std::string::npos) {
		if (editor.banner_sink) {
			editor.banner_sink(x, y, z, entity_string(entity.nbt, "Facing"),
					entity_string(entity.nbt, "Base"),
					entity_banner_patterns(entity.nbt));
			editor.retain_schematic_entity(x, y, z, entity.nbt);
			return;
		}
	}
	if (id.find("bed") != std::string::npos) {
		editor.set_bed_block_entity_absolute(x, y, z);
		editor.retain_schematic_entity(x, y, z, entity.nbt);
		return;
	}
	editor.retain_schematic_entity(x, y, z, entity.nbt);
}

// Sponge v3 nests its palette/data beneath `Blocks`, and some writers wrap
// every field in a `Schematic` compound.  Accept both arrangements, sharing
// the same strict byte-stream decoder as the v2 top-level form.
int read_dimension(Reader &r, std::uint8_t type, SchemDimensionMode dimension_mode)
{
	if (type == 2) {
		const auto value = r.u16();
		return dimension_mode == SchemDimensionMode::CavePack
					   ? static_cast<int>(value)
					   : static_cast<int>(static_cast<std::int16_t>(value));
	}
	if (type == 3)
		return r.i32();
	throw std::runtime_error("schem dimension has an unsupported NBT type");
}

void decode_schematic_fields(Reader &r, SchemDocument &doc,
		std::unordered_map<int, std::string> &palette,
		std::vector<std::pair<std::size_t, std::size_t>> &data_ranges,
		const SchemDecodeOptions &options, bool &has_palette)
{
	for (;;) {
		const auto type = r.u8();
		if (!type)
			return;
		const auto name = r.str();
		if ((name == "Width" || name == "Height" || name == "Length") &&
				(type == 2 || type == 3)) {
			const int value = read_dimension(r, type, options.dimension_mode);
			if (name == "Width")
				doc.width = value;
			else if (name == "Height")
				doc.height = value;
			else
				doc.length = value;
		} else if (name == "Offset" && type == 11) {
			const auto count = r.u32();
			for (std::uint32_t i = 0; i < count; ++i) {
				const int value = r.i32();
				if (i == 0)
					doc.offset_x = value;
				else if (i == 1)
					doc.offset_y = value;
				else if (i == 2)
					doc.offset_z = value;
			}
		} else if (name == "Palette" && type == 10) {
			has_palette = true;
			decode_palette(r, palette);
		} else if ((name == "BlockData" || name == "Data") && type == 7) {
			decode_block_data(r, data_ranges);
		} else if ((name == "BlockEntities" || name == "TileEntities") && type == 9) {
			if (options.include_entities)
				decode_block_entities(r, doc);
			else
				skip_payload(r, type);
		} else if ((name == "Schematic" || name == "Blocks") && type == 10) {
			decode_schematic_fields(r, doc, palette, data_ranges, options, has_palette);
		} else {
			skip_payload(r, type);
		}
	}
}
}

SchemDocument decode_sponge_schem(
		const std::vector<std::uint8_t> &gzip_data, SchemDimensionMode dimension_mode)
{
	SchemDecodeOptions options;
	options.dimension_mode = dimension_mode;
	return decode_sponge_schem(gzip_data, options);
}

SchemDocument decode_sponge_schem(
		const std::vector<std::uint8_t> &gzip_data, const SchemDecodeOptions &options)
{
	Reader r{ungzip(gzip_data, options.max_uncompressed_bytes)};
	SchemDocument doc;
	std::unordered_map<int, std::string> palette;
	// Retain ranges into the decompressed NBT buffer and decode palette indices
	// directly from it below. A full int32_t expansion can add several GiB for
	// large schematics, while Rust's varint_indices iterator stays compact.
	std::vector<std::pair<std::size_t, std::size_t>> data_ranges;
	if (r.u8() != 10)
		throw std::runtime_error("schem root is not compound");
	r.str();
	bool has_palette = false;
	decode_schematic_fields(r, doc, palette, data_ranges, options, has_palette);
	if (!has_palette)
		throw std::runtime_error("schem Palette missing");
	if (doc.width <= 0 || doc.height <= 0 || doc.length <= 0)
		throw std::runtime_error("schem dimensions missing or non-positive");
	if (options.max_dimension > 0 &&
			(doc.width > options.max_dimension || doc.height > options.max_dimension ||
					doc.length > options.max_dimension))
		throw std::runtime_error("schem dimensions exceed the voxel coordinate range");
	if ((options.max_side && std::max(doc.width, doc.length) > *options.max_side) ||
			(options.max_height && doc.height > *options.max_height))
		throw std::runtime_error("schem dimensions exceed the configured model bounds");
	if (bool(options.palette_mapper) != bool(options.indexed_voxel_sink))
		throw std::invalid_argument(
				"schem indexed decoding needs both palette and voxel callbacks");
	if (options.palette_mapper && options.block_mapper)
		throw std::invalid_argument(
				"schem palette and block projections are mutually exclusive");
	// Rust rejects volumes beyond the signed 32-bit index range before
	// allocating or iterating BlockData.  Besides matching that contract, the
	// checked multiplication prevents hostile dimensions from wrapping size_t.
	constexpr std::uint64_t max_cells = std::numeric_limits<std::int32_t>::max();
	const auto width = static_cast<std::uint64_t>(doc.width);
	const auto height = static_cast<std::uint64_t>(doc.height);
	const auto length = static_cast<std::uint64_t>(doc.length);
	if (width > max_cells / height || width * height > max_cells / length)
		throw std::runtime_error("schem volume exceeds the supported range");
	const std::size_t cells = static_cast<std::size_t>(width * height * length);
	std::unordered_map<int, std::uint8_t> palette_slots;
	if (options.palette_mapper) {
		palette_slots.reserve(palette.size());
		for (const auto &[index, name] : palette)
			if (auto slot = options.palette_mapper(name))
				palette_slots.emplace(index, *slot);
	}
	std::unordered_map<int, Block> mapped_palette;
	if (options.block_mapper) {
		mapped_palette.reserve(palette.size());
		for (const auto &[index, name] : palette)
			if (auto block = options.block_mapper(name))
				mapped_palette.emplace(index, *block);
	}
	std::unordered_map<std::string, std::shared_ptr<const SchemProperties>>
			state_properties;
	std::unordered_map<std::string, Block> resolved_blocks;
	std::size_t decoded_cells = 0;
	for (const auto &[range_start, range_size] : data_ranges) {
		const std::size_t range_end = range_start + range_size;
		std::size_t data_offset = range_start;
		while (data_offset < range_end) {
			std::uint32_t value = 0;
			unsigned shift = 0;
			for (;;) {
				// Cave-pack schematics are decoded by Rust's checked loader, which
				// rejects palette indices encoded with more than five LEB128 bytes.
				// Keep the general structure decoder's existing behavior unchanged.
				if (options.dimension_mode == SchemDimensionMode::CavePack && shift > 28)
					throw std::runtime_error("schem BlockData varint exceeds five bytes");
				if (data_offset >= range_end)
					throw std::runtime_error("truncated schem BlockData varint");
				const std::uint8_t byte = r.b[data_offset++];
				if (shift >= 32 && (byte & 0x7f))
					throw std::runtime_error("schem BlockData varint overflow");
				if (shift < 32)
					value |= std::uint32_t(byte & 0x7f) << shift;
				if (!(byte & 0x80))
					break;
				shift += 7;
			}
			if (decoded_cells >= cells)
				throw std::runtime_error(
						"schem BlockData has more entries than its volume");
			const auto index = static_cast<std::int32_t>(value);
			auto it = palette.find(index);
			if (it == palette.end()) {
				++decoded_cells;
				continue;
			}
			const auto i = decoded_cells++;
			const int x = i % doc.width, z = (i / doc.width) % doc.length,
					  y = i / (doc.width * doc.length);
			if (options.palette_mapper) {
				if (const auto slot = palette_slots.find(index);
						slot != palette_slots.end())
					options.indexed_voxel_sink(x, y, z, slot->second);
				continue;
			}
			if (options.block_mapper) {
				const auto mapped = mapped_palette.find(index);
				if (mapped != mapped_palette.end()) {
					if (options.voxel_sink)
						options.voxel_sink(x, y, z, mapped->second);
					else
						doc.voxels.push_back({x, y, z, {}, mapped->second, {}});
				}
				continue;
			}
			std::shared_ptr<const SchemProperties> properties;
			auto state = state_properties.find(it->second);
			if (state == state_properties.end()) {
				properties = BlockWithProperties::intern_properties(
						parse_schem_properties(it->second));
				state = state_properties.emplace(it->second, std::move(properties)).first;
			}
			auto [mapped, inserted] = resolved_blocks.try_emplace(it->second);
			if (inserted)
				mapped->second = resolve_schem_block(it->second);
			doc.voxels.push_back({x, y, z, it->second, mapped->second, state->second});
		}
	}
	if (decoded_cells != cells)
		throw std::runtime_error("schem BlockData has fewer entries than its volume");
	return doc;
}

std::shared_ptr<const SchemDocument> load_schem_cached(const std::filesystem::path &file)
{
	static std::mutex cache_mutex;
	static std::unordered_map<std::string, SchematicCacheEntry<SchemDocument>> cache;
	return load_cached_schematic(file, cache_mutex, cache,
			[](const auto &bytes) { return decode_sponge_schem(bytes); });
}

std::shared_ptr<const StructureSchematic> load_structure_cached(
		const std::filesystem::path &file)
{
	static std::mutex cache_mutex;
	static std::unordered_map<std::string, SchematicCacheEntry<StructureSchematic>> cache;
	return load_cached_schematic(file, cache_mutex, cache, load_structure);
}

std::shared_ptr<const StructureSchematic> try_load_structure_cached(
		const std::filesystem::path &file)
{
	static std::mutex cache_mutex;
	static std::unordered_map<std::string, std::shared_ptr<const StructureSchematic>>
			cache;
	const auto key = schematic_cache_key(file);
	std::lock_guard lock(cache_mutex);
	if (const auto found = cache.find(key); found != cache.end())
		return found->second;
	std::shared_ptr<const StructureSchematic> result;
	try {
		result = load_structure_cached(file);
	} catch (...) {
		// A null entry is intentional: failed Rust OnceLock<Option<_>> parses
		// remain failed for the lifetime of the process too.
	}
	cache.emplace(key, result);
	return result;
}

std::shared_ptr<const StructureSchematic> load_centered_structure_cached(
		const std::filesystem::path &file)
{
	static std::mutex cache_mutex;
	static std::unordered_map<std::string, SchematicCacheEntry<StructureSchematic>> cache;
	return load_cached_schematic(file, cache_mutex, cache,
			[](const auto &bytes) { return load_structure(bytes).centered(); });
}

std::shared_ptr<const ColumnSchematic> load_column_schematic_cached(
		const std::filesystem::path &file)
{
	static std::mutex cache_mutex;
	static std::unordered_map<std::string, SchematicCacheEntry<ColumnSchematic>> cache;
	return load_cached_schematic(file, cache_mutex, cache, load_column_schematic);
}

std::shared_ptr<const PalettizedSchematic> load_palettized_cached(
		const std::filesystem::path &file)
{
	static std::mutex cache_mutex;
	static std::unordered_map<std::string, SchematicCacheEntry<PalettizedSchematic>>
			cache;
	return load_cached_schematic(file, cache_mutex, cache, load_palettized);
}

namespace
{
struct DecodedPalettized
{
	PalettizedSchematic schematic;
	std::vector<std::string> palette_names;
	SchemDocument metadata;
};

DecodedPalettized decode_palettized(
		const std::vector<std::uint8_t> &gzip_bytes, bool include_entities)
{
	DecodedPalettized decoded;
	auto &out = decoded.schematic;
	int min_y = std::numeric_limits<int>::max();
	SchemDecodeOptions options;
	options.include_entities = include_entities;
	options.max_dimension = std::numeric_limits<std::int16_t>::max();
	options.palette_mapper = [&](const std::string &name) -> std::optional<std::uint8_t> {
		auto block = resolve_schem_block_with_properties(name);
		if (block.block == block_definitions::AIR)
			return std::nullopt;
		if (out.palette.size() >= 256)
			throw std::runtime_error("schem has more than 256 rendered palette entries");
		const auto slot = static_cast<std::uint8_t>(out.palette.size());
		out.palette.push_back(std::move(block));
		decoded.palette_names.push_back(name);
		return slot;
	};
	options.indexed_voxel_sink = [&](int x, int y, int z, std::uint8_t slot) {
		min_y = std::min(min_y, y);
		out.voxels.push_back({static_cast<std::int16_t>(x), static_cast<std::int16_t>(y),
				static_cast<std::int16_t>(z), slot});
	};
	decoded.metadata = decode_sponge_schem(gzip_bytes, options);
	out.width = decoded.metadata.width;
	out.length = decoded.metadata.length;
	if (min_y != std::numeric_limits<int>::max()) {
		for (auto &voxel : out.voxels)
			voxel.y = static_cast<std::int16_t>(voxel.y - min_y);
		for (auto &entity : decoded.metadata.entities)
			entity.y -= min_y;
	}
	out.voxels.shrink_to_fit();
	return decoded;
}
} // namespace

StructureSchematic load_structure(const std::vector<std::uint8_t> &gzip_bytes)
{
	// Expand only accepted palette entries, after releasing the NBT buffer as
	// Rust's load_structure does. Retain C++'s native entity payload extension.
	auto decoded = decode_palettized(gzip_bytes, true);
	StructureSchematic out;
	out.width = decoded.schematic.width;
	out.length = decoded.schematic.length;
	out.entities = std::move(decoded.metadata.entities);
	out.voxels.reserve(decoded.schematic.voxels.size());
	for (const auto &voxel : decoded.schematic.voxels) {
		const auto &state = decoded.schematic.palette[voxel.palette_slot];
		out.voxels.push_back(
				{voxel.x, voxel.y, voxel.z, decoded.palette_names[voxel.palette_slot],
						state.block, state.properties});
	}
	anchor_structure(out);
	return out;
}

ColumnSchematic ColumnSchematic::from_document(const SchemDocument &document)
{
	if (document.width <= 0 || document.length <= 0 ||
			document.width > std::numeric_limits<std::int16_t>::max() ||
			document.length > std::numeric_limits<std::int16_t>::max())
		throw std::runtime_error("schem dimensions exceed column coordinate range");
	ColumnSchematic out;
	out.width = document.width;
	out.length = document.length;
	const auto area = static_cast<std::uint64_t>(out.width) * out.length;
	if (area > std::numeric_limits<std::size_t>::max())
		throw std::runtime_error("schem column index exceeds addressable range");

	using StateKey = std::pair<std::string, std::map<std::string, std::string>>;
	std::map<StateKey, std::uint8_t> slots;
	int min_y = std::numeric_limits<int>::max();
	for (const auto &voxel : document.voxels)
		if (voxel.x >= 0 && voxel.z >= 0 && voxel.x < out.width && voxel.z < out.length &&
				voxel.y >= 0 && voxel.y <= std::numeric_limits<std::int16_t>::max() &&
				voxel.resolved_block != block_definitions::AIR)
			min_y = std::min(min_y, voxel.y);
	if (min_y == std::numeric_limits<int>::max())
		throw std::runtime_error("schem has no mapped blocks");
	out.voxels.reserve(document.voxels.size());
	for (const auto &voxel : document.voxels) {
		if (voxel.x < 0 || voxel.z < 0 || voxel.x >= out.width || voxel.z >= out.length ||
				voxel.y < 0 || voxel.y > std::numeric_limits<std::int16_t>::max())
			continue;
		const Block block = voxel.resolved_block;
		if (block == block_definitions::AIR)
			continue;
		const auto &voxel_properties = voxel.state_properties();
		std::map<std::string, std::string> properties(
				voxel_properties.begin(), voxel_properties.end());
		StateKey key{voxel.block, std::move(properties)};
		auto slot = slots.find(key);
		if (slot == slots.end()) {
			if (out.palette.size() >= 256)
				throw std::runtime_error(
						"schem has more than 256 rendered palette entries");
			const auto palette_slot = static_cast<std::uint8_t>(out.palette.size());
			const std::unordered_map<std::string, std::string> palette_properties(
					key.second.begin(), key.second.end());
			out.palette.emplace_back(block, palette_properties);
			slot = slots.emplace(std::move(key), palette_slot).first;
		}
		out.voxels.push_back({static_cast<std::int16_t>(voxel.x),
				static_cast<std::int16_t>(voxel.y - min_y),
				static_cast<std::int16_t>(voxel.z), slot->second});
	}
	index_schematic_columns(out);
	return out;
}

std::pair<const ColumnVoxel *, std::size_t> ColumnSchematic::column(int x, int z) const
{
	if (x < 0 || z < 0 || x >= width || z >= length || columns.empty())
		return {nullptr, 0};
	const auto [offset, count] = columns[static_cast<std::size_t>(z) * width + x];
	if (!count)
		return {nullptr, 0};
	return {voxels.data() + offset, count};
}

PalettizedSchematic load_palettized(const std::vector<std::uint8_t> &gzip_bytes)
{
	return decode_palettized(gzip_bytes, false).schematic;
}

ColumnSchematic load_column_schematic(const std::vector<std::uint8_t> &gzip_bytes)
{
	auto palettized = load_palettized(gzip_bytes);
	if (palettized.voxels.empty())
		throw std::runtime_error("schem has no mapped blocks");
	ColumnSchematic out;
	out.width = palettized.width;
	out.length = palettized.length;
	out.palette = std::move(palettized.palette);
	out.voxels = std::move(palettized.voxels);
	index_schematic_columns(out);
	return out;
}

Block resolve_schem_block(const std::string &name)
{
	using namespace block_definitions;
	const auto colon = name.find(':');
	if (colon != std::string::npos && name.substr(0, colon) != "minecraft")
		return AIR;
	std::string n = colon == std::string::npos ? name : name.substr(colon + 1);
	// Palette entries may carry Java block-state properties, e.g.
	// `oak_log[axis=y]`; the block identity is the part before '['.
	if (const auto state = n.find('['); state != std::string::npos)
		n.resize(state);
	// Keep the default schematic palette aligned with Rust's
	// `map_structure_block`: blocks outside that explicit palette are dropped
	// instead of being silently substituted with a vaguely similar material.
	// (The optional custom block_mapper path remains available for tree packs.)
	static const std::unordered_set<std::string> rust_unmapped_aliases{"bamboo_block",
			"birch_log", "cherry_log", "chiseled_bookshelf", "chiseled_bookshelf_east",
			"chiseled_bookshelf_north", "chiseled_bookshelf_south",
			"chiseled_bookshelf_west", "deepslate_bricks", "green_stained_hardened_clay",
			"jungle_fence_gate", "jungle_log", "mangrove_log", "mangrove_propagule",
			"mangrove_roots", "moss_carpet", "muddy_mangrove_roots", "oak_stairs",
			"pale_oak_leaves", "pale_oak_log", "pale_oak_wood", "rail", "redstone_lamp",
			"stripped_acacia_log", "stripped_acacia_wood", "stripped_bamboo_block",
			"stripped_birch_log", "stripped_cherry_log", "stripped_cherry_wood",
			"stripped_dark_oak_log", "stripped_dark_oak_wood", "stripped_jungle_log",
			"stripped_jungle_wood", "stripped_mangrove_log", "stripped_mangrove_wood",
			"stripped_oak_log", "stripped_oak_wood", "stripped_pale_oak_log",
			"stripped_pale_oak_wood", "stripped_spruce_log", "stripped_spruce_wood",
			"vine", "warped_hyphae", "warped_stem"};
	if (rust_unmapped_aliases.contains(n))
		return AIR;
	if (n == "air" || n == "cave_air")
		return AIR;
	// Keep the supported palette entries in sync with Rust's
	// `map_structure_block`; these are used by the bundled landmark schematics.
	if (n == "bricks")
		return BRICK;
	if (n == "bone_block")
		return BONE_BLOCK;
	if (n == "stripped_birch_wood")
		return STRIPPED_BIRCH_WOOD;
	if (n == "brown_glazed_terracotta")
		return BROWN_GLAZED_TERRACOTTA;
	if (n == "brown_stained_glass_pane")
		return BROWN_STAINED_GLASS_PANE;
	if (n == "dark_oak_door")
		return DARK_OAK_DOOR_LOWER;
	if (n == "deepslate_tile_stairs")
		return DEEPSLATE_TILE_STAIRS;
	if (n == "dripstone_block")
		return DRIPSTONE_BLOCK;
	if (n == "fern")
		return FERN;
	if (n == "oxeye_daisy")
		return OXEYE_DAISY;
	if (n == "pale_oak_fence")
		return PALE_OAK_FENCE;
	if (n == "pale_oak_planks")
		return PALE_OAK_PLANKS;
	if (n == "polished_granite_stairs")
		return POLISHED_GRANITE_STAIRS;
	if (n == "blue_wool")
		return BLUE_WOOL;
	if (n == "red_wool")
		return RED_WOOL;
	if (n == "white_wool")
		return WHITE_WOOL;
	if (n == "white_terracotta")
		return WHITE_TERRACOTTA;
	if (n == "smooth_sandstone_slab")
		return SMOOTH_SANDSTONE_SLAB;
	if (n == "waxed_exposed_copper")
		return WAXED_EXPOSED_COPPER;
	if (n == "waxed_exposed_copper_door")
		return WAXED_EXPOSED_COPPER_DOOR;
	if (n == "waxed_exposed_copper_grate")
		return WAXED_EXPOSED_COPPER_GRATE;
	if (n == "waxed_oxidized_copper")
		return WAXED_OXIDIZED_COPPER;
	if (n == "waxed_oxidized_cut_copper_stairs")
		return WAXED_OXIDIZED_CUT_COPPER_STAIRS;
	if (n == "waxed_weathered_cut_copper_slab")
		return WAXED_WEATHERED_CUT_COPPER_SLAB;
	if (n == "stone")
		return STONE;
	if (n == "stone_bricks")
		return STONE_BRICKS;
	if (n == "smooth_stone")
		return SMOOTH_STONE;
	if (n == "cobblestone")
		return COBBLESTONE;
	if (n == "andesite")
		return ANDESITE;
	if (n == "diorite")
		return DIORITE;
	if (n == "dirt")
		return DIRT;
	if (n == "grass_block")
		return GRASS_BLOCK;
	if (n == "brown_mushroom_block")
		return BROWN_MUSHROOM_BLOCK;
	if (n == "light_gray_stained_glass")
		return LIGHT_GRAY_STAINED_GLASS;
	if (n == "gray_stained_glass")
		return GRAY_STAINED_GLASS;
	if (n == "gold_block")
		return GOLD_BLOCK;
	if (n == "granite")
		return GRANITE;
	if (n == "polished_granite")
		return POLISHED_GRANITE;
	if (n == "polished_granite_slab")
		return POLISHED_GRANITE_SLAB;
	if (n == "lime_concrete")
		return LIME_CONCRETE;
	if (n == "lime_wool")
		return LIME_WOOL;
	if (n == "lime_concrete_powder")
		return LIME_CONCRETE_POWDER;
	if (n == "moss_block")
		return MOSS_BLOCK;
	if (n == "sand")
		return SAND;
	if (n == "light_blue_concrete")
		return LIGHT_BLUE_CONCRETE;
	if (n == "calcite")
		return CALCITE;
	if (n == "netherrack")
		return NETHERRACK;
	if (n == "fire")
		return FIRE;
	if (n == "light")
		return LIGHT;
	if (n == "sandstone")
		return SANDSTONE;
	if (n == "smooth_sandstone")
		return SMOOTH_SANDSTONE;
	if (n == "chiseled_sandstone")
		return CHISELED_SANDSTONE;
	if (n == "glass")
		return GLASS;
	if (n == "iron_block")
		return IRON_BLOCK;
	if (n == "iron_bars")
		return IRON_BARS;
	if (n == "chain" || n == "iron_chain")
		return CHAIN_X;
	if (n == "chiseled_bookshelf" || n == "chiseled_bookshelf_north" ||
			n == "chiseled_bookshelf_east" || n == "chiseled_bookshelf_south" ||
			n == "chiseled_bookshelf_west")
		return CHISELLED_BOOKSHELF;
	if (n == "oak_planks")
		return OAK_PLANKS;
	if (n == "spruce_planks")
		return SPRUCE_PLANKS;
	if (n == "dark_oak_planks")
		return DARK_OAK_PLANKS;
	if (n == "oak_log" || n == "oak_wood" || n == "stripped_oak_log" ||
			n == "stripped_oak_wood")
		return OAK_LOG;
	if (n == "birch_log" || n == "birch_wood" || n == "stripped_birch_log" ||
			n == "stripped_birch_wood" || n == "pale_oak_log" || n == "pale_oak_wood" ||
			n == "stripped_pale_oak_log" || n == "stripped_pale_oak_wood")
		return BIRCH_LOG;
	if (n == "spruce_log" || n == "spruce_wood" || n == "stripped_spruce_log" ||
			n == "stripped_spruce_wood" || n == "warped_stem" || n == "warped_hyphae")
		return SPRUCE_LOG;
	if (n == "stripped_warped_stem")
		return STRIPPED_WARPED_STEM;
	if (n == "stripped_warped_hyphae")
		return STRIPPED_WARPED_HYPHAE;
	if (n == "dark_oak_log" || n == "dark_oak_wood" || n == "stripped_dark_oak_log" ||
			n == "stripped_dark_oak_wood")
		return DARK_OAK_LOG;
	if (n == "jungle_log" || n == "jungle_wood" || n == "stripped_jungle_log" ||
			n == "stripped_jungle_wood" || n == "bamboo_block" ||
			n == "stripped_bamboo_block")
		return JUNGLE_LOG;
	if (n == "mangrove_wood")
		return MANGROVE_WOOD;
	if (n == "acacia_log" || n == "acacia_wood" || n == "stripped_acacia_log" ||
			n == "stripped_acacia_wood")
		return ACACIA_LOG;
	if (n == "cherry_log" || n == "cherry_wood" || n == "stripped_cherry_log" ||
			n == "stripped_cherry_wood")
		return CHERRY_LOG;
	if (n == "oak_leaves" || n == "vine" || n == "moss_carpet")
		return OAK_LEAVES;
	if (n == "birch_leaves" || n == "pale_oak_leaves")
		return BIRCH_LEAVES;
	if (n == "spruce_leaves")
		return SPRUCE_LEAVES;
	if (n == "dark_oak_leaves")
		return DARK_OAK_LEAVES;
	if (n == "jungle_leaves")
		return JUNGLE_LEAVES;
	if (n == "mangrove_leaves")
		return MANGROVE_LEAVES;
	if (n == "acacia_leaves")
		return ACACIA_LEAVES;
	if (n == "cherry_leaves")
		return CHERRY_LEAVES;
	if (n == "azalea_leaves" || n == "flowering_azalea_leaves")
		return AZALEA_LEAVES;
	if (n == "water")
		return WATER;
	if (n == "water_cauldron")
		return WATER_CAULDRON;
	if (n == "redstone_lamp")
		return REDSTONE_BLOCK;
	if (n == "glowstone")
		return GLOWSTONE;
	if (n == "sea_lantern")
		return SEA_LANTERN;
	if (n == "polished_andesite")
		return POLISHED_ANDESITE;
	if (n == "polished_blackstone")
		return POLISHED_BLACKSTONE;
	if (n == "deepslate_bricks")
		return DEEPSLATE_BRICKS;
	if (n == "quartz_block")
		return QUARTZ_BLOCK;
	if (n == "white_concrete")
		return WHITE_CONCRETE;
	if (n == "light_gray_concrete")
		return LIGHT_GRAY_CONCRETE;
	if (n == "gray_concrete")
		return GRAY_CONCRETE;
	if (n == "black_concrete")
		return BLACK_CONCRETE;
	if (n == "red_concrete")
		return RED_CONCRETE;
	if (n == "green_wool")
		return GREEN_WOOL;
	if (n == "green_terracotta" || n == "green_stained_hardened_clay")
		return GREEN_STAINED_HARDENED_CLAY;
	if (n == "red_terracotta")
		return RED_TERRACOTTA;
	if (n == "brown_glazed_terracotta")
		return BROWN_TERRACOTTA;
	if (n == "black_terracotta")
		return BLACK_TERRACOTTA;
	if (n == "mud")
		return MUD;
	if (n == "nether_bricks")
		return NETHER_BRICK;
	// Aeroplane liveries and the jetbridge use these newer Java materials.  The
	// Luanti host does not expose every slab/stair variant, so retain each
	// palette family with its closest available base node instead of dropping it
	// through the old generic-stone fallback.
	if (n == "purpur_block")
		return PURPUR_BLOCK;
	if (n == "purpur_slab")
		return PURPUR_SLAB;
	if (n == "purpur_stairs")
		return PURPUR_STAIRS;
	if (n == "crimson_planks")
		return CRIMSON_PLANKS;
	if (n == "crimson_slab")
		return CRIMSON_SLAB;
	if (n == "crimson_stairs")
		return CRIMSON_STAIRS;
	if (n == "cherry_planks")
		return CHERRY_PLANKS;
	if (n == "cherry_slab")
		return CHERRY_SLAB;
	if (n == "cherry_stairs")
		return CHERRY_STAIRS;
	if (n == "dark_prismarine")
		return DARK_PRISMARINE;
	if (n == "dark_prismarine_slab")
		return DARK_PRISMARINE_SLAB;
	if (n == "dark_prismarine_stairs")
		return DARK_PRISMARINE_STAIRS;
	if (n == "waxed_exposed_cut_copper")
		return WAXED_EXPOSED_CUT_COPPER;
	if (n == "waxed_exposed_cut_copper_slab")
		return WAXED_EXPOSED_CUT_COPPER_SLAB;
	if (n == "waxed_exposed_cut_copper_stairs")
		return WAXED_EXPOSED_CUT_COPPER_STAIRS;
	if (n == "pale_oak_trapdoor")
		return PALE_OAK_TRAPDOOR;
	if (n == "coal_block")
		return COAL_BLOCK;
	if (n == "blackstone_slab")
		return BLACKSTONE_SLAB;
	if (n == "iron_door")
		return IRON_DOOR;
	if (n == "cut_red_sandstone")
		return SMOOTH_RED_SANDSTONE;
	if (n == "black_stained_glass")
		return BLACK_STAINED_GLASS;
	if (n == "white_stained_glass")
		return WHITE_STAINED_GLASS;
	if (n == "tinted_glass")
		return TINTED_GLASS;
	if (n == "brown_stained_glass")
		return BROWN_STAINED_GLASS;
	if (n == "cracked_polished_blackstone_bricks")
		return POLISHED_BLACKSTONE_BRICKS;
	if (n == "stone_brick_slab")
		return STONE_BRICK_SLAB;
	if (n == "smooth_stone_slab")
		return SMOOTH_STONE_SLAB;
	if (n == "stone_brick_stairs")
		return STONE_BRICK_STAIRS;
	if (n == "andesite_stairs" || n == "tuff_stairs")
		return ANDESITE_STAIRS;
	if (n == "oak_stairs")
		return OAK_STAIRS;
	if (n == "rail")
		return RAIL;
	if (n == "smooth_sandstone_stairs")
		return SMOOTH_SANDSTONE_STAIRS;
	if (n == "andesite_wall")
		return ANDESITE_WALL;
	if (n == "stone_slab")
		return STONE_BLOCK_SLAB;
	if (n == "white_carpet")
		return WHITE_CARPET;
	if (n == "anvil" || n == "chipped_anvil")
		return ANVIL;
	if (n == "birch_trapdoor")
		return BIRCH_TRAPDOOR;
	if (n == "oak_fence")
		return OAK_FENCE;
	if (n == "spruce_log")
		return SPRUCE_LOG;
	if (n == "dark_oak_log")
		return DARK_OAK_LOG;
	if (n == "cobblestone_stairs")
		return COBBLESTONE_STAIRS;
	if (n == "cobblestone_wall")
		return COBBLESTONE_WALL;
	if (n == "gray_concrete_powder")
		return GRAY_CONCRETE_POWDER;
	// Keep Rust's schematic palette coverage when the Freeminer block set does
	// not expose a dedicated slab, wall, button, or furniture node. These
	// material-preserving substitutes retain the voxel instead of treating it
	// as air; properties are still parsed and applied by the normal state path.
	if (n == "cut_sandstone_slab")
		return CUT_SANDSTONE_SLAB;
	if (n == "sandstone_slab")
		return CUT_SANDSTONE_SLAB;
	if (n == "sandstone_wall")
		return SANDSTONE_WALL;
	if (n == "diorite_wall")
		return DIORITE_WALL;
	if (n == "diorite_stairs")
		return DIORITE_STAIRS;
	if (n == "blackstone_stairs")
		return BLACKSTONE_STAIRS;
	if (n == "blackstone_wall")
		return BLACKSTONE_WALL;
	if (n == "smooth_quartz_slab")
		return SMOOTH_QUARTZ_SLAB;
	if (n == "smooth_quartz_stairs")
		return SMOOTH_QUARTZ_STAIRS;
	if (n == "polished_blackstone_stairs")
		return BLACKSTONE_STAIRS;
	if (n == "polished_blackstone_wall" || n == "polished_blackstone_brick_wall")
		return BLACKSTONE_WALL;
	if (n == "iron_trapdoor")
		return IRON_TRAPDOOR;
	if (n == "jungle_trapdoor")
		return JUNGLE_TRAPDOOR;
	if (n == "jungle_fence")
		return JUNGLE_FENCE;
	if (n == "jungle_fence_gate")
		return JUNGLE_PLANKS;
	if (n == "jungle_stairs")
		return JUNGLE_STAIRS;
	if (n == "jungle_slab")
		return JUNGLE_SLAB;
	if (n == "bamboo_stairs")
		return BAMBOO_STAIRS;
	if (n == "bamboo_slab")
		return BAMBOO_SLAB;
	if (n == "birch_fence")
		return BIRCH_FENCE;
	if (n == "birch_door")
		return BIRCH_DOOR;
	if (n == "birch_button")
		return BIRCH_BUTTON;
	if (n == "birch_fence_gate")
		return BIRCH_FENCE_GATE;
	if (n == "dark_oak_fence_gate")
		return DARK_OAK_FENCE_GATE;
	if (n == "dark_oak_button")
		return DARK_OAK_BUTTON;
	if (n == "oak_button")
		return OAK_BUTTON;
	if (n == "stone_button")
		return STONE_BUTTON;
	if (n == "acacia_button" || n == "bamboo_button" || n == "mangrove_button" ||
			n == "warped_button")
		return STONE_BUTTON;
	if (n == "birch_pressure_plate")
		return BIRCH_PRESSURE_PLATE;
	if (n == "stone_pressure_plate")
		return STONE_PRESSURE_PLATE;
	if (n == "dark_oak_pressure_plate")
		return DARK_OAK_PRESSURE_PLATE;
	if (n == "redstone_torch")
		return REDSTONE_TORCH;
	if (n == "redstone_wall_torch")
		return REDSTONE_WALL_TORCH;
	if (n == "mossy_stone_brick_wall")
		return MOSSY_STONE_BRICK_WALL;
	if (n == "mossy_cobblestone_wall")
		return MOSSY_STONE_BRICK_WALL;
	if (n == "lodestone")
		return LODESTONE;
	if (n == "end_stone_brick_wall")
		return END_STONE_BRICK_WALL;
	if (n == "end_stone_brick_slab")
		return END_STONE_BRICK_SLAB;
	if (n == "polished_deepslate_wall")
		return POLISHED_DEEPSLATE_WALL;
	if (n == "polished_deepslate_slab")
		return POLISHED_DEEPSLATE_SLAB;
	if (n == "deepslate_brick_slab")
		return POLISHED_DEEPSLATE_SLAB;
	if (n == "polished_andesite_slab")
		return POLISHED_ANDESITE_SLAB;
	if (n == "chiseled_polished_blackstone")
		return CHISELED_POLISHED_BLACKSTONE;
	if (n == "chiseled_deepslate")
		return CHISELED_DEEPSLATE;
	if (n == "reinforced_deepslate")
		return CHISELED_DEEPSLATE;
	if (n == "deepslate_tiles")
		return DEEPSLATE_TILES;
	if (n == "deepslate_tile_slab")
		return DEEPSLATE_TILE_SLAB;
	if (n == "deepslate_tile_wall")
		return DEEPSLATE_TILE_WALL;
	if (n == "deepslate_brick_wall")
		return DEEPSLATE_TILE_WALL;
	if (n == "cobblestone_slab")
		return COBBLESTONE_SLAB;
	if (n == "nether_brick_fence")
		return NETHER_BRICK_FENCE;
	if (n == "nether_brick_wall")
		return NETHER_BRICK_WALL;
	if (n == "nether_wart_block")
		return NETHER_WART_BLOCK;
	if (n == "oak_fence_gate")
		return OAK_FENCE_GATE;
	if (n == "spruce_button")
		return SPRUCE_BUTTON;
	if (n == "spruce_fence_gate")
		return SPRUCE_FENCE_GATE;
	if (n == "warped_fence_gate")
		return SPRUCE_FENCE_GATE;
	if (n == "powered_rail")
		return POWERED_RAIL;
	if (n == "andesite_slab" || n == "tuff_slab")
		return ANDESITE_SLAB;
	if (n == "cobbled_deepslate_slab")
		return COBBLED_DEEPSLATE_SLAB;
	if (n == "cobbled_deepslate_stairs")
		return COBBLED_DEEPSLATE_STAIRS;
	if (n == "dark_oak_trapdoor")
		return DARK_OAK_TRAPDOOR;
	if (n == "gray_stained_glass_pane")
		return GRAY_STAINED_GLASS_PANE;
	if (n == "light_gray_stained_glass_pane" || n == "black_stained_glass_pane")
		return GRAY_STAINED_GLASS_PANE;
	if (n == "gray_wall_banner")
		return GRAY_WALL_BANNER;
	if (n == "polished_blackstone_button")
		return POLISHED_BLACKSTONE_BUTTON;
	if (n == "polished_blackstone_pressure_plate")
		return POLISHED_BLACKSTONE_PRESSURE_PLATE;
	if (n == "red_nether_brick_slab")
		return RED_NETHER_BRICK_SLAB;
	if (n == "mangrove_slab")
		return MANGROVE_SLAB;
	if (n == "nether_brick_slab")
		return NETHER_BRICK_SLAB;
	if (n == "smooth_red_sandstone_slab")
		return SMOOTH_RED_SANDSTONE_SLAB;
	if (n == "acacia_trapdoor")
		return ACACIA_TRAPDOOR;
	if (n == "cyan_carpet")
		return CYAN_CARPET;
	if (n == "stone_stairs")
		return STONE_STAIRS;
	if (n == "mossy_cobblestone_slab")
		return MOSSY_COBBLESTONE_SLAB;
	if (n == "mossy_stone_brick_slab")
		return MOSSY_STONE_BRICK_SLAB;
	if (n == "blue_stained_glass_pane")
		return BLUE_STAINED_GLASS_PANE;
	if (n == "tripwire_hook")
		return TRIPWIRE_HOOK;
	if (n == "spruce_wall_sign")
		return SPRUCE_WALL_SIGN;
	if (n == "granite_stairs")
		return GRANITE_STAIRS;
	if (n == "acacia_stairs")
		return GRANITE_STAIRS;
	if (n == "polished_diorite_slab")
		return POLISHED_DIORITE_SLAB;
	if (n == "quartz_pillar")
		return QUARTZ_PILLAR;
	// Mirror the Rust palette entries that already have corresponding C++ block
	// definitions. The explicit substitutions above cover the remaining nodes
	// whose exact material variant is unavailable in this host.
	if (n == "tuff_wall" || n == "polished_tuff_wall" || n == "granite_wall")
		return ANDESITE_WALL;
	if (n == "barrel")
		return BARREL;
	if (n == "blackstone")
		return BLACKSTONE;
	if (n == "black_concrete_powder")
		return BLACK_CONCRETE;
	if (n == "black_wall_banner")
		return BLACK_WALL_BANNER;
	if (n == "black_wool")
		return BLACK_WOOL;
	if (n == "blast_furnace" || n == "observer")
		return BLAST_FURNACE;
	if (n == "mud_brick_wall")
		return BRICK_WALL;
	if (n == "chest")
		return CHEST;
	if (n == "chiseled_quartz_block")
		return CHISELED_QUARTZ_BLOCK;
	if (n == "chiseled_stone_bricks")
		return CHISELED_STONE_BRICKS;
	if (n == "clay")
		return CLAY;
	if (n == "coarse_dirt")
		return COARSE_DIRT;
	if (n == "cobbled_deepslate")
		return COBBLED_DEEPSLATE;
	if (n == "composter")
		return COMPOSTER;
	if (n == "cracked_stone_bricks")
		return CRACKED_STONE_BRICKS;
	if (n == "crafting_table")
		return CRAFTING_TABLE;
	if (n == "cyan_concrete")
		return CYAN_CONCRETE;
	if (n == "cyan_terracotta")
		return CYAN_TERRACOTTA;
	if (n == "cyan_wool")
		return CYAN_WOOL;
	if (n == "dark_oak_fence")
		return DARK_OAK_FENCE;
	if (n == "dark_oak_slab")
		return DARK_OAK_SLAB;
	if (n == "dark_oak_stairs")
		return DARK_OAK_STAIRS;
	if (n == "dispenser")
		return DISPENSER;
	if (n == "flower_pot")
		return EMPTY_FLOWER_POT;
	if (n == "end_rod" || n == "light_gray_candle" || n == "gray_candle")
		return END_ROD;
	if (n == "end_stone_bricks")
		return END_STONE_BRICKS;
	if (n == "potted_oxeye_daisy" || n == "potted_azalea_bush" ||
			n == "potted_flowering_azalea_bush")
		return FLOWER_POT;
	if (n == "potted_allium" || n == "potted_cornflower")
		return FLOWER_POT;
	if (n == "furnace")
		return FURNACE;
	if (n == "glass_pane" || n == "white_stained_glass_pane")
		return GLASS_PANE;
	if (n == "grass" || n == "short_grass" || n == "tall_grass")
		return GRASS;
	if (n == "gravel")
		return GRAVEL;
	if (n == "gray_wool")
		return GRAY_WOOL;
	if (n == "green_carpet")
		return GREEN_CARPET;
	if (n == "grindstone")
		return GRINDSTONE;
	if (n == "hopper")
		return HOPPER;
	if (n == "ladder")
		return LADDER;
	if (n == "lantern")
		return LANTERN;
	if (n == "lever")
		return LEVER;
	if (n == "lightning_rod")
		return LIGHTNING_ROD;
	if (n == "light_blue_carpet" || n == "blue_carpet")
		return LIGHT_BLUE_CARPET;
	if (n == "light_gray_carpet" || n == "gray_carpet")
		return LIGHT_GRAY_CARPET;
	if (n == "light_gray_wool")
		return LIGHT_GRAY_CONCRETE;
	if (n == "mossy_cobblestone")
		return MOSSY_COBBLESTONE;
	if (n == "mossy_cobblestone_stairs")
		return MOSSY_COBBLESTONE_STAIRS;
	if (n == "mossy_stone_bricks")
		return MOSSY_STONE_BRICKS;
	if (n == "mossy_stone_brick_stairs")
		return MOSSY_STONE_BRICK_STAIRS;
	if (n == "netherite_block")
		return NETHERITE_BLOCK;
	if (n == "nether_brick_stairs")
		return NETHER_BRICK_STAIRS;
	if (n == "oak_door")
		return OAK_DOOR;
	if (n == "oak_pressure_plate")
		return OAK_PRESSURE_PLATE;
	if (n == "oak_slab")
		return OAK_SLAB;
	if (n == "oak_trapdoor")
		return OAK_TRAPDOOR;
	if (n == "orange_concrete")
		return ORANGE_CONCRETE;
	if (n == "podzol")
		return PODZOL;
	if (n == "polished_tuff")
		return POLISHED_ANDESITE;
	if (n == "polished_andesite_stairs")
		return POLISHED_ANDESITE_STAIRS;
	if (n == "polished_basalt")
		return POLISHED_BASALT;
	if (n == "bedrock")
		return POLISHED_BLACKSTONE;
	if (n == "polished_blackstone_bricks")
		return POLISHED_BLACKSTONE_BRICKS;
	if (n == "polished_blackstone_slab")
		return POLISHED_BLACKSTONE_SLAB;
	if (n == "polished_deepslate")
		return POLISHED_DEEPSLATE;
	if (n == "polished_deepslate_stairs")
		return POLISHED_DEEPSLATE_STAIRS;
	if (n == "polished_diorite")
		return POLISHED_DIORITE;
	if (n == "polished_diorite_stairs")
		return POLISHED_DIORITE_STAIRS;
	if (n == "prismarine")
		return PRISMARINE;
	if (n == "quartz_bricks")
		return QUARTZ_BRICKS;
	if (n == "quartz_slab")
		return QUARTZ_SLAB_TOP;
	if (n == "quartz_stairs")
		return QUARTZ_STAIRS;
	if (n == "pink_concrete")
		return RED_CONCRETE;
	if (n == "poppy" || n == "red_tulip")
		return RED_FLOWER;
	if (n == "red_nether_brick_stairs")
		return RED_NETHER_BRICK_STAIRS;
	if (n == "scaffolding")
		return SCAFFOLDING;
	if (n == "beacon")
		return SEA_LANTERN;
	if (n == "sea_pickle")
		return SEA_PICKLE;
	if (n == "smoker")
		return SMOKER;
	if (n == "smooth_quartz")
		return SMOOTH_QUARTZ;
	if (n == "smooth_red_sandstone")
		return SMOOTH_RED_SANDSTONE;
	if (n == "cut_sandstone")
		return CUT_SANDSTONE;
	if (n == "sandstone_stairs")
		return SMOOTH_SANDSTONE_STAIRS;
	if (n == "snow_block")
		return SNOW_BLOCK;
	if (n == "snow")
		return SNOW_LAYER;
	if (n == "soul_lantern")
		return SOUL_LANTERN;
	if (n == "spruce_fence")
		return SPRUCE_FENCE;
	if (n == "spruce_slab")
		return SPRUCE_SLAB;
	if (n == "spruce_stairs")
		return SPRUCE_STAIRS;
	if (n == "spruce_trapdoor")
		return SPRUCE_TRAPDOOR;
	if (n == "stone_brick_wall")
		return STONE_BRICK_WALL;
	if (n == "tuff")
		return TUFF;
	if (n == "warped_slab")
		return WARPED_SLAB;
	if (n == "warped_stairs")
		return WARPED_STAIRS;
	if (n == "warped_trapdoor")
		return WARPED_TRAPDOOR;
	if (n == "dandelion")
		return YELLOW_FLOWER;
	if (n == "yellow_terracotta")
		return YELLOW_TERRACOTTA;
	// Rust's map_structure_block returns None for unmodelled palette entries;
	// do not invent stone geometry for unsupported blocks.
	return AIR;
}

namespace
{
std::string rotate_direction(const std::string &direction, unsigned rotation)
{
	static constexpr const char *order[] = {"north", "east", "south", "west"};
	for (unsigned i = 0; i < 4; ++i)
		if (direction == order[i])
			return order[(i + rotation) & 3];
	// Match Rust's rotate_dir: vertical facings are invariant, and an
	// unrecognized direction falls back to north rather than leaking an
	// unsupported value into the backend block state.
	return direction == "up" || direction == "down" ? direction : "north";
}
std::string rotate_rail_shape(const std::string &shape, unsigned rotation)
{
	if ((shape == "north_south" || shape == "east_west") && (rotation & 1))
		return shape == "north_south" ? "east_west" : "north_south";
	if (shape.starts_with("ascending_"))
		return "ascending_" + rotate_direction(shape.substr(10), rotation);
	if (shape == "north_east" || shape == "north_west" || shape == "south_east" ||
			shape == "south_west") {
		const auto split = shape.find('_');
		auto a = rotate_direction(shape.substr(0, split), rotation);
		auto b = rotate_direction(shape.substr(split + 1), rotation);
		return (a == "north" || a == "south") ? a + "_" + b : b + "_" + a;
	}
	return shape;
}
std::unordered_map<std::string, std::string> rotated_properties_impl(
		const std::unordered_map<std::string, std::string> &input, unsigned rotation,
		bool sixteenths = false)
{
	std::unordered_map<std::string, std::string> output;
	for (const auto &[key, value] : input) {
		if (key == "north" || key == "east" || key == "south" || key == "west")
			output.emplace(rotate_direction(key, rotation), value);
		else if (key == "facing")
			output.emplace(key, rotate_direction(value, rotation));
		else if (key == "shape")
			output.emplace(key, rotate_rail_shape(value, rotation));
		else if (sixteenths && key == "rotation") {
			unsigned turn = 0;
			const auto [end, error] =
					std::from_chars(value.data(), value.data() + value.size(), turn);
			if (error == std::errc{} && end == value.data() + value.size() && turn < 16)
				output.emplace(key, std::to_string((turn + 4 * (rotation & 3u)) % 16));
			else
				output.emplace(key, value);
		} else if (key == "axis" && (rotation & 1))
			output.emplace(key, value == "x" ? "z" : value == "z" ? "x" : value);
		else
			output.emplace(key, value);
	}
	return output;
}
}

std::unordered_map<std::string, std::string> rotate_schem_properties(
		const std::unordered_map<std::string, std::string> &input, unsigned rotation)
{
	return rotated_properties_impl(input, rotation);
}

std::unordered_map<std::string, std::string> rotate_drawing_schem_properties(
		const std::unordered_map<std::string, std::string> &input, unsigned rotation)
{
	return rotated_properties_impl(input, rotation, true);
}

BlockWithProperties resolve_schem_block_with_properties(const std::string &name)
{
	return BlockWithProperties{resolve_schem_block(name), parse_schem_properties(name)};
}

bool place_schem_document_yaw(world_editor::WorldEditor &editor,
		const SchemDocument &document, int base_x, int base_y, int base_z,
		double yaw_degrees, double pitch_degrees)
{
	if (document.width <= 0 || document.length <= 0 ||
			(document.voxels.empty() && document.entities.empty()))
		return false;
	const double quarter = yaw_degrees / 90.0;
	const auto quarter_turn = std::llround(quarter);
	const unsigned state_rotation = static_cast<unsigned>((quarter_turn % 4 + 4) % 4);
	double sine, cosine;
	if (std::abs(quarter - double(quarter_turn)) < 1e-9) {
		switch ((quarter_turn % 4 + 4) % 4) {
		case 0:
			sine = 0;
			cosine = 1;
			break;
		case 1:
			sine = 1;
			cosine = 0;
			break;
		case 2:
			sine = 0;
			cosine = -1;
			break;
		default:
			sine = -1;
			cosine = 0;
			break;
		}
	} else {
		sine = std::sin(yaw_degrees * M_PI / 180.0);
		cosine = std::cos(yaw_degrees * M_PI / 180.0);
	}
	const double cx = double(document.width) * .5, cz = double(document.length) * .5;
	const auto pitch_lift = [&](int z) {
		if (pitch_degrees == 0.0)
			return 0;
		return int(std::lround((double(document.length - 1) * .5 - z) *
							   std::tan(pitch_degrees * M_PI / 180.0)));
	};
	int lift_floor = std::numeric_limits<int>::max();
	for (const auto &voxel : document.voxels)
		lift_floor = std::min(lift_floor, voxel.y + pitch_lift(voxel.z));
	if (lift_floor == std::numeric_limits<int>::max())
		lift_floor = 0;
	std::map<std::pair<int, int>, std::vector<const SchemVoxel *>> columns;
	std::unordered_map<const SchemProperties *, std::shared_ptr<const SchemProperties>>
			rotated_properties;
	for (const auto &voxel : document.voxels)
		columns[{voxel.x, voxel.z}].push_back(&voxel);
	int min_x = std::numeric_limits<int>::max(), max_x = std::numeric_limits<int>::min();
	int min_z = std::numeric_limits<int>::max(), max_z = std::numeric_limits<int>::min();
	const std::vector<Block> replace_all;
	bool placed = false;
	if (!document.voxels.empty()) {
		for (const auto &[mx, mz] : {std::pair{0.0, 0.0}, {double(document.width), 0.0},
					 {0.0, double(document.length)},
					 {double(document.width), double(document.length)}}) {
			const double dx = mx - cx, dz = mz - cz;
			const double wx = base_x + dx * cosine - dz * sine;
			const double wz = base_z + dx * sine + dz * cosine;
			min_x = std::min(min_x, int(std::floor(wx)));
			max_x = std::max(max_x, int(std::ceil(wx)));
			min_z = std::min(min_z, int(std::floor(wz)));
			max_z = std::max(max_z, int(std::ceil(wz)));
		}
	}
	if (!document.voxels.empty()) {
		for (int wz = min_z; wz <= max_z; ++wz)
			for (int wx = min_x; wx <= max_x; ++wx) {
				const double dx = wx - base_x, dz = wz - base_z;
				const int mx = int(std::floor(cx + dx * cosine + dz * sine));
				const int mz = int(std::floor(cz - dx * sine + dz * cosine));
				auto column = columns.find({mx, mz});
				if (column == columns.end())
					continue;
				const int lift = pitch_lift(mz) - lift_floor;
				for (const auto *voxel : column->second) {
					// State has no arbitrary-angle representation. Snap it to the
					// nearest cardinal while preserving the hull's true free yaw.
					BlockWithProperties block{voxel->resolved_block,
							properties_for_rotation(
									*voxel, state_rotation, rotated_properties)};
					if (block.block == block_definitions::AIR)
						continue;
					editor.set_block_with_properties_absolute(std::move(block), wx,
							base_y + voxel->y + lift, wz, nullptr, &replace_all);
					placed = true;
				}
			}
	}
	for (const auto &entity : document.entities) {
		int entity_dx, entity_dz;
		if (std::abs(quarter - double(quarter_turn)) < 1e-9) {
			// Use the exact cell permutation for quarter-turns, including the
			// asymmetric center cell of odd-sized schematics.
			const auto rotate_cell = [&](int x, int z) {
				switch (state_rotation) {
				case 1:
					return std::pair{document.length - 1 - z, x};
				case 2:
					return std::pair{document.width - 1 - x, document.length - 1 - z};
				case 3:
					return std::pair{z, document.width - 1 - x};
				default:
					return std::pair{x, z};
				}
			};
			const auto [rotated_x, rotated_z] = rotate_cell(entity.x, entity.z);
			const auto [anchor_x, anchor_z] =
					rotate_cell(document.width / 2, document.length / 2);
			entity_dx = rotated_x - anchor_x;
			entity_dz = rotated_z - anchor_z;
		} else {
			// Keep free-yaw entities on the same centered destination lattice as
			// the sampled voxel columns.
			const double dx = entity.x - document.width / 2;
			const double dz = entity.z - document.length / 2;
			entity_dx = static_cast<int>(std::lround(dx * cosine - dz * sine));
			entity_dz = static_cast<int>(std::lround(dx * sine + dz * cosine));
		}
		const int wx = base_x + entity_dx;
		const int wz = base_z + entity_dz;
		const int wy = base_y + entity.y + pitch_lift(entity.z) - lift_floor;
		place_native_entity(editor, wx, wy, wz, entity);
		placed = true;
	}
	return placed;
}

bool place_schem_file(world_editor::WorldEditor &editor,
		const std::filesystem::path &file, int ox, int oy, int oz)
{
	std::shared_ptr<const SchemDocument> cached;
	try {
		cached = load_schem_cached(file);
	} catch (...) {
		return false;
	}
	const auto &doc = *cached;
	const std::vector<Block> replace_all;
	for (const auto &v : doc.voxels) {
		BlockWithProperties block{v.resolved_block, v.properties};
		if (block.block == block_definitions::AIR)
			continue;
		editor.set_block_with_properties_absolute(std::move(block),
				ox + doc.offset_x + v.x, oy + doc.offset_y + v.y, oz + doc.offset_z + v.z,
				nullptr, &replace_all);
	}
	for (const auto &e : doc.entities)
		place_native_entity(editor, ox + doc.offset_x + e.x, oy + doc.offset_y + e.y,
				oz + doc.offset_z + e.z, e);
	return true;
}

bool place_schem_file_rotated(world_editor::WorldEditor &editor,
		const std::filesystem::path &file, int ox, int oy, int oz, unsigned rotation,
		const Block *ground)
{
	std::shared_ptr<const SchemDocument> cached;
	try {
		cached = load_schem_cached(file);
	} catch (...) {
		return false;
	}
	const auto &doc = *cached;
	const std::vector<Block> replace_all;
	std::unordered_map<const SchemProperties *, std::shared_ptr<const SchemProperties>>
			rotated_properties;
	for (const auto &v : doc.voxels) {
		BlockWithProperties b{v.resolved_block,
				properties_for_rotation(v, rotation, rotated_properties)};
		if (b.block == block_definitions::AIR)
			continue;
		int x = v.x + doc.offset_x, z = v.z + doc.offset_z;
		switch (rotation & 3) {
		case 1:
			std::swap(x, z);
			x = -x;
			break;
		case 2:
			x = -x;
			z = -z;
			break;
		case 3:
			std::swap(x, z);
			z = -z;
			break;
		}
		const int wx = ox + x, wy = oy + doc.offset_y + v.y, wz = oz + z;
		editor.set_block_with_properties_absolute(
				std::move(b), wx, wy, wz, nullptr, &replace_all);
		// Rust's place_structure optionally force-fills the terrain immediately
		// below each schematic column (used by bundled playgrounds).
		if (ground)
			editor.set_block_absolute(*ground, wx, wy - 1, wz, nullptr, &replace_all);
	}
	for (const auto &e : doc.entities) {
		int x = e.x + doc.offset_x, z = e.z + doc.offset_z;
		switch (rotation & 3) {
		case 1:
			std::swap(x, z);
			x = -x;
			break;
		case 2:
			x = -x;
			z = -z;
			break;
		case 3:
			std::swap(x, z);
			z = -z;
			break;
		}
		place_native_entity(editor, ox + x, oy + doc.offset_y + e.y, oz + z, e);
	}
	return true;
}

bool place_schem_file_anchored(world_editor::WorldEditor &editor,
		const std::filesystem::path &file, int ox, int oy, int oz, unsigned rotation,
		SchemAnchor anchor)
{
	std::shared_ptr<const SchemDocument> cached;
	SchemDocument doc;
	try {
		cached = load_schem_cached(file);
		doc = *cached;
	} catch (...) {
		return false;
	}
	if (anchor == SchemAnchor::Centered) {
		doc.offset_x -= doc.width / 2;
		doc.offset_z -= doc.length / 2;
	} else if (anchor == SchemAnchor::BaseCentroid) {
		long long sx = 0, sz = 0;
		std::size_t n = 0;
		for (const auto &v : doc.voxels)
			if (v.y == 0) {
				sx += v.x;
				sz += v.z;
				++n;
			}
		if (n) {
			doc.offset_x -= int(sx / static_cast<long long>(n));
			doc.offset_z -= int(sz / static_cast<long long>(n));
		}
	}
	const std::vector<Block> replace_all;
	std::unordered_map<const SchemProperties *, std::shared_ptr<const SchemProperties>>
			rotated_properties;
	for (const auto &v : doc.voxels) {
		BlockWithProperties b{v.resolved_block,
				properties_for_rotation(v, rotation, rotated_properties)};
		if (b.block == block_definitions::AIR)
			continue;
		int x = v.x + doc.offset_x, z = v.z + doc.offset_z;
		switch (rotation & 3) {
		case 1:
			std::swap(x, z);
			x = -x;
			break;
		case 2:
			x = -x;
			z = -z;
			break;
		case 3:
			std::swap(x, z);
			z = -z;
			break;
		}
		editor.set_block_with_properties_absolute(std::move(b), ox + x,
				oy + doc.offset_y + v.y, oz + z, nullptr, &replace_all);
	}
	for (const auto &e : doc.entities) {
		int x = e.x + doc.offset_x, z = e.z + doc.offset_z;
		switch (rotation & 3) {
		case 1:
			std::swap(x, z);
			x = -x;
			break;
		case 2:
			x = -x;
			z = -z;
			break;
		case 3:
			std::swap(x, z);
			z = -z;
			break;
		}
		place_native_entity(editor, ox + x, oy + doc.offset_y + e.y, oz + z, e);
	}
	return true;
}

bool place_named_schem(world_editor::WorldEditor &editor, const std::string &name, int ox,
		int oy, int oz, unsigned rotation, const Block *ground)
{
	const auto configured =
			editor.get_schematic_asset_root().empty()
					? assets::path(
							  std::filesystem::path("structures") / (name + ".schem"))
					: editor.get_schematic_asset_root() / (name + ".schem");
	if (std::filesystem::is_regular_file(configured))
		return place_schem_file_rotated(editor, configured, ox, oy, oz, rotation, ground);
	return false;
}
}
