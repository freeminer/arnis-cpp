#include "laz_decoder.h"

#include <algorithm>
#include <array>
#include <bit>
#include <cstdint>
#include <cstring>
#include <exception>
#include <istream>
#include <limits>
#include <streambuf>

#ifdef ARNIS_WITH_LASZIP
#include <laszip_api.h>
#endif

namespace arnis::survey::laz_decoder
{
#ifdef ARNIS_WITH_LASZIP
namespace
{
class Reader
{
public:
	Reader()
	{
		if (laszip_create(&pointer_) != 0)
			pointer_ = nullptr;
	}
	~Reader()
	{
		if (pointer_) {
			if (opened_)
				laszip_close_reader(pointer_);
			laszip_destroy(pointer_);
		}
	}
	Reader(const Reader &) = delete;
	Reader &operator=(const Reader &) = delete;

	laszip_POINTER get() const { return pointer_; }
	void set_opened() { opened_ = true; }
	std::string error(const std::string &operation) const
	{
		laszip_CHAR *message = nullptr;
		if (pointer_ && laszip_get_error(pointer_, &message) == 0 && message)
			return operation + ": " + message;
		return operation;
	}

private:
	laszip_POINTER pointer_ = nullptr;
	bool opened_ = false;
};

class SpanStreamBuf final : public std::streambuf
{
public:
	explicit SpanStreamBuf(std::span<const std::uint8_t> bytes) : size_(bytes.size())
	{
		auto *begin = const_cast<char *>(reinterpret_cast<const char *>(bytes.data()));
		setg(begin, begin, begin + size_);
	}

protected:
	pos_type seekoff(off_type offset, std::ios_base::seekdir direction,
			std::ios_base::openmode mode) override
	{
		if (!(mode & std::ios_base::in))
			return pos_type(off_type(-1));
		const auto current = static_cast<off_type>(gptr() - eback());
		const auto end = static_cast<off_type>(size_);
		off_type base = 0;
		if (direction == std::ios_base::cur)
			base = current;
		else if (direction == std::ios_base::end)
			base = end;
		if ((offset < 0 &&
					(offset == std::numeric_limits<off_type>::min() || base < -offset)) ||
				(offset > 0 && base > end - offset))
			return pos_type(off_type(-1));
		const auto target = base + offset;
		if (target < 0 || target > end)
			return pos_type(off_type(-1));
		setg(eback(), eback() + target, egptr());
		return pos_type(target);
	}

	pos_type seekpos(pos_type position, std::ios_base::openmode mode) override
	{
		return seekoff(static_cast<off_type>(position), std::ios_base::beg, mode);
	}

private:
	std::size_t size_;
};

void put_u16(std::uint8_t *out, std::uint16_t value)
{
	out[0] = static_cast<std::uint8_t>(value);
	out[1] = static_cast<std::uint8_t>(value >> 8);
}

void put_u32(std::uint8_t *out, std::uint32_t value)
{
	for (unsigned i = 0; i < 4; ++i)
		out[i] = static_cast<std::uint8_t>(value >> (i * 8));
}

void put_u64(std::uint8_t *out, std::uint64_t value)
{
	for (unsigned i = 0; i < 8; ++i)
		out[i] = static_cast<std::uint8_t>(value >> (i * 8));
}

void put_i32(std::uint8_t *out, std::int32_t value)
{
	const auto bits = static_cast<std::uint32_t>(value);
	for (unsigned i = 0; i < 4; ++i)
		out[i] = static_cast<std::uint8_t>(bits >> (i * 8));
}

template <typename Open>
std::optional<std::string> decode(Open &&open, const Visit &visit)
{
	Reader reader;
	if (!reader.get())
		return "LASzip could not create a reader";
	laszip_BOOL compressed = 0;
	if (open(reader.get(), &compressed) != 0)
		return reader.error("LASzip could not open the point stream");
	reader.set_opened();
	if (!compressed)
		return "point stream is not compressed";
	laszip_header_struct *header = nullptr;
	laszip_point_struct *point = nullptr;
	if (laszip_get_header_pointer(reader.get(), &header) != 0 || !header ||
			laszip_get_point_pointer(reader.get(), &point) != 0 || !point)
		return reader.error("LASzip could not read the point layout");
	copc::PointLayout layout;
	layout.format = static_cast<std::uint8_t>(header->point_data_format & 0x3f);
	layout.record_len = header->point_data_record_length;
	layout.scale = {
			header->x_scale_factor, header->y_scale_factor, header->z_scale_factor};
	layout.offset = {header->x_offset, header->y_offset, header->z_offset};
	if (const auto error = layout.check())
		return *error;
	if (layout.record_len < 17)
		return "LAS point record is too short for survey fields";
	if (laszip_decompress_selective(
				reader.get(), laszip_DECOMPRESS_SELECTIVE_Z |
									  laszip_DECOMPRESS_SELECTIVE_CLASSIFICATION |
									  laszip_DECOMPRESS_SELECTIVE_INTENSITY) != 0)
		return reader.error("LASzip could not select survey fields");
	laszip_I64 point_count = 0;
	if (laszip_get_point_count(reader.get(), &point_count) != 0 || point_count < 0)
		return reader.error("LASzip could not get point count");
	std::vector<std::uint8_t> record(layout.record_len);
	const bool extended = layout.format >= 6;
	for (laszip_I64 i = 0; i < point_count; ++i) {
		if (laszip_read_point(reader.get()) != 0)
			return reader.error(
					"LASzip point decoding failed at record " + std::to_string(i));
		std::fill(record.begin(), record.end(), 0);
		put_i32(record.data(), point->X);
		put_i32(record.data() + 4, point->Y);
		put_i32(record.data() + 8, point->Z);
		put_u16(record.data() + 12, point->intensity);
		if (extended) {
			record[14] = static_cast<std::uint8_t>(
					(point->extended_return_number & 0x0f) |
					((point->extended_number_of_returns & 0x0f) << 4));
			record[16] = point->extended_classification;
		} else {
			record[14] =
					static_cast<std::uint8_t>((point->return_number & 0x07) |
											  ((point->number_of_returns & 0x07) << 3));
			record[15] = point->classification & 0x1f;
		}
		try {
			visit(layout, record);
		} catch (const std::exception &error) {
			return std::string("survey point visitor failed: ") + error.what();
		} catch (...) {
			return "survey point visitor failed";
		}
	}
	return std::nullopt;
}
} // namespace

std::optional<std::string> decode_file(
		const std::filesystem::path &path, const Visit &visit)
{
	const auto name = path.string();
	return decode(
			[&](laszip_POINTER reader, laszip_BOOL *compressed) {
				return laszip_open_reader(reader, name.c_str(), compressed);
			},
			visit);
}

std::optional<std::string> decode_bytes(
		std::span<const std::uint8_t> bytes, const Visit &visit)
{
	if (bytes.empty())
		return "empty point stream";
	SpanStreamBuf buffer(bytes);
	std::istream stream(&buffer);
	return decode(
			[&](laszip_POINTER reader, laszip_BOOL *compressed) {
				return laszip_open_reader_stream(reader, stream, compressed);
			},
			visit);
}

std::optional<std::string> decode_copc_chunk(const copc::Header &source,
		std::span<const std::uint8_t> chunk, std::uint64_t point_count,
		const Visit &visit)
{
	if (chunk.empty() || point_count == 0)
		return "empty COPC point chunk";
	if (source.laz_vlr.size() < 34 || source.laz_vlr.size() > 65535)
		return "invalid LASzip VLR in COPC header";
	if (point_count > std::numeric_limits<std::uint32_t>::max())
		return "COPC point chunk exceeds LASzip's point-count limit";
	if (source.layout.format < 6 || source.layout.format > 10 ||
			source.layout.record_len > std::numeric_limits<std::uint16_t>::max())
		return "unsupported COPC point layout";
	constexpr std::size_t LAS_HEADER_SIZE = 375;
	constexpr std::size_t VLR_HEADER_SIZE = 54;
	const auto point_offset = LAS_HEADER_SIZE + VLR_HEADER_SIZE + source.laz_vlr.size();
	if (point_offset > std::numeric_limits<std::uint32_t>::max() ||
			chunk.size() > std::numeric_limits<std::size_t>::max() - point_offset - 8)
		return "COPC chunk is too large for an in-memory LAS stream";
	std::vector<std::uint8_t> stream(point_offset + 8 + chunk.size(), 0);
	auto *header = stream.data();
	std::memcpy(header, "LASF", 4);
	header[24] = 1;
	header[25] = 4;
	put_u16(header + 94, LAS_HEADER_SIZE);
	put_u32(header + 96, static_cast<std::uint32_t>(point_offset));
	put_u32(header + 100, 1);
	header[104] = static_cast<std::uint8_t>(0x80U | source.layout.format);
	put_u16(header + 105, static_cast<std::uint16_t>(source.layout.record_len));
	put_u32(header + 107, point_count <= std::numeric_limits<std::uint32_t>::max()
								  ? static_cast<std::uint32_t>(point_count)
								  : 0);
	for (std::size_t axis = 0; axis < 3; ++axis) {
		put_u64(header + 131 + axis * 8,
				std::bit_cast<std::uint64_t>(source.layout.scale[axis]));
		put_u64(header + 155 + axis * 8,
				std::bit_cast<std::uint64_t>(source.layout.offset[axis]));
	}
	put_u64(header + 247, point_count);
	auto *vlr = header + LAS_HEADER_SIZE;
	std::memcpy(vlr + 2, "laszip encoded", 14);
	put_u16(vlr + 18, 22204);
	put_u16(vlr + 20, static_cast<std::uint16_t>(source.laz_vlr.size()));
	std::memcpy(vlr + VLR_HEADER_SIZE, source.laz_vlr.data(), source.laz_vlr.size());
	// One COPC node is exactly one layered chunk. Set its advertised chunk size
	// to the node count so LASzip accepts the missing whole-file chunk table.
	put_u32(vlr + VLR_HEADER_SIZE + 12, static_cast<std::uint32_t>(point_count));
	// Mark the chunk table as the interrupted-table sentinel expected by
	// LASzip: its placeholder points back to itself, and its fixed chunk size
	// below lets the reader accept the one available chunk.
	put_u64(stream.data() + point_offset, point_offset);
	std::memcpy(stream.data() + point_offset + 8, chunk.data(), chunk.size());
	return decode_bytes(stream, visit);
}

bool available()
{
	return true;
}
#else
std::optional<std::string> decode_file(const std::filesystem::path &, const Visit &)
{
	return "LASzip support is not available in this build";
}

std::optional<std::string> decode_bytes(std::span<const std::uint8_t>, const Visit &)
{
	return "LASzip support is not available in this build";
}

std::optional<std::string> decode_copc_chunk(
		const copc::Header &, std::span<const std::uint8_t>, std::uint64_t, const Visit &)
{
	return "LASzip support is not available in this build";
}

bool available()
{
	return false;
}
#endif
} // namespace arnis::survey::laz_decoder
