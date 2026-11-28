// SPDX-License-Identifier: MIT
#pragma once
#include <apexcloud/core/cloud.hpp>
#include <bit>
#include <cstdint>
#include <cstring>
#include <limits>
#include <map>
#include <span>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <vector>

namespace apexcloud {
/// Original ApexCloud format, version 1 (not a standardized interchange codec):
///   "APXC" | version byte=1 | IEEE scalar width byte (4 or 8)
///   ULEB128 point count | ULEB128 channel count
///   per channel: ULEB128 name byte count | raw name bytes | ULEB128 rows
///   scalar streams: XYZ rows, then each channel's rows, in metadata order
///   uint32 CRC-32/ISO-HDLC, little endian, over every preceding byte.
/// Each stream contains N canonical unsigned LEB128 integers, encoding the XOR
/// of the current IEEE bit pattern and its predecessor (initial predecessor 0).
/// Attribute names are raw std::string bytes; empty names and embedded NULs work.
/// All coordinates/channels are lossless, including signed zero and NaN payloads.
/// CRC detects accidental corruption; it is not an authentication mechanism.
namespace compression_detail {
inline void append_integer(std::vector<std::uint8_t>& out, std::uint64_t value) {
  do {
    const auto byte = static_cast<std::uint8_t>(value & 0x7fU);
    value >>= 7;
    out.push_back(static_cast<std::uint8_t>(byte | (value ? 0x80U : 0)));
  } while (value);
}
inline std::uint32_t crc32(std::span<const std::uint8_t> bytes) {
  std::uint32_t crc = 0xffffffffU;
  for (const auto byte : bytes) {
    crc ^= byte;
    for (int bit = 0; bit < 8; ++bit)
      crc = (crc >> 1) ^ ((crc & 1U) ? 0xedb88320U : 0U);
  }
  return ~crc;
}
class Reader {
 public:
  explicit Reader(std::span<const std::uint8_t> bytes) : bytes_(bytes) {}
  [[nodiscard]] std::size_t remaining() const { return bytes_.size() - position_; }
  std::uint8_t byte() {
    if (!remaining()) throw std::invalid_argument("truncated compressed cloud");
    return bytes_[position_++];
  }
  std::uint64_t integer() {
    std::uint64_t result = 0;
    for (unsigned group = 0; group < 10; ++group) {
      const auto next = byte();
      if (group == 9 && (next & 0xfeU)) throw std::invalid_argument("compressed integer overflow");
      result |= static_cast<std::uint64_t>(next & 0x7fU) << (group * 7);
      if (!(next & 0x80U)) {
        if (group && next == 0) throw std::invalid_argument("noncanonical compressed integer");
        return result;
      }
    }
    throw std::invalid_argument("unterminated compressed integer");
  }
  std::string name(std::uint64_t length) {
    if (length > remaining()) throw std::invalid_argument("truncated attribute name");
    std::string result(reinterpret_cast<const char*>(bytes_.data() + position_), static_cast<std::size_t>(length));
    position_ += static_cast<std::size_t>(length);
    return result;
  }
 private:
  std::span<const std::uint8_t> bytes_;
  std::size_t position_ = 0;
};
template <typename Scalar>
using Bits = std::conditional_t<sizeof(Scalar) == 4, std::uint32_t, std::uint64_t>;
template <typename Scalar>
constexpr void scalar_contract() {
  static_assert(std::is_same_v<Scalar, float> || std::is_same_v<Scalar, double>, "compression supports float/double");
  static_assert(std::numeric_limits<Scalar>::is_iec559 && (sizeof(Scalar) == 4 || sizeof(Scalar) == 8), "IEEE binary32/binary64 required");
}
template <typename Scalar, class Matrix>
void encode_rows(std::vector<std::uint8_t>& out, const Matrix& matrix) {
  if (matrix.cols() == 0) return;
  for (Eigen::Index row = 0; row < matrix.rows(); ++row) {
    Bits<Scalar> previous = 0;
    for (Eigen::Index col = 0; col < matrix.cols(); ++col) {
      const auto bits = std::bit_cast<Bits<Scalar>>(matrix(row, col));
      append_integer(out, bits ^ previous);
      previous = bits;
    }
  }
}
template <typename Scalar, class Matrix>
void decode_rows(Reader& reader, Matrix& matrix) {
  if (matrix.cols() == 0) return;
  for (Eigen::Index row = 0; row < matrix.rows(); ++row) {
    Bits<Scalar> previous = 0;
    for (Eigen::Index col = 0; col < matrix.cols(); ++col) {
      const auto encoded = reader.integer();
      if (encoded > (std::numeric_limits<Bits<Scalar>>::max)())
        throw std::invalid_argument("compressed scalar exceeds declared width");
      previous ^= static_cast<Bits<Scalar>>(encoded);
      // Write object representation directly; never evaluate a NaN arithmetically.
      std::memcpy(&matrix(row, col), &previous, sizeof(Scalar));
    }
  }
}
inline std::size_t checked_size(std::uint64_t value) {
  if (value > (std::numeric_limits<std::size_t>::max)() ||
      value > static_cast<std::uint64_t>((std::numeric_limits<Eigen::Index>::max)()))
    throw std::invalid_argument("compressed dimension exceeds platform limits");
  return static_cast<std::size_t>(value);
}
}

template <typename Scalar>
[[nodiscard]] std::vector<std::uint8_t> compress(const PointCloud<Scalar>& cloud) {
  compression_detail::scalar_contract<Scalar>();
  cloud.validate();
  std::vector<std::uint8_t> out{'A', 'P', 'X', 'C', 1, static_cast<std::uint8_t>(sizeof(Scalar))};
  compression_detail::append_integer(out, cloud.size());
  compression_detail::append_integer(out, cloud.attributes.size());
  for (const auto& [name, channel] : cloud.attributes) {
    compression_detail::append_integer(out, name.size());
    out.insert(out.end(), name.begin(), name.end());
    compression_detail::append_integer(out, static_cast<std::uint64_t>(channel.rows()));
  }
  compression_detail::encode_rows<Scalar>(out, cloud.points);
  for (const auto& [name, channel] : cloud.attributes) {
    (void)name;
    compression_detail::encode_rows<Scalar>(out, channel);
  }
  const auto crc = compression_detail::crc32(out);
  for (unsigned shift = 0; shift < 32; shift += 8) out.push_back(static_cast<std::uint8_t>(crc >> shift));
  return out;
}

/// Rejects unsupported versions/types, malformed metadata/integers, truncation,
/// trailing bytes and bad CRC. Before allocating point/channel matrices, total
/// scalar count is bounded by remaining encoded bytes (at least one byte per
/// scalar). Thus decoded scalar payload is at most sizeof(Scalar)*input bytes.
/// Metadata allocations are likewise bounded by encoded name/channel counts.
/// Data is untrusted but valid very large inputs can still exhaust system RAM.
template <typename Scalar = float>
[[nodiscard]] PointCloud<Scalar> decompress(std::span<const std::uint8_t> bytes) {
  compression_detail::scalar_contract<Scalar>();
  if (bytes.size() < 12) throw std::invalid_argument("compressed header is truncated");
  const auto payload_size = bytes.size() - 4;
  std::uint32_t expected_crc = 0;
  for (unsigned i = 0; i < 4; ++i) expected_crc |= static_cast<std::uint32_t>(bytes[payload_size + i]) << (i * 8);
  if (compression_detail::crc32(bytes.first(payload_size)) != expected_crc)
    throw std::invalid_argument("compressed checksum mismatch");
  compression_detail::Reader reader(bytes.first(payload_size));
  for (const auto expected : {'A', 'P', 'X', 'C'})
    if (reader.byte() != static_cast<std::uint8_t>(expected)) throw std::invalid_argument("invalid compressed magic");
  if (reader.byte() != 1) throw std::invalid_argument("unsupported compressed version");
  if (reader.byte() != sizeof(Scalar)) throw std::invalid_argument("compressed scalar type mismatch");
  const auto n = compression_detail::checked_size(reader.integer());
  if (n > reader.remaining() / 3) throw std::invalid_argument("point count exceeds compressed payload");
  const auto channel_count = compression_detail::checked_size(reader.integer());
  if (channel_count > reader.remaining() / 2) throw std::invalid_argument("channel count exceeds compressed metadata");
  // Keep stream order separately: a valid decoder need not require sorted names.
  struct Channel { std::string name; std::size_t rows; };
  std::vector<Channel> channels;
  channels.reserve(channel_count);
  std::map<std::string, bool> names;
  std::size_t scalar_count = n * 3;
  const auto index_limit = static_cast<std::size_t>((std::numeric_limits<Eigen::Index>::max)());
  for (std::size_t i = 0; i < channel_count; ++i) {
    auto name = reader.name(reader.integer());
    const auto rows = compression_detail::checked_size(reader.integer());
    if (!names.emplace(name, true).second) throw std::invalid_argument("duplicate compressed attribute name");
    if (n && rows > index_limit / n) throw std::invalid_argument("compressed attribute dimensions overflow");
    const auto elements = rows * n;
    if (elements > reader.remaining() || scalar_count > reader.remaining() - elements)
      throw std::invalid_argument("attribute count exceeds compressed payload");
    scalar_count += elements;
    channels.push_back({std::move(name), rows});
  }
  if (scalar_count > reader.remaining()) throw std::invalid_argument("scalar count exceeds compressed payload");
  if (n > index_limit / 3 || scalar_count > (std::numeric_limits<std::size_t>::max)() / sizeof(Scalar))
    throw std::invalid_argument("decoded allocation size overflow");
  PointCloud<Scalar> cloud(n);
  for (const auto& channel : channels)
    cloud.attributes[channel.name].resize(static_cast<Eigen::Index>(channel.rows), static_cast<Eigen::Index>(n));
  compression_detail::decode_rows<Scalar>(reader, cloud.points);
  for (const auto& channel : channels)
    compression_detail::decode_rows<Scalar>(reader, cloud.attributes.at(channel.name));
  if (reader.remaining()) throw std::invalid_argument("trailing compressed payload bytes");
  return cloud;
}
}  // namespace apexcloud
