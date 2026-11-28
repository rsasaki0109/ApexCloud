// SPDX-License-Identifier: MIT
#include <apexcloud/compression/compression.hpp>
#include <array>
#include <bit>
#include <cstring>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <vector>

namespace {
void check(bool condition, const char* message) { if (!condition) throw std::runtime_error(message); }
template <class Function>
void rejects(Function function) {
  bool caught = false;
  try { function(); } catch (const std::invalid_argument&) { caught = true; }
  check(caught, "expected invalid_argument rejection");
}
// Test-side CRC implementation with a separate byte-table algorithm. The
// standard check vector below avoids relying only on encoder/decoder agreement.
std::uint32_t independent_crc(std::span<const std::uint8_t> input) {
  std::array<std::uint32_t, 256> table{};
  for (std::uint32_t i = 0; i < 256; ++i) {
    auto entry = i;
    for (int j = 0; j < 8; ++j) entry = entry & 1 ? 0xedb88320U ^ (entry >> 1) : entry >> 1;
    table[i] = entry;
  }
  std::uint32_t crc = 0xffffffffU;
  for (const auto byte : input) crc = table[(crc ^ byte) & 0xffU] ^ (crc >> 8);
  return crc ^ 0xffffffffU;
}
std::vector<std::uint8_t> checked_payload(std::vector<std::uint8_t> bytes) {
  const auto crc = independent_crc(bytes);
  for (int shift = 0; shift < 32; shift += 8) bytes.push_back(static_cast<std::uint8_t>(crc >> shift));
  return bytes;
}
template <typename Scalar>
void same_bits(const apexcloud::PointCloud<Scalar>& a, const apexcloud::PointCloud<Scalar>& b) {
  check(a.size() == b.size() && a.attributes.size() == b.attributes.size(), "roundtrip schema");
  if (a.size()) check(std::memcmp(a.points.data(), b.points.data(), a.size() * 3 * sizeof(Scalar)) == 0, "point bits");
  for (const auto& [name, channel] : a.attributes) {
    const auto& other = b.attributes.at(name);
    check(channel.rows() == other.rows() && channel.cols() == other.cols(), "channel dimensions");
    if (channel.size()) check(std::memcmp(channel.data(), other.data(), static_cast<std::size_t>(channel.size()) * sizeof(Scalar)) == 0, "channel bits");
  }
}
template <typename Scalar>
void roundtrips() {
  using Bits = std::conditional_t<sizeof(Scalar) == 4, std::uint32_t, std::uint64_t>;
  apexcloud::PointCloud<Scalar> cloud(128);
  cloud.attributes["normal"].resize(3, 128);
  cloud.attributes[std::string("raw\0name", 8)].resize(1, 128);
  cloud.attributes[""].resize(0, 128);
  for (Eigen::Index i = 0; i < cloud.points.size(); ++i) {
    Bits bits;
    if constexpr (sizeof(Scalar) == 4) {
      const std::array<std::uint32_t, 8> special{0, 0x80000000U, 1, 0x7f800000U, 0xff800000U, 0x7fc12345U, 0x7fa54321U, 0x3f800000U};
      bits = special[static_cast<std::size_t>(i) % special.size()];
    } else {
      const std::array<std::uint64_t, 8> special{0, 0x8000000000000000ULL, 1, 0x7ff0000000000000ULL, 0xfff0000000000000ULL, 0x7ff8123456789abcULL, 0x7ff0123456789abcULL, 0x3ff0000000000000ULL};
      bits = special[static_cast<std::size_t>(i) % special.size()];
    }
    std::memcpy(cloud.points.data() + i, &bits, sizeof(bits));
    std::memcpy(cloud.attributes.at("normal").data() + i, &bits, sizeof(bits));
  }
  cloud.attributes.at(std::string("raw\0name", 8)).setConstant(Scalar(0.25));
  const auto encoded = apexcloud::compress(cloud);
  const auto decoded = apexcloud::decompress<Scalar>(encoded);
  same_bits(cloud, decoded);
  check(apexcloud::compress(decoded) == encoded, "deterministic encoding");
  apexcloud::PointCloud<Scalar> empty;
  empty.attributes["empty-shape"].resize(27, 0);
  same_bits(empty, apexcloud::decompress<Scalar>(apexcloud::compress(empty)));
  apexcloud::PointCloud<Scalar> repetitive(10000);
  repetitive.points.setConstant(Scalar(1));
  repetitive.attributes["intensity"].setZero(1, 10000);
  const auto packed = apexcloud::compress(repetitive);
  check(packed.size() < repetitive.size() * 4 * sizeof(Scalar), "repetitive data compresses below raw scalar bytes");
  same_bits(repetitive, apexcloud::decompress<Scalar>(packed));
  cloud.attributes["broken"].resize(1, 1);
  rejects([&] { (void)apexcloud::compress(cloud); });
}
}

int main() {
  try {
    using namespace apexcloud;
    const std::array<std::uint8_t, 9> check_vector{'1','2','3','4','5','6','7','8','9'};
    check(independent_crc(check_vector) == 0xcbf43926U, "standard CRC check vector");
    roundtrips<float>(); roundtrips<double>();
    // Independent fixture: a single all-zero float point, no attributes. CRC
    // bytes were generated independently, rather than using compress().
    const std::vector<std::uint8_t> fixture{65,80,88,67,1,4,1,0,0,0,0,249,183,75,171};
    const auto zero = decompress(fixture);
    check(zero.size() == 1 && zero.points.isZero() && zero.attributes.empty(), "independent zero fixture");
    check(compress(zero) == fixture, "encoding matches independent fixture");
    const std::vector<std::uint8_t> transitions{65,80,88,67,1,4,2,0,128,128,128,252,3,0,0,128,128,128,128,8,128,128,128,252,3,128,128,128,252,7,143,84,156,95};
    const auto two = decompress(transitions);
    check(two.size() == 2 && two.points(0, 0) == 1 && two.points(0, 1) == 1 &&
          two.points(2, 0) == 1 && two.points(2, 1) == 2, "independent XOR transition fixture");
    check(std::bit_cast<std::uint32_t>(two.points(1, 1)) == 0x80000000U, "fixture negative zero");
    check(compress(two) == transitions, "encoder matches independent bitstream transitions");
    rejects([&] { (void)decompress<double>(fixture); });
    for (std::size_t size = 0; size < fixture.size(); ++size)
      rejects([&] { (void)decompress(std::span(fixture).first(size)); });
    auto bad_crc = fixture;
    bad_crc[8] ^= 1;
    rejects([&] { (void)decompress(bad_crc); });
    bad_crc = fixture; bad_crc.back() ^= 1;
    rejects([&] { (void)decompress(bad_crc); });
    for (const auto& header_change : {std::pair<std::size_t, std::uint8_t>{0, 'B'}, {4, 2}, {5, 7}}) {
      std::vector<std::uint8_t> changed(fixture.begin(), fixture.end() - 4);
      changed[header_change.first] = header_change.second;
      const auto encoded = checked_payload(changed);
      rejects([&] { (void)decompress(encoded); });
    }
    // Recomputed checksums exercise malformed structure beyond the CRC gate.
    for (const std::vector<std::uint8_t>& payload : {
      std::vector<std::uint8_t>{'A','P','X','C',1,4,1,0,0,0,0,0}, // trailing byte
      {'A','P','X','C',1,4,0x81,0,0,0,0,0}, // overlong point count
      {'A','P','X','C',1,4,255,255,255,255,255,255,255,255,255,1,0,0,0,0}, // oversized count
      {'A','P','X','C',1,4,1,0,128,128,128,128,16,0,0}, // float XOR needs 33 bits
      {'A','P','X','C',1,4,1,0,128,128,128,128,128,128,128,128,128,2,0,0}, // ULEB overflow
      {'A','P','X','C',1,4,0,1,10,'x',0}, // truncated name
      {'A','P','X','C',1,4,0,2,0,1,0,2}, // duplicate empty names
      {'A','P','X','C',1,4,1,1,1,'x',255,255,255,255,255,255,255,255,127,0,0,0}, // oversized rows
      {'A','P','X','C',1,4,1,0,128,128,128} // truncated scalar integer
    }) {
      const auto encoded = checked_payload(payload);
      rejects([&] { (void)decompress(encoded); });
    }
    std::cout << "compression tests passed\n";
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
