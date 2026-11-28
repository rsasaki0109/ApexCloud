// SPDX-License-Identifier: MIT
// Standalone C++20 storage microbenchmark. No Eigen or library dependency.
// Build: c++ -O3 -DNDEBUG -std=c++20 benchmarks/layout.cpp -o layout_bench
// Run: ./layout_bench --sizes 1000,10000,100000,1000000,10000000 --repeats 7 --warmup 2
// Timings exclude allocation, initialization, checksum, and correctness checking.
// Every repetition reads identical input and writes a separate preallocated output.
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

namespace {
struct Point { float x, y, z; };
struct AoS {
  std::vector<Point> data;
  explicit AoS(std::size_t n) : data(n) {}
  float x(std::size_t i) const { return data[i].x; }
  float y(std::size_t i) const { return data[i].y; }
  float z(std::size_t i) const { return data[i].z; }
  void set(std::size_t i, float x, float y, float z) { data[i] = {x, y, z}; }
  std::size_t bytes() const { return data.size() * sizeof(Point); }
};
struct SoA {
  std::vector<float> xs, ys, zs;
  explicit SoA(std::size_t n) : xs(n), ys(n), zs(n) {}
  float x(std::size_t i) const { return xs[i]; }
  float y(std::size_t i) const { return ys[i]; }
  float z(std::size_t i) const { return zs[i]; }
  void set(std::size_t i, float x, float y, float z) { xs[i] = x; ys[i] = y; zs[i] = z; }
  std::size_t bytes() const { return xs.size() * sizeof(float) * 3; }
};
struct AoSoA16 {
  struct alignas(64) Block { std::array<float, 16> x{}, y{}, z{}; };
  std::vector<Block> data;
  explicit AoSoA16(std::size_t n) : data(n / 16 + (n % 16 != 0)) {}
  float x(std::size_t i) const { return data[i / 16].x[i % 16]; }
  float y(std::size_t i) const { return data[i / 16].y[i % 16]; }
  float z(std::size_t i) const { return data[i / 16].z[i % 16]; }
  void set(std::size_t i, float x, float y, float z) {
    auto& b = data[i / 16];
    b.x[i % 16] = x; b.y[i % 16] = y; b.z[i % 16] = z;
  }
  std::size_t bytes() const { return data.size() * sizeof(Block); }
};
// Binary-exact fractions keep reference generation consistent across platforms.
Point input(std::size_t i) {
  return {static_cast<float>(static_cast<int>(i % 2003) - 1001) * 0.125f,
          static_cast<float>(static_cast<int>((i * 7) % 2011) - 1005) * 0.0625f,
          static_cast<float>(static_cast<int>((i * 13) % 2017) - 1008) * 0.25f};
}
Point affine(float x, float y, float z) {
  return {0.75f * x - 0.25f * y + 0.5f * z + 2.0f,
          0.25f * x + 0.875f * y - 0.125f * z - 3.0f,
          -0.5f * x + 0.125f * y + 0.75f * z + 1.0f};
}
template <class Layout>
std::array<double, 3> centroid(const Layout& cloud, std::size_t n) {
  double x = 0, y = 0, z = 0;
  for (std::size_t i = 0; i < n; ++i) { x += cloud.x(i); y += cloud.y(i); z += cloud.z(i); }
  const double divisor = static_cast<double>(n);
  return {x / divisor, y / divisor, z / divisor};
}
template <class Layout>
void transform(const Layout& from, Layout& to, std::size_t n) {
  for (std::size_t i = 0; i < n; ++i) {
    const auto p = affine(from.x(i), from.y(i), from.z(i));
    to.set(i, p.x, p.y, p.z);
  }
}
volatile double consumed = 0;
struct Timing { double median, min, max; };
template <class Kernel, class Consume>
Timing measure(Kernel kernel, Consume consume, int warmup, int repetitions) {
  for (int i = 0; i < warmup; ++i) { kernel(); consumed = consume(); }
  std::vector<double> values;
  values.reserve(static_cast<std::size_t>(repetitions));
  for (int i = 0; i < repetitions; ++i) {
    std::atomic_signal_fence(std::memory_order_seq_cst);
    const auto start = std::chrono::steady_clock::now();
    kernel();
    std::atomic_signal_fence(std::memory_order_seq_cst);
    const auto finish = std::chrono::steady_clock::now();
    consumed = consume();  // Full output consumed outside timing; cannot discard stores.
    values.push_back(std::chrono::duration<double, std::nano>(finish - start).count());
  }
  std::sort(values.begin(), values.end());
  const auto mid = values.size() / 2;
  const double median = values.size() % 2 ? values[mid] : (values[mid - 1] + values[mid]) * 0.5;
  return {median, values.front(), values.back()};
}
void row(std::size_t n, std::string_view layout, std::string_view kernel,
         Timing t, double checksum, double error, std::size_t bytes) {
  std::cout << n << ',' << layout << ',' << kernel << ',' << t.median << ','
            << t.min << ',' << t.max << ',' << checksum << ',' << error << ',' << bytes << '\n';
}
template <class Layout>
void benchmark(std::size_t n, std::string_view name, int warmup, int repetitions) {
  Layout source(n), dest(n);
  std::array<double, 3> expected{};
  for (std::size_t i = 0; i < n; ++i) {
    const auto p = input(i);
    source.set(i, p.x, p.y, p.z);
    expected[0] += p.x; expected[1] += p.y; expected[2] += p.z;
  }
  for (auto& value : expected) value /= static_cast<double>(n);
  std::array<double, 3> mean{};
  const auto centroid_checksum = [&] { return mean[0] + 3 * mean[1] + 7 * mean[2]; };
  const auto centroid_time = measure([&] { mean = centroid(source, n); }, centroid_checksum, warmup, repetitions);
  double error = 0;
  for (std::size_t axis = 0; axis < 3; ++axis) error = std::max(error, std::abs(mean[axis] - expected[axis]));
  if (!std::isfinite(error) || error > 1e-10) throw std::runtime_error("centroid correctness check failed");
  row(n, name, "centroid", centroid_time, centroid_checksum(), error, source.bytes());
  const auto transform_checksum = [&] {
    double sum = 0;
    for (std::size_t i = 0; i < n; ++i) sum += dest.x(i) + 3.0 * dest.y(i) + 7.0 * dest.z(i);
    return sum;
  };
  const auto transform_time = measure([&] { transform(source, dest, n); }, transform_checksum, warmup, repetitions);
  error = 0;
  // Validate each output coordinate, not merely a checksum that can hide errors.
  for (std::size_t i = 0; i < n; ++i) {
    const auto p = input(i);
    const auto reference = affine(p.x, p.y, p.z);
    for (const double difference : {static_cast<double>(dest.x(i)) - reference.x,
                                    static_cast<double>(dest.y(i)) - reference.y,
                                    static_cast<double>(dest.z(i)) - reference.z}) {
      if (!std::isfinite(difference)) throw std::runtime_error("non-finite transform result");
      error = std::max(error, std::abs(difference));
    }
  }
  if (error > 0.001) throw std::runtime_error("transform correctness check failed");
  row(n, name, "transform", transform_time, transform_checksum(), error, source.bytes() + dest.bytes());
}
std::size_t positive(std::string_view value) {
  if (value.empty() || value.front() == '-') throw std::invalid_argument("expected positive integer");
  std::size_t used = 0;
  const auto result = std::stoull(std::string(value), &used);
  if (used != value.size() || result == 0 || result > (std::numeric_limits<std::size_t>::max)() / (sizeof(float) * 6))
    throw std::invalid_argument("invalid or excessive positive integer");
  return static_cast<std::size_t>(result);
}
}
int main(int argc, char** argv) {
  try {
    std::vector<std::size_t> sizes;
    int repetitions = 7, warmup = 2;
    for (int i = 1; i < argc; ++i) {
      const std::string argument = argv[i];
      if (argument == "--help") {
        std::cout << "layout_bench [--sizes N,N,...] [--repeats N] [--warmup N] [N ...]\n"
                     "Default sizes: 1000,10000,100000,1000000,10000000. Warmup/repeats must be positive.\n";
        return 0;
      }
      if (argument == "--repeats" || argument == "--warmup") {
        if (++i == argc) throw std::invalid_argument("missing option value");
        const auto value = positive(argv[i]);
        if (value > 100000) throw std::invalid_argument("repetition count exceeds 100000");
        (argument == "--repeats" ? repetitions : warmup) = static_cast<int>(value);
      } else if (argument == "--sizes") {
        if (++i == argc) throw std::invalid_argument("missing sizes");
        std::string_view remaining = argv[i];
        while (true) {
          const auto comma = remaining.find(',');
          sizes.push_back(positive(remaining.substr(0, comma)));
          if (comma == std::string_view::npos) break;
          remaining.remove_prefix(comma + 1);
        }
      } else sizes.push_back(positive(argument));
    }
    if (sizes.empty()) sizes = {1000, 10000, 100000, 1000000, 10000000};
    std::cout << std::setprecision(17) << "n,layout,kernel,median_ns,min_ns,max_ns,checksum,max_error,bytes\n";
    for (auto n : sizes) {
      benchmark<AoS>(n, "AoS", warmup, repetitions);
      benchmark<SoA>(n, "SoA", warmup, repetitions);
      benchmark<AoSoA16>(n, "AoSoA16", warmup, repetitions);
    }
  } catch (const std::exception& error) {
    std::cerr << "layout benchmark: " << error.what() << '\n';
    return 1;
  }
}
