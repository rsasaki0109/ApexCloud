// SPDX-License-Identifier: MIT
// Optional benchmark only: Bonxai is MPL-2.0, not an ApexCloud dependency.
// Build with C++20, -O3 -DNDEBUG, -Iinclude, -I/usr/include/eigen3,
//   -I/path/to/Bonxai/bonxai_core/include benchmarks/bonxai_compare.cpp -o bonxai_compare
// ./bonxai_compare --sizes 1000,10000,100000,1000000 --repeats 5 --warmup 1
#include <apexcloud/spatial/grid.hpp>
#include <bonxai/bonxai.hpp>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

namespace {
constexpr double resolution = 0.25;
struct Sample { Eigen::Vector3d position; apexcloud::VoxelCoord coordinate; float before, after; };
template <class Grid>
struct Apex {
  Grid grid{resolution};
  void set(const Eigen::Vector3d& p, float value) { grid.insert_or_assign(p, value); }
  const float* find(const Eigen::Vector3d& p) { return grid.find(p); }
  std::size_t size() const { return grid.size(); }
  apexcloud::VoxelCoord coordinate(const Eigen::Vector3d& p) { return grid.coordinate(p); }
};
struct BonxaiGrid {
  Bonxai::VoxelGrid<float> grid{resolution};
  Bonxai::VoxelGrid<float>::Accessor accessor{grid.createAccessor()};
  void set(const Eigen::Vector3d& p, float value) { accessor.setValue(grid.posToCoord(p.x(), p.y(), p.z()), value); }
  const float* find(const Eigen::Vector3d& p) { return accessor.value(grid.posToCoord(p.x(), p.y(), p.z())); }
  std::size_t size() const { return grid.activeCellsCount(); }
  apexcloud::VoxelCoord coordinate(const Eigen::Vector3d& p) {
    const auto c = grid.posToCoord(p.x(), p.y(), p.z()); return {c.x, c.y, c.z};
  }
};
using Hash = Apex<apexcloud::VoxelHashMap<float>>;
using Hierarchical = Apex<apexcloud::HierarchicalSparseVoxelGrid<float>>;
void require(bool condition, const char* message) { if (!condition) throw std::runtime_error(message); }
std::vector<Sample> make_data(std::size_t n, bool sparse) {
  const std::size_t occupancy = sparse ? 8 : 512;
  const auto blocks = n / occupancy + (n % occupancy != 0);
  std::int64_t side = 1;
  while (static_cast<std::uint64_t>(side * side * side) < blocks) ++side;
  std::vector<Sample> data(n);
  for (std::size_t i = 0; i < n; ++i) {
    const auto block = static_cast<std::int64_t>(i / occupancy);
    const auto local = static_cast<std::int64_t>(i % occupancy);
    const std::int64_t x = block % side - (side + 1) / 2;
    const std::int64_t y = (block / side) % side - (side + 1) / 2;
    const std::int64_t z = block / (side * side) - (side + 1) / 2;
    const std::int64_t lx = sparse ? ((local & 1) ? 7 : 0) : local % 8;
    const std::int64_t ly = sparse ? ((local & 2) ? 7 : 0) : (local / 8) % 8;
    const std::int64_t lz = sparse ? ((local & 4) ? 7 : 0) : local / 64;
    const apexcloud::VoxelCoord key{x * 8 + lx, y * 8 + ly, z * 8 + lz};
    const float value = static_cast<float>(i % 1021) * 0.125f;
    data[i] = {{(static_cast<double>(key[0]) + 0.25) * resolution,
                (static_cast<double>(key[1]) + 0.25) * resolution,
                (static_cast<double>(key[2]) + 0.25) * resolution}, key, value, value + 1.25f};
  }
  return data;
}
volatile double consumed = 0;
template <class Kernel>
double timed(Kernel kernel) {
  std::atomic_signal_fence(std::memory_order_seq_cst);
  const auto start = std::chrono::steady_clock::now();
  kernel();
  std::atomic_signal_fence(std::memory_order_seq_cst);
  const auto end = std::chrono::steady_clock::now();
  return std::chrono::duration<double, std::nano>(end - start).count();
}
template <class Grid>
double verify(Grid& grid, const std::vector<Sample>& data, bool updated) {
  require(grid.size() == data.size(), "active-cell count differs from unique input voxels");
  double checksum = 0;
  for (const auto& point : data) {
    const auto ptr = grid.find(point.position);
    const auto expected = updated ? point.after : point.before;
    require(ptr && *ptr == expected, "voxel value mismatch");
    checksum += *ptr;
  }
  consumed = checksum;
  return checksum;
}
void emit(std::size_t n, const std::string& distribution, const std::string& implementation,
          const char* operation, std::vector<double> times, double checksum, std::size_t leaf_blocks) {
  std::sort(times.begin(), times.end());
  const auto mid = times.size() / 2;
  const double median = times.size() % 2 ? times[mid] : (times[mid - 1] + times[mid]) / 2;
  std::cout << n << ',' << distribution << ',' << implementation << ',' << operation << ',' << median << ','
            << times.front() << ',' << times.back() << ',' << checksum << ',' << n << ',' << leaf_blocks << ",0\n";
}
template <class Grid>
void benchmark(const std::vector<Sample>& data, const std::string& distribution,
               const std::string& implementation, int warmup, int repeats) {
  std::vector<double> inserts, finds, updates;
  std::vector<float> found(data.size()); // Same read-output traffic for every implementation.
  double before_checksum = 0, after_checksum = 0;
  for (int repeat = -warmup; repeat < repeats; ++repeat) {
    Grid grid; // Grid/accessor construction excluded; all voxel allocation is timed.
    const auto insert_time = timed([&] {
      for (const auto& point : data) grid.set(point.position, point.before);
    });
    before_checksum = verify(grid, data, false); // Full validation is outside intervals.
    const auto find_time = timed([&] {
      for (std::size_t i = 0; i < data.size(); ++i) {
        const auto ptr = grid.find(data[i].position);
        found[i] = ptr ? *ptr : (std::numeric_limits<float>::quiet_NaN)();
      }
    });
    double read_checksum = 0;
    for (std::size_t i = 0; i < data.size(); ++i) {
      require(found[i] == data[i].before, "find output differs from expected value");
      read_checksum += found[i];
    }
    consumed = read_checksum;
    require(read_checksum == before_checksum, "find checksum differs from insertion validation");
    const auto update_time = timed([&] {
      for (const auto& point : data) grid.set(point.position, point.after);
    });
    after_checksum = verify(grid, data, true);
    if (repeat >= 0) {
      inserts.push_back(insert_time); finds.push_back(find_time); updates.push_back(update_time);
    }
    // Destruction and verification are deliberately outside timed intervals.
  }
  const std::size_t occupancy = distribution == "sparse" ? 8 : 512;
  const auto leaf_blocks = data.size() / occupancy + (data.size() % occupancy != 0);
  emit(data.size(), distribution, implementation, "insert", inserts, before_checksum, leaf_blocks);
  emit(data.size(), distribution, implementation, "find", finds, before_checksum, leaf_blocks);
  emit(data.size(), distribution, implementation, "update", updates, after_checksum, leaf_blocks);
}
template <class Grid>
void verify_coordinates(const std::vector<Sample>& data) {
  Grid grid;
  for (const auto& point : data) require(grid.coordinate(point.position) == point.coordinate, "voxel discretization mismatch");
}
void boundary_fixture() {
  const std::array<double, 7> coordinates{-0.5000001, -0.5, -0.0000001, 0, 0.2499999, 0.25, 0.5000001};
  Hash hash; Hierarchical hierarchical; BonxaiGrid bonxai;
  for (const auto x : coordinates) {
    const Eigen::Vector3d p(x, -x, x);
    apexcloud::VoxelCoord key{};
    for (int axis = 0; axis < 3; ++axis) key[axis] = static_cast<std::int64_t>(std::floor(p[axis] / resolution));
    require(hash.coordinate(p) == key && hierarchical.coordinate(p) == key && bonxai.coordinate(p) == key,
            "negative/boundary coordinate fixture failed");
  }
}
std::size_t count(std::string_view text, bool zero = false) {
  if (text.empty() || text.front() == '-') throw std::invalid_argument("expected nonnegative integer");
  std::size_t used = 0;
  const auto value = std::stoull(std::string(text), &used);
  if (used != text.size() || (!zero && value == 0) || value > 100000000)
    throw std::invalid_argument("integer out of supported range (1..100000000)");
  return static_cast<std::size_t>(value);
}
}
int main(int argc, char** argv) {
  try {
    int repeats = 5, warmup = 1;
    std::vector<std::size_t> sizes;
    std::string distribution = "both";
    std::string implementation = "all";
    for (int i = 1; i < argc; ++i) {
      const std::string arg = argv[i];
      if (arg == "--help") {
        std::cout << "bonxai_compare [--sizes 1000,10000,100000,1000000] [--repeats 5] [--warmup 1] [--distribution both|dense|sparse] [--implementation all|apexcloud_hash|apexcloud_hierarchical|bonxai]\n";
        return 0;
      }
      if (arg == "--sizes") {
        if (++i == argc) throw std::invalid_argument("missing sizes");
        std::string_view rest = argv[i];
        while (true) {
          const auto comma = rest.find(','); sizes.push_back(count(rest.substr(0, comma)));
          if (comma == std::string_view::npos) break;
          rest.remove_prefix(comma + 1);
        }
      } else if (arg == "--repeats" || arg == "--warmup") {
        if (++i == argc) throw std::invalid_argument("missing repetition count");
        const auto value = count(argv[i], arg == "--warmup");
        if (value > 1000) throw std::invalid_argument("repetition count exceeds 1000");
        (arg == "--repeats" ? repeats : warmup) = static_cast<int>(value);
      } else if (arg == "--implementation") {
        if (++i == argc) throw std::invalid_argument("missing implementation");
        implementation = argv[i];
        if (implementation != "all" && implementation != "apexcloud_hash" &&
            implementation != "apexcloud_hierarchical" && implementation != "bonxai")
          throw std::invalid_argument("invalid implementation");
      } else if (arg == "--distribution") {
        if (++i == argc) throw std::invalid_argument("missing distribution");
        distribution = argv[i];
        if (distribution != "both" && distribution != "dense" && distribution != "sparse")
          throw std::invalid_argument("invalid distribution");
      } else sizes.push_back(count(arg));
    }
    if (sizes.empty()) sizes = {1000, 10000, 100000, 1000000};
    boundary_fixture();
    std::cout << std::setprecision(17) << "n,distribution,implementation,kernel,median_ns,min_ns,max_ns,checksum,active_cells,expected_leaf_blocks,error_count\n";
    for (const auto n : sizes) for (const auto sparse : {false, true}) {
      const std::string name = sparse ? "sparse" : "dense";
      if (distribution != "both" && distribution != name) continue;
      const auto data = make_data(n, sparse);
      verify_coordinates<Hash>(data); verify_coordinates<Hierarchical>(data); verify_coordinates<BonxaiGrid>(data);
      if (implementation == "all" || implementation == "apexcloud_hash")
        benchmark<Hash>(data, name, "ApexCloudHash", warmup, repeats);
      if (implementation == "all" || implementation == "apexcloud_hierarchical")
        benchmark<Hierarchical>(data, name, "ApexCloudHierarchical", warmup, repeats);
      if (implementation == "all" || implementation == "bonxai")
        benchmark<BonxaiGrid>(data, name, "Bonxai", warmup, repeats);
    }
  } catch (const std::exception& error) {
    std::cerr << "Bonxai comparison: " << error.what() << '\n'; return 1;
  }
}
