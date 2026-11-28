// SPDX-License-Identifier: MIT
#pragma once
#include <apexcloud/spatial/grid.hpp>
#include <iterator>

namespace apexcloud {
struct ChangeDetectionResult {
  std::vector<VoxelCoord> added;   // Occupied only in current.
  std::vector<VoxelCoord> removed; // Occupied only in reference.
};
/// Compare occupied floor(world / resolution) cells, using a common world origin.
/// Results are unique and lexicographically sorted. Duplicates and movements
/// inside one cell have no effect. This detects occupancy changes, not point
/// correspondences, and does not align the input clouds.
template<typename ReferenceScalar, typename CurrentScalar>
ChangeDetectionResult change_detection(const PointCloud<ReferenceScalar>& reference,
                                      const PointCloud<CurrentScalar>& current,
                                      double resolution) {
  detail::grid_resolution(resolution);
  auto occupied=[resolution](const auto& cloud) {
    if(!cloud.points.allFinite())
      throw std::invalid_argument("change detection coordinates must be finite");
    std::vector<VoxelCoord> cells;
    cells.reserve(cloud.size());
    for(Eigen::Index i=0;i<cloud.points.cols();++i)
      cells.push_back(detail::grid_coord(cloud.points.col(i).template cast<double>(),resolution));
    std::sort(cells.begin(),cells.end());
    cells.erase(std::unique(cells.begin(),cells.end()),cells.end());
    return cells;
  };
  const auto before=occupied(reference),after=occupied(current);
  ChangeDetectionResult result;
  std::set_difference(after.begin(),after.end(),before.begin(),before.end(),std::back_inserter(result.added));
  std::set_difference(before.begin(),before.end(),after.begin(),after.end(),std::back_inserter(result.removed));
  return result;
}
} // namespace apexcloud
