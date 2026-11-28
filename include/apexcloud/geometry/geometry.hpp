#pragma once
#include <apexcloud/core/cloud.hpp>
#include <Eigen/Eigenvalues>
#include <cmath>
#include <stdexcept>

namespace apexcloud {
struct PCAResult {
  Eigen::Vector3d centroid;
  Eigen::Vector3d eigenvalues; // ascending, population covariance
  Eigen::Matrix3d eigenvectors; // corresponding unit column vectors
};
template<class S> PCAResult pca(const PointCloud<S>& cloud) {
  const Eigen::Vector3d mean = centroid(cloud);
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(covariance(cloud));
  if (solver.info()!=Eigen::Success) throw std::runtime_error("PCA eigensolver failed");
  return {mean,solver.eigenvalues(),solver.eigenvectors()};
}
inline double point_plane_distance(const Eigen::Vector3d& point,
                                   const Eigen::Vector3d& normal, double offset) {
  const auto norm=normal.stableNorm();
  if (!point.allFinite() || !normal.allFinite() || !std::isfinite(offset) || !(norm>0))
    throw std::invalid_argument("finite point and nonzero normal required");
  return std::abs(normal.dot(point)+offset)/norm;
}
inline double point_line_distance(const Eigen::Vector3d& point,
                                  const Eigen::Vector3d& origin,
                                  const Eigen::Vector3d& direction) {
  const auto norm=direction.stableNorm();
  if (!point.allFinite() || !origin.allFinite() || !direction.allFinite() || !(norm>0))
    throw std::invalid_argument("finite point/origin and nonzero direction required");
  return (point-origin).cross(direction/norm).stableNorm();
}
}
