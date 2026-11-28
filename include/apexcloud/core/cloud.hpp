// SPDX-License-Identifier: MIT
#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <map>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <utility>

namespace apexcloud {
namespace detail {
inline Eigen::Index checked_count(std::size_t n) {
  if (n > static_cast<std::size_t>((std::numeric_limits<Eigen::Index>::max)() / 3))
    throw std::length_error("point count exceeds Eigen indexing capacity");
  return static_cast<Eigen::Index>(n);
}
}

/// Compact column-major XYZ storage: each column is one point. Channels have
/// arbitrary row counts and exactly size() columns. Public access permits fast
/// bulk filling; callers must preserve this invariant (validate() checks it).
/// Channel values are opaque: transforms do not automatically rotate normals.
template <typename Scalar = float>
struct PointCloud {
  static_assert(std::is_floating_point_v<Scalar>);
  using scalar_type = Scalar;
  using Matrix = Eigen::Matrix<Scalar, 3, Eigen::Dynamic>;
  using Attribute = Eigen::Matrix<Scalar, Eigen::Dynamic, Eigen::Dynamic>;
  Matrix points;
  std::map<std::string, Attribute> attributes;

  PointCloud() = default;
  explicit PointCloud(std::size_t n) : points(3, detail::checked_count(n)) { points.setZero(); }
  [[nodiscard]] std::size_t size() const noexcept { return static_cast<std::size_t>(points.cols()); }
  [[nodiscard]] bool empty() const noexcept { return points.cols() == 0; }
  void validate() const {
    for (const auto& [name, channel] : attributes) {
      (void)name;
      if (channel.cols() != points.cols())
        throw std::invalid_argument("attribute columns must match point count");
    }
  }
  /// Preserve existing columns and zero newly allocated columns, including channels.
  void resize(std::size_t n) {
    validate();
    const auto count = detail::checked_count(n);
    const auto old = points.cols();
    points.conservativeResize(Eigen::NoChange, count);
    if (count > old) points.rightCols(count - old).setZero();
    for (auto& [name, channel] : attributes) {
      (void)name;
      channel.conservativeResize(Eigen::NoChange, count);
      if (count > old) channel.rightCols(count - old).setZero();
    }
  }
};

/// Borrowed XYZ memory; the owner must outlive the view. Strides are in scalar
/// elements: packed XYZ uses (point_stride=3, coordinate_stride=1); SoA uses
/// (1, size). PointCloudView<const T> prevents mutation of the borrowed data.
/// The caller guarantees sufficient live storage for every strided coordinate.
template <typename Scalar = float>
class PointCloudView {
  static_assert(std::is_floating_point_v<std::remove_const_t<Scalar>>);
 public:
  using scalar_type = std::remove_const_t<Scalar>;
  using Matrix = Eigen::Matrix<scalar_type, 3, Eigen::Dynamic>;
  using MappedMatrix = std::conditional_t<std::is_const_v<Scalar>, const Matrix, Matrix>;
  using Map = Eigen::Map<MappedMatrix, Eigen::Unaligned, Eigen::Stride<Eigen::Dynamic, Eigen::Dynamic>>;
 private:
  static Eigen::Index check(Scalar* data, std::size_t n, Eigen::Index outer, Eigen::Index inner) {
    const auto count = detail::checked_count(n);
    if ((n != 0 && data == nullptr) || outer <= 0 || inner <= 0)
      throw std::invalid_argument("view requires storage and positive strides");
    const auto max = (std::numeric_limits<Eigen::Index>::max)();
    if (inner > max / 2 || (count > 1 && outer > (max - 2 * inner) / (count - 1)))
      throw std::length_error("view stride offset overflow");
    return count;
  }
 public:
  Map points;
  explicit PointCloudView(Scalar* data, std::size_t n, Eigen::Index point_stride = 3,
                          Eigen::Index coordinate_stride = 1)
      : points(data, 3, check(data, n, point_stride, coordinate_stride),
               Eigen::Stride<Eigen::Dynamic, Eigen::Dynamic>(point_stride, coordinate_stride)) {}
  [[nodiscard]] std::size_t size() const noexcept { return static_cast<std::size_t>(points.cols()); }
  [[nodiscard]] bool empty() const noexcept { return points.cols() == 0; }
};

namespace detail {
template <class Cloud>
void finite_points(const Cloud& cloud) {
  if (!cloud.points.allFinite()) throw std::invalid_argument("point coordinates must be finite");
}
}

template <typename Scalar>
struct BoundingBox {
  Eigen::Matrix<Scalar, 3, 1> min;
  Eigen::Matrix<Scalar, 3, 1> max;
};

/// Empty clouds have no box. Non-finite coordinates are rejected by all statistics.
template <class Cloud>
[[nodiscard]] auto bounding_box(const Cloud& cloud)
    -> std::optional<BoundingBox<typename Cloud::scalar_type>> {
  detail::finite_points(cloud);
  if (cloud.empty()) return std::nullopt;
  return BoundingBox<typename Cloud::scalar_type>{cloud.points.rowwise().minCoeff(),
                                                 cloud.points.rowwise().maxCoeff()};
}

namespace detail {
// Neumaier compensation recovers small residuals after cancellation.
struct CompensatedSum {
  double sum = 0, correction = 0;
  void add(double value) {
    const double next = sum + value;
    correction += std::abs(sum) >= std::abs(value) ? (sum - next) + value : (value - next) + sum;
    sum = next;
  }
  [[nodiscard]] double value() const { return sum + correction; }
};
inline double scaled_product(double value, double a, double b) {
  if (value == 0 || a == 0 || b == 0) return 0;
  int ev = 0, ea = 0, eb = 0;
  const double mv = std::frexp(value, &ev), ma = std::frexp(a, &ea), mb = std::frexp(b, &eb);
  const double result = std::ldexp(mv * ma * mb, ev + ea + eb);
  if (!std::isfinite(result)) throw std::overflow_error("covariance exceeds double precision range");
  return result;
}
template <class Derived>
Eigen::Matrix4d checked_affine(const Eigen::MatrixBase<Derived>& matrix) {
  if (matrix.rows() != 4 || matrix.cols() != 4 || !matrix.allFinite())
    throw std::invalid_argument("transform requires a finite 4x4 affine matrix");
  const Eigen::Matrix4d affine = matrix.block(0, 0, 4, 4).template cast<double>();
  if (!affine.allFinite()) throw std::overflow_error("transform exceeds double precision range");
  if (affine(3, 0) != 0 || affine(3, 1) != 0 || affine(3, 2) != 0 || affine(3, 3) != 1)
    throw std::invalid_argument("transform last row must be [0,0,0,1]");
  return affine;
}
template <typename Scalar>
Eigen::Vector3d transformed_point(const PointCloud<Scalar>& cloud, Eigen::Index i,
                                   const Eigen::Matrix4d& affine) {
  return affine.topLeftCorner<3, 3>() * cloud.points.col(i).template cast<double>() +
         affine.topRightCorner<3, 1>();
}
template <typename Scalar>
void validate_transformed_points(const PointCloud<Scalar>& cloud, const Eigen::Matrix4d& affine) {
  cloud.validate();
  finite_points(cloud);
  for (Eigen::Index i = 0; i < cloud.points.cols(); ++i) {
    const Eigen::Vector3d point = transformed_point(cloud, i, affine);
    if (!point.allFinite() || (point.array().abs() > (std::numeric_limits<Scalar>::max)()).any())
      throw std::overflow_error("transformed points exceed scalar range");
  }
}
}

/// Double precision mean using per-axis scaling and compensated summation.
/// Scaling avoids sum overflow and premature subnormal underflow. Empty input
/// throws invalid_argument; coordinates outside double range throw overflow_error.
template <class Cloud>
[[nodiscard]] Eigen::Vector3d centroid(const Cloud& cloud) {
  detail::finite_points(cloud);
  if (cloud.empty()) throw std::invalid_argument("centroid requires points");
  Eigen::Vector3d scale = Eigen::Vector3d::Zero();
  for (Eigen::Index i = 0; i < cloud.points.cols(); ++i) {
    const Eigen::Vector3d point = cloud.points.col(i).template cast<double>();
    if (!point.allFinite()) throw std::overflow_error("coordinates exceed double precision range");
    scale = scale.cwiseMax(point.cwiseAbs());
  }
  detail::CompensatedSum sums[3];
  for (Eigen::Index i = 0; i < cloud.points.cols(); ++i)
    for (Eigen::Index axis = 0; axis < 3; ++axis)
      if (scale[axis] != 0) sums[axis].add(static_cast<double>(cloud.points(axis, i)) / scale[axis]);
  Eigen::Vector3d mean;
  const double count = static_cast<double>(cloud.size());
  for (Eigen::Index axis = 0; axis < 3; ++axis) {
    // A finite mean lies within the input extrema; clamp only possible roundoff.
    const double normalized = (std::max)(-1.0, (std::min)(1.0, sums[axis].value() / count));
    mean[axis] = normalized * scale[axis];
  }
  return mean;
}

/// Population covariance (1/N), accumulated in double. A singleton returns zero.
/// Shifted coordinates preserve small spreads at large offsets; per-axis scaling
/// and exponent-based rescaling avoid unnecessary intermediate overflow.
/// Empty/non-finite input throws; unrepresentable differences/results throw
/// overflow_error. This operation does not allocate point-sized scratch buffers.
template <class Cloud>
[[nodiscard]] Eigen::Matrix3d covariance(const Cloud& cloud) {
  detail::finite_points(cloud);
  if (cloud.empty()) throw std::invalid_argument("covariance requires points");
  const Eigen::Vector3d origin = cloud.points.col(0).template cast<double>();
  if (!origin.allFinite()) throw std::overflow_error("coordinates exceed double precision range");
  Eigen::Vector3d scale = Eigen::Vector3d::Zero();
  for (Eigen::Index i = 0; i < cloud.points.cols(); ++i) {
    const Eigen::Vector3d delta = cloud.points.col(i).template cast<double>() - origin;
    if (!delta.allFinite()) throw std::overflow_error("coordinate differences exceed double precision range");
    scale = scale.cwiseMax(delta.cwiseAbs());
  }
  const auto normalized = [&](Eigen::Index i) {
    Eigen::Vector3d delta = cloud.points.col(i).template cast<double>() - origin;
    for (Eigen::Index axis = 0; axis < 3; ++axis)
      delta[axis] = scale[axis] == 0 ? 0 : delta[axis] / scale[axis];
    return delta;
  };
  detail::CompensatedSum mean_sums[3];
  for (Eigen::Index i = 0; i < cloud.points.cols(); ++i) {
    const Eigen::Vector3d delta = normalized(i);
    for (Eigen::Index axis = 0; axis < 3; ++axis) mean_sums[axis].add(delta[axis]);
  }
  const double count = static_cast<double>(cloud.size());
  Eigen::Vector3d mean;
  for (Eigen::Index axis = 0; axis < 3; ++axis) mean[axis] = mean_sums[axis].value() / count;
  detail::CompensatedSum sums[3][3];
  for (Eigen::Index i = 0; i < cloud.points.cols(); ++i) {
    const Eigen::Vector3d delta = normalized(i) - mean;
    for (Eigen::Index row = 0; row < 3; ++row)
      for (Eigen::Index col = row; col < 3; ++col) sums[row][col].add(delta[row] * delta[col]);
  }
  Eigen::Matrix3d result;
  for (Eigen::Index row = 0; row < 3; ++row)
    for (Eigen::Index col = row; col < 3; ++col)
      result(row, col) = result(col, row) = detail::scaled_product(sums[row][col].value() / count, scale[row], scale[col]);
  return result;
}

/// Transform coordinates without allocating. Opaque channels are untouched.
/// Validation makes one full preflight pass before writing coordinates, so an
/// invalid matrix/input or numeric overflow leaves the cloud unchanged.
template <typename Scalar, class Derived>
void transform_inplace(PointCloud<Scalar>& cloud, const Eigen::MatrixBase<Derived>& matrix) {
  const Eigen::Matrix4d affine = detail::checked_affine(matrix);
  detail::validate_transformed_points(cloud, affine);
  for (Eigen::Index i = 0; i < cloud.points.cols(); ++i) {
    const Eigen::Vector3d point = detail::transformed_point(cloud, i, affine);
    cloud.points.col(i) = point.template cast<Scalar>();
  }
}

/// Write a transformed cloud into reusable output storage. Equal-sized coordinate
/// and channel buffers are reused when schemas match. Extra output channels are
/// removed; missing/wrong-sized buffers may allocate. Passing the input as output
/// is supported. Validation/numeric errors leave output unchanged; allocation
/// failure while adapting its schema also leaves output unchanged.
template <typename Scalar, class Derived>
void transform_into(const PointCloud<Scalar>& cloud, const Eigen::MatrixBase<Derived>& matrix,
                    PointCloud<Scalar>& output) {
  const Eigen::Matrix4d affine = detail::checked_affine(matrix);
  detail::validate_transformed_points(cloud, affine);
  if (&cloud != &output) {
    bool reusable = output.size() == cloud.size() && output.attributes.size() == cloud.attributes.size();
    if (reusable) {
      for (const auto& [name, channel] : cloud.attributes) {
        const auto found = output.attributes.find(name);
        if (found == output.attributes.end() || found->second.rows() != channel.rows() ||
            found->second.cols() != channel.cols()) { reusable = false; break; }
      }
    }
    if (!reusable) {
      // Prepare the complete replacement before touching output so failed
      // allocation cannot leave mismatched point/channel column counts.
      PointCloud<Scalar> replacement = cloud;
      for (Eigen::Index i = 0; i < cloud.points.cols(); ++i)
        replacement.points.col(i) = detail::transformed_point(cloud, i, affine).template cast<Scalar>();
      output = std::move(replacement);
      return;
    }
    for (const auto& [name, channel] : cloud.attributes) output.attributes.at(name) = channel;
  }
  for (Eigen::Index i = 0; i < cloud.points.cols(); ++i) {
    const Eigen::Vector3d point = detail::transformed_point(cloud, i, affine);
    output.points.col(i) = point.template cast<Scalar>();
  }
}

/// Return an affine-transformed copy. Matrix must be finite with last row [0,0,0,1].
/// Opaque channels are copied unchanged, including channels named "normals".
template <typename Scalar, class Derived>
[[nodiscard]] PointCloud<Scalar> transform(const PointCloud<Scalar>& cloud,
                                          const Eigen::MatrixBase<Derived>& matrix) {
  PointCloud<Scalar> output;
  transform_into(cloud, matrix, output);
  return output;
}

template <typename Scalar>
[[nodiscard]] PointCloud<Scalar> transform(const PointCloud<Scalar>& cloud,
                                          const Eigen::Transform<Scalar, 3, Eigen::Affine>& affine) {
  return transform(cloud, affine.matrix());
}
template <typename Scalar>
void transform_inplace(PointCloud<Scalar>& cloud, const Eigen::Transform<Scalar, 3, Eigen::Affine>& affine) {
  transform_inplace(cloud, affine.matrix());
}
template <typename Scalar>
void transform_into(const PointCloud<Scalar>& cloud, const Eigen::Transform<Scalar, 3, Eigen::Affine>& affine,
                    PointCloud<Scalar>& output) {
  transform_into(cloud, affine.matrix(), output);
}

/// Append clouds with identical channel names and row counts; order is stable.
template <typename Scalar>
[[nodiscard]] PointCloud<Scalar> concatenate(const PointCloud<Scalar>& first,
                                            const PointCloud<Scalar>& second) {
  first.validate();
  second.validate();
  if (first.attributes.size() != second.attributes.size())
    throw std::invalid_argument("concatenation requires matching attributes");
  for (const auto& [name, channel] : first.attributes) {
    const auto found = second.attributes.find(name);
    if (found == second.attributes.end() || found->second.rows() != channel.rows())
      throw std::invalid_argument("concatenation requires matching attribute schemas");
  }
  if (first.size() > (std::numeric_limits<std::size_t>::max)() - second.size())
    throw std::length_error("concatenation point count overflow");
  PointCloud<Scalar> output(first.size() + second.size());
  output.points.leftCols(first.points.cols()) = first.points;
  output.points.rightCols(second.points.cols()) = second.points;
  for (const auto& [name, channel] : first.attributes) {
    auto& dest = output.attributes[name];
    dest.resize(channel.rows(), output.points.cols());
    dest.leftCols(first.points.cols()) = channel;
    dest.rightCols(second.points.cols()) = second.attributes.at(name);
  }
  return output;
}

/// Keep indices in requested order, including duplicates; bounds are checked.
template <typename Scalar>
[[nodiscard]] PointCloud<Scalar> extract_indices(const PointCloud<Scalar>& cloud,
                                                std::span<const std::size_t> indices) {
  cloud.validate();
  for (auto index : indices)
    if (index >= cloud.size()) throw std::out_of_range("point index out of range");
  PointCloud<Scalar> output(indices.size());
  for (const auto& [name, channel] : cloud.attributes)
    output.attributes[name].resize(channel.rows(), static_cast<Eigen::Index>(indices.size()));
  for (std::size_t i = 0; i < indices.size(); ++i) {
    output.points.col(static_cast<Eigen::Index>(i)) = cloud.points.col(static_cast<Eigen::Index>(indices[i]));
    for (const auto& [name, channel] : cloud.attributes)
      output.attributes[name].col(static_cast<Eigen::Index>(i)) = channel.col(static_cast<Eigen::Index>(indices[i]));
  }
  return output;
}
}  // namespace apexcloud
