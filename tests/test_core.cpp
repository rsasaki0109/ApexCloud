// SPDX-License-Identifier: MIT
#define EIGEN_RUNTIME_NO_MALLOC
#include <apexcloud/core/cloud.hpp>
#include <array>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <type_traits>
#include <vector>

namespace {
void check(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}
template <class Exception, class Function>
void throws(Function function) {
  bool caught = false;
  try { function(); } catch (const Exception&) { caught = true; }
  check(caught, "expected exception");
}
}

int main() {
  using namespace apexcloud;
  try {
    PointCloud<> empty;
    check(empty.empty() && empty.size() == 0, "default empty");
    check(!bounding_box(empty), "empty box");
    throws<std::invalid_argument>([&] { (void)centroid(empty); });
    throws<std::invalid_argument>([&] { (void)covariance(empty); });
    PointCloud<double> cloud(3);
    cloud.points << 0, 2, 4, 1, 3, 5, 2, 4, 6;
    cloud.attributes["intensity"] = Eigen::RowVector3d(10, 20, 30);
    check(centroid(cloud).isApprox(Eigen::Vector3d(2, 3, 4)), "centroid");
    check(covariance(cloud).isApprox(Eigen::Matrix3d::Constant(8.0 / 3.0)), "population covariance");
    const auto box = bounding_box(cloud);
    check(box && box->min.isApprox(Eigen::Vector3d(0, 1, 2)) &&
          box->max.isApprox(Eigen::Vector3d(4, 5, 6)), "box");
    Eigen::Matrix4d affine = Eigen::Matrix4d::Identity();
    affine.topLeftCorner<3, 3>() *= 2;
    affine.topRightCorner<3, 1>() << 1, 2, 3;
    const auto moved = transform(cloud, affine);
    check(moved.points.col(1).isApprox(Eigen::Vector3d(5, 8, 11)), "affine transform");
    check(moved.attributes == cloud.attributes, "transform preserves channels");
    check(cloud.points(0, 1) == 2, "transform preserves input");
    const auto rigid = transform(cloud, Eigen::Affine3d::Identity());
    check(rigid.points.isApprox(cloud.points), "Eigen affine overload");
    affine(3, 0) = 1;
    throws<std::invalid_argument>([&] { (void)transform(cloud, affine); });
    throws<std::invalid_argument>([&] { (void)transform(cloud, Eigen::Matrix3d::Identity()); });
    const std::array<std::size_t, 3> indices{2, 0, 2};
    const auto selected = extract_indices(cloud, indices);
    check(selected.points.col(0).isApprox(cloud.points.col(2)), "extraction order");
    check(selected.points.col(2).isApprox(cloud.points.col(2)), "extraction duplicates");
    check(selected.attributes.at("intensity")(0, 1) == 10, "extraction channels");
    const std::array<std::size_t, 1> invalid{3};
    throws<std::out_of_range>([&] { (void)extract_indices(cloud, invalid); });
    const auto no_points = extract_indices(cloud, std::span<const std::size_t>{});
    check(no_points.empty() && no_points.attributes.at("intensity").cols() == 0, "empty extraction schema");
    const auto joined = concatenate(cloud, selected);
    check(joined.size() == 6 && joined.points.col(3).isApprox(cloud.points.col(2)), "concatenation");
    check(joined.attributes.at("intensity")(0, 3) == 30, "concatenation channels");
    PointCloud<double> wrong(2);
    throws<std::invalid_argument>([&] { (void)concatenate(cloud, wrong); });
    wrong.attributes["intensity"].setZero(2, 2);
    throws<std::invalid_argument>([&] { (void)concatenate(cloud, wrong); });
    wrong.attributes["intensity"].setZero(1, 1);
    throws<std::invalid_argument>([&] { wrong.validate(); });
    cloud.resize(5);
    check(cloud.points.col(1).isApprox(Eigen::Vector3d(2, 3, 4)), "resize preserves");
    check(cloud.points.rightCols(2).isZero() && cloud.attributes.at("intensity").rightCols(2).isZero(), "resize zero fill");
    cloud.resize(1);
    check(covariance(cloud).isZero(), "singleton covariance");
    cloud.resize(0);
    check(cloud.empty() && cloud.attributes.at("intensity").cols() == 0, "resize empty channels");
    throws<std::length_error>([] { PointCloud<> huge((std::numeric_limits<std::size_t>::max)()); });

    std::array<float, 8> aos{1, 2, 3, 99, 4, 5, 6, 99};
    PointCloudView<float> view(aos.data(), 2, 4);
    check(centroid(view).isApprox(Eigen::Vector3d(2.5, 3.5, 4.5)), "strided AoS view");
    view.points(0, 1) = 7;
    check(aos[4] == 7, "mutable view aliases storage");
    const std::array<float, 6> soa{1, 4, 2, 5, 3, 6};
    PointCloudView<const float> const_view(soa.data(), 2, 1, 2);
    static_assert(!std::is_assignable_v<decltype(const_view.points(0, 0)), float>);
    check(centroid(const_view).isApprox(Eigen::Vector3d(2.5, 3.5, 4.5)), "const SoA view");
    check(bounding_box(const_view)->max.isApprox(Eigen::Vector3f(4, 5, 6)), "view box");
    PointCloudView<const float> null_view(nullptr, 0);
    check(null_view.empty(), "empty null view");
    throws<std::invalid_argument>([] { PointCloudView<float> bad(nullptr, 1); });
    throws<std::invalid_argument>([&] { PointCloudView<float> bad(aos.data(), 2, 0); });
    throws<std::length_error>([&] { PointCloudView<float> bad(aos.data(), 2, (std::numeric_limits<Eigen::Index>::max)()); });
    PointCloud<> invalid_cloud(1);
    for (const float value : {std::numeric_limits<float>::quiet_NaN(), std::numeric_limits<float>::infinity()}) {
      invalid_cloud.points(0, 0) = value;
      throws<std::invalid_argument>([&] { (void)centroid(invalid_cloud); });
      throws<std::invalid_argument>([&] { (void)covariance(invalid_cloud); });
      throws<std::invalid_argument>([&] { (void)bounding_box(invalid_cloud); });
      throws<std::invalid_argument>([&] { (void)transform(invalid_cloud, Eigen::Matrix4f::Identity()); });
    }
    PointCloud<double> overflow(2);
    overflow.points.setZero();
    overflow.points(0, 0) = (std::numeric_limits<double>::max)();
    overflow.points(0, 1) = -(std::numeric_limits<double>::max)();
    check(centroid(overflow).isZero(), "large finite centroid");
    throws<std::overflow_error>([&] { (void)covariance(overflow); });
    PointCloud<double> cancellation(3);
    cancellation.points.setZero();
    cancellation.points.row(0) << 1e16, 1, -1e16;
    check(std::abs(centroid(cancellation)[0] - 1.0 / 3.0) < 1e-15, "compensated centroid cancellation");
    PointCloud<double> extreme_mean(3);
    extreme_mean.points.setConstant((std::numeric_limits<double>::max)());
    check(centroid(extreme_mean).array().isFinite().all() &&
          centroid(extreme_mean)[0] == (std::numeric_limits<double>::max)(), "maximum finite centroid");
    extreme_mean.points.setConstant((std::numeric_limits<double>::denorm_min)());
    check(centroid(extreme_mean)[0] == (std::numeric_limits<double>::denorm_min)(), "subnormal centroid");
    PointCloud<double> shifted(2);
    shifted.points.setZero();
    shifted.points.row(0) << 1e16, 1e16 + 2;
    shifted.points.row(1) << 1e16 + 2, 1e16;
    const Eigen::Matrix3d shifted_cov = covariance(shifted);
    check(shifted_cov(0, 0) == 1 && shifted_cov(1, 1) == 1 && shifted_cov(0, 1) == -1,
          "shifted covariance resolves variance below mean ULP");
    PointCloud<double> scaled(2);
    scaled.points.setZero();
    scaled.points.row(0) << 0, 2e154;
    scaled.points.row(1) << 0, 2e-154;
    const auto scaled_cov = covariance(scaled);
    check(std::isfinite(scaled_cov(0, 0)) && std::abs(scaled_cov(0, 0) / 1e308 - 1) < 1e-14,
          "covariance avoids premature square overflow");
    check(std::abs(scaled_cov(0, 1) - 1) < 1e-14, "mixed scale covariance");
    PointCloud<double> reusable(2);
    reusable.points << 1, 4, 2, 5, 3, 6;
    reusable.attributes["opaque"].setConstant(2, 2, 42);
    const auto original = reusable;
    Eigen::Matrix4d translation = Eigen::Matrix4d::Identity();
    translation.topRightCorner<3, 1>() << 1, 2, 3;
    PointCloud<double> destination = reusable;
    const auto points_buffer = destination.points.data();
    const auto channel_buffer = destination.attributes.at("opaque").data();
    Eigen::internal::set_is_malloc_allowed(false);
    transform_into(reusable, translation, destination);
    Eigen::internal::set_is_malloc_allowed(true);
    check(destination.points.data() == points_buffer && destination.attributes.at("opaque").data() == channel_buffer,
          "transform_into reuses equal shape buffers");
    check(destination.points.col(0).isApprox(Eigen::Vector3d(2, 4, 6)) &&
          destination.attributes == original.attributes, "transform_into coordinates and channels");
    Eigen::internal::set_is_malloc_allowed(false);
    transform_inplace(reusable, translation);
    Eigen::internal::set_is_malloc_allowed(true);
    check(reusable.points.isApprox(destination.points) && reusable.attributes == original.attributes,
          "inplace transform equals owning transform");
    check(reusable.points.data() != nullptr, "inplace storage valid");
    const auto inplace_buffer = reusable.points.data();
    transform_into(reusable, translation, reusable);
    check(reusable.points.data() == inplace_buffer && reusable.points.col(0).isApprox(Eigen::Vector3d(3, 6, 9)),
          "transform_into aliases input safely");
    destination.attributes["discard"].setZero(1, 2);
    transform_into(original, Eigen::Affine3d::Identity(), destination);
    check(!destination.attributes.contains("discard") && destination.points.isApprox(original.points),
          "transform_into adapts output schema");
    PointCloud<float> would_overflow(2);
    would_overflow.points.setOnes();
    would_overflow.points(0, 1) = (std::numeric_limits<float>::max)();
    const auto saved_overflow = would_overflow;
    Eigen::Matrix4f expansion = Eigen::Matrix4f::Identity();
    expansion(0, 0) = 2;
    throws<std::overflow_error>([&] { transform_inplace(would_overflow, expansion); });
    check(would_overflow.points == saved_overflow.points, "inplace overflow leaves all columns unchanged");
    PointCloud<float> unchanged_output(1);
    unchanged_output.points.setConstant(17);
    throws<std::overflow_error>([&] { transform_into(would_overflow, expansion, unchanged_output); });
    check(unchanged_output.size() == 1 && unchanged_output.points.isConstant(17), "output unchanged on overflow");
    Eigen::Matrix4d bad_matrix = Eigen::Matrix4d::Identity();
    bad_matrix(3, 3) = 0;
    const auto saved_valid = reusable;
    throws<std::invalid_argument>([&] { transform_inplace(reusable, bad_matrix); });
    check(reusable.points == saved_valid.points, "inplace invalid affine leaves input unchanged");
    std::cout << "core tests passed\n";
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
