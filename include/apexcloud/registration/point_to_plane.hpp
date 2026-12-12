// SPDX-License-Identifier: MIT
#pragma once
#include <apexcloud/registration/gicp.hpp>
#include <apexcloud/features/normals.hpp>
#include <cmath>
#include <stdexcept>

namespace apexcloud {
struct PointToPlaneOptions {
  std::size_t max_iterations=64;
  double max_correspondence_distance=1.0;
  // Neighbours for the target normals when they are not supplied.
  std::size_t normal_neighbors=20;
  // Convergence on the norm of the last rotation (radians) and translation step;
  // all three tolerances at zero run exactly max_iterations unless the system degenerates.
  double translation_tolerance=1e-7;
  double rotation_tolerance=1e-7;
  // Also converge when the Gauss-Newton model predicts a cost decrease of at most
  // this fraction of the current weighted cost (0 disables it).
  double relative_cost_tolerance=1e-6;
  RobustKernel robust_kernel=RobustKernel::none;
  double robust_scale=1.0;  // kernel width c, in metres of point-to-plane distance
  std::size_t threads=1;     // results do not depend on it
};

// Point-to-plane ICP (Chen and Medioni 1992) with Gauss-Newton steps on SE(3):
// minimises sum w(|e_i|) e_i^2 with e_i = n_q . (q - T p_i), where q is the
// nearest target point within the maximum distance and n_q its unit normal.
// Target points whose normal is NaN (degenerate neighbourhoods from
// estimate_normals) give no correspondence. A geometry that leaves a motion
// unconstrained (a single plane) makes the normal equations rank-deficient; the
// solve then stops with converged == false instead of taking an arbitrary step.
// `rmse` and `fitness` are Euclidean nearest distances, comparable with icp().
template<class S,class T>
RegistrationResult point_to_plane_icp(const PointCloud<S>& source,const PointCloud<T>& target,
 const Eigen::Matrix<double,3,Eigen::Dynamic>& target_normals,const PointToPlaneOptions& options={},
 const Eigen::Matrix4d& initial=Eigen::Matrix4d::Identity()) {
  if(options.max_iterations==0||!(options.max_correspondence_distance>0)||!std::isfinite(options.max_correspondence_distance)||
     !std::isfinite(options.translation_tolerance)||options.translation_tolerance<0||
     !std::isfinite(options.rotation_tolerance)||options.rotation_tolerance<0||
     !std::isfinite(options.relative_cost_tolerance)||options.relative_cost_tolerance<0)
    throw std::invalid_argument("invalid point-to-plane options");
  detail::validate_robust(options.robust_kernel,options.robust_scale);
  detail::validate_rigid(initial,"point-to-plane initial transform must be rigid");
  if(!source.points.allFinite()||!target.points.allFinite())throw std::invalid_argument("nonfinite point-to-plane coordinates");
  if(static_cast<std::size_t>(target_normals.cols())!=target.size())throw std::invalid_argument("target normals need one column per target point");
  for(Eigen::Index i=0;i<target_normals.cols();++i){
    const auto n=target_normals.col(i);
    if(n.hasNaN()&&!n.array().isNaN().all())throw std::invalid_argument("target normal is partially NaN");
    if(!n.hasNaN()&&(!n.allFinite()||std::abs(n.norm()-1)>1e-6))throw std::invalid_argument("target normals must be unit length or NaN");
  }
  KDTree<T> tree(target,16,options.threads);
  const double max_sq=options.max_correspondence_distance*options.max_correspondence_distance;
  RegistrationResult result;result.transformation=initial;
  detail::gauss_newton(source.size(),options.max_iterations,options.rotation_tolerance,options.translation_tolerance,options.relative_cost_tolerance,options.threads,result,
    [&](std::size_t i,const Eigen::Matrix3d& r,const Eigen::Vector3d& t,detail::LinearSystem& p){
      const Eigen::Vector3d moved=r*source.points.col(static_cast<Eigen::Index>(i)).template cast<double>()+t;
      if(!moved.allFinite())throw std::overflow_error("point-to-plane transformed coordinate overflow");
      const auto match=tree.nearest(moved);
      if(!match||match->squared_distance>max_sq)return false;
      const Eigen::Vector3d n=target_normals.col(static_cast<Eigen::Index>(match->index));
      if(n.hasNaN())return false;
      const double e=n.dot(target.points.col(static_cast<Eigen::Index>(match->index)).template cast<double>()-moved);
      // d(moved) = -[moved]x omega + v, so de/d(omega, v) = (n x moved, -n).
      Eigen::Matrix<double,6,1> j;j.head<3>()=n.cross(moved);j.tail<3>()=-n;
      const double w=detail::robust_weight(options.robust_kernel,options.robust_scale,std::abs(e));
      p.h.noalias()+=(w*j)*j.transpose();
      p.b.noalias()+=(w*e)*j;
      p.cost+=w*e*e;
      return true;
    });
  detail::euclidean_metrics(source,target,tree,options.max_correspondence_distance,result);
  return result;
}

// Convenience overload: estimates target normals from `normal_neighbors`
// nearest neighbours first (no orientation is needed for this objective).
template<class S,class T>
RegistrationResult point_to_plane_icp(const PointCloud<S>& source,const PointCloud<T>& target,
 const PointToPlaneOptions& options={},const Eigen::Matrix4d& initial=Eigen::Matrix4d::Identity()) {
  if(options.normal_neighbors<3)throw std::invalid_argument("point-to-plane needs normal_neighbors >= 3");
  if(!target.points.allFinite())throw std::invalid_argument("nonfinite point-to-plane coordinates");
  return point_to_plane_icp(source,target,estimate_normals(target,options.normal_neighbors,std::nullopt,options.threads).normals,options,initial);
}
}
