// SPDX-License-Identifier: MIT
#pragma once
#include <apexcloud/registration/icp.hpp>
#include <apexcloud/parallel/parallel.hpp>
#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

namespace apexcloud {
// Robust kernels for iteratively reweighted Gauss-Newton. Each correspondence's
// contribution is scaled by w(e), where e is its residual norm (Euclidean
// point-to-plane distance, or the Mahalanobis norm for GICP/VGICP):
//   huber:  w = 1 for e <= c, else c / e;
//   cauchy: w = 1 / (1 + (e / c)^2).
// `none` leaves the least-squares problem unchanged.
enum class RobustKernel {none,huber,cauchy};

struct GICPOptions {
  std::size_t max_iterations=64;
  double max_correspondence_distance=1.0;
  // Neighbours (including the point itself) for each local covariance.
  std::size_t covariance_neighbors=20;
  // Plane-to-plane regularisation: covariance eigenvalues become (epsilon,1,1)
  // in the local eigenbasis, so each point is modelled as a thin surface patch.
  double covariance_epsilon=1e-3;
  // Convergence on the norm of the last rotation (radians) and translation step.
  double translation_tolerance=1e-7;
  double rotation_tolerance=1e-7;
  // Also converge when the Gauss-Newton model predicts a cost decrease of at most
  // this fraction of the current weighted cost (0 disables it).
  double relative_cost_tolerance=1e-6;
  // Threads for covariance estimation and linearisation; results do not depend on it.
  std::size_t threads=1;
  RobustKernel robust_kernel=RobustKernel::none;
  double robust_scale=1.0;  // kernel width c, in residual units
};

namespace detail {
// Regularised covariance of `points` around point i from its k nearest neighbours.
template<class S>
std::vector<Eigen::Matrix3d> gicp_covariances(const PointCloud<S>& cloud,const KDTree<S>& tree,
                                              std::size_t k,double epsilon,std::size_t threads) {
  std::vector<Eigen::Matrix3d> out(cloud.size());
  const std::size_t chunks=std::max<std::size_t>(1,std::min<std::size_t>(cloud.size(),64));
  parallel_for(chunks,[&](std::size_t chunk){
    typename KDTree<S>::QueryWorkspace workspace;workspace.reserve(k);
    const auto begin=cloud.size()*chunk/chunks,end=cloud.size()*(chunk+1)/chunks;
    for(auto i=begin;i<end;++i){
      const auto& hits=tree.knn_into(cloud.points.col(static_cast<Eigen::Index>(i)),k,workspace);
      Eigen::Vector3d mean=Eigen::Vector3d::Zero();
      for(const auto& h:hits)mean+=cloud.points.col(static_cast<Eigen::Index>(h.index)).template cast<double>();
      mean/=static_cast<double>(hits.size());
      Eigen::Matrix3d covariance=Eigen::Matrix3d::Zero();
      for(const auto& h:hits){const Eigen::Vector3d d=cloud.points.col(static_cast<Eigen::Index>(h.index)).template cast<double>()-mean;covariance.noalias()+=d*d.transpose();}
      Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(covariance);
      if(solver.info()!=Eigen::Success||!solver.eigenvectors().allFinite())
        throw std::runtime_error("GICP covariance eigendecomposition failed");
      // Eigenvalues are ascending: the smallest direction is the surface normal.
      const Eigen::Vector3d values(epsilon,1.0,1.0);
      out[i]=solver.eigenvectors()*values.asDiagonal()*solver.eigenvectors().transpose();
    }
  },threads==0?0:std::min(threads,chunks));
  return out;
}
inline Eigen::Matrix3d skew(const Eigen::Vector3d& v) {
  Eigen::Matrix3d m;m<<0,-v.z(),v.y(),v.z(),0,-v.x(),-v.y(),v.x(),0;return m;
}
inline void validate_robust(RobustKernel kernel,double scale) {
  if(kernel!=RobustKernel::none&&kernel!=RobustKernel::huber&&kernel!=RobustKernel::cauchy)
    throw std::invalid_argument("unknown robust kernel");
  if(kernel!=RobustKernel::none&&!(scale>0&&std::isfinite(scale)))
    throw std::invalid_argument("robust kernel scale must be positive and finite");
}
inline double robust_weight(RobustKernel kernel,double scale,double e) {
  switch(kernel){
    case RobustKernel::huber:return e<=scale?1.0:scale/e;
    case RobustKernel::cauchy:{const double u=e/scale;return 1.0/(1.0+u*u);}
    default:return 1.0;
  }
}
inline void validate_rigid(const Eigen::Matrix4d& initial,const char* message) {
  const Eigen::Matrix3d rotation=initial.topLeftCorner<3,3>();
  if(!initial.allFinite()||!initial.row(3).isApprox(Eigen::RowVector4d(0,0,0,1),1e-10)||
     !(rotation.transpose()*rotation).isApprox(Eigen::Matrix3d::Identity(),1e-8)||std::abs(rotation.determinant()-1)>1e-8)
    throw std::invalid_argument(message);
}
struct LinearSystem {Eigen::Matrix<double,6,6> h;Eigen::Matrix<double,6,1> b;double cost;std::size_t count;};
// Gauss-Newton on SE(3) with left perturbation exp(delta) T, delta = (omega, v).
// `linearize(i, r, t, system)` adds source point i's contribution at the current
// rotation r and translation t, and returns whether it had a correspondence.
// Fixed chunks summed in a fixed order make the result thread-count independent.
// It also adds the point's weighted squared residual to system.cost.
// Converges when the step is below both tolerances, or when the decrease the
// Gauss-Newton model predicts for this step, b^T H^-1 b, is at most
// relative_cost_tolerance times the current cost (0 disables that test); the
// step is applied in both cases.
// Also converges on a correspondence 2-cycle: when a step returns within both
// tolerances to the pose of two iterations earlier, the iteration would only
// alternate between two poses, so it stops at the one with the lower cost
// (skipped when all three tolerances are zero).
// Stops on a rank-deficient or non-finite system (converged stays false).
template<class Linearize>
void gauss_newton(std::size_t points,std::size_t max_iterations,double rotation_tolerance,double translation_tolerance,
                  double relative_cost_tolerance,std::size_t threads,RegistrationResult& result,Linearize&& linearize) {
  const std::size_t chunks=std::max<std::size_t>(1,std::min<std::size_t>(points,64));
  std::vector<LinearSystem> partials(chunks);
  Eigen::Matrix4d previous=result.transformation;double previous_cost=0;  // pose and cost one iteration back
  for(std::size_t iter=0;iter<max_iterations;++iter){
    const Eigen::Matrix3d r=result.transformation.topLeftCorner<3,3>();
    const Eigen::Vector3d t=result.transformation.topRightCorner<3,1>();
    parallel_for(chunks,[&](std::size_t chunk){
      LinearSystem p{Eigen::Matrix<double,6,6>::Zero(),Eigen::Matrix<double,6,1>::Zero(),0.0,0};
      const auto begin=points*chunk/chunks,end=points*(chunk+1)/chunks;
      for(auto i=begin;i<end;++i)if(linearize(i,r,t,p))++p.count;
      partials[chunk]=p;
    },threads==0?0:std::min(threads,chunks));
    Eigen::Matrix<double,6,6> h=Eigen::Matrix<double,6,6>::Zero();Eigen::Matrix<double,6,1> b=Eigen::Matrix<double,6,1>::Zero();
    double cost=0;std::size_t count=0;
    for(const auto& p:partials){h+=p.h;b+=p.b;cost+=p.cost;count+=p.count;}
    if(count<6||!h.allFinite()||!b.allFinite()||!std::isfinite(cost))break;
    Eigen::LDLT<Eigen::Matrix<double,6,6>> ldlt(h);
    if(ldlt.info()!=Eigen::Success||!ldlt.isPositive()||(ldlt.vectorD().array()<=h.diagonal().cwiseAbs().maxCoeff()*1e-12).any())break;
    const Eigen::Matrix<double,6,1> delta=-ldlt.solve(b);
    if(!delta.allFinite())break;
    const Eigen::Vector3d omega=delta.head<3>(),v=delta.tail<3>();
    Eigen::Matrix4d step=Eigen::Matrix4d::Identity();
    const double angle=omega.norm();
    step.topLeftCorner<3,3>()=angle>0?Eigen::AngleAxisd(angle,omega/angle).toRotationMatrix():Eigen::Matrix3d::Identity();
    step.topRightCorner<3,1>()=v;
    const Eigen::Matrix4d current=result.transformation;
    result.transformation=step*current;
    result.iterations=iter+1;
    // Model decrease: cost(0) - cost(delta) = -b^T delta for the quadratic model.
    const double predicted=-b.dot(delta);
    if((angle<=rotation_tolerance&&v.norm()<=translation_tolerance)||(relative_cost_tolerance>0&&predicted<=relative_cost_tolerance*cost)){result.converged=true;break;}
    // Not with all tolerances at zero: that mode promises max_iterations steps.
    if(iter>0&&(rotation_tolerance>0||translation_tolerance>0||relative_cost_tolerance>0)){
      const Eigen::Matrix4d back=previous.inverse()*result.transformation;
      if(Eigen::AngleAxisd(Eigen::Matrix3d(back.topLeftCorner<3,3>())).angle()<=rotation_tolerance&&
         back.topRightCorner<3,1>().norm()<=translation_tolerance){
        if(cost<previous_cost)result.transformation=current;  // else stay at the step's pose, which is `previous`
        result.converged=true;break;
      }
    }
    previous=current;previous_cost=cost;
  }
}
// Euclidean nearest-neighbour fitness and RMSE at the returned transform,
// comparable with icp().
template<class S,class T>
void euclidean_metrics(const PointCloud<S>& source,const PointCloud<T>& target,const KDTree<T>& tree,
                       double max_distance,RegistrationResult& result) {
  const Eigen::Matrix3d r=result.transformation.topLeftCorner<3,3>();
  const Eigen::Vector3d t=result.transformation.topRightCorner<3,1>();
  double scale=0,scaled_sum=0;std::size_t accepted=0;
  for(Eigen::Index i=0;i<source.points.cols();++i){
    const Eigen::Vector3d p=r*source.points.col(i).template cast<double>()+t;
    const auto match=tree.nearest(p);
    if(!match)continue;
    const double distance=(p-target.points.col(static_cast<Eigen::Index>(match->index)).template cast<double>()).stableNorm();
    if(distance>max_distance)continue;
    ++accepted;
    if(distance>scale){const double ratio=scale/distance;scaled_sum=scaled_sum*ratio*ratio+1;scale=distance;}
    else if(scale>0){const double ratio=distance/scale;scaled_sum+=ratio*ratio;}
  }
  result.correspondences=accepted;
  result.fitness=source.empty()?0:static_cast<double>(accepted)/static_cast<double>(source.size());
  result.rmse=accepted?scale*std::sqrt(scaled_sum/static_cast<double>(accepted)):std::numeric_limits<double>::infinity();
}
}

namespace detail {
inline void validate_gicp(const GICPOptions& options) {
  if(options.max_iterations==0||!(options.max_correspondence_distance>0)||!std::isfinite(options.max_correspondence_distance)||
     options.covariance_neighbors<3||!(options.covariance_epsilon>0)||!(options.covariance_epsilon<=1)||
     !std::isfinite(options.translation_tolerance)||options.translation_tolerance<0||
     !std::isfinite(options.rotation_tolerance)||options.rotation_tolerance<0||
     !std::isfinite(options.relative_cost_tolerance)||options.relative_cost_tolerance<0)
    throw std::invalid_argument("invalid GICP options");
  validate_robust(options.robust_kernel,options.robust_scale);
}
}  // namespace detail

// Generalized-ICP (plane-to-plane, Segal et al. 2009) with Gauss-Newton steps on
// SE(3). Correspondences are nearest target points within the maximum distance;
// each residual q - T p is weighted by (C_q + R C_p R^T)^-1 with regularised
// local covariances, and optionally reweighted by a robust kernel of its
// Mahalanobis norm. Linearisation sums fixed chunks in a fixed order, so the
// result is identical for any thread count. Like icp(), this is local: it needs
// adequate initialisation. `rmse` and `fitness` describe Euclidean nearest
// distances at the returned transform, comparable with icp().
//
// This overload registers against a prepared target: `target_tree` must index `target` (built from
// it, so its indices are target columns) and `target_covariances` holds one
// symmetric covariance per target point, e.g. detail::gicp_covariances of the
// target or covariances carried over from earlier scans. Lets a caller reuse
// the target side across registrations (a local map); the source side is
// prepared here as in the overload below, which calls this one.
template<class S,class T>
RegistrationResult gicp(const PointCloud<S>& source,const PointCloud<T>& target,const KDTree<T>& target_tree,
 const std::vector<Eigen::Matrix3d>& target_cov,const GICPOptions& options={},const Eigen::Matrix4d& initial=Eigen::Matrix4d::Identity()) {
  detail::validate_gicp(options);
  detail::validate_rigid(initial,"GICP initial transform must be rigid");
  if(!source.points.allFinite()||!target.points.allFinite())throw std::invalid_argument("nonfinite GICP coordinates");
  if(source.size()<options.covariance_neighbors)throw std::invalid_argument("GICP needs at least covariance_neighbors source points");
  if(target.size()==0||target_tree.size()!=target.size()||target_cov.size()!=target.size())
    throw std::invalid_argument("GICP target, tree and covariances must have the same nonzero size");
  for(const auto& c:target_cov)
    if(!c.allFinite()||!c.isApprox(c.transpose(),1e-9))throw std::invalid_argument("GICP target covariances must be finite and symmetric");
  KDTree<S> source_tree(source,16,options.threads);
  const auto source_cov=detail::gicp_covariances(source,source_tree,options.covariance_neighbors,options.covariance_epsilon,options.threads);
  const double max_sq=options.max_correspondence_distance*options.max_correspondence_distance;
  RegistrationResult result;result.transformation=initial;
  detail::gauss_newton(source.size(),options.max_iterations,options.rotation_tolerance,options.translation_tolerance,options.relative_cost_tolerance,options.threads,result,
    [&](std::size_t i,const Eigen::Matrix3d& r,const Eigen::Vector3d& t,detail::LinearSystem& p){
      const Eigen::Vector3d moved=r*source.points.col(static_cast<Eigen::Index>(i)).template cast<double>()+t;
      if(!moved.allFinite())throw std::overflow_error("GICP transformed coordinate overflow");
      const auto match=target_tree.nearest(moved);
      if(!match||match->squared_distance>max_sq)return false;
      const Eigen::Vector3d q=target.points.col(static_cast<Eigen::Index>(match->index)).template cast<double>();
      const Eigen::Matrix3d combined=target_cov[match->index]+r*source_cov[i]*r.transpose();
      Eigen::Matrix3d weight=combined.inverse();
      const Eigen::Vector3d residual=q-moved;
      if(options.robust_kernel!=RobustKernel::none)
        weight*=detail::robust_weight(options.robust_kernel,options.robust_scale,std::sqrt(std::max(0.0,residual.dot(weight*residual))));
      // Left perturbation exp(delta) T with delta = (omega, v): d(moved) = -[moved]x omega + v.
      Eigen::Matrix<double,3,6> jacobian;
      jacobian.leftCols<3>()=detail::skew(moved);jacobian.rightCols<3>()=-Eigen::Matrix3d::Identity();
      p.h.noalias()+=jacobian.transpose()*weight*jacobian;
      p.b.noalias()+=jacobian.transpose()*weight*residual;
      p.cost+=residual.dot(weight*residual);
      return true;
    });
  detail::euclidean_metrics(source,target,target_tree,options.max_correspondence_distance,result);
  return result;
}

template<class S,class T>
RegistrationResult gicp(const PointCloud<S>& source,const PointCloud<T>& target,
 const GICPOptions& options={},const Eigen::Matrix4d& initial=Eigen::Matrix4d::Identity()) {
  detail::validate_gicp(options);
  if(!target.points.allFinite())throw std::invalid_argument("nonfinite GICP coordinates");
  if(target.size()<options.covariance_neighbors)throw std::invalid_argument("GICP needs at least covariance_neighbors points in each cloud");
  const KDTree<T> target_tree(target,16,options.threads);
  return gicp(source,target,target_tree,
    detail::gicp_covariances(target,target_tree,options.covariance_neighbors,options.covariance_epsilon,options.threads),options,initial);
}
}
