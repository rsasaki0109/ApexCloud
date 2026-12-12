// SPDX-License-Identifier: MIT
#pragma once
#include <apexcloud/registration/gicp.hpp>
#include <apexcloud/spatial/grid.hpp>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <unordered_map>
#include <vector>

namespace apexcloud {
// Target normal distributions for point-to-distribution NDT (Biber & Strasser
// 2003, Magnusson 2009). Each voxel of floor(p / resolution) holding at least
// min_points points keeps their mean and sample covariance (denominator n - 1).
// Covariance eigenvalues below eigenvalue_ratio times the largest are raised to
// that bound, so flat and linear voxels stay invertible; voxels whose points all
// coincide (largest eigenvalue 0) are dropped. Kept voxels are numbered in order
// of first appearance of their points, so the map is deterministic.
class NDTVoxelMap {
public:
  struct Voxel {Eigen::Vector3d mean;Eigen::Matrix3d covariance,inverse_covariance;std::size_t points;};

  template<class T>
  NDTVoxelMap(const PointCloud<T>& cloud,double resolution,std::size_t min_points=6,double eigenvalue_ratio=0.01)
    : size_(resolution) {
    if(!(resolution>0)||!std::isfinite(resolution))throw std::invalid_argument("NDT resolution must be positive and finite");
    if(min_points<3)throw std::invalid_argument("NDT voxels need at least 3 points");
    if(!(eigenvalue_ratio>0&&eigenvalue_ratio<=1))throw std::invalid_argument("NDT eigenvalue ratio must be in (0, 1]");
    if(!cloud.points.allFinite())throw std::invalid_argument("nonfinite NDT map coordinates");
    // Pass 1: voxel of every point, counts and sums. Pass 2: scatter about the
    // mean (two passes keep the covariance accurate far from the origin).
    std::unordered_map<VoxelCoord,std::size_t,detail::VoxelCoordHash> slots;
    std::vector<VoxelCoord> keys;std::vector<std::size_t> slot(cloud.size()),count;std::vector<Eigen::Vector3d> sum;
    for(std::size_t i=0;i<cloud.size();++i){
      VoxelCoord key;
      if(!coord(point(cloud,i),key))throw std::overflow_error("voxel coordinate exceeds the supported range");
      const auto [it,inserted]=slots.try_emplace(key,keys.size());
      if(inserted){keys.push_back(key);count.push_back(0);sum.push_back(Eigen::Vector3d::Zero());}
      slot[i]=it->second;++count[it->second];sum[it->second]+=point(cloud,i);
    }
    std::vector<Eigen::Vector3d> mean(keys.size());std::vector<Eigen::Matrix3d> scatter(keys.size(),Eigen::Matrix3d::Zero());
    for(std::size_t v=0;v<keys.size();++v)mean[v]=sum[v]/static_cast<double>(count[v]);
    for(std::size_t i=0;i<cloud.size();++i){
      if(count[slot[i]]<min_points)continue;
      const Eigen::Vector3d d=point(cloud,i)-mean[slot[i]];scatter[slot[i]].noalias()+=d*d.transpose();
    }
    for(std::size_t v=0;v<keys.size();++v){
      if(count[v]<min_points)continue;
      const Eigen::Matrix3d covariance=scatter[v]/static_cast<double>(count[v]-1);
      Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(covariance);
      if(solver.info()!=Eigen::Success||!solver.eigenvectors().allFinite()||!solver.eigenvalues().allFinite())
        throw std::runtime_error("NDT covariance eigendecomposition failed");
      const double largest=solver.eigenvalues()[2];
      if(!(largest>0))continue;  // coincident points: no distribution
      const Eigen::Vector3d values=solver.eigenvalues().cwiseMax(eigenvalue_ratio*largest);
      const Eigen::Matrix3d& vectors=solver.eigenvectors();
      Voxel voxel{mean[v],vectors*values.asDiagonal()*vectors.transpose(),
                  vectors*values.cwiseInverse().asDiagonal()*vectors.transpose(),count[v]};
      voxel.covariance=(voxel.covariance+voxel.covariance.transpose()).eval()*0.5;
      voxel.inverse_covariance=(voxel.inverse_covariance+voxel.inverse_covariance.transpose()).eval()*0.5;
      if(!voxel.inverse_covariance.allFinite())continue;  // eigenvalues too small to invert
      index_.emplace(keys[v],voxels_.size());voxels_.push_back(voxel);
    }
  }
  // The voxel containing p, or nullptr (no distribution there, or p outside the range).
  const Voxel* find(const Eigen::Vector3d& p) const {
    VoxelCoord key;if(!coord(p,key))return nullptr;
    const auto it=index_.find(key);return it==index_.end()?nullptr:&voxels_[it->second];
  }
  // Calls f(voxel) for each kept voxel among the one containing p (neighbors ==
  // 1), it and its 6 face neighbours (7) or all 26 neighbours (27), in the
  // order centre, -x, +x, -y, +y, -z, +z, then the rest in z-y-x order.
  template<class F>
  void for_each_neighbor(const Eigen::Vector3d& p,int neighbors,F&& f) const {
    if(neighbors!=1&&neighbors!=7&&neighbors!=27)throw std::invalid_argument("voxel neighbours must be 1, 7 or 27");
    VoxelCoord key;if(!coord(p,key))return;
    static constexpr int face[7][3]={{0,0,0},{-1,0,0},{1,0,0},{0,-1,0},{0,1,0},{0,0,-1},{0,0,1}};
    auto visit=[&](int dx,int dy,int dz){
      const auto it=index_.find({key[0]+dx,key[1]+dy,key[2]+dz});
      if(it!=index_.end())f(voxels_[it->second]);
    };
    for(int i=0;i<(neighbors==1?1:7);++i)visit(face[i][0],face[i][1],face[i][2]);
    if(neighbors==27)
      for(int dz=-1;dz<=1;++dz)for(int dy=-1;dy<=1;++dy)for(int dx=-1;dx<=1;++dx)
        if(std::abs(dx)+std::abs(dy)+std::abs(dz)>1)visit(dx,dy,dz);
  }
  double resolution() const {return size_;}
  std::size_t size() const {return voxels_.size();}
  const std::vector<Voxel>& voxels() const {return voxels_;}

private:
  template<class T>
  static Eigen::Vector3d point(const PointCloud<T>& cloud,std::size_t i) {
    return cloud.points.col(static_cast<Eigen::Index>(i)).template cast<double>();
  }
  // Integer voxel coordinates within +-2^62, where the conversion is exact and
  // neighbour offsets cannot overflow.
  bool coord(const Eigen::Vector3d& p,VoxelCoord& key) const {
    for(int d=0;d<3;++d){
      const double v=std::floor(p[d]/size_);
      if(!(v>=-0x1p62&&v<=0x1p62))return false;
      key[static_cast<std::size_t>(d)]=static_cast<std::int64_t>(v);
    }
    return true;
  }
  double size_;
  std::vector<Voxel> voxels_;
  std::unordered_map<VoxelCoord,std::size_t,detail::VoxelCoordHash> index_;
};

struct NDTOptions {
  double resolution=1.0;
  std::size_t min_points_per_voxel=6;
  double covariance_eigenvalue_ratio=0.01;
  // Expected fraction of points that no target distribution explains; sets the
  // Gaussian approximation of the Gaussian-plus-uniform point likelihood.
  double outlier_ratio=0.55;
  // Distributions that score a source point: the voxel containing it (1), plus
  // its face neighbours (7) or all 26 neighbours (27).
  int neighbor_voxels=7;
  std::size_t max_iterations=64;
  // Only for the reported rmse and fitness; the score has no distance cut-off.
  double max_correspondence_distance=1.0;
  double translation_tolerance=1e-7;
  double rotation_tolerance=1e-7;
  // Also converge when the Gauss-Newton model predicts a decrease of the
  // reweighted cost of at most this fraction of it (0 disables it).
  double relative_cost_tolerance=1e-6;
  std::size_t threads=1;  // results do not depend on it
};

namespace detail {
struct NDTGaussianFit {double d1,d2;};
// Magnusson (2009, eq. 6.8): with c1 = 10 (1 - outlier_ratio) and
// c2 = outlier_ratio / resolution^3, the point likelihood -log(c1 exp(-x^2/2) + c2)
// is approximated by d1 exp(-d2 x^2 / 2) + d3, matching it at x = 0, x = 1 and
// as x -> infinity (d3 = -log c2). Written with log1p of c1 / c2 so it stays
// accurate when c1 / c2 is small. d1 < 0 < d2.
inline NDTGaussianFit ndt_gaussian_fit(double outlier_ratio,double resolution) {
  if(!(outlier_ratio>0&&outlier_ratio<1))throw std::invalid_argument("NDT outlier ratio must be in (0, 1)");
  if(!(resolution>0)||!std::isfinite(resolution))throw std::invalid_argument("NDT resolution must be positive and finite");
  const double ratio=10*(1-outlier_ratio)/outlier_ratio*resolution*resolution*resolution;  // c1 / c2
  const double at0=std::log1p(ratio),at1=std::log1p(ratio*std::exp(-0.5));
  const NDTGaussianFit fit{-at0,-2*std::log(at1/at0)};
  if(!std::isfinite(fit.d1)||!std::isfinite(fit.d2)||!(fit.d1<0)||!(fit.d2>0))
    throw std::invalid_argument("NDT Gaussian fit is degenerate for this resolution and outlier ratio");
  return fit;
}
inline void validate_ndt(const NDTOptions& o) {
  if(!(o.resolution>0)||!std::isfinite(o.resolution)||o.min_points_per_voxel<3||
     !(o.covariance_eigenvalue_ratio>0&&o.covariance_eigenvalue_ratio<=1)||o.max_iterations==0||
     !(o.max_correspondence_distance>0)||std::isnan(o.max_correspondence_distance)||
     !std::isfinite(o.translation_tolerance)||o.translation_tolerance<0||!std::isfinite(o.rotation_tolerance)||o.rotation_tolerance<0||
     !std::isfinite(o.relative_cost_tolerance)||o.relative_cost_tolerance<0||
     (o.neighbor_voxels!=1&&o.neighbor_voxels!=7&&o.neighbor_voxels!=27))
    throw std::invalid_argument("invalid NDT options");
  (void)ndt_gaussian_fit(o.outlier_ratio,o.resolution);
}
}  // namespace detail

// NDT score of the source under `transform` (source -> map frame): the sum over
// source points and their scoring voxels of -d1 exp(-d2 q / 2), where
// q = (p - mean)^T C^-1 (p - mean). Each term lies in (0, -d1]; higher is better.
// PCL's transformation probability is this divided by the number of points.
template<class S>
double ndt_score(const PointCloud<S>& source,const NDTVoxelMap& map,const NDTOptions& options={},
                 const Eigen::Matrix4d& transform=Eigen::Matrix4d::Identity()) {
  detail::validate_ndt(options);
  detail::validate_rigid(transform,"NDT transform must be rigid");
  if(!source.points.allFinite())throw std::invalid_argument("nonfinite NDT coordinates");
  if(std::abs(map.resolution()-options.resolution)>0)throw std::invalid_argument("NDT map resolution differs from options.resolution");
  const auto fit=detail::ndt_gaussian_fit(options.outlier_ratio,options.resolution);
  const Eigen::Matrix3d r=transform.topLeftCorner<3,3>();const Eigen::Vector3d t=transform.topRightCorner<3,1>();
  double score=0;
  for(Eigen::Index i=0;i<source.points.cols();++i){
    const Eigen::Vector3d p=r*source.points.col(i).template cast<double>()+t;
    if(!p.allFinite())throw std::overflow_error("NDT transformed coordinate overflow");
    map.for_each_neighbor(p,options.neighbor_voxels,[&](const NDTVoxelMap::Voxel& v){
      const Eigen::Vector3d d=p-v.mean;score+=-fit.d1*std::exp(-0.5*fit.d2*d.dot(v.inverse_covariance*d));});
  }
  return score;
}

// Point-to-distribution NDT against a prebuilt map. Maximises ndt_score with
// Gauss-Newton steps on SE(3) and per-iteration reweighting: each point-voxel
// term -d1 (1 - exp(-d2 q / 2)), a concave function of q, is replaced by its
// tangent in q, w q with w = -d1 d2 / 2 exp(-d2 q / 2), which bounds it from
// above (a majorise-minimise step, unlike Magnusson's Newton steps with a line
// search). Terms from all scoring voxels are summed; residual mean - T p,
// Jacobian [skew(T p), -I]. Fixed chunks summed in a fixed order make the result
// identical for any thread count. Local: it needs adequate initialisation.
// options.min_points_per_voxel and covariance_eigenvalue_ratio are those of the
// map and unused here. `rmse` and `fitness` refer to the nearest scoring voxel
// mean within max_correspondence_distance, because the map keeps no points.
template<class S>
RegistrationResult ndt(const PointCloud<S>& source,const NDTVoxelMap& target,
 const NDTOptions& options={},const Eigen::Matrix4d& initial=Eigen::Matrix4d::Identity()) {
  detail::validate_ndt(options);
  detail::validate_rigid(initial,"NDT initial transform must be rigid");
  if(!source.points.allFinite())throw std::invalid_argument("nonfinite NDT coordinates");
  if(source.empty())throw std::invalid_argument("NDT needs source points");
  if(target.size()==0)throw std::invalid_argument("NDT map has no voxel with a distribution");
  if(std::abs(target.resolution()-options.resolution)>0)throw std::invalid_argument("NDT map resolution differs from options.resolution");
  const auto fit=detail::ndt_gaussian_fit(options.outlier_ratio,options.resolution);
  RegistrationResult result;result.transformation=initial;
  detail::gauss_newton(source.size(),options.max_iterations,options.rotation_tolerance,options.translation_tolerance,options.relative_cost_tolerance,options.threads,result,
    [&](std::size_t i,const Eigen::Matrix3d& r,const Eigen::Vector3d& t,detail::LinearSystem& p){
      const Eigen::Vector3d moved=r*source.points.col(static_cast<Eigen::Index>(i)).template cast<double>()+t;
      if(!moved.allFinite())throw std::overflow_error("NDT transformed coordinate overflow");
      Eigen::Matrix<double,3,6> jacobian;
      jacobian.leftCols<3>()=detail::skew(moved);jacobian.rightCols<3>()=-Eigen::Matrix3d::Identity();
      bool used=false;
      target.for_each_neighbor(moved,options.neighbor_voxels,[&](const NDTVoxelMap::Voxel& v){
        const Eigen::Vector3d residual=v.mean-moved;
        const Eigen::Vector3d weighted=v.inverse_covariance*residual;
        const double q=residual.dot(weighted),w=-0.5*fit.d1*fit.d2*std::exp(-0.5*fit.d2*q);
        if(!(w>0))return;  // underflow: the term is flat here
        const Eigen::Matrix<double,6,3> jw=jacobian.transpose()*v.inverse_covariance;
        p.h.noalias()+=w*(jw*jacobian);p.b.noalias()+=w*(jacobian.transpose()*weighted);p.cost+=w*q;used=true;
      });
      return used;
    });
  const Eigen::Matrix3d r=result.transformation.topLeftCorner<3,3>();
  const Eigen::Vector3d t=result.transformation.topRightCorner<3,1>();
  double scale=0,scaled_sum=0;std::size_t accepted=0;
  for(Eigen::Index i=0;i<source.points.cols();++i){
    const Eigen::Vector3d p=r*source.points.col(i).template cast<double>()+t;
    double best=std::numeric_limits<double>::infinity();
    target.for_each_neighbor(p,options.neighbor_voxels,[&](const NDTVoxelMap::Voxel& v){best=std::min(best,(v.mean-p).stableNorm());});
    if(!(best<=options.max_correspondence_distance))continue;
    ++accepted;
    if(best>scale){const double ratio=scale/best;scaled_sum=scaled_sum*ratio*ratio+1;scale=best;}
    else if(scale>0){const double ratio=best/scale;scaled_sum+=ratio*ratio;}
  }
  result.correspondences=accepted;
  result.fitness=static_cast<double>(accepted)/static_cast<double>(source.size());
  result.rmse=accepted?scale*std::sqrt(scaled_sum/static_cast<double>(accepted)):std::numeric_limits<double>::infinity();
  return result;
}

// Builds the map from the target and registers. `rmse` and `fitness` are
// Euclidean nearest target distances within max_correspondence_distance,
// comparable with icp(), gicp() and vgicp().
template<class S,class T>
RegistrationResult ndt(const PointCloud<S>& source,const PointCloud<T>& target,
 const NDTOptions& options={},const Eigen::Matrix4d& initial=Eigen::Matrix4d::Identity()) {
  detail::validate_ndt(options);
  if(!target.points.allFinite())throw std::invalid_argument("nonfinite NDT coordinates");
  const NDTVoxelMap map(target,options.resolution,options.min_points_per_voxel,options.covariance_eigenvalue_ratio);
  auto result=ndt(source,map,options,initial);
  const KDTree<T> tree(target,16,options.threads);
  detail::euclidean_metrics(source,target,tree,options.max_correspondence_distance,result);
  return result;
}
}  // namespace apexcloud
