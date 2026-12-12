// SPDX-License-Identifier: MIT
#pragma once
#include <apexcloud/registration/gicp.hpp>
#include <apexcloud/spatial/grid.hpp>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <unordered_map>
#include <vector>

namespace apexcloud {
// Target distributions for voxelized GICP (Koide et al. 2021): each occupied
// voxel of floor(p / voxel_size) holds the mean of its points and the mean of
// their (regularised) covariances. Voxels are numbered in order of first
// appearance, so the map is deterministic.
class GaussianVoxelMap {
public:
  struct Voxel {Eigen::Vector3d mean;Eigen::Matrix3d covariance;std::size_t points;};

  template<class T>
  GaussianVoxelMap(const PointCloud<T>& cloud,const std::vector<Eigen::Matrix3d>& covariances,double voxel_size)
    : size_(voxel_size) {
    if(!(voxel_size>0)||!std::isfinite(voxel_size))throw std::invalid_argument("voxel size must be positive and finite");
    if(covariances.size()!=cloud.size())throw std::invalid_argument("one covariance per point is required");
    if(!cloud.points.allFinite())throw std::invalid_argument("nonfinite voxel map coordinates");
    std::vector<Eigen::Vector3d> sum;std::vector<Eigen::Matrix3d> cov;
    for(std::size_t i=0;i<cloud.size();++i){
      const Eigen::Vector3d p=cloud.points.col(static_cast<Eigen::Index>(i)).template cast<double>();
      if(!covariances[i].allFinite())throw std::invalid_argument("nonfinite voxel map covariance");
      VoxelCoord key;
      if(!coord(p,key))throw std::overflow_error("voxel coordinate exceeds the supported range");
      const auto [it,inserted]=index_.try_emplace(key,voxels_.size());
      if(inserted){voxels_.push_back({Eigen::Vector3d::Zero(),Eigen::Matrix3d::Zero(),0});sum.push_back(Eigen::Vector3d::Zero());cov.push_back(Eigen::Matrix3d::Zero());}
      sum[it->second]+=p;cov[it->second]+=covariances[i];++voxels_[it->second].points;
    }
    for(std::size_t v=0;v<voxels_.size();++v){
      const double n=static_cast<double>(voxels_[v].points);
      voxels_[v].mean=sum[v]/n;voxels_[v].covariance=cov[v]/n;
    }
  }
  // The voxel containing p, or nullptr (empty voxel or p outside the range).
  const Voxel* find(const Eigen::Vector3d& p) const {
    VoxelCoord key;if(!coord(p,key))return nullptr;
    const auto it=index_.find(key);return it==index_.end()?nullptr:&voxels_[it->second];
  }
  // Among the containing voxel and its 6 face neighbours (neighbors == 7) or all
  // 26 neighbours (27), the occupied voxel whose mean is closest to p; ties go to
  // the earlier offset (centre first, then -x, +x, -y, +y, -z, +z, then the rest
  // in z-y-x order). neighbors == 1 is find().
  const Voxel* nearest(const Eigen::Vector3d& p,int neighbors) const {
    if(neighbors!=1&&neighbors!=7&&neighbors!=27)throw std::invalid_argument("voxel neighbours must be 1, 7 or 27");
    VoxelCoord key;if(!coord(p,key))return nullptr;
    static constexpr int face[7][3]={{0,0,0},{-1,0,0},{1,0,0},{0,-1,0},{0,1,0},{0,0,-1},{0,0,1}};
    const Voxel* best=nullptr;double best_sq=0;
    auto visit=[&](int dx,int dy,int dz){
      const auto it=index_.find({key[0]+dx,key[1]+dy,key[2]+dz});
      if(it==index_.end())return;
      const Voxel& v=voxels_[it->second];const double sq=(v.mean-p).squaredNorm();
      if(!best||sq<best_sq){best=&v;best_sq=sq;}
    };
    for(int i=0;i<(neighbors==1?1:7);++i)visit(face[i][0],face[i][1],face[i][2]);
    if(neighbors==27)
      for(int dz=-1;dz<=1;++dz)for(int dy=-1;dy<=1;++dy)for(int dx=-1;dx<=1;++dx)
        if(std::abs(dx)+std::abs(dy)+std::abs(dz)>1)visit(dx,dy,dz);
    return best;
  }
  double voxel_size() const {return size_;}
  std::size_t size() const {return voxels_.size();}
  const std::vector<Voxel>& voxels() const {return voxels_;}

private:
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

struct VGICPOptions {
  double voxel_size=1.0;
  // Voxels searched per correspondence: 1 (the containing voxel only, small_gicp's
  // default), 7 (plus face neighbours) or 27. With 1, a surface lying on voxel
  // faces loses the correspondences of points that cross to the empty side, which
  // can make the solve diverge on axis-aligned scenes.
  int neighbor_voxels=7;
  std::size_t max_iterations=64;
  // Correspondences farther than this from their voxel mean are rejected.
  double max_correspondence_distance=1.0;
  std::size_t covariance_neighbors=20;
  double covariance_epsilon=1e-3;
  double translation_tolerance=1e-7;
  double rotation_tolerance=1e-7;
  // Also converge when the Gauss-Newton model predicts a cost decrease of at most
  // this fraction of the current weighted cost (0 disables it).
  double relative_cost_tolerance=1e-6;
  RobustKernel robust_kernel=RobustKernel::none;
  double robust_scale=1.0;
  std::size_t threads=1;  // results do not depend on it
};

namespace detail {
inline void validate_vgicp(const VGICPOptions& o) {
  if(!(o.voxel_size>0)||!std::isfinite(o.voxel_size)||o.max_iterations==0||!(o.max_correspondence_distance>0)||
     std::isnan(o.max_correspondence_distance)||o.covariance_neighbors<3||!(o.covariance_epsilon>0)||!(o.covariance_epsilon<=1)||
     !std::isfinite(o.translation_tolerance)||o.translation_tolerance<0||!std::isfinite(o.rotation_tolerance)||o.rotation_tolerance<0||
     !std::isfinite(o.relative_cost_tolerance)||o.relative_cost_tolerance<0||
     (o.neighbor_voxels!=1&&o.neighbor_voxels!=7&&o.neighbor_voxels!=27))
    throw std::invalid_argument("invalid VGICP options");
  validate_robust(o.robust_kernel,o.robust_scale);
}
}

// VGICP against a prebuilt voxel map (reusable across scans, e.g. a local map).
// Each source point corresponds to the voxel containing its transformed position
// (or the nearest voxel mean among options.neighbor_voxels voxels);
// the residual mean - T p is weighted by (C_voxel + R C_p R^T)^-1. Here `rmse`
// and `fitness` refer to these voxel correspondences (distance to the voxel
// mean), because the map keeps no points.
template<class S>
RegistrationResult vgicp(const PointCloud<S>& source,const GaussianVoxelMap& target,
 const VGICPOptions& options={},const Eigen::Matrix4d& initial=Eigen::Matrix4d::Identity()) {
  detail::validate_vgicp(options);
  detail::validate_rigid(initial,"VGICP initial transform must be rigid");
  if(!source.points.allFinite())throw std::invalid_argument("nonfinite VGICP coordinates");
  if(source.size()<options.covariance_neighbors)throw std::invalid_argument("VGICP needs at least covariance_neighbors source points");
  if(std::abs(target.voxel_size()-options.voxel_size)>0)throw std::invalid_argument("voxel map size differs from options.voxel_size");
  KDTree<S> source_tree(source,16,options.threads);
  const auto source_cov=detail::gicp_covariances(source,source_tree,options.covariance_neighbors,options.covariance_epsilon,options.threads);
  const double max_sq=options.max_correspondence_distance*options.max_correspondence_distance;
  RegistrationResult result;result.transformation=initial;
  detail::gauss_newton(source.size(),options.max_iterations,options.rotation_tolerance,options.translation_tolerance,options.relative_cost_tolerance,options.threads,result,
    [&](std::size_t i,const Eigen::Matrix3d& r,const Eigen::Vector3d& t,detail::LinearSystem& p){
      const Eigen::Vector3d moved=r*source.points.col(static_cast<Eigen::Index>(i)).template cast<double>()+t;
      if(!moved.allFinite())throw std::overflow_error("VGICP transformed coordinate overflow");
      const auto* voxel=target.nearest(moved,options.neighbor_voxels);
      if(!voxel)return false;
      const Eigen::Vector3d residual=voxel->mean-moved;
      if(!(residual.squaredNorm()<=max_sq))return false;
      Eigen::Matrix3d weight=(voxel->covariance+r*source_cov[i]*r.transpose()).inverse();
      if(options.robust_kernel!=RobustKernel::none)
        weight*=detail::robust_weight(options.robust_kernel,options.robust_scale,std::sqrt(std::max(0.0,residual.dot(weight*residual))));
      Eigen::Matrix<double,3,6> jacobian;
      jacobian.leftCols<3>()=detail::skew(moved);jacobian.rightCols<3>()=-Eigen::Matrix3d::Identity();
      p.h.noalias()+=jacobian.transpose()*weight*jacobian;
      p.b.noalias()+=jacobian.transpose()*weight*residual;
      p.cost+=residual.dot(weight*residual);
      return true;
    });
  const Eigen::Matrix3d r=result.transformation.topLeftCorner<3,3>();
  const Eigen::Vector3d t=result.transformation.topRightCorner<3,1>();
  double scale=0,scaled_sum=0;std::size_t accepted=0;
  for(Eigen::Index i=0;i<source.points.cols();++i){
    const Eigen::Vector3d p=r*source.points.col(i).template cast<double>()+t;
    const auto* voxel=target.nearest(p,options.neighbor_voxels);
    if(!voxel)continue;
    const double distance=(voxel->mean-p).stableNorm();
    if(!(distance<=options.max_correspondence_distance))continue;
    ++accepted;
    if(distance>scale){const double ratio=scale/distance;scaled_sum=scaled_sum*ratio*ratio+1;scale=distance;}
    else if(scale>0){const double ratio=distance/scale;scaled_sum+=ratio*ratio;}
  }
  result.correspondences=accepted;
  result.fitness=source.empty()?0:static_cast<double>(accepted)/static_cast<double>(source.size());
  result.rmse=accepted?scale*std::sqrt(scaled_sum/static_cast<double>(accepted)):std::numeric_limits<double>::infinity();
  return result;
}

// Builds the target voxel map (covariances from covariance_neighbors nearest
// neighbours) and registers. `rmse` and `fitness` are Euclidean nearest target
// distances within max_correspondence_distance, comparable with icp() and gicp().
template<class S,class T>
RegistrationResult vgicp(const PointCloud<S>& source,const PointCloud<T>& target,
 const VGICPOptions& options={},const Eigen::Matrix4d& initial=Eigen::Matrix4d::Identity()) {
  detail::validate_vgicp(options);
  if(!target.points.allFinite())throw std::invalid_argument("nonfinite VGICP coordinates");
  if(target.size()<options.covariance_neighbors)throw std::invalid_argument("VGICP needs at least covariance_neighbors target points");
  KDTree<T> target_tree(target,16,options.threads);
  const GaussianVoxelMap map(target,detail::gicp_covariances(target,target_tree,options.covariance_neighbors,options.covariance_epsilon,options.threads),
                             options.voxel_size);
  auto result=vgicp(source,map,options,initial);
  detail::euclidean_metrics(source,target,target_tree,options.max_correspondence_distance,result);
  return result;
}
}
