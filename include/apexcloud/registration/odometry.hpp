// SPDX-License-Identifier: MIT
#pragma once
#include <apexcloud/registration/vgicp.hpp>
#include <apexcloud/registration/deskew.hpp>
#include <apexcloud/filters/filters.hpp>
#include <cmath>
#include <deque>
#include <optional>
#include <stdexcept>
#include <vector>

namespace apexcloud {
struct LocalMapOdometryOptions {
  double scan_voxel=0.25;  // voxel filter applied to every (deskewed) scan
  // Local map: the last `keyframes` keyframes, as a VGICP voxel map. A frame
  // becomes a keyframe when it has moved keyframe_translation metres or turned
  // keyframe_rotation radians from the last keyframe.
  std::size_t keyframes=20;
  double keyframe_translation=1.0;
  double keyframe_rotation=0.25;
  // voxel_size is the map voxel. The step tolerances default to 1e-4 (rad, m):
  // voxel correspondences can switch back and forth at much smaller steps, and
  // Gauss-Newton then cycles until max_iterations without improving the pose.
  VGICPOptions registration=default_registration();
  static VGICPOptions default_registration() {VGICPOptions o;o.translation_tolerance=o.rotation_tolerance=1e-4;return o;}
};

struct OdometryStep {
  Eigen::Matrix4d pose=Eigen::Matrix4d::Identity();      // sensor pose in the first frame's coordinates
  Eigen::Matrix4d relative=Eigen::Matrix4d::Identity();  // motion since the previous frame
  RegistrationResult registration;                       // empty for the first frame
  bool keyframe=false;
};

// Scan-to-local-map LiDAR odometry. Each scan is optionally deskewed with the
// constant-velocity prediction, voxel-filtered, and registered by VGICP to a
// voxel map of the recent keyframes, starting from the constant-velocity guess
// (the last motion scaled to the new frame interval). Keyframes keep their
// filtered points and local covariances in map coordinates; the map is rebuilt
// when a keyframe is added. A frame whose registration does not converge is
// reported (registration.converged == false) and its pose is still used, as
// a scan-to-scan pipeline would; callers decide how to react.
class LocalMapOdometry {
public:
  explicit LocalMapOdometry(const LocalMapOdometryOptions& options={}) : options_(options) {
    if(!(options.scan_voxel>0)||!std::isfinite(options.scan_voxel)||options.keyframes==0||
       !(options.keyframe_translation>=0)||!std::isfinite(options.keyframe_translation)||
       !(options.keyframe_rotation>=0)||!std::isfinite(options.keyframe_rotation))
      throw std::invalid_argument("invalid local-map odometry options");
    detail::validate_vgicp(options.registration);
  }

  // `stamp` is the scan's reference time in seconds (strictly increasing).
  // `times`, when not empty, holds every point's time in seconds relative to
  // `stamp` and enables deskewing.
  template<class S>
  OdometryStep add(const PointCloud<S>& scan,double stamp,const Eigen::VectorXd& times=Eigen::VectorXd()) {
    if(!std::isfinite(stamp)||(frames_>0&&!(stamp>stamp_)))throw std::invalid_argument("odometry stamps must be finite and increasing");
    if(times.size()!=0&&static_cast<std::size_t>(times.size())!=scan.size())throw std::invalid_argument("odometry needs one time per point");
    OdometryStep step;
    Eigen::Matrix4d motion=Eigen::Matrix4d::Identity();
    if(frames_>1)motion=se3_exp(se3_log(velocity_)*((stamp-stamp_)/interval_));
    // Non-finite points (and their times) are dropped before deskewing.
    std::vector<Eigen::Index> finite;finite.reserve(scan.size());
    for(Eigen::Index i=0;i<scan.points.cols();++i)if(scan.points.col(i).allFinite())finite.push_back(i);
    PointCloud<double> cloud(finite.size());Eigen::VectorXd kept(times.size()?static_cast<Eigen::Index>(finite.size()):0);
    for(std::size_t i=0;i<finite.size();++i){
      cloud.points.col(static_cast<Eigen::Index>(i))=scan.points.col(finite[i]).template cast<double>();
      if(times.size())kept[static_cast<Eigen::Index>(i)]=times[finite[i]];
    }
    if(times.size()!=0&&frames_>0)cloud=deskew(cloud,kept,motion,stamp-stamp_,options_.registration.threads);
    cloud=voxel_downsample(cloud,options_.scan_voxel);
    if(frames_==0){
      step.keyframe=true;add_keyframe(cloud,pose_);
    }else{
      step.registration=vgicp(cloud,*map_,options_.registration,pose_*motion);
      step.pose=step.registration.transformation;
      step.relative=pose_.inverse()*step.pose;
      velocity_=step.relative;interval_=stamp-stamp_;pose_=step.pose;
      const Eigen::Matrix4d since=keyframe_pose_.inverse()*pose_;
      if(since.topRightCorner<3,1>().norm()>=options_.keyframe_translation||
         Eigen::AngleAxisd(Eigen::Matrix3d(since.topLeftCorner<3,3>())).angle()>=options_.keyframe_rotation){
        step.keyframe=true;add_keyframe(cloud,pose_);
      }
    }
    step.pose=pose_;stamp_=stamp;++frames_;
    return step;
  }
  const Eigen::Matrix4d& pose() const {return pose_;}
  std::size_t keyframes() const {return keyframes_.size();}
  const GaussianVoxelMap& map() const {
    if(!map_)throw std::logic_error("the local map is empty before the first scan");
    return *map_;
  }

private:
  struct Keyframe {PointCloud<double> points;std::vector<Eigen::Matrix3d> covariances;};
  void add_keyframe(const PointCloud<double>& cloud,const Eigen::Matrix4d& pose) {
    const auto& o=options_.registration;
    if(cloud.size()<o.covariance_neighbors)throw std::invalid_argument("scan has fewer filtered points than covariance_neighbors");
    const KDTree<double> tree(cloud,16,o.threads);
    auto covariances=detail::gicp_covariances(cloud,tree,o.covariance_neighbors,o.covariance_epsilon,o.threads);
    const Eigen::Matrix3d r=pose.topLeftCorner<3,3>();
    Keyframe k;k.points=cloud;k.points.points=(r*cloud.points).colwise()+pose.topRightCorner<3,1>();
    for(auto& c:covariances)c=r*c*r.transpose();
    k.covariances=std::move(covariances);
    keyframes_.push_back(std::move(k));
    if(keyframes_.size()>options_.keyframes)keyframes_.pop_front();
    keyframe_pose_=pose;
    std::size_t total=0;for(const auto& f:keyframes_)total+=f.points.size();
    PointCloud<double> merged(total);std::vector<Eigen::Matrix3d> covs;covs.reserve(total);
    Eigen::Index at=0;
    for(const auto& f:keyframes_){
      merged.points.middleCols(at,static_cast<Eigen::Index>(f.points.size()))=f.points.points;at+=static_cast<Eigen::Index>(f.points.size());
      covs.insert(covs.end(),f.covariances.begin(),f.covariances.end());
    }
    map_.emplace(merged,covs,o.voxel_size);
  }
  LocalMapOdometryOptions options_;
  Eigen::Matrix4d pose_=Eigen::Matrix4d::Identity(),velocity_=Eigen::Matrix4d::Identity(),keyframe_pose_=Eigen::Matrix4d::Identity();
  double stamp_=0,interval_=1;
  std::size_t frames_=0;
  std::deque<Keyframe> keyframes_;
  std::optional<GaussianVoxelMap> map_;
};
}
