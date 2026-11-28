#pragma once
#include <apexcloud/spatial/kdtree.hpp>
#include <Eigen/SVD>
#include <Eigen/Geometry>
#include <limits>

namespace apexcloud {
struct ICPOptions {
  std::size_t max_iterations=50;
  double max_correspondence_distance=1.0;
  double translation_tolerance=1e-7;
  double rotation_tolerance=1e-7;
};
struct RegistrationResult {
  Eigen::Matrix4d transformation=Eigen::Matrix4d::Identity(); // source -> target
  double rmse=std::numeric_limits<double>::infinity();
  double fitness=0; // accepted source points / all source points
  std::size_t correspondences=0,iterations=0;
  bool converged=false;
};
// Local point-to-point ICP with SVD rigid fits. Planar sets are allowed; collinear
// and coincident fits are rejected. Many source points may match one target point.
// Result metrics are reevaluated at the final returned transformation.
template<class S,class T>
RegistrationResult icp(const PointCloud<S>& source,const PointCloud<T>& target,
 const ICPOptions& options={},const Eigen::Matrix4d& initial=Eigen::Matrix4d::Identity()) {
  if (options.max_iterations==0 || !(options.max_correspondence_distance>0) ||
      !std::isfinite(options.max_correspondence_distance) ||
      !std::isfinite(options.translation_tolerance) || options.translation_tolerance<0 ||
      !std::isfinite(options.rotation_tolerance) || options.rotation_tolerance<0)
    throw std::invalid_argument("invalid ICP options");
  const Eigen::Matrix3d rotation=initial.topLeftCorner<3,3>();
  if (!initial.allFinite() || !initial.row(3).isApprox(Eigen::RowVector4d(0,0,0,1),1e-10) ||
      !(rotation.transpose()*rotation).isApprox(Eigen::Matrix3d::Identity(),1e-8) ||
      std::abs(rotation.determinant()-1)>1e-8)
    throw std::invalid_argument("ICP initial transform must be rigid");
  if (!source.points.allFinite()) throw std::invalid_argument("nonfinite source coordinates");
  KDTree<T> tree(target);
  RegistrationResult result;result.transformation=initial;
  std::vector<Eigen::Vector3d> from,to;
  from.reserve(source.size());to.reserve(source.size());
  auto collect=[&]() {
    from.clear();to.clear();double scale=0,scaled_sum=0;
    for (Eigen::Index i=0;i<source.points.cols();++i) {
      Eigen::Vector3d p=result.transformation.topLeftCorner<3,3>()*source.points.col(i).template cast<double>()+
                        result.transformation.topRightCorner<3,1>();
      if (!p.allFinite()) throw std::overflow_error("ICP transformed coordinate overflow");
      auto neighbor=tree.nearest(p);
      if (!neighbor) continue;
      const Eigen::Vector3d match=target.points.col(static_cast<Eigen::Index>(neighbor->index)).template cast<double>();
      const double distance=(p-match).stableNorm();
      if (distance<=options.max_correspondence_distance) {
        from.push_back(p);to.push_back(match);
        if (distance>scale) {
          const double ratio=scale/distance;
          scaled_sum=scaled_sum*ratio*ratio+1;scale=distance;
        } else if (scale>0) {const double ratio=distance/scale;scaled_sum+=ratio*ratio;}
      }
    }
    result.correspondences=from.size();
    result.fitness=source.empty()?0:static_cast<double>(from.size())/static_cast<double>(source.size());
    result.rmse=from.empty()?std::numeric_limits<double>::infinity():scale*std::sqrt(scaled_sum/static_cast<double>(from.size()));
  };
  for (std::size_t iter=0;iter<options.max_iterations;++iter) {
    collect();
    if (from.size()<3) break;
    Eigen::Vector3d a=Eigen::Vector3d::Zero(),b=Eigen::Vector3d::Zero();
    for (std::size_t i=0;i<from.size();++i) {
      const double weight=1.0/static_cast<double>(i+1);
      a=a*(1-weight)+from[i]*weight;b=b*(1-weight)+to[i]*weight;
    }
    Eigen::Matrix3d cross=Eigen::Matrix3d::Zero();
    for (std::size_t i=0;i<from.size();++i) cross.noalias()+=(from[i]-a)*(to[i]-b).transpose();
    if (!cross.allFinite()) throw std::overflow_error("ICP fit moment exceeds double precision range");
    Eigen::JacobiSVD<Eigen::Matrix3d> svd(cross,Eigen::ComputeFullU|Eigen::ComputeFullV);
    if (!svd.singularValues().allFinite() || !(svd.singularValues()[0]>0) ||
        svd.singularValues()[1]<=svd.singularValues()[0]*1e-12) break;
    Eigen::Matrix3d sign=Eigen::Matrix3d::Identity();
    sign(2,2)=(svd.matrixV()*svd.matrixU().transpose()).determinant()<0?-1:1;
    const Eigen::Matrix3d r=svd.matrixV()*sign*svd.matrixU().transpose();
    const Eigen::Vector3d t=b-r*a;
    Eigen::Matrix4d delta=Eigen::Matrix4d::Identity();
    delta.topLeftCorner<3,3>()=r;delta.topRightCorner<3,1>()=t;
    result.transformation=delta*result.transformation;
    result.iterations=iter+1;
    const double angle=std::acos(std::clamp((r.trace()-1)*0.5,-1.0,1.0));
    if (t.norm()<=options.translation_tolerance && angle<=options.rotation_tolerance) {
      result.converged=true;break;
    }
  }
  collect();return result;
}
}
