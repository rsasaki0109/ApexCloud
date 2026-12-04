// SPDX-License-Identifier: MIT
#pragma once
#include <apexcloud/core/cloud.hpp>
#include <apexcloud/parallel/parallel.hpp>
#include <Eigen/Geometry>
#include <cmath>
#include <stdexcept>

namespace apexcloud {
// Rigid motions as 6-vectors (rotation vector omega, then rho) with the SE(3)
// exponential exp([omega]x, rho) = [R(omega), V(omega) rho]. log is its inverse
// for rotation angles below pi.
using Twist=Eigen::Matrix<double,6,1>;
namespace detail {
// V(omega) = I + (1 - cos t)/t^2 [w]x + (t - sin t)/t^3 [w]x^2, t = |omega|,
// with Taylor coefficients near zero.
inline Eigen::Matrix3d se3_left_jacobian(const Eigen::Vector3d& omega) {
  const double t2=omega.squaredNorm(),t=std::sqrt(t2);
  Eigen::Matrix3d w;w<<0,-omega.z(),omega.y(),omega.z(),0,-omega.x(),-omega.y(),omega.x(),0;
  double a,b;
  if(t<1e-4){a=0.5-t2/24;b=1.0/6-t2/120;}
  else{a=(1-std::cos(t))/t2;b=(t-std::sin(t))/(t2*t);}
  return Eigen::Matrix3d::Identity()+a*w+b*w*w;
}
}
inline Eigen::Matrix4d se3_exp(const Twist& xi) {
  if(!xi.allFinite())throw std::invalid_argument("se3_exp needs a finite twist");
  const Eigen::Vector3d omega=xi.head<3>(),rho=xi.tail<3>();
  Eigen::Matrix4d t=Eigen::Matrix4d::Identity();
  const double angle=omega.norm();
  t.topLeftCorner<3,3>()=angle>0?Eigen::AngleAxisd(angle,omega/angle).toRotationMatrix():Eigen::Matrix3d::Identity();
  t.topRightCorner<3,1>()=detail::se3_left_jacobian(omega)*rho;
  return t;
}
inline Twist se3_log(const Eigen::Matrix4d& t) {
  if(!t.allFinite())throw std::invalid_argument("se3_log needs a finite transform");
  const Eigen::AngleAxisd aa(Eigen::Matrix3d(t.topLeftCorner<3,3>()));
  const Eigen::Vector3d omega=aa.angle()*aa.axis();
  Twist xi;xi.head<3>()=omega;
  xi.tail<3>()=detail::se3_left_jacobian(omega).inverse()*t.topRightCorner<3,1>();
  return xi;
}

// Removes intra-scan motion under a constant-velocity model. `motion` is the
// sensor's rigid motion over `duration` seconds: the pose at reference time +
// duration expressed in the sensor frame at the reference time (for example the
// previous frame-to-frame estimate and the frame interval). `times` holds each
// point's measurement time in seconds relative to the reference time (negative
// before it). A point measured at time t is mapped into the reference frame by
// exp((t / duration) log(motion)). Channels are copied unchanged; the result does
// not depend on `threads` (0 = hardware concurrency).
template<class S,class Derived>
PointCloud<S> deskew(const PointCloud<S>& cloud,const Eigen::MatrixBase<Derived>& times,const Eigen::Matrix4d& motion,
                     double duration,std::size_t threads=1) {
  const auto n=cloud.size();
  if(static_cast<std::size_t>(times.size())!=n)throw std::invalid_argument("deskew needs one time per point");
  if(!std::isfinite(duration)||!(duration>0))throw std::invalid_argument("deskew duration must be positive and finite");
  const Eigen::Matrix3d r=motion.topLeftCorner<3,3>();
  if(!motion.allFinite()||!motion.row(3).isApprox(Eigen::RowVector4d(0,0,0,1),1e-10)||
     !(r.transpose()*r).isApprox(Eigen::Matrix3d::Identity(),1e-8)||std::abs(r.determinant()-1)>1e-8)
    throw std::invalid_argument("deskew motion must be rigid");
  if(Eigen::AngleAxisd(r).angle()>=3.0)throw std::invalid_argument("deskew motion rotation must be below 3 rad");
  if(!cloud.points.allFinite())throw std::invalid_argument("deskew needs finite coordinates");
  for(Eigen::Index i=0;i<times.size();++i)if(!std::isfinite(static_cast<double>(times[i])))throw std::invalid_argument("deskew times must be finite");
  const Twist rate=se3_log(motion)/duration;
  PointCloud<S> out=cloud;
  const std::size_t chunks=std::max<std::size_t>(1,std::min<std::size_t>(n,64));
  parallel_for(chunks,[&](std::size_t chunk){
    for(auto i=n*chunk/chunks;i<n*(chunk+1)/chunks;++i){
      const auto k=static_cast<Eigen::Index>(i);
      const Eigen::Matrix4d pose=se3_exp(rate*static_cast<double>(times[k]));
      const Eigen::Vector3d p=pose.topLeftCorner<3,3>()*cloud.points.col(k).template cast<double>()+pose.topRightCorner<3,1>();
      out.points.col(k)=p.template cast<S>();
    }
  },threads==0?0:std::min(threads,chunks));
  return out;
}
}
