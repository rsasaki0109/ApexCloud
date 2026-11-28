#include <apexcloud/registration/icp.hpp>
#include <iostream>
#include <random>
#include <stdexcept>
static void check(bool ok) {if(!ok)throw std::runtime_error("registration check failed");}
int main() {
  apexcloud::PointCloud<double> source(100);
  std::mt19937 random(17);std::uniform_real_distribution<double>d(-3,3);
  for(int i=0;i<100;++i)source.points.col(i)<<d(random),d(random),d(random);
  Eigen::Matrix4d truth=Eigen::Matrix4d::Identity();
  truth.topLeftCorner<3,3>()=Eigen::AngleAxisd(0.03,Eigen::Vector3d(1,2,3).normalized()).toRotationMatrix();
  truth.topRightCorner<3,1>()<<0.03,-0.05,0.02;
  const auto target=apexcloud::transform(source,truth);
  const auto fit=apexcloud::icp(source,target);
  check(fit.converged && fit.transformation.isApprox(truth,1e-8) && fit.rmse<1e-8 && fit.fitness==1);
  auto empty=apexcloud::icp(apexcloud::PointCloud<float>{},target);
  check(!empty.converged && empty.correspondences==0 && std::isinf(empty.rmse));
  apexcloud::PointCloud<double> line(10);
  for(int i=0;i<10;++i)line.points.col(i)<<i,0,0;
  auto degenerate=apexcloud::icp(line,line);
  check(!degenerate.converged);
  Eigen::Matrix4d scaled=Eigen::Matrix4d::Identity();scaled(0,0)=2;
  bool threw=false;try{apexcloud::icp(source,target,{},scaled);}catch(const std::invalid_argument&){threw=true;}
  check(threw);
  // Squared distances overflow double, but the final RMSE is representable.
  apexcloud::PointCloud<double> huge_source(1),huge_target(1);
  huge_source.points.col(0)<<1e200,0,0;huge_target.points.setZero();
  apexcloud::ICPOptions options;options.max_correspondence_distance=1.5e200;
  auto huge=apexcloud::icp(huge_source,huge_target,options);
  check(huge.correspondences==1 && std::abs(huge.rmse/1e200-1)<1e-12);
  std::cout<<"registration passed\n";
}
