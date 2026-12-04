// Initialisation-free registration: voxel filter, normals, FPFH, feature RANSAC,
// then GICP refinement. Usage: apexcloud_registration [source.ply target.ply
// [voxel]]; without files it registers a synthetic scene and a noisy, moved copy
// of it under a known large motion and exits nonzero if the motion is not recovered.
#include <apexcloud/apexcloud.hpp>
#include <iostream>
#include <cmath>
#include <cstdint>

namespace {
// Portable generator (splitmix64): std distributions differ between standard
// libraries, and the synthetic check must see the same scene everywhere.
struct Random {
  std::uint64_t state;
  double operator()() {  // uniform in [0, 1)
    std::uint64_t z=(state+=0x9e3779b97f4a7c15ULL);
    z=(z^(z>>30))*0xbf58476d1ce4e5b9ULL;z=(z^(z>>27))*0x94d049bb133111ebULL;z^=z>>31;
    return static_cast<double>(z>>11)*0x1p-53;
  }
  double gaussian() {return std::sqrt(-2*std::log(1-(*this)()))*std::cos(2*3.14159265358979323846*(*this)());}
};
apexcloud::PointCloud<double> scene(std::uint64_t seed) {
  Random u{seed};const double pi=3.14159265358979323846;
  std::vector<Eigen::Vector3d> p;
  for(int i=0;i<6000;++i)p.emplace_back(12*u(),12*u(),0);                                  // ground
  for(int i=0;i<2500;++i)p.emplace_back(0,12*u(),4*u());                                  // wall
  for(int i=0;i<1500;++i){const double a=u(),b=u();const int f=i%3;                       // box
    if(f==0)p.emplace_back(4+2*a,6+1.5*b,2);else if(f==1)p.emplace_back(4+2*a,6,2*b);else p.emplace_back(6,6+1.5*a,2*b);}
  for(int i=0;i<2000;++i){const double t=2*pi*u(),z=2*u()-1,r=std::sqrt(1-z*z);          // sphere
    p.emplace_back(9+1.2*r*std::cos(t),3+1.2*r*std::sin(t),1.2+1.2*z);}
  for(int i=0;i<1500;++i){const double t=2*pi*u();p.emplace_back(2.5+0.6*std::cos(t),9.5+0.6*std::sin(t),3*u());}  // pole
  apexcloud::PointCloud<double> c(p.size());for(std::size_t i=0;i<p.size();++i)c.points.col(static_cast<Eigen::Index>(i))=p[i];
  return c;
}
}

int main(int argc,char** argv) {
 try {
  apexcloud::PointCloud<double> source,target;double voxel=0.3;
  Eigen::Matrix4d truth=Eigen::Matrix4d::Identity();const bool synthetic=argc<3;
  if(synthetic){
    target=scene(1);
    truth.topLeftCorner<3,3>()=Eigen::AngleAxisd(1.9,Eigen::Vector3d(0.1,0.2,1).normalized()).toRotationMatrix();
    truth.topRightCorner<3,1>()<<6,-4,1;
    // The same surfaces moved by truth^-1, with 5 mm Gaussian noise.
    source=scene(1);const Eigen::Matrix4d inv=truth.inverse();
    source.points=(inv.topLeftCorner<3,3>()*source.points).colwise()+inv.topRightCorner<3,1>();
    Random noise{2};
    for(Eigen::Index i=0;i<source.points.size();++i)source.points.data()[i]+=0.005*noise.gaussian();
  }else{
    source=apexcloud::read_ply<double>(argv[1]);target=apexcloud::read_ply<double>(argv[2]);
    if(argc>3)voxel=std::stod(argv[3]);
  }
  // Coarse clouds for the global stage, finer ones for refinement.
  const auto src=apexcloud::voxel_downsample(apexcloud::remove_nonfinite(source),voxel);
  const auto tgt=apexcloud::voxel_downsample(apexcloud::remove_nonfinite(target),voxel);
  const auto sn=apexcloud::estimate_normals(src,20),tn=apexcloud::estimate_normals(tgt,20);
  const auto sf=apexcloud::compute_fpfh(src,sn.normals,5*voxel),tf=apexcloud::compute_fpfh(tgt,tn.normals,5*voxel);
  apexcloud::FeatureRANSACOptions ransac;ransac.max_correspondence_distance=1.5*voxel;
  const auto coarse=apexcloud::feature_ransac(src,sf.histograms,tgt,tf.histograms,ransac);
  if(!coarse.converged)throw std::runtime_error("feature RANSAC found no consensus");
  apexcloud::GICPOptions gicp;gicp.max_correspondence_distance=2*voxel;
  const auto fine=apexcloud::gicp(apexcloud::voxel_downsample(source,voxel/3),apexcloud::voxel_downsample(target,voxel/3),gicp,coarse.transformation);
  std::cout<<"matches="<<coarse.matches.size()<<" inliers="<<coarse.correspondences<<" ransac_iterations="<<coarse.iterations
           <<" gicp_iterations="<<fine.iterations<<" rmse="<<fine.rmse<<"\nsource->target=\n"<<fine.transformation<<'\n';
  if(synthetic){
    const Eigen::Matrix4d e=truth.inverse()*fine.transformation;
    const double angle=Eigen::AngleAxisd(Eigen::Matrix3d(e.topLeftCorner<3,3>())).angle(),offset=e.topRightCorner<3,1>().norm();
    std::cout<<"error: "<<angle<<" rad, "<<offset<<" m\n";
    if(angle>0.01||offset>0.05){std::cerr<<"synthetic motion not recovered\n";return 1;}
  }
 } catch(const std::exception& error) {std::cerr<<error.what()<<'\n';return 1;}
}
