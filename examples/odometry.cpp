// Scan-to-local-map LiDAR odometry with LocalMapOdometry (VGICP against a voxel
// map of recent keyframes, optional deskew).
// Usage: apexcloud_odometry [frames.txt [time_field time_scale time_offset]]
//   frames.txt: one line per scan, "scan.ply timestamp_seconds". With a time
//   field, each point's time is field * time_scale + time_offset seconds relative
//   to the timestamp, and scans are deskewed. Prints "timestamp tx ty tz qx qy qz qw"
//   (TUM trajectory format) per frame.
// Without arguments it tracks a synthetic sensor moving through a static scene
// and exits nonzero if the final pose is off by more than 5 cm or 0.2 degrees
// (the 14.4 m path is tracked to about 1 cm).
#include <apexcloud/apexcloud.hpp>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>

namespace {
struct Random {  // splitmix64, portable across standard libraries
  std::uint64_t state;
  double operator()() {
    std::uint64_t z=(state+=0x9e3779b97f4a7c15ULL);
    z=(z^(z>>30))*0xbf58476d1ce4e5b9ULL;z=(z^(z>>27))*0x94d049bb133111ebULL;z^=z>>31;
    return static_cast<double>(z>>11)*0x1p-53;
  }
};
// A corridor with a floor, two walls, pillars and a ceiling segment.
apexcloud::PointCloud<double> corridor(std::uint64_t seed) {
  Random u{seed};std::vector<Eigen::Vector3d> p;
  for(int i=0;i<30000;++i)p.emplace_back(-5+40*u(),-4+8*u(),0);
  for(int i=0;i<15000;++i)p.emplace_back(-5+40*u(),-4,3*u());
  for(int i=0;i<15000;++i)p.emplace_back(-5+40*u(),4,3*u());
  for(int i=0;i<6000;++i)p.emplace_back(-5+20*u(),-4+8*u(),3);
  for(int k=0;k<8;++k)for(int i=0;i<1500;++i){const double t=6.283185307179586*u();
    p.emplace_back(4.0*k+0.3*std::cos(t),(k%2?2.0:-2.0)+0.3*std::sin(t),3*u());}
  apexcloud::PointCloud<double> c(p.size());for(std::size_t i=0;i<p.size();++i)c.points.col(static_cast<Eigen::Index>(i))=p[i];
  return c;
}
void print(double stamp,const Eigen::Matrix4d& pose) {
  const Eigen::Quaterniond q(Eigen::Matrix3d(pose.topLeftCorner<3,3>()));
  std::cout<<std::fixed<<std::setprecision(6)<<stamp<<' '<<pose(0,3)<<' '<<pose(1,3)<<' '<<pose(2,3)<<' '
           <<q.x()<<' '<<q.y()<<' '<<q.z()<<' '<<q.w()<<'\n';
}
}

int main(int argc,char** argv) {
 try {
  apexcloud::LocalMapOdometryOptions options;
  if(argc<2){
    // Synthetic: 0.5 m and 0.01 rad per 0.1 s frame; alternate scans resampled.
    options.scan_voxel=0.2;options.registration.voxel_size=0.6;
    apexcloud::LocalMapOdometry odometry(options);
    Eigen::Matrix4d step=Eigen::Matrix4d::Identity(),pose=Eigen::Matrix4d::Identity();
    step.topLeftCorner<3,3>()=Eigen::AngleAxisd(0.01,Eigen::Vector3d::UnitZ()).toRotationMatrix();step(0,3)=0.5;
    const auto a=corridor(1),b=corridor(2);
    for(int i=0;i<30;++i){
      if(i)pose=pose*step;
      auto scan=i%2?b:a;const Eigen::Matrix4d inv=pose.inverse();
      scan.points=(inv.topLeftCorner<3,3>()*scan.points).colwise()+inv.topRightCorner<3,1>();
      print(0.1*i,odometry.add(scan,0.1*i).pose);
    }
    const Eigen::Matrix4d e=pose.inverse()*odometry.pose();
    const double angle=Eigen::AngleAxisd(Eigen::Matrix3d(e.topLeftCorner<3,3>())).angle(),offset=e.topRightCorner<3,1>().norm();
    std::cerr<<"final error: "<<angle<<" rad, "<<offset<<" m over "<<pose.topRightCorner<3,1>().norm()<<" m; keyframes in map "<<odometry.keyframes()<<'\n';
    if(angle>0.2*3.14159265358979323846/180||offset>0.05){std::cerr<<"synthetic trajectory not recovered\n";return 1;}
    return 0;
  }
  std::string field;double scale=1,offset=0;
  if(argc>2){field=argv[2];if(argc>3)scale=std::stod(argv[3]);if(argc>4)offset=std::stod(argv[4]);}
  apexcloud::LocalMapOdometry odometry(options);
  std::ifstream list(argv[1]);if(!list)throw std::runtime_error("cannot open frame list");
  std::string line;
  while(std::getline(list,line)){
    if(line.empty())continue;
    std::istringstream in(line);std::string path;double stamp=0;
    if(!(in>>path>>stamp))throw std::runtime_error("frame list lines are 'scan.ply timestamp'");
    const auto scan=apexcloud::read_ply<double>(path);
    Eigen::VectorXd times;
    if(!field.empty()){
      const auto found=scan.attributes.find(field);
      if(found==scan.attributes.end())throw std::runtime_error(path+": no field "+field);
      times=(found->second.row(0).transpose()*scale).array()+offset;
    }
    const auto step=odometry.add(scan,stamp,times);
    if(!step.registration.converged&&step.registration.iterations>0)std::cerr<<path<<": registration did not converge\n";
    print(stamp,step.pose);
  }
 } catch(const std::exception& error) {std::cerr<<error.what()<<'\n';return 1;}
}
