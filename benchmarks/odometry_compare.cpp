// SPDX-License-Identifier: MIT
// Scan-to-scan LiDAR odometry on a real sequence: ApexCloud GICP (1 and 4
// threads) versus small_gicp GICP (1 thread, benchmark-only dependency).
//
// Input: a manifest with one line per frame, "path r00 r01 r02 r03 r10 ... r23",
// the PLY scan and its ground-truth T_world_sensor (row-major 3x4). Every scan is
// voxel-downsampled at --voxel metres once, outside the timing, with the same
// ApexCloud filter for both libraries. Each frame i is registered to frame i-1
// with the previous estimated relative motion as the initial guess (constant
// velocity; identity for the first pair). Both libraries use plane-to-plane GICP
// with 20-neighbour covariances regularised to (1e-3, 1, 1), the same
// correspondence distance, iteration limit and step tolerances. A pair's time is
// end to end: both trees, both covariance sets and the solve.
//
// Per pair the harness records the relative-pose error against ground truth and
// the agreement with the other library; per run it accumulates the trajectory and
// reports the final drift. A run fails if any pair's relative-pose error exceeds
// --max-translation-error / --max-rotation-error (scans are not motion
// compensated, so these limits include intra-scan motion).
//
// With --time-field NAME [--time-scale S], an extra ApexCloud run deskews every
// frame before registration: the PLY property NAME times S gives each point's time
// in seconds relative to the frame's pose timestamp (the optional 14th manifest
// field, in microseconds), and the motion over the frame interval is the
// previous pair's estimate (constant velocity; identity for the first frame).
// --time-offset T (seconds) is added after scaling, for fields with another origin.
// The deskew run's time per pair includes deskewing and voxelizing the source.
#include <apexcloud/registration/gicp.hpp>
#include <apexcloud/registration/deskew.hpp>
#include <apexcloud/filters/filters.hpp>
#include <apexcloud/io/io.hpp>
#include <small_gicp/points/point_cloud.hpp>
#include <small_gicp/ann/kdtree.hpp>
#include <small_gicp/util/normal_estimation.hpp>
#include <small_gicp/factors/gicp_factor.hpp>
#include <small_gicp/registration/reduction.hpp>
#include <small_gicp/registration/registration.hpp>
#include <algorithm>
#include <chrono>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

namespace {
using Cloud=apexcloud::PointCloud<double>;
using Clock=std::chrono::steady_clock;
void require(bool yes,const std::string& reason){if(!yes)throw std::runtime_error(reason);}
struct Frame {std::string path;Eigen::Matrix4d truth;Cloud cloud;std::shared_ptr<small_gicp::PointCloud> small;Cloud raw;Eigen::VectorXd times;double stamp=0;};
struct Options {double voxel=0.25,max_distance=1.0,max_translation_error=0.5,max_rotation_error=0.05,time_scale=1.0,time_offset=0.0;std::size_t frames=0;std::string time_field;};

std::pair<double,double> difference(const Eigen::Matrix4d& a,const Eigen::Matrix4d& b){
  const Eigen::Matrix4d d=a.inverse()*b;
  return {Eigen::AngleAxisd(Eigen::Matrix3d(d.topLeftCorner<3,3>())).angle(),d.topRightCorner<3,1>().norm()};
}
Eigen::Matrix4d apex_pair(const Frame& target,const Frame& source,const Options& o,const Eigen::Matrix4d& initial,std::size_t threads,std::size_t& iterations){
  apexcloud::GICPOptions g;g.max_iterations=64;g.max_correspondence_distance=o.max_distance;g.covariance_neighbors=20;
  g.covariance_epsilon=1e-3;g.translation_tolerance=1e-7;g.rotation_tolerance=1e-7;g.threads=threads;
  const auto r=apexcloud::gicp(source.cloud,target.cloud,g,initial);iterations=r.iterations;return r.transformation;
}
Eigen::Matrix4d small_pair(const Frame& target,const Frame& source,const Options& o,const Eigen::Matrix4d& initial,std::size_t& iterations){
  // Fresh copies so covariances are estimated inside the timed region, as for ApexCloud.
  auto t=std::make_shared<small_gicp::PointCloud>(*target.small),s=std::make_shared<small_gicp::PointCloud>(*source.small);
  small_gicp::KdTree<small_gicp::PointCloud> target_tree(t),source_tree(s);
  small_gicp::estimate_covariances(*t,target_tree,20);small_gicp::estimate_covariances(*s,source_tree,20);
  small_gicp::Registration<small_gicp::GICPFactor,small_gicp::SerialReduction> reg;
  reg.rejector.max_dist_sq=o.max_distance*o.max_distance;reg.optimizer.max_iterations=64;
  reg.criteria.translation_eps=1e-7;reg.criteria.rotation_eps=1e-7;
  const auto r=reg.align(*t,*s,target_tree,Eigen::Isometry3d(initial));
  iterations=r.iterations+1;return r.T_target_source.matrix();
}
} // namespace

int main(int argc,char** argv){try{
  std::string manifest;Options o;
  for(int i=1;i<argc;++i){const std::string a=argv[i];require(i+1<argc,"missing value");const std::string v=argv[++i];
    if(a=="--manifest")manifest=v;else if(a=="--voxel")o.voxel=std::stod(v);else if(a=="--max-distance")o.max_distance=std::stod(v);
    else if(a=="--max-translation-error")o.max_translation_error=std::stod(v);else if(a=="--max-rotation-error")o.max_rotation_error=std::stod(v);
    else if(a=="--frames")o.frames=std::stoull(v);else if(a=="--time-field")o.time_field=v;else if(a=="--time-scale")o.time_scale=std::stod(v);else if(a=="--time-offset")o.time_offset=std::stod(v);else throw std::runtime_error("unknown option "+a);}
  require(!manifest.empty(),"--manifest is required");
  std::vector<Frame> frames;
  {std::ifstream in(manifest);require(static_cast<bool>(in),"cannot open manifest");std::string line;
   while(std::getline(in,line)){if(line.empty())continue;std::istringstream s(line);Frame f;s>>f.path;f.truth.setIdentity();
     for(int r=0;r<3;++r)for(int c=0;c<4;++c)require(static_cast<bool>(s>>f.truth(r,c)),"manifest line needs a path and 12 numbers");
     double us=0;if(s>>us)f.stamp=us*1e-6;
     frames.push_back(std::move(f));if(o.frames&&frames.size()==o.frames)break;}}
  require(frames.size()>=3,"need at least three frames");
  for(auto& f:frames){
    const auto scan=apexcloud::read_ply<double>(f.path);Cloud xyz(scan.size());xyz.points=scan.points;
    f.cloud=apexcloud::voxel_downsample(xyz,o.voxel);
    if(!o.time_field.empty()){
      const auto found=scan.attributes.find(o.time_field);require(found!=scan.attributes.end(),"missing time field "+o.time_field);
      f.raw=xyz;f.times=(found->second.row(0).transpose()*o.time_scale).array()+o.time_offset;
    }
    std::vector<Eigen::Vector4d> p(f.cloud.size());
    for(std::size_t i=0;i<f.cloud.size();++i)p[i]<<f.cloud.points.col(static_cast<Eigen::Index>(i)),1.0;
    f.small=std::make_shared<small_gicp::PointCloud>(p);
  }
  // Path length from ground truth, for drift percentages.
  double length=0;for(std::size_t i=1;i<frames.size();++i)length+=(frames[i].truth.topRightCorner<3,1>()-frames[i-1].truth.topRightCorner<3,1>()).norm();
  std::cout<<std::setprecision(10)<<"# frames="<<frames.size()<<"; voxel="<<o.voxel<<"; max_distance="<<o.max_distance
           <<"; k=20; epsilon=1e-3; max_iterations=64; tolerances=1e-7; constant-velocity initial guess; path_length_m="<<length<<"\n";
  std::cout<<"library,threads,pair,source_points,target_points,milliseconds,iterations,rotation_error_rad,translation_error_m\n";
  struct Run {std::string name;std::size_t threads;std::vector<Eigen::Matrix4d> rel;std::vector<double> ms;};
  std::vector<Run> runs{{"apexcloud_gicp",1,{},{}},{"small_gicp_gicp",1,{},{}},{"apexcloud_gicp",4,{},{}}};
  if(!o.time_field.empty()){
    for(std::size_t i=1;i<frames.size();++i)require(frames[i].stamp>frames[i-1].stamp,"deskew needs increasing manifest timestamps");
    runs.push_back({"apexcloud_gicp_deskew",1,{},{}});
  }
  {std::size_t it=0;apex_pair(frames[0],frames[1],o,Eigen::Matrix4d::Identity(),1,it);small_pair(frames[0],frames[1],o,Eigen::Matrix4d::Identity(),it);}  // warmup
  for(auto& run:runs){
    Eigen::Matrix4d velocity=Eigen::Matrix4d::Identity();Frame deskewed_target;
    for(std::size_t i=1;i<frames.size();++i){
      std::size_t iterations=0;const auto a=Clock::now();
      Eigen::Matrix4d rel;
      if(run.name=="apexcloud_gicp_deskew"){
        // Target: frame i-1 as deskewed in the previous step (frame 0 is used as is).
        if(i==1)deskewed_target=frames[0];
        Frame source=frames[i];
        source.cloud=apexcloud::voxel_downsample(apexcloud::deskew(frames[i].raw,frames[i].times,velocity,frames[i].stamp-frames[i-1].stamp),o.voxel);
        rel=apex_pair(deskewed_target,source,o,velocity,1,iterations);
        deskewed_target=std::move(source);
      }else rel=run.name=="small_gicp_gicp"?small_pair(frames[i-1],frames[i],o,velocity,iterations)
                                            :apex_pair(frames[i-1],frames[i],o,velocity,run.threads,iterations);
      const double ms=std::chrono::duration<double,std::milli>(Clock::now()-a).count();
      require(rel.allFinite(),run.name+" returned a nonfinite pose");
      const Eigen::Matrix4d truth=frames[i-1].truth.inverse()*frames[i].truth;
      const auto [re,te]=difference(truth,rel);
      require(re<=o.max_rotation_error&&te<=o.max_translation_error,run.name+" exceeded the relative-pose error limit at pair "+std::to_string(i));
      std::cout<<run.name<<','<<run.threads<<','<<i<<','<<frames[i].cloud.size()<<','<<frames[i-1].cloud.size()<<','<<ms<<','<<iterations<<','<<re<<','<<te<<"\n";
      run.rel.push_back(rel);run.ms.push_back(ms);velocity=rel;
    }
  }
  std::cout<<"# summary\nlibrary,threads,pairs,median_ms,total_ms,mean_rotation_error_rad,mean_translation_error_m,final_drift_m,final_drift_percent,final_rotation_drift_rad,max_pair_agreement_m\n";
  for(const auto& run:runs){
    Eigen::Matrix4d pose=frames[0].truth;double rs=0,ts=0,agree=0;
    for(std::size_t i=0;i<run.rel.size();++i){
      pose=pose*run.rel[i];const auto [re,te]=difference(frames[i].truth.inverse()*frames[i+1].truth,run.rel[i]);rs+=re;ts+=te;
      agree=std::max(agree,difference(runs[1].rel[i],run.rel[i]).second);
    }
    const auto [fr,ft]=difference(frames.back().truth,pose);
    auto ms=run.ms;std::sort(ms.begin(),ms.end());double total=0;for(double m:ms)total+=m;
    std::cout<<run.name<<','<<run.threads<<','<<run.rel.size()<<','<<ms[ms.size()/2]<<','<<total<<','<<rs/run.rel.size()<<','<<ts/run.rel.size()
             <<','<<ft<<','<<100*ft/length<<','<<fr<<','<<agree<<"\n";
  }
  return 0;
}catch(const std::exception& e){std::cerr<<"odometry comparison failed: "<<e.what()<<'\n';return 1;}}
