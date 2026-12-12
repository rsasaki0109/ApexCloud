// SPDX-License-Identifier: MIT
// Scan-to-scan odometry on a real sequence with the local registration variants:
// point-to-plane ICP (plain and Huber), GICP with a Huber kernel and VGICP, each
// next to a competitor with the same objective where one exists (small_gicp,
// benchmark-only; Open3D point-to-plane runs in registration_variants_open3d.py
// on the clouds this harness exports).
//
// Input: the manifest of odometry_compare.cpp ("path" + row-major 3x4
// T_world_sensor per line). Each scan is voxel-downsampled at --voxel once,
// outside the timing. Target normals for point-to-plane come from 20 nearest
// neighbours (estimate_normals), also outside the timing; points without a valid
// normal are dropped from that frame for every run, so all runs and Open3D see
// identical clouds (--export DIR writes them as double PLY with nx, ny, nz).
//
// Each run registers frame i to frame i-1 with its own previous estimate as the
// initial guess (constant velocity). Times are per pair:
// - point-to-plane: target KD tree and the solve (normals precomputed);
// - GICP and VGICP: both trees, both covariance sets, the voxel map (VGICP) and
//   the solve, as in odometry_compare.cpp. VGICP searches the containing voxel
//   only (small_gicp's default); apexcloud_vgicp_7voxels adds the face neighbours.
// Kernel widths: point-to-plane Huber c = --p2l-huber metres; GICP Huber c =
// --gicp-huber on the Mahalanobis norm. small_gicp's Huber acts on
// sqrt(0.5 r^T W r), so it gets c / sqrt(2): the same weight function.
// Per pair the harness records the relative-pose error; per run the final drift
// and the largest pose disagreement with its competitor run.
#include <apexcloud/registration/gicp.hpp>
#include <apexcloud/registration/point_to_plane.hpp>
#include <apexcloud/registration/vgicp.hpp>
#include <apexcloud/features/normals.hpp>
#include <apexcloud/filters/filters.hpp>
#include <apexcloud/io/io.hpp>
#include <small_gicp/points/point_cloud.hpp>
#include <small_gicp/ann/kdtree.hpp>
#include <small_gicp/ann/gaussian_voxelmap.hpp>
#include <small_gicp/util/normal_estimation.hpp>
#include <small_gicp/factors/gicp_factor.hpp>
#include <small_gicp/factors/robust_kernel.hpp>
#include <small_gicp/registration/reduction.hpp>
#include <small_gicp/registration/registration.hpp>
#include <algorithm>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <map>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

namespace {
using Cloud=apexcloud::PointCloud<double>;
using Clock=std::chrono::steady_clock;
using Normals=Eigen::Matrix<double,3,Eigen::Dynamic>;
void require(bool yes,const std::string& reason){if(!yes)throw std::runtime_error(reason);}
struct Frame {Eigen::Matrix4d truth;Cloud cloud;Normals normals;std::shared_ptr<small_gicp::PointCloud> small;};
struct Options {double voxel=0.25,max_distance=1.0,vgicp_voxel=1.0,p2l_huber=0.1,gicp_huber=1.0,max_translation_error=0.5,max_rotation_error=0.05;
                std::size_t frames=0,fixed_iterations=30;std::string export_dir;};
struct Pair {Eigen::Matrix4d pose;std::size_t iterations;};

std::pair<double,double> difference(const Eigen::Matrix4d& a,const Eigen::Matrix4d& b){
  const Eigen::Matrix4d d=a.inverse()*b;
  return {Eigen::AngleAxisd(Eigen::Matrix3d(d.topLeftCorner<3,3>())).angle(),d.topRightCorner<3,1>().norm()};
}
Pair apex_p2l(const Frame& t,const Frame& s,const Options& o,const Eigen::Matrix4d& init,apexcloud::RobustKernel kernel,bool fixed){
  apexcloud::PointToPlaneOptions p;p.max_correspondence_distance=o.max_distance;p.robust_kernel=kernel;p.robust_scale=o.p2l_huber;
  if(fixed){p.max_iterations=o.fixed_iterations;p.translation_tolerance=p.rotation_tolerance=p.relative_cost_tolerance=0;}
  const auto r=apexcloud::point_to_plane_icp(s.cloud,t.cloud,t.normals,p,init);return {r.transformation,r.iterations};
}
Pair apex_gicp(const Frame& t,const Frame& s,const Options& o,const Eigen::Matrix4d& init,apexcloud::RobustKernel kernel){
  apexcloud::GICPOptions g;g.max_correspondence_distance=o.max_distance;g.robust_kernel=kernel;g.robust_scale=o.gicp_huber;
  const auto r=apexcloud::gicp(s.cloud,t.cloud,g,init);return {r.transformation,r.iterations};
}
Pair apex_vgicp(const Frame& t,const Frame& s,const Options& o,const Eigen::Matrix4d& init,std::size_t threads,int neighbors){
  apexcloud::VGICPOptions v;v.voxel_size=o.vgicp_voxel;v.max_correspondence_distance=o.max_distance;v.threads=threads;v.neighbor_voxels=neighbors;
  const auto r=apexcloud::vgicp(s.cloud,t.cloud,v,init);return {r.transformation,r.iterations};
}
Pair small_gicp_huber(const Frame& t,const Frame& s,const Options& o,const Eigen::Matrix4d& init){
  auto target=std::make_shared<small_gicp::PointCloud>(*t.small),source=std::make_shared<small_gicp::PointCloud>(*s.small);
  small_gicp::KdTree<small_gicp::PointCloud> target_tree(target),source_tree(source);
  small_gicp::estimate_covariances(*target,target_tree,20);small_gicp::estimate_covariances(*source,source_tree,20);
  using Factor=small_gicp::RobustFactor<small_gicp::Huber,small_gicp::GICPFactor>;
  small_gicp::Registration<Factor,small_gicp::SerialReduction> reg;
  reg.rejector.max_dist_sq=o.max_distance*o.max_distance;reg.optimizer.max_iterations=64;
  reg.criteria.translation_eps=1e-7;reg.criteria.rotation_eps=1e-7;
  reg.point_factor.robust_kernel.c=o.gicp_huber/std::sqrt(2.0);
  const auto r=reg.align(*target,*source,target_tree,Eigen::Isometry3d(init));
  return {r.T_target_source.matrix(),r.iterations+1};
}
Pair small_vgicp(const Frame& t,const Frame& s,const Options& o,const Eigen::Matrix4d& init){
  auto target=std::make_shared<small_gicp::PointCloud>(*t.small),source=std::make_shared<small_gicp::PointCloud>(*s.small);
  small_gicp::KdTree<small_gicp::PointCloud> target_tree(target),source_tree(source);
  small_gicp::estimate_covariances(*target,target_tree,20);small_gicp::estimate_covariances(*source,source_tree,20);
  small_gicp::GaussianVoxelMap voxels(o.vgicp_voxel);voxels.insert(*target);
  small_gicp::Registration<small_gicp::GICPFactor,small_gicp::SerialReduction> reg;
  reg.rejector.max_dist_sq=o.max_distance*o.max_distance;reg.optimizer.max_iterations=64;
  reg.criteria.translation_eps=1e-7;reg.criteria.rotation_eps=1e-7;
  const auto r=reg.align(voxels,*source,voxels,Eigen::Isometry3d(init));
  return {r.T_target_source.matrix(),r.iterations+1};
}
} // namespace

int main(int argc,char** argv){try{
  std::string manifest;Options o;
  for(int i=1;i<argc;++i){const std::string a=argv[i];require(i+1<argc,"missing value");const std::string v=argv[++i];
    if(a=="--manifest")manifest=v;else if(a=="--voxel")o.voxel=std::stod(v);else if(a=="--max-distance")o.max_distance=std::stod(v);
    else if(a=="--vgicp-voxel")o.vgicp_voxel=std::stod(v);else if(a=="--p2l-huber")o.p2l_huber=std::stod(v);else if(a=="--gicp-huber")o.gicp_huber=std::stod(v);
    else if(a=="--max-translation-error")o.max_translation_error=std::stod(v);else if(a=="--max-rotation-error")o.max_rotation_error=std::stod(v);
    else if(a=="--frames")o.frames=std::stoull(v);else if(a=="--fixed-iterations")o.fixed_iterations=std::stoull(v);else if(a=="--export")o.export_dir=v;
    else throw std::runtime_error("unknown option "+a);}
  require(!manifest.empty(),"--manifest is required");
  require(o.fixed_iterations>0,"--fixed-iterations must be positive");
  std::vector<Frame> frames;
  {std::ifstream in(manifest);require(static_cast<bool>(in),"cannot open manifest");std::string line;
   while(std::getline(in,line)){if(line.empty())continue;std::istringstream s(line);std::string path;s>>path;Frame f;f.truth.setIdentity();
     for(int r=0;r<3;++r)for(int c=0;c<4;++c)require(static_cast<bool>(s>>f.truth(r,c)),"manifest line needs a path and 12 numbers");
     const auto scan=apexcloud::read_ply<double>(path);Cloud xyz(scan.size());xyz.points=scan.points;
     const auto voxel=apexcloud::voxel_downsample(xyz,o.voxel);
     const auto n=apexcloud::estimate_normals(voxel,20);
     std::vector<Eigen::Index> keep;for(std::size_t i=0;i<voxel.size();++i)if(n.valid[i])keep.push_back(static_cast<Eigen::Index>(i));
     f.cloud=Cloud(keep.size());f.normals.resize(3,static_cast<Eigen::Index>(keep.size()));
     for(std::size_t i=0;i<keep.size();++i){f.cloud.points.col(static_cast<Eigen::Index>(i))=voxel.points.col(keep[i]);f.normals.col(static_cast<Eigen::Index>(i))=n.normals.col(keep[i]);}
     std::vector<Eigen::Vector4d> p(f.cloud.size());
     for(std::size_t i=0;i<f.cloud.size();++i)p[i]<<f.cloud.points.col(static_cast<Eigen::Index>(i)),1.0;
     f.small=std::make_shared<small_gicp::PointCloud>(p);
     frames.push_back(std::move(f));if(o.frames&&frames.size()==o.frames)break;}}
  require(frames.size()>=3,"need at least three frames");
  if(!o.export_dir.empty()){
    std::filesystem::create_directories(o.export_dir);
    std::ofstream list(std::filesystem::path(o.export_dir)/"frames.txt");
    for(std::size_t f=0;f<frames.size();++f){
      Cloud c=frames[f].cloud;const char* names[3]={"nx","ny","nz"};
      for(int d=0;d<3;++d)c.attributes[names[d]]=frames[f].normals.row(d);
      std::ostringstream name;name<<"frame_"<<std::setw(3)<<std::setfill('0')<<f<<".ply";
      apexcloud::write_ply(std::filesystem::path(o.export_dir)/name.str(),c);
      list<<name.str();for(int r=0;r<3;++r)for(int k=0;k<4;++k)list<<' '<<std::setprecision(17)<<frames[f].truth(r,k);list<<'\n';
    }
  }
  double length=0;for(std::size_t i=1;i<frames.size();++i)length+=(frames[i].truth.topRightCorner<3,1>()-frames[i-1].truth.topRightCorner<3,1>()).norm();
  std::cout<<std::setprecision(10)<<"# frames="<<frames.size()<<"; voxel="<<o.voxel<<"; max_distance="<<o.max_distance<<"; vgicp_voxel="<<o.vgicp_voxel
           <<"; p2l_huber="<<o.p2l_huber<<"; gicp_huber="<<o.gicp_huber<<"; fixed_iterations="<<o.fixed_iterations
           <<"; normals/covariances k=20; epsilon=1e-3; max_iterations=64; tolerances=1e-7; constant-velocity initial guess; warmups=1 pair per run; path_length_m="<<length<<"\n";
  std::cout<<"run,threads,pair,source_points,target_points,milliseconds,iterations,rotation_error_rad,translation_error_m\n";
  using K=apexcloud::RobustKernel;
  struct Run {std::string name,reference;std::size_t threads;std::function<Pair(const Frame&,const Frame&,const Eigen::Matrix4d&)> fn;std::vector<Eigen::Matrix4d> rel;std::vector<double> ms;std::size_t over=0;};
  std::vector<Run> runs{
    {"apexcloud_gicp","",1,[&](auto& t,auto& s,auto& i){return apex_gicp(t,s,o,i,K::none);},{},{}},
    {"apexcloud_point_to_plane","",1,[&](auto& t,auto& s,auto& i){return apex_p2l(t,s,o,i,K::none,false);},{},{}},
    {"apexcloud_point_to_plane_huber","",1,[&](auto& t,auto& s,auto& i){return apex_p2l(t,s,o,i,K::huber,false);},{},{}},
    {"apexcloud_point_to_plane_fixed","",1,[&](auto& t,auto& s,auto& i){return apex_p2l(t,s,o,i,K::none,true);},{},{}},
    {"apexcloud_point_to_plane_huber_fixed","",1,[&](auto& t,auto& s,auto& i){return apex_p2l(t,s,o,i,K::huber,true);},{},{}},
    {"apexcloud_gicp_huber","small_gicp_gicp_huber",1,[&](auto& t,auto& s,auto& i){return apex_gicp(t,s,o,i,K::huber);},{},{}},
    {"small_gicp_gicp_huber","apexcloud_gicp_huber",1,[&](auto& t,auto& s,auto& i){return small_gicp_huber(t,s,o,i);},{},{}},
    {"apexcloud_vgicp","small_gicp_vgicp",1,[&](auto& t,auto& s,auto& i){return apex_vgicp(t,s,o,i,1,1);},{},{}},
    {"small_gicp_vgicp","apexcloud_vgicp",1,[&](auto& t,auto& s,auto& i){return small_vgicp(t,s,o,i);},{},{}},
    {"apexcloud_vgicp","small_gicp_vgicp",4,[&](auto& t,auto& s,auto& i){return apex_vgicp(t,s,o,i,4,1);},{},{}},
    {"apexcloud_vgicp_7voxels","",1,[&](auto& t,auto& s,auto& i){return apex_vgicp(t,s,o,i,1,7);},{},{}},
  };
  for(auto& run:runs){
    (void)run.fn(frames[0],frames[1],Eigen::Matrix4d::Identity());  // warmup
    Eigen::Matrix4d velocity=Eigen::Matrix4d::Identity();
    for(std::size_t i=1;i<frames.size();++i){
      const auto a=Clock::now();const auto out=run.fn(frames[i-1],frames[i],velocity);
      const double ms=std::chrono::duration<double,std::milli>(Clock::now()-a).count();
      require(out.pose.allFinite(),run.name+" returned a nonfinite pose");
      const auto [re,te]=difference(frames[i-1].truth.inverse()*frames[i].truth,out.pose);
      if(re>o.max_rotation_error||te>o.max_translation_error)++run.over;
      std::cout<<run.name<<','<<run.threads<<','<<i<<','<<frames[i].cloud.size()<<','<<frames[i-1].cloud.size()<<','<<ms<<','<<out.iterations<<','<<re<<','<<te<<"\n";
      run.rel.push_back(out.pose);run.ms.push_back(ms);velocity=out.pose;
    }
  }
  std::cout<<"# summary (pairs_over_limit: relative-pose error above "<<o.max_translation_error<<" m or "<<o.max_rotation_error<<" rad)\n"
             "run,threads,pairs,median_ms,total_ms,mean_rotation_error_rad,mean_translation_error_m,final_drift_m,final_drift_percent,final_rotation_drift_rad,pairs_over_limit,max_agreement_m\n";
  for(const auto& run:runs){
    Eigen::Matrix4d pose=frames[0].truth;double rs=0,ts=0,agree=0;
    const Run* other=nullptr;for(const auto& r:runs)if(!run.reference.empty()&&r.name==run.reference&&r.threads==1)other=&r;
    for(std::size_t i=0;i<run.rel.size();++i){
      pose=pose*run.rel[i];const auto [re,te]=difference(frames[i].truth.inverse()*frames[i+1].truth,run.rel[i]);rs+=re;ts+=te;
      if(other)agree=std::max(agree,difference(other->rel[i],run.rel[i]).second);
    }
    const auto [fr,ft]=difference(frames.back().truth,pose);
    auto ms=run.ms;std::sort(ms.begin(),ms.end());double total=0;for(double m:ms)total+=m;
    std::cout<<run.name<<','<<run.threads<<','<<run.rel.size()<<','<<ms[ms.size()/2]<<','<<total<<','<<rs/run.rel.size()<<','<<ts/run.rel.size()
             <<','<<ft<<','<<100*ft/length<<','<<fr<<','<<run.over<<','<<(other?std::to_string(agree):std::string("NA"))<<"\n";
  }
  // Thread-count equality is part of the library contract; check it here too.
  for(const auto& run:runs)if(run.name=="apexcloud_vgicp"&&run.threads==4)
    for(const auto& base:runs)if(base.name=="apexcloud_vgicp"&&base.threads==1)
      for(std::size_t i=0;i<run.rel.size();++i)require(run.rel[i]==base.rel[i],"VGICP poses differ between 1 and 4 threads");
  return 0;
}catch(const std::exception& e){std::cerr<<"registration variants comparison failed: "<<e.what()<<'\n';return 1;}}
