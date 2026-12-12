// SPDX-License-Identifier: MIT
// Scan-to-local-map odometry on a real sequence (LocalMapOdometry) against
// scan-to-scan registration and against small_gicp's scan-to-model VGICP
// odometry (benchmark-only dependency).
//
// Input: the manifest and time options of odometry_compare.cpp ("path", 12
// numbers of T_world_sensor, timestamp in microseconds; --time-field NAME
// --time-scale S --time-offset T give per-point times in seconds from the pose
// timestamp). Runs, all on the same raw scans and timed per frame end to end
// (deskew, voxel filter, covariances, registration and map update):
// - apexcloud_vgicp_scan_to_scan: LocalMapOdometry with one keyframe that is
//   replaced by every frame (scan-to-scan VGICP);
// - apexcloud_local_map: the last --keyframes keyframes (every
//   --keyframe-translation metres or --keyframe-rotation radians);
// - apexcloud_local_map_deskew: the same, deskewing each scan with the
//   constant-velocity prediction (only with --time-field);
// - apexcloud_points_map(_deskew): the same keyframes as a point map (merged,
//   thinned by the scan voxel, covariances re-estimated on the map) registered
//   by GICP on a kd-tree (LocalMapType::points);
// - small_gicp_vgicp_model: small_gicp's incremental Gaussian voxel map with
//   every frame inserted (its default LRU horizon), GICP factors, the previous
//   motion as the initial guess; scans voxelized by the same ApexCloud filter.
// All use 20-neighbour covariances, a --map-voxel VGICP voxel, correspondences
// within --max-distance, at most 64 iterations and --tolerance step tolerances
// (default 1e-4 rad and m, LocalMapOdometry's default; small_gicp's defaults are
// 1e-3 m and 0.1 degrees). ApexCloud searches --neighbor-voxels voxels per
// correspondence (default 1, as small_gicp's map).
// The harness reports per-frame relative-pose errors and per-run drift, and the
// path scale (estimated over true path length); a non-finite pose fails the run.
#include <apexcloud/registration/odometry.hpp>
#include <apexcloud/io/io.hpp>
#include <small_gicp/points/point_cloud.hpp>
#include <small_gicp/ann/kdtree.hpp>
#include <small_gicp/ann/gaussian_voxelmap.hpp>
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
using Clock=std::chrono::steady_clock;
void require(bool yes,const std::string& reason){if(!yes)throw std::runtime_error(reason);}
struct Frame {Eigen::Matrix4d truth;apexcloud::PointCloud<double> raw;Eigen::VectorXd times;double stamp=0;};
std::pair<double,double> difference(const Eigen::Matrix4d& a,const Eigen::Matrix4d& b){
  const Eigen::Matrix4d d=a.inverse()*b;
  return {Eigen::AngleAxisd(Eigen::Matrix3d(d.topLeftCorner<3,3>())).angle(),d.topRightCorner<3,1>().norm()};
}
}

int main(int argc,char** argv){try{
  std::string manifest,time_field;double voxel=0.25,map_voxel=1.0,max_distance=1.0,time_scale=1,time_offset=0,kf_t=1.0,kf_r=0.25;
  std::size_t frames_limit=0,keyframes=20;double tolerance=1e-4;int neighbor_voxels=1;
  for(int i=1;i<argc;++i){const std::string a=argv[i];require(i+1<argc,"missing value");const std::string v=argv[++i];
    if(a=="--manifest")manifest=v;else if(a=="--voxel")voxel=std::stod(v);else if(a=="--map-voxel")map_voxel=std::stod(v);
    else if(a=="--max-distance")max_distance=std::stod(v);else if(a=="--frames")frames_limit=std::stoull(v);
    else if(a=="--keyframes")keyframes=std::stoull(v);else if(a=="--keyframe-translation")kf_t=std::stod(v);else if(a=="--keyframe-rotation")kf_r=std::stod(v);
    else if(a=="--tolerance")tolerance=std::stod(v);else if(a=="--neighbor-voxels")neighbor_voxels=std::stoi(v);
    else if(a=="--time-field")time_field=v;else if(a=="--time-scale")time_scale=std::stod(v);else if(a=="--time-offset")time_offset=std::stod(v);
    else throw std::runtime_error("unknown option "+a);}
  require(!manifest.empty(),"--manifest is required");
  std::vector<Frame> frames;
  {std::ifstream in(manifest);require(static_cast<bool>(in),"cannot open manifest");std::string line;
   while(std::getline(in,line)){if(line.empty())continue;std::istringstream s(line);std::string path;s>>path;Frame f;f.truth.setIdentity();
     for(int r=0;r<3;++r)for(int c=0;c<4;++c)require(static_cast<bool>(s>>f.truth(r,c)),"manifest line needs a path and 12 numbers");
     double us=0;require(static_cast<bool>(s>>us),"manifest line needs a timestamp");f.stamp=us*1e-6;
     const auto scan=apexcloud::read_ply<double>(path);f.raw=apexcloud::PointCloud<double>(scan.size());f.raw.points=scan.points;
     if(!time_field.empty()){const auto found=scan.attributes.find(time_field);require(found!=scan.attributes.end(),"missing time field "+time_field);
       f.times=(found->second.row(0).transpose()*time_scale).array()+time_offset;}
     frames.push_back(std::move(f));if(frames_limit&&frames.size()==frames_limit)break;}}
  require(frames.size()>=3,"need at least three frames");
  double length=0;for(std::size_t i=1;i<frames.size();++i)length+=(frames[i].truth.topRightCorner<3,1>()-frames[i-1].truth.topRightCorner<3,1>()).norm();
  std::cout<<std::setprecision(10)<<"# frames="<<frames.size()<<"; voxel="<<voxel<<"; map_voxel="<<map_voxel<<"; max_distance="<<max_distance
           <<"; keyframes="<<keyframes<<"; keyframe_translation="<<kf_t<<"; keyframe_rotation="<<kf_r<<"; time_field="<<(time_field.empty()?"none":time_field)
           <<"; neighbor_voxels="<<neighbor_voxels<<"; k=20; epsilon=1e-3; max_iterations=64; tolerances="<<tolerance<<"; warmup=first 3 frames once per run; path_length_m="<<length<<"\n";
  std::cout<<"run,threads,frame,milliseconds,iterations,converged,keyframe,rotation_error_rad,translation_error_m\n";
  struct Run {std::string name;std::size_t threads;std::vector<Eigen::Matrix4d> poses;std::vector<double> ms;std::size_t unconverged=0;};
  std::vector<Run> runs{{"apexcloud_vgicp_scan_to_scan",1,{},{}},{"apexcloud_local_map",1,{},{}},{"apexcloud_local_map",4,{},{}}};
  runs.push_back({"apexcloud_points_map",1,{},{}});
  if(!time_field.empty()){runs.push_back({"apexcloud_local_map_deskew",1,{},{}});runs.push_back({"apexcloud_points_map_deskew",1,{},{}});}
  runs.push_back({"small_gicp_vgicp_model",1,{},{}});
  for(auto& run:runs){
    auto options=[&]{apexcloud::LocalMapOdometryOptions o;o.scan_voxel=voxel;o.keyframes=keyframes;o.keyframe_translation=kf_t;o.keyframe_rotation=kf_r;
      o.registration.voxel_size=map_voxel;o.registration.max_correspondence_distance=max_distance;o.registration.threads=run.threads;
      o.registration.translation_tolerance=o.registration.rotation_tolerance=tolerance;o.registration.neighbor_voxels=neighbor_voxels;
      if(run.name=="apexcloud_vgicp_scan_to_scan"){o.keyframes=1;o.keyframe_translation=0;o.keyframe_rotation=0;}
      if(run.name.rfind("apexcloud_points_map",0)==0)o.map_type=apexcloud::LocalMapType::points;
      return o;};
    const bool deskew=run.name.size()>7&&run.name.compare(run.name.size()-7,7,"_deskew")==0,small=run.name.rfind("small_gicp",0)==0;
    for(int pass=0;pass<2;++pass){  // pass 0: warmup on the first three frames
      const std::size_t count=pass?frames.size():3;
      apexcloud::LocalMapOdometry odometry(options());
      small_gicp::GaussianVoxelMap model(map_voxel);Eigen::Isometry3d pose=Eigen::Isometry3d::Identity(),velocity=Eigen::Isometry3d::Identity();
      for(std::size_t i=0;i<count;++i){
        const auto a=Clock::now();Eigen::Matrix4d estimate;std::size_t iterations=0;bool converged=true,keyframe=false;
        if(small){
          const auto cloud=apexcloud::voxel_downsample(frames[i].raw,voxel);
          std::vector<Eigen::Vector4d> p(cloud.size());
          for(std::size_t k=0;k<cloud.size();++k)p[k]<<cloud.points.col(static_cast<Eigen::Index>(k)),1.0;
          auto source=std::make_shared<small_gicp::PointCloud>(p);
          small_gicp::KdTree<small_gicp::PointCloud> tree(source);small_gicp::estimate_covariances(*source,tree,20);
          if(i>0){
            small_gicp::Registration<small_gicp::GICPFactor,small_gicp::SerialReduction> reg;
            reg.rejector.max_dist_sq=max_distance*max_distance;reg.optimizer.max_iterations=64;
            reg.criteria.translation_eps=tolerance;reg.criteria.rotation_eps=tolerance;
            const auto r=reg.align(model,*source,model,pose*velocity);
            velocity=pose.inverse()*r.T_target_source;pose=r.T_target_source;iterations=r.iterations+1;converged=r.converged;
          }
          model.insert(*source,pose);keyframe=true;estimate=pose.matrix();
        }else{
          const auto step=odometry.add(frames[i].raw,frames[i].stamp,deskew?frames[i].times:Eigen::VectorXd());
          estimate=step.pose;iterations=step.registration.iterations;converged=i==0||step.registration.converged;keyframe=step.keyframe;
        }
        const double ms=std::chrono::duration<double,std::milli>(Clock::now()-a).count();
        if(!pass)continue;
        require(estimate.allFinite(),run.name+" returned a nonfinite pose");
        run.unconverged+=!converged;
        double re=0,te=0;
        if(i>0){const Eigen::Matrix4d truth=frames[i-1].truth.inverse()*frames[i].truth;std::tie(re,te)=difference(truth,run.poses.back().inverse()*estimate);}
        std::cout<<run.name<<','<<run.threads<<','<<i<<','<<ms<<','<<iterations<<','<<(converged?"true":"false")<<','<<(keyframe?"true":"false")<<','<<re<<','<<te<<"\n";
        run.poses.push_back(estimate);run.ms.push_back(ms);
      }
    }
  }
  std::cout<<"# summary (ms over all frames including the first; errors over consecutive pairs)\n"
             "run,threads,frames,median_ms,total_ms,mean_rotation_error_rad,mean_translation_error_m,final_drift_m,final_drift_percent,final_rotation_drift_rad,unconverged,path_scale\n";
  for(const auto& run:runs){
    double rs=0,ts=0,estimated_length=0;
    for(std::size_t i=1;i<run.poses.size();++i){const auto [re,te]=difference(frames[i-1].truth.inverse()*frames[i].truth,run.poses[i-1].inverse()*run.poses[i]);rs+=re;ts+=te;
      estimated_length+=(run.poses[i].topRightCorner<3,1>()-run.poses[i-1].topRightCorner<3,1>()).norm();}
    const auto [fr,ft]=difference(frames.front().truth.inverse()*frames.back().truth,run.poses.back());
    auto ms=run.ms;std::sort(ms.begin(),ms.end());double total=0;for(double m:ms)total+=m;
    const double pairs=static_cast<double>(run.poses.size()-1);
    std::cout<<run.name<<','<<run.threads<<','<<run.poses.size()<<','<<ms[ms.size()/2]<<','<<total<<','<<rs/pairs<<','<<ts/pairs
             <<','<<ft<<','<<100*ft/length<<','<<fr<<','<<run.unconverged<<','<<estimated_length/length<<"\n";
  }
  // The library promises thread-count independent results.
  for(const auto& a:runs)for(const auto& b:runs)if(a.name=="apexcloud_local_map"&&b.name==a.name&&a.threads==1&&b.threads==4)
    for(std::size_t i=0;i<a.poses.size();++i)require(a.poses[i]==b.poses[i],"local-map poses differ between 1 and 4 threads");
  return 0;
}catch(const std::exception& e){std::cerr<<"local-map odometry failed: "<<e.what()<<'\n';return 1;}}
