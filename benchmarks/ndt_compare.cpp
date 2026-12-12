// SPDX-License-Identifier: MIT
// Scan-to-scan NDT on a pose-annotated PLY sequence: ApexCloud ndt() next to
// PCL 1.14 pcl::NormalDistributionsTransform (benchmark-only dependency).
// Manifest lines: <scan.ply> <12 numbers of the 3x4 world pose>. Every scan is
// voxel-filtered (--voxel); each pair starts from the previous pair's estimate
// (constant velocity) of the same run. Both use the same resolution, outlier
// ratio 0.55, 6 points per voxel and eigenvalue ratio 0.01 (PCL defaults).
// PCL scores the voxels whose means lie within one resolution of a point
// (radius search) and takes Newton steps with a More-Thuente line search of at
// most --pcl-step; ApexCloud scores the containing voxel and its face (7) or all
// (27) neighbours and takes reweighted Gauss-Newton steps. Output: per-pair CSV
// rows, then a summary with the median time and errors against ground truth.
#include <apexcloud/registration/ndt.hpp>
#include <apexcloud/filters/filters.hpp>
#include <apexcloud/io/io.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/registration/ndt.h>
#include <algorithm>
#include <chrono>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

namespace {
using Cloud=apexcloud::PointCloud<double>;
using Clock=std::chrono::steady_clock;
void require(bool ok,const std::string& message){if(!ok)throw std::runtime_error(message);}
struct Frame {Eigen::Matrix4d truth;Cloud cloud;pcl::PointCloud<pcl::PointXYZ>::Ptr pcl;};
struct Options {double voxel=0.25,resolution=1.0,pcl_step=0.1,pcl_epsilon=0.01,max_translation_error=0.1,max_rotation_error=0.01;
                std::size_t frames=0,max_iterations=64;};
struct Pair {Eigen::Matrix4d pose;std::size_t iterations;bool converged;};

std::pair<double,double> difference(const Eigen::Matrix4d& a,const Eigen::Matrix4d& b){
  const Eigen::Matrix4d d=a.inverse()*b;
  return {Eigen::AngleAxisd(Eigen::Matrix3d(d.topLeftCorner<3,3>())).angle(),d.topRightCorner<3,1>().norm()};
}
Pair apex(const Frame& t,const Frame& s,const Options& o,const Eigen::Matrix4d& init,int neighbors,std::size_t threads){
  apexcloud::NDTOptions n;n.resolution=o.resolution;n.neighbor_voxels=neighbors;n.threads=threads;n.max_iterations=o.max_iterations;
  const auto r=apexcloud::ndt(s.cloud,t.cloud,n,init);return {r.transformation,r.iterations,r.converged};
}
Pair pcl_ndt(const Frame& t,const Frame& s,const Options& o,const Eigen::Matrix4d& init){
  pcl::NormalDistributionsTransform<pcl::PointXYZ,pcl::PointXYZ> ndt;
  ndt.setResolution(static_cast<float>(o.resolution));ndt.setStepSize(o.pcl_step);ndt.setOulierRatio(0.55);
  ndt.setTransformationEpsilon(o.pcl_epsilon);ndt.setMaximumIterations(static_cast<int>(o.max_iterations));
  ndt.setInputTarget(t.pcl);ndt.setInputSource(s.pcl);
  pcl::PointCloud<pcl::PointXYZ> aligned;ndt.align(aligned,init.cast<float>());
  require(aligned.size()==s.pcl->size(),"PCL NDT output size differs from the source");
  return {ndt.getFinalTransformation().cast<double>(),static_cast<std::size_t>(ndt.getFinalNumIteration()),ndt.hasConverged()};
}
}  // namespace

int main(int argc,char** argv){try{
  std::string manifest;Options o;
  for(int i=1;i<argc;++i){const std::string a=argv[i];require(i+1<argc,"missing value");const std::string v=argv[++i];
    if(a=="--manifest")manifest=v;else if(a=="--voxel")o.voxel=std::stod(v);else if(a=="--resolution")o.resolution=std::stod(v);
    else if(a=="--pcl-step")o.pcl_step=std::stod(v);else if(a=="--pcl-epsilon")o.pcl_epsilon=std::stod(v);
    else if(a=="--max-translation-error")o.max_translation_error=std::stod(v);else if(a=="--max-rotation-error")o.max_rotation_error=std::stod(v);
    else if(a=="--frames")o.frames=std::stoull(v);else if(a=="--max-iterations")o.max_iterations=std::stoull(v);
    else throw std::runtime_error("unknown option "+a);}
  require(!manifest.empty(),"--manifest is required");
  std::vector<Frame> frames;
  {std::ifstream in(manifest);require(static_cast<bool>(in),"cannot open manifest");std::string line;
   while(std::getline(in,line)){if(line.empty())continue;std::istringstream s(line);std::string path;s>>path;Frame f;f.truth.setIdentity();
     for(int r=0;r<3;++r)for(int c=0;c<4;++c)require(static_cast<bool>(s>>f.truth(r,c)),"manifest line needs a path and 12 numbers");
     const auto scan=apexcloud::read_ply<double>(path);Cloud xyz(scan.size());xyz.points=scan.points;
     f.cloud=apexcloud::voxel_downsample(xyz,o.voxel);
     f.pcl.reset(new pcl::PointCloud<pcl::PointXYZ>);f.pcl->resize(f.cloud.size());
     for(std::size_t i=0;i<f.cloud.size();++i){const auto p=f.cloud.points.col(static_cast<Eigen::Index>(i)).cast<float>();(*f.pcl)[i]=pcl::PointXYZ(p.x(),p.y(),p.z());}
     frames.push_back(std::move(f));if(o.frames&&frames.size()==o.frames)break;}}
  require(frames.size()>=3,"need at least three frames");
  double length=0;for(std::size_t i=1;i<frames.size();++i)length+=(frames[i].truth.topRightCorner<3,1>()-frames[i-1].truth.topRightCorner<3,1>()).norm();
  std::cout<<std::setprecision(10)<<"# frames="<<frames.size()<<"; voxel="<<o.voxel<<"; resolution="<<o.resolution<<"; outlier_ratio=0.55; min_points=6; eigenvalue_ratio=0.01"
           <<"; max_iterations="<<o.max_iterations<<"; apexcloud tolerances=1e-7, relative 1e-6; pcl step="<<o.pcl_step<<", transformation_epsilon="<<o.pcl_epsilon
           <<"; constant-velocity initial guess; warmups=1 pair per run; hardware_threads="<<std::thread::hardware_concurrency()<<"; path_length_m="<<length<<"\n";
  std::cout<<"run,threads,pair,source_points,target_points,milliseconds,iterations,converged,rotation_error_rad,translation_error_m\n";
  struct Run {std::string name;std::size_t threads;std::function<Pair(const Frame&,const Frame&,const Eigen::Matrix4d&)> fn;std::vector<Eigen::Matrix4d> rel;std::vector<double> ms;std::vector<std::size_t> iterations;std::size_t over=0,unconverged=0;};
  std::vector<Run> runs{
    {"apexcloud_ndt_7voxels",1,[&](auto& t,auto& s,auto& i){return apex(t,s,o,i,7,1);},{},{},{}},
    {"apexcloud_ndt_27voxels",1,[&](auto& t,auto& s,auto& i){return apex(t,s,o,i,27,1);},{},{},{}},
    {"apexcloud_ndt_7voxels",4,[&](auto& t,auto& s,auto& i){return apex(t,s,o,i,7,4);},{},{},{}},
    {"pcl_ndt",1,[&](auto& t,auto& s,auto& i){return pcl_ndt(t,s,o,i);},{},{},{}},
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
      if(!out.converged)++run.unconverged;
      std::cout<<run.name<<','<<run.threads<<','<<i<<','<<frames[i].cloud.size()<<','<<frames[i-1].cloud.size()<<','<<ms<<','<<out.iterations<<','<<out.converged<<','<<re<<','<<te<<"\n";
      run.rel.push_back(out.pose);run.ms.push_back(ms);run.iterations.push_back(out.iterations);velocity=out.pose;
    }
  }
  std::cout<<"# summary (pairs_over_limit: relative-pose error above "<<o.max_translation_error<<" m or "<<o.max_rotation_error<<" rad)\n"
             "run,threads,pairs,median_ms,total_ms,median_iterations,unconverged,mean_rotation_error_rad,mean_translation_error_m,final_drift_m,final_drift_percent,pairs_over_limit\n";
  for(const auto& run:runs){
    Eigen::Matrix4d pose=frames[0].truth;double rs=0,ts=0;
    for(std::size_t i=0;i<run.rel.size();++i){
      pose=pose*run.rel[i];const auto [re,te]=difference(frames[i].truth.inverse()*frames[i+1].truth,run.rel[i]);rs+=re;ts+=te;
    }
    const auto ft=difference(frames.back().truth,pose).second;
    auto ms=run.ms;std::sort(ms.begin(),ms.end());double total=0;for(double m:ms)total+=m;
    auto it=run.iterations;std::sort(it.begin(),it.end());
    std::cout<<run.name<<','<<run.threads<<','<<run.rel.size()<<','<<ms[ms.size()/2]<<','<<total<<','<<it[it.size()/2]<<','<<run.unconverged<<','
             <<rs/run.rel.size()<<','<<ts/run.rel.size()<<','<<ft<<','<<100*ft/length<<','<<run.over<<"\n";
  }
  // Thread-count equality is part of the library contract; check it here too.
  for(std::size_t i=0;i<runs[0].rel.size();++i)require(runs[0].rel[i]==runs[2].rel[i],"NDT poses differ between 1 and 4 threads");
  return 0;
}catch(const std::exception& e){std::cerr<<"NDT comparison failed: "<<e.what()<<'\n';return 1;}}
