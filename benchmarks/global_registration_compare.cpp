// SPDX-License-Identifier: MIT
// Initialisation-free registration of real scan pairs that are 5-20 frames apart
// (about 2.5-11 m of motion): FPFH + RANSAC, then GICP refinement, against the
// ground-truth relative pose. ApexCloud side of the Open3D comparison
// (benchmarks/global_registration_open3d.py runs the same pairs on the same
// clouds, which this program writes).
//
// Per frame: the raw scan is voxel-downsampled once with ApexCloud at --voxel
// (global stage) and at --fine-voxel (refinement), outside the timing; both are
// written to --cloud-dir as binary PLY (x, y, z float) for the Open3D script.
// Global stage (timed): normals from 20 nearest neighbours, FPFH within
// --fpfh-radius, mutual nearest feature matches, RANSAC with 3-point samples,
// edge-length check 0.9, inlier distance --ransac-distance, at most 100000
// hypotheses, confidence 0.999, seed 0. Refinement (timed): GICP on the fine
// clouds, 20-neighbour covariances, correspondences within 1 m, 64 iterations.
// Success: refined pose within --success-rotation-deg and --success-translation
// of the ground truth. --pairs "a-b,c-d" (manifest line indices) replaces the
// default pairs (gaps 5, 10 and 20, every 10th frame); --gicp-distance sets the
// refinement's correspondence distance (default 1 m).
#include <apexcloud/features/fpfh.hpp>
#include <apexcloud/features/normals.hpp>
#include <apexcloud/filters/filters.hpp>
#include <apexcloud/io/io.hpp>
#include <apexcloud/registration/gicp.hpp>
#include <apexcloud/registration/global.hpp>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

namespace {
using Cloud=apexcloud::PointCloud<double>;
using Clock=std::chrono::steady_clock;
void require(bool yes,const std::string& reason){if(!yes)throw std::runtime_error(reason);}
double ms_since(Clock::time_point a){return std::chrono::duration<double,std::milli>(Clock::now()-a).count();}
}

int main(int argc,char** argv){try{
  std::string manifest,label="sequence",cloud_dir;double voxel=1.0,fine_voxel=0.25,fpfh_radius=5.0,ransac_distance=1.5,success_rot=2.0,success_trans=0.3;
  std::vector<std::size_t> gaps{5,10,20};std::size_t stride=10,threads=1;std::string pair_list;double gicp_distance=1.0;
  for(int i=1;i<argc;++i){const std::string a=argv[i];require(i+1<argc,"missing value");const std::string v=argv[++i];
    if(a=="--manifest")manifest=v;else if(a=="--label")label=v;else if(a=="--cloud-dir")cloud_dir=v;
    else if(a=="--voxel")voxel=std::stod(v);else if(a=="--fine-voxel")fine_voxel=std::stod(v);else if(a=="--fpfh-radius")fpfh_radius=std::stod(v);
    else if(a=="--ransac-distance")ransac_distance=std::stod(v);else if(a=="--pairs")pair_list=v;else if(a=="--gicp-distance")gicp_distance=std::stod(v);else if(a=="--threads")threads=std::stoull(v);
    else if(a=="--success-rotation-deg")success_rot=std::stod(v);else if(a=="--success-translation")success_trans=std::stod(v);
    else throw std::runtime_error("unknown option "+a);}
  require(!manifest.empty()&&!cloud_dir.empty(),"--manifest and --cloud-dir are required");
  std::vector<std::string> paths;std::vector<Eigen::Matrix4d> truth;
  {std::ifstream in(manifest);std::string line;
   while(std::getline(in,line)){if(line.empty())continue;std::istringstream s(line);std::string p;s>>p;Eigen::Matrix4d t=Eigen::Matrix4d::Identity();
     for(int r=0;r<3;++r)for(int c=0;c<4;++c)require(static_cast<bool>(s>>t(r,c)),"bad manifest line");paths.push_back(p);truth.push_back(t);}}
  std::vector<std::pair<std::size_t,std::size_t>> pairs;
  if(pair_list.empty())for(auto gap:gaps)for(std::size_t i=0;i+gap<paths.size();i+=stride)pairs.emplace_back(i,i+gap);
  else{std::istringstream in(pair_list);std::string item;
    while(std::getline(in,item,',')){const auto dash=item.find('-');require(dash!=std::string::npos,"pairs look like a-b,c-d");
      const auto a=std::stoull(item.substr(0,dash)),b=std::stoull(item.substr(dash+1));require(a<paths.size()&&b<paths.size()&&a!=b,"pair index out of range");pairs.emplace_back(a,b);}}
  std::filesystem::create_directories(cloud_dir);
  std::vector<Cloud> coarse(paths.size()),fine(paths.size());std::vector<char> loaded(paths.size(),0);
  auto load=[&](std::size_t f){
    if(loaded[f])return;
    const auto scan=apexcloud::read_ply<double>(paths[f]);Cloud xyz(scan.size());xyz.points=scan.points;
    coarse[f]=apexcloud::voxel_downsample(xyz,voxel);fine[f]=apexcloud::voxel_downsample(xyz,fine_voxel);
    std::ostringstream a,b;a<<cloud_dir<<"/"<<label<<"_"<<std::setw(3)<<std::setfill('0')<<f<<"_coarse.ply";
    b<<cloud_dir<<"/"<<label<<"_"<<std::setw(3)<<std::setfill('0')<<f<<"_fine.ply";
    auto as_float=[](const Cloud& c){apexcloud::PointCloud<float> f(c.size());f.points=c.points.cast<float>();return f;};
    apexcloud::write_ply(a.str(),as_float(coarse[f]));apexcloud::write_ply(b.str(),as_float(fine[f]));
    loaded[f]=1;
  };
  std::cout<<std::setprecision(10)<<"# voxel="<<voxel<<"; fine_voxel="<<fine_voxel<<"; fpfh_radius="<<fpfh_radius<<"; ransac_distance="<<ransac_distance
           <<"; threads="<<threads<<"; normals k=20; RANSAC max 100000, confidence 0.999, edge 0.9, mutual, seed 0; GICP max distance "<<gicp_distance<<"\n";
  std::cout<<"library,threads,source,target,gap,source_points,target_points,matches,inliers,ransac_iterations,global_ms,refine_ms,"
             "global_rotation_error_deg,global_translation_error_m,rotation_error_deg,translation_error_m,success\n";
  const Eigen::Vector3d origin=Eigen::Vector3d::Zero();
  std::size_t successes=0;
  for(const auto& [s,t]:pairs){
    load(s);load(t);
    const auto a=Clock::now();
    const auto sn=apexcloud::estimate_normals(coarse[s],20,origin,threads),tn=apexcloud::estimate_normals(coarse[t],20,origin,threads);
    const auto sf=apexcloud::compute_fpfh(coarse[s],sn.normals,fpfh_radius,threads),tf=apexcloud::compute_fpfh(coarse[t],tn.normals,fpfh_radius,threads);
    apexcloud::FeatureRANSACOptions o;o.max_correspondence_distance=ransac_distance;o.threads=threads;
    const auto g=apexcloud::feature_ransac(coarse[s],sf.histograms,coarse[t],tf.histograms,o);
    const double global_ms=ms_since(a);
    const auto b=Clock::now();
    apexcloud::GICPOptions go;go.max_correspondence_distance=gicp_distance;go.threads=threads;
    const auto r=apexcloud::gicp(fine[s],fine[t],go,g.transformation);
    const double refine_ms=ms_since(b);
    // Truth maps source (frame s) into target (frame t): inv(T_t) T_s.
    const Eigen::Matrix4d expected=truth[t].inverse()*truth[s];
    auto err=[&](const Eigen::Matrix4d& m){const Eigen::Matrix4d d=expected.inverse()*m;
      return std::pair{Eigen::AngleAxisd(Eigen::Matrix3d(d.topLeftCorner<3,3>())).angle()*180/3.14159265358979323846,d.topRightCorner<3,1>().norm()};};
    const auto [gr,gt]=err(g.transformation);const auto [rr,rt]=err(r.transformation);
    const bool ok=rr<=success_rot&&rt<=success_trans;successes+=ok;
    std::cout<<"apexcloud,"<<threads<<','<<s<<','<<t<<','<<static_cast<long long>(t)-static_cast<long long>(s)<<','<<coarse[s].size()<<','<<coarse[t].size()<<','<<g.matches.size()<<','<<g.correspondences
             <<','<<g.iterations<<','<<global_ms<<','<<refine_ms<<','<<gr<<','<<gt<<','<<rr<<','<<rt<<','<<(ok?"true":"false")<<"\n";
  }
  std::cout<<"# summary: "<<successes<<" of "<<pairs.size()<<" pairs within "<<success_rot<<" deg and "<<success_trans<<" m\n";
  return 0;
}catch(const std::exception& e){std::cerr<<"global registration comparison failed: "<<e.what()<<'\n';return 1;}}
