// SPDX-License-Identifier: MIT
// Optional ApexCloud GICP vs small_gicp GICP (benchmark-only dependency).
// Both use plane-to-plane covariances from 20 neighbours regularised to
// eigenvalues (1e-3, 1, 1), the same correspondence distance, iteration limit
// and step tolerances, single thread. Timings are end to end: target and source
// KD trees, both covariance sets and the Gauss-Newton/LM solve. Source and target
// are different samplings of the same surfaces with a known rigid transform;
// each run must recover it within the stated accuracy before it is timed;
// whether the step criterion converged is reported per row.
// --pair TARGET SOURCE --truth "12 numbers" registers two real consecutive scans
// (both voxel-downsampled at 0.25 m outside the timing) against the ground-truth
// relative pose T_target_source (row-major 3x4). Scans are not motion-compensated,
// so the limits allow for intra-scan motion; the two libraries' poses are also
// compared with each other.
#include <apexcloud/registration/gicp.hpp>
#include <apexcloud/filters/filters.hpp>
#include <apexcloud/io/io.hpp>
#include <small_gicp/points/point_cloud.hpp>
#include <small_gicp/ann/kdtree.hpp>
#include <small_gicp/util/normal_estimation.hpp>
#include <small_gicp/factors/gicp_factor.hpp>
#include <small_gicp/registration/reduction.hpp>
#include <small_gicp/registration/registration.hpp>
#include <algorithm>
#include <map>
#include <sstream>
#include <chrono>
#include <iomanip>
#include <iostream>
#include <memory>
#include <random>
#include <string>
#include <vector>

namespace {
using Cloud=apexcloud::PointCloud<double>;
using Clock=std::chrono::steady_clock;
volatile double sink=0;
void require(bool yes,const std::string& reason){if(!yes)throw std::runtime_error(reason);}
struct Outcome {Eigen::Matrix4d transform;std::size_t iterations;bool converged;};
struct Case {std::string name;Cloud source,target;Eigen::Matrix4d truth;double max_distance,rotation_limit,translation_limit;};
std::map<std::string,Eigen::Matrix4d> first_pose;  // per case: first library's pose, for cross-library agreement

Cloud transformed(const Cloud& c,const Eigen::Matrix4d& t){
  Cloud out=c;out.points=(t.topLeftCorner<3,3>()*c.points).colwise()+t.topRightCorner<3,1>();return out;
}
Eigen::Matrix4d truth_transform(){
  Eigen::Matrix4d t=Eigen::Matrix4d::Identity();
  t.topLeftCorner<3,3>()=Eigen::AngleAxisd(0.05,Eigen::Vector3d(0.2,-0.5,1).normalized()).toRotationMatrix();
  t.topRightCorner<3,1>()=Eigen::Vector3d(0.25,-0.15,0.05);
  return t;
}
Cloud scene(double phase,int scale){
  std::vector<Eigen::Vector3d> pts;const double step=0.1/scale;const int n=60*scale;
  for(int a=0;a<n;++a)for(int b=0;b<n;++b){const double u=(a+phase)*step,v=(b+phase)*step;
    pts.emplace_back(u,v,0);pts.emplace_back(u,0,v);pts.emplace_back(0,u,v);}
  for(int a=0;a<120*scale;++a)for(int b=0;b<30*scale;++b){const double th=(a+phase)*2*3.14159265358979323846/(120*scale),z=(b+phase)*step;
    pts.emplace_back(3+0.8*std::cos(th),3+0.8*std::sin(th),z);}
  Cloud c(pts.size());for(std::size_t i=0;i<pts.size();++i)c.points.col(static_cast<Eigen::Index>(i))=pts[i];return c;
}
// Voxel-downsample after shifting by `offset` and shift back: a resampling of the
// same surfaces on a different grid.
Cloud resample(const Cloud& c,double leaf,const Eigen::Vector3d& offset){
  Cloud shifted=c;shifted.points.colwise()+=offset;auto out=apexcloud::voxel_downsample(shifted,leaf);out.points.colwise()-=offset;return out;
}
Outcome run_apex(const Case& k,std::size_t threads){
  apexcloud::GICPOptions o;o.max_iterations=64;o.max_correspondence_distance=k.max_distance;o.covariance_neighbors=20;
  o.covariance_epsilon=1e-3;o.translation_tolerance=1e-7;o.rotation_tolerance=1e-7;o.threads=threads;
  const auto r=apexcloud::gicp(k.source,k.target,o);return {r.transformation,r.iterations,r.converged};
}
std::shared_ptr<small_gicp::PointCloud> to_small(const Cloud& c){
  std::vector<Eigen::Vector4d> p(c.size());
  for(std::size_t i=0;i<c.size();++i)p[i]<<c.points.col(static_cast<Eigen::Index>(i)),1.0;
  return std::make_shared<small_gicp::PointCloud>(p);
}
Outcome run_small(const Case& k){
  auto target=to_small(k.target),source=to_small(k.source);
  small_gicp::KdTree<small_gicp::PointCloud> target_tree(target),source_tree(source);
  small_gicp::estimate_covariances(*target,target_tree,20);small_gicp::estimate_covariances(*source,source_tree,20);
  small_gicp::Registration<small_gicp::GICPFactor,small_gicp::SerialReduction> reg;
  reg.rejector.max_dist_sq=k.max_distance*k.max_distance;reg.optimizer.max_iterations=64;
  reg.criteria.translation_eps=1e-7;reg.criteria.rotation_eps=1e-7;
  const auto r=reg.align(*target,*source,target_tree,Eigen::Isometry3d::Identity());
  return {r.T_target_source.matrix(),r.iterations+1,r.converged};
}
std::pair<double,double> errors(const Outcome& o,const Eigen::Matrix4d& truth){
  require(o.transform.allFinite(),"nonfinite transform");
  const Eigen::Matrix3d dr=o.transform.topLeftCorner<3,3>()*truth.topLeftCorner<3,3>().transpose();
  return {Eigen::AngleAxisd(dr).angle(),(o.transform.topRightCorner<3,1>()-truth.topRightCorner<3,1>()).norm()};
}
template<class F> void measure(const Case& k,const std::string& library,std::size_t threads,std::size_t repeats,F fn){
  const auto first=fn();const auto [re,te]=errors(first,k.truth);
  // Accuracy against the known transform is required; convergence of the step
  // criterion is recorded rather than required (inputs with far returns can
  // keep switching correspondences at the 1e-7 step level).
  require(re<=k.rotation_limit&&te<=k.translation_limit,library+" did not recover the known transform on "+k.name);
  std::vector<double> ms;
  for(std::size_t r=0;r<repeats;++r){
    const auto a=Clock::now();const auto out=fn();const auto b=Clock::now();
    require(out.iterations==first.iterations&&(out.transform-first.transform).norm()<1e-12,library+" changed across repeats");
    sink=out.transform.sum();ms.push_back(std::chrono::duration<double,std::milli>(b-a).count());
  }
  std::sort(ms.begin(),ms.end());
  auto [it,inserted]=first_pose.try_emplace(k.name,first.transform);
  const auto [ar,at]=errors(first,it->second);
  std::cout<<k.name<<','<<k.source.size()<<','<<k.target.size()<<','<<library<<','<<threads<<','<<ms[repeats/2]<<','<<ms.front()<<','<<ms.back()
           <<','<<first.iterations<<','<<(first.converged?"true":"false")<<','<<re<<','<<te<<','<<ar<<','<<at<<",true\n";
}
} // namespace

int main(int argc,char** argv){try{
  std::string input,pair_target,pair_source,truth_text,label="pair";std::size_t repeats=7;
  for(int i=1;i<argc;++i){const std::string a=argv[i];require(i+1<argc,"missing value");const std::string v=argv[++i];
    if(a=="--input")input=v;else if(a=="--repeats")repeats=std::stoull(v);
    else if(a=="--pair"){pair_target=v;require(i+1<argc,"--pair needs two files");pair_source=argv[++i];}
    else if(a=="--truth")truth_text=v;else if(a=="--label")label=v;else throw std::runtime_error("unknown option "+a);}
  require(repeats>0,"repeats must be positive");
  const auto truth=truth_transform();
  std::vector<Case> cases;
  if(!pair_target.empty()){
    std::istringstream in(truth_text);Eigen::Matrix4d t=Eigen::Matrix4d::Identity();
    for(int r=0;r<3;++r)for(int c=0;c<4;++c)require(static_cast<bool>(in>>t(r,c)),"--truth needs 12 numbers");
    auto load=[](const std::string& f){const auto s=apexcloud::read_ply<double>(f);Cloud c(s.size());c.points=s.points;return apexcloud::voxel_downsample(c,0.25);};
    Case k;k.name=label;k.target=load(pair_target);k.source=load(pair_source);k.truth=t;
    k.max_distance=2.0;k.rotation_limit=1e-2;k.translation_limit=0.25;cases.push_back(std::move(k));
  }else{
  {Case k;k.name="walls_cylinder";k.target=scene(0.0,2);k.source=transformed(scene(0.5,2),truth.inverse());
   k.truth=truth;k.max_distance=0.5;k.rotation_limit=2e-3;k.translation_limit=5e-3;cases.push_back(std::move(k));}
  if(!input.empty()){
    const auto scan=apexcloud::read_ply<double>(input);Cloud xyz(scan.size());xyz.points=scan.points;
    Case k;k.name="boreas_resampled";k.target=resample(xyz,0.25,Eigen::Vector3d::Zero());
    k.source=transformed(resample(xyz,0.25,Eigen::Vector3d(0.11,0.07,0.03)),truth.inverse());
    k.truth=truth;k.max_distance=1.0;k.rotation_limit=2e-3;k.translation_limit=2e-2;cases.push_back(std::move(k));
  }
  }
  std::cout<<std::setprecision(12)<<"# k=20; epsilon=1e-3; max_iterations=64; tolerances=1e-7; end-to-end (trees, covariances, solve); warmups=1; repeats="<<repeats<<"\n";
  std::cout<<"case,source_points,target_points,library,threads,median_ms,min_ms,max_ms,iterations,converged,rotation_error_rad,translation_error_m,agreement_rotation_rad,agreement_translation_m,accuracy_verified\n";
  for(const auto& k:cases){
    measure(k,"apexcloud_gicp",1,repeats,[&]{return run_apex(k,1);});
    measure(k,"small_gicp_gicp",1,repeats,[&]{return run_small(k);});
    measure(k,"apexcloud_gicp",4,repeats,[&]{return run_apex(k,4);});
  }
  return 0;
}catch(const std::exception& e){std::cerr<<"GICP comparison failed: "<<e.what()<<'\n';return 1;}}
