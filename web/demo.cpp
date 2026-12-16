// SPDX-License-Identifier: MIT
// Browser demo: ApexCloud compiled to WebAssembly (single thread). Holds a target
// and a source cloud, can derive the source from the target by a known motion
// (so any cloud can be checked against ground truth) and runs the registration
// methods of the library on them.
#include <apexcloud/apexcloud.hpp>
#include <emscripten/bind.h>
#include <emscripten/val.h>
#include <chrono>
#include <cmath>
#include <optional>
#include <random>
#include <string>
#include <vector>

namespace {
using Cloud=apexcloud::PointCloud<double>;
using emscripten::val;

struct State {
  Cloud target,source;
  std::optional<Eigen::Matrix4d> truth;  // source -> target, when known
  Eigen::Matrix4d last=Eigen::Matrix4d::Identity();
} state;

Cloud& cloud(const std::string& role) {
  if(role=="target")return state.target;
  if(role=="source")return state.source;
  throw std::invalid_argument("role must be target or source");
}
val error(const std::exception& e) {val r=val::object();r.set("error",std::string(e.what()));return r;}
val matrix(const Eigen::Matrix4d& m) {
  val a=val::array();for(int r=0;r<4;++r)for(int c=0;c<4;++c)a.call<void>("push",m(r,c));return a;
}
std::pair<double,double> difference(const Eigen::Matrix4d& a,const Eigen::Matrix4d& b) {
  const Eigen::Matrix4d d=a.inverse()*b;
  return {Eigen::AngleAxisd(Eigen::Matrix3d(d.topLeftCorner<3,3>())).angle(),d.topRightCorner<3,1>().norm()};
}

// Floor, two walls and a cylinder (about 14k points), the scene of the tests.
val synthetic() {
  std::vector<Eigen::Vector3d> pts;
  for(int a=0;a<60;++a)for(int b=0;b<60;++b){
    const double u=a*0.1,v=b*0.1;pts.emplace_back(u,v,0);pts.emplace_back(u,0,v);pts.emplace_back(0,u,v);
  }
  for(int a=0;a<120;++a)for(int b=0;b<30;++b){
    const double th=a*2*3.14159265358979323846/120;pts.emplace_back(3+0.8*std::cos(th),3+0.8*std::sin(th),b*0.1);
  }
  Cloud c(pts.size());for(std::size_t i=0;i<pts.size();++i)c.points.col(static_cast<Eigen::Index>(i))=pts[i];
  state.target=std::move(c);state.source=Cloud();state.truth.reset();
  val r=val::object();r.set("points",static_cast<double>(state.target.size()));return r;
}

// Reads a PLY or PCD file that JS has written to the in-memory file system.
val load(const std::string& role,const std::string& path) {
  try{
    const bool pcd=path.size()>=4&&path.compare(path.size()-4,4,".pcd")==0;
    const auto in=pcd?apexcloud::read_pcd<double>(path):apexcloud::read_ply<double>(path);
    Cloud xyz(in.size());xyz.points=in.points;
    std::vector<Eigen::Index> finite;
    for(Eigen::Index i=0;i<xyz.points.cols();++i)if(xyz.points.col(i).allFinite())finite.push_back(i);
    Cloud kept(finite.size());for(std::size_t i=0;i<finite.size();++i)kept.points.col(static_cast<Eigen::Index>(i))=xyz.points.col(finite[i]);
    cloud(role)=std::move(kept);state.truth.reset();
    val r=val::object();r.set("points",static_cast<double>(cloud(role).size()));
    r.set("dropped",static_cast<double>(in.size()-finite.size()));return r;
  }catch(const std::exception& e){return error(e);}
}

val downsample(const std::string& role,double leaf) {
  try{
    auto& c=cloud(role);const auto before=c.size();c=apexcloud::voxel_downsample(c,leaf);
    val r=val::object();r.set("before",static_cast<double>(before));r.set("after",static_cast<double>(c.size()));return r;
  }catch(const std::exception& e){return error(e);}
}

// Source = truth^-1 applied to the target, with Gaussian noise and a random
// subset, so the registration should recover `truth`.
val perturb(double rx,double ry,double rz,double tx,double ty,double tz,double noise,double keep,unsigned seed) {
  try{
    if(state.target.size()==0)throw std::invalid_argument("load or generate a target first");
    if(!(keep>0&&keep<=1)||!(noise>=0)||!std::isfinite(noise))throw std::invalid_argument("keep must be in (0, 1] and noise >= 0");
    const double deg=3.14159265358979323846/180;
    Eigen::Matrix4d t=Eigen::Matrix4d::Identity();
    t.topLeftCorner<3,3>()=(Eigen::AngleAxisd(rz*deg,Eigen::Vector3d::UnitZ())*Eigen::AngleAxisd(ry*deg,Eigen::Vector3d::UnitY())*
                            Eigen::AngleAxisd(rx*deg,Eigen::Vector3d::UnitX())).toRotationMatrix();
    t.topRightCorner<3,1>()<<tx,ty,tz;
    // Rotate about the target centroid so the rotation does not swing far clouds away.
    const Eigen::Vector3d centre=state.target.points.rowwise().mean();
    Eigen::Matrix4d to=Eigen::Matrix4d::Identity(),back=Eigen::Matrix4d::Identity();to.topRightCorner<3,1>()=-centre;back.topRightCorner<3,1>()=centre;
    const Eigen::Matrix4d truth=back*t*to,inverse=truth.inverse();
    std::mt19937 rng(seed);std::uniform_real_distribution<double> u(0,1);std::normal_distribution<double> n(0,noise>0?noise:1);
    std::vector<Eigen::Vector3d> pts;
    for(Eigen::Index i=0;i<state.target.points.cols();++i){
      if(u(rng)>keep)continue;
      Eigen::Vector3d p=inverse.topLeftCorner<3,3>()*state.target.points.col(i)+inverse.topRightCorner<3,1>();
      if(noise>0)for(int d=0;d<3;++d)p[d]+=n(rng);
      pts.push_back(p);
    }
    Cloud s(pts.size());for(std::size_t i=0;i<pts.size();++i)s.points.col(static_cast<Eigen::Index>(i))=pts[i];
    state.source=std::move(s);state.truth=truth;
    val r=val::object();r.set("points",static_cast<double>(state.source.size()));r.set("truth",matrix(truth));return r;
  }catch(const std::exception& e){return error(e);}
}

val run(const std::string& method,double max_distance,double resolution,int neighbors,int max_iterations) {
  try{
    if(state.target.size()==0||state.source.size()==0)throw std::invalid_argument("target and source are both needed");
    if(max_iterations<1)throw std::invalid_argument("max_iterations must be positive");
    const auto iterations=static_cast<std::size_t>(max_iterations);
    const auto start=std::chrono::steady_clock::now();
    apexcloud::RegistrationResult result;
    if(method=="icp"){apexcloud::ICPOptions o;o.max_correspondence_distance=max_distance;o.max_iterations=iterations;
      result=apexcloud::icp(state.source,state.target,o);}
    else if(method=="point_to_plane"){apexcloud::PointToPlaneOptions o;o.max_correspondence_distance=max_distance;o.max_iterations=iterations;
      result=apexcloud::point_to_plane_icp(state.source,state.target,o);}
    else if(method=="gicp"){apexcloud::GICPOptions o;o.max_correspondence_distance=max_distance;o.max_iterations=iterations;
      result=apexcloud::gicp(state.source,state.target,o);}
    else if(method=="vgicp"){apexcloud::VGICPOptions o;o.max_correspondence_distance=max_distance;o.max_iterations=iterations;
      o.voxel_size=resolution;o.neighbor_voxels=neighbors;result=apexcloud::vgicp(state.source,state.target,o);}
    else if(method=="ndt"){apexcloud::NDTOptions o;o.max_correspondence_distance=max_distance;o.max_iterations=iterations;
      o.resolution=resolution;o.neighbor_voxels=neighbors;result=apexcloud::ndt(state.source,state.target,o);}
    else throw std::invalid_argument("unknown method "+method);
    const double ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count();
    state.last=result.transformation;
    val r=val::object();
    r.set("transformation",matrix(result.transformation));r.set("iterations",static_cast<double>(result.iterations));
    r.set("converged",result.converged);r.set("fitness",result.fitness);
    r.set("rmse",std::isfinite(result.rmse)?val(result.rmse):val::null());
    r.set("correspondences",static_cast<double>(result.correspondences));r.set("ms",ms);
    if(state.truth){const auto [rot,trans]=difference(*state.truth,result.transformation);r.set("rotation_error",rot);r.set("translation_error",trans);}
    return r;
  }catch(const std::exception& e){return error(e);}
}

// xyz as a Float32Array copy; `aligned` applies the last estimate to the source.
val points(const std::string& role,bool aligned) {
  const Cloud& c=cloud(role);
  const Eigen::Matrix4d t=aligned?state.last:Eigen::Matrix4d::Identity();
  std::vector<float> xyz(3*c.size());
  for(std::size_t i=0;i<c.size();++i){
    const Eigen::Vector3d p=t.topLeftCorner<3,3>()*c.points.col(static_cast<Eigen::Index>(i))+t.topRightCorner<3,1>();
    for(int d=0;d<3;++d)xyz[3*i+static_cast<std::size_t>(d)]=static_cast<float>(p[d]);
  }
  val view(emscripten::typed_memory_view(xyz.size(),xyz.data()));
  return val::global("Float32Array").new_(view);  // copy: xyz dies here
}
std::string version() {return apexcloud::version_string;}
}  // namespace

EMSCRIPTEN_BINDINGS(apexcloud_web) {
  emscripten::function("synthetic",&synthetic);
  emscripten::function("load",&load);
  emscripten::function("downsample",&downsample);
  emscripten::function("perturb",&perturb);
  emscripten::function("run",&run);
  emscripten::function("points",&points);
  emscripten::function("version",&version);
}
