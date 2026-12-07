// SPDX-License-Identifier: MIT
// ApexCloud side of the Open3D basic-operation comparison
// (benchmarks/basic_ops_open3d.py). On one cloud it times, with --threads:
// - KD-tree build, batch kNN (k = 10) and batch radius search over --queries
//   seeded probes (75% displaced by (0.013, 0.027, 0.039) * --probe-scale);
// - voxel-centroid downsampling at --voxel;
// - normals from 20 nearest neighbours (no orientation).
// It writes the probes and its outputs to --dump-dir as raw little-endian
// doubles / uint64 for the Python side to check Open3D against:
// probes.f64 (3 x Q), knn_dist.f64 (k x Q), radius_count.u64 (Q),
// voxel.f64 (3 x V, sorted lexicographically), normals.f64 (3 x N).
// Medians over --repeats after one warmup.
#include <apexcloud/features/normals.hpp>
#include <apexcloud/filters/filters.hpp>
#include <apexcloud/io/io.hpp>
#include <apexcloud/spatial/kdtree.hpp>
#include <algorithm>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <random>
#include <string>
#include <vector>

namespace {
using Cloud=apexcloud::PointCloud<double>;
using Clock=std::chrono::steady_clock;
void require(bool yes,const std::string& reason){if(!yes)throw std::runtime_error(reason);}
template<class T> void dump(const std::filesystem::path& p,const T* data,std::size_t count){
  std::ofstream out(p,std::ios::binary);out.write(reinterpret_cast<const char*>(data),static_cast<std::streamsize>(count*sizeof(T)));require(static_cast<bool>(out),"write failed");
}
}

int main(int argc,char** argv){try{
  std::string input,label="cloud",dump_dir;std::size_t threads=1,queries=10000,repeats=5;double radius=0.5,voxel=0.5,probe_scale=1.0;
  for(int i=1;i<argc;++i){const std::string a=argv[i];require(i+1<argc,"missing value");const std::string v=argv[++i];
    if(a=="--input")input=v;else if(a=="--label")label=v;else if(a=="--dump-dir")dump_dir=v;else if(a=="--threads")threads=std::stoull(v);
    else if(a=="--queries")queries=std::stoull(v);else if(a=="--repeats")repeats=std::stoull(v);else if(a=="--radius")radius=std::stod(v);
    else if(a=="--voxel")voxel=std::stod(v);else if(a=="--probe-scale")probe_scale=std::stod(v);else throw std::runtime_error("unknown option "+a);}
  require(!input.empty()&&!dump_dir.empty()&&repeats>0&&queries>0,"--input and --dump-dir are required");
  const auto scan=apexcloud::read_ply<double>(input);Cloud c(scan.size());c.points=scan.points;
  Eigen::Matrix<double,3,Eigen::Dynamic> q(3,static_cast<Eigen::Index>(queries));
  {std::mt19937_64 rng(7701);std::uniform_int_distribution<std::size_t> pick(0,c.size()-1);
   for(std::size_t i=0;i<queries;++i){Eigen::Vector3d p=c.points.col(static_cast<Eigen::Index>(pick(rng)));if(i%4)p+=probe_scale*Eigen::Vector3d(.013,.027,.039);q.col(static_cast<Eigen::Index>(i))=p;}}
  std::filesystem::create_directories(dump_dir);
  std::cout<<std::setprecision(10)<<"# points="<<c.size()<<"; queries="<<queries<<"; radius="<<radius<<"; voxel="<<voxel<<"; threads="<<threads<<"; warmups=1; repeats="<<repeats<<"\n";
  std::cout<<"library,dataset,operation,threads,median_ms,min_ms,max_ms\n";
  auto timed=[&](const std::string& op,const std::function<void()>& fn){
    fn();std::vector<double> ms;
    for(std::size_t r=0;r<repeats;++r){const auto a=Clock::now();fn();ms.push_back(std::chrono::duration<double,std::milli>(Clock::now()-a).count());}
    std::sort(ms.begin(),ms.end());
    std::cout<<"apexcloud,"<<label<<','<<op<<','<<threads<<','<<ms[ms.size()/2]<<','<<ms.front()<<','<<ms.back()<<"\n";
  };
  std::unique_ptr<apexcloud::KDTree<double>> tree;
  timed("build",[&]{tree=std::make_unique<apexcloud::KDTree<double>>(c,16,threads);});
  std::vector<std::vector<apexcloud::Neighbor>> knn,rad;
  timed("knn10",[&]{knn=tree->batch_knn(q,10,threads);});
  timed("radius",[&]{rad=tree->batch_radius(q,radius,threads);});
  Cloud down;timed("voxel",[&]{down=apexcloud::voxel_downsample(c,voxel,threads);});
  apexcloud::NormalEstimation normals;timed("normals_k20",[&]{normals=apexcloud::estimate_normals(c,20,std::nullopt,threads);});
  dump(std::filesystem::path(dump_dir)/"probes.f64",q.data(),static_cast<std::size_t>(q.size()));
  std::vector<double> kd;for(const auto& row:knn)for(const auto& n:row)kd.push_back(n.squared_distance);
  dump(std::filesystem::path(dump_dir)/"knn_dist.f64",kd.data(),kd.size());
  std::vector<std::uint64_t> counts;for(const auto& row:rad)counts.push_back(row.size());
  dump(std::filesystem::path(dump_dir)/"radius_count.u64",counts.data(),counts.size());
  std::vector<std::array<double,3>> v(down.size());
  for(std::size_t i=0;i<down.size();++i)for(int d=0;d<3;++d)v[i][static_cast<std::size_t>(d)]=down.points(d,static_cast<Eigen::Index>(i));
  std::sort(v.begin(),v.end());
  dump(std::filesystem::path(dump_dir)/"voxel.f64",v.empty()?nullptr:v[0].data(),3*v.size());
  dump(std::filesystem::path(dump_dir)/"normals.f64",normals.normals.data(),static_cast<std::size_t>(normals.normals.size()));
  return 0;
}catch(const std::exception& e){std::cerr<<"basic ops failed: "<<e.what()<<'\n';return 1;}}
