// SPDX-License-Identifier: MIT
// Thread scaling of KD construction and batch queries. Every threaded result is
// compared with the single-thread result (indices and distance bits) before
// timing. With APEXCLOUD_THREADS_NANOFLANN, nanoflann's own concurrent build
// (n_thread_build) is timed on the same coordinates as a reference.
#include <apexcloud/spatial/kdtree.hpp>
#include <apexcloud/io/io.hpp>
#ifdef APEXCLOUD_THREADS_NANOFLANN
#include <nanoflann.hpp>
#endif
#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <sstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <random>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace {
using Cloud=apexcloud::PointCloud<double>;
using Clock=std::chrono::steady_clock;
volatile std::uint64_t sink=0;
void require(bool yes,const std::string& reason){if(!yes)throw std::runtime_error(reason);}
Cloud generate(std::size_t n){
  Cloud c(n);std::mt19937_64 rng(20261128);std::uniform_real_distribution<double> u(-100.,100.);
  for(std::size_t i=0;i<n;++i)c.points.col(i)<<u(rng),u(rng),u(rng);
  return c;
}
Eigen::Matrix<double,3,Eigen::Dynamic> probes(const Cloud& c,std::size_t n){
  Eigen::Matrix<double,3,Eigen::Dynamic> q(3,static_cast<Eigen::Index>(n));
  std::mt19937_64 rng(7701);std::uniform_int_distribution<std::size_t> choose(0,c.size()-1);
  for(std::size_t i=0;i<n;++i){Eigen::Vector3d p=c.points.col(static_cast<Eigen::Index>(choose(rng)));if(i%4)p+=Eigen::Vector3d(.013,.027,.039);q.col(static_cast<Eigen::Index>(i))=p;}
  return q;
}
std::uint64_t digest(const std::vector<std::vector<apexcloud::Neighbor>>& hits){
  std::uint64_t h=1469598103934665603ULL;
  for(const auto& row:hits)for(const auto& n:row){
    std::uint64_t bits;std::memcpy(&bits,&n.squared_distance,sizeof bits);
    h=(h^n.index^bits)*1099511628211ULL;
  }
  return h;
}
template<class F> double timed(F&& fn){const auto a=Clock::now();fn();const auto b=Clock::now();return std::chrono::duration<double,std::milli>(b-a).count();}
void row(const std::string& ds,std::size_t n,std::size_t queries,const std::string& op,const std::string& impl,std::size_t threads,int rep,double ms){
  std::cout<<ds<<','<<n<<','<<queries<<','<<op<<','<<impl<<','<<threads<<','<<rep<<','<<ms<<",true\n";
}
#ifdef APEXCLOUD_THREADS_NANOFLANN
struct Source {
  const Eigen::Matrix<double,3,Eigen::Dynamic>* m;
  std::size_t kdtree_get_point_count() const {return static_cast<std::size_t>(m->cols());}
  double kdtree_get_pt(std::uint32_t i,std::size_t d) const {return (*m)(static_cast<Eigen::Index>(d),static_cast<Eigen::Index>(i));}
  template<class B> bool kdtree_get_bbox(B&) const {return false;}
};
using NanoTree=nanoflann::KDTreeSingleIndexAdaptor<nanoflann::L2_Simple_Adaptor<double,Source,double,std::uint32_t>,Source,3,std::uint32_t>;
#endif

void run(const std::string& ds,const Cloud& c,std::size_t query_count,int repeats,const std::vector<std::size_t>& thread_counts,double radius){
  const auto q=probes(c,query_count);
  apexcloud::KDTree<double> serial(c,16,1);
  const auto ref_knn=digest(serial.batch_knn(q,10,1)),ref_radius=digest(serial.batch_radius(q,radius,1));
  for(auto t:thread_counts){
    apexcloud::KDTree<double> tree(c,16,t);
    require(digest(tree.batch_knn(q,10,t))==ref_knn,"threaded kNN differs");
    require(digest(tree.batch_radius(q,radius,t))==ref_radius,"threaded radius differs");
  }
  std::cerr<<ds<<": validated "<<thread_counts.size()<<" thread counts against single-thread results\n";
  std::ostringstream radius_name;radius_name<<"batch_radius_"<<radius;
  for(int r=-1;r<repeats;++r){  // r = -1 is the untimed warmup
    for(std::size_t j=0;j<thread_counts.size();++j){
      const auto t=thread_counts[(j+static_cast<std::size_t>(std::max(r,0)))%thread_counts.size()];
      std::unique_ptr<apexcloud::KDTree<double>> tree;
      const double build_ms=timed([&]{tree=std::make_unique<apexcloud::KDTree<double>>(c,16,t);});
      require(tree->size()==c.size(),"size");
      std::uint64_t h1=0,h2=0;
      const double knn_ms=timed([&]{h1=digest(tree->batch_knn(q,10,t));});
      const double rad_ms=timed([&]{h2=digest(tree->batch_radius(q,radius,t));});
      require(h1==ref_knn&&h2==ref_radius,"timed result differs");sink=h1^h2;
      if(r>=0){row(ds,c.size(),1,"build","apexcloud",t,r,build_ms);row(ds,c.size(),query_count,"batch_knn10","apexcloud",t,r,knn_ms);
               row(ds,c.size(),query_count,radius_name.str(),"apexcloud",t,r,rad_ms);}
#ifdef APEXCLOUD_THREADS_NANOFLANN
      Source source{&c.points};std::unique_ptr<NanoTree> nano;
      const double nano_ms=timed([&]{nano=std::make_unique<NanoTree>(3,source,nanoflann::KDTreeSingleIndexAdaptorParams(10,nanoflann::KDTreeSingleIndexAdaptorFlags::None,static_cast<unsigned>(t)));});
      std::vector<std::uint32_t> ids(1);std::vector<double> ds1(1);
      require(nano->knnSearch(q.col(0).data(),1,ids.data(),ds1.data())==1,"nanoflann probe");
      if(r>=0)row(ds,c.size(),1,"build","nanoflann_leaf10_inplace",t,r,nano_ms);
#endif
    }
  }
}
} // namespace

int main(int argc,char** argv){try{
  std::string input;std::size_t points=1000000,queries=20000;int repeats=7;
  for(int i=1;i<argc;++i){const std::string a=argv[i];require(i+1<argc,"missing value");const std::string v=argv[++i];
    if(a=="--input")input=v;else if(a=="--points")points=std::stoull(v);else if(a=="--queries")queries=std::stoull(v);
    else if(a=="--repeats")repeats=std::stoi(v);else throw std::runtime_error("unknown option "+a);}
  require(points>0&&queries>0&&repeats>0,"counts must be positive");
  const std::size_t hw=std::max(1u,std::thread::hardware_concurrency());
  std::vector<std::size_t> counts{1};for(std::size_t t=2;t<=hw;t*=2)counts.push_back(t);
  std::cout<<std::setprecision(12)<<"# hardware_concurrency="<<hw<<"; leaf=16; warmups=1; repeats="<<repeats<<"; rotating thread order\n";
  std::cout<<"dataset,points,queries,operation,implementation,threads,repeat,milliseconds,equivalence_verified\n";
  if(!input.empty()){auto c=apexcloud::read_ply<double>(input);run("boreas",c,queries,repeats,counts,0.5);}
  else run("volume",generate(points),queries,repeats,counts,1.0);
  return 0;
}catch(const std::exception& e){std::cerr<<"thread benchmark failed: "<<e.what()<<'\n';return 1;}}
