// SPDX-License-Identifier: MIT
// Optional nanoflann (BSD-2-Clause) comparison; nanoflann is a benchmark-only
// dependency included from a caller-supplied checkout and is not vendored.
//
// Both libraries index the same owned 3xN double matrix. ApexCloud copies it
// into its tree snapshot; nanoflann indexes the caller's storage in place, so a
// separate nanoflann "snapshot" build row also copies the matrix first. Both
// evaluate squared distances as sum += (q_d - p_d)^2 over x, y, z in double, so
// returned distances must be bit-identical. ApexCloud is timed with the default
// median split and with KDTreeSplitRule::midpoint. nanoflann does not define an order
// among equal distances; ApexCloud orders ties by original index.
#include <apexcloud/spatial/kdtree.hpp>
#include <apexcloud/io/io.hpp>
#include <nanoflann.hpp>
#include <algorithm>
#include <bit>
#include <chrono>
#include <cstdint>
#include <functional>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <random>
#include <sstream>
#include <string>
#include <vector>

namespace {
using Cloud=apexcloud::PointCloud<double>;
using Matrix=Eigen::Matrix<double,3,Eigen::Dynamic>;
using Queries=std::vector<Eigen::Vector3d>;
using Clock=std::chrono::steady_clock;
volatile std::uint64_t sink=0;
void require(bool yes,const std::string& reason){if(!yes)throw std::runtime_error(reason);}

struct MatrixSource {
  const Matrix* points;
  std::size_t kdtree_get_point_count() const {return static_cast<std::size_t>(points->cols());}
  double kdtree_get_pt(std::uint32_t i,std::size_t d) const {return (*points)(static_cast<Eigen::Index>(d),static_cast<Eigen::Index>(i));}
  template<class Box> bool kdtree_get_bbox(Box&) const {return false;}
};
using NanoTree=nanoflann::KDTreeSingleIndexAdaptor<nanoflann::L2_Simple_Adaptor<double,MatrixSource,double,std::uint32_t>,MatrixSource,3,std::uint32_t>;
struct Nano {
  std::unique_ptr<Matrix> owned; MatrixSource source; std::unique_ptr<NanoTree> tree;
  Nano(const Matrix& points,std::size_t leaf,bool copy){
    if(copy)owned=std::make_unique<Matrix>(points);
    source.points=copy?owned.get():&points;
    tree=std::make_unique<NanoTree>(3,source,nanoflann::KDTreeSingleIndexAdaptorParams(leaf,nanoflann::KDTreeSingleIndexAdaptorFlags::None,1));
  }
};

struct Options {std::size_t points=1000000,queries=1000,repeats=7,build_repeats=3;double radius=.5,probe_scale=1;std::string input,scenario="all";};
Options parse(int argc,char** argv){
  Options o;
  for(int i=1;i<argc;++i){const std::string a=argv[i];require(i+1<argc,"missing option value");const std::string v=argv[++i];
    if(a=="--radius"){std::size_t used=0;o.radius=std::stod(v,&used);require(used==v.size()&&std::isfinite(o.radius)&&o.radius>=0,"radius must be finite and nonnegative");}
    else if(a=="--probe-scale"){std::size_t used=0;o.probe_scale=std::stod(v,&used);require(used==v.size()&&std::isfinite(o.probe_scale)&&o.probe_scale>=0,"probe scale must be finite and nonnegative");}
    else if(a=="--input")o.input=v;else if(a=="--scenario")o.scenario=v;
    else{require(!v.empty()&&v.find_first_not_of("0123456789")==std::string::npos,"expected positive integer");const auto n=std::stoull(v);
      if(a=="--points")o.points=n;else if(a=="--queries")o.queries=n;else if(a=="--repeats")o.repeats=n;else if(a=="--build-repeats")o.build_repeats=n;
      else throw std::runtime_error("unknown option: "+a);}}
  require(o.points>0&&o.queries>0&&o.repeats>0&&o.build_repeats>0,"counts must be positive");
  require(o.scenario=="all"||o.scenario=="volume"||o.scenario=="thin"||o.scenario=="duplicates","invalid scenario");
  return o;
}
// Same generators and probes as kdtree_prune_compare.cpp.
Cloud generate(std::size_t n,const std::string& shape){
  Cloud c(n);std::mt19937_64 rng(20261128);std::uniform_real_distribution<double> uniform(-100.,100.);
  for(std::size_t i=0;i<n;++i){
    if(shape=="duplicates"){const auto group=i%1024;c.points.col(i)<<double(group%32)*2.,double(group/32)*2.,0.;}
    else{c.points.col(i)<<uniform(rng),uniform(rng),uniform(rng);if(shape=="thin"){c.points(1,i)*=1e-4;c.points(2,i)*=1e-6;}}
  }
  return c;
}
// Three of every four probes are offset by (0.013, 0.027, 0.039) * scale (about
// 4.9 cm at scale 1, sized for LiDAR scans); --probe-scale adapts them to
// object-scale clouds or moves them further off the surface.
Queries probes(const Cloud& c,std::size_t n,double scale){
  Queries q;q.reserve(n);std::mt19937_64 rng(7701);std::uniform_int_distribution<std::size_t> choose(0,c.size()-1);
  for(std::size_t i=0;i<n;++i){Eigen::Vector3d p=c.points.col(choose(rng));if(i%4!=0)p+=scale*Eigen::Vector3d(.013,.027,.039);q.push_back(p);}
  return q;
}
double metric(const Matrix& m,std::size_t i,const Eigen::Vector3d& q){
  double s=0;for(int d=0;d<3;++d){const double delta=q[d]-m(d,static_cast<Eigen::Index>(i));s+=delta*delta;}return s;
}
// nanoflann's radius search is exclusive (dist < r^2); ApexCloud's is inclusive.
// For doubles, dist < nextafter(r^2, +inf) is exactly dist <= r^2, so both
// libraries are asked for the same set.
double inclusive(double r){return std::nextafter(r*r,std::numeric_limits<double>::infinity());}
std::uint64_t mix(std::uint64_t h,double d){return (h^std::bit_cast<std::uint64_t>(d))*1099511628211ULL;}

// Validation: identical sorted distance bits from both libraries, valid and
// distinct indices whose recomputed distance matches, ApexCloud's exact
// (distance, index) order, and an exhaustive oracle for the first `oracle_count`.
void validate(const Cloud& c,const Queries& q,const apexcloud::KDTree<double>& apex,const Nano& nano,double radius,std::size_t oracle_count){
  const Matrix& m=c.points;apexcloud::KDTree<double>::QueryWorkspace w;w.reserve(64);
  std::vector<std::uint32_t> ids(64);std::vector<double> ds(64);std::vector<nanoflann::ResultItem<std::uint32_t,double>> matches;
  for(std::size_t qi=0;qi<q.size();++qi){
    std::vector<std::pair<double,std::size_t>> oracle;
    if(qi<oracle_count){for(std::size_t i=0;i<c.size();++i)oracle.push_back({metric(m,i,q[qi]),i});std::sort(oracle.begin(),oracle.end());}
    for(std::size_t k:{1,10,17,64}){
      const auto& a=apex.knn_into(q[qi],k,w);
      require(nano.tree->knnSearch(q[qi].data(),k,ids.data(),ds.data())==k&&a.size()==k,"kNN count");
      std::vector<std::uint32_t> seen;
      for(std::size_t j=0;j<k;++j){
        require(std::bit_cast<std::uint64_t>(a[j].squared_distance)==std::bit_cast<std::uint64_t>(ds[j]),"kNN distance bits differ");
        require(ids[j]<c.size()&&metric(m,ids[j],q[qi])==ds[j]&&metric(m,a[j].index,q[qi])==a[j].squared_distance,"kNN index/distance mismatch");
        if(j)require(a[j-1].squared_distance<a[j].squared_distance||(a[j-1].squared_distance==a[j].squared_distance&&a[j-1].index<a[j].index),"ApexCloud order");
        seen.push_back(ids[j]);
        if(qi<oracle_count)require(a[j].index==oracle[j].second&&a[j].squared_distance==oracle[j].first,"kNN oracle");
      }
      std::sort(seen.begin(),seen.end());require(std::adjacent_find(seen.begin(),seen.end())==seen.end(),"duplicate nanoflann index");
    }
    const auto a=apex.radius(q[qi],radius);
    nanoflann::SearchParameters sorted;sorted.sorted=true;
    require(nano.tree->radiusSearch(q[qi].data(),inclusive(radius),matches,sorted)==a.size()&&matches.size()==a.size(),"radius count");
    std::vector<std::uint32_t> na;std::vector<std::size_t> aa;
    for(std::size_t j=0;j<a.size();++j){
      require(std::bit_cast<std::uint64_t>(a[j].squared_distance)==std::bit_cast<std::uint64_t>(matches[j].second),"radius distance bits");
      require(metric(m,matches[j].first,q[qi])==matches[j].second,"radius index/distance");
      na.push_back(matches[j].first);aa.push_back(a[j].index);
    }
    std::sort(na.begin(),na.end());std::sort(aa.begin(),aa.end());
    require(std::equal(na.begin(),na.end(),aa.begin(),aa.end(),[](auto x,auto y){return std::size_t(x)==y;}),"radius index sets differ");
    if(qi<oracle_count){std::size_t inside=0;for(const auto&o:oracle)inside+=o.first<=radius*radius;require(inside==a.size(),"radius oracle");}
  }
}

// Checksums mix only returned distance bits, which must agree across libraries.
std::uint64_t apex_knn(const apexcloud::KDTree<double>& t,const Queries& q,apexcloud::KDTree<double>::QueryWorkspace& w,std::size_t k){
  std::uint64_t h=1;for(const auto& p:q)for(const auto& n:t.knn_into(p,k,w))h=mix(h,n.squared_distance);return h;}
std::uint64_t apex_nearest(const apexcloud::KDTree<double>& t,const Queries& q){std::uint64_t h=1;for(const auto& p:q)h=mix(h,t.nearest(p)->squared_distance);return h;}
std::uint64_t apex_radius(const apexcloud::KDTree<double>& t,const Queries& q,double r,apexcloud::KDTree<double>::QueryWorkspace& w){std::uint64_t h=1;for(const auto& p:q)for(const auto& n:t.radius_into(p,r,w))h=mix(h,n.squared_distance);return h;}
std::uint64_t nano_knn(const Nano& t,const Queries& q,std::size_t k,std::vector<std::uint32_t>& ids,std::vector<double>& ds){
  std::uint64_t h=1;for(const auto& p:q){const auto n=t.tree->knnSearch(p.data(),k,ids.data(),ds.data());require(n==k,"nanoflann kNN count");for(std::size_t j=0;j<n;++j)h=mix(h,ds[j]);}return h;}
std::uint64_t nano_radius(const Nano& t,const Queries& q,double r,std::vector<nanoflann::ResultItem<std::uint32_t,double>>& matches){
  nanoflann::SearchParameters sorted;sorted.sorted=true;std::uint64_t h=1;
  for(const auto& p:q){require(t.tree->radiusSearch(p.data(),inclusive(r),matches,sorted)==matches.size(),"nanoflann radius count");for(const auto& m:matches)h=mix(h,m.second);}return h;}

template<class F> double timed(F&& fn,std::uint64_t& checksum){const auto a=Clock::now();checksum=fn();const auto b=Clock::now();sink=checksum;return std::chrono::duration<double,std::milli>(b-a).count();}
void row(const std::string& ds,const Cloud& c,std::size_t queries,const std::string& op,const std::string& impl,std::size_t leaf,std::size_t rep,double ms,std::uint64_t checksum){
  std::cout<<ds<<','<<c.size()<<','<<queries<<','<<op<<','<<impl<<','<<leaf<<','<<rep<<','<<ms<<','<<checksum<<",true\n";
}
struct Impl {std::string name;std::size_t leaf;std::function<std::uint64_t()> run;};
// One untimed warmup per implementation; every repeat rotates the start
// implementation so no library always runs first. Checksums must stay equal.
void compare(const std::string& ds,const Cloud& c,std::size_t queries,const std::string& op,std::size_t repeats,std::vector<Impl> impls,bool same_checksum){
  std::vector<std::uint64_t> expected;for(auto& i:impls)expected.push_back(i.run());
  if(same_checksum)for(auto e:expected)require(e==expected.front(),op+" checksum differs between libraries");
  for(std::size_t r=0;r<repeats;++r)for(std::size_t j=0;j<impls.size();++j){
    const auto& i=impls[(j+r)%impls.size()];const auto idx=(j+r)%impls.size();std::uint64_t checksum=0;const double ms=timed(i.run,checksum);
    require(checksum==expected[idx],op+" timed checksum differs");row(ds,c,queries,op,i.name,i.leaf,r,ms,checksum);
  }
}
void run(const std::string& ds,const Cloud& c,const Options& o){
  require(c.size()<std::numeric_limits<std::uint32_t>::max(),"nanoflann adapter uses 32-bit indices");
  const auto q=probes(c,o.queries,o.probe_scale);const Matrix& m=c.points;
  apexcloud::KDTree<double> apex(c),mid(c,16,1,apexcloud::KDTreeSplitRule::midpoint);Nano nano10(m,10,false),nano16(m,16,false);
  const std::size_t oracle_count=c.size()*q.size()<=4000000000ULL?q.size():std::min<std::size_t>(q.size(),64);
  validate(c,q,apex,nano10,o.radius,oracle_count);validate(c,q,apex,nano16,o.radius,0);validate(c,q,mid,nano16,o.radius,0);
  std::cerr<<ds<<": validated "<<q.size()<<" queries (probe scale "<<o.probe_scale<<"), exhaustive oracle for "<<oracle_count<<'\n';
  // Construction includes allocation (and, for snapshots, the coordinate copy)
  // but excludes destruction: the previous object is released before timing.
  struct Build {std::string name;std::size_t leaf;std::function<std::uint64_t()> make;std::function<void()> release;};
  std::unique_ptr<apexcloud::KDTree<double>> ab;std::unique_ptr<Nano> nb;
  std::vector<Build> builds{
    {"apexcloud_snapshot",16,[&]{ab=std::make_unique<apexcloud::KDTree<double>>(c);return std::uint64_t(ab->size());},[&]{ab.reset();}},
    {"apexcloud_midpoint_snapshot",16,[&]{ab=std::make_unique<apexcloud::KDTree<double>>(c,16,1,apexcloud::KDTreeSplitRule::midpoint);return std::uint64_t(ab->size());},[&]{ab.reset();}},
    {"nanoflann_inplace",10,[&]{nb=std::make_unique<Nano>(m,10,false);return std::uint64_t(nb->tree->size_);},[&]{nb.reset();}},
    {"nanoflann_inplace",16,[&]{nb=std::make_unique<Nano>(m,16,false);return std::uint64_t(nb->tree->size_);},[&]{nb.reset();}},
    {"nanoflann_snapshot",10,[&]{nb=std::make_unique<Nano>(m,10,true);return std::uint64_t(nb->tree->size_);},[&]{nb.reset();}},
  };
  for(auto& b:builds){b.release();b.make();}  // warmup
  for(std::size_t r=0;r<o.build_repeats;++r)for(std::size_t j=0;j<builds.size();++j){
    auto& b=builds[(j+r)%builds.size()];b.release();std::uint64_t checksum=0;const double ms=timed(b.make,checksum);
    require(checksum==c.size(),"build size");row(ds,c,1,"build",b.name,b.leaf,r,ms,checksum);
  }
  ab.reset();nb.reset();
  apexcloud::KDTree<double>::QueryWorkspace w;w.reserve(64);
  std::vector<std::uint32_t> ids(64);std::vector<double> dists(64);std::vector<nanoflann::ResultItem<std::uint32_t,double>> matches;
  compare(ds,c,q.size(),"nearest",o.repeats,{
    {"apexcloud",16,[&]{return apex_nearest(apex,q);}},
    {"apexcloud_midpoint",16,[&]{return apex_nearest(mid,q);}},
    {"nanoflann",10,[&]{return nano_knn(nano10,q,1,ids,dists);}},
    {"nanoflann",16,[&]{return nano_knn(nano16,q,1,ids,dists);}}},true);
  for(std::size_t k:{1,10,17,64})
    compare(ds,c,q.size(),"knn"+std::to_string(k),o.repeats,{
      {"apexcloud",16,[&,k]{return apex_knn(apex,q,w,k);}},
      {"apexcloud_midpoint",16,[&,k]{return apex_knn(mid,q,w,k);}},
      {"nanoflann",10,[&,k]{return nano_knn(nano10,q,k,ids,dists);}},
      {"nanoflann",16,[&,k]{return nano_knn(nano16,q,k,ids,dists);}}},true);
  std::ostringstream radius_name;radius_name<<"radius_"<<o.radius;
  // Both sort radius results into caller-reused storage: ApexCloud radius_into
  // with a QueryWorkspace, nanoflann radiusSearch with a reused vector.
  compare(ds,c,q.size(),radius_name.str(),o.repeats,{
    {"apexcloud",16,[&]{return apex_radius(apex,q,o.radius,w);}},
    {"apexcloud_midpoint",16,[&]{return apex_radius(mid,q,o.radius,w);}},
    {"nanoflann",10,[&]{return nano_radius(nano10,q,o.radius,matches);}},
    {"nanoflann",16,[&]{return nano_radius(nano16,q,o.radius,matches);}}},true);
}
} // namespace

int main(int argc,char** argv){try{
  const auto o=parse(argc,argv);
  std::cout<<std::setprecision(12)<<"dataset,points,queries,operation,implementation,leaf_size,repeat,milliseconds,checksum,equivalence_verified\n";
  if(!o.input.empty()){auto c=apexcloud::read_ply<double>(o.input);require(!c.empty(),"input must be nonempty");run("boreas",c,o);}
  else if(o.scenario=="all"){for(const auto* s:{"volume","thin","duplicates"})run(s,generate(o.points,s),o);}
  else run(o.scenario,generate(o.points,o.scenario),o);
  return 0;
}catch(const std::exception& e){std::cerr<<"nanoflann comparison failed: "<<e.what()<<'\n';return 1;}}
