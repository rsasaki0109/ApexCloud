// SPDX-License-Identifier: MIT
// Original ApexCloud baseline frozen from 67cd66a4a7fd852ea626f40d8b682ec232e98ca9.
// Namespace change is the only baseline algorithm modification.
#include <apexcloud/spatial/kdtree.hpp>
#include <apexcloud/io/io.hpp>
#include <bit>
#include <chrono>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <memory>
#include <random>
#include <string>
namespace baseline {
using apexcloud::PointCloud;
struct Neighbor {
  std::size_t index;
  // May be infinity if the exact square exceeds double range. Internal search
  // comparisons use binary scaling to preserve ordering and radius membership.
  double squared_distance;
};
namespace detail {
template <class A, class B> inline bool neighbor_less(const A& a, const B& b) {
  return a.squared_distance < b.squared_distance ||
         (a.squared_distance == b.squared_distance && a.index < b.index);
}
// Common distances use an ordinary double. Only overflow/underflow cases use
// a binary scale, so correctness does not depend on a wider long double type.
struct ScaledSquaredDistance {
  double value=0;
  int exponent=0;
  explicit operator double() const { return std::ldexp(value,exponent); }
  friend bool operator<(const ScaledSquaredDistance&a,const ScaledSquaredDistance&b) {
    if(a.exponent==b.exponent)return a.value<b.value;
    if(a.value==0||b.value==0)return a.value<b.value;
    int ae=0,be=0;
    const double am=std::frexp(a.value,&ae),bm=std::frexp(b.value,&be);
    ae+=a.exponent;be+=b.exponent;
    return ae<be||(ae==be&&am<bm);
  }
  friend bool operator==(const ScaledSquaredDistance&a,const ScaledSquaredDistance&b) {
    return !(a<b)&&!(b<a);
  }
  friend bool operator<=(const ScaledSquaredDistance&a,const ScaledSquaredDistance&b) {return !(b<a);}
};
inline ScaledSquaredDistance scaled_square(double value) {
  const double square=value*value;
  if((std::isfinite(square)&&square>0)||value==0)return {square,0};
  int exponent=0;const double mantissa=std::frexp(value,&exponent);
  return {mantissa*mantissa,2*exponent};
}
inline ScaledSquaredDistance scaled_difference_square(double a,double b) {
  const double delta=a-b,square=delta*delta;
  if((std::isfinite(square)&&square>0)||a==b)return {square,0};
  const double scale=std::max(std::abs(a),std::abs(b));
  int exponent=0;const double mantissa=std::frexp(scale,&exponent);
  const double normalized=(a/scale-b/scale)*mantissa;
  return {normalized*normalized,2*exponent};
}
template <class A, class B>
ScaledSquaredDistance wide_squared_distance(const Eigen::MatrixBase<A>& a, const Eigen::MatrixBase<B>& b) {
  double sum=0,scale=0;bool equal=true;
  for(int d=0;d<3;++d){const double av=a.derived().coeff(d),bv=b.derived().coeff(d),delta=av-bv;
    sum+=delta*delta;equal=equal&&(av==bv);scale=std::max({scale,std::abs(av),std::abs(bv)});}
  if((std::isfinite(sum)&&sum>0)||equal)return {sum,0};
  int exponent=0;const double mantissa=std::frexp(scale,&exponent);sum=0;
  for(int d=0;d<3;++d){const double delta=(a.derived().coeff(d)/scale-b.derived().coeff(d)/scale)*mantissa;sum+=delta*delta;}
  return {sum,2*exponent};
}
}

// Owns its coordinates: subsequent source mutation and destruction are safe.
// Exact Euclidean queries; ties are ordered by original point index.
template <typename Scalar = float> class KDTree {
  struct Node { std::size_t point; int axis; std::ptrdiff_t left=-1, right=-1; };
  Eigen::Matrix<double, 3, Eigen::Dynamic> points_;
  std::vector<std::size_t> order_;
  std::vector<Node> nodes_;
  std::ptrdiff_t root_=-1;
  std::ptrdiff_t build(std::size_t first, std::size_t last, int depth) {
    if (first == last) return -1;
    // Thin/planar clouds need occupied-span splits: cycling through a nearly
    // constant axis creates weak pruning planes at every third level.
    int axis=0;
    if(last-first>1){
      Eigen::Vector3d lower=points_.col(order_[first]),upper=lower;
      for(auto pos=first+1;pos<last;++pos){
        lower=lower.cwiseMin(points_.col(order_[pos]));
        upper=upper.cwiseMax(points_.col(order_[pos]));
      }
      auto widest=detail::scaled_difference_square(upper[0],lower[0]);
      for(int d=1;d<3;++d){
        const auto width=detail::scaled_difference_square(upper[d],lower[d]);
        if(widest<width){axis=d;widest=width;}
      }
    }
    const auto mid=first+(last-first)/2;
    std::nth_element(order_.begin()+first,order_.begin()+mid,order_.begin()+last,
      [&](auto a, auto b) { return points_(axis,a)<points_(axis,b) ||
        (points_(axis,a)==points_(axis,b) && a<b); });
    const auto node=static_cast<std::ptrdiff_t>(nodes_.size());
    nodes_.push_back({order_[mid],axis,-1,-1});
    const auto left=build(first,mid,depth+1), right=build(mid+1,last,depth+1);
    nodes_[node].left=left; nodes_[node].right=right;
    return node;
  }
  template <typename Derived> static Eigen::Vector3d query(const Eigen::MatrixBase<Derived>& q) {
    if(q.size()!=3) throw std::invalid_argument("query must have three coordinates");
    Eigen::Vector3d out; for(int i=0;i<3;++i) out[i]=static_cast<double>(q.derived().coeff(i));
    if(!out.allFinite()) throw std::invalid_argument("query must be finite");
    return out;
  }
  struct Candidate { std::size_t index; detail::ScaledSquaredDistance squared_distance; };
  struct Worse { bool operator()(const Candidate&a,const Candidate&b) const {return detail::neighbor_less(a,b);} };
  void search_knn(std::ptrdiff_t id,const Eigen::Vector3d& q,std::size_t k,std::vector<Candidate>& heap) const {
    if(id<0) return;
    const auto& n=nodes_[id];
    Candidate candidate{n.point,detail::wide_squared_distance(points_.col(n.point),q)};
    if(heap.size()<k) {heap.push_back(candidate);std::push_heap(heap.begin(),heap.end(),Worse{});}
    else if(detail::neighbor_less(candidate,heap.front())) {
      std::pop_heap(heap.begin(),heap.end(),Worse{});heap.back()=candidate;
      std::push_heap(heap.begin(),heap.end(),Worse{});
    }
    const bool left_first=q[n.axis]<=points_(n.axis,n.point);
    const auto plane_distance=detail::scaled_difference_square(q[n.axis],points_(n.axis,n.point));
    search_knn(left_first?n.left:n.right,q,k,heap);
    if(heap.size()<k || plane_distance<=heap.front().squared_distance)
      search_knn(left_first?n.right:n.left,q,k,heap);
  }
  void search_nearest(std::ptrdiff_t id,const Eigen::Vector3d& q,Candidate& best) const {
    if(id<0) return;
    const auto& n=nodes_[id];
    const Candidate candidate{n.point,detail::wide_squared_distance(points_.col(n.point),q)};
    if(detail::neighbor_less(candidate,best)) best=candidate;
    const bool left_first=q[n.axis]<=points_(n.axis,n.point);
    search_nearest(left_first?n.left:n.right,q,best);
    // Equality must visit the other branch to preserve original-index tie order.
    if(detail::scaled_difference_square(q[n.axis],points_(n.axis,n.point))<=best.squared_distance)
      search_nearest(left_first?n.right:n.left,q,best);
  }
  void search_radius(std::ptrdiff_t id,const Eigen::Vector3d&q,detail::ScaledSquaredDistance r2,std::vector<Candidate>& out) const {
    if(id<0) return;
    const auto&n=nodes_[id];
    const auto d2=detail::wide_squared_distance(points_.col(n.point),q);
    if(d2<=r2) out.push_back({n.point,d2});
    const bool left_first=q[n.axis]<=points_(n.axis,n.point);
    const auto plane_distance=detail::scaled_difference_square(q[n.axis],points_(n.axis,n.point));
    search_radius(left_first?n.left:n.right,q,r2,out);
    if(plane_distance<=r2) search_radius(left_first?n.right:n.left,q,r2,out);
  }
public:
  // One workspace per concurrent caller. Buffers retain capacity between queries;
  // reserve(k) prepares allocation-free queries with at most k results. Returned
  // references remain valid only until this workspace is reused or destroyed.
  class QueryWorkspace {
    friend class KDTree;
    std::vector<Candidate> candidates_;
    std::vector<Neighbor> results_;
  public:
    void reserve(std::size_t k) {candidates_.reserve(k);results_.reserve(k);}
  };
  explicit KDTree(const PointCloud<Scalar>& cloud):points_(cloud.points.template cast<double>()) {
    if(!points_.allFinite()) throw std::invalid_argument("KDTree coordinates must be finite");
    order_.resize(static_cast<std::size_t>(points_.cols()));
    std::iota(order_.begin(),order_.end(),std::size_t{0}); nodes_.reserve(order_.size());
    root_=build(0,order_.size(),0);
  }
  std::size_t size() const noexcept {return order_.size();}
  bool empty() const noexcept {return order_.empty();}
  template<typename Derived> const std::vector<Neighbor>& knn_into(
      const Eigen::MatrixBase<Derived>& q,std::size_t k,QueryWorkspace& workspace) const {
    const auto v=query(q);
    auto& heap=workspace.candidates_;auto& out=workspace.results_;
    heap.clear();out.clear();k=std::min(k,size());
    if(k==0) return out;
    workspace.reserve(k);search_knn(root_,v,k,heap);
    out.resize(heap.size());
    // Extract using scaled distances before converting to public double values.
    auto pos=out.size();
    while(!heap.empty()){
      std::pop_heap(heap.begin(),heap.end(),Worse{});const auto h=heap.back();heap.pop_back();
      out[--pos]={h.index,static_cast<double>(h.squared_distance)};
    }
    return out;
  }
  template<typename Derived> std::vector<Neighbor> knn(const Eigen::MatrixBase<Derived>& q,std::size_t k) const {
    QueryWorkspace workspace;knn_into(q,k,workspace);return std::move(workspace.results_);
  }
  template<typename Derived> std::optional<Neighbor> nearest(const Eigen::MatrixBase<Derived>&q) const {
    const auto v=query(q);if(empty())return std::nullopt;
    const auto point=nodes_[root_].point;
    Candidate best{point,detail::wide_squared_distance(points_.col(point),v)};
    search_nearest(root_,v,best);
    return Neighbor{best.index,static_cast<double>(best.squared_distance)};
  }
  // Radius is an ordinary (unsquared) distance. Boundary points are included.
  template<typename Derived> std::vector<Neighbor> radius(const Eigen::MatrixBase<Derived>&q,double r) const {
    const auto v=query(q);
    if(!std::isfinite(r)||r<0) throw std::invalid_argument("radius must be finite and nonnegative");
    std::vector<Candidate> candidates;
    search_radius(root_,v,detail::scaled_square(r),candidates);
    std::sort(candidates.begin(),candidates.end(),[](const auto&a,const auto&b){return detail::neighbor_less(a,b);});
    std::vector<Neighbor> out;out.reserve(candidates.size());
    for(const auto&h:candidates)out.push_back({h.index,static_cast<double>(h.squared_distance)});
    return out;
  }
  template<typename Derived> std::vector<std::vector<Neighbor>> batch_knn(const Eigen::MatrixBase<Derived>&q,std::size_t k)const {
    if(q.rows()!=3)throw std::invalid_argument("batch query must be 3 by N");
    std::vector<std::vector<Neighbor>> out;out.reserve(q.cols());
    for(Eigen::Index i=0;i<q.cols();++i)out.push_back(knn(q.col(i),k));
    return out;
  }
  template<typename Derived> std::vector<std::vector<Neighbor>> batch_radius(const Eigen::MatrixBase<Derived>&q,double r)const {
    if(q.rows()!=3)throw std::invalid_argument("batch query must be 3 by N");
    if(!std::isfinite(r)||r<0)throw std::invalid_argument("radius must be finite and nonnegative");
    std::vector<std::vector<Neighbor>> out;out.reserve(q.cols());
    for(Eigen::Index i=0;i<q.cols();++i)out.push_back(radius(q.col(i),r));
    return out;
  }
};
template<typename S> KDTree(const PointCloud<S>&)->KDTree<S>;
} // namespace baseline

namespace bench {
using Cloud=apexcloud::PointCloud<double>;
using Queries=std::vector<Eigen::Vector3d>;
using Clock=std::chrono::steady_clock;
static volatile std::uint64_t sink=0;
static void require(bool yes,const char* reason){if(!yes)throw std::runtime_error(reason);}
struct Options {std::size_t points=100000,queries=1000,repeats=7,build_repeats=3;std::string input,scenario="all";};
static Options parse(int argc,char** argv){
 Options o;
 for(int i=1;i<argc;++i){const std::string a=argv[i];require(i+1<argc,"missing option value");const std::string v=argv[++i];
  if(a=="--input")o.input=v;else if(a=="--scenario")o.scenario=v;
  else {require(!v.empty()&&v.find_first_not_of("0123456789")==std::string::npos,"expected positive integer");const auto n=std::stoull(v);
   if(a=="--points")o.points=n;else if(a=="--queries")o.queries=n;else if(a=="--repeats")o.repeats=n;else if(a=="--build-repeats")o.build_repeats=n;else throw std::runtime_error("unknown option: "+a);}}
 require(o.points>0&&o.queries>0&&o.repeats>0&&o.build_repeats>0,"counts must be positive");
 require(o.scenario=="all"||o.scenario=="volume"||o.scenario=="thin"||o.scenario=="duplicates","invalid scenario");return o;
}
static Cloud generate(std::size_t n,const std::string& shape){
 Cloud c(n);std::mt19937_64 rng(20261128);std::uniform_real_distribution<double> uniform(-100.,100.);
 for(std::size_t i=0;i<n;++i){
  if(shape=="duplicates"){const auto group=i%1024;c.points.col(i)<<double(group%32)*2.,double(group/32)*2.,0.;}
  else {c.points.col(i)<<uniform(rng),uniform(rng),uniform(rng);if(shape=="thin"){c.points(1,i)*=1e-4;c.points(2,i)*=1e-6;}}
 }return c;
}
static Queries probes(const Cloud& c,std::size_t n){
 Queries q;q.reserve(n);std::mt19937_64 rng(7701);std::uniform_int_distribution<std::size_t> choose(0,c.size()-1);
 for(std::size_t i=0;i<n;++i){Eigen::Vector3d p=c.points.col(choose(rng));
  // Exact source points exercise deterministic duplicate ties; displaced probes
  // exercise pruning away from the stored coordinates.
  if(i%4!=0)p+=Eigen::Vector3d(.013,.027,.039);
  q.push_back(p);}
 return q;
}
template<class A,class B> static void same(const A&a,const B&b){
 require(a.size()==b.size(),"neighbor count differs");
 for(std::size_t i=0;i<a.size();++i)require(a[i].index==b[i].index&&a[i].squared_distance==b[i].squared_distance,"neighbor index/distance differs");
}
static std::vector<apexcloud::Neighbor> exhaustive(const Cloud&c,const Eigen::Vector3d&q){
 std::vector<apexcloud::Neighbor> all;all.reserve(c.size());
 for(std::size_t i=0;i<c.size();++i){double distance=0.;for(int d=0;d<3;++d){const double delta=c.points(d,i)-q[d];distance+=delta*delta;}all.push_back({i,distance});}
 std::sort(all.begin(),all.end(),[](const auto&a,const auto&b){return a.squared_distance<b.squared_distance||(a.squared_distance==b.squared_distance&&a.index<b.index);});return all;
}
static void validate(const Cloud&c,const Queries&q,const baseline::KDTree<double>&old,const apexcloud::KDTree<double>&tree){
 baseline::KDTree<double>::QueryWorkspace ow;apexcloud::KDTree<double>::QueryWorkspace nw;ow.reserve(17);nw.reserve(17);
 for(std::size_t i=0;i<q.size();++i){
  const auto a=old.nearest(q[i]);const auto b=tree.nearest(q[i]);require(a.has_value()&&b.has_value(),"missing nearest");
  require(a->index==b->index&&a->squared_distance==b->squared_distance,"nearest differs");
  const auto& ok=old.knn_into(q[i],17,ow);const auto& nk=tree.knn_into(q[i],17,nw);same(ok,nk);
  const auto orad=old.radius(q[i],.5);const auto nrad=tree.radius(q[i],.5);same(orad,nrad);
  if(i<std::min<std::size_t>(q.size(),32)){
   auto oracle=exhaustive(c,q[i]);require(a->index==oracle.front().index&&a->squared_distance==oracle.front().squared_distance,"nearest oracle mismatch");
   std::vector<apexcloud::Neighbor> oracle_knn(oracle.begin(),oracle.begin()+std::min<std::size_t>(17,oracle.size()));same(nk,oracle_knn);
   oracle.erase(std::upper_bound(oracle.begin(),oracle.end(),.25,[](double d,const auto&h){return d<h.squared_distance;}),oracle.end());same(nrad,oracle);
  }
 }
}
static std::uint64_t mix(std::uint64_t h,std::uint64_t value){return (h^value)*1099511628211ULL;}
template<class H> static std::uint64_t consume(std::uint64_t h,const H&hit){return mix(mix(h,hit.index),std::bit_cast<std::uint64_t>(hit.squared_distance));}
template<class Tree> static std::uint64_t nearest(const Tree&t,const Queries&q){std::uint64_t h=1;for(const auto&p:q)h=consume(h,*t.nearest(p));return h;}
template<class Tree> static std::uint64_t knn(const Tree&t,const Queries&q,typename Tree::QueryWorkspace&w){std::uint64_t h=1;for(const auto&p:q)for(const auto&hit:t.knn_into(p,17,w))h=consume(h,hit);return h;}
template<class Tree> static std::uint64_t radius(const Tree&t,const Queries&q){std::uint64_t h=1;for(const auto&p:q)for(const auto&hit:t.radius(p,.5))h=consume(h,hit);return h;}
template<class F>static double timed(F&&fn,std::uint64_t& checksum){const auto start=Clock::now();checksum=fn();const auto stop=Clock::now();sink=checksum;return std::chrono::duration<double,std::milli>(stop-start).count();}
static void row(const std::string&name,const Cloud&c,const Queries&q,std::size_t leaf,const char*op,const char*impl,std::size_t rep,double ms,std::uint64_t checksum){
 std::cout<<name<<','<<c.size()<<','<<q.size()<<','<<leaf<<','<<op<<','<<impl<<','<<rep<<','<<ms<<','<<checksum<<",true\n";
}
template<class A,class B>static void paired(const std::string&name,const Cloud&c,const Queries&q,std::size_t leaf,const char*op,std::size_t repeats,A&&a,B&&b){
 const auto expected=a();require(b()==expected,"warmup checksum differs");sink=expected;
 for(std::size_t r=0;r<repeats;++r){
  auto run=[&](const char*impl,auto&&fn){std::uint64_t checksum=0;const auto ms=timed(fn,checksum);require(checksum==expected,"timed checksum differs");row(name,c,q,leaf,op,impl,r,ms,checksum);};
  if(r%2==0){run("baseline",a);run("bucket",b);}else{run("bucket",b);run("baseline",a);}
 }
}
static void run(const std::string&name,const Cloud&c,const Options&o){
 const auto q=probes(c,o.queries);
 for(const std::size_t leaf:{8,16,32}){
  baseline::KDTree<double> old(c);apexcloud::KDTree<double> tree(c,leaf);validate(c,q,old,tree);
  // Constructor-only timing includes allocation and snapshot ownership, but not
  // destruction. Keep each result alive until after the timer stops.
  std::unique_ptr<baseline::KDTree<double>> ob;std::unique_ptr<apexcloud::KDTree<double>> nb;
  ob=std::make_unique<baseline::KDTree<double>>(c);nb=std::make_unique<apexcloud::KDTree<double>>(c,leaf);
  for(std::size_t r=0;r<o.build_repeats;++r){
   auto old_build=[&]{ob.reset();std::uint64_t checksum=0;const auto ms=timed([&]{ob=std::make_unique<baseline::KDTree<double>>(c);return std::uint64_t(ob->size());},checksum);row(name,c,q,leaf,"build","baseline",r,ms,checksum);};
   auto new_build=[&]{nb.reset();std::uint64_t checksum=0;const auto ms=timed([&]{nb=std::make_unique<apexcloud::KDTree<double>>(c,leaf);return std::uint64_t(nb->size());},checksum);row(name,c,q,leaf,"build","bucket",r,ms,checksum);};
   if(r%2==0){old_build();new_build();}else{new_build();old_build();}
  }
  baseline::KDTree<double>::QueryWorkspace ow;apexcloud::KDTree<double>::QueryWorkspace nw;ow.reserve(17);nw.reserve(17);
  paired(name,c,q,leaf,"nearest",o.repeats,[&]{return nearest(old,q);},[&]{return nearest(tree,q);});
  paired(name,c,q,leaf,"knn17",o.repeats,[&]{return knn(old,q,ow);},[&]{return knn(tree,q,nw);});
  paired(name,c,q,leaf,"radius_0.5",o.repeats,[&]{return radius(old,q);},[&]{return radius(tree,q);});
 }
}
} // namespace bench
int main(int argc,char**argv){try{
 const auto o=bench::parse(argc,argv);std::cout<<std::setprecision(12)<<"dataset,points,queries,leaf_size,operation,implementation,repeat,milliseconds,checksum,equivalence_verified\n";
 if(!o.input.empty()){auto c=apexcloud::read_ply<double>(o.input);bench::require(!c.empty(),"input must be nonempty");bench::run("input_ply",c,o);}
 else if(o.scenario=="all"){for(const auto* shape:{"volume","thin","duplicates"})bench::run(shape,bench::generate(o.points,shape),o);}
 else bench::run(o.scenario,bench::generate(o.points,o.scenario),o);
 return 0;
}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
