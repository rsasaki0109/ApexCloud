// SPDX-License-Identifier: MIT
// Standalone frozen pre-change baseline plus current API in one executable.
// Build without NDEBUG so Eigen's runtime malloc guard remains active.
#define EIGEN_RUNTIME_NO_MALLOC
#ifdef NDEBUG
#undef NDEBUG
#endif
#include <apexcloud/spatial/kdtree.hpp>
#include <apexcloud/io/io.hpp>
#include <chrono>
#include <cstdlib>
#ifdef _MSC_VER
#include <malloc.h>
#endif
#include <iomanip>
#include <iostream>
#include <new>
#include <queue>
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
  using Heap=std::priority_queue<Candidate,std::vector<Candidate>,Worse>;
  void search_knn(std::ptrdiff_t id,const Eigen::Vector3d& q,std::size_t k,Heap& heap) const {
    if(id<0) return;
    const auto& n=nodes_[id];
    Candidate candidate{n.point,detail::wide_squared_distance(points_.col(n.point),q)};
    if(heap.size()<k) heap.push(candidate);
    else if(detail::neighbor_less(candidate,heap.top())) {heap.pop();heap.push(candidate);}
    const bool left_first=q[n.axis]<=points_(n.axis,n.point);
    const auto plane_distance=detail::scaled_difference_square(q[n.axis],points_(n.axis,n.point));
    search_knn(left_first?n.left:n.right,q,k,heap);
    if(heap.size()<k || plane_distance<=heap.top().squared_distance)
      search_knn(left_first?n.right:n.left,q,k,heap);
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
  explicit KDTree(const PointCloud<Scalar>& cloud):points_(cloud.points.template cast<double>()) {
    if(!points_.allFinite()) throw std::invalid_argument("KDTree coordinates must be finite");
    order_.resize(static_cast<std::size_t>(points_.cols()));
    std::iota(order_.begin(),order_.end(),std::size_t{0}); nodes_.reserve(order_.size());
    root_=build(0,order_.size(),0);
  }
  std::size_t size() const noexcept {return order_.size();}
  bool empty() const noexcept {return order_.empty();}
  template<typename Derived> std::vector<Neighbor> knn(const Eigen::MatrixBase<Derived>& q,std::size_t k) const {
    const auto v=query(q); if(k==0 || empty()) return {};
    k=std::min(k,size()); Heap heap; search_knn(root_,v,k,heap);
    std::vector<Neighbor> out(heap.size());
    // The heap pops farthest first; reverse extraction preserves true-distance
    // ordering even when the public double squared distance saturates to infinity.
    auto pos=out.size();
    while(!heap.empty()){const auto h=heap.top();out[--pos]={h.index,static_cast<double>(h.squared_distance)};heap.pop();}
    return out;
  }
  template<typename Derived> std::optional<Neighbor> nearest(const Eigen::MatrixBase<Derived>&q) const {
    auto out=knn(q,1); if(out.empty()) return std::nullopt;return out.front();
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
} // namespace apexcloud
namespace {
thread_local bool counting=false;
thread_local std::size_t allocations=0;
void* allocate(std::size_t n) {
  if(counting)++allocations;
  if(void* p=std::malloc(n?n:1))return p;
  throw std::bad_alloc();
}
}
void* operator new(std::size_t n){return allocate(n);}
void* operator new[](std::size_t n){return allocate(n);}
void operator delete(void*p)noexcept{std::free(p);}
void operator delete[](void*p)noexcept{std::free(p);}
void operator delete(void*p,std::size_t)noexcept{std::free(p);}
void operator delete[](void*p,std::size_t)noexcept{std::free(p);}
void* operator new(std::size_t n,std::align_val_t alignment){
  if(counting)++allocations;
  const auto a=static_cast<std::size_t>(alignment);
  if(n>std::numeric_limits<std::size_t>::max()-a)throw std::bad_alloc();
#ifdef _MSC_VER
  if(void*p=_aligned_malloc(n?n:1,a))return p;
#else
  if(void*p=std::aligned_alloc(a,((n?n:1)+a-1)/a*a))return p;
#endif
  throw std::bad_alloc();
}
void* operator new[](std::size_t n,std::align_val_t a){return ::operator new(n,a);}
namespace {
void deallocate_aligned(void*p)noexcept{
#ifdef _MSC_VER
  _aligned_free(p);
#else
  std::free(p);
#endif
}
}
void operator delete(void*p,std::align_val_t)noexcept{deallocate_aligned(p);}
void operator delete[](void*p,std::align_val_t)noexcept{deallocate_aligned(p);}
void operator delete(void*p,std::size_t,std::align_val_t)noexcept{deallocate_aligned(p);}
void operator delete[](void*p,std::size_t,std::align_val_t)noexcept{deallocate_aligned(p);}

namespace {
struct Measurement {double ms;std::size_t allocations;double checksum;};
template<class F> Measurement measure(F&& fn,bool no_eigen_malloc) {
  allocations=0;counting=true;
  if(no_eigen_malloc)Eigen::internal::set_is_malloc_allowed(false);
  const auto start=std::chrono::steady_clock::now();
  const double checksum=fn();
  const auto end=std::chrono::steady_clock::now();
  Eigen::internal::set_is_malloc_allowed(true);counting=false;
  return {std::chrono::duration<double,std::milli>(end-start).count(),allocations,checksum};
}
void require(bool ok){if(!ok)throw std::runtime_error("query comparison failed");}
template<class Hit> double consume(const Hit& h){return static_cast<double>(h.index)*.125+h.squared_distance;}
}
int main(int argc,char**argv)try {
  std::vector<std::string> positional;std::string input;
  for(int i=1;i<argc;++i){if(std::string(argv[i])=="--input"){require(i+1<argc);input=argv[++i];}else positional.emplace_back(argv[i]);}
  const std::size_t n=positional.size()>0?std::stoull(positional[0]):100000;
  const std::size_t queries=positional.size()>1?std::stoull(positional[1]):1000;
  const std::size_t repeats=positional.size()>2?std::stoull(positional[2]):3;
  const std::size_t k=positional.size()>3?std::stoull(positional[3]):17;
  require(n>0&&queries>0&&repeats>0&&k>0);
  #if defined(__VERSION__)
  const char* compiler=__VERSION__;
  #else
  const char* compiler="unknown (record build compiler separately)";
  #endif
  std::cout<<"compiler="<<compiler<<" Eigen="<<EIGEN_WORLD_VERSION<<'.'<<EIGEN_MAJOR_VERSION<<'.'<<EIGEN_MINOR_VERSION
           <<" n="<<n<<" queries="<<queries<<" repeats="<<repeats<<" k="<<k<<" warmups=1 seed=42 threads=1\n";
  std::cout<<"shape,method,repeat,ms,cpp_allocations,checksum\n";
  const std::vector<std::string> shapes=input.empty()?std::vector<std::string>{"volume","thin","duplicates"}:std::vector<std::string>{"input-ply"};
  for(const std::string& shape:shapes) {
    std::mt19937 rng(42);std::uniform_real_distribution<double> dist(-100,100);
    apexcloud::PointCloud<double> cloud=input.empty()?apexcloud::PointCloud<double>(n):apexcloud::read_ply<double>(input);
    require(!cloud.empty());const auto count=cloud.size();
    Eigen::Matrix<double,3,Eigen::Dynamic> qs(3,queries);
    for(std::size_t i=0;input.empty()&&i<count;++i){cloud.points.col(i)=Eigen::Vector3d(dist(rng),dist(rng),dist(rng));
      if(shape=="thin")cloud.points(2,i)*=1e-9;
      if(shape=="duplicates")for(int d=0;d<3;++d)cloud.points(d,i)=std::round(cloud.points(d,i)/20)*20;
    }
    for(std::size_t i=0;i<queries;++i){qs.col(i)=Eigen::Vector3d(dist(rng),dist(rng),dist(rng));if(shape=="thin")qs(2,i)*=1e-9;}
    if(!input.empty()) {
      std::cout<<"input="<<input<<" points="<<count<<" query=sampled_point_plus_uniform_0.1_per_axis\n";
      std::uniform_int_distribution<std::size_t> index(0,count-1);
      for(std::size_t j=0;j<queries;++j){qs.col(j)=cloud.points.col(index(rng));for(int d=0;d<3;++d)qs(d,j)+=dist(rng)*.001;}
    }
    apexcloud::KDTree tree(cloud);baseline::KDTree old(cloud);
    apexcloud::KDTree<double>::QueryWorkspace scratch;scratch.reserve(std::min(k,count));
    // Independent brute force uses long-double arithmetic, not KD distance helpers.
    // Validate every output for up to 32 queries outside all measured regions.
    for(std::size_t j=0;j<std::min<std::size_t>(queries,32);++j){
      std::vector<std::pair<long double,std::size_t>> oracle;oracle.reserve(count);
      for(std::size_t i=0;i<count;++i){long double d2=0;for(int d=0;d<3;++d){const long double delta=static_cast<long double>(cloud.points(d,i))-qs(d,j);d2+=delta*delta;}oracle.emplace_back(d2,i);}
      std::sort(oracle.begin(),oracle.end());
      const auto& hits=tree.knn_into(qs.col(j),k,scratch);const auto prior=old.knn(qs.col(j),k);
      const auto nearest=tree.nearest(qs.col(j));const auto old_nearest=old.nearest(qs.col(j));
      require(nearest&&old_nearest&&nearest->index==oracle[0].second&&old_nearest->index==nearest->index);
      require(hits.size()==std::min(k,count)&&prior.size()==hits.size());
      for(std::size_t i=0;i<hits.size();++i){require(hits[i].index==oracle[i].second&&prior[i].index==hits[i].index);
        require(std::abs(static_cast<long double>(hits[i].squared_distance)-oracle[i].first)<=1e-11L*(1+oracle[i].first));}
    }
    auto baseline_nearest=[&]{double sum=0;for(std::size_t j=0;j<queries;++j)sum+=consume(*old.nearest(qs.col(j)));return sum;};
    auto nearest=[&]{double sum=0;for(std::size_t j=0;j<queries;++j)sum+=consume(*tree.nearest(qs.col(j)));return sum;};
    auto baseline_knn=[&]{double sum=0;for(std::size_t j=0;j<queries;++j)for(const auto&h:old.knn(qs.col(j),k))sum+=consume(h);return sum;};
    auto reusable_knn=[&]{double sum=0;for(std::size_t j=0;j<queries;++j)for(const auto&h:tree.knn_into(qs.col(j),k,scratch))sum+=consume(h);return sum;};
    const double expected_nearest=baseline_nearest(),expected_knn=baseline_knn();
    require(nearest()==expected_nearest&&reusable_knn()==expected_knn);
    auto report=[&](const char*method,std::size_t r,const Measurement&m,double expected,bool zero){
      require(m.checksum==expected);if(zero)require(m.allocations==0);
      std::cout<<shape<<','<<method<<','<<r<<','<<std::setprecision(10)<<m.ms<<','<<m.allocations<<','<<m.checksum<<'\n';};
    for(std::size_t r=0;r<repeats;++r){
      // Alternate method order between repeats to reduce persistent order bias.
      if(r%2==0){report("baseline_nearest",r,measure(baseline_nearest,false),expected_nearest,false);report("nearest",r,measure(nearest,true),expected_nearest,true);report("baseline_knn",r,measure(baseline_knn,false),expected_knn,false);report("knn_into",r,measure(reusable_knn,true),expected_knn,true);}
      else{report("knn_into",r,measure(reusable_knn,true),expected_knn,true);report("baseline_knn",r,measure(baseline_knn,false),expected_knn,false);report("nearest",r,measure(nearest,true),expected_nearest,true);report("baseline_nearest",r,measure(baseline_nearest,false),expected_nearest,false);}
    }
  }
}catch(const std::exception&e){Eigen::internal::set_is_malloc_allowed(true);counting=false;std::cerr<<e.what()<<'\n';return 1;}
