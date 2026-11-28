// SPDX-License-Identifier: MIT
#pragma once

#include <apexcloud/core/cloud.hpp>
#include <algorithm>
#include <cmath>
#include <numeric>
#include <optional>
#include <stdexcept>
#include <utility>
#include <vector>

namespace apexcloud {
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
  // Most queries need only an ordinary squared norm. Compute scale and exact
  // coordinate equality only on the overflow/underflow path.
  double sum=0;
  for(int d=0;d<3;++d){const double av=a.derived().coeff(d),bv=b.derived().coeff(d),delta=av-bv;sum+=delta*delta;}
  if(std::isfinite(sum)&&sum>0)return {sum,0};
  double scale=0;bool equal=true;
  for(int d=0;d<3;++d){const double av=a.derived().coeff(d),bv=b.derived().coeff(d);
    equal=equal&&(av==bv);scale=std::max({scale,std::abs(av),std::abs(bv)});}
  if(equal)return {sum,0};
  int exponent=0;const double mantissa=std::frexp(scale,&exponent);sum=0;
  for(int d=0;d<3;++d){const double delta=(a.derived().coeff(d)/scale-b.derived().coeff(d)/scale)*mantissa;sum+=delta*delta;}
  return {sum,2*exponent};
}
}

// Owns its coordinates: subsequent source mutation and destruction are safe.
// Exact Euclidean queries; ties are ordered by original point index.
template <typename Scalar = float> class KDTree {
  // Internal nodes split two ranges; leaves scan contiguous reordered coordinates.
  // Left children immediately follow their parent in preorder.
  struct Node { std::size_t first=0,last=0; std::ptrdiff_t right=-1; double split=0; int axis=-1; };
  Eigen::Matrix<double, 3, Eigen::Dynamic> points_;
  std::vector<std::size_t> order_;
  std::vector<Node> nodes_;
  std::ptrdiff_t root_=-1;
  std::size_t leaf_size_;
  std::size_t node_count(std::size_t n) const {
    if(!n)return 0;
    if(n<=leaf_size_)return 1;
    return 1+node_count(n/2)+node_count(n-n/2);
  }
  std::ptrdiff_t build(std::size_t first, std::size_t last) {
    if(first==last)return -1;
    const auto id=static_cast<std::ptrdiff_t>(nodes_.size());
    nodes_.push_back({first,last});
    if(last-first<=leaf_size_)return id;
    Eigen::Vector3d lower=points_.col(order_[first]),upper=lower;
    for(auto pos=first+1;pos<last;++pos){
      lower=lower.cwiseMin(points_.col(order_[pos]));
      upper=upper.cwiseMax(points_.col(order_[pos]));
    }
    int axis=0;auto widest=detail::scaled_difference_square(upper[0],lower[0]);
    for(int d=1;d<3;++d){
      const auto width=detail::scaled_difference_square(upper[d],lower[d]);
      if(widest<width){axis=d;widest=width;}
    }
    const auto mid=first+(last-first)/2;
    std::nth_element(order_.begin()+first,order_.begin()+mid,order_.begin()+last,
      [&](auto a,auto b){return points_(axis,a)<points_(axis,b)||
        (points_(axis,a)==points_(axis,b)&&a<b);});
    nodes_[id].axis=axis;nodes_[id].split=points_(axis,order_[mid]);
    build(first,mid);
    const auto right=build(mid,last);nodes_[id].right=right;
    return id;
  }
  template <typename Derived> static Eigen::Vector3d query(const Eigen::MatrixBase<Derived>& q) {
    if(q.size()!=3) throw std::invalid_argument("query must have three coordinates");
    Eigen::Vector3d out; for(int i=0;i<3;++i) out[i]=static_cast<double>(q.derived().coeff(i));
    if(!out.allFinite()) throw std::invalid_argument("query must be finite");
    return out;
  }
  struct Candidate { std::size_t index; detail::ScaledSquaredDistance squared_distance; };
  struct Worse { bool operator()(const Candidate&a,const Candidate&b) const {return detail::neighbor_less(a,b);} };
  // The replacement is better than the previous root. One downward sift
  // restores the max heap without pop_heap followed by a second upward sift.
  static void replace_worst(std::vector<Candidate>& heap,const Candidate& candidate) {
    std::size_t parent=0;
    while(parent<heap.size()/2){
      auto child=2*parent+1;
      if(child+1<heap.size()&&detail::neighbor_less(heap[child],heap[child+1]))++child;
      if(!detail::neighbor_less(candidate,heap[child]))break;
      heap[parent]=heap[child];parent=child;
    }
    heap[parent]=candidate;
  }
  void search_knn(std::ptrdiff_t id,const Eigen::Vector3d& q,std::size_t k,std::vector<Candidate>& heap) const {
    if(id<0)return;
    const auto& n=nodes_[id];
    if(n.axis<0){
      for(auto pos=n.first;pos<n.last;++pos){
        Candidate candidate{order_[pos],detail::wide_squared_distance(points_.col(pos),q)};
        if(heap.size()<k){heap.push_back(candidate);std::push_heap(heap.begin(),heap.end(),Worse{});}
        else if(detail::neighbor_less(candidate,heap.front())){
          replace_worst(heap,candidate);
        }
      }
      return;
    }
    const bool left_first=q[n.axis]<=n.split;
    search_knn(left_first?id+1:n.right,q,k,heap);
    if(heap.size()<k||detail::scaled_difference_square(q[n.axis],n.split)<=heap.front().squared_distance)
      search_knn(left_first?n.right:id+1,q,k,heap);
  }
  void search_nearest(std::ptrdiff_t id,const Eigen::Vector3d& q,Candidate& best) const {
    if(id<0)return;
    const auto& n=nodes_[id];
    if(n.axis<0){
      for(auto pos=n.first;pos<n.last;++pos){
        const Candidate candidate{order_[pos],detail::wide_squared_distance(points_.col(pos),q)};
        if(detail::neighbor_less(candidate,best))best=candidate;
      }
      return;
    }
    const bool left_first=q[n.axis]<=n.split;
    search_nearest(left_first?id+1:n.right,q,best);
    // Equality visits both branches to preserve original-index tie ordering.
    if(detail::scaled_difference_square(q[n.axis],n.split)<=best.squared_distance)
      search_nearest(left_first?n.right:id+1,q,best);
  }
  void search_radius(std::ptrdiff_t id,const Eigen::Vector3d&q,detail::ScaledSquaredDistance r2,std::vector<Candidate>& out) const {
    if(id<0)return;
    const auto& n=nodes_[id];
    if(n.axis<0){
      for(auto pos=n.first;pos<n.last;++pos){
        const auto d2=detail::wide_squared_distance(points_.col(pos),q);
        if(d2<=r2)out.push_back({order_[pos],d2});
      }
      return;
    }
    const bool left_first=q[n.axis]<=n.split;
    search_radius(left_first?id+1:n.right,q,r2,out);
    if(detail::scaled_difference_square(q[n.axis],n.split)<=r2)
      search_radius(left_first?n.right:id+1,q,r2,out);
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
  // A positive leaf size trades traversal against contiguous brute-force work.
  explicit KDTree(const PointCloud<Scalar>& cloud,std::size_t leaf_size=16)
      :points_(cloud.points.template cast<double>()),leaf_size_(leaf_size) {
    if(!leaf_size_)throw std::invalid_argument("KDTree leaf size must be positive");
    if(!points_.allFinite())throw std::invalid_argument("KDTree coordinates must be finite");
    order_.resize(static_cast<std::size_t>(points_.cols()));
    std::iota(order_.begin(),order_.end(),std::size_t{0});nodes_.reserve(node_count(order_.size()));
    root_=build(0,order_.size());
    // Keep original indices separately, but make each leaf's XYZ contiguous.
    Eigen::Matrix<double,3,Eigen::Dynamic> reordered(3,points_.cols());
    for(std::size_t pos=0;pos<order_.size();++pos)reordered.col(pos)=points_.col(order_[pos]);
    points_.swap(reordered);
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
    Candidate best{order_[0],detail::wide_squared_distance(points_.col(0),v)};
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
template<typename S> KDTree(const PointCloud<S>&,std::size_t)->KDTree<S>;
} // namespace apexcloud
