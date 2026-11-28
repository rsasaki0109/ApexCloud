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
} // namespace apexcloud
