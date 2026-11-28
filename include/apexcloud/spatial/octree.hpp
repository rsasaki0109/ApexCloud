// SPDX-License-Identifier: MIT
#pragma once
#include <queue>
#include <apexcloud/spatial/kdtree.hpp>
#include <array>

namespace apexcloud {
/// Immutable, owning octant subdivision tree. Leaf buckets stop at capacity,
/// maximum depth, or coincident coordinates. Queries use bounding-box pruning.
/// Public squared distances may saturate; internal comparisons use binary scaling.
template<typename Scalar=float>class Octree {
 using Distance=detail::ScaledSquaredDistance;
 struct Candidate{std::size_t index;Distance squared_distance;};
 struct Worse{bool operator()(const Candidate&a,const Candidate&b)const{return detail::neighbor_less(a,b);}};
 using Heap=std::priority_queue<Candidate,std::vector<Candidate>,Worse>;
 struct Node{
  Eigen::Vector3d lower,upper;
  std::array<std::ptrdiff_t,8> children{-1,-1,-1,-1,-1,-1,-1,-1};
  std::vector<std::size_t> points;
  bool leaf=true;
 };
 Eigen::Matrix<double,3,Eigen::Dynamic> points_;
 std::vector<Node> nodes_;
 std::size_t capacity_,max_depth_;
 std::ptrdiff_t root_=-1;
 std::ptrdiff_t build(std::vector<std::size_t> ids,std::size_t depth){
  Node node;node.lower=points_.col(ids.front());node.upper=node.lower;
  for(auto i:ids){node.lower=node.lower.cwiseMin(points_.col(i));node.upper=node.upper.cwiseMax(points_.col(i));}
  const auto index=static_cast<std::ptrdiff_t>(nodes_.size());nodes_.push_back(std::move(node));
  if(ids.size()<=capacity_||depth>=max_depth_||(nodes_[index].lower.array()==nodes_[index].upper.array()).all()){
   nodes_[index].points=std::move(ids);return index;
  }
  Eigen::Vector3d middle;for(int d=0;d<3;++d)middle[d]=std::midpoint(nodes_[index].lower[d],nodes_[index].upper[d]);
  std::array<std::vector<std::size_t>,8> buckets;
  for(auto i:ids){std::size_t octant=0;for(int d=0;d<3;++d)if(points_(d,i)>middle[d])octant|=std::size_t{1}<<d;buckets[octant].push_back(i);}
  nodes_[index].leaf=false;
  for(std::size_t octant=0;octant<8;++octant)if(!buckets[octant].empty()){
   const auto child=build(std::move(buckets[octant]),depth+1);nodes_[index].children[octant]=child;
  }
  return index;
 }
 template<typename Derived>static Eigen::Vector3d query(const Eigen::MatrixBase<Derived>&p){
  if(p.size()!=3)throw std::invalid_argument("octree query requires three coordinates");
  Eigen::Vector3d q;for(int d=0;d<3;++d)q[d]=p.derived().coeff(d);
  if(!q.allFinite())throw std::invalid_argument("octree query must be finite");
  return q;
 }
 Distance box_distance(std::ptrdiff_t node,const Eigen::Vector3d&q)const{
  const auto&n=nodes_[node];Eigen::Vector3d closest;
  for(int d=0;d<3;++d)closest[d]=std::clamp(q[d],n.lower[d],n.upper[d]);
  return detail::wide_squared_distance(q,closest);
 }
 void search_knn(std::ptrdiff_t id,const Eigen::Vector3d&q,std::size_t k,Heap&heap)const{
  if(id<0)return;
  if(heap.size()==k&&heap.top().squared_distance<box_distance(id,q))return;
  const auto&n=nodes_[id];
  if(n.leaf){for(auto i:n.points){Candidate candidate{i,detail::wide_squared_distance(points_.col(i),q)};
    if(heap.size()<k)heap.push(candidate);else if(detail::neighbor_less(candidate,heap.top())){heap.pop();heap.push(candidate);}}
   return;
  }
  std::array<std::pair<Distance,std::ptrdiff_t>,8> children;std::size_t count=0;
  for(auto child:n.children)if(child>=0)children[count++]={box_distance(child,q),child};
  // Eight entries at most: insertion sort avoids allocation and library sort's
  // larger fixed insertion-sort threshold on this small stack array.
  auto less=[](const auto&a,const auto&b){return a.first<b.first||(a.first==b.first&&a.second<b.second);};
  for(std::size_t i=1;i<count;++i){auto value=children[i];auto j=i;while(j>0&&less(value,children[j-1])){children[j]=children[j-1];--j;}children[j]=value;}
  for(std::size_t i=0;i<count;++i)search_knn(children[i].second,q,k,heap);
 }
 void search_radius(std::ptrdiff_t id,const Eigen::Vector3d&q,Distance r2,std::vector<Candidate>&out)const{
  if(id<0||r2<box_distance(id,q))return;
  const auto&n=nodes_[id];
  if(n.leaf){for(auto i:n.points){const auto distance=detail::wide_squared_distance(points_.col(i),q);if(distance<=r2)out.push_back({i,distance});}return;}
  for(auto child:n.children)if(child>=0)search_radius(child,q,r2,out);
 }
public:
 explicit Octree(const PointCloud<Scalar>&c,std::size_t leaf_capacity=16,std::size_t max_depth=32)
  :points_(c.points.template cast<double>()),capacity_(leaf_capacity),max_depth_(max_depth){
  if(capacity_==0||max_depth_==0||max_depth_>256)throw std::invalid_argument("octree requires positive capacity and depth in [1,256]");
  if(!points_.allFinite())throw std::invalid_argument("octree coordinates must be finite");
  if(points_.cols()){std::vector<std::size_t> ids(static_cast<std::size_t>(points_.cols()));std::iota(ids.begin(),ids.end(),std::size_t{0});root_=build(std::move(ids),0);}
 }
 std::size_t size()const noexcept{return static_cast<std::size_t>(points_.cols());}
 bool empty()const noexcept{return points_.cols()==0;}
 std::size_t node_count()const noexcept{return nodes_.size();}
 template<typename Derived>std::vector<Neighbor> knn(const Eigen::MatrixBase<Derived>&p,std::size_t k)const{
  const auto q=query(p);k=std::min(k,size());if(k==0)return {};
  Heap heap;search_knn(root_,q,k,heap);std::vector<Neighbor> out(heap.size());auto pos=out.size();
  while(!heap.empty()){const auto h=heap.top();out[--pos]={h.index,static_cast<double>(h.squared_distance)};heap.pop();}return out;
 }
 template<typename Derived>std::optional<Neighbor> nearest(const Eigen::MatrixBase<Derived>&p)const{auto hits=knn(p,1);if(hits.empty())return std::nullopt;return hits.front();}
 template<typename Derived>std::vector<Neighbor> radius(const Eigen::MatrixBase<Derived>&p,double radius)const{
  const auto q=query(p);if(!std::isfinite(radius)||radius<0)throw std::invalid_argument("radius must be finite and nonnegative");
  std::vector<Candidate> candidates;search_radius(root_,q,detail::scaled_square(radius),candidates);
  std::sort(candidates.begin(),candidates.end(),[](const auto&a,const auto&b){return detail::neighbor_less(a,b);});
  std::vector<Neighbor> out;out.reserve(candidates.size());for(const auto&h:candidates)out.push_back({h.index,static_cast<double>(h.squared_distance)});return out;
 }
};
template<typename S>Octree(const PointCloud<S>&)->Octree<S>;
template<typename S>Octree(const PointCloud<S>&,std::size_t,std::size_t)->Octree<S>;
} // namespace apexcloud
