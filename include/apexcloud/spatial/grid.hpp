// SPDX-License-Identifier: MIT
#pragma once
#include <apexcloud/spatial/kdtree.hpp>
#include <array>
#include <cstdint>
#include <limits>
#include <optional>
#include <unordered_map>
#include <utility>

namespace apexcloud {
using VoxelCoord = std::array<std::int64_t, 3>;
namespace detail {
struct VoxelCoordHash {
 std::size_t operator()(const VoxelCoord& key)const noexcept {
  std::uint64_t h=0x9e3779b97f4a7c15ULL;
  for(auto signed_value:key){auto x=static_cast<std::uint64_t>(signed_value);x^=x>>30;x*=0xbf58476d1ce4e5b9ULL;x^=x>>27;x*=0x94d049bb133111ebULL;x^=x>>31;h^=x+0x9e3779b97f4a7c15ULL+(h<<6)+(h>>2);}
  return static_cast<std::size_t>(h);
 }
};
inline double grid_resolution(double value){if(!std::isfinite(value)||value<=0)throw std::invalid_argument("grid resolution must be positive and finite");return value;}
template<typename Derived> Eigen::Vector3d grid_point(const Eigen::MatrixBase<Derived>&p){
 if(p.size()!=3)throw std::invalid_argument("grid point requires three coordinates");
 Eigen::Vector3d v;for(int i=0;i<3;++i)v[i]=p.derived().coeff(i);
 if(!v.allFinite())throw std::invalid_argument("grid coordinates must be finite");
 return v;
}
inline VoxelCoord grid_coord(const Eigen::Vector3d&p,double resolution){
 VoxelCoord key{};const long double limit=std::ldexp(1.0L,63);
 for(int d=0;d<3;++d){const long double v=std::floor(static_cast<long double>(p[d])/resolution);
  if(v < -limit||v>=limit)throw std::overflow_error("grid coordinate exceeds int64 range");
  key[d]=static_cast<std::int64_t>(v);}
 return key;
}
}
/// Sparse values addressed by floor(world / resolution), including negative coordinates.
/// insert_or_assign returns true when allocating a new cell. Pointers from find
/// remain valid across inserts, but become invalid after that cell is erased.
template<typename T> class VoxelHashMap {
 double resolution_;
 std::unordered_map<VoxelCoord,T,detail::VoxelCoordHash> cells_;
public:
 explicit VoxelHashMap(double resolution):resolution_(detail::grid_resolution(resolution)){}
 double resolution()const noexcept{return resolution_;}
 std::size_t size()const noexcept{return cells_.size();}
 bool empty()const noexcept{return cells_.empty();}
 template<typename Derived> VoxelCoord coordinate(const Eigen::MatrixBase<Derived>&p)const{return detail::grid_coord(detail::grid_point(p),resolution_);}
 template<typename Derived,typename Value> bool insert_or_assign(const Eigen::MatrixBase<Derived>&p,Value&&value){return cells_.insert_or_assign(coordinate(p),std::forward<Value>(value)).second;}
 template<typename Derived> T* find(const Eigen::MatrixBase<Derived>&p){auto i=cells_.find(coordinate(p));return i==cells_.end()?nullptr:&i->second;}
 template<typename Derived> const T* find(const Eigen::MatrixBase<Derived>&p)const{auto i=cells_.find(coordinate(p));return i==cells_.end()?nullptr:&i->second;}
 template<typename Derived> bool erase(const Eigen::MatrixBase<Derived>&p){return cells_.erase(coordinate(p))!=0;}
 void clear()noexcept{cells_.clear();}
};

/// Two-level sparse grid. Only occupied 8x8x8 blocks are allocated; a block
/// stores adjacent cell values in one contiguous optional-value array.
/// Removing a block's final value releases that block. T need not be default constructible.
template<typename T> class HierarchicalSparseVoxelGrid {
 struct Block{std::array<std::optional<T>,512> cells;std::size_t count=0;};
 double resolution_;std::size_t size_=0;
 std::unordered_map<VoxelCoord,Block,detail::VoxelCoordHash> blocks_;
 static std::pair<VoxelCoord,std::size_t> address(const VoxelCoord&key){
  VoxelCoord block{};std::array<std::size_t,3> local{};
  for(int d=0;d<3;++d){block[d]=key[d]/8;auto remainder=key[d]%8;if(remainder<0){--block[d];remainder+=8;}local[d]=static_cast<std::size_t>(remainder);}
  return {block,local[0]+8*(local[1]+8*local[2])};
 }
public:
 explicit HierarchicalSparseVoxelGrid(double resolution):resolution_(detail::grid_resolution(resolution)){}
 double resolution()const noexcept{return resolution_;}
 std::size_t size()const noexcept{return size_;}
 std::size_t block_count()const noexcept{return blocks_.size();}
 bool empty()const noexcept{return size_==0;}
 template<typename Derived> VoxelCoord coordinate(const Eigen::MatrixBase<Derived>&p)const{return detail::grid_coord(detail::grid_point(p),resolution_);}
 template<typename Derived,typename Value> bool insert_or_assign(const Eigen::MatrixBase<Derived>&p,Value&&value){
  auto [key,index]=address(coordinate(p));auto [it,created]=blocks_.try_emplace(key);auto& block=it->second;const bool inserted=!block.cells[index].has_value();
  try{block.cells[index]=std::forward<Value>(value);}catch(...){if(created)blocks_.erase(it);throw;}
  if(inserted){++block.count;++size_;}return inserted;
 }
 template<typename Derived> T* find(const Eigen::MatrixBase<Derived>&p){auto [key,index]=address(coordinate(p));auto it=blocks_.find(key);return it==blocks_.end()||!it->second.cells[index]?nullptr:&*it->second.cells[index];}
 template<typename Derived> const T* find(const Eigen::MatrixBase<Derived>&p)const{auto [key,index]=address(coordinate(p));auto it=blocks_.find(key);return it==blocks_.end()||!it->second.cells[index]?nullptr:&*it->second.cells[index];}
 template<typename Derived> bool erase(const Eigen::MatrixBase<Derived>&p){auto [key,index]=address(coordinate(p));auto it=blocks_.find(key);if(it==blocks_.end()||!it->second.cells[index])return false;
  it->second.cells[index].reset();--size_;if(--it->second.count==0)blocks_.erase(it);return true;}
 void clear()noexcept{blocks_.clear();size_=0;}
};

/// Incremental point grid with monotonic, stable ids (never reused after erase).
/// Queries include the radius boundary and sort by (squared distance, id).
/// Large query boxes fall back to scanning stored points to bound cell traversal.
template<typename Scalar=float>class SpatialHashGrid {
 using Point=Eigen::Matrix<Scalar,3,1>;
 double resolution_;std::size_t next_id_=0;
 std::unordered_map<std::size_t,Point> points_;
 std::unordered_map<VoxelCoord,std::vector<std::size_t>,detail::VoxelCoordHash> cells_;
 void unlink(const VoxelCoord& key,std::size_t id){auto it=cells_.find(key);auto& ids=it->second;auto pos=std::find(ids.begin(),ids.end(),id);*pos=ids.back();ids.pop_back();if(ids.empty())cells_.erase(it);}
 template<typename Derived> Point checked_point(const Eigen::MatrixBase<Derived>&p)const{auto v=detail::grid_point(p).template cast<Scalar>().eval();if(!v.allFinite())throw std::overflow_error("point exceeds scalar range");return v;}
public:
 explicit SpatialHashGrid(double resolution):resolution_(detail::grid_resolution(resolution)){static_assert(std::is_floating_point_v<Scalar>);}
 std::size_t size()const noexcept{return points_.size();}
 bool empty()const noexcept{return points_.empty();}
 double resolution()const noexcept{return resolution_;}
 template<typename Derived>std::size_t insert(const Eigen::MatrixBase<Derived>&p){auto v=checked_point(p);auto key=detail::grid_coord(v.template cast<double>(),resolution_);
  if(next_id_==std::numeric_limits<std::size_t>::max())throw std::overflow_error("point id exhausted");
  const auto id=next_id_;auto [cell,created]=cells_.try_emplace(key);try{cell->second.push_back(id);points_.emplace(id,v);}catch(...){if(!cell->second.empty()&&cell->second.back()==id)cell->second.pop_back();if(created)cells_.erase(cell);throw;}++next_id_;return id;
 }
 template<typename Derived>bool update(std::size_t id,const Eigen::MatrixBase<Derived>&p){auto v=checked_point(p);auto key=detail::grid_coord(v.template cast<double>(),resolution_);auto it=points_.find(id);if(it==points_.end())return false;
  auto old=detail::grid_coord(it->second.template cast<double>(),resolution_);if(key!=old){auto [cell,created]=cells_.try_emplace(key);try{cell->second.push_back(id);}catch(...){if(created)cells_.erase(cell);throw;}unlink(old,id);}it->second=v;return true;
 }
 bool erase(std::size_t id){auto it=points_.find(id);if(it==points_.end())return false;unlink(detail::grid_coord(it->second.template cast<double>(),resolution_),id);points_.erase(it);return true;}
 const Point* find(std::size_t id)const{auto it=points_.find(id);return it==points_.end()?nullptr:&it->second;}
 void clear()noexcept{points_.clear();cells_.clear();} // ids remain unreused
 template<typename Derived>std::vector<Neighbor> radius(const Eigen::MatrixBase<Derived>&p,double radius)const{
  const auto q=detail::grid_point(p);if(!std::isfinite(radius)||radius<0)throw std::invalid_argument("radius must be finite and nonnegative");
  std::vector<Neighbor> out;const auto r2=detail::scaled_square(radius);
  auto check=[&](std::size_t id,const Point&v){const auto d2=detail::wide_squared_distance(v,q);if(d2<=r2)out.push_back({id,static_cast<double>(d2)});};
  VoxelCoord lo{},hi{};long double volume=1;bool scan=false;const long double limit=std::ldexp(1.0L,63);
  for(int d=0;d<3;++d){long double lower=std::floor((static_cast<long double>(q[d])-radius)/resolution_),upper=std::floor((static_cast<long double>(q[d])+radius)/resolution_);
   if(lower < -limit||upper>=limit){scan=true;break;}lo[d]=static_cast<std::int64_t>(lower);hi[d]=static_cast<std::int64_t>(upper);volume*=upper-lower+1;}
  if(scan||volume>static_cast<long double>(points_.size())*8+1){for(const auto&[id,v]:points_)check(id,v);}
  else{
   for(auto x=lo[0];;){for(auto y=lo[1];;){for(auto z=lo[2];;){auto it=cells_.find({x,y,z});if(it!=cells_.end())for(auto id:it->second)check(id,points_.at(id));if(z==hi[2])break;++z;}if(y==hi[1])break;++y;}if(x==hi[0])break;++x;}
  }
  std::sort(out.begin(),out.end(),[&](const auto&a,const auto&b){
   const auto da=detail::wide_squared_distance(points_.at(a.index),q),db=detail::wide_squared_distance(points_.at(b.index),q);
   return da<db||(da==db&&a.index<b.index);
  });return out;
 }
};
} // namespace apexcloud
