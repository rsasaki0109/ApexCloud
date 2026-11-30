// SPDX-License-Identifier: MIT
#pragma once
#include <apexcloud/core/cloud.hpp>
#include <apexcloud/spatial/kdtree.hpp>
#include <apexcloud/parallel/parallel.hpp>
#include <algorithm>
#include <array>
#include <numeric>
#include <vector>
#include <cstdint>
#include <limits>
#include <unordered_set>
#include <unordered_map>
#include <random>

namespace apexcloud {
namespace detail {
template<typename S> void validate_channels(const PointCloud<S>&c) {
 for(const auto& entry:c.attributes)if(entry.second.cols()!=c.points.cols())
  throw std::invalid_argument("attribute column count must match cloud");
}
template<typename S> void require_finite_cloud(const PointCloud<S>&c) {
 validate_channels(c); if(!c.points.allFinite())throw std::invalid_argument("coordinates must be finite; use remove_nonfinite first");
}
inline void positive_finite(double x,const char*msg){if(!std::isfinite(x)||x<=0)throw std::invalid_argument(msg);}
using VoxelKey=std::array<std::int64_t,3>;
template<typename Derived> VoxelKey voxel_key(const Eigen::MatrixBase<Derived>&p,double leaf){
 VoxelKey key{};
 for(int d=0;d<3;++d){
  // Fast path: a correctly rounded double quotient that is not an integer has
  // the same floor as the exact quotient, and so as the long-double quotient
  // below (rounding cannot cross an integer it does not land on). Integral or
  // huge quotients take the original long-double computation unchanged.
  // Truncation is exact below 2^52, so floor needs no library call.
  const double q=static_cast<double>(p[d])/leaf;
  if(q>-0x1p52&&q<0x1p52){
   const auto t=static_cast<std::int64_t>(q);
   if(static_cast<double>(t)!=q){key[d]=t-(q<0?1:0);continue;}
  }
  const long double x=std::floor(static_cast<long double>(p[d])/static_cast<long double>(leaf));
  // Upper bound is exclusive to avoid rounding INT64_MAX upward.
  const long double limit=std::ldexp(1.0L,63);
  if(!std::isfinite(x)||x < -limit || x >= limit)throw std::overflow_error("voxel coordinate exceeds int64 range");
  key[d]=static_cast<std::int64_t>(x);
 }return key;
}
// Stable LSD radix sort of records by an unsigned key no larger than max_key.
template<class Record> void radix_sort_by_key(std::vector<Record>& records,std::uint64_t max_key) {
  constexpr int kDigit=11;constexpr std::size_t kBuckets=std::size_t{1}<<kDigit;
  int bits=0;while(bits<64&&(max_key>>bits))++bits;
  if(records.size()<2||bits==0)return;
  std::vector<Record> scratch(records.size());
  std::vector<std::size_t> count(kBuckets);
  for(int shift=0;shift<bits;shift+=kDigit){
    std::fill(count.begin(),count.end(),std::size_t{0});
    for(const auto& r:records)++count[(r.key>>shift)&(kBuckets-1)];
    std::size_t sum=0;for(auto& c:count){const auto n=c;c=sum;sum+=n;}
    for(const auto& r:records)scratch[count[(r.key>>shift)&(kBuckets-1)]++]=r;
    records.swap(scratch);
  }
}
struct FilterVoxelHash {
  std::size_t operator()(const VoxelKey&key)const noexcept{
   // Mix full signed coordinates before combining; adjacent grid cells otherwise
   // cluster badly with identity integer hashes and common bucket policies.
   std::uint64_t h=0;
   for(auto coordinate:key){
    auto x=static_cast<std::uint64_t>(coordinate)+0x9e3779b97f4a7c15ULL;
    x=(x^(x>>30))*0xbf58476d1ce4e5b9ULL;x=(x^(x>>27))*0x94d049bb133111ebULL;x^=x>>31;
    h^=x+0x9e3779b97f4a7c15ULL+(h<<6)+(h>>2);
   }return static_cast<std::size_t>(h);
  }
 };

}
// Every selection filter preserves all attribute channels and their input order.
template<typename S> PointCloud<S> remove_nonfinite(const PointCloud<S>& c){
 detail::validate_channels(c);std::vector<std::size_t> ids;
 for(std::size_t i=0;i<c.size();++i)if(c.points.col(i).allFinite())ids.push_back(i);
 return extract_indices(c,ids);
}
template<typename S> PointCloud<S> voxel_downsample(const PointCloud<S>&c,double leaf){
 detail::positive_finite(leaf,"voxel size must be positive and finite");detail::require_finite_cloud(c);
 // Share the reduction across compact and wide keys, preserving both the
 // lexicographic cell order and the input accumulation order within each cell.
 // Records must already be stably sorted by key. (VoxelChannel is declared
 // here rather than inside the generic lambda, which crashes Clang 18.)
 struct VoxelChannel {const Eigen::Matrix<S,Eigen::Dynamic,Eigen::Dynamic>* in;Eigen::Matrix<S,Eigen::Dynamic,Eigen::Dynamic>* out;};
 auto reduce=[&](auto& records)->PointCloud<S>{
 std::size_t cells=0;
 for(std::size_t i=0;i<records.size();++i)if(i==0||records[i].key!=records[i-1].key)++cells;
 PointCloud<S> out(cells);
 // Resolve channels once; per-cell name lookups dominated small reductions.
 std::vector<VoxelChannel> channels;Eigen::Index max_rows=0;
 for(const auto& entry:c.attributes){
  const auto& channel=entry.second;auto& target=out.attributes[entry.first];
  target.resize(channel.rows(),static_cast<Eigen::Index>(cells));
  channels.push_back({&channel,&target});max_rows=std::max(max_rows,channel.rows());
 }
 Eigen::VectorXd attribute_scratch(max_rows),attribute_low(max_rows),attribute_high(max_rows),attribute_value(max_rows);
 std::size_t j=0;
 for(std::size_t begin=0;begin<records.size();++j){
  auto end=begin+1;while(end<records.size()&&records[end].key==records[begin].key)++end;
  Eigen::Vector3d mean=Eigen::Vector3d::Zero();
  // Incremental mean avoids overflow in a sum of large finite coordinates. Its
  // rounding can leave the range of the averaged values (e.g. identical points
  // on a cell boundary), so the result is clamped to that range, which always
  // contains the exact mean.
  std::size_t n=0;Eigen::Vector3d low=Eigen::Vector3d::Constant(std::numeric_limits<double>::infinity()),high=-low;
  for(auto k=begin;k<end;++k){
   ++n;const Eigen::Vector3d p=c.points.col(records[k].index).template cast<double>();
   mean=mean*(1.0-1.0/n)+p/static_cast<double>(n);low=low.cwiseMin(p);high=high.cwiseMax(p);
  }
  out.points.col(j)=mean.cwiseMax(low).cwiseMin(high).template cast<S>();
  for(const auto& ch:channels){
   const auto& channel=*ch.in;const auto rows=channel.rows();
   if(rows==1){
    // Same per-element expression as the vector form below.
    double avg=0,lo=std::numeric_limits<double>::infinity(),hi=-lo;n=0;
    for(auto k=begin;k<end;++k){
     ++n;const double v=static_cast<double>(channel(0,static_cast<Eigen::Index>(records[k].index)));
     avg=avg*(1.0-1.0/n)+v/static_cast<double>(n);lo=std::min(lo,v);hi=std::max(hi,v);
    }
    (*ch.out)(0,static_cast<Eigen::Index>(j))=static_cast<S>(std::clamp(avg,lo,hi));
    continue;
   }
   auto avg=attribute_scratch.head(rows);avg.setZero();n=0;
   auto lo=attribute_low.head(rows),hi=attribute_high.head(rows),v=attribute_value.head(rows);
   lo.setConstant(std::numeric_limits<double>::infinity());hi.setConstant(-std::numeric_limits<double>::infinity());
   for(auto k=begin;k<end;++k){
    ++n;v=channel.col(records[k].index).template cast<double>();
    avg=avg*(1.0-1.0/n)+v/static_cast<double>(n);lo=lo.cwiseMin(v);hi=hi.cwiseMax(v);
   }
   ch.out->col(j)=avg.cwiseMax(lo).cwiseMin(hi).template cast<S>();
  }
  begin=end;
 }return out;
 };
 auto stable_by_key=[](auto& records){std::stable_sort(records.begin(),records.end(),[](const auto&a,const auto&b){return a.key<b.key;});};

 if(c.empty()){
  struct Record {detail::VoxelKey key;std::size_t index;};
  std::vector<Record> records;stable_by_key(records);return reduce(records);
 }
 // Flooring is monotonic, so six extrema suffice to find the voxel bounds.
 // Unsigned subtraction handles spans crossing zero without signed overflow.
 const auto lower=detail::voxel_key(c.points.rowwise().minCoeff(),leaf);
 const auto upper=detail::voxel_key(c.points.rowwise().maxCoeff(),leaf);
 std::array<std::uint64_t,3> extent{};
 std::uint64_t volume=1;
 bool compact=true;
 for(int d=0;d<3;++d){
  const auto span=static_cast<std::uint64_t>(upper[d])-static_cast<std::uint64_t>(lower[d]);
  if(span==std::numeric_limits<std::uint64_t>::max()){compact=false;break;}
  extent[d]=span+1;
  if(volume>std::numeric_limits<std::uint64_t>::max()/extent[d]){compact=false;break;}
  volume*=extent[d];
 }
 if(compact){
  struct Record {std::uint64_t key;std::size_t index;};
  std::vector<Record> records;records.reserve(c.size());
  for(std::size_t i=0;i<c.size();++i){
   const auto key=detail::voxel_key(c.points.col(i),leaf);
   const auto x=static_cast<std::uint64_t>(key[0])-static_cast<std::uint64_t>(lower[0]);
   const auto y=static_cast<std::uint64_t>(key[1])-static_cast<std::uint64_t>(lower[1]);
   const auto z=static_cast<std::uint64_t>(key[2])-static_cast<std::uint64_t>(lower[2]);
   // X is most significant to match std::array's lexicographic ordering.
   records.push_back({(x*extent[1]+y)*extent[2]+z,i});
  }
  // Radix sort is stable, so equal keys keep input order like stable_sort.
  detail::radix_sort_by_key(records,volume-1);
  return reduce(records);
 }
 // Extremely sparse or wide ranges retain the full signed-coordinate key.
 struct Record {detail::VoxelKey key;std::size_t index;};
 std::vector<Record> records;records.reserve(c.size());
 for(std::size_t i=0;i<c.size();++i)records.push_back({detail::voxel_key(c.points.col(i),leaf),i});
 stable_by_key(records);
 return reduce(records);
}
// Low-cost representative-per-cell variant; first input point wins each cell.
template<typename S> PointCloud<S> approximate_voxel_downsample(const PointCloud<S>&c,double leaf){
 detail::positive_finite(leaf,"voxel size must be positive and finite");detail::require_finite_cloud(c);
 std::unordered_set<detail::VoxelKey,detail::FilterVoxelHash> seen;seen.reserve(c.size());std::vector<std::size_t> ids;ids.reserve(c.size());
 for(std::size_t i=0;i<c.size();++i)if(seen.emplace(detail::voxel_key(c.points.col(i),leaf)).second)ids.push_back(i);
 return extract_indices(c,ids);
}
// Spatial grid sampling: radius is the cubic cell side length, rather than a
// guaranteed pairwise separation. Keep the point nearest each cell center; ties
// choose the first input point. Return selected records in input order, preserving
// every attribute. This API does not claim bitwise equivalence to PCL sampling.
template<typename S> PointCloud<S> uniform_sampling(const PointCloud<S>&c,double radius){
 detail::positive_finite(radius,"sampling cell size must be positive and finite");detail::require_finite_cloud(c);
 struct Candidate{std::size_t index;long double squared_distance;};
 std::unordered_map<detail::VoxelKey,Candidate,detail::FilterVoxelHash> cells;cells.reserve(c.size());
 for(std::size_t i=0;i<c.size();++i){
  const auto key=detail::voxel_key(c.points.col(i),radius);
  // Compare normalized distances to avoid overflow from squaring huge cells.
  long double distance=0;
  for(int d=0;d<3;++d){
   const long double scaled=static_cast<long double>(c.points(d,i))/static_cast<long double>(radius);
   const long double delta=scaled-std::floor(scaled)-0.5L;distance+=delta*delta;
  }
  auto [where,inserted]=cells.emplace(key,Candidate{i,distance});
  if(!inserted&&distance<where->second.squared_distance)where->second={i,distance};
 }
 std::vector<std::size_t> ids;ids.reserve(cells.size());
 for(const auto& entry:cells)ids.push_back(entry.second.index);
 std::sort(ids.begin(),ids.end());return extract_indices(c,ids);
}
// Keep every stride-th input record, independent of its coordinates.
template<typename S> PointCloud<S> stride_sampling(const PointCloud<S>&c,std::size_t stride){
 detail::validate_channels(c);if(stride==0)throw std::invalid_argument("stride must be positive");
 std::vector<std::size_t> ids;for(std::size_t i=0;i<c.size();){ids.push_back(i);if(c.size()-i<=stride)break;i+=stride;}
 return extract_indices(c,ids);
}
template<typename S> PointCloud<S> random_sampling(const PointCloud<S>&c,std::size_t count,std::uint64_t seed=0){
 detail::validate_channels(c);std::vector<std::size_t> ids(c.size());std::iota(ids.begin(),ids.end(),std::size_t{0});
 std::mt19937_64 rng(seed);std::shuffle(ids.begin(),ids.end(),rng);ids.resize(std::min(count,c.size()));
 std::sort(ids.begin(),ids.end());return extract_indices(c,ids);
}
template<typename S> PointCloud<S> pass_through(const PointCloud<S>&c,int axis,double lower,double upper){
 detail::validate_channels(c);
 if(axis<0||axis>2||!std::isfinite(lower)||!std::isfinite(upper)||lower>upper)throw std::invalid_argument("invalid pass-through bounds");
 std::vector<std::size_t> ids;for(std::size_t i=0;i<c.size();++i)if(c.points.col(i).allFinite()&&c.points(axis,i)>=lower&&c.points(axis,i)<=upper)ids.push_back(i);
 return extract_indices(c,ids);
}
template<typename S,typename A,typename B> PointCloud<S> crop_box(const PointCloud<S>&c,const Eigen::MatrixBase<A>&lower,const Eigen::MatrixBase<B>&upper){
 detail::validate_channels(c);
 if(lower.size()!=3||upper.size()!=3||!lower.allFinite()||!upper.allFinite())throw std::invalid_argument("box bounds must have three finite coordinates");
 Eigen::Vector3d lo,hi;for(int d=0;d<3;++d){lo[d]=lower.derived().coeff(d);hi[d]=upper.derived().coeff(d);if(lo[d]>hi[d])throw std::invalid_argument("box lower bound exceeds upper");}
 std::vector<std::size_t> ids;for(std::size_t i=0;i<c.size();++i)if(c.points.col(i).allFinite()&&(c.points.col(i).template cast<double>().array()>=lo.array()).all()&&(c.points.col(i).template cast<double>().array()<=hi.array()).all())ids.push_back(i);
 return extract_indices(c,ids);
}
// min_neighbors excludes the query point itself, but includes other coincident points.
// Keeps points with at least `min_neighbors` other points within `radius`
// (inclusive). `threads` (0 = hardware concurrency) only changes speed.
template<typename S> PointCloud<S> radius_outlier_removal(const PointCloud<S>&c,double radius,std::size_t min_neighbors,std::size_t threads=1){
 detail::require_finite_cloud(c);if(!std::isfinite(radius)||radius<0)throw std::invalid_argument("radius must be finite and nonnegative");
 if(min_neighbors==std::numeric_limits<std::size_t>::max())return extract_indices(c,std::vector<std::size_t>{});
 KDTree<S> tree(c,16,threads);std::vector<unsigned char> keep(c.size(),0);
 const std::size_t chunks=std::max<std::size_t>(1,std::min<std::size_t>(c.size(),64));
 // The point itself is always within the radius, so min_neighbors + 1 hits suffice.
 parallel_for(chunks,[&](std::size_t chunk){
  for(auto i=c.size()*chunk/chunks;i<c.size()*(chunk+1)/chunks;++i)
   keep[i]=tree.radius_count(c.points.col(static_cast<Eigen::Index>(i)),radius,min_neighbors+1)>=min_neighbors+1;
 },threads==0?0:std::min(threads,chunks));
 std::vector<std::size_t> ids;for(std::size_t i=0;i<c.size();++i)if(keep[i])ids.push_back(i);
 return extract_indices(c,ids);
}
// Threshold = global mean of neighbor distances + multiplier * population deviation.
// `threads` (0 = hardware concurrency) only changes speed; the mean and deviation
// are accumulated in point order, so the result is identical for any count.
template<typename S> PointCloud<S> statistical_outlier_removal(const PointCloud<S>&c,std::size_t k,double multiplier=1.0,std::size_t threads=1){
 detail::require_finite_cloud(c);
 if(k==0||!std::isfinite(multiplier)||multiplier<0)throw std::invalid_argument("k must be positive and multiplier nonnegative finite");
 if(c.size()<=1)return c;
 const auto actual=std::min(k,c.size()-1);KDTree<S> tree(c,16,threads);std::vector<double> means(c.size());
 const std::size_t chunks=std::max<std::size_t>(1,std::min<std::size_t>(c.size(),64));
 parallel_for(chunks,[&](std::size_t chunk){
  typename KDTree<S>::QueryWorkspace w;w.reserve(actual+1);
  for(auto i=c.size()*chunk/chunks;i<c.size()*(chunk+1)/chunks;++i){
   const auto& hits=tree.knn_into(c.points.col(static_cast<Eigen::Index>(i)),actual+1,w);double sum=0;std::size_t n=0;
   for(const auto&h:hits)if(h.index!=i&&n<actual){sum+=std::sqrt(h.squared_distance);++n;}
   means[i]=sum/static_cast<double>(actual);
  }
 },threads==0?0:std::min(threads,chunks));
 double mean=0;for(double d:means)mean+=d/static_cast<double>(c.size());
 double variance=0;for(auto d:means)variance+=(d-mean)*(d-mean)/static_cast<double>(c.size());
 const double threshold=mean+multiplier*std::sqrt(variance);std::vector<std::size_t> ids;
 for(std::size_t i=0;i<c.size();++i)if(means[i]<=threshold)ids.push_back(i);
 return extract_indices(c,ids);
}
// Greedy farthest traversal, starting at the supplied index. O(N * count).
template<typename S> PointCloud<S> farthest_point_sampling(const PointCloud<S>&c,std::size_t count,std::size_t start_index=0){
 detail::require_finite_cloud(c);count=std::min(count,c.size());
 if(count==0)return extract_indices(c,{});
 if(start_index>=c.size())throw std::out_of_range("start index exceeds cloud size");
 std::vector<double> closest(c.size(),std::numeric_limits<double>::infinity());std::vector<bool> used(c.size(),false);std::vector<std::size_t> ids;ids.reserve(count);auto current=start_index;
 for(std::size_t j=0;j<count;++j){ids.push_back(current);used[current]=true;
  for(std::size_t i=0;i<c.size();++i)closest[i]=std::min(closest[i],(c.points.col(i).template cast<double>()-c.points.col(current).template cast<double>()).squaredNorm());
  std::size_t best=c.size();for(std::size_t i=0;i<c.size();++i)if(!used[i]&&(best==c.size()||closest[i]>closest[best]))best=i;
  current=best;
 }return extract_indices(c,ids);
}
} // namespace apexcloud
