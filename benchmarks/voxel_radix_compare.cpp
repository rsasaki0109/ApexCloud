// SPDX-License-Identifier: MIT
// Voxel centroid before/after: baseline::voxel_downsample and voxel_key are
// frozen from 115e81bc40eb825836501b7b7b413d4caa4c1aff (namespace change only).
// Both run in one binary; complete XYZ and attribute outputs must match exactly.
#include <apexcloud/filters/filters.hpp>
#include <apexcloud/io/io.hpp>
#include <chrono>
#include <iomanip>
#include <map>
#include <iostream>
#include <random>
#include <string>
namespace baseline {
using namespace apexcloud;
template<typename Derived> apexcloud::detail::VoxelKey voxel_key(const Eigen::MatrixBase<Derived>&p,double leaf){
 apexcloud::detail::VoxelKey key{};
 for(int d=0;d<3;++d){
  const long double x=std::floor(static_cast<long double>(p[d])/static_cast<long double>(leaf));
  // Upper bound is exclusive to avoid rounding INT64_MAX upward.
  const long double limit=std::ldexp(1.0L,63);
  if(!std::isfinite(x)||x < -limit || x >= limit)throw std::overflow_error("voxel coordinate exceeds int64 range");
  key[d]=static_cast<std::int64_t>(x);
 }return key;
}
template<typename S> PointCloud<S> voxel_downsample(const PointCloud<S>&c,double leaf){
 detail::positive_finite(leaf,"voxel size must be positive and finite");detail::require_finite_cloud(c);
 // Share the reduction across compact and wide keys, preserving both the
 // lexicographic cell order and the input accumulation order within each cell.
 auto reduce=[&](auto& records)->PointCloud<S>{
 std::stable_sort(records.begin(),records.end(),[](const auto&a,const auto&b){return a.key<b.key;});
 std::size_t cells=0;
 for(std::size_t i=0;i<records.size();++i)if(i==0||records[i].key!=records[i-1].key)++cells;
 PointCloud<S> out(cells);
 Eigen::Index max_rows=0;
 for(const auto& [name,channel]:c.attributes){out.attributes[name].resize(channel.rows(),cells);max_rows=std::max(max_rows,channel.rows());}
 Eigen::VectorXd attribute_scratch(max_rows);
 std::size_t j=0;
 for(std::size_t begin=0;begin<records.size();++j){
  auto end=begin+1;while(end<records.size()&&records[end].key==records[begin].key)++end;
  Eigen::Vector3d mean=Eigen::Vector3d::Zero();
  // Incremental mean avoids overflow in a sum of large finite coordinates.
  std::size_t n=0;
  for(auto k=begin;k<end;++k){++n;mean=mean*(1.0-1.0/n)+c.points.col(records[k].index).template cast<double>()/static_cast<double>(n);}
  out.points.col(j)=mean.template cast<S>();
  for(const auto& [name,channel]:c.attributes){
   auto avg=attribute_scratch.head(channel.rows());avg.setZero();n=0;
   for(auto k=begin;k<end;++k){++n;avg=avg*(1.0-1.0/n)+channel.col(records[k].index).template cast<double>()/static_cast<double>(n);}
   out.attributes[name].col(j)=avg.template cast<S>();
  }
  begin=end;
 }return out;
 };

 if(c.empty()){
  struct Record {detail::VoxelKey key;std::size_t index;};
  std::vector<Record> records;return reduce(records);
 }
 // Flooring is monotonic, so six extrema suffice to find the voxel bounds.
 // Unsigned subtraction handles spans crossing zero without signed overflow.
 const auto lower=baseline::voxel_key(c.points.rowwise().minCoeff(),leaf);
 const auto upper=baseline::voxel_key(c.points.rowwise().maxCoeff(),leaf);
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
   const auto key=baseline::voxel_key(c.points.col(i),leaf);
   const auto x=static_cast<std::uint64_t>(key[0])-static_cast<std::uint64_t>(lower[0]);
   const auto y=static_cast<std::uint64_t>(key[1])-static_cast<std::uint64_t>(lower[1]);
   const auto z=static_cast<std::uint64_t>(key[2])-static_cast<std::uint64_t>(lower[2]);
   // X is most significant to match std::array's lexicographic ordering.
   records.push_back({(x*extent[1]+y)*extent[2]+z,i});
  }
  return reduce(records);
 }
 // Extremely sparse or wide ranges retain the full signed-coordinate key.
 struct Record {detail::VoxelKey key;std::size_t index;};
 std::vector<Record> records;records.reserve(c.size());
 for(std::size_t i=0;i<c.size();++i)records.push_back({baseline::voxel_key(c.points.col(i),leaf),i});
 return reduce(records);
}
}
volatile double checksum=0;
// Outputs must match exactly, except that the candidate clamps each mean to the
// range of the averaged values (the baseline's incremental mean could round
// outside it). Any difference must equal that clamp; the count is reported.
std::size_t equal(const apexcloud::PointCloud<float>&a,const apexcloud::PointCloud<float>&b,const apexcloud::PointCloud<float>&cloud,double leaf){
 if(a.points.cols()!=b.points.cols())throw std::runtime_error("cell count mismatch");
 for(const auto&[name,m]:a.attributes)if(!b.attributes.count(name)||b.attributes.at(name).rows()!=m.rows())throw std::runtime_error("attribute schema mismatch");
 if(a.points==b.points&&a.attributes==b.attributes)return 0;
 struct Range{Eigen::Vector3d lo,hi;std::map<std::string,std::pair<Eigen::VectorXd,Eigen::VectorXd>> attr;};
 std::map<apexcloud::detail::VoxelKey,Range> ranges;
 for(Eigen::Index i=0;i<cloud.points.cols();++i){
  const auto key=apexcloud::detail::voxel_key(cloud.points.col(i),leaf);const Eigen::Vector3d p=cloud.points.col(i).cast<double>();
  auto [it,fresh]=ranges.try_emplace(key);auto& r=it->second;
  if(fresh){r.lo=r.hi=p;}else{r.lo=r.lo.cwiseMin(p);r.hi=r.hi.cwiseMax(p);}
  for(const auto&[name,m]:cloud.attributes){const Eigen::VectorXd v=m.col(i).cast<double>();auto [at,f]=r.attr.try_emplace(name,v,v);if(!f){at->second.first=at->second.first.cwiseMin(v);at->second.second=at->second.second.cwiseMax(v);}}
 }
 std::size_t clamped=0;auto cell=ranges.begin();  // output cells follow lexicographic key order
 for(Eigen::Index j=0;j<a.points.cols();++j,++cell){
  if(cell==ranges.end())throw std::runtime_error("range/cell mismatch");
  const Eigen::Vector3d expect=a.points.col(j).cast<double>().cwiseMax(cell->second.lo).cwiseMin(cell->second.hi);
  bool changed=a.points.col(j)!=b.points.col(j);
  if(expect.cast<float>()!=b.points.col(j))throw std::runtime_error("difference is not the range clamp");
  for(const auto&[name,m]:a.attributes){
   const auto&[lo,hi]=cell->second.attr.at(name);const Eigen::VectorXd e=m.col(j).cast<double>().cwiseMax(lo).cwiseMin(hi);
   if(e.cast<float>()!=b.attributes.at(name).col(j))throw std::runtime_error("attribute difference is not the range clamp");
   changed=changed||m.col(j)!=b.attributes.at(name).col(j);
  }
  clamped+=changed;
 }
 return clamped;
}
template<class F>double elapsed(F&&f){auto start=std::chrono::steady_clock::now();auto out=f();auto stop=std::chrono::steady_clock::now();double sum=out.points.template cast<double>().sum();for(const auto&[name,a]:out.attributes){(void)name;sum+=a.template cast<double>().sum();}checksum=sum;return std::chrono::duration<double,std::milli>(stop-start).count();}
void run(const std::string&name,const apexcloud::PointCloud<float>&cloud,double leaf,int repeats){
 auto before=baseline::voxel_downsample(cloud,leaf);auto after=apexcloud::voxel_downsample(cloud,leaf);
 const auto clamped=equal(before,after,cloud,leaf);if(clamped)std::cerr<<name<<" leaf "<<leaf<<": "<<clamped<<" cells differ only by the range clamp\n";
 // The validated initial calls are the one warmup per implementation.
 std::vector<double> old_times,new_times;
 for(int r=0;r<repeats;++r){
  if(r%2==0){old_times.push_back(elapsed([&]{return baseline::voxel_downsample(cloud,leaf);}));new_times.push_back(elapsed([&]{return apexcloud::voxel_downsample(cloud,leaf);}));}
  else{new_times.push_back(elapsed([&]{return apexcloud::voxel_downsample(cloud,leaf);}));old_times.push_back(elapsed([&]{return baseline::voxel_downsample(cloud,leaf);}));}
 }
 const auto raw_old=old_times,raw_new=new_times;
 std::sort(old_times.begin(),old_times.end());std::sort(new_times.begin(),new_times.end());
 std::cout<<name<<","<<cloud.size()<<","<<cloud.attributes.size()<<","<<leaf<<","<<after.size()<<","<<old_times[repeats/2]<<","<<new_times[repeats/2]<<","<<old_times[repeats/2]/new_times[repeats/2]
          <<","<<old_times.front()<<","<<old_times.back()<<","<<new_times.front()<<","<<new_times.back()<<","<<checksum<<"\n";
}
int main(int argc,char**argv){try{
 std::size_t count=1000000;int repeats=7;std::string input;double input_leaf=0.5;
 for(int i=1;i<argc;++i){std::string arg=argv[i];if(i+1>=argc)throw std::runtime_error("missing option value");if(arg=="--points")count=std::stoull(argv[++i]);else if(arg=="--repeats")repeats=std::stoi(argv[++i]);else if(arg=="--input")input=argv[++i];else if(arg=="--leaf")input_leaf=std::stod(argv[++i]);else throw std::runtime_error("unknown option");}
 if(repeats<1)throw std::runtime_error("repeats must be positive");
 #if defined(__VERSION__)
 const char* compiler=__VERSION__;
#else
 const char* compiler="unknown (record build compiler separately)";
#endif
 std::cout<<"# compiler="<<compiler<<"; C++="<<__cplusplus<<"; scalar=float; threads=1; warmups=1; repeats="<<repeats<<"; statistic=median; alternating-order; exact-full-output-validation; baseline=115e81b\n";
 std::cout<<"dataset,points,channels,leaf,cells,baseline_ms,candidate_ms,baseline_over_candidate,baseline_min_ms,baseline_max_ms,candidate_min_ms,candidate_max_ms,checksum\n"<<std::setprecision(10);
 if(!input.empty()){
  auto cloud=apexcloud::read_ply<float>(input);
  for(double leaf:{input_leaf,4*input_leaf})run("input-ply-attributes",cloud,leaf,repeats);
  apexcloud::PointCloud<float> xyz(cloud.size());xyz.points=cloud.points;
  for(double leaf:{input_leaf,4*input_leaf})run("input-ply-xyz",xyz,leaf,repeats);
  return 0;}
 apexcloud::PointCloud<float> cloud(count);std::mt19937 rng(42);std::uniform_real_distribution<float> distribution(-50,50);
 cloud.attributes["intensity"].resize(1,count);
 for(std::size_t i=0;i<count;++i){for(int d=0;d<3;++d)cloud.points(d,i)=distribution(rng);cloud.attributes["intensity"](0,i)=distribution(rng);}
 run("uniform-negative",cloud,0.5,repeats);run("uniform-dense",cloud,5,repeats);
 for(std::size_t i=0;i<count;++i){cloud.points(1,i)=0;cloud.points(2,i)=0;}
 run("line",cloud,0.5,repeats);
 for(std::size_t i=0;i<count;++i){cloud.points(0,i)=static_cast<float>(i%2==0?-std::ldexp(1.,62):std::ldexp(1.,62));cloud.points(1,i)=static_cast<float>(i%3)*1e12f;}
 run("wide-fallback",cloud,1,repeats);
 return 0;
 }catch(const std::exception&e){std::cerr<<e.what()<<"\n";return 1;}}
