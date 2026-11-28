#include <apexcloud/filters/filters.hpp>
#include <apexcloud/io/io.hpp>
#include <chrono>
#include <iomanip>
#include <iostream>
#include <random>
#include <string>
namespace baseline {
using namespace apexcloud;
template<typename S> PointCloud<S> voxel_downsample(const PointCloud<S>&c,double leaf){
 detail::positive_finite(leaf,"voxel size must be positive and finite");detail::require_finite_cloud(c);
 // Contiguous records replace a tree node and growing ID vector per cell.
 // Stable sorting preserves input accumulation order within each cell.
 struct Record {detail::VoxelKey key;std::size_t index;};
 std::vector<Record> records;records.reserve(c.size());
 for(std::size_t i=0;i<c.size();++i)records.push_back({detail::voxel_key(c.points.col(i),leaf),i});
 std::stable_sort(records.begin(),records.end(),[](const Record&a,const Record&b){return a.key<b.key;});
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
}
}
volatile double checksum=0;
void equal(const apexcloud::PointCloud<float>&a,const apexcloud::PointCloud<float>&b){
 if(a.points!=b.points||a.attributes!=b.attributes)throw std::runtime_error("full baseline/new output mismatch");
}
template<class F>double elapsed(F&&f){auto start=std::chrono::steady_clock::now();auto out=f();auto stop=std::chrono::steady_clock::now();double sum=out.points.template cast<double>().sum();for(const auto&[name,a]:out.attributes){(void)name;sum+=a.template cast<double>().sum();}checksum=sum;return std::chrono::duration<double,std::milli>(stop-start).count();}
void run(const std::string&name,const apexcloud::PointCloud<float>&cloud,double leaf,int repeats){
 auto before=baseline::voxel_downsample(cloud,leaf);auto after=apexcloud::voxel_downsample(cloud,leaf);equal(before,after);
 // The validated initial calls are the one warmup per implementation.
 std::vector<double> old_times,new_times;
 for(int r=0;r<repeats;++r){
  if(r%2==0){old_times.push_back(elapsed([&]{return baseline::voxel_downsample(cloud,leaf);}));new_times.push_back(elapsed([&]{return apexcloud::voxel_downsample(cloud,leaf);}));}
  else{new_times.push_back(elapsed([&]{return apexcloud::voxel_downsample(cloud,leaf);}));old_times.push_back(elapsed([&]{return baseline::voxel_downsample(cloud,leaf);}));}
 }
 std::sort(old_times.begin(),old_times.end());std::sort(new_times.begin(),new_times.end());
 std::cout<<name<<","<<cloud.size()<<","<<leaf<<","<<after.size()<<","<<old_times[repeats/2]<<","<<new_times[repeats/2]<<","<<old_times[repeats/2]/new_times[repeats/2]<<","<<checksum<<"\n";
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
 struct WideRecord {apexcloud::detail::VoxelKey key;std::size_t index;};
 struct CompactRecord {std::uint64_t key;std::size_t index;};
 std::cout<<"# wide_record_bytes="<<sizeof(WideRecord)<<"; compact_record_bytes="<<sizeof(CompactRecord)<<"; memory_note=record-size-only-not-RSS-or-allocation-count\n";
 std::cout<<"# compiler="<<compiler<<"; C++="<<__cplusplus<<"; scalar=float; threads=1; warmups=1; repeats="<<repeats<<"; statistic=median; alternating-order; exact-full-output-validation\n";
 std::cout<<"dataset,points,leaf,cells,baseline_ms,compact_ms,speedup,checksum\n"<<std::setprecision(10);
 if(!input.empty()){auto cloud=apexcloud::read_ply<float>(input);run("input-ply",cloud,input_leaf,repeats);return 0;}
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
