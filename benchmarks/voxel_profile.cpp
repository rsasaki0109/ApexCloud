#include <apexcloud/filters/filters.hpp>
#include <chrono>
#include <iostream>
#include <random>
namespace apexcloud {
template<typename S> PointCloud<S> baseline_voxel_downsample(const PointCloud<S>&c,double leaf){
 detail::positive_finite(leaf,"voxel size must be positive and finite");detail::require_finite_cloud(c);
 std::map<detail::VoxelKey,std::vector<std::size_t>> groups;
 for(std::size_t i=0;i<c.size();++i)groups[detail::voxel_key(c.points.col(i),leaf)].push_back(i);
 PointCloud<S> out(groups.size());
 for(const auto& [name,channel]:c.attributes)out.attributes[name].resize(channel.rows(),groups.size());
 std::size_t j=0;
 for(const auto& [key,ids]:groups){
  (void)key;Eigen::Vector3d mean=Eigen::Vector3d::Zero();
  // Incremental mean avoids overflow in a sum of large finite coordinates.
  std::size_t n=0;for(auto i:ids){++n;mean=mean*(1.0-1.0/n)+c.points.col(i).template cast<double>()/static_cast<double>(n);}
  out.points.col(j)=mean.template cast<S>();
  for(const auto& [name,channel]:c.attributes){
   Eigen::VectorXd avg=Eigen::VectorXd::Zero(channel.rows());n=0;
   for(auto i:ids){++n;avg=avg*(1.0-1.0/n)+channel.col(i).template cast<double>()/static_cast<double>(n);}
   out.attributes[name].col(j)=avg.template cast<S>();
  }++j;
 }return out;
}
// Low-cost representative-per-cell variant; first input point wins each cell.
template<typename S> PointCloud<S> baseline_approximate_voxel_downsample(const PointCloud<S>&c,double leaf){
 detail::positive_finite(leaf,"voxel size must be positive and finite");detail::require_finite_cloud(c);
 std::map<detail::VoxelKey,std::size_t> seen;std::vector<std::size_t> ids;
 for(std::size_t i=0;i<c.size();++i)if(seen.emplace(detail::voxel_key(c.points.col(i),leaf),i).second)ids.push_back(i);
 return extract_indices(c,ids);
}
}
volatile double sink=0;
template<class F> double measure(F f){double best=1e9;for(int repeat=0;repeat<4;++repeat){auto a=std::chrono::steady_clock::now();auto out=f();auto b=std::chrono::steady_clock::now();sink=out.points.sum();best=std::min(best,std::chrono::duration<double,std::milli>(b-a).count());}return best;}
int main(){for(auto n:{100000,1000000}){apexcloud::PointCloud<float> c(n);std::mt19937 rng(42);std::uniform_real_distribution<float>d(-50,50);for(int i=0;i<n;++i)for(int a=0;a<3;++a)c.points(a,i)=d(rng);c.attributes["intensity"]=Eigen::Matrix<float,1,Eigen::Dynamic>::Constant(1,n,3);for(auto leaf:{.5,5.}){auto old=apexcloud::baseline_voxel_downsample(c,leaf);auto now=apexcloud::voxel_downsample(c,leaf);if(old.points!=now.points||old.attributes!=now.attributes)return 2;auto a=apexcloud::baseline_approximate_voxel_downsample(c,leaf);auto b=apexcloud::approximate_voxel_downsample(c,leaf);if(a.points!=b.points||a.attributes!=b.attributes)return 3;std::cout<<n<<","<<leaf<<","<<old.size()<<","<<measure([&]{return apexcloud::baseline_voxel_downsample(c,leaf);})<<","<<measure([&]{return apexcloud::voxel_downsample(c,leaf);})<<","<<measure([&]{return apexcloud::baseline_approximate_voxel_downsample(c,leaf);})<<","<<measure([&]{return apexcloud::approximate_voxel_downsample(c,leaf);})<<"\n";}}}
