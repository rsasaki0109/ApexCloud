#include <apexcloud/spatial/grid.hpp>
#include <iostream>
#include <random>
#include <stdexcept>
using namespace apexcloud;
static void check(bool value){if(!value)throw std::runtime_error("grid check failed");}
template<class Exception,class F>void throws(F f){bool ok=false;try{f();}catch(const Exception&){ok=true;}check(ok);}
int main(){
 auto p=[](double x,double y=0,double z=0){return Eigen::Vector3d(x,y,z);};
 VoxelHashMap<int> map(1);check(map.insert_or_assign(p(-0.1),4));check(!map.insert_or_assign(p(-0.9),6));check(map.size()==1&&*map.find(p(-0.5))==6);check(!map.find(p(0)));check(map.coordinate(p(-1.1))[0]==-2);check(map.erase(p(-0.1))&&!map.erase(p(-0.1)));map.clear();check(map.empty());
 HierarchicalSparseVoxelGrid<int> hierarchy(1);check(hierarchy.insert_or_assign(p(0),1));hierarchy.insert_or_assign(p(7,7,7),2);check(hierarchy.block_count()==1);hierarchy.insert_or_assign(p(8),3);hierarchy.insert_or_assign(p(-0.01),4);hierarchy.insert_or_assign(p(-8),5);check(hierarchy.block_count()==3&&hierarchy.size()==5);check(*hierarchy.find(p(-0.1))==4);check(*hierarchy.find(p(-8))==5);check(!hierarchy.insert_or_assign(p(-8),9));check(*hierarchy.find(p(-8))==9);check(hierarchy.erase(p(-8)));check(hierarchy.block_count()==3);check(hierarchy.erase(p(-0.1)));check(hierarchy.block_count()==2);hierarchy.clear();check(hierarchy.empty()&&hierarchy.block_count()==0);
 struct NonDefault{int x;explicit NonDefault(int v):x(v){}};HierarchicalSparseVoxelGrid<NonDefault> custom(1);custom.insert_or_assign(p(0),NonDefault(3));check(custom.find(p(0))->x==3);
 SpatialHashGrid<double> grid(0.5);std::mt19937 rng(53);std::uniform_real_distribution<double> d(-3,3);std::map<std::size_t,Eigen::Vector3d> expected;
 for(int n=0;n<500;++n){Eigen::Vector3d v(d(rng),d(rng),d(rng));auto id=grid.insert(v);expected.emplace(id,v);}
 for(int n=0;n<100;++n){auto id=static_cast<std::size_t>(n);Eigen::Vector3d v(d(rng),d(rng),d(rng));check(grid.update(id,v));expected[id]=v;}
 for(int n=100;n<200;++n){check(grid.erase(n));expected.erase(n);}check(!grid.erase(100)&&!grid.update(100,p(0))&&grid.find(100)==nullptr);check(grid.size()==400);
 for(int n=0;n<100;++n){Eigen::Vector3d q(d(rng),d(rng),d(rng));double radius=n%2?0.3:3;
  std::vector<Neighbor> brute;for(const auto&[id,v]:expected){auto d2=(v-q).squaredNorm();if(d2<=radius*radius)brute.push_back({id,d2});}
  std::sort(brute.begin(),brute.end(),[](const auto&a,const auto&b){return a.squared_distance<b.squared_distance||(a.squared_distance==b.squared_distance&&a.index<b.index);});
  const auto actual=grid.radius(q,radius);check(actual.size()==brute.size());for(std::size_t j=0;j<brute.size();++j)check(actual[j].index==brute[j].index&&std::abs(actual[j].squared_distance-brute[j].squared_distance)<1e-12);
 }
 auto first=grid.insert(p(0)),second=grid.insert(p(0));auto zero=grid.radius(p(0),0);check(zero.size()==2&&zero[0].index==first&&zero[1].index==second);check(grid.radius(p(0),1e300).size()==grid.size());
 grid.clear();check(grid.empty());check(grid.insert(p(0))>second);
 throws<std::invalid_argument>([&]{VoxelHashMap<int> bad(0);});throws<std::invalid_argument>([&]{SpatialHashGrid<double> bad(NAN);});throws<std::invalid_argument>([&]{grid.insert(p(NAN));});throws<std::overflow_error>([&]{map.insert_or_assign(p(1e100),1);});throws<std::overflow_error>([&]{hierarchy.find(p(1e100));});throws<std::invalid_argument>([&]{grid.radius(p(0),-1);});throws<std::invalid_argument>([&]{grid.radius(p(INFINITY),1);});
 SpatialHashGrid<double> extremes(1e300);extremes.insert(p(1e308));auto near=extremes.insert(p(1e200));extremes.insert(p(2e200));auto large=extremes.radius(p(0),1.5e200);check(large.size()==1&&large[0].index==near);check(extremes.radius(p(-1e308),5e307).empty());
 std::cout<<"grid tests passed\n";
}
