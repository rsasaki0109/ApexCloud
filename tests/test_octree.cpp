#include <apexcloud/spatial/octree.hpp>
#include <iostream>
#include <random>
#include <stdexcept>
using namespace apexcloud;
static void check(bool ok){if(!ok)throw std::runtime_error("octree check failed");}
template<class F>void invalid(F f){bool ok=false;try{f();}catch(const std::invalid_argument&){ok=true;}check(ok);}
int main(){
 PointCloud<double> cloud(1000);std::mt19937 rng(100);std::uniform_real_distribution<double>d(-10,10);
 for(Eigen::Index j=0;j<cloud.points.size();++j)cloud.points.data()[j]=d(rng);
 cloud.points.col(1)=cloud.points.col(0);Octree tree(cloud,4,32);check(tree.node_count()>1);
 for(int trial=0;trial<100;++trial){Eigen::Vector3d q(d(rng),d(rng),d(rng));std::vector<Neighbor> brute;
  for(std::size_t i=0;i<cloud.size();++i)brute.push_back({i,(cloud.points.col(i)-q).squaredNorm()});
  std::sort(brute.begin(),brute.end(),[](auto a,auto b){return a.squared_distance<b.squared_distance||(a.squared_distance==b.squared_distance&&a.index<b.index);});
  for(auto k:{std::size_t(0),std::size_t(1),std::size_t(19),std::size_t(1200)}){auto hits=tree.knn(q,k);check(hits.size()==std::min(k,cloud.size()));for(std::size_t i=0;i<hits.size();++i)check(hits[i].index==brute[i].index&&std::abs(hits[i].squared_distance-brute[i].squared_distance)<1e-11);}
  auto hits=tree.radius(q,3);std::size_t n=0;for(auto candidate:brute)if(candidate.squared_distance<=9)check(n<hits.size()&&hits[n++].index==candidate.index);check(n==hits.size());
 }
 auto ties=tree.radius(cloud.points.col(0),0);check(ties.size()==2&&ties[0].index==0&&ties[1].index==1);
 auto query=cloud.points.col(0).eval();cloud.points.setZero();check(tree.nearest(query)->index==0);auto copy=tree;check(copy.nearest(query)->index==0);
 PointCloud<float> empty;Octree empty_tree(empty);check(!empty_tree.nearest(Eigen::Vector3f::Zero())&&empty_tree.node_count()==0);
 PointCloud<double> duplicates(1000);Octree duplicates_tree(duplicates,1,256);check(duplicates_tree.node_count()==1&&duplicates_tree.knn(Eigen::Vector3d::Zero(),1000).back().index==999);
 PointCloud<double> corners(8);for(int i=0;i<8;++i)for(int axis=0;axis<3;++axis)corners.points(axis,i)=((i>>axis)&1)?1:-1;Octree corner_tree(corners,1,32);check(corner_tree.node_count()==9);auto boundary=corner_tree.radius(Eigen::Vector3d(2,1,1),1);check(boundary.size()==1&&boundary[0].index==7);check(corner_tree.radius(Eigen::Vector3d::Zero(),1).empty());check(corner_tree.knn(Eigen::Vector3d::Zero(),8)[7].index==7);
 PointCloud<double> extreme(4);extreme.points.setZero();extreme.points.row(0)<<-1e308,1e308,2e200,1e200;Octree extreme_tree(extreme,1,32);check(extreme_tree.nearest(Eigen::Vector3d::Zero())->index==3);auto hits=extreme_tree.radius(Eigen::Vector3d::Zero(),1.5e200);check(hits.size()==1&&hits[0].index==3);
 PointCloud<double> tiny(2);tiny.points.setZero();tiny.points.row(0)<<3e-200,1e-200;Octree tiny_tree(tiny,1,32);check(tiny_tree.nearest(Eigen::Vector3d::Zero())->index==1&&tiny_tree.radius(Eigen::Vector3d::Zero(),1.5e-200).size()==1);
 invalid([&]{Octree bad(cloud,0,32);});invalid([&]{Octree bad(cloud,1,257);});invalid([&]{tree.radius(query,NAN);});invalid([&]{tree.knn(Eigen::Vector3d(INFINITY,0,0),1);});invalid([&]{PointCloud<float> bad(1);bad.points(0,0)=NAN;Octree bad_tree(bad);});
 std::cout<<"octree tests passed\n";
}
