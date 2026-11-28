#include <apexcloud/filters/filters.hpp>
#include <iostream>
#include <stdexcept>
using namespace apexcloud;
static void check(bool ok){if(!ok)throw std::runtime_error("filter check failed");}
template<class F>void invalid(F f){bool yes=false;try{f();}catch(const std::invalid_argument&){yes=true;}check(yes);}
int main(){
 PointCloud<double> c(5);c.points<<0.1,0.9,1.2,-0.1,100, 0,0,0,0,0, 0,0,0,0,0;
 c.attributes["intensity"].resize(1,5);c.attributes["intensity"]<<1,3,5,7,9;
 auto v=voxel_downsample(c,1);check(v.size()==4);check(std::abs(v.points(0,1)-0.5)<1e-12);check(v.attributes.at("intensity")(0,1)==2);
 auto a=approximate_voxel_downsample(c,1);check(a.size()==4&&a.points(0,0)==0.1&&a.attributes.at("intensity")(0,0)==1);
 auto u=stride_sampling(c,2);check(u.size()==3&&u.points(0,1)==1.2&&u.attributes.at("intensity")(0,2)==9);
 auto r=random_sampling(c,3,42);auto r2=random_sampling(c,3,42);check(r.size()==3&&(r.points.array()==r2.points.array()).all());check(random_sampling(c,100).size()==5);
 auto p=pass_through(c,0,0.1,1.2);check(p.size()==3&&p.attributes.at("intensity")(0,2)==5);
 auto b=crop_box(c,Eigen::Vector3d(0,-1,-1),Eigen::Vector3d(1,1,1));check(b.size()==2);
 auto s=statistical_outlier_removal(c,2,1);check(s.size()==4);auto rad=radius_outlier_removal(c,2,2);check(rad.size()==4);
 auto far=farthest_point_sampling(c,3);check(far.size()==3&&far.points(0,1)==100&&far.attributes.at("intensity")(0,1)==9);
 PointCloud<double> duplicate(5);auto fd=farthest_point_sampling(duplicate,5);check(fd.size()==5);
 check(radius_outlier_removal(duplicate,0,4).size()==5);check(statistical_outlier_removal(duplicate,3).size()==5);
 c.points(0,1)=NAN;auto finite=remove_nonfinite(c);check(finite.size()==4&&finite.attributes.at("intensity")(0,1)==5);
 invalid([&]{voxel_downsample(c,1);});invalid([&]{voxel_downsample(finite,0);});invalid([&]{approximate_voxel_downsample(finite,NAN);});
 invalid([&]{stride_sampling(c,0);});invalid([&]{uniform_sampling(c,0);});invalid([&]{uniform_sampling(finite,NAN);});invalid([&]{pass_through(c,3,0,1);});invalid([&]{pass_through(c,0,2,1);});
 invalid([&]{crop_box(c,Eigen::Vector3d::Ones(),Eigen::Vector3d::Zero());});
 invalid([&]{radius_outlier_removal(finite,-1,1);});invalid([&]{statistical_outlier_removal(finite,0);});invalid([&]{statistical_outlier_removal(finite,2,NAN);});
 PointCloud<double> huge(1);huge.points(0,0)=1e300;bool overflow=false;try{voxel_downsample(huge,1);}catch(const std::overflow_error&){overflow=true;}check(overflow);
 PointCloud<double> empty;check(voxel_downsample(empty,1).empty());check(statistical_outlier_removal(empty,1).empty());check(farthest_point_sampling(empty,1).empty());check(radius_outlier_removal(empty,0,0).empty());
 // Cell order differs from insertion order; all attribute components must follow
 // the same grouping. Representative sampling retains first input order.
 PointCloud<double> shuffled(6);
 shuffled.points<<2.25,-0.75,2.75,0.25,-0.25,0.75, 0,0,0,0,0,0, 0,0,0,0,0,0;
 shuffled.attributes["normals"].resize(3,6);
 shuffled.attributes["normals"]<<2,4,6,8,12,16, 10,20,30,40,60,80, 100,200,300,400,600,800;
 shuffled.attributes["zero_component"].resize(0,6);
 auto grouped=voxel_downsample(shuffled,1);
 check(grouped.size()==3&&grouped.points(0,0)==-0.5&&grouped.points(0,1)==0.5&&grouped.points(0,2)==2.5);
 Eigen::Matrix3d expected;expected<<8,12,4,40,60,20,400,600,200;
 check(grouped.attributes.at("normals")==expected);
 check(grouped.attributes.at("zero_component").rows()==0&&grouped.attributes.at("zero_component").cols()==3);
 auto representative=approximate_voxel_downsample(shuffled,1);
 check(representative.points(0,0)==2.25&&representative.points(0,1)==-0.75&&representative.points(0,2)==0.25);
 check(representative.attributes.at("normals").col(2)==shuffled.attributes.at("normals").col(3));
 PointCloud<double> spatial(7);
 spatial.points<<0.1,0.5,0.9,-0.9,-0.5,2.25,2.75, 0.5,0.5,0.5,0.5,0.5,0.5,0.5, 0.5,0.5,0.5,0.5,0.5,0.5,0.5;
 spatial.attributes["ids"].resize(1,7);spatial.attributes["ids"]<<0,1,2,3,4,5,6;
 auto sampled=uniform_sampling(spatial,1);
 check(sampled.size()==3&&sampled.points(0,0)==0.5&&sampled.points(0,1)==-0.5&&sampled.points(0,2)==2.25);
 check(sampled.attributes.at("ids")(0,0)==1&&sampled.attributes.at("ids")(0,1)==4&&sampled.attributes.at("ids")(0,2)==5);
 check(uniform_sampling(empty,1).empty());
 PointCloud<double> extreme(2);extreme.points<<1e308,1.5e308,0,0,0,0;
 check(uniform_sampling(extreme,1e308).size()==1&&uniform_sampling(extreme,1e308).points(0,0)==1.5e308);
 PointCloud<float> f(2);f.points<<0,1,0,0,0,0;check(voxel_downsample(f,2).size()==1);
 std::cout<<"filter tests passed\n";
}
