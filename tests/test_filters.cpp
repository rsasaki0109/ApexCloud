#include <string>
#include <set>
#include <apexcloud/filters/filters.hpp>
#include <iostream>
#include <map>
#include <random>
#include <stdexcept>
using namespace apexcloud;
static void check(bool ok,int line=__builtin_LINE()){if(!ok)throw std::runtime_error("filter check failed at line "+std::to_string(line));}
template<class F>void invalid(F f){bool yes=false;try{f();}catch(const std::invalid_argument&){yes=true;}check(yes);}
// The documented mean: input-order sum / count clamped to the value range, or an
// incremental mean when the sum overflows.
inline double reference_mean(const std::vector<double>& v){
 double sum=0,low=v[0],high=v[0];for(double x:v){sum+=x;low=std::min(low,x);high=std::max(high,x);}
 double m=sum/static_cast<double>(v.size());
 if(!std::isfinite(m)){m=0;std::size_t n=0;for(double x:v){++n;m=m*(1.0-1.0/static_cast<double>(n))+x/static_cast<double>(n);}}
 return std::clamp(m,low,high);
}
// Independent grouping oracle: a sorted map and original input IDs.
template<typename S> void check_voxel_reference(const PointCloud<S>& cloud,double leaf){
 std::map<std::array<std::int64_t,3>,std::vector<std::size_t>> groups;
 for(std::size_t i=0;i<cloud.size();++i){
  std::array<std::int64_t,3> key{};
  for(int d=0;d<3;++d)key[d]=static_cast<std::int64_t>(std::floor(static_cast<long double>(cloud.points(d,i))/static_cast<long double>(leaf)));
  groups[key].push_back(i);
 }
 const auto actual=voxel_downsample(cloud,leaf);check(actual.size()==groups.size());
 // Identical for any thread count.
 for(std::size_t threads:{std::size_t(2),std::size_t(3),std::size_t(0)}){
  const auto other=voxel_downsample(cloud,leaf,threads);check(other.points==actual.points);
  for(const auto& [name,channel]:actual.attributes)check(other.attributes.at(name)==channel);
 }
 std::size_t cell=0;
 auto values=[](const auto& m,Eigen::Index row,const std::vector<std::size_t>& ids){
  std::vector<double> v;for(auto id:ids)v.push_back(static_cast<double>(m(row,static_cast<Eigen::Index>(id))));return v;};
 for(const auto& [key,ids]:groups){
  (void)key;
  for(Eigen::Index d=0;d<3;++d)check(actual.points(d,static_cast<Eigen::Index>(cell))==static_cast<S>(reference_mean(values(cloud.points,d,ids))));
  for(const auto& [name,channel]:cloud.attributes)for(Eigen::Index r=0;r<channel.rows();++r)
   check(actual.attributes.at(name)(r,static_cast<Eigen::Index>(cell))==static_cast<S>(reference_mean(values(channel,r,ids))));
  ++cell;
 }
 for(const auto& [name,channel]:cloud.attributes)check(actual.attributes.at(name).rows()==channel.rows()&&actual.attributes.at(name).cols()==static_cast<Eigen::Index>(actual.size()));
}
template<typename S> void voxel_properties(){
 PointCloud<S> cloud(4096);std::mt19937 rng(812);std::uniform_real_distribution<double> random(-15,15);
 cloud.attributes["five"].resize(5,cloud.size());cloud.attributes["zero"].resize(0,cloud.size());
 for(std::size_t i=0;i<cloud.size();++i){for(int d=0;d<3;++d)cloud.points(d,i)=static_cast<S>(random(rng));for(int d=0;d<5;++d)cloud.attributes["five"](d,i)=static_cast<S>(random(rng));}
 for(double leaf:{0.125,1.0,100.0})check_voxel_reference(cloud,leaf);
 // Spreads whose key volume needs 64-bit records (1e4 / 0.1) or the signed
 // fallback key (1e9 / 0.01 exceeds 2^64 cells).
 for(double spread:{1e4,1e9}){
  PointCloud<S> wide=cloud;
  for(std::size_t i=0;i<wide.size();i+=7)wide.points.col(static_cast<Eigen::Index>(i))*=static_cast<S>(spread/15);
  check_voxel_reference(wide,spread==1e4?0.1:0.01);
 }
 PointCloud<S> empty;empty.attributes["five"].resize(5,0);check_voxel_reference(empty,1);
}
int main(){
 voxel_properties<float>();voxel_properties<double>();
 // All coordinates are exactly representable. Cover spans exceeding INT64_MAX
 // across zero, product overflow, exactly 2^64 cells, and compact huge keys.
 PointCloud<double> boundaries(6);
 const double two32=std::ldexp(1.0,32),two62=std::ldexp(1.0,62);
 boundaries.points<<-two62,two62,-two62,two62,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0;
 check_voxel_reference(boundaries,1);
 boundaries.points<<0,two32-1,0,two32-1,1,1, 0,two32-1,two32-1,0,1,1, 0,0,0,0,0,0;
 check_voxel_reference(boundaries,1); // (2^32)^2 = 2^64: wide fallback.
 boundaries.points.row(2)=boundaries.points.row(1);check_voxel_reference(boundaries,1); // product exceeds 2^64.
 boundaries.points.setConstant(two62);boundaries.points(0,1)=two62+1024;check_voxel_reference(boundaries,1);
 boundaries.points.setZero();boundaries.points(0,0)=-std::ldexp(1.0,63);boundaries.points(0,1)=std::nextafter(std::ldexp(1.0,63),0.0);check_voxel_reference(boundaries,1);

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
 // A cell whose coordinate sum overflows falls back to the incremental mean.
 {PointCloud<double> big(2);big.points<<1.5e308,1.7e308,0,0,0,0;const auto m=voxel_downsample(big,1e308);
  check(m.size()==1&&std::isfinite(m.points(0,0))&&std::abs(m.points(0,0)/1.6e308-1)<1e-15);check_voxel_reference(big,1e308);}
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
 // voxel_key's double fast path must equal the long-double reference floor on
 // exact multiples, their neighbours, negatives, inexact leaves and huge values.
 {
  auto reference=[](double x,double leaf){return static_cast<std::int64_t>(std::floor(static_cast<long double>(x)/static_cast<long double>(leaf)));};
  std::mt19937_64 key_rng(99);std::uniform_int_distribution<int> step(-4000,4000);
  for(double leaf:{0.5,0.1,0.3,1.0/3.0,2.0,1e-7,7.25,1e5}){
   std::vector<double> xs{0.0,-0.0};
   for(int i=0;i<2000;++i){const double base=step(key_rng)*leaf;xs.push_back(base);xs.push_back(std::nextafter(base,1e300));xs.push_back(std::nextafter(base,-1e300));}
   for(double big:{0x1p51,0x1p52,0x1p53,0x1p60})for(double sign:{1.0,-1.0}){const double x=sign*big*leaf;xs.push_back(x);xs.push_back(std::nextafter(x,0.0));xs.push_back(std::nextafter(x,1e300*sign));}
   for(double x:xs){
    const Eigen::Vector3d p(x,-x,x*0.5);
    const auto key=apexcloud::detail::voxel_key(p,leaf);
    if(key[0]!=reference(x,leaf)||key[1]!=reference(-x,leaf)||key[2]!=reference(x*0.5,leaf))throw std::runtime_error("voxel_key fast path mismatch");
   }
  }
 }
 // Centroids stay inside their cells: identical far-field points exactly on a
 // cell boundary used to round one ulp outside it via the incremental mean.
 {
  for(double base:{147458.0,1179648.0,-147458.5}){
   for(std::size_t copies:{3,7,11,1000}){
    apexcloud::PointCloud<double> boundary(copies+2);
    for(std::size_t i=0;i<copies;++i)boundary.points.col(i)=Eigen::Vector3d(base,0.5,-1.0);
    boundary.points.col(copies)=Eigen::Vector3d(base+0.25,0.75,-0.75);boundary.points.col(copies+1)=Eigen::Vector3d(base+3,0,0);
    boundary.attributes["intensity"]=Eigen::MatrixXd::Constant(1,copies+2,7.1);
    boundary.attributes["rgb"]=Eigen::MatrixXd::Constant(3,copies+2,0.3);
    for(double leaf:{0.5,2.0}){
     const auto out=apexcloud::voxel_downsample(boundary,leaf);
     std::set<apexcloud::detail::VoxelKey> occupied;
     for(Eigen::Index i=0;i<boundary.points.cols();++i)occupied.insert(apexcloud::detail::voxel_key(boundary.points.col(i),leaf));
     if(occupied.size()!=out.size())throw std::runtime_error("boundary centroid cell count");
     for(Eigen::Index j=0;j<out.points.cols();++j)
      if(!occupied.count(apexcloud::detail::voxel_key(out.points.col(j),leaf)))throw std::runtime_error("centroid left its voxel");
     // Constant attributes must average to exactly the constant.
     if((out.attributes.at("intensity").array()!=7.1).any()||(out.attributes.at("rgb").array()!=0.3).any())
      throw std::runtime_error("constant attribute mean drifted");
    }
   }
  }
 }
 // Outlier filters against brute-force oracles, and identical output for any
 // thread count on a cloud large enough for threaded construction.
 {
  std::mt19937_64 rng(77);std::uniform_real_distribution<double> u(-3,3);
  PointCloud<double> small(1500);for(std::size_t i=0;i<small.size();++i)small.points.col(i)<<u(rng),u(rng),u(rng)*(i%3?0.1:1.0);
  small.attributes["id"].resize(1,small.size());for(std::size_t i=0;i<small.size();++i)small.attributes["id"](0,i)=double(i);
  auto ids=[](const PointCloud<double>& c){std::vector<std::size_t> v;for(std::size_t i=0;i<c.size();++i)v.push_back(std::size_t(c.attributes.at("id")(0,i)));return v;};
  for(double r:{0.2,0.5}){for(std::size_t m:{std::size_t(0),std::size_t(3),std::size_t(10)}){
   std::vector<std::size_t> expect;
   for(std::size_t i=0;i<small.size();++i){std::size_t n=0;for(std::size_t j=0;j<small.size();++j)n+=j!=i&&(small.points.col(i)-small.points.col(j)).squaredNorm()<=r*r;if(n>=m)expect.push_back(i);}
   check(ids(radius_outlier_removal(small,r,m))==expect&&ids(radius_outlier_removal(small,r,m,3))==expect);
  }}
  {
   const std::size_t k=8;std::vector<double> means(small.size());
   for(std::size_t i=0;i<small.size();++i){std::vector<double> d;for(std::size_t j=0;j<small.size();++j)if(j!=i)d.push_back((small.points.col(i)-small.points.col(j)).norm());
    std::sort(d.begin(),d.end());double s=0;for(std::size_t t=0;t<k;++t)s+=d[t];means[i]=s/k;}
   double mean=0;for(double d:means)mean+=d/small.size();double var=0;for(double d:means)var+=(d-mean)*(d-mean)/small.size();
   std::vector<std::size_t> expect;for(std::size_t i=0;i<small.size();++i)if(means[i]<=mean+0.5*std::sqrt(var)+1e-12*mean)expect.push_back(i);
   const auto got=ids(statistical_outlier_removal(small,k,0.5));
   std::set<std::size_t> a(got.begin(),got.end()),b(expect.begin(),expect.end());std::size_t diff=0;
   for(auto x:a)diff+=!b.count(x);
   for(auto x:b)diff+=!a.count(x);
   check(diff<=2);  // only points within rounding of the threshold may differ
  }
  PointCloud<double> big(70000);for(std::size_t i=0;i<big.size();++i)big.points.col(i)<<u(rng)*10,u(rng)*10,u(rng);
  const auto r1=radius_outlier_removal(big,0.4,4,1),r4=radius_outlier_removal(big,0.4,4,4),r0=radius_outlier_removal(big,0.4,4,0);
  check(r1.points==r4.points&&r1.points==r0.points);
  const auto s1=statistical_outlier_removal(big,12,1.0,1),s4=statistical_outlier_removal(big,12,1.0,4);
  check(s1.points==s4.points);
 }
 std::cout<<"filter tests passed\n";
}
