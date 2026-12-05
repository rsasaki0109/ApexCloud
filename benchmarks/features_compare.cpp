// SPDX-License-Identifier: MIT
// Optional PCL comparison (benchmark-only dependency) of normals, statistical and
// radius outlier removal and FPFH on a real scan.
//
// - Normals: k = 20 nearest neighbours including the point, oriented towards the
//   sensor origin (PCL's default viewpoint). Agreement: per-point angle between
//   the two normals and the curvature difference.
// - Statistical outlier removal: k = 20, multiplier 1. Radius outlier removal:
//   0.5 m, at least 5 other points. Agreement: kept-point sets compared by
//   original index (an index channel survives ApexCloud's selection).
// - FPFH: on the scan voxel-downsampled at 0.5 m, radius 1.25 m, both libraries
//   fed exactly the same normals (ApexCloud's, rounded to float as PCL stores them). Agreement: per-point
//   L1 distance between the 33-bin histograms (each has total mass 300).
// Coordinates are identical doubles for ApexCloud and floats for PCL (the PLY is
// float32, so no rounding enters). Timings are medians over --repeats runs after
// one warmup, single thread and four threads (PCL's OMP variants).
// --scale S multiplies every length (outlier radius, voxel and FPFH radius) for
// clouds of another size; operation names keep the LiDAR-scale labels.
#include <apexcloud/features/fpfh.hpp>
#include <apexcloud/features/normals.hpp>
#include <apexcloud/filters/filters.hpp>
#include <apexcloud/io/io.hpp>
#include <pcl/point_types.h>
#include <pcl/features/normal_3d.h>
#include <pcl/features/normal_3d_omp.h>
#include <pcl/features/fpfh.h>
#include <pcl/features/fpfh_omp.h>
#include <pcl/filters/statistical_outlier_removal.h>
#include <pcl/filters/radius_outlier_removal.h>
#include <pcl/search/kdtree.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <iomanip>
#include <iostream>
#include <set>
#include <string>
#include <vector>

namespace {
using Cloud=apexcloud::PointCloud<double>;
using Clock=std::chrono::steady_clock;
void require(bool yes,const std::string& reason){if(!yes)throw std::runtime_error(reason);}
std::size_t repeats=5;
void timed(const std::string& label,const std::string& op,const std::string& impl,std::size_t threads,const std::function<void()>& fn){
  fn();std::vector<double> ms;
  for(std::size_t r=0;r<repeats;++r){const auto a=Clock::now();fn();ms.push_back(std::chrono::duration<double,std::milli>(Clock::now()-a).count());}
  std::sort(ms.begin(),ms.end());
  std::cout<<"time,"<<label<<','<<op<<','<<impl<<','<<threads<<','<<ms[ms.size()/2]<<','<<ms.front()<<','<<ms.back()<<"\n";
}
void metric(const std::string& label,const std::string& op,const std::string& name,double value){
  std::cout<<"agreement,"<<label<<','<<op<<','<<name<<','<<value<<",,\n";
}
double quantile(std::vector<double> v,double q){std::sort(v.begin(),v.end());return v[static_cast<std::size_t>(q*(v.size()-1))];}
pcl::PointCloud<pcl::PointXYZ>::Ptr to_pcl(const Cloud& c){
  pcl::PointCloud<pcl::PointXYZ>::Ptr p(new pcl::PointCloud<pcl::PointXYZ>);p->resize(c.size());
  for(std::size_t i=0;i<c.size();++i){const auto q=c.points.col(static_cast<Eigen::Index>(i));(*p)[i].x=float(q.x());(*p)[i].y=float(q.y());(*p)[i].z=float(q.z());}
  return p;
}
std::vector<std::size_t> kept_indices(const apexcloud::PointCloud<double>& out){
  const auto& ch=out.attributes.at("index");std::vector<std::size_t> ids(out.size());
  for(std::size_t i=0;i<out.size();++i)ids[i]=static_cast<std::size_t>(ch(0,static_cast<Eigen::Index>(i)));
  return ids;
}
void compare_sets(const std::string& label,const std::string& op,std::vector<std::size_t> a,std::vector<int> b){
  std::sort(a.begin(),a.end());std::set<std::size_t> bs(b.begin(),b.end());std::size_t common=0;
  for(auto x:a)common+=bs.count(x);
  metric(label,op,"apexcloud_kept",double(a.size()));metric(label,op,"pcl_kept",double(b.size()));
  metric(label,op,"symmetric_difference",double(a.size()+b.size()-2*common));
}
} // namespace

int main(int argc,char** argv){try{
  std::string input,label="scan";double scale=1.0;
  for(int i=1;i<argc;++i){const std::string a=argv[i];require(i+1<argc,"missing value");const std::string v=argv[++i];
    if(a=="--input")input=v;else if(a=="--label")label=v;else if(a=="--repeats")repeats=std::stoull(v);else if(a=="--scale")scale=std::stod(v);else throw std::runtime_error("unknown option "+a);}
  require(!input.empty()&&repeats>0,"--input is required");
  const auto scan=apexcloud::read_ply<double>(input);Cloud cloud(scan.size());cloud.points=scan.points;
  cloud.attributes["index"].resize(1,static_cast<Eigen::Index>(cloud.size()));
  for(std::size_t i=0;i<cloud.size();++i)cloud.attributes["index"](0,static_cast<Eigen::Index>(i))=double(i);
  const auto pc=to_pcl(cloud);
  require(std::isfinite(scale)&&scale>0,"--scale must be positive");
  std::cout<<std::setprecision(10)<<"# points="<<cloud.size()<<"; warmups=1; repeats="<<repeats<<"; length scale="<<scale<<"\n";
  std::cout<<"kind,dataset,operation,implementation_or_metric,threads_or_value,median_ms,min_ms,max_ms\n";
  const Eigen::Vector3d origin=Eigen::Vector3d::Zero();
  // Normals.
  apexcloud::NormalEstimation an;pcl::PointCloud<pcl::Normal> pn;
  for(std::size_t t:{1,4})timed(label,"normals_k20","apexcloud",t,[&]{an=apexcloud::estimate_normals(cloud,20,origin,t);});
  timed(label,"normals_k20","pcl",1,[&]{pcl::NormalEstimation<pcl::PointXYZ,pcl::Normal> ne;ne.setInputCloud(pc);
    ne.setSearchMethod(pcl::search::KdTree<pcl::PointXYZ>::Ptr(new pcl::search::KdTree<pcl::PointXYZ>));ne.setKSearch(20);ne.compute(pn);});
  timed(label,"normals_k20","pcl_omp",4,[&]{pcl::NormalEstimationOMP<pcl::PointXYZ,pcl::Normal> ne(4);ne.setInputCloud(pc);
    ne.setSearchMethod(pcl::search::KdTree<pcl::PointXYZ>::Ptr(new pcl::search::KdTree<pcl::PointXYZ>));ne.setKSearch(20);ne.compute(pn);});
  {
    std::vector<double> angles,curv;std::size_t both=0,only_one=0,opposite=0;
    for(std::size_t i=0;i<cloud.size();++i){
      const auto& q=pn[i];const bool pv=std::isfinite(q.normal_x)&&std::isfinite(q.normal_y)&&std::isfinite(q.normal_z);
      if(an.valid[i]!=pv){++only_one;continue;}
      if(!pv)continue;
      ++both;const Eigen::Vector3d a=an.normals.col(static_cast<Eigen::Index>(i)),b(q.normal_x,q.normal_y,q.normal_z);
      const double d=a.dot(b.normalized());if(d<0)++opposite;
      angles.push_back(std::acos(std::min(1.0,std::abs(d))));curv.push_back(std::abs(an.curvature[static_cast<Eigen::Index>(i)]-q.curvature));
    }
    metric(label,"normals_k20","both_valid",double(both));metric(label,"normals_k20","validity_mismatch",double(only_one));
    metric(label,"normals_k20","opposite_orientation",double(opposite));
    metric(label,"normals_k20","median_angle_rad",quantile(angles,0.5));metric(label,"normals_k20","p99_angle_rad",quantile(angles,0.99));
    metric(label,"normals_k20","max_angle_rad",quantile(angles,1.0));metric(label,"normals_k20","p99_curvature_abs_diff",quantile(curv,0.99));
  }
  // Statistical outlier removal.
  {
    Cloud kept;std::vector<int> pk;
    for(std::size_t t:{1,4})timed(label,"sor_k20_m1","apexcloud",t,[&]{kept=apexcloud::statistical_outlier_removal(cloud,20,1.0,t);});
    timed(label,"sor_k20_m1","pcl",1,[&]{pcl::StatisticalOutlierRemoval<pcl::PointXYZ> f;f.setInputCloud(pc);f.setMeanK(20);f.setStddevMulThresh(1.0);f.filter(pk);});
    compare_sets(label,"sor_k20_m1",kept_indices(kept),pk);
  }
  // Radius outlier removal.
  {
    Cloud kept;std::vector<int> pk;
    for(std::size_t t:{1,4})timed(label,"ror_r0.5_n5","apexcloud",t,[&]{kept=apexcloud::radius_outlier_removal(cloud,0.5*scale,5,t);});
    timed(label,"ror_r0.5_n5","pcl",1,[&]{pcl::RadiusOutlierRemoval<pcl::PointXYZ> f;f.setInputCloud(pc);f.setRadiusSearch(0.5*scale);f.setMinNeighborsInRadius(5);f.filter(pk);});
    compare_sets(label,"ror_r0.5_n5",kept_indices(kept),pk);
  }
  // FPFH on a 0.5 m voxel cloud with shared normals.
  {
    Cloud xyz(cloud.size());xyz.points=cloud.points;const auto down=apexcloud::voxel_downsample(xyz,0.5*scale);
    auto dn=apexcloud::estimate_normals(down,20,origin,4);
    // Both libraries get exactly the same normals: float values, as PCL stores them.
    dn.normals=dn.normals.cast<float>().cast<double>();
    const auto dp=to_pcl(down);pcl::PointCloud<pcl::Normal>::Ptr normals(new pcl::PointCloud<pcl::Normal>);normals->resize(down.size());
    for(std::size_t i=0;i<down.size();++i){const auto n=dn.normals.col(static_cast<Eigen::Index>(i));(*normals)[i].normal_x=float(n.x());(*normals)[i].normal_y=float(n.y());(*normals)[i].normal_z=float(n.z());}
    std::cout<<"# fpfh: voxel "<<0.5*scale<<" -> "<<down.size()<<" points, radius "<<1.25*scale<<"\n";
    apexcloud::FPFHResult af;pcl::PointCloud<pcl::FPFHSignature33> pf;
    for(std::size_t t:{1,4})timed(label,"fpfh_r1.25","apexcloud",t,[&]{af=apexcloud::compute_fpfh(down,dn.normals,1.25*scale,t);});
    // PCL is given only points with valid normals, as ApexCloud excludes the rest.
    pcl::IndicesPtr valid(new std::vector<int>);
    for(std::size_t i=0;i<down.size();++i)if(dn.valid[i])valid->push_back(int(i));
    pcl::PointCloud<pcl::PointXYZ>::Ptr vp(new pcl::PointCloud<pcl::PointXYZ>);pcl::PointCloud<pcl::Normal>::Ptr vn(new pcl::PointCloud<pcl::Normal>);
    for(int i:*valid){vp->push_back((*dp)[i]);vn->push_back((*normals)[i]);}
    timed(label,"fpfh_r1.25","pcl",1,[&]{pcl::FPFHEstimation<pcl::PointXYZ,pcl::Normal,pcl::FPFHSignature33> f;f.setInputCloud(vp);f.setInputNormals(vn);
      f.setSearchMethod(pcl::search::KdTree<pcl::PointXYZ>::Ptr(new pcl::search::KdTree<pcl::PointXYZ>));f.setRadiusSearch(1.25*scale);f.compute(pf);});
    timed(label,"fpfh_r1.25","pcl_omp",4,[&]{pcl::FPFHEstimationOMP<pcl::PointXYZ,pcl::Normal,pcl::FPFHSignature33> f(4);f.setInputCloud(vp);f.setInputNormals(vn);
      f.setSearchMethod(pcl::search::KdTree<pcl::PointXYZ>::Ptr(new pcl::search::KdTree<pcl::PointXYZ>));f.setRadiusSearch(1.25*scale);f.compute(pf);});
    std::vector<double> l1,sparse;apexcloud::KDTree<double> dtree(down);const double fr=1.25*scale;
    for(std::size_t j=0;j<valid->size();++j){
      const auto i=static_cast<std::size_t>((*valid)[j]);require(af.valid[i],"FPFH validity differs");double s=0;
      for(int b=0;b<33;++b)s+=std::abs(af.histograms(b,static_cast<Eigen::Index>(i))-double(pf[j].histogram[b]));
      l1.push_back(s);if(s>10)sparse.push_back(double(dtree.radius_count(down.points.col(static_cast<Eigen::Index>(i)),fr)));
    }
    metric(label,"fpfh_r1.25","points",double(l1.size()));
    metric(label,"fpfh_r1.25","median_l1",quantile(l1,0.5));metric(label,"fpfh_r1.25","p90_l1",quantile(l1,0.9));
    metric(label,"fpfh_r1.25","p99_l1",quantile(l1,0.99));metric(label,"fpfh_r1.25","max_l1",quantile(l1,1.0));
    std::vector<double> all;for(int i:*valid)all.push_back(double(dtree.radius_count(down.points.col(i),fr)));
    metric(label,"fpfh_r1.25","median_neighbours_all",quantile(all,0.5));
    metric(label,"fpfh_r1.25","points_l1_over_10",double(sparse.size()));
    if(!sparse.empty())metric(label,"fpfh_r1.25","median_neighbours_l1_over_10",quantile(sparse,0.5));
    metric(label,"fpfh_r1.25","fraction_l1_below_0.1",double(std::count_if(l1.begin(),l1.end(),[](double x){return x<0.1;}))/double(l1.size()));
  }
  return 0;
}catch(const std::exception& e){std::cerr<<"features comparison failed: "<<e.what()<<'\n';return 1;}}
