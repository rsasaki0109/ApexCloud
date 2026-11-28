// SPDX-License-Identifier: MIT
#include <apexcloud/apexcloud.hpp>
#include <chrono>
#include <iomanip>
#include <iostream>
#include <random>
#include <set>
#include <sstream>
#include <cstdlib>
#ifdef APEXCLOUD_BENCHMARK_PCL
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/passthrough.h>
#include <pcl/kdtree/kdtree_flann.h>
#endif
using Clock=std::chrono::steady_clock;
volatile double benchmark_sink=0;
std::size_t benchmark_input_n=0;
std::set<std::string> verified_pairs;
std::vector<std::pair<std::string,std::string>> measured_rows;
static double checksum(const apexcloud::PointCloud<float>& c) {
  return c.points.template cast<double>().sum()+static_cast<double>(c.size());
}
template<class F>void measure(const char*algorithm,const std::string&distribution,
  std::size_t n,std::size_t threads,F fn,std::size_t repeats=5) {
  if(std::getenv("APEXCLOUD_VALIDATE_ONLY"))return;
  double check=fn();benchmark_sink=check; // one warmup
  std::vector<double> elapsed;elapsed.reserve(repeats);
  for(std::size_t j=0;j<repeats;++j) {
    auto start=Clock::now();const double value=fn();auto finish=Clock::now();
    if(!std::isfinite(value) || std::abs(value-check)>1e-8*std::max(1.0,std::abs(check)))
      throw std::runtime_error("nonfinite or nondeterministic benchmark result");
    benchmark_sink=value;
    elapsed.push_back(std::chrono::duration<double,std::nano>(finish-start).count());
  }
  std::sort(elapsed.begin(),elapsed.end());
  std::ostringstream row;row<<std::setprecision(17)<<algorithm<<','<<distribution<<','<<n<<','<<benchmark_input_n<<','<<threads<<','<<elapsed[repeats/2]<<','
    <<elapsed.front()<<','<<elapsed.back()<<','<<check<<','<<1e9*double(n)/elapsed[repeats/2];
  measured_rows.emplace_back(algorithm,row.str());
}
int main(int argc,char**argv) {
 try {
  const std::size_t n=argc>1?std::stoull(argv[1]):100000;
  const std::string distribution=argc>2?argv[2]:"uniform";
  const std::size_t threads=argc>3?std::stoull(argv[3]):1;
  apexcloud::PointCloud<float> cloud;
  if(distribution=="pcd") {
    if(argc<5)throw std::invalid_argument("pcd distribution requires path");
    cloud=apexcloud::remove_nonfinite(apexcloud::read_pcd(argv[4]));
  } else {
    cloud.resize(n);
    std::mt19937_64 random(42);std::uniform_real_distribution<float> u(-50,50);
    std::normal_distribution<float> normal(0,0.3f);
    if(distribution!="uniform" && distribution!="clustered" && distribution!="sparse" && distribution!="skewed")
      throw std::invalid_argument("distribution: uniform/clustered/sparse/skewed/pcd");
    for(std::size_t i=0;i<n;++i) {
      for(int d=0;d<3;++d) {
        float value=u(random);
        if(distribution=="clustered")value=normal(random)+float(i%8)*8;
        if(distribution=="sparse")value*=100;
        if(distribution=="skewed")value=d==2?normal(random)*0.01f:value;
        cloud.points(d,static_cast<Eigen::Index>(i))=value;
      }
    }
  }
  std::cout<<std::setprecision(17)<<"algorithm,distribution,n,input_n,threads,median_ns,min_ns,max_ns,checksum,points_per_second,equivalence_verified\n";
  const auto count=cloud.size();benchmark_input_n=count;
#ifdef APEXCLOUD_BENCHMARK_PCL
  verified_pairs.insert("pass_through");verified_pairs.insert("pcl_pass_through");
  if(count>0) {
    const auto b=apexcloud::bounding_box(cloud);long double extent=1;
    for(int d=0;d<3;++d)extent*=std::floor(double(b->max[d])*2)-std::floor(double(b->min[d])*2)+1;
    if(extent<=std::numeric_limits<std::int32_t>::max()) {
      verified_pairs.insert("voxel_downsample");verified_pairs.insert("pcl_voxel_downsample");
    }
  }
#endif
  if(count==0)throw std::invalid_argument("benchmark requires points");
  measure("centroid",distribution,count,1,[&]{return apexcloud::centroid(cloud).sum();});
  measure("covariance",distribution,count,1,[&]{return apexcloud::covariance(cloud).sum();});
  measure("pass_through",distribution,count,1,[&]{return checksum(apexcloud::pass_through(cloud,2,-1,1));});
  measure("voxel_downsample",distribution,count,1,[&]{return checksum(apexcloud::voxel_downsample(cloud,0.5));});
  measure("kdtree_build",distribution,count,1,[&]{apexcloud::KDTree tree(cloud);return static_cast<double>(tree.size());});
  apexcloud::KDTree tree(cloud);
  const auto queries=std::min<std::size_t>(1000,count);
  // Explicit brute-force oracle for first eight queries. Build is outside query timing.
  for(std::size_t i=0;i<std::min<std::size_t>(8,queries);++i) {
    Eigen::Vector3d q=cloud.points.col(static_cast<Eigen::Index>(i)).cast<double>()+Eigen::Vector3d(0.01,0.02,0.03);
    auto nearest=tree.nearest(q);
    double best=std::numeric_limits<double>::infinity();
    for(Eigen::Index j=0;j<cloud.points.cols();++j)best=std::min(best,(q-cloud.points.col(j).cast<double>()).squaredNorm());
    if(!nearest || std::abs(nearest->squared_distance-best)>1e-10)throw std::runtime_error("KD query oracle failed");
  }
  // Query rows use n=number of queries so throughput means queries/second.
  measure("knn10_queries",distribution,queries,threads,[&]{
    std::vector<double> sums(queries);
    apexcloud::parallel_for(queries,[&](std::size_t i){
      auto hits=tree.knn(cloud.points.col(static_cast<Eigen::Index>(i)),10);
      double total=0;for(auto hit:hits)total+=hit.squared_distance+double(hit.index)*1e-9;
      sums[i]=total;
    },threads);return std::accumulate(sums.begin(),sums.end(),0.0);
  });
  // Avoid unexpectedly quadratic benchmark work. Explicit CLI run on larger clouds
  // can still time preprocessing; local normal estimation sample is capped at 100K.
  if(count<=100000)measure("normals20",distribution,count,threads,[&]{
    auto result=apexcloud::estimate_normals(cloud,20,std::nullopt,threads);
    double sum=0;for(Eigen::Index i=0;i<result.curvature.size();++i)if(result.valid[i])sum+=result.curvature[i];
    return sum;
  },3);
#ifdef APEXCLOUD_BENCHMARK_PCL
  auto pcl_cloud=pcl::make_shared<pcl::PointCloud<pcl::PointXYZ>>();pcl_cloud->resize(count);
  for(std::size_t i=0;i<count;++i) {auto&p=(*pcl_cloud)[i];p.x=cloud.points(0,i);p.y=cloud.points(1,i);p.z=cloud.points(2,i);}
  {
    pcl::PassThrough<pcl::PointXYZ> filter;filter.setInputCloud(pcl_cloud);filter.setFilterFieldName("z");filter.setFilterLimits(-1,1);
    pcl::PointCloud<pcl::PointXYZ> out;filter.filter(out);
    const auto ours=apexcloud::pass_through(cloud,2,-1,1);
    if(out.size()!=ours.size())throw std::runtime_error("PCL pass-through count differs");
    for(std::size_t i=0;i<out.size();++i)
      if(out[i].x!=ours.points(0,i)||out[i].y!=ours.points(1,i)||out[i].z!=ours.points(2,i))
        throw std::runtime_error("PCL pass-through coordinates differ");
  }
  measure("pcl_pass_through",distribution,count,1,[&]{
    pcl::PassThrough<pcl::PointXYZ> filter;filter.setInputCloud(pcl_cloud);filter.setFilterFieldName("z");filter.setFilterLimits(-1,1);
    pcl::PointCloud<pcl::PointXYZ> out;filter.filter(out);double sum=out.size();for(auto&p:out)sum+=double(p.x)+p.y+p.z;return sum;
  });
  // PCL linearizes the full voxel bounding grid with signed 32-bit ids.
  // Its overflow fallback is not equivalent to downsampling; exclude such cases.
  const auto bounds=apexcloud::bounding_box(cloud);
  long double voxel_extent=1;
  for(int d=0;d<3;++d)voxel_extent*=std::floor(double(bounds->max[d])*2)-std::floor(double(bounds->min[d])*2)+1;
  if(voxel_extent<=std::numeric_limits<std::int32_t>::max()) {
    pcl::VoxelGrid<pcl::PointXYZ> filter;filter.setInputCloud(pcl_cloud);filter.setLeafSize(0.5f,0.5f,0.5f);
    pcl::PointCloud<pcl::PointXYZ> out;filter.filter(out);
    const auto ours=apexcloud::voxel_downsample(cloud,0.5);
    bool voxel_equivalent=out.size()==ours.size();
    std::size_t mismatches=out.size()==ours.size()?0:1;double max_error=0;
    // Match using the input cell key, independent of each library's output order.
    std::vector<Eigen::Vector3d> a,b;a.reserve(out.size());b.reserve(ours.size());
    for(const auto&p:out)a.emplace_back(p.x,p.y,p.z);
    for(Eigen::Index i=0;i<ours.points.cols();++i)b.emplace_back(ours.points.col(i).cast<double>());
    // Cells' centroids may cross a floating-point cell boundary by rounding.
    // Match each PCL output to our exact centroids through a second KD index,
    // then require a one-to-one map and bounded coordinate error.
    apexcloud::KDTree equivalent(ours);std::vector<unsigned char> matched(ours.size(),0);
    for(const auto&p:a) {
      auto hit=equivalent.nearest(p);
      if(!hit || matched[hit->index]) {voxel_equivalent=false;++mismatches;continue;}
      const double tolerance=1e-4*std::max(1.0,p.cwiseAbs().maxCoeff());
      const double error=(p-b[hit->index]).stableNorm();max_error=std::max(max_error,error);
      if(error>tolerance) {voxel_equivalent=false;++mismatches;}
      matched[hit->index]=1;
    }
    if(!voxel_equivalent) {verified_pairs.erase("voxel_downsample");verified_pairs.erase("pcl_voxel_downsample");}
    std::cerr<<"PCL voxel validation: max_coordinate_vector_error="<<max_error<<" mismatches="<<mismatches<<" equivalent="<<voxel_equivalent<<'\n';
  measure("pcl_voxel_downsample",distribution,count,1,[&]{
    pcl::VoxelGrid<pcl::PointXYZ> filter;filter.setInputCloud(pcl_cloud);filter.setLeafSize(0.5f,0.5f,0.5f);
    pcl::PointCloud<pcl::PointXYZ>out;filter.filter(out);double sum=out.size();for(auto&p:out)sum+=double(p.x)+p.y+p.z;return sum;
  });
  } else std::cerr<<"Excluded PCL voxel: 32-bit bounding-grid overflow\n";
#endif
 for(const auto&row:measured_rows)std::cout<<row.second<<','<<(verified_pairs.contains(row.first)?"true":"false")<<'\n';
 }catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}
}
