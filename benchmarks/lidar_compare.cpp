// SPDX-License-Identifier: MIT
// Optional adapters are benchmark dependencies only. Input: lossless Boreas PLY.
#include <apexcloud/io/io.hpp>
#include <apexcloud/filters/filters.hpp>
#include <chrono>
#include <iomanip>
#include <iostream>
#include <map>
#ifdef APEXCLOUD_LIDAR_SMALL_GICP
#include <small_gicp/points/traits.hpp>
#include <small_gicp/ann/kdtree.hpp>
#include <small_gicp/util/downsampling.hpp>
#endif
#ifdef APEXCLOUD_LIDAR_PCL
#include <pcl/filters/voxel_grid.h>
#include <pcl/kdtree/kdtree_flann.h>
#endif

using Cloud = apexcloud::PointCloud<double>;
#ifdef APEXCLOUD_LIDAR_SMALL_GICP
namespace small_gicp::traits {
template<> struct Traits<Cloud> {
 static std::size_t size(const Cloud& c) { return c.size(); }
 static bool has_points(const Cloud& c) { return !c.empty(); }
 static Eigen::Vector4d point(const Cloud& c, std::size_t i) { Eigen::Vector4d p; p << c.points.col(i), 1.; return p; }
 static void resize(Cloud& c, std::size_t n) { c.resize(n); }
 static void set_point(Cloud& c, std::size_t i, const Eigen::Vector4d& p) { c.points.col(i) = p.head<3>(); }
};
}
#endif
static volatile double sink = 0;
static void require(bool good, const char* message) { if (!good) throw std::runtime_error(message); }
using Key = std::array<std::int64_t,3>;
struct Accum { std::array<long double,3> sums{}; std::size_t count=0; };
static Key key(const Eigen::Vector3d& p, double leaf) {
 Key result{};
 for (int d=0; d<3; ++d) {
  const double v=std::floor(p[d]/leaf);
  require(std::isfinite(v) && std::abs(v)<1e12,"voxel key out of benchmark range");
  result[d]=static_cast<std::int64_t>(v);
 }
 return result;
}
static double checksum(const Cloud& c) {
 double result=static_cast<double>(c.size());
 for(Eigen::Index i=0;i<c.points.cols();++i) result+=c.points(0,i)*.73+c.points(1,i)*.41+c.points(2,i)*.29;
 return result;
}
static std::map<Key,Accum> voxel_oracle(const Cloud& c,double leaf) {
 std::map<Key,Accum> result;
 for(Eigen::Index i=0;i<c.points.cols();++i) {
  auto& a=result[key(c.points.col(i),leaf)]; ++a.count;
  for(int d=0;d<3;++d) a.sums[d]+=c.points(d,i);
 }
 return result;
}
static void verify_voxel(const Cloud& c,const std::map<Key,Accum>& oracle,double leaf,double tolerance) {
 require(c.size()==oracle.size(),"occupied voxel count mismatch");
 std::map<Key,bool> seen;
 for(Eigen::Index i=0;i<c.points.cols();++i) {
  auto k=key(c.points.col(i),leaf); auto it=oracle.find(k);
  require(it!=oracle.end()&&seen.emplace(k,true).second,"missing or repeated voxel");
  for(int d=0;d<3;++d) {
   const double mean=static_cast<double>(it->second.sums[d]/it->second.count);
   require(std::abs(c.points(d,i)-mean)<=tolerance*std::max(1.,std::abs(mean)),"voxel centroid mismatch");
  }
 }
}
static std::vector<double> exhaustive_knn(const Cloud& c,const Eigen::Vector3d& q,std::size_t k) {
 std::vector<double> distances(c.size());
 for(Eigen::Index i=0;i<c.points.cols();++i) {
  double distance=0;
  for(int d=0;d<3;++d) { const double delta=c.points(d,i)-q[d]; distance+=delta*delta; }
  distances[i]=distance;
 }
 std::partial_sort(distances.begin(),distances.begin()+k,distances.end()); distances.resize(k); return distances;
}
static void verify_hits(const Cloud& c,const Eigen::Vector3d& q,const std::vector<double>& expected,
                        const std::vector<std::size_t>& ids,const std::vector<double>& distances,double tolerance) {
 require(ids.size()==expected.size()&&distances.size()==expected.size(),"knn count mismatch");
 std::map<std::size_t,bool> seen;
 for(std::size_t j=0;j<ids.size();++j) {
  require(ids[j]<c.size()&&seen.emplace(ids[j],true).second,"invalid or duplicate knn index");
  const double actual=(c.points.col(ids[j])-q).squaredNorm();
  const double bound=tolerance*std::max(1.,expected[j]);
  require(std::abs(actual-expected[j])<=bound&&std::abs(distances[j]-actual)<=bound,"knn exhaustive distance mismatch");
 }
 // Equal-distance ties may legitimately return a different original index.
}
// Competitor outputs that fail the oracle (e.g. coordinate ranges beyond a
// packed voxel key) are reported as an unverified row without timing.
static bool voxel_valid(const Cloud& c,const std::map<Key,Accum>& oracle,double leaf,double tolerance,
                        const char* algorithm,const char* library,std::size_t n) {
 try { verify_voxel(c,oracle,leaf,tolerance); return true; }
 catch(const std::exception& e) {
  std::cout<<algorithm<<','<<library<<",boreas_first_scan,"<<n<<','<<n<<",1,0,0,,,,,false,failed_oracle:"<<e.what()<<'\n';
  return false;
 }
}
template<class F> static void measure(const char* algorithm,const char* library,std::size_t n,std::size_t work,
                                      std::size_t repeats,const char* validation,F fn) {
 const double expected=fn(); sink=expected; std::vector<double> ns;
 for(std::size_t r=0;r<repeats;++r) {
  auto begin=std::chrono::steady_clock::now(); const double result=fn(); auto end=std::chrono::steady_clock::now();
  require(std::isfinite(result)&&std::abs(result-expected)<=1e-10*std::max(1.,std::abs(expected)),"unstable checksum");
  sink=result; ns.push_back(std::chrono::duration<double,std::nano>(end-begin).count());
 }
 std::sort(ns.begin(),ns.end());
 std::cout<<algorithm<<','<<library<<",boreas_first_scan,"<<n<<','<<work<<",1,1,"<<repeats<<','
          <<ns[repeats/2]<<','<<ns.front()<<','<<ns.back()<<','<<expected<<",true,"<<validation<<'\n';
}
int main(int argc,char** argv) { try {
 require(argc>=2&&argc<=4,"usage: apexcloud_lidar_compare scan.ply [repeats=7] [queries=256]");
 const auto repeats=argc>2?std::stoull(argv[2]):7;
 const auto query_count=argc>3?std::stoull(argv[3]):256;
 require(repeats>0&&query_count>0,"repeats and queries must be positive");
 const auto input=apexcloud::read_ply<float>(argv[1]); require(input.size()>=10,"at least ten points required");
 // Strip channels deliberately: all timed workloads have identical XYZ-only contracts.
 // The fixture retains intensity/ring/time and source point order on disk.
 Cloud cloud(input.size()); cloud.points=input.points.cast<double>();
 std::vector<Eigen::Vector3d> queries; queries.reserve(query_count);
 for(std::size_t i=0;i<query_count;++i) {
  Eigen::Vector3f q=input.points.col((i*(input.size()/std::min<std::size_t>(query_count,input.size())))%input.size());
  q+=Eigen::Vector3f(.013f,.027f,.039f); queries.push_back(q.cast<double>());
 }
 apexcloud::KDTree<double> apex_tree(cloud);
#ifdef APEXCLOUD_LIDAR_SMALL_GICP
 small_gicp::UnsafeKdTree<Cloud> small_tree(cloud);
#endif
#ifdef APEXCLOUD_LIDAR_PCL
 using PclCloud=pcl::PointCloud<pcl::PointXYZ>;
 auto pcl_cloud=std::make_shared<PclCloud>(); pcl_cloud->resize(cloud.size());
 for(std::size_t i=0;i<cloud.size();++i) { (*pcl_cloud)[i].x=input.points(0,i); (*pcl_cloud)[i].y=input.points(1,i); (*pcl_cloud)[i].z=input.points(2,i); }
 pcl::KdTreeFLANN<pcl::PointXYZ> pcl_tree; pcl_tree.setInputCloud(pcl_cloud);
#endif
 apexcloud::KDTree<double>::QueryWorkspace workspace;workspace.reserve(10);
 for(const auto& q:queries) {
  const auto expected=exhaustive_knn(cloud,q,10); const auto hits=apex_tree.knn(q,10);
  std::vector<std::size_t> ids; std::vector<double> distances;
  for(auto h:hits) { ids.push_back(h.index); distances.push_back(h.squared_distance); }
  verify_hits(cloud,q,expected,ids,distances,1e-11);
  const auto& reused=apex_tree.knn_into(q,10,workspace);
  require(reused.size()==hits.size(),"workspace count mismatch");
  for(std::size_t i=0;i<hits.size();++i)require(reused[i].index==hits[i].index&&reused[i].squared_distance==hits[i].squared_distance,"workspace mismatch");
#ifdef APEXCLOUD_LIDAR_SMALL_GICP
  ids.resize(10); distances.resize(10); Eigen::Vector4d p; p<<q,1.;
  require(small_tree.knn_search(p,10,ids.data(),distances.data())==10,"small_gicp count mismatch");
  verify_hits(cloud,q,expected,ids,distances,1e-11);
#endif
#ifdef APEXCLOUD_LIDAR_PCL
  std::vector<int> pi(10); std::vector<float> pd(10); pcl::PointXYZ pquery(q[0],q[1],q[2]);
  require(pcl_tree.nearestKSearch(pquery,10,pi,pd)==10,"PCL count mismatch");
  ids.assign(pi.begin(),pi.end()); distances.assign(pd.begin(),pd.end());
  verify_hits(cloud,q,expected,ids,distances,2e-5);
#endif
 }
 std::cout<<std::setprecision(17)<<"algorithm,library,dataset,input_n,work_n,threads,warmups,repeats,median_ns,min_ns,max_ns,checksum,equivalence_verified,validation\n";
 measure("snapshot_build_plus_probe","apexcloud",cloud.size(),cloud.size(),repeats,"all_queries_exhaustive_knn10",[&]{apexcloud::KDTree<double> tree(cloud); return double(tree.size())+tree.nearest(queries.front())->squared_distance;});
 measure("knn10_queries","apexcloud",cloud.size(),queries.size(),repeats,"all_queries_exhaustive_knn10",[&]{double sum=0; for(const auto& q:queries) for(auto h:apex_tree.knn(q,10)) sum+=h.squared_distance; return sum;});
 measure("knn10_queries","apexcloud_workspace",cloud.size(),queries.size(),repeats,"all_queries_exhaustive_knn10",[&]{double sum=0;for(const auto& q:queries)for(auto h:apex_tree.knn_into(q,10,workspace))sum+=h.squared_distance;return sum;});
#ifdef APEXCLOUD_LIDAR_SMALL_GICP
 measure("snapshot_build_plus_probe","small_gicp",cloud.size(),cloud.size(),repeats,"all_queries_exhaustive_knn10",[&]{auto copy=std::make_shared<const Cloud>(cloud); small_gicp::KdTree<Cloud> tree(copy); std::size_t id; double d; Eigen::Vector4d p; p<<queries.front(),1.; require(tree.nearest_neighbor_search(p,&id,&d)==1,"small probe failed"); return double(copy->size())+d;});
 measure("knn10_queries","small_gicp",cloud.size(),queries.size(),repeats,"all_queries_exhaustive_knn10",[&]{double sum=0; std::array<std::size_t,10> ids; std::array<double,10> ds; for(const auto& q:queries){Eigen::Vector4d p; p<<q,1.; require(small_tree.knn_search(p,10,ids.data(),ds.data())==10,"small query failed");for(double d:ds)sum+=d;}return sum;});
#endif
#ifdef APEXCLOUD_LIDAR_PCL
 measure("snapshot_build_plus_probe","pcl",cloud.size(),cloud.size(),repeats,"all_queries_exhaustive_knn10",[&]{auto copy=std::make_shared<PclCloud>(*pcl_cloud);pcl::KdTreeFLANN<pcl::PointXYZ> tree;tree.setInputCloud(copy);std::vector<int> ids(1);std::vector<float> ds(1);pcl::PointXYZ q(queries.front()[0],queries.front()[1],queries.front()[2]);require(tree.nearestKSearch(q,1,ids,ds)==1,"PCL probe failed");return double(copy->size())+ds[0];});
 measure("knn10_queries","pcl",cloud.size(),queries.size(),repeats,"all_queries_exhaustive_knn10",[&]{double sum=0;std::vector<int> ids(10);std::vector<float> ds(10);for(const auto& q:queries){pcl::PointXYZ p(q[0],q[1],q[2]);require(pcl_tree.nearestKSearch(p,10,ids,ds)==10,"PCL query failed");for(float d:ds)sum+=d;}return sum;});
#endif
 for(double leaf:{.5,2.}) {
  const auto oracle=voxel_oracle(cloud,leaf); const auto apex=apexcloud::voxel_downsample(cloud,leaf); verify_voxel(apex,oracle,leaf,1e-11);
  const char* algorithm=leaf==.5?"voxel_centroid_leaf0.5":"voxel_centroid_leaf2";
  measure(algorithm,"apexcloud",cloud.size(),cloud.size(),repeats,"all_voxel_keys_and_centroids",[&]{return checksum(apexcloud::voxel_downsample(cloud,leaf));});
#ifdef APEXCLOUD_LIDAR_SMALL_GICP
  auto small=small_gicp::voxelgrid_sampling<Cloud>(cloud,leaf);
  if(voxel_valid(*small,oracle,leaf,1e-11,algorithm,"small_gicp",cloud.size()))
   measure(algorithm,"small_gicp",cloud.size(),cloud.size(),repeats,"all_voxel_keys_and_centroids",[&]{return checksum(*small_gicp::voxelgrid_sampling<Cloud>(cloud,leaf));});
#endif
#ifdef APEXCLOUD_LIDAR_PCL
  auto run_pcl=[&]{pcl::VoxelGrid<pcl::PointXYZ> filter;filter.setInputCloud(pcl_cloud);filter.setLeafSize(leaf,leaf,leaf);PclCloud out;filter.filter(out);return out;};
  auto pcl_output=run_pcl(); Cloud pcl_as_double(pcl_output.size());
  for(std::size_t i=0;i<pcl_output.size();++i)pcl_as_double.points.col(i)<<pcl_output[i].x,pcl_output[i].y,pcl_output[i].z;
  if(voxel_valid(pcl_as_double,oracle,leaf,2e-5,algorithm,"pcl",cloud.size()))
   measure(algorithm,"pcl",cloud.size(),cloud.size(),repeats,"all_voxel_keys_and_centroids_float_tolerance",[&]{auto out=run_pcl();double sum=out.size();for(const auto& p:out)sum+=double(p.x)*.73+double(p.y)*.41+double(p.z)*.29;return sum;});
#endif
 }
 } catch(const std::exception& e) { std::cerr<<"LiDAR comparison failed: "<<e.what()<<'\n'; return 1; }
}
