// SPDX-License-Identifier: MIT
// Optional external benchmark only. small_gicp is not a core dependency.
#include <apexcloud/filters/filters.hpp>
#include <apexcloud/features/normals.hpp>
#include <small_gicp/points/traits.hpp>
#include <small_gicp/ann/kdtree.hpp>
#include <small_gicp/util/downsampling.hpp>
#include <small_gicp/util/normal_estimation.hpp>
#include <chrono>
#include <iomanip>
#include <iostream>
#include <random>
#include <unordered_map>

using Cloud=apexcloud::PointCloud<double>;
struct NormalCloud { Cloud xyz; Eigen::Matrix<double,3,Eigen::Dynamic> normals; };
namespace small_gicp::traits {
template<>struct Traits<Cloud> {
 static std::size_t size(const Cloud&c){return c.size();}
 static bool has_points(const Cloud&c){return !c.empty();}
 static Eigen::Vector4d point(const Cloud&c,std::size_t i){Eigen::Vector4d p;p<<c.points.col(i),1.0;return p;}
 static void resize(Cloud&c,std::size_t n){c.resize(n);}
 static void set_point(Cloud&c,std::size_t i,const Eigen::Vector4d&p){c.points.col(i)=p.head<3>();}
};
template<>struct Traits<NormalCloud> {
 static std::size_t size(const NormalCloud&c){return c.xyz.size();}
 static Eigen::Vector4d point(const NormalCloud&c,std::size_t i){return Traits<Cloud>::point(c.xyz,i);}
 static void resize(NormalCloud&c,std::size_t n){c.xyz.resize(n);c.normals.resize(3,n);}
 static void set_normal(NormalCloud&c,std::size_t i,const Eigen::Vector4d&v){c.normals.col(i)=v.head<3>();}
};
}
using Clock=std::chrono::steady_clock;
volatile double small_gicp_benchmark_sink=0;
static void require(bool value,const char*message){if(!value)throw std::runtime_error(message);}
static double checksum(const Cloud&c){return c.points.sum()+static_cast<double>(c.size());}
static Eigen::Vector4d homogeneous(const Eigen::Vector3d&q){Eigen::Vector4d p;p<<q,1.0;return p;}
static bool less_neighbor(const apexcloud::Neighbor&a,const apexcloud::Neighbor&b){return a.squared_distance<b.squared_distance||(a.squared_distance==b.squared_distance&&a.index<b.index);}
static std::vector<apexcloud::Neighbor> oracle_knn(const Cloud&cloud,const Eigen::Vector3d&q,std::size_t k){
 // Independent exhaustive fixed-capacity list, no spatial pruning or ApexCloud helpers.
 std::vector<apexcloud::Neighbor> out;out.reserve(k);
 for(std::size_t i=0;i<cloud.size();++i){double distance=0;for(int d=0;d<3;++d){const double delta=cloud.points(d,i)-q[d];distance+=delta*delta;}
  apexcloud::Neighbor candidate{i,distance};if(out.size()==k&&!less_neighbor(candidate,out.back()))continue;
  auto pos=std::lower_bound(out.begin(),out.end(),candidate,less_neighbor);out.insert(pos,candidate);if(out.size()>k)out.pop_back();}
 return out;
}
static void verify_knn(const Cloud&cloud,const std::vector<Eigen::Vector3d>&queries,
                       const apexcloud::KDTree<double>&apex,const small_gicp::UnsafeKdTree<Cloud>&small){
 const auto k=std::min<std::size_t>(10,cloud.size());std::array<std::size_t,10> ids{};std::array<double,10> distances{};
 for(const auto&q:queries){const auto expected=oracle_knn(cloud,q,k),actual=apex.knn(q,k);const auto count=small.knn_search(homogeneous(q),static_cast<int>(k),ids.data(),distances.data());
  require(actual.size()==k&&count==k,"knn output count mismatch");
  for(std::size_t j=0;j<k;++j){require(actual[j].index==expected[j].index&&ids[j]==expected[j].index,"knn exhaustive index oracle mismatch");
   const double tolerance=1e-11*std::max(1.0,expected[j].squared_distance);require(std::abs(actual[j].squared_distance-expected[j].squared_distance)<=tolerance&&std::abs(distances[j]-expected[j].squared_distance)<=tolerance,"knn exhaustive distance oracle mismatch");}
 }
}
using Key=std::array<int,3>;
struct KeyHash{std::size_t operator()(const Key&k)const{std::size_t h=0;for(auto v:k)h^=std::hash<int>{}(v)+0x9e3779b9+(h<<6)+(h>>2);return h;}};
static Key cell(const Eigen::Vector3d&p,double leaf){Key key{};for(int d=0;d<3;++d)key[d]=static_cast<int>(std::floor(p[d]/leaf));return key;}
static void verify_voxels(const Cloud&input,const Cloud&apex,const Cloud&small,double leaf){
 struct Accum { std::array<long double,3> sums{0,0,0};std::size_t count=0;};
 std::unordered_map<Key,Accum,KeyHash> oracle;oracle.reserve(input.size());
 for(Eigen::Index i=0;i<input.points.cols();++i){auto&value=oracle[cell(input.points.col(i),leaf)];++value.count;for(int d=0;d<3;++d)value.sums[d]+=input.points(d,i);}
 auto verify=[&](const Cloud&out){require(out.size()==oracle.size(),"voxel exhaustive occupied-count mismatch");std::unordered_map<Key,bool,KeyHash> seen;seen.reserve(out.size());
  for(Eigen::Index i=0;i<out.points.cols();++i){const auto key=cell(out.points.col(i),leaf);auto it=oracle.find(key);require(it!=oracle.end()&&seen.emplace(key,true).second,"voxel output missing or duplicate cell");
   for(int d=0;d<3;++d){const double mean=static_cast<double>(it->second.sums[d]/it->second.count);require(std::abs(out.points(d,i)-mean)<=1e-11*std::max(1.0,std::abs(mean)),"voxel exhaustive centroid oracle mismatch");}}
 };
 verify(apex);verify(small);
}
template<class F>static void measure(const char*algorithm,const char*library,const std::string&distribution,std::size_t n,std::size_t work,std::size_t repeats,const char*validation,F fn){
 const double expected=fn();small_gicp_benchmark_sink=expected;std::vector<double> ns;ns.reserve(repeats);
 for(std::size_t repeat=0;repeat<repeats;++repeat){auto start=Clock::now();const double result=fn();auto end=Clock::now();require(std::isfinite(result)&&std::abs(result-expected)<=1e-10*std::max(1.0,std::abs(expected)),"benchmark checksum nondeterministic");small_gicp_benchmark_sink=result;ns.push_back(std::chrono::duration<double,std::nano>(end-start).count());}
 std::sort(ns.begin(),ns.end());std::cout<<algorithm<<','<<library<<','<<distribution<<','<<n<<','<<work<<",1,"<<ns[repeats/2]<<','<<ns.front()<<','<<ns.back()<<','<<expected<<",true,"<<validation<<'\n';
}
int main(int argc,char**argv){try{
 const std::size_t n=argc>1?std::stoull(argv[1]):1000;const std::string distribution=argc>2?argv[2]:"uniform";const std::size_t repeats=argc>3?std::stoull(argv[3]):5;const std::size_t query_count=std::min<std::size_t>(n,argc>4?std::stoull(argv[4]):std::size_t{1000});
 require(n>=20&&repeats>0&&query_count>0,"requires n>=20 repeats>0 queries>0");require(distribution=="uniform"||distribution=="clustered"||distribution=="skewed"||distribution=="sparse","unknown distribution");
 Cloud cloud(n);std::mt19937_64 rng(42);std::uniform_real_distribution<double>u(-50,50);std::normal_distribution<double>normal(0,.3);
 for(std::size_t i=0;i<n;++i)for(int d=0;d<3;++d){double value=u(rng);if(distribution=="clustered")value=normal(rng)+static_cast<double>(i%8)*8;if(distribution=="sparse")value*=100;if(distribution=="skewed"&&d==2)value=normal(rng)*.01;cloud.points(d,i)=value;}
 std::vector<Eigen::Vector3d> queries;queries.reserve(query_count);for(std::size_t i=0;i<query_count;++i){const auto index=(i*(n/query_count))%n;queries.push_back(cloud.points.col(index)+Eigen::Vector3d(.013,.027,.039));}
 apexcloud::KDTree apex_tree(cloud);small_gicp::UnsafeKdTree<Cloud> small_tree(cloud);
 verify_knn(cloud,queries,apex_tree,small_tree); // every measured query exhaustively checked
 std::cout<<std::setprecision(17)<<"algorithm,library,distribution,input_n,work_n,threads,median_ns,min_ns,max_ns,checksum,equivalence_verified,validation\n";
 measure("kdtree_snapshot_build_plus_probe","apexcloud",distribution,n,n,repeats,"all_query_knn10_exhaustive",[&]{apexcloud::KDTree tree(cloud);return static_cast<double>(tree.size())+tree.nearest(queries.front())->squared_distance;});
 measure("kdtree_snapshot_build_plus_probe","small_gicp",distribution,n,n,repeats,"all_query_knn10_exhaustive",[&]{auto copy=std::make_shared<const Cloud>(cloud);small_gicp::KdTree<Cloud> tree(copy);std::size_t id=0;double distance=0;require(tree.nearest_neighbor_search(homogeneous(queries.front()),&id,&distance)==1,"small nearest probe failed");return static_cast<double>(copy->size())+distance;});
 measure("knn10_queries","apexcloud",distribution,n,queries.size(),repeats,"all_query_knn10_exhaustive",[&]{double sum=0;for(const auto&q:queries)for(auto hit:apex_tree.knn(q,10))sum+=hit.squared_distance+static_cast<double>(hit.index)*1e-9;return sum;});
 measure("knn10_queries","small_gicp",distribution,n,queries.size(),repeats,"all_query_knn10_exhaustive",[&]{double sum=0;std::array<std::size_t,10>ids{};std::array<double,10>distances{};for(const auto&q:queries){require(small_tree.knn_search(homogeneous(q),10,ids.data(),distances.data())==10,"small query count mismatch");for(std::size_t j=0;j<10;++j)sum+=distances[j]+static_cast<double>(ids[j])*1e-9;}return sum;});
 for(double leaf:{.5,5.0}){const auto apex=apexcloud::voxel_downsample(cloud,leaf);const auto small=small_gicp::voxelgrid_sampling<Cloud>(cloud,leaf);verify_voxels(cloud,apex,*small,leaf);const char* name=leaf==.5?"voxel_centroid_leaf0.5":"voxel_centroid_leaf5";
  measure(name,"apexcloud",distribution,n,n,repeats,"all_cells_counts_centroids_exhaustive",[&]{return checksum(apexcloud::voxel_downsample(cloud,leaf));});
  measure(name,"small_gicp",distribution,n,n,repeats,"all_cells_counts_centroids_exhaustive",[&]{return checksum(*small_gicp::voxelgrid_sampling<Cloud>(cloud,leaf));});
 }
 if(n<=100000){NormalCloud small_cloud;small_cloud.xyz=cloud;small_gicp::estimate_normals(small_cloud,20);auto apex=apexcloud::estimate_normals(cloud,20,Eigen::Vector3d::Zero(),1);
  for(std::size_t i=0;i<n;++i){require(apex.valid[i]&&small_cloud.normals.col(i).allFinite(),"normal validity differs");require(1-std::abs(apex.normals.col(i).dot(small_cloud.normals.col(i)))<=1e-7,"normal angular equivalence failed");}
  measure("normals20_end_to_end","apexcloud",distribution,n,n,repeats,"all_normal_directions_angular_only",[&]{auto out=apexcloud::estimate_normals(cloud,20,Eigen::Vector3d::Zero(),1);return out.normals.cwiseAbs().sum();});
  measure("normals20_end_to_end","small_gicp",distribution,n,n,repeats,"all_normal_directions_angular_only",[&]{NormalCloud out;out.xyz=cloud;small_gicp::estimate_normals(out,20);return out.normals.cwiseAbs().sum();});
 }
 }catch(const std::exception&e){std::cerr<<"small_gicp comparison failed: "<<e.what()<<'\n';return 1;}}
