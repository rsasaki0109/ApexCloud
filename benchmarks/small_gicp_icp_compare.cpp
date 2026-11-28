// SPDX-License-Identifier: MIT
// Optional real small_gicp point-to-point registration benchmark.
#include <apexcloud/registration/icp.hpp>
#include <Eigen/Cholesky>
#include <small_gicp/points/traits.hpp>
#include <small_gicp/ann/kdtree.hpp>
#include <small_gicp/factors/icp_factor.hpp>
#include <small_gicp/registration/registration.hpp>
#include <chrono>
#include <iomanip>
#include <iostream>
#include <random>

using Cloud=apexcloud::PointCloud<double>;
namespace small_gicp::traits {
template<>struct Traits<Cloud>{
 static std::size_t size(const Cloud&c){return c.size();}
 static Eigen::Vector4d point(const Cloud&c,std::size_t i){Eigen::Vector4d p;p<<c.points.col(i),1.0;return p;}
};
}
using Clock=std::chrono::steady_clock;
volatile double small_gicp_icp_sink=0;
struct Outcome{Eigen::Matrix4d transform;std::size_t iterations;bool converged;};
struct Metrics{double translation_error,rotation_error,rmse,fitness,paired_rmse;};
static void require(bool ok,const char*message){if(!ok)throw std::runtime_error(message);}
static Eigen::Vector4d query4(const Eigen::Vector3d&p){Eigen::Vector4d q;q<<p,1.0;return q;}
static Metrics evaluate(const Outcome&out,const Cloud&source,const Cloud&target,
                        const apexcloud::KDTree<double>&tree,const Eigen::Matrix4d&truth){
 require(out.transform.allFinite(),"registration returned nonfinite transform");
 const Eigen::Matrix3d rotation=out.transform.topLeftCorner<3,3>()*truth.topLeftCorner<3,3>().transpose();
 const double rotation_error=Eigen::AngleAxisd(rotation).angle();
 const double translation_error=(out.transform.topRightCorner<3,1>()-truth.topRightCorner<3,1>()).norm();
 double sum=0,paired=0;std::size_t accepted=0;
 for(std::size_t i=0;i<source.size();++i){const Eigen::Vector3d p=out.transform.topLeftCorner<3,3>()*source.points.col(i)+out.transform.topRightCorner<3,1>();const auto nearest=tree.nearest(p);
  require(nearest.has_value(),"metric evaluator found no target");
  if(nearest->squared_distance<=1){sum+=nearest->squared_distance;++accepted;}
  paired+=(p-target.points.col(i)).squaredNorm();
  // This noiseless fixture has known one-to-one pairs. Verify every final
  // nearest distance against that independent paired residual.
  require(std::abs(nearest->squared_distance-(p-target.points.col(i)).squaredNorm())<1e-14,"final nearest distance differs from known pair");
 }
 Metrics metrics{translation_error,rotation_error,accepted?std::sqrt(sum/static_cast<double>(accepted)):INFINITY,static_cast<double>(accepted)/source.size(),std::sqrt(paired/source.size())};
 require(out.converged&&metrics.translation_error<1e-6&&metrics.rotation_error<1e-6&&metrics.rmse<1e-6&&metrics.paired_rmse<1e-6&&metrics.fitness==1,"registration groundtruth accuracy/convergence check failed");
 return metrics;
}
static void print_metrics(const Metrics&m){std::cout<<m.translation_error<<','<<m.rotation_error<<','<<m.rmse<<','<<m.fitness<<','<<m.paired_rmse;}
template<class F>static void measure_registration(const char*operation,const char*library,std::size_t n,std::size_t repeats,F fn,
 const Cloud&source,const Cloud&target,const apexcloud::KDTree<double>&tree,const Eigen::Matrix4d&truth){
 const auto expected=fn();const auto metrics=evaluate(expected,source,target,tree,truth);small_gicp_icp_sink=expected.transform.sum();std::vector<double> times;
 for(std::size_t repeat=0;repeat<repeats;++repeat){auto start=Clock::now();const auto out=fn();auto end=Clock::now();evaluate(out,source,target,tree,truth);require(out.iterations==expected.iterations,"registration iteration count changed across repeats");small_gicp_icp_sink=out.transform.sum();times.push_back(std::chrono::duration<double,std::nano>(end-start).count());}
 std::sort(times.begin(),times.end());std::cout<<operation<<','<<library<<','<<n<<",1,"<<times[repeats/2]<<','<<times.front()<<','<<times.back()<<','<<expected.iterations<<','<<(expected.converged?"true":"false")<<',';print_metrics(metrics);std::cout<<",true,false,"<<expected.transform.sum()<<'\n';
}
template<class F>static void measure_build(const char*library,std::size_t n,std::size_t repeats,F fn){
 const double checksum=fn();small_gicp_icp_sink=checksum;std::vector<double> times;
 for(std::size_t repeat=0;repeat<repeats;++repeat){auto start=Clock::now();double value=fn();auto end=Clock::now();require(value==checksum,"build checksum changed");small_gicp_icp_sink=value;times.push_back(std::chrono::duration<double,std::nano>(end-start).count());}
 std::sort(times.begin(),times.end());std::cout<<"target_snapshot_index_plus_probe,"<<library<<','<<n<<",1,"<<times[repeats/2]<<','<<times.front()<<','<<times.back()<<",,,,,,,,true,false,"<<checksum<<'\n';
}
int main(int argc,char**argv){try{
 const std::size_t n=argc>1?std::stoull(argv[1]):1000,repeats=argc>2?std::stoull(argv[2]):5;require(n>=20&&repeats>0,"requires n>=20 and repeats>0");
 Cloud source(n),target(n);std::mt19937_64 rng(42);std::uniform_real_distribution<double>u(-10,10);for(Eigen::Index i=0;i<source.points.size();++i)source.points.data()[i]=u(rng);
 Eigen::Matrix4d truth=Eigen::Matrix4d::Identity();truth.topLeftCorner<3,3>()=Eigen::AngleAxisd(.008,Eigen::Vector3d(.3,-.4,.5).normalized()).toRotationMatrix();truth.topRightCorner<3,1>()=Eigen::Vector3d(.02,.03,-.01);
 target.points=truth.topLeftCorner<3,3>()*source.points;target.points.colwise()+=truth.topRightCorner<3,1>();
 apexcloud::KDTree<double> metric_tree(target);
 // Validate the common metric evaluator on eight independently scanned queries.
 for(std::size_t i=0;i<std::min<std::size_t>(8,n);++i){const Eigen::Vector3d q=source.points.col(i);double best=INFINITY;for(Eigen::Index j=0;j<target.points.cols();++j)best=std::min(best,(q-target.points.col(j)).squaredNorm());require(std::abs(metric_tree.nearest(q)->squared_distance-best)<1e-11,"metric KD evaluator brute-force check failed");}
 apexcloud::ICPOptions options;options.max_iterations=50;options.max_correspondence_distance=1;options.translation_tolerance=1e-7;options.rotation_tolerance=1e-7;
 small_gicp::Registration<small_gicp::ICPFactor,small_gicp::SerialReduction> registration;
 registration.optimizer.max_iterations=50;registration.criteria.translation_eps=1e-7;registration.criteria.rotation_eps=1e-7;registration.rejector.max_dist_sq=1;
 std::cout<<std::setprecision(17)<<"operation,library,input_n,threads,median_ns,min_ns,max_ns,iterations,converged,translation_error,rotation_error,nn_rmse,fitness,groundtruth_paired_rmse,objective_accuracy_verified,algorithm_equivalent,checksum\n";
 measure_build("apexcloud",n,repeats,[&]{apexcloud::KDTree<double> tree(target);return static_cast<double>(tree.size())+tree.nearest(source.points.col(0))->squared_distance;});
 measure_build("small_gicp",n,repeats,[&]{auto copy=std::make_shared<const Cloud>(target);small_gicp::KdTree<Cloud> tree(copy);std::size_t id=0;double distance=0;require(tree.nearest_neighbor_search(query4(source.points.col(0)),&id,&distance)==1,"small build nearest failed");return static_cast<double>(copy->size())+distance;});
 measure_registration("point_to_point_icp_end_to_end","apexcloud_svd",n,repeats,[&]{const auto out=apexcloud::icp(source,target,options);return Outcome{out.transformation,out.iterations,out.converged};},source,target,metric_tree,truth);
 measure_registration("point_to_point_icp_end_to_end","small_gicp_lm",n,repeats,[&]{auto copy=std::make_shared<const Cloud>(target);small_gicp::KdTree<Cloud> tree(copy);auto out=registration.align(*copy,source,tree);return Outcome{out.T_target_source.matrix(),out.iterations+1,out.converged};},source,target,metric_tree,truth);
 small_gicp::UnsafeKdTree<Cloud> prebuilt(target);
 measure_registration("point_to_point_icp_solve_prebuilt_index","small_gicp_lm",n,repeats,[&]{auto out=registration.align(target,source,prebuilt);return Outcome{out.T_target_source.matrix(),out.iterations+1,out.converged};},source,target,metric_tree,truth);
 }catch(const std::exception&e){std::cerr<<"small_gicp ICP comparison failed: "<<e.what()<<'\n';return 1;}}
