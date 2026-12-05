// SPDX-License-Identifier: MIT
#pragma once
#include <apexcloud/registration/icp.hpp>
#include <apexcloud/parallel/parallel.hpp>
#include <Eigen/SVD>
#include <Eigen/Eigenvalues>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <stdexcept>
#include <vector>

namespace apexcloud {
// Global (initialisation-free) rigid registration from feature correspondences
// with RANSAC, e.g. on FPFH from compute_fpfh, followed in practice by a local
// refinement such as gicp().
struct FeatureRANSACOptions {
  double max_correspondence_distance=1.0;  // inlier threshold, metres
  std::size_t max_iterations=100000;       // hypotheses at most
  double confidence=0.999;                 // early stop once this success probability is reached
  double edge_length_ratio=0.9;            // triplet edge similarity check; 0 disables
  bool mutual=true;                        // keep only mutual nearest feature matches
  std::uint64_t seed=0;
  std::size_t threads=1;                   // 0 = hardware concurrency; result independent of it
};
// transformation maps source to target; correspondences = inliers of the final
// fit, fitness = inliers / feature matches, rmse over the inliers, iterations =
// hypotheses drawn, converged = a valid transform with at least three inliers.
// matches holds the feature matches (source index, target index) used.
struct FeatureRANSACResult : RegistrationResult {
  std::vector<std::pair<std::size_t,std::size_t>> matches;
};

namespace detail {
// Least-squares rigid fit (Kabsch); nullopt for fewer than three points or
// collinear/coincident sets.
inline std::optional<Eigen::Matrix4d> rigid_fit(const std::vector<Eigen::Vector3d>& from,const std::vector<Eigen::Vector3d>& to) {
  if(from.size()<3||from.size()!=to.size())return std::nullopt;
  Eigen::Vector3d a=Eigen::Vector3d::Zero(),b=Eigen::Vector3d::Zero();
  for(std::size_t i=0;i<from.size();++i){a+=from[i];b+=to[i];}
  a/=static_cast<double>(from.size());b/=static_cast<double>(to.size());
  Eigen::Matrix3d cross=Eigen::Matrix3d::Zero();
  for(std::size_t i=0;i<from.size();++i)cross.noalias()+=(from[i]-a)*(to[i]-b).transpose();
  if(!cross.allFinite())return std::nullopt;
  Eigen::JacobiSVD<Eigen::Matrix3d> svd(cross,Eigen::ComputeFullU|Eigen::ComputeFullV);
  const auto s=svd.singularValues();
  if(!s.allFinite()||!(s[0]>0)||s[1]<=s[0]*1e-12)return std::nullopt;
  Eigen::Matrix3d sign=Eigen::Matrix3d::Identity();
  sign(2,2)=(svd.matrixV()*svd.matrixU().transpose()).determinant()<0?-1:1;
  Eigen::Matrix4d t=Eigen::Matrix4d::Identity();
  t.topLeftCorner<3,3>()=svd.matrixV()*sign*svd.matrixU().transpose();
  t.topRightCorner<3,1>()=b-t.topLeftCorner<3,3>()*a;
  return t;
}
// Uniform integer in [0, n) from a 64-bit engine by rejection: identical on every
// standard library (std::uniform_int_distribution is not).
inline std::size_t uniform_index(std::uint64_t& state,std::size_t n) {
  auto next=[&state]{  // splitmix64
    std::uint64_t z=(state+=0x9e3779b97f4a7c15ULL);
    z=(z^(z>>30))*0xbf58476d1ce4e5b9ULL;z=(z^(z>>27))*0x94d049bb133111ebULL;return z^(z>>31);};
  const std::uint64_t bound=static_cast<std::uint64_t>(n),limit=std::numeric_limits<std::uint64_t>::max()-std::numeric_limits<std::uint64_t>::max()%bound;
  std::uint64_t x;do x=next();while(x>=limit);
  return static_cast<std::size_t>(x%bound);
}
// Exact nearest neighbour among the usable columns of a D x M feature matrix
// (squared L2 on the original values, ties to the lower column index). The tree
// is built in the columns' principal-axis coordinates (an orthogonal change of
// basis, so distances are preserved), splitting the highest-variance axis at the
// median, with leaves of up to 16 columns. Rotated coordinates are used only to
// prune: the far-cell bound accumulates the squared offsets on every axis
// crossed and is lowered by a margin covering the rounding of the rotation, so
// no cell that could hold the nearest (or a tie) is skipped. Leaf distances are
// computed on the original values and stop accumulating once above the best.
class FeatureTree {
 public:
  template<class F> FeatureTree(const Eigen::MatrixBase<F>& features,const std::vector<unsigned char>& ok)
      :data_(features.template cast<double>()) {
    for(std::size_t j=0;j<ok.size();++j)if(ok[j])ids_.push_back(j);
    if(ids_.empty())return;
    // Principal axes of the usable columns: an orthogonal change of basis used
    // only for splits and pruning bounds.
    Eigen::VectorXd mean=Eigen::VectorXd::Zero(data_.rows());
    for(auto j:ids_)mean+=data_.col(static_cast<Eigen::Index>(j));
    mean/=double(ids_.size());
    Eigen::MatrixXd cov=Eigen::MatrixXd::Zero(data_.rows(),data_.rows());
    for(auto j:ids_){const Eigen::VectorXd d=data_.col(static_cast<Eigen::Index>(j))-mean;cov.noalias()+=d*d.transpose();}
    Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> eig(cov);
    basis_=eig.eigenvectors().rowwise().reverse().transpose();  // rows: axes by decreasing variance
    rotated_=basis_*data_;
    for(auto j:ids_)radius_=std::max(radius_,data_.col(static_cast<Eigen::Index>(j)).norm());
    build(0,ids_.size());
  }
  // Index of the nearest usable column, or SIZE_MAX when there is none.
  template<class Q> std::size_t nearest(const Eigen::MatrixBase<Q>& q) const {
    std::size_t best=std::numeric_limits<std::size_t>::max();double d=std::numeric_limits<double>::infinity();
    if(nodes_.empty())return best;
    const Eigen::VectorXd query=q.template cast<double>(),rq=basis_*query;Eigen::VectorXd offset=Eigen::VectorXd::Zero(query.size());
    // Each rotated coordinate is off by at most ~D eps (|q| + R) (R: largest
    // column norm), so a bound summed over D axes is off by well under
    // 1e-11 (|q| + R)^2 for D <= 1000; pruning subtracts that margin.
    const double scale=query.norm()+radius_;
    if(!std::isfinite(scale))throw std::invalid_argument("feature magnitudes overflow");
    const double margin=1e-11*scale*scale*std::max<double>(1.0,static_cast<double>(query.size())/33.0);
    search(0,query,rq,offset,0.0,margin,best,d);
    return best;
  }
 private:
  struct Node {std::size_t first,last;std::ptrdiff_t left=-1,right=-1;Eigen::Index dim=0;double split=0;};
  Eigen::MatrixXd data_,rotated_,basis_;std::vector<std::size_t> ids_;std::vector<Node> nodes_;double radius_=0;
  std::ptrdiff_t build(std::size_t first,std::size_t last) {
    const auto id=static_cast<std::ptrdiff_t>(nodes_.size());nodes_.push_back({first,last});
    if(last-first<=16)return id;
    Eigen::VectorXd mean=Eigen::VectorXd::Zero(data_.rows()),sq=mean;
    for(auto k=first;k<last;++k){const auto c=rotated_.col(static_cast<Eigen::Index>(ids_[k]));mean+=c;sq+=c.cwiseProduct(c);}
    const double cnt=double(last-first);Eigen::VectorXd var=sq/cnt-(mean/cnt).cwiseProduct(mean/cnt);
    Eigen::Index dim;var.maxCoeff(&dim);
    if(!(var[dim]>0))return id;
    const auto mid=first+(last-first)/2;
    std::nth_element(ids_.begin()+static_cast<std::ptrdiff_t>(first),ids_.begin()+static_cast<std::ptrdiff_t>(mid),ids_.begin()+static_cast<std::ptrdiff_t>(last),
      [&](std::size_t a,std::size_t b){return rotated_(dim,static_cast<Eigen::Index>(a))<rotated_(dim,static_cast<Eigen::Index>(b));});
    const double split=rotated_(dim,static_cast<Eigen::Index>(ids_[mid]));
    const auto left=build(first,mid),right=build(mid,last);
    nodes_[static_cast<std::size_t>(id)].left=left;nodes_[static_cast<std::size_t>(id)].right=right;
    nodes_[static_cast<std::size_t>(id)].dim=dim;nodes_[static_cast<std::size_t>(id)].split=split;
    return id;
  }
  void search(std::ptrdiff_t id,const Eigen::VectorXd& q,const Eigen::VectorXd& rq,Eigen::VectorXd& offset,double bound,double margin,std::size_t& best,double& d) const {
    const auto& n=nodes_[static_cast<std::size_t>(id)];
    if(n.left<0){
      const auto rows=data_.rows();
      for(auto k=n.first;k<n.last;++k){
        const auto j=ids_[k];const double* x=data_.data()+static_cast<Eigen::Index>(j)*rows;
        // Partial sums only grow, so stopping above d never drops a candidate
        // that could win or tie.
        double e=0;Eigen::Index r=0;
        for(;r<rows&&e<=d;++r){const double t=x[r]-q[r];e+=t*t;}
        if(r<rows)continue;
        if(e<d||(e==d&&j<best)){d=e;best=j;}
      }
      return;
    }
    const double diff=rq[n.dim]-n.split;
    const auto near=diff<0?n.left:n.right,far=diff<0?n.right:n.left;
    search(near,q,rq,offset,bound,margin,best,d);
    // Left values are <= split and right values >= split, so every point in the
    // far cell is at least |diff| away on this dimension, in addition to the
    // offsets already crossed on other dimensions (each dimension keeps its
    // largest crossing). Rounding in this lower bound is covered by visiting on
    // a small relative margin; equality is visited for index ties.
    const double previous=offset[n.dim];
    const double far_bound=bound-previous*previous+diff*diff;
    if(far_bound-margin<=d){offset[n.dim]=diff;search(far,q,rq,offset,far_bound,margin,best,d);offset[n.dim]=previous;}
  }
};
// Nearest usable `pool` column for every usable `queries` column (SIZE_MAX for
// unusable queries).
template<class A,class B>
std::vector<std::size_t> nearest_features(const Eigen::MatrixBase<A>& queries,const Eigen::MatrixBase<B>& pool,
                                          const std::vector<unsigned char>& pool_ok,const std::vector<unsigned char>& query_ok,std::size_t threads) {
  const auto n=static_cast<std::size_t>(queries.cols());
  const FeatureTree tree(pool,pool_ok);
  std::vector<std::size_t> best(n,std::numeric_limits<std::size_t>::max());
  const std::size_t chunks=std::max<std::size_t>(1,std::min<std::size_t>(n,64));
  parallel_for(chunks,[&](std::size_t chunk){
    for(auto i=n*chunk/chunks;i<n*(chunk+1)/chunks;++i)if(query_ok[i])best[i]=tree.nearest(queries.col(static_cast<Eigen::Index>(i)));
  },threads==0?0:std::min(threads,chunks));
  return best;
}
}

template<class S,class T,class FS,class FT>
FeatureRANSACResult feature_ransac(const PointCloud<S>& source,const Eigen::MatrixBase<FS>& source_features,
                                   const PointCloud<T>& target,const Eigen::MatrixBase<FT>& target_features,
                                   const FeatureRANSACOptions& options={}) {
  const auto n=source.size(),m=target.size();
  if(static_cast<std::size_t>(source_features.cols())!=n||static_cast<std::size_t>(target_features.cols())!=m||
     source_features.rows()!=target_features.rows()||source_features.rows()==0)
    throw std::invalid_argument("feature_ransac needs one feature column per point with equal dimensions");
  if(!std::isfinite(options.max_correspondence_distance)||!(options.max_correspondence_distance>0)||options.max_iterations==0||
     !(options.confidence>0&&options.confidence<1)||!(options.edge_length_ratio>=0&&options.edge_length_ratio<1))
    throw std::invalid_argument("invalid feature_ransac options");
  if(!source.points.allFinite()||!target.points.allFinite())throw std::invalid_argument("feature_ransac needs finite coordinates");
  std::vector<unsigned char> source_ok(n),target_ok(m);
  for(std::size_t i=0;i<n;++i)source_ok[i]=source_features.col(static_cast<Eigen::Index>(i)).allFinite();
  for(std::size_t j=0;j<m;++j)target_ok[j]=target_features.col(static_cast<Eigen::Index>(j)).allFinite();
  const auto forward=detail::nearest_features(source_features,target_features,target_ok,source_ok,options.threads);
  std::vector<std::size_t> backward;
  if(options.mutual)backward=detail::nearest_features(target_features,source_features,source_ok,target_ok,options.threads);
  FeatureRANSACResult result;
  for(std::size_t i=0;i<n;++i){
    const auto j=forward[i];
    if(j==std::numeric_limits<std::size_t>::max())continue;
    if(options.mutual&&backward[j]!=i)continue;
    result.matches.emplace_back(i,j);
  }
  const std::size_t c=result.matches.size();
  if(c<3)return result;
  std::vector<Eigen::Vector3d> from(c),to(c);
  for(std::size_t k=0;k<c;++k){
    from[k]=source.points.col(static_cast<Eigen::Index>(result.matches[k].first)).template cast<double>();
    to[k]=target.points.col(static_cast<Eigen::Index>(result.matches[k].second)).template cast<double>();
  }
  const double limit2=options.max_correspondence_distance*options.max_correspondence_distance;
  struct Score {std::size_t inliers=0;double error=std::numeric_limits<double>::infinity();Eigen::Matrix4d t=Eigen::Matrix4d::Identity();};
  auto evaluate=[&](const Eigen::Matrix4d& t){
    Score s;s.t=t;s.error=0;
    const Eigen::Matrix3d r=t.topLeftCorner<3,3>();const Eigen::Vector3d p=t.topRightCorner<3,1>();
    for(std::size_t k=0;k<c;++k){const double e=(r*from[k]+p-to[k]).squaredNorm();if(e<=limit2){++s.inliers;s.error+=e;}}
    return s;
  };
  auto better=[](const Score& a,const Score& b){return a.inliers>b.inliers||(a.inliers==b.inliers&&a.error<b.error);};
  // Hypotheses are drawn sequentially from one seeded generator and scored in
  // fixed batches; the batch reduction keeps the earliest best, so the result
  // does not depend on the thread count.
  constexpr std::size_t kBatch=256;
  std::uint64_t state=options.seed;Score best;std::size_t drawn=0;
  std::vector<std::array<std::size_t,3>> batch(kBatch);std::vector<Score> scores(kBatch);
  std::size_t needed=options.max_iterations;
  while(drawn<std::min(needed,options.max_iterations)){
    const std::size_t count=std::min(kBatch,std::min(needed,options.max_iterations)-drawn);
    for(std::size_t h=0;h<count;++h){
      auto& s=batch[h];s[0]=detail::uniform_index(state,c);
      do s[1]=detail::uniform_index(state,c);while(s[1]==s[0]);
      do s[2]=detail::uniform_index(state,c);while(s[2]==s[0]||s[2]==s[1]);
    }
    const std::size_t chunks=std::min<std::size_t>(count,64);
    parallel_for(chunks,[&](std::size_t chunk){
      for(auto h=count*chunk/chunks;h<count*(chunk+1)/chunks;++h){
        scores[h]=Score{};
        const auto& s=batch[h];
        if(options.edge_length_ratio>0){
          bool similar=true;
          for(int e=0;e<3&&similar;++e){
            const auto u=s[e],v=s[(e+1)%3];
            const double ds=(from[u]-from[v]).norm(),dt=(to[u]-to[v]).norm();
            similar=ds>=dt*options.edge_length_ratio&&dt>=ds*options.edge_length_ratio;
          }
          if(!similar)continue;
        }
        const auto fit=detail::rigid_fit({from[s[0]],from[s[1]],from[s[2]]},{to[s[0]],to[s[1]],to[s[2]]});
        if(fit)scores[h]=evaluate(*fit);
      }
    },options.threads==0?0:std::min(options.threads,chunks));
    for(std::size_t h=0;h<count;++h)if(better(scores[h],best))best=scores[h];
    drawn+=count;
    if(best.inliers>=3){
      const double w=static_cast<double>(best.inliers)/static_cast<double>(c),p=w*w*w;
      if(p>=1)needed=drawn;
      else{
        const double k=std::log(1-options.confidence)/std::log(1-p);
        if(std::isfinite(k))needed=std::max(drawn,static_cast<std::size_t>(std::min(k,static_cast<double>(options.max_iterations))));
      }
    }
  }
  result.iterations=drawn;
  if(best.inliers<3)return result;
  // Refit on the inliers, keeping the refit only if it scores at least as well.
  std::vector<Eigen::Vector3d> fi,ti;
  {const Eigen::Matrix4d bt=best.t;const Eigen::Matrix3d r=bt.topLeftCorner<3,3>();const Eigen::Vector3d p=bt.topRightCorner<3,1>();
   for(std::size_t k=0;k<c;++k)if((r*from[k]+p-to[k]).squaredNorm()<=limit2){fi.push_back(from[k]);ti.push_back(to[k]);}}
  if(const auto refit=detail::rigid_fit(fi,ti)){const auto s=evaluate(*refit);if(!better(best,s))best=s;}
  result.transformation=best.t;result.correspondences=best.inliers;
  result.fitness=static_cast<double>(best.inliers)/static_cast<double>(c);
  result.rmse=std::sqrt(best.error/static_cast<double>(best.inliers));
  result.converged=true;
  return result;
}
}
