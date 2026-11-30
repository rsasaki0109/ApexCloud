#pragma once
#include <apexcloud/spatial/kdtree.hpp>
#include <apexcloud/parallel/parallel.hpp>
#include <Eigen/Eigenvalues>
#include <limits>

namespace apexcloud {
struct NormalEstimation {
  Eigen::Matrix<double,3,Eigen::Dynamic> normals;
  Eigen::VectorXd curvature;
  std::vector<unsigned char> valid;
};
// Includes the query point in k neighbors. Degenerate neighborhoods return valid=0
// and NaN normal/curvature. Orient normals toward viewpoint, when provided.
template<class S>
NormalEstimation estimate_normals(const PointCloud<S>& cloud, std::size_t k=20,
  std::optional<Eigen::Vector3d> viewpoint=std::nullopt, std::size_t threads=1) {
  if (k<3) throw std::invalid_argument("normal estimation requires k >= 3");
  if (viewpoint && !viewpoint->allFinite()) throw std::invalid_argument("nonfinite viewpoint");
  KDTree<S> tree(cloud,16,threads);
  NormalEstimation result;
  result.normals.resize(3,static_cast<Eigen::Index>(cloud.size()));
  result.curvature.resize(static_cast<Eigen::Index>(cloud.size()));
  result.normals.setConstant(std::numeric_limits<double>::quiet_NaN());
  result.curvature.setConstant(std::numeric_limits<double>::quiet_NaN());
  result.valid.resize(cloud.size(),0);
  // Fixed chunks with one reusable query workspace each; results do not depend
  // on the thread count.
  const std::size_t chunks=std::max<std::size_t>(1,std::min<std::size_t>(cloud.size(),64));
  parallel_for(chunks,[&](std::size_t chunk) {
   typename KDTree<S>::QueryWorkspace workspace;workspace.reserve(k);
   for(auto i=cloud.size()*chunk/chunks;i<cloud.size()*(chunk+1)/chunks;++i) {
    Eigen::Vector3d query=cloud.points.col(static_cast<Eigen::Index>(i)).template cast<double>();
    const auto& neighbors=tree.knn_into(query,k,workspace);
    if (neighbors.size()<3) continue;
    Eigen::Vector3d mean=Eigen::Vector3d::Zero();
    Eigen::Matrix3d moment=Eigen::Matrix3d::Zero();
    std::size_t n=0;
    for (const auto& neighbor:neighbors) {
      Eigen::Vector3d p=cloud.points.col(static_cast<Eigen::Index>(neighbor.index)).template cast<double>();
      const Eigen::Vector3d delta=p-mean;
      mean+=delta/static_cast<double>(++n);
      moment.noalias()+=delta*(p-mean).transpose();
    }
    moment/=static_cast<double>(n);
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(moment);
    if (solver.info()!=Eigen::Success || !solver.eigenvalues().allFinite()) continue;
    const Eigen::Vector3d eigen=solver.eigenvalues().cwiseMax(0);
    if (!(eigen[2]>0) || eigen[1]<=eigen[2]*1e-12) continue; // line or single point
    Eigen::Vector3d normal=solver.eigenvectors().col(0);
    if (viewpoint && normal.dot(*viewpoint-query)<0) normal=-normal;
    result.normals.col(static_cast<Eigen::Index>(i))=normal;
    result.curvature[static_cast<Eigen::Index>(i)]=eigen[0]/eigen.sum();
    result.valid[i]=1;
   }
  },threads==0?0:std::min(threads,chunks));
  return result;
}
}
