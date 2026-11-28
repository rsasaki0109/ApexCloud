#pragma once
#include <apexcloud/spatial/kdtree.hpp>
#include <apexcloud/geometry/geometry.hpp>
#include <algorithm>
#include <numeric>
#include <random>

namespace apexcloud {
struct PlaneModel {
  Eigen::Vector3d normal=Eigen::Vector3d::Zero();
  double offset=0;
  std::vector<std::size_t> inliers;
};
// Deterministic random sampling for a fixed seed; rejects collinear triples.
// Returns nullopt if no nondegenerate plane has >=3 inliers. TLS refinement is
// accepted only if its threshold consensus does not shrink.
template<class S>
std::optional<PlaneModel> segment_plane(const PointCloud<S>& cloud, double threshold,
  std::size_t iterations=200, std::uint64_t seed=42) {
  if (!(threshold>0) || !std::isfinite(threshold) || iterations==0)
    throw std::invalid_argument("positive finite plane threshold and iterations required");
  if (!cloud.points.allFinite()) throw std::invalid_argument("nonfinite coordinates");
  if (cloud.size()<3) return std::nullopt;
  std::mt19937_64 rng(seed);
  std::uniform_int_distribution<std::size_t> pick(0,cloud.size()-1);
  PlaneModel best;
  auto consensus=[&](const Eigen::Vector3d& normal,double offset) {
    std::vector<std::size_t> result;
    for (std::size_t i=0;i<cloud.size();++i)
      if (std::abs(normal.dot(cloud.points.col(static_cast<Eigen::Index>(i)).template cast<double>())+offset)<=threshold)
        result.push_back(i);
    return result;
  };
  for (std::size_t iter=0;iter<iterations;++iter) {
    auto a=pick(rng),b=pick(rng),c=pick(rng);
    if (a==b || a==c || b==c) continue;
    Eigen::Vector3d p=cloud.points.col(static_cast<Eigen::Index>(a)).template cast<double>();
    Eigen::Vector3d u=cloud.points.col(static_cast<Eigen::Index>(b)).template cast<double>()-p;
    Eigen::Vector3d v=cloud.points.col(static_cast<Eigen::Index>(c)).template cast<double>()-p;
    const double un=u.stableNorm(),vn=v.stableNorm();
    if (!(un>0) || !(vn>0) || !std::isfinite(un) || !std::isfinite(vn)) continue;
    Eigen::Vector3d normal=(u/un).cross(v/vn);
    const double norm=normal.norm();
    if (norm<1e-12) continue;
    normal/=norm;
    const double offset=-normal.dot(p);
    auto inliers=consensus(normal,offset);
    if (inliers.size()>best.inliers.size()) best={normal,offset,std::move(inliers)};
  }
  if (best.inliers.size()<3) return std::nullopt;
  const auto fit=pca(extract_indices(cloud,best.inliers));
  if (fit.eigenvalues[1]>fit.eigenvalues[2]*1e-12) {
    Eigen::Vector3d normal=fit.eigenvectors.col(0);
    double offset=-normal.dot(fit.centroid);
    auto inliers=consensus(normal,offset);
    if (inliers.size()>=best.inliers.size()) best={normal,offset,std::move(inliers)};
  }
  return best;
}

template<class S>
std::vector<std::vector<std::size_t>> euclidean_clusters(const PointCloud<S>& cloud,
  double tolerance,std::size_t minimum_size=1,
  std::size_t maximum_size=std::numeric_limits<std::size_t>::max()) {
  if (!(tolerance>0) || !std::isfinite(tolerance) || minimum_size>maximum_size)
    throw std::invalid_argument("invalid clustering parameters");
  KDTree<S> tree(cloud);
  std::vector<unsigned char> visited(cloud.size(),0);
  std::vector<std::vector<std::size_t>> result;
  for (std::size_t root=0;root<cloud.size();++root) {
    if (visited[root]) continue;
    std::vector<std::size_t> component{root};visited[root]=1;
    for (std::size_t next=0;next<component.size();++next) {
      Eigen::Vector3d query=cloud.points.col(static_cast<Eigen::Index>(component[next])).template cast<double>();
      for (auto neighbor:tree.radius(query,tolerance))
        if (!visited[neighbor.index]) {visited[neighbor.index]=1;component.push_back(neighbor.index);}
    }
    if (component.size()>=minimum_size && component.size()<=maximum_size) {
      std::sort(component.begin(),component.end());result.push_back(std::move(component));
    }
  }
  return result;
}
// -1 noise, >=0 cluster; min_points includes the point itself. Border assignment
// follows input order, making ambiguity deterministic.
template<class S>
std::vector<std::ptrdiff_t> dbscan(const PointCloud<S>& cloud,double epsilon,
                                std::size_t min_points) {
  if (!(epsilon>0) || !std::isfinite(epsilon) || min_points==0)
    throw std::invalid_argument("invalid DBSCAN parameters");
  KDTree<S> tree(cloud);
  std::vector<std::ptrdiff_t> labels(cloud.size(),-2);
  std::ptrdiff_t label=0;
  for (std::size_t root=0;root<cloud.size();++root) {
    if (labels[root]!=-2) continue;
    auto neighbors=tree.radius(cloud.points.col(static_cast<Eigen::Index>(root)).template cast<double>(),epsilon);
    if (neighbors.size()<min_points) {labels[root]=-1;continue;}
    labels[root]=label;
    std::vector<std::size_t> queue;
    for (auto n:neighbors) if (labels[n.index]<0) {queue.push_back(n.index);labels[n.index]=label;}
    for (std::size_t j=0;j<queue.size();++j) {
      const auto current=queue[j];
      const auto local=tree.radius(cloud.points.col(static_cast<Eigen::Index>(current)).template cast<double>(),epsilon);
      if (local.size()<min_points) continue;
      for (auto n:local) {
        const auto old=labels[n.index];
        if (old<0) labels[n.index]=label;
        if (old==-2) queue.push_back(n.index);
      }
    }
    ++label;
  }
  return labels;
}
}
