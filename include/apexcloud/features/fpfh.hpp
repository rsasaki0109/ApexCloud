// SPDX-License-Identifier: MIT
#pragma once
#include <apexcloud/spatial/kdtree.hpp>
#include <apexcloud/parallel/parallel.hpp>
#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <stdexcept>
#include <vector>

namespace apexcloud {
// Fast Point Feature Histograms (Rusu, Blodow and Beetz, ICRA 2009): 33 values per
// point, three 11-bin sections for the Darboux-frame angles (f1, f2, f3).
//
// Definitions (independently implemented; they follow the published method and
// the conventions most libraries use, so outputs are comparable):
// - Pair features of (p_s, n_s) and (p_t, n_t), d = p_t - p_s: the source is the
//   point whose normal makes the smaller angle with the line; with u = n_s,
//   v = d x u / |d x u|, w = u x v: f1 = atan2(w . n_t, u . n_t), f2 = v . n_t and
//   f3 = u . d / |d| (sign following the chosen source).
// - SPFH(i): for every neighbour j != i within `radius`, the bins
//   floor(11 (f1 + pi) / (2 pi)), floor(11 (f2 + 1) / 2), floor(11 (f3 + 1) / 2)
//   (clamped to 0..10) each gain 100 / (neighbour count - 1); count includes i.
// - FPFH(i): sum over neighbours k with nonzero squared distance d2 of
//   SPFH(k) / d2, each section then scaled to sum to 100 (left at zero when
//   empty).
// Points whose normal is not finite (for example invalid NormalEstimation output)
// are left out of every neighbourhood and get NaN histograms. Neighbour sets are
// exact radius results (boundary included), so the output is deterministic and
// identical for any thread count.
struct FPFHResult {
  Eigen::Matrix<double,33,Eigen::Dynamic> histograms;
  std::vector<unsigned char> valid;
};

namespace detail {
struct PairFeatures { double f1,f2,f3; bool ok; };
inline PairFeatures pair_features(const Eigen::Vector3d& p1,const Eigen::Vector3d& n1,const Eigen::Vector3d& p2,const Eigen::Vector3d& n2) {
  Eigen::Vector3d d=p2-p1;const double length=d.norm();
  if(!(length>0))return {0,0,0,false};
  const double a1=n1.dot(d)/length,a2=n2.dot(d)/length;
  Eigen::Vector3d u=n1,target=n2;double f3=a1;
  if(std::acos(std::min(1.0,std::abs(a1)))>std::acos(std::min(1.0,std::abs(a2)))){u=n2;target=n1;d=-d;f3=-a2;}
  Eigen::Vector3d v=d.cross(u);const double vn=v.norm();
  if(!(vn>0))return {0,0,0,false};
  v/=vn;const Eigen::Vector3d w=u.cross(v);
  return {std::atan2(w.dot(target),u.dot(target)),v.dot(target),f3,true};
}
inline int feature_bin(double unit) {  // unit in [0, 1]
  const int b=static_cast<int>(std::floor(11.0*unit));
  return std::clamp(b,0,10);
}
}

template<class S,class N>
FPFHResult compute_fpfh(const PointCloud<S>& cloud,const Eigen::MatrixBase<N>& normals,double radius,std::size_t threads=1) {
  const auto n=cloud.size();
  if(normals.rows()!=3||static_cast<std::size_t>(normals.cols())!=n)throw std::invalid_argument("FPFH needs one 3D normal per point");
  if(!std::isfinite(radius)||!(radius>0))throw std::invalid_argument("FPFH radius must be positive and finite");
  if(!cloud.points.allFinite())throw std::invalid_argument("FPFH needs finite coordinates");
  std::vector<unsigned char> usable(n);
  for(std::size_t i=0;i<n;++i)usable[i]=normals.col(static_cast<Eigen::Index>(i)).allFinite();
  // Usable points only, so neighbourhoods never contain an invalid normal.
  std::vector<std::size_t> ids;for(std::size_t i=0;i<n;++i)if(usable[i])ids.push_back(i);
  PointCloud<double> kept(ids.size());Eigen::Matrix<double,3,Eigen::Dynamic> kept_normals(3,static_cast<Eigen::Index>(ids.size()));
  for(std::size_t j=0;j<ids.size();++j){
    kept.points.col(static_cast<Eigen::Index>(j))=cloud.points.col(static_cast<Eigen::Index>(ids[j])).template cast<double>();
    kept_normals.col(static_cast<Eigen::Index>(j))=normals.col(static_cast<Eigen::Index>(ids[j])).template cast<double>();
  }
  FPFHResult result;
  result.histograms.setConstant(33,static_cast<Eigen::Index>(n),std::numeric_limits<double>::quiet_NaN());
  result.valid.assign(n,0);
  if(ids.empty())return result;
  KDTree<double> tree(kept,16,threads);
  const std::size_t m=ids.size(),chunks=std::max<std::size_t>(1,std::min<std::size_t>(m,64));
  const std::size_t workers=threads==0?0:std::min(threads,chunks);
  constexpr double kInvTwoPi=0.5/std::numbers::pi;
  Eigen::Matrix<double,33,Eigen::Dynamic> spfh=Eigen::Matrix<double,33,Eigen::Dynamic>::Zero(33,static_cast<Eigen::Index>(m));
  parallel_for(chunks,[&](std::size_t chunk){
    KDTree<double>::QueryWorkspace w;
    for(auto i=m*chunk/chunks;i<m*(chunk+1)/chunks;++i){
      const Eigen::Vector3d p=kept.points.col(static_cast<Eigen::Index>(i)),ni=kept_normals.col(static_cast<Eigen::Index>(i));
      const auto& hits=tree.radius_into(p,radius,w);
      if(hits.size()<2)continue;
      const double increment=100.0/static_cast<double>(hits.size()-1);
      auto col=spfh.col(static_cast<Eigen::Index>(i));
      for(const auto& h:hits){
        if(h.index==i)continue;
        const auto f=detail::pair_features(p,ni,kept.points.col(static_cast<Eigen::Index>(h.index)),kept_normals.col(static_cast<Eigen::Index>(h.index)));
        if(!f.ok)continue;
        col[detail::feature_bin((f.f1+std::numbers::pi)*kInvTwoPi)]+=increment;
        col[11+detail::feature_bin((f.f2+1.0)*0.5)]+=increment;
        col[22+detail::feature_bin((f.f3+1.0)*0.5)]+=increment;
      }
    }
  },workers);
  parallel_for(chunks,[&](std::size_t chunk){
    KDTree<double>::QueryWorkspace w;
    for(auto i=m*chunk/chunks;i<m*(chunk+1)/chunks;++i){
      const auto& hits=tree.radius_into(kept.points.col(static_cast<Eigen::Index>(i)),radius,w);
      Eigen::Matrix<double,33,1> h=Eigen::Matrix<double,33,1>::Zero();
      for(const auto& x:hits){if(!(x.squared_distance>0))continue;h+=spfh.col(static_cast<Eigen::Index>(x.index))/x.squared_distance;}
      for(int s=0;s<3;++s){const double sum=h.segment<11>(11*s).sum();if(sum!=0)h.segment<11>(11*s)*=100.0/sum;}
      result.histograms.col(static_cast<Eigen::Index>(ids[i]))=h;
      result.valid[ids[i]]=1;
    }
  },workers);
  return result;
}
}
