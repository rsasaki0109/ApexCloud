#include <apexcloud/geometry/geometry.hpp>
#include <apexcloud/features/normals.hpp>
#include <apexcloud/spatial/kdtree.hpp>
#include <algorithm>
#include <iostream>
#include <random>
#include <stdexcept>
static void check(bool ok) { if(!ok) throw std::runtime_error("geometry check failed"); }
int main() {
  apexcloud::PointCloud<double> plane(25);
  for(int y=0;y<5;++y)for(int x=0;x<5;++x)plane.points.col(y*5+x)<<x,y,2;
  const auto fit=apexcloud::pca(plane);
  check(fit.centroid.isApprox(Eigen::Vector3d(2,2,2),1e-12));
  check(fit.eigenvalues.isApprox(Eigen::Vector3d(0,2,2),1e-12));
  const auto normals=apexcloud::estimate_normals(plane,9,Eigen::Vector3d(0,0,10),3);
  const auto serial=apexcloud::estimate_normals(plane,9,Eigen::Vector3d(0,0,10));
  check(normals.normals.isApprox(serial.normals,1e-12));
  for(std::size_t i=0;i<plane.size();++i) {
    check(normals.valid[i] && std::abs(normals.normals(2,i)-1)<1e-12);
    check(std::abs(normals.curvature[i])<1e-12);
  }
  check(std::abs(apexcloud::point_plane_distance({1,2,4},{0,0,2},-4)-2)<1e-12);
  check(std::abs(apexcloud::point_line_distance({1,2,4},{0,0,0},{0,0,1})-std::sqrt(5))<1e-12);
  apexcloud::PointCloud<float> line(5);
  for(int i=0;i<5;++i)line.points.col(i)<<i,0,0;
  auto invalid=apexcloud::estimate_normals(line,5);
  for(auto value:invalid.valid)check(!value);
  auto empty=apexcloud::estimate_normals(apexcloud::PointCloud<float>{},3);
  check(empty.valid.empty());
  bool threw=false;try{apexcloud::estimate_normals(plane,2);}catch(const std::invalid_argument&){threw=true;}
  check(threw);
  // Normals against independent references: points on a tilted plane give its
  // normal; on a sphere the k-neighbour normal is close to radial; everywhere
  // the result matches a two-pass covariance solved by the iterative eigensolver
  // (the closed-form path and its near-degenerate fallback). Huge coordinates
  // whose sum overflows still give finite normals.
  {
    std::mt19937_64 rng(4242);std::uniform_real_distribution<double> u(-1,1);
    const Eigen::Vector3d n0=Eigen::Vector3d(0.3,-0.5,0.8).normalized();
    const Eigen::Vector3d a=n0.unitOrthogonal(),b=n0.cross(a);
    apexcloud::PointCloud<double> tilted(2000),sphere(4000),needle(2000);
    for(int i=0;i<2000;++i)tilted.points.col(i)=7.0*n0+3*u(rng)*a+3*u(rng)*b;
    for(int i=0;i<4000;++i){Eigen::Vector3d v(u(rng),u(rng),u(rng));if(v.norm()<1e-3){--i;continue;}sphere.points.col(i)=5*v.normalized();}
    // Thin cylinders: the two smallest covariance eigenvalues are nearly equal.
    for(int i=0;i<2000;++i){const double t=6.28318530717958648*u(rng);needle.points.col(i)<<10*u(rng),1e-3*std::cos(t),1e-3*std::sin(t)*(1+1e-6*u(rng));}
    auto reference=[](const apexcloud::PointCloud<double>& c,std::size_t i,std::size_t k){
      const apexcloud::KDTree<double> tree(c);const auto hits=tree.knn(c.points.col(static_cast<Eigen::Index>(i)),k);
      Eigen::Vector3d m=Eigen::Vector3d::Zero();for(const auto& h:hits)m+=c.points.col(static_cast<Eigen::Index>(h.index));m/=static_cast<double>(hits.size());
      Eigen::Matrix3d cov=Eigen::Matrix3d::Zero();for(const auto& h:hits){const Eigen::Vector3d d=c.points.col(static_cast<Eigen::Index>(h.index))-m;cov+=d*d.transpose();}
      return Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d>(cov/static_cast<double>(hits.size()));
    };
    const auto t=apexcloud::estimate_normals(tilted,12);
    for(std::size_t i=0;i<tilted.size();++i)check(t.valid[i]&&std::abs(std::abs(t.normals.col(static_cast<Eigen::Index>(i)).dot(n0))-1)<1e-12&&t.curvature[static_cast<Eigen::Index>(i)]<1e-12);
    const auto s=apexcloud::estimate_normals(sphere,10,Eigen::Vector3d::Zero(),2);
    for(std::size_t i=0;i<sphere.size();i+=13){
      const Eigen::Vector3d radial=sphere.points.col(static_cast<Eigen::Index>(i)).normalized();
      check(s.valid[i]&&s.normals.col(static_cast<Eigen::Index>(i)).dot(radial)<-0.95);  // oriented to the centre
      const auto ref=reference(sphere,i,10);
      check(std::abs(std::abs(ref.eigenvectors().col(0).dot(s.normals.col(static_cast<Eigen::Index>(i))))-1)<1e-12);
      check(std::abs(s.curvature[static_cast<Eigen::Index>(i)]-ref.eigenvalues()[0]/ref.eigenvalues().sum())<1e-12);
    }
    const auto nd=apexcloud::estimate_normals(needle,8);
    for(std::size_t i=0;i<needle.size();i+=7){
      if(!nd.valid[i])continue;
      const auto ref=reference(needle,i,8);const auto e=ref.eigenvalues();
      if(e[1]-e[0]<1e-6*e[2])continue;  // the normal itself is ill-conditioned here
      check(std::abs(std::abs(ref.eigenvectors().col(0).dot(nd.normals.col(static_cast<Eigen::Index>(i))))-1)<1e-9);
    }
    apexcloud::PointCloud<double> huge=tilted;huge.points.array()+=1.5e308;huge.points.row(0).array()-=3e307;
    // Coordinates near 1.5e308 lose the plane's detail, but the overflowing
    // neighbour sum must not produce NaN normals for valid neighbourhoods.
    const auto h=apexcloud::estimate_normals(huge,12);
    for(std::size_t i=0;i<huge.size();++i)if(h.valid[i])check(h.normals.col(static_cast<Eigen::Index>(i)).allFinite());
  }
  std::cout<<"geometry passed\n";
}
