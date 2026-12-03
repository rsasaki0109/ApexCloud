#include <apexcloud/features/fpfh.hpp>
#include <apexcloud/features/normals.hpp>
#include <cmath>
#include <iostream>
#include <numbers>
#include <random>
#include <stdexcept>
static void check(bool ok) { if(!ok) throw std::runtime_error("features check failed"); }
template<class F> static void invalid(F&& f){bool threw=false;try{f();}catch(const std::invalid_argument&){threw=true;}check(threw);}
using apexcloud::PointCloud;

int main() {
  using apexcloud::detail::pair_features;
  // Pair features, analytical cases.
  {
    // Coplanar points with equal normals: f1 = f2 = f3 = 0.
    const auto f=pair_features({0,0,0},{0,0,1},{1,0,0},{0,0,1});
    check(f.ok&&std::abs(f.f1)<1e-15&&std::abs(f.f2)<1e-15&&std::abs(f.f3)<1e-15);
    // Source normal (sin s, 0, cos s), target (sin t, 0, cos t), d = +x with
    // |sin t| < |sin s| (no swap): u = n_s, v = (0,-1,0), w = (cos s, 0, -sin s),
    // so f1 = atan2(sin(t-s), cos(t-s)) = t - s, f2 = 0 and f3 = sin s.
    const double s=0.9;
    for(double t:{0.1,0.7,-0.5}){
      const auto g=pair_features({0,0,0},{std::sin(s),0,std::cos(s)},{2,0,0},{std::sin(t),0,std::cos(t)});
      check(g.ok&&std::abs(g.f1-(t-s))<1e-12&&std::abs(g.f2)<1e-12&&std::abs(g.f3-std::sin(s))<1e-12);
    }
    // Normal tilted towards v = -y: f2 = v . n_t = sin t.
    for(double t:{0.3,-0.9}){
      const auto g=pair_features({0,0,0},{0,0,1},{1,0,0},{0,-std::sin(t),std::cos(t)});
      check(g.ok&&std::abs(g.f2-std::sin(t))<1e-12);
    }
    // f3 is the cosine between the source normal and the line.
    const auto h=pair_features({0,0,0},Eigen::Vector3d(1,0,1).normalized(),{3,0,0},{0,0,1});
    // Source chosen by the smaller angle to the line: n1 (45 deg) vs n2 (90 deg) -> n1.
    check(h.ok&&std::abs(h.f3-std::sqrt(0.5))<1e-12);
    // Symmetric in the pair order (the source choice is order independent).
    std::mt19937_64 rng(5);std::normal_distribution<double> g(0,1);
    for(int i=0;i<200;++i){
      const Eigen::Vector3d p1(g(rng),g(rng),g(rng)),p2(g(rng),g(rng),g(rng));
      const Eigen::Vector3d n1=Eigen::Vector3d(g(rng),g(rng),g(rng)).normalized(),n2=Eigen::Vector3d(g(rng),g(rng),g(rng)).normalized();
      const auto a=pair_features(p1,n1,p2,n2),b=pair_features(p2,n2,p1,n1);
      check(a.ok&&b.ok&&std::abs(a.f1-b.f1)<1e-9&&std::abs(a.f2-b.f2)<1e-9&&std::abs(a.f3-b.f3)<1e-9);
      check(a.f1>=-std::numbers::pi&&a.f1<=std::numbers::pi&&std::abs(a.f2)<=1+1e-12&&std::abs(a.f3)<=1+1e-12);
    }
    // Degenerate: coincident points, normal parallel to the line.
    check(!pair_features({1,1,1},{0,0,1},{1,1,1},{0,0,1}).ok);
    check(!pair_features({0,0,0},{1,0,0},{1,0,0},{1,0,0}).ok);
  }
  // Interior points of a planar grid with up normals: all mass in the centre bins.
  {
    PointCloud<double> plane(21*21);Eigen::Matrix<double,3,Eigen::Dynamic> normals(3,21*21);
    for(int y=0;y<21;++y)for(int x=0;x<21;++x){plane.points.col(y*21+x)<<x*0.1,y*0.1,0;normals.col(y*21+x)<<0,0,1;}
    const auto r=apexcloud::compute_fpfh(plane,normals,0.25);
    const int centre=10*21+10;
    check(r.valid[centre]);
    for(int b=0;b<33;++b){
      const double expected=(b==5||b==16||b==27)?100.0:0.0;
      check(std::abs(r.histograms(b,centre)-expected)<1e-9);
    }
    // Each section of every valid histogram sums to 100 (or 0 when isolated).
    for(Eigen::Index i=0;i<r.histograms.cols();++i)for(int s=0;s<3;++s){
      const double sum=r.histograms.col(i).segment<11>(11*s).sum();check(std::abs(sum-100)<1e-9||sum==0);
    }
  }
  // Sphere: rigid-motion invariance (up to bin flips at boundaries), thread-count
  // equality, invalid normals excluded, and input validation.
  {
    std::mt19937_64 rng(11);std::normal_distribution<double> g(0,1);
    const std::size_t n=3000;PointCloud<double> sphere(n);Eigen::Matrix<double,3,Eigen::Dynamic> normals(3,n);
    for(std::size_t i=0;i<n;++i){Eigen::Vector3d v(g(rng),g(rng),g(rng));v.normalize();sphere.points.col(i)=2*v;normals.col(i)=v;}
    const auto a=apexcloud::compute_fpfh(sphere,normals,0.4,1),b=apexcloud::compute_fpfh(sphere,normals,0.4,4);
    check(a.histograms==b.histograms&&a.valid==b.valid);
    const Eigen::Matrix3d rot=Eigen::AngleAxisd(0.8,Eigen::Vector3d(1,2,3).normalized()).toRotationMatrix();
    PointCloud<double> moved=sphere;moved.points=(rot*sphere.points).colwise()+Eigen::Vector3d(5,-3,2);
    const auto c=apexcloud::compute_fpfh(moved,rot*normals,0.4,2);
    double worst=0,total=0;
    for(std::size_t i=0;i<n;++i){const double l1=(a.histograms.col(i)-c.histograms.col(i)).cwiseAbs().sum();worst=std::max(worst,l1);total+=l1;}
    check(total/n<1.0);  // mean L1 change below 1 of 300 total mass
    Eigen::Matrix<double,3,Eigen::Dynamic> holes=normals;holes.col(7).setConstant(std::numeric_limits<double>::quiet_NaN());
    const auto d=apexcloud::compute_fpfh(sphere,holes,0.4);
    check(!d.valid[7]&&std::isnan(d.histograms(0,7))&&d.valid[8]);
    invalid([&]{apexcloud::compute_fpfh(sphere,normals.leftCols(10),0.4);});
    invalid([&]{apexcloud::compute_fpfh(sphere,normals,0.0);});
    invalid([&]{apexcloud::compute_fpfh(sphere,normals,std::numeric_limits<double>::infinity());});
    const auto empty=apexcloud::compute_fpfh(PointCloud<double>{},Eigen::Matrix<double,3,Eigen::Dynamic>(3,0),0.4);
    check(empty.histograms.cols()==0);
  }
  // Normals from estimate_normals feed FPFH; invalid estimates stay excluded.
  {
    PointCloud<float> line(10);for(int i=0;i<10;++i)line.points.col(i)<<float(i),0,0;
    const auto est=apexcloud::estimate_normals(line,5);
    const auto r=apexcloud::compute_fpfh(line,est.normals,2.0);
    for(int i=0;i<10;++i)check(!r.valid[i]);
  }
  std::cout<<"features tests passed\n";
}
