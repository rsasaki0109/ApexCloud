#include <apexcloud/geometry/geometry.hpp>
#include <apexcloud/features/normals.hpp>
#include <iostream>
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
  check(threw);std::cout<<"geometry passed\n";
}
