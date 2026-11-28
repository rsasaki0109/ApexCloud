#include <apexcloud/segmentation/segmentation.hpp>
#include <iostream>
#include <stdexcept>
static void check(bool ok) {if(!ok)throw std::runtime_error("segmentation check failed");}
int main() {
  apexcloud::PointCloud<double> cloud(106);
  for(int i=0;i<100;++i)cloud.points.col(i)<<i%10,i/10,3;
  for(int i=100;i<106;++i)cloud.points.col(i)<<i,i*i,-i;
  auto plane=apexcloud::segment_plane(cloud,0.001,300);
  check(plane && plane->inliers.size()==100 && std::abs(std::abs(plane->normal[2])-1)<1e-10);
  check(std::abs(std::abs(plane->offset)-3)<1e-10);
  apexcloud::PointCloud<double> clusters(7);
  clusters.points<<0,0.1,0.2,10,10.1,10.2,100,
                   0,0,0,0,0,0,0,
                   0,0,0,0,0,0,0;
  auto result=apexcloud::euclidean_clusters(clusters,0.15,2);
  check(result.size()==2 && result[0]==std::vector<std::size_t>({0,1,2}) && result[1].size()==3);
  auto labels=apexcloud::dbscan(clusters,0.15,3);
  check(labels[0]==0 && labels[1]==0 && labels[2]==0 && labels[3]==1 && labels[5]==1 && labels[6]==-1);
  apexcloud::PointCloud<float> line(6);
  for(int i=0;i<6;++i)line.points.col(i)<<i,0,0;
  check(!apexcloud::segment_plane(line,0.01));
  check(apexcloud::dbscan(apexcloud::PointCloud<float>{},1,2).empty());
  bool threw=false;try{apexcloud::segment_plane(cloud,-1);}catch(const std::invalid_argument&){threw=true;}
  check(threw);std::cout<<"segmentation passed\n";
}
