#include <apexcloud/apexcloud.hpp>
#include <iostream>
int main(int argc,char**argv) {
 try {
  apexcloud::PointCloud<float> cloud;
  if(argc>1) cloud=apexcloud::read_pcd(argv[1]);
  else {cloud.resize(1000);for(int i=0;i<1000;++i)cloud.points.col(i)<<float(i%10),float((i/10)%10),float(i/100);}
  auto finite=apexcloud::remove_nonfinite(cloud);
  auto filtered=apexcloud::voxel_downsample(finite,0.5);
  auto normals=apexcloud::estimate_normals(filtered,20);
  apexcloud::KDTree tree(filtered);
  auto neighbors=tree.knn(Eigen::Vector3f(0,0,0),10);
  std::cout<<"points="<<cloud.size()<<" filtered="<<filtered.size()
           <<" normals="<<normals.valid.size()<<" neighbors="<<neighbors.size()<<'\n';
  if(argc>2)apexcloud::write_ply(argv[2],filtered,apexcloud::IoEncoding::binary);
 } catch(const std::exception&error) {std::cerr<<error.what()<<'\n';return 1;}
}
