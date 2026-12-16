#include <apexcloud/apexcloud.hpp>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <functional>
using Cloud=apexcloud::PointCloud<double>;
int main(int argc,char** argv){
  std::ifstream in(argv[1]);std::string line;std::vector<Cloud> f;
  while(std::getline(in,line)){std::istringstream s(line);std::string p;s>>p;auto scan=apexcloud::read_ply<double>(p);Cloud c(scan.size());c.points=scan.points;f.push_back(apexcloud::voxel_downsample(c,0.25));}
  using R=apexcloud::RegistrationResult;using M=Eigen::Matrix4d;
  std::vector<std::pair<const char*,std::function<R(const Cloud&,const Cloud&,const M&)>>> runs{
   {"gicp",[](auto& s,auto& t,auto& i){apexcloud::GICPOptions o;return apexcloud::gicp(s,t,o,i);}},
   {"vgicp1",[](auto& s,auto& t,auto& i){apexcloud::VGICPOptions o;o.neighbor_voxels=1;return apexcloud::vgicp(s,t,o,i);}},
   {"vgicp7",[](auto& s,auto& t,auto& i){apexcloud::VGICPOptions o;return apexcloud::vgicp(s,t,o,i);}},
   {"p2l",[](auto& s,auto& t,auto& i){apexcloud::PointToPlaneOptions o;return apexcloud::point_to_plane_icp(s,t,o,i);}},
   {"p2l_fixed",[](auto& s,auto& t,auto& i){apexcloud::PointToPlaneOptions o;o.max_iterations=30;o.translation_tolerance=o.rotation_tolerance=o.relative_cost_tolerance=0;return apexcloud::point_to_plane_icp(s,t,o,i);}},
   {"ndt",[](auto& s,auto& t,auto& i){apexcloud::NDTOptions o;return apexcloud::ndt(s,t,o,i);}},
  };
  for(auto& [name,fn]:runs){M v=M::Identity();
    for(std::size_t i=1;i<f.size();++i){auto r=fn(f[i],f[i-1],v);v=r.transformation;
      std::printf("%s %zu it %zu conv %d",name,i,r.iterations,int(r.converged));for(int k=0;k<12;++k)std::printf(" %a",r.transformation(k/4,k%4));std::printf("\n");}}
}
