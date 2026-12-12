// SPDX-License-Identifier: MIT
// PCD binary_compressed interoperability check against PCL (benchmark-only
// dependency, built with -DAPEXCLOUD_BENCHMARK_PCL=ON). Usage:
//   apexcloud_pcd_compressed_pcl_check <cloud.ply> <scratch-dir>
// PCL writes XYZI binary_compressed and ApexCloud must read it bit-exactly;
// ApexCloud writes binary_compressed and PCL must read the same values.
// Exit code 0 only if both directions match.
#include <apexcloud/io/io.hpp>
#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <iostream>
#include <cstring>
int main(int argc,char** argv){
  auto c=apexcloud::read_ply<float>(argv[1]); const std::string dir=argv[2];
  const auto n=c.size(); if(!c.attributes.contains("intensity")){c.attributes["intensity"].resize(1,n);for(std::size_t i=0;i<n;++i)c.attributes["intensity"](0,i)=float(i%251);}
  // PCL writes, ApexCloud reads.
  pcl::PointCloud<pcl::PointXYZI> p; p.resize(n);
  for(std::size_t i=0;i<n;++i){p[i].x=c.points(0,i);p[i].y=c.points(1,i);p[i].z=c.points(2,i);p[i].intensity=c.attributes.at("intensity")(0,i);}
  pcl::io::savePCDFileBinaryCompressed(dir+"/pcl.pcd",p);
  auto a=apexcloud::read_pcd<float>(dir+"/pcl.pcd"); bool ok=a.size()==n;
  for(std::size_t i=0;ok&&i<n;++i) ok=std::memcmp(&a.points(0,i),&p[i].x,4)==0&&std::memcmp(&a.points(1,i),&p[i].y,4)==0&&std::memcmp(&a.points(2,i),&p[i].z,4)==0&&a.attributes.at("intensity")(0,i)==p[i].intensity;
  std::cout<<"PCL->ApexCloud "<<(ok?"bit-exact":"MISMATCH")<<" ("<<n<<" points)\n";
  // ApexCloud writes, PCL reads.
  apexcloud::write_pcd(dir+"/apex.pcd",c,apexcloud::IoEncoding::binary_compressed);
  pcl::PointCloud<pcl::PointXYZI> q; bool ok2=pcl::io::loadPCDFile(dir+"/apex.pcd",q)==0&&q.size()==n;
  for(std::size_t i=0;ok2&&i<n;++i) ok2=q[i].x==c.points(0,i)&&q[i].y==c.points(1,i)&&q[i].z==c.points(2,i)&&q[i].intensity==c.attributes.at("intensity")(0,i);
  std::cout<<"ApexCloud->PCL "<<(ok2?"exact":"MISMATCH")<<"\n";
  apexcloud::write_pcd(dir+"/apex_raw.pcd",c,apexcloud::IoEncoding::binary);
  return ok&&ok2?0:1;
}
