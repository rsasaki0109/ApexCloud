// SPDX-License-Identifier: MIT
// PCD interoperability check against PCL (benchmark-only dependency, built with
// -DAPEXCLOUD_BENCHMARK_PCL=ON). Usage:
//   apexcloud_pcd_pcl_interop <cloud.ply> <scratch-dir>
// 1. XYZI in binary_compressed: PCL writes, ApexCloud must read bit-exactly;
//    ApexCloud writes, PCL must read the same values.
// 2. XYZ + a 33-element "fpfh" field (COUNT 33, as PCL's FPFHSignature33
//    writes it) in ascii, binary and binary_compressed, both directions.
// Exit code 0 only if every check matches.
#include <apexcloud/io/io.hpp>
#include <pcl/PCLPointCloud2.h>
#include <pcl/common/io.h>
#include <pcl/conversions.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <string>

namespace {
bool xyzi(const apexcloud::PointCloud<float>& source,const std::string& dir) {
  auto c=source;const auto n=c.size();
  if(!c.attributes.contains("intensity")){c.attributes["intensity"].resize(1,static_cast<Eigen::Index>(n));for(std::size_t i=0;i<n;++i)c.attributes["intensity"](0,static_cast<Eigen::Index>(i))=float(i%251);}
  for(auto it=c.attributes.begin();it!=c.attributes.end();)it=it->first=="intensity"?std::next(it):c.attributes.erase(it);
  pcl::PointCloud<pcl::PointXYZI> p;p.resize(n);
  for(std::size_t i=0;i<n;++i){p[i].x=c.points(0,i);p[i].y=c.points(1,i);p[i].z=c.points(2,i);p[i].intensity=c.attributes.at("intensity")(0,i);}
  pcl::io::savePCDFileBinaryCompressed(dir+"/pcl.pcd",p);
  auto a=apexcloud::read_pcd<float>(dir+"/pcl.pcd");bool ok=a.size()==n;
  for(std::size_t i=0;ok&&i<n;++i)ok=std::memcmp(&a.points(0,i),&p[i].x,4)==0&&std::memcmp(&a.points(1,i),&p[i].y,4)==0&&std::memcmp(&a.points(2,i),&p[i].z,4)==0&&a.attributes.at("intensity")(0,i)==p[i].intensity;
  apexcloud::write_pcd(dir+"/apex.pcd",c,apexcloud::IoEncoding::binary_compressed);
  pcl::PointCloud<pcl::PointXYZI> q;bool ok2=pcl::io::loadPCDFile(dir+"/apex.pcd",q)==0&&q.size()==n;
  for(std::size_t i=0;ok2&&i<n;++i)ok2=q[i].x==c.points(0,i)&&q[i].y==c.points(1,i)&&q[i].z==c.points(2,i)&&q[i].intensity==c.attributes.at("intensity")(0,i);
  std::cout<<"xyzi binary_compressed: PCL->ApexCloud "<<(ok?"bit-exact":"MISMATCH")<<", ApexCloud->PCL "<<(ok2?"exact":"MISMATCH")<<" ("<<n<<" points)\n";
  return ok&&ok2;
}
bool fpfh(const apexcloud::PointCloud<float>& source,const std::string& dir) {
  const std::size_t n=std::min<std::size_t>(source.size(),20000);bool all=true;
  apexcloud::PointCloud<float> c(n);c.points=source.points.leftCols(static_cast<Eigen::Index>(n));
  c.attributes["fpfh"].resize(33,static_cast<Eigen::Index>(n));
  for(std::size_t i=0;i<n;++i)for(int b=0;b<33;++b)c.attributes["fpfh"](b,static_cast<Eigen::Index>(i))=float((i*33+static_cast<std::size_t>(b))%997)*0.25f;
  pcl::PointCloud<pcl::PointXYZ> xyz;pcl::PointCloud<pcl::FPFHSignature33> hist;xyz.resize(n);hist.resize(n);
  for(std::size_t i=0;i<n;++i){xyz[i].x=c.points(0,i);xyz[i].y=c.points(1,i);xyz[i].z=c.points(2,i);for(int b=0;b<33;++b)hist[i].histogram[b]=c.attributes["fpfh"](b,static_cast<Eigen::Index>(i));}
  pcl::PCLPointCloud2 a,b,merged;pcl::toPCLPointCloud2(xyz,a);pcl::toPCLPointCloud2(hist,b);pcl::concatenateFields(a,b,merged);
  auto same=[&](const pcl::PointCloud<pcl::PointXYZ>& x,const pcl::PointCloud<pcl::FPFHSignature33>& h){
    if(x.size()!=n||h.size()!=n)return false;
    for(std::size_t i=0;i<n;++i){if(x[i].x!=c.points(0,i)||x[i].y!=c.points(1,i)||x[i].z!=c.points(2,i))return false;
      for(int k=0;k<33;++k)if(h[i].histogram[k]!=c.attributes.at("fpfh")(k,static_cast<Eigen::Index>(i)))return false;}
    return true;};
  for(auto [label,encoding]:{std::pair{"ascii",apexcloud::IoEncoding::ascii},std::pair{"binary",apexcloud::IoEncoding::binary},std::pair{"binary_compressed",apexcloud::IoEncoding::binary_compressed}}) {
    pcl::PCDWriter writer;const std::string pf=dir+"/pcl_fpfh.pcd",af=dir+"/apex_fpfh.pcd";
    if(encoding==apexcloud::IoEncoding::binary_compressed)writer.writeBinaryCompressed(pf,merged);
    else if(encoding==apexcloud::IoEncoding::binary)writer.writeBinary(pf,merged);
    // PCL's default ASCII precision (8 significant digits) does not round-trip
    // every float, so the check asks for 9 (max_digits10) to compare exactly.
    else writer.writeASCII(pf,merged,Eigen::Vector4f::Zero(),Eigen::Quaternionf::Identity(),9);
    const auto r=apexcloud::read_pcd<float>(pf);
    const bool ok=r.size()==n&&r.points==c.points&&r.attributes.size()==1&&r.attributes.at("fpfh")==c.attributes.at("fpfh");
    if(!ok&&r.size()==n){Eigen::Index bad=-1;for(Eigen::Index i=0;i<static_cast<Eigen::Index>(n)&&bad<0;++i)if(r.points.col(i)!=c.points.col(i))bad=i;
      if(bad>=0)std::cerr<<"  first xyz mismatch at "<<bad<<": "<<std::setprecision(9)<<r.points.col(bad).transpose()<<" vs "<<c.points.col(bad).transpose()<<'\n';
      else std::cerr<<"  xyz equal; fpfh max diff "<<(r.attributes.at("fpfh")-c.attributes.at("fpfh")).cwiseAbs().maxCoeff()<<'\n';}
    apexcloud::write_pcd(af,c,encoding);
    pcl::PCLPointCloud2 back;pcl::PointCloud<pcl::PointXYZ> bx;pcl::PointCloud<pcl::FPFHSignature33> bh;
    bool ok2=pcl::io::loadPCDFile(af,back)==0;if(ok2){pcl::fromPCLPointCloud2(back,bx);pcl::fromPCLPointCloud2(back,bh);ok2=same(bx,bh);}
    std::cout<<"xyz+fpfh33 "<<label<<": PCL->ApexCloud "<<(ok?"exact":"MISMATCH")<<", ApexCloud->PCL "<<(ok2?"exact":"MISMATCH")<<" ("<<n<<" points)\n";
    all=all&&ok&&ok2;
  }
  return all;
}
} // namespace

int main(int argc,char** argv){
  if(argc!=3){std::cerr<<"usage: apexcloud_pcd_pcl_interop <cloud.ply> <scratch-dir>\n";return 2;}
  try{const auto c=apexcloud::read_ply<float>(argv[1]);const bool a=xyzi(c,argv[2]);const bool b=fpfh(c,argv[2]);return a&&b?0:1;}
  catch(const std::exception& e){std::cerr<<"interop check failed: "<<e.what()<<'\n';return 1;}
}
