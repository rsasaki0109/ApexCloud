// SPDX-License-Identifier: MIT
#include <apexcloud/io/io.hpp>
#include <chrono>
#include <iostream>
#include <functional>

namespace {
void check(bool v,const char* message) { if(!v) throw std::runtime_error(message); }
void rejects(const std::function<void()>& f) { bool caught=false; try {f();} catch(const std::exception&) {caught=true;} check(caught,"expected malformed input rejection"); }
struct Scratch {
  std::filesystem::path dir;
  Scratch() { dir=std::filesystem::temp_directory_path()/("apexcloud-io-"+std::to_string(std::chrono::steady_clock::now().time_since_epoch().count())); std::filesystem::create_directory(dir); }
  ~Scratch(){std::error_code ec;std::filesystem::remove_all(dir,ec);}
  auto file(const std::string& n) const {return dir/n;}
  void text(const std::string& n,const std::string& s) const {std::ofstream f(file(n),std::ios::binary);f<<s;}
};
template<class T> void roundtrip(const Scratch& s) {
  apexcloud::PointCloud<T> c(3); c.points<<T(.125),T(-2.75),T(1)/T(3),T(3.5),T(4),T(5),T(0),T(7),T(-8);
  c.attributes["intensity"].resize(1,3); c.attributes["intensity"]<<T(1),T(2),T(3);
  c.attributes["normal_x"] = Eigen::Matrix<T,1,3>::Constant(T(.5));
  c.attributes["timestamp"] = Eigen::Matrix<T,1,3>::Constant(T(1234.5));
  for(auto encoding:{apexcloud::IoEncoding::ascii,apexcloud::IoEncoding::binary}) {
    apexcloud::write_pcd(s.file("round.pcd"),c,encoding); auto p=apexcloud::read_pcd<T>(s.file("round.pcd"));
    apexcloud::write_ply(s.file("round.ply"),c,encoding); auto q=apexcloud::read_ply<T>(s.file("round.ply"));
    check(p.points==c.points && q.points==c.points,"roundtrip coordinates"); check(p.attributes==c.attributes && q.attributes==c.attributes,"roundtrip attributes");
    apexcloud::PointCloud<T> empty; apexcloud::write_pcd(s.file("empty.pcd"),empty,encoding); check(apexcloud::read_pcd<T>(s.file("empty.pcd")).empty(),"empty PCD");
    apexcloud::write_ply(s.file("empty.ply"),empty,encoding);check(apexcloud::read_ply<T>(s.file("empty.ply")).empty(),"empty PLY");
  }
  c.points(0,0)=-std::numeric_limits<T>::quiet_NaN(); c.points(1,0)=std::numeric_limits<T>::infinity();
  apexcloud::write_pcd(s.file("special.pcd"),c,apexcloud::IoEncoding::ascii); auto p=apexcloud::read_pcd<T>(s.file("special.pcd")); check(std::isnan(p.points(0,0)) && std::isinf(p.points(1,0)),"nan/inf ASCII");
  c.attributes["vector"].resize(3,3); rejects([&]{apexcloud::write_pcd(s.file("bad.pcd"),c);}); rejects([&]{apexcloud::write_ply(s.file("bad.ply"),c);});
}
}
int main() {
  try {
    Scratch s; roundtrip<float>(s);roundtrip<double>(s);
    const std::string header="VERSION .7\nFIELDS intensity z x y\nSIZE 2 8 4 1\nTYPE U F F I\nWIDTH 1\nHEIGHT 1\nPOINTS 1\n";
    s.text("independent.pcd",header+"DATA ascii\n65535 3.125 1.5 -2\n");
    auto c=apexcloud::read_pcd<double>(s.file("independent.pcd")); check(c.points.col(0)==Eigen::Vector3d(1.5,-2,3.125),"reordered PCD"); check(c.attributes.at("intensity")(0,0)==65535,"unsigned PCD");
    // Independently encoded little-endian U16, F64, F32 and I8.
    std::string bytes="\xff\xff"; const unsigned char payload[]={0,0,0,0,0,0,9,64,0,0,192,63,254}; bytes.append(reinterpret_cast<const char*>(payload),sizeof(payload));
    s.text("binary.pcd",header+"DATA binary\n"+bytes); c=apexcloud::read_pcd<double>(s.file("binary.pcd"));check(c.points.col(0)==Eigen::Vector3d(1.5,-2,3.125),"independent binary PCD");
    const std::string ply="ply\nformat ascii 1.0\nelement edge 1\nproperty int source\nproperty list uchar int targets\nelement vertex 1\nproperty uchar red\nproperty double z\nproperty float x\nproperty short y\nproperty list uchar float ignored\nelement face 1\nproperty list uchar int vertex_indices\nend_header\n1 2 0 1\n255 3.125 1.5 -2 2 7 8\n3 0 0 0\n";
    s.text("independent.ply",ply); c=apexcloud::read_ply<double>(s.file("independent.ply"));check(c.points.col(0)==Eigen::Vector3d(1.5,-2,3.125),"PLY element skipping and property order");check(c.attributes.at("red")(0,0)==255,"PLY numeric color");
    const std::string big="ply\nformat binary_big_endian 1.0\nelement vertex 1\nproperty float y\nproperty double z\nproperty float x\nend_header\n";
    const unsigned char be[]={192,0,0,0,64,9,0,0,0,0,0,0,63,192,0,0}; s.text("big.ply",big+std::string(reinterpret_cast<const char*>(be),sizeof(be))); c=apexcloud::read_ply<double>(s.file("big.ply"));check(c.points.col(0)==Eigen::Vector3d(1.5,-2,3.125),"big endian PLY");
    for(const auto& text:{header+"DATA ascii\n1 2 nope 4\n",header+"DATA ascii\n1 2 3\n",header+"DATA binary\n123",header+"DATA binary_compressed\n",std::string("VERSION .7\nFIELDS x y\nSIZE 4 4\nTYPE F F\nWIDTH 1\nHEIGHT 1\nPOINTS 1\nDATA ascii\n1 2\n"),std::string("VERSION .7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nWIDTH 18446744073709551615\nHEIGHT 2\nPOINTS 1\nDATA ascii\n0 0 0\n")}) {
      s.text("malformed.pcd",text);rejects([&]{(void)apexcloud::read_pcd(s.file("malformed.pcd"));});
    }
    for(const auto& text:{std::string("ply\nformat ascii 1.0\nelement vertex 1\nproperty float x\nproperty float y\nend_header\n1 2\n"),big+"short",std::string("ply\nformat ascii 1.0\nelement vertex 1\nproperty float x\nproperty float y\nproperty float z\nproperty list uchar int indices\nend_header\n1 2 3 255 0\n")}) {
      s.text("malformed.ply",text);rejects([&]{(void)apexcloud::read_ply(s.file("malformed.ply"));});
    }
    // Vendor-specific ASCII NaN spellings are accepted on every platform;
    // writers emit a stable spelling instead of inheriting the standard library.
    for(const auto& token:{"-nan(ind)","nan(snan)","+NAN(payload_42)","nan()"}) {
      s.text("vendor.pcd","VERSION .7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nWIDTH 1\nHEIGHT 1\nPOINTS 1\nDATA ascii\n"+std::string(token)+" 1 2\n");
      check(std::isnan(apexcloud::read_pcd(s.file("vendor.pcd")).points(0,0)),"vendor NaN PCD");
      s.text("vendor.ply","ply\nformat ascii 1.0\nelement vertex 1\nproperty float x\nproperty float y\nproperty float z\nend_header\n"+std::string(token)+" 1 2\n");
      check(std::isnan(apexcloud::read_ply(s.file("vendor.ply")).points(0,0)),"vendor NaN PLY");
    }
    for(const auto&token:{"nan(foo$)","nan(ind", "nan)"}) {
      std::istringstream value(token);rejects([&]{(void)apexcloud::io_detail::number(value,{'F',4},false);});
    }
    std::ostringstream special;
    apexcloud::io_detail::put(special,-std::numeric_limits<float>::quiet_NaN(),false);special<<' ';
    apexcloud::io_detail::put(special,std::numeric_limits<float>::infinity(),false);special<<' ';
    apexcloud::io_detail::put(special,-std::numeric_limits<float>::infinity(),false);
    check(special.str()=="-nan inf -inf","canonical nonfinite output");
    // A zero-length list at EOF is valid.
    s.text("zero.ply","ply\nformat ascii 1.0\nelement vertex 1\nproperty float x\nproperty float y\nproperty float z\nproperty list uchar int empty\nend_header\n1 2 3 0");check(apexcloud::read_ply(s.file("zero.ply")).size()==1,"zero list at EOF");
    std::cout<<"IO tests passed\n";return 0;
  } catch(const std::exception& e) {std::cerr<<e.what()<<'\n'; return 1;}
}
