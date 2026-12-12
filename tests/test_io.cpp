// SPDX-License-Identifier: MIT
#include <apexcloud/io/io.hpp>
#include <chrono>
#include <iostream>
#include <algorithm>
#include <cstdint>
#include <functional>
#include <vector>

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
  // binary_compressed is PCD only; NaN/inf payloads must survive bit-exactly.
  {
    auto special=c; special.points(0,1)=-std::numeric_limits<T>::quiet_NaN(); special.points(2,2)=-std::numeric_limits<T>::infinity();
    apexcloud::write_pcd(s.file("round_lzf.pcd"),special,apexcloud::IoEncoding::binary_compressed); auto p=apexcloud::read_pcd<T>(s.file("round_lzf.pcd"));
    check(std::isnan(p.points(0,1))&&std::signbit(p.points(0,1))&&p.points(2,2)==-std::numeric_limits<T>::infinity(),"binary_compressed special values");
    p.points(0,1)=special.points(0,1)=0; check(p.points==special.points&&p.attributes==special.attributes,"binary_compressed roundtrip");
    apexcloud::PointCloud<T> empty; apexcloud::write_pcd(s.file("empty_lzf.pcd"),empty,apexcloud::IoEncoding::binary_compressed); check(apexcloud::read_pcd<T>(s.file("empty_lzf.pcd")).empty(),"empty binary_compressed PCD");
    rejects([&]{apexcloud::write_ply(s.file("bad_lzf.ply"),c,apexcloud::IoEncoding::binary_compressed);});
    rejects([&]{apexcloud::write_pcd(s.file("bad_enum.pcd"),c,static_cast<apexcloud::IoEncoding>(7));});
    // A larger structured cloud (a grid) must compress and read back exactly.
    apexcloud::PointCloud<T> grid(4096); for(Eigen::Index i=0;i<4096;++i) grid.points.col(i)<<T(i%64)*T(.25),T(i/64)*T(.25),T(0);
    apexcloud::write_pcd(s.file("grid.pcd"),grid,apexcloud::IoEncoding::binary_compressed); apexcloud::write_pcd(s.file("grid_raw.pcd"),grid,apexcloud::IoEncoding::binary);
    check(apexcloud::read_pcd<T>(s.file("grid.pcd")).points==grid.points,"grid binary_compressed roundtrip");
    check(std::filesystem::file_size(s.file("grid.pcd"))<std::filesystem::file_size(s.file("grid_raw.pcd"))/2,"grid compresses");
  }
  c.points(0,0)=-std::numeric_limits<T>::quiet_NaN(); c.points(1,0)=std::numeric_limits<T>::infinity();
  apexcloud::write_pcd(s.file("special.pcd"),c,apexcloud::IoEncoding::ascii); auto p=apexcloud::read_pcd<T>(s.file("special.pcd")); check(std::isnan(p.points(0,0)) && std::isinf(p.points(1,0)),"nan/inf ASCII");
  // Multi-row channels: PCD writes COUNT = rows in every encoding and reads them
  // back unchanged; PLY has no such declaration and rejects them.
  c.attributes["vector"].resize(3,3); for(Eigen::Index k=0;k<9;++k) c.attributes["vector"](k)=T(k)-T(4.5);
  for(auto encoding:{apexcloud::IoEncoding::ascii,apexcloud::IoEncoding::binary,apexcloud::IoEncoding::binary_compressed}) {
    apexcloud::write_pcd(s.file("count.pcd"),c,encoding); auto p=apexcloud::read_pcd<T>(s.file("count.pcd"));
    check(p.attributes.at("vector")==c.attributes.at("vector")&&p.attributes.at("intensity")==c.attributes.at("intensity"),"COUNT roundtrip");
  }
  rejects([&]{apexcloud::write_ply(s.file("bad.ply"),c);});
  c.attributes["empty"].resize(0,3); rejects([&]{apexcloud::write_pcd(s.file("bad.pcd"),c);}); c.attributes.erase("empty");
  c.attributes["short"].resize(2,2); rejects([&]{apexcloud::write_pcd(s.file("bad.pcd"),c);}); c.attributes.erase("short");
}
// Encoder/decoder pair on edge lengths, runs longer than one reference, the
// window edge and incompressible bytes; the encoder must respect its bound.
void lzf_codec() {
  using apexcloud::io_detail::lzf_compress; using apexcloud::io_detail::lzf_decompress;
  std::uint64_t state=88172645463325252ULL; auto next=[&]{state^=state<<13;state^=state>>7;state^=state<<17;return static_cast<unsigned char>(state);};
  std::vector<std::vector<unsigned char>> inputs{{},{1},{1,2},{7,7,7},std::vector<unsigned char>(1000,0)};
  std::vector<unsigned char> random(20000); for(auto& b:random) b=next(); inputs.push_back(random);
  std::vector<unsigned char> window(8192+300); for(std::size_t i=0;i<300;++i) window[i]=next(); for(std::size_t i=300;i<8192;++i) window[i]=next();
  for(std::size_t i=0;i<300;++i) window[8192+i]=window[i];  // repeats exactly 8192 bytes back, then beyond the window
  inputs.push_back(window);
  std::vector<unsigned char> mixed; for(int r=0;r<200;++r){for(int i=0;i<37;++i)mixed.push_back(static_cast<unsigned char>(i*r));for(int i=0;i<5;++i)mixed.push_back(next());} inputs.push_back(mixed);
  for(const auto& in:inputs) {
    const auto packed=lzf_compress(in.data(),in.size()); check(packed.size()<=in.size()+(in.size()+31)/32,"LZF encoder bound");
    std::vector<unsigned char> out(in.size()); lzf_decompress(packed.data(),packed.size(),out.data(),out.size()); check(out==in,"LZF roundtrip");
  }
  check(lzf_compress(inputs[4].data(),1000).size()<20,"LZF compresses runs");
  // Random blocks: the decoder either rejects them or fills the output exactly;
  // it must never touch memory outside either buffer (checked under ASan in CI).
  std::size_t accepted=0;
  for(int trial=0;trial<20000;++trial) {
    std::vector<unsigned char> block(1+next()%48); for(auto& b:block) b=next();
    if(trial%2) block[0]=static_cast<unsigned char>(block[0]%32);  // start with a literal run half the time
    std::vector<unsigned char> out(next()%96);
    try { lzf_decompress(block.data(),block.size(),out.data(),out.size()); ++accepted; } catch(const std::runtime_error&) {}
  }
  check(accepted<20000,"random LZF blocks are not all accepted");
  // Decoder at the largest distance (8192: control low bits 31, distance byte 255).
  std::vector<unsigned char> far; for(std::size_t i=0;i<8192;i+=32){far.push_back(31);for(int j=0;j<32;++j)far.push_back(window[i+static_cast<std::size_t>(j)]);}
  far.insert(far.end(),{0x3f,0xff});  // length 1 + 2 = 3 bytes from 8192 back
  std::vector<unsigned char> got(8195); lzf_decompress(far.data(),far.size(),got.data(),got.size());
  check(std::equal(window.begin(),window.begin()+8192,got.begin())&&got[8192]==window[0]&&got[8194]==window[2],"LZF maximum distance");
}
}
int main() {
  try {
    Scratch s; roundtrip<float>(s);roundtrip<double>(s); lzf_codec();
    const std::string header="VERSION .7\nFIELDS intensity z x y\nSIZE 2 8 4 1\nTYPE U F F I\nWIDTH 1\nHEIGHT 1\nPOINTS 1\n";
    s.text("independent.pcd",header+"DATA ascii\n65535 3.125 1.5 -2\n");
    auto c=apexcloud::read_pcd<double>(s.file("independent.pcd")); check(c.points.col(0)==Eigen::Vector3d(1.5,-2,3.125),"reordered PCD"); check(c.attributes.at("intensity")(0,0)==65535,"unsigned PCD");
    // Independently encoded little-endian U16, F64, F32 and I8.
    std::string bytes="\xff\xff"; const unsigned char payload[]={0,0,0,0,0,0,9,64,0,0,192,63,254}; bytes.append(reinterpret_cast<const char*>(payload),sizeof(payload));
    s.text("binary.pcd",header+"DATA binary\n"+bytes); c=apexcloud::read_pcd<double>(s.file("binary.pcd"));check(c.points.col(0)==Eigen::Vector3d(1.5,-2,3.125),"independent binary PCD");
    // Hand-encoded binary_compressed: two identical points (U16, F64, F32, I8)
    // stored field-major. The LZF block uses an overlapping reference (ff x3 at
    // distance 1), plain references (8 bytes at distance 8, 4 at distance 4)
    // and literal runs; sizes are 25 compressed and 30 uncompressed bytes.
    {
      const std::string two="VERSION .7\nFIELDS intensity z x y\nSIZE 2 8 4 1\nTYPE U F F I\nWIDTH 2\nHEIGHT 1\nPOINTS 2\nDATA binary_compressed\n";
      const unsigned char block[]={25,0,0,0,30,0,0,0, 0x00,0xff, 0x20,0x00, 0x07,0,0,0,0,0,0,9,64, 0xc0,0x07, 0x03,0,0,192,63, 0x40,0x03, 0x01,0xfe,0xfe};
      s.text("lzf.pcd",two+std::string(reinterpret_cast<const char*>(block),sizeof(block))); c=apexcloud::read_pcd<double>(s.file("lzf.pcd"));
      for(Eigen::Index i=0;i<2;++i) check(c.points.col(i)==Eigen::Vector3d(1.5,-2,3.125)&&c.attributes.at("intensity")(0,i)==65535,"independent binary_compressed PCD");
      // 4 zero points (48 bytes): one literal, then a 47-byte reference at distance 1 with a length extension byte.
      const std::string zeros="VERSION .7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nWIDTH 4\nHEIGHT 1\nPOINTS 4\nDATA binary_compressed\n";
      const unsigned char zblock[]={5,0,0,0,48,0,0,0, 0x00,0x00, 0xe0,38,0x00};
      s.text("lzf0.pcd",zeros+std::string(reinterpret_cast<const char*>(zblock),sizeof(zblock))); check(apexcloud::read_pcd<double>(s.file("lzf0.pcd")).points.isZero(),"LZF length extension");
      auto bad=[&](std::vector<unsigned char> bytes,const std::string& head){s.text("bad_lzf.pcd",head+std::string(bytes.begin(),bytes.end()));rejects([&]{(void)apexcloud::read_pcd(s.file("bad_lzf.pcd"));});};
      bad({2,0,0,0,48,0,0,0, 0x20,0x00},zeros);                         // reference before the first byte
      bad({5,0,0,0,47,0,0,0, 0x00,0x00, 0xe0,38,0x00},zeros);           // uncompressed size not POINTS * record
      bad({5,0,0,0,47,0,0,0, 0x00,0x00, 0xe0,37,0x00},zeros);           // consistent 47-byte block, still one byte short of 4 records
      bad({5,0,0,0,48,0,0,0, 0x00,0x00, 0xe0,37,0x00},zeros);           // output one byte short
      bad({7,0,0,0,48,0,0,0, 0x00,0x00, 0xe0,38,0x00, 0x00,0x00},zeros); // output overruns the declared size
      bad({6,0,0,0,48,0,0,0, 0x00,0x00, 0xe0,38,0x00},zeros);           // block shorter than declared
      bad({4,0,0,0,48,0,0,0, 0x00,0x00, 0xe0,38},zeros);                // reference missing its distance byte
      bad({3,0,0,0,48,0,0,0, 0x05,0x00,0x00},zeros);                    // literal run past the block
      bad({5,0,0,0},zeros);                                               // sizes truncated
      // 10^6 declared points from a 5-byte block would need a 2400-fold expansion.
      bad({5,0,0,0,0x00,0x1b,0xb7,0x00, 0x00,0x00, 0xe0,38,0x00},"VERSION .7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nWIDTH 1000000\nHEIGHT 1\nPOINTS 1000000\nDATA binary_compressed\n");
    }
    // Hand-written COUNT fixtures: a 3-element U8 field, an I16 pair and two
    // repeated "_" padding fields, in ASCII, binary and binary_compressed.
    {
      const std::string h="VERSION .7\nFIELDS x rgb _ y pair z _\nSIZE 4 1 1 4 2 4 4\nTYPE F U U F I F F\nCOUNT 1 3 2 1 2 1 1\nWIDTH 2\nHEIGHT 1\nPOINTS 2\n";
      auto expect=[&](const apexcloud::PointCloud<double>& p,const char* what){
        check(p.size()==2&&p.points.col(0)==Eigen::Vector3d(1.5,-2,3)&&p.points.col(1)==Eigen::Vector3d(0.5,4,-1),what);
        Eigen::Matrix<double,3,2> rgb; rgb<<10,40,20,50,30,60; Eigen::Matrix<double,2,2> pair; pair<<-1,300,2,-400;
        check(p.attributes.size()==2&&p.attributes.at("rgb")==rgb&&p.attributes.at("pair")==pair,what);
      };
      s.text("count_ascii.pcd",h+"DATA ascii\n1.5 10 20 30 0 0 -2 -1 2 3 0\n0.5 40 50 60 7 7 4 300 -400 -1 9\n");
      expect(apexcloud::read_pcd<double>(s.file("count_ascii.pcd")),"COUNT ASCII");
      // Point-major records: x(4) rgb(3) _(2) y(4) pair(2x2) z(4) _(4) = 25 bytes.
      const unsigned char rec[]={0,0,192,63, 10,20,30, 0,0, 0,0,0,192, 255,255,2,0, 0,0,64,64, 0,0,0,0,
                                 0,0,0,63, 40,50,60, 7,7, 0,0,128,64, 44,1,112,254, 0,0,128,191, 1,2,3,4};
      s.text("count_bin.pcd",h+"DATA binary\n"+std::string(reinterpret_cast<const char*>(rec),sizeof(rec)));
      expect(apexcloud::read_pcd<double>(s.file("count_bin.pcd")),"COUNT binary");
      // Field-major (each point's COUNT elements contiguous), 50 bytes as literal runs.
      const unsigned char fm[]={0,0,192,63, 0,0,0,63, 10,20,30, 40,50,60, 0,0, 7,7, 0,0,0,192, 0,0,128,64,
                                255,255,2,0, 44,1,112,254, 0,0,64,64, 0,0,128,191, 0,0,0,0, 1,2,3,4};
      std::string lzf; for(std::size_t i=0;i<sizeof(fm);i+=25){lzf.push_back(24);lzf.append(reinterpret_cast<const char*>(fm+i),25);}
      const unsigned char sizes[]={52,0,0,0,50,0,0,0};
      s.text("count_lzf.pcd",h+"DATA binary_compressed\n"+std::string(reinterpret_cast<const char*>(sizes),8)+lzf);
      expect(apexcloud::read_pcd<double>(s.file("count_lzf.pcd")),"COUNT binary_compressed");
      for(const auto& text:{std::string("VERSION .7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 2 1\nWIDTH 1\nHEIGHT 1\nPOINTS 1\nDATA ascii\n1 2 3 4\n"),
                            std::string("VERSION .7\nFIELDS x y z n\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 0\nWIDTH 1\nHEIGHT 1\nPOINTS 1\nDATA ascii\n1 2 3\n"),
                            std::string("VERSION .7\nFIELDS x y z n\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 3\nWIDTH 1\nHEIGHT 1\nPOINTS 1\nDATA ascii\n1 2 3 4 5\n"),
                            std::string("VERSION .7\nFIELDS x y z n\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 4611686018427387904\nWIDTH 1\nHEIGHT 1\nPOINTS 1\nDATA binary\n0000")}) {
        s.text("bad_count.pcd",text);rejects([&]{(void)apexcloud::read_pcd(s.file("bad_count.pcd"));});
      }
    }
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
