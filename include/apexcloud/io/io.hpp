// SPDX-License-Identifier: MIT
#pragma once
#include <apexcloud/core/cloud.hpp>
#include <array>
#include <algorithm>
#include <cctype>
#include <type_traits>
#include <bit>
#include <charconv>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <locale>
#include <map>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace apexcloud {
// binary_compressed is PCD only: an LZF-compressed, field-major payload.
enum class IoEncoding { ascii, binary, binary_compressed };
namespace io_detail {
[[noreturn]] inline void fail(const std::string& s) { throw std::runtime_error("ApexCloud IO: " + s); }
inline std::vector<std::string> words(const std::string& s) {
  std::istringstream in(s); in.imbue(std::locale::classic()); std::vector<std::string> v; std::string w;
  while(in >> w) v.push_back(w);
  return v;
}
inline std::size_t count(const std::string& s) {
  std::size_t n=0; auto [p,e]=std::from_chars(s.data(),s.data()+s.size(),n);
  if(e!=std::errc{} || p!=s.data()+s.size()) fail("invalid unsigned count: " + s);
  return n;
}
inline std::size_t mul(std::size_t a,std::size_t b) {
  if(b && a>std::numeric_limits<std::size_t>::max()/b) fail("size overflow");
  return a*b;
}
inline void name(const std::string& n) {
  if(n.empty() || n.find_first_of(" \t\r\n")!=std::string::npos || n[0]=='#') fail("invalid property name");
}
struct Type { char kind; unsigned bytes; };
inline Type type(char k,std::size_t b) {
  if((k=='F' && (b==4 || b==8)) || ((k=='I'||k=='U') && (b==1||b==2||b==4))) return {k,static_cast<unsigned>(b)};
  fail("unsupported numeric type");
}
inline Type ply_type(const std::string& s) {
  if(s=="float"||s=="float32") return {'F',4};
  if(s=="double"||s=="float64") return {'F',8};
  if(s=="char"||s=="int8") return {'I',1};
  if(s=="uchar"||s=="uint8") return {'U',1};
  if(s=="short"||s=="int16") return {'I',2};
  if(s=="ushort"||s=="uint16") return {'U',2};
  if(s=="int"||s=="int32") return {'I',4};
  if(s=="uint"||s=="uint32") return {'U',4};
  fail("unsupported PLY scalar type: "+s);
}
inline long double decode(const unsigned char* b,Type t,bool little) {
  std::uint64_t u=0; for(unsigned i=0;i<t.bytes;++i) u |= std::uint64_t(b[i]) << (8*(little?i:t.bytes-1-i));
  if(t.kind=='F') { if(t.bytes==4) return std::bit_cast<float>(static_cast<std::uint32_t>(u));
  return std::bit_cast<double>(u); }
  if(t.kind=='I' && (u & (std::uint64_t(1)<<(t.bytes*8-1)))) return static_cast<long double>(u)-std::ldexp(1.L,t.bytes*8);
  return static_cast<long double>(u);
}
// LZF block format (as used by PCD binary_compressed). A control byte c < 32
// starts a literal run of c + 1 bytes. Otherwise the top three bits hold a
// length l (7 means an extension byte follows and is added), the low five bits
// and the next byte a distance: the decoder copies l + 2 bytes starting
// ((c & 31) << 8 | next) + 1 bytes back in the output (overlap allowed).
// Decoding is strict: every reference must stay inside the output, the output
// must be filled exactly and the input consumed exactly.
// GCC 13 at -O3 vectorizes the overlap loop and, after inlining a call with an
// empty output, reports -Wstringop-overflow for a store that the bounds checks
// above it make unreachable; the warning is silenced for this function only.
#if defined(__GNUC__)&&!defined(__clang__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wstringop-overflow"
#endif
inline void lzf_decompress(const unsigned char* in,std::size_t in_size,unsigned char* out,std::size_t out_size) {
  std::size_t ip=0,op=0;
  while(ip<in_size) {
    const unsigned c=in[ip++];
    if(c<32) {
      const std::size_t len=c+1;
      if(len>in_size-ip) fail("truncated LZF literal run");
      if(len>out_size-op) fail("LZF data exceeds declared size");
      std::copy_n(in+ip,len,out+op); ip+=len; op+=len;
      continue;
    }
    std::size_t len=c>>5;
    if(len==7) { if(ip>=in_size) fail("truncated LZF reference"); len+=in[ip++]; }
    len+=2;
    if(ip>=in_size) fail("truncated LZF reference");
    const std::size_t distance=((std::size_t(c&31)<<8)|in[ip++])+1;
    if(distance>op) fail("LZF reference before start of output");
    if(len>out_size-op) fail("LZF data exceeds declared size");
    unsigned char* const dst=out+op; const unsigned char* const src=dst-distance; op+=len;
    if(distance>=len) std::copy_n(src,len,dst);
    else for(std::size_t i=0;i<len;++i) dst[i]=src[i];  // overlap: bytes repeat with period `distance`
  }
  if(op!=out_size) fail("LZF data shorter than declared size");
}
#if defined(__GNUC__)&&!defined(__clang__)
#pragma GCC diagnostic pop
#endif
// Greedy LZF encoder: a 3-byte hash finds one earlier candidate within the
// 8192-byte window; matches of 3..264 bytes become references, the rest
// literal runs of at most 32 bytes. Worst-case size is n + ceil(n / 32).
inline std::vector<unsigned char> lzf_compress(const unsigned char* in,std::size_t n) {
  constexpr std::size_t kWindow=8192,kMaxMatch=264,kHashBits=14;
  std::vector<unsigned char> out;out.reserve(n+n/32+1);
  std::vector<std::size_t> table(std::size_t{1}<<kHashBits,0);  // position + 1; 0 means empty
  std::size_t ip=0,literal=0;
  auto flush=[&](std::size_t end) {
    while(literal<end) {
      const std::size_t len=std::min<std::size_t>(32,end-literal);
      out.push_back(static_cast<unsigned char>(len-1)); out.insert(out.end(),in+literal,in+literal+len); literal+=len;
    }
  };
  while(ip+3<=n) {
    const std::uint32_t key=std::uint32_t(in[ip])<<16|std::uint32_t(in[ip+1])<<8|in[ip+2];
    const std::size_t h=(key*2654435761u)>>(32-kHashBits);
    const std::size_t candidate=table[h]; table[h]=ip+1;
    if(candidate&&ip-(candidate-1)<=kWindow) {
      const std::size_t ref=candidate-1;
      std::size_t len=0; const std::size_t limit=std::min(kMaxMatch,n-ip);
      while(len<limit&&in[ref+len]==in[ip+len]) ++len;
      if(len>=3) {
        flush(ip);
        const std::size_t offset=ip-ref-1,l=len-2;
        if(l<7) out.push_back(static_cast<unsigned char>((l<<5)|(offset>>8)));
        else { out.push_back(static_cast<unsigned char>((7u<<5)|(offset>>8))); out.push_back(static_cast<unsigned char>(l-7)); }
        out.push_back(static_cast<unsigned char>(offset&255));
        ip+=len; literal=ip;
        continue;
      }
    }
    ++ip;
  }
  flush(n);
  return out;
}
inline long double number(std::istream& in, Type t, bool binary, bool little=true) {
  if(!binary) {
    std::string token; if(!(in>>token)) fail("truncated ASCII data");
    // Classic-locale streams do not consistently accept nan/inf across standard libraries.
    long double value{};
    std::string lower=token;
    std::transform(lower.begin(),lower.end(),lower.begin(),[](unsigned char c){return static_cast<char>(std::tolower(c));});
    const auto sign_offset=(!lower.empty()&&(lower[0]=='+'||lower[0]=='-'))?1u:0u;
    const auto unsigned_token=lower.substr(sign_offset);
    // C99 payload spelling also covers MSVC's nan(ind) and nan(snan) output.
    const bool nan_payload=unsigned_token.size()>=5&&unsigned_token.starts_with("nan(")&&
      unsigned_token.back()==')'&&std::all_of(unsigned_token.begin()+4,unsigned_token.end()-1,
        [](unsigned char c){return (c>='a'&&c<='z')||(c>='0'&&c<='9')||c=='_';});
    if(unsigned_token=="nan"||nan_payload) value=std::copysign(std::numeric_limits<long double>::quiet_NaN(),lower[0]=='-'?-1.L:1.L);
    else if(lower=="inf"||lower=="+inf"||lower=="infinity"||lower=="+infinity") value=std::numeric_limits<long double>::infinity();
    else if(lower=="-inf"||lower=="-infinity") value=-std::numeric_limits<long double>::infinity();
    else { std::istringstream v(token); v.imbue(std::locale::classic()); if(!(v>>value) || v.peek()!=std::char_traits<char>::eof()) fail("invalid numeric token: "+token); }
    if(t.kind!='F') {
      const auto bits=t.bytes*8; const long double lo=t.kind=='I' ? -std::ldexp(1.L,bits-1):0;
      const long double hi=t.kind=='I' ? std::ldexp(1.L,bits-1)-1:std::ldexp(1.L,bits)-1;
      if(!std::isfinite(value)||std::trunc(value)!=value||value<lo||value>hi) fail("integer out of range");
    } else if(std::isfinite(value) && std::abs(value)>(t.bytes==4 ? static_cast<long double>(std::numeric_limits<float>::max()):static_cast<long double>(std::numeric_limits<double>::max()))) fail("float out of range");
    return value;
  }
  std::array<unsigned char,8> b{}; if(!in.read(reinterpret_cast<char*>(b.data()),t.bytes)) fail("truncated binary data");
  return decode(b.data(),t,little);
}
template<class Scalar> inline Scalar convert(long double v) {
  if(std::isfinite(v) && std::abs(v)>std::numeric_limits<Scalar>::max()) fail("value outside destination scalar range");
  return static_cast<Scalar>(v);
}
template<class Scalar> inline void put(std::ostream& out,Scalar v,bool binary) {
  static_assert(std::is_same_v<Scalar,float>||std::is_same_v<Scalar,double>);
  if(binary) {
    using U=std::conditional_t<sizeof(Scalar)==4,std::uint32_t,std::uint64_t>; U u=std::bit_cast<U>(v);
    for(unsigned i=0;i<sizeof(Scalar);++i) out.put(static_cast<char>((u>>(8*i))&255));
  } else if(std::isnan(v)) out<<(std::signbit(v)?"-nan":"nan");
  else if(std::isinf(v)) out<<(std::signbit(v)?"-inf":"inf");
  else out<<v;
}
inline std::ifstream input(const std::filesystem::path& p) {
  std::ifstream f(p,std::ios::binary); if(!f) fail("cannot open input "+p.string()); f.imbue(std::locale::classic());
  return f;
}
inline std::ofstream output(const std::filesystem::path& p) {
  std::ofstream f(p,std::ios::binary); if(!f) fail("cannot open output "+p.string()); f.imbue(std::locale::classic());
  return f;
}
// `count` is the number of elements per point (PCD COUNT); it becomes the
// attribute's row count. Coordinates and PLY properties have count 1.
struct Field { std::string name; Type type; bool list=false; Type length{'U',1}; std::size_t count=1; };
inline void validate_fields(const std::vector<Field>& fields) {
  // "_" marks ignored padding and may repeat (PCL writes one per padded gap).
  std::set<std::string> names; for(const auto& f:fields) { name(f.name); if(f.name!="_"&&!names.insert(f.name).second) fail("duplicate property "+f.name); }
  for(auto axis:{"x","y","z"}) { bool found=false; for(const auto& f:fields) if(f.name==axis&&!f.list) { if(f.count!=1) fail("coordinate "+std::string(axis)+" must have COUNT 1"); found=true; } if(!found) fail("missing scalar coordinate "+std::string(axis)); }
}
inline std::size_t remaining(std::ifstream& f) {
  auto start=f.tellg(); f.seekg(0,std::ios::end); auto end=f.tellg(); f.seekg(start);
  if(start<0||end<start) fail("cannot measure input");
  return static_cast<std::size_t>(end-start);
}
template<class Scalar> inline PointCloud<Scalar> allocate(std::size_t n,const std::vector<Field>& fields,std::size_t available,std::size_t min_bytes) {
  // Bound declarations by payload before allocating, even for malicious ASCII headers.
  if(n>static_cast<std::size_t>(std::numeric_limits<Eigen::Index>::max()) || (n && min_bytes>available/n)) fail("declared data exceeds input");
  std::size_t elements=0; for(const auto& f:fields) { if(n&&f.count>available) fail("declared data exceeds input"); elements+=f.count; }
  mul(mul(n,elements),sizeof(Scalar)); PointCloud<Scalar> cloud(n);
  for(const auto& f:fields) if(f.name!="x"&&f.name!="y"&&f.name!="z"&&!f.list&&f.name!="_") cloud.attributes[f.name].resize(static_cast<Eigen::Index>(f.count),static_cast<Eigen::Index>(n));
  return cloud;
}
template<class Scalar> inline void assign(PointCloud<Scalar>& c,const Field& f,std::size_t i,long double v,std::size_t k=0) {
  auto value=convert<Scalar>(v); if(f.name=="x") c.points(0,i)=value; else if(f.name=="y") c.points(1,i)=value; else if(f.name=="z") c.points(2,i)=value;
  else if(f.name!="_") c.attributes.at(f.name)(static_cast<Eigen::Index>(k),static_cast<Eigen::Index>(i))=value;
}
// Output columns: names and element counts (attribute rows). Multi-row
// channels are allowed only where the format can declare them (PCD COUNT).
template<class Scalar> inline std::vector<std::string> output_names(const PointCloud<Scalar>& c,std::vector<std::size_t>* counts=nullptr) {
  static_assert(std::is_same_v<Scalar,float>||std::is_same_v<Scalar,double>);
  std::vector<std::string> names{"x","y","z"}; if(counts) counts->assign(3,1);
  for(const auto& [n,v]:c.attributes) {
    name(n); if(n=="x"||n=="y"||n=="z"||n=="_") fail("reserved channel name");
    if(v.cols()!=c.points.cols()||v.rows()<1||(!counts&&v.rows()!=1)) fail(counts?"IO requires channels with at least one row matching point count":"IO requires scalar channels matching point count");
    names.push_back(n); if(counts) counts->push_back(static_cast<std::size_t>(v.rows()));
  }
  return names;
}
template<class Scalar> inline Scalar element(const PointCloud<Scalar>& c,const std::string& name,std::size_t j,std::size_t i,std::size_t k) {
  return j<3?c.points(static_cast<Eigen::Index>(j),static_cast<Eigen::Index>(i)):c.attributes.at(name)(static_cast<Eigen::Index>(k),static_cast<Eigen::Index>(i));
}
template<class Scalar> inline void body(std::ostream& out,const PointCloud<Scalar>& c,const std::vector<std::string>& names,bool binary,const std::vector<std::size_t>& counts={}) {
  out<<std::setprecision(std::numeric_limits<Scalar>::max_digits10);
  for(std::size_t i=0;i<c.size();++i) {
    bool first=true;
    for(std::size_t j=0;j<names.size();++j) for(std::size_t k=0;k<(counts.empty()?1:counts[j]);++k) {
      if(!binary&&!first) out<<' ';
      first=false; put(out,element(c,names[j],j,i,k),binary);
    }
    if(!binary) out<<'\n';
  }
  out.flush(); if(!out) fail("failed writing output");
}
} // namespace io_detail

// Supported subset: PCD 0.7 ASCII / packed little-endian binary / LZF
// binary_compressed (little-endian sizes and values, field-major), scalar fields
// (F32/F64, I/U8/16/32) with any positive COUNT (a COUNT c field becomes a
// c-row channel; x, y, z must have COUNT 1; repeated "_" padding is skipped); PLY 1.0 scalar vertex properties and skipped list/other
// elements, ASCII or either binary endian. Metadata / organization are not retained.
// Channels are numeric values in the destination Scalar; packed RGB bit patterns and
// integer values beyond its exact precision are not promised lossless preservation.
template<class Scalar=float> PointCloud<Scalar> read_pcd(const std::filesystem::path& path) {
  using namespace io_detail; auto in=input(path); std::map<std::string,std::vector<std::string>> h; std::string line; bool ended=false;
  while(std::getline(in,line)) {
    if(line.size()>65536) fail("PCD header line too long");
    auto w=words(line); if(w.empty()||w[0][0]=='#') continue;
    std::string key=w.front(); w.erase(w.begin()); if(!h.emplace(key,w).second) fail("duplicate PCD header "+key);
    if(key=="DATA") { ended=true; break; } if(h.size()>32) fail("excessive PCD header");
  }
  if(!ended) fail("missing PCD DATA header");
  auto one=[&](const std::string& k)->std::string { if(!h.contains(k)||h.at(k).size()!=1) fail("invalid PCD "+k);
  return h.at(k)[0]; };
  auto version=one("VERSION"); if(version!=".7"&&version!="0.7") fail("unsupported PCD version");
  auto mode=one("DATA"); if(mode!="ascii"&&mode!="binary"&&mode!="binary_compressed") fail("unsupported PCD encoding: "+mode);
  const bool compressed=mode=="binary_compressed",binary=mode=="binary"||compressed;
  if(!h.contains("FIELDS")||!h.contains("SIZE")||!h.contains("TYPE")) fail("missing PCD field declarations");
  const auto& names=h.at("FIELDS"); if(names.empty()||names.size()>4096 || h.at("SIZE").size()!=names.size()||h.at("TYPE").size()!=names.size()||(h.contains("COUNT")&&h.at("COUNT").size()!=names.size())) fail("inconsistent PCD fields");
  std::vector<Field> fields; std::size_t stride=0,elements=0;
  for(std::size_t j=0;j<names.size();++j) {
    const std::size_t c=h.contains("COUNT")?count(h.at("COUNT")[j]):1; if(c==0) fail("PCD COUNT must be positive");
    if(h.at("TYPE")[j].size()!=1) fail("invalid PCD TYPE");
    auto t=type(h.at("TYPE")[j][0],count(h.at("SIZE")[j])); Field f{names[j],t}; f.count=c; fields.push_back(f);
    const std::size_t bytes=mul(t.bytes,c); if(stride>std::numeric_limits<std::size_t>::max()-bytes) fail("size overflow");
    stride+=bytes; elements+=c;  // elements <= stride, so it cannot overflow first
  }
  validate_fields(fields); auto n=count(one("POINTS")); auto w=count(one("WIDTH")); auto height=count(one("HEIGHT")); if(mul(w,height)!=n) fail("PCD WIDTH * HEIGHT differs from POINTS");
  if(compressed) {
    // Header: compressed and uncompressed byte counts (uint32 little-endian),
    // then the LZF block. Decompressed, field j holds all n values of that
    // field back to back, the fields in header order.
    std::array<unsigned char,8> sizes{};
    if(!in.read(reinterpret_cast<char*>(sizes.data()),8)) fail("truncated PCD binary_compressed sizes");
    const auto packed=static_cast<std::size_t>(decode(sizes.data(),{'U',4},true));
    const auto unpacked=static_cast<std::size_t>(decode(sizes.data()+4,{'U',4},true));
    if(unpacked!=mul(n,stride)) fail("PCD binary_compressed size differs from POINTS * record size");
    if(packed>remaining(in)) fail("truncated PCD binary_compressed data");
    // One 3-byte reference yields at most 264 bytes, so a block cannot expand
    // more than 88-fold: reject larger declarations before allocating.
    if(unpacked/88>packed) fail("PCD binary_compressed sizes are inconsistent");
    std::vector<unsigned char> block(packed),data(unpacked);
    if(packed&&!in.read(reinterpret_cast<char*>(block.data()),static_cast<std::streamsize>(packed))) fail("truncated PCD binary_compressed data");
    lzf_decompress(block.data(),packed,data.data(),unpacked);
    auto cloud=allocate<Scalar>(n,fields,unpacked,stride);
    std::size_t offset=0;
    // Each point's COUNT elements of a field are contiguous within the field's block.
    for(const auto& f:fields) for(std::size_t i=0;i<n;++i) for(std::size_t k=0;k<f.count;++k,offset+=f.type.bytes) assign(cloud,f,i,decode(data.data()+offset,f.type,true),k);
    return cloud;
  }
  auto cloud=allocate<Scalar>(n,fields,remaining(in),binary?stride:elements);
  for(std::size_t i=0;i<n;++i) for(const auto& f:fields) for(std::size_t k=0;k<f.count;++k) assign(cloud,f,i,number(in,f.type,binary),k);
  return cloud;
}
template<class Scalar> void write_pcd(const std::filesystem::path& path,const PointCloud<Scalar>& cloud,IoEncoding encoding=IoEncoding::binary) {
  using namespace io_detail;
  if(encoding!=IoEncoding::ascii&&encoding!=IoEncoding::binary&&encoding!=IoEncoding::binary_compressed) fail("invalid PCD encoding");
  std::vector<std::size_t> counts; auto names=output_names(cloud,&counts); const bool binary=encoding==IoEncoding::binary,compressed=encoding==IoEncoding::binary_compressed;
  std::size_t elements=0; for(auto c:counts) elements+=c;
  std::vector<unsigned char> block; std::size_t unpacked=0;
  if(compressed) {
    // Built before the file is opened, so a size failure leaves no partial file.
    unpacked=mul(mul(cloud.size(),elements),sizeof(Scalar));
    if(unpacked>std::numeric_limits<std::uint32_t>::max()) fail("cloud too large for PCD binary_compressed (4 GiB payload limit)");
    using U=std::conditional_t<sizeof(Scalar)==4,std::uint32_t,std::uint64_t>;
    std::vector<unsigned char> data(unpacked); std::size_t offset=0;
    for(std::size_t j=0;j<names.size();++j) for(std::size_t i=0;i<cloud.size();++i) for(std::size_t k=0;k<counts[j];++k) {
      const U u=std::bit_cast<U>(element(cloud,names[j],j,i,k));
      for(unsigned b=0;b<sizeof(Scalar);++b) data[offset++]=static_cast<unsigned char>((u>>(8*b))&255);
    }
    block=lzf_compress(data.data(),data.size());
    if(block.size()>std::numeric_limits<std::uint32_t>::max()) fail("cloud too large for PCD binary_compressed (4 GiB payload limit)");
  }
  auto out=output(path);
  out<<"# .PCD v0.7\nVERSION 0.7\nFIELDS"; for(const auto& n:names) out<<' '<<n;
  out<<"\nSIZE"; for(std::size_t j=0;j<names.size();++j) out<<' '<<sizeof(Scalar);
  out<<"\nTYPE"; for(std::size_t j=0;j<names.size();++j) out<<" F";
  out<<"\nCOUNT"; for(auto c:counts) out<<' '<<c;
  out<<"\nWIDTH "<<cloud.size()<<"\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS "<<cloud.size()<<"\nDATA "<<(compressed?"binary_compressed":binary?"binary":"ascii")<<'\n';
  if(!compressed) { body(out,cloud,names,binary,counts); return; }
  for(const std::size_t v:{block.size(),unpacked}) for(unsigned b=0;b<4;++b) out.put(static_cast<char>((v>>(8*b))&255));
  out.write(reinterpret_cast<const char*>(block.data()),static_cast<std::streamsize>(block.size()));
  out.flush(); if(!out) fail("failed writing output");
}

template<class Scalar=float> PointCloud<Scalar> read_ply(const std::filesystem::path& path) {
  using namespace io_detail; auto in=input(path); std::string line; if(!std::getline(in,line)||(line!="ply"&&line!="ply\r")) fail("missing PLY magic");
  struct Element { std::string name; std::size_t count; std::vector<Field> fields; }; std::vector<Element> elements;
  bool ended=false,format=false,binary=false,little=true; std::set<std::string> element_names;
  while(std::getline(in,line)) {
    if(line.size()>65536) fail("PLY header line too long");
    auto w=words(line); if(w.empty()||w[0]=="comment"||w[0]=="obj_info") continue;
    if(w[0]=="end_header") { if(w.size()!=1) fail("invalid end_header"); ended=true; break; }
    if(w[0]=="format") { if(format||w.size()!=3||w[2]!="1.0") fail("unsupported PLY format"); format=true; if(w[1]=="ascii") binary=false; else if(w[1]=="binary_little_endian") binary=true; else if(w[1]=="binary_big_endian") {binary=true;little=false;} else fail("unsupported PLY encoding"); }
    else if(w[0]=="element") { if(w.size()!=3||!element_names.insert(w[1]).second||elements.size()>1024) fail("invalid PLY element"); elements.push_back({w[1],count(w[2]),{}}); }
    else if(w[0]=="property") {
      if(elements.empty()||elements.back().fields.size()>4096) fail("invalid PLY property");
      if(w.size()==3) elements.back().fields.push_back({w[2],ply_type(w[1])});
      else if(w.size()==5&&w[1]=="list") {auto length=ply_type(w[2]); if(length.kind=='F') fail("PLY list count must be integer"); elements.back().fields.push_back({w[4],ply_type(w[3]),true,length});}
      else fail("invalid PLY property");
    } else fail("unsupported PLY header directive");
  }
  if(!ended||!format) fail("incomplete PLY header");
  const Element* vertex=nullptr; for(const auto& e:elements) if(e.name=="vertex") vertex=&e;
  if(!vertex) fail("missing PLY vertex element");
  validate_fields(vertex->fields);
  std::size_t minimum=0; for(const auto& f:vertex->fields) minimum+=binary?(f.list?f.length.bytes:f.type.bytes):1;
  auto cloud=allocate<Scalar>(vertex->count,vertex->fields,remaining(in),minimum);
  for(const auto& e:elements) {
    // Zero-property elements have no body and need no count-sized loop.
    if(e.fields.empty()) continue;
    std::size_t min_record=0; for(const auto& f:e.fields) min_record+=binary?(f.list?f.length.bytes:f.type.bytes):1;
    if(e.count && min_record>remaining(in)/e.count) fail("truncated PLY element");
    for(std::size_t i=0;i<e.count;++i) for(const auto& f:e.fields) {
      if(f.list) {
        auto value=number(in,f.length,binary,little); if(value<0||value>static_cast<long double>(std::numeric_limits<std::size_t>::max())) fail("invalid PLY list length"); auto n=static_cast<std::size_t>(value);
        if(n && n>remaining(in)/(binary?f.type.bytes:1)) fail("truncated PLY list");
        for(std::size_t j=0;j<n;++j) (void)number(in,f.type,binary,little);
      } else { auto value=number(in,f.type,binary,little); if(e.name=="vertex") assign(cloud,f,i,value); }
    }
  }
  return cloud;
}
template<class Scalar> void write_ply(const std::filesystem::path& path,const PointCloud<Scalar>& cloud,IoEncoding encoding=IoEncoding::binary) {
  using namespace io_detail;
  if(encoding!=IoEncoding::ascii&&encoding!=IoEncoding::binary) fail("PLY supports only ascii and binary encodings");
  auto names=output_names(cloud); auto out=output(path); bool binary=encoding==IoEncoding::binary;
  out<<"ply\nformat "<<(binary?"binary_little_endian":"ascii")<<" 1.0\nelement vertex "<<cloud.size()<<'\n';
  for(const auto& n:names) out<<"property "<<(sizeof(Scalar)==4?"float":"double")<<' '<<n<<'\n';
  out<<"end_header\n"; body(out,cloud,names,binary);
}
} // namespace apexcloud
