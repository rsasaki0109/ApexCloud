// SPDX-License-Identifier: MIT
// Optional benchmark adapter only. Cloudini (Apache-2.0), ZSTD and LZ4 are not
// ApexCloud dependencies. See docs/cloudini_comparison.md for a standalone build.
#include <apexcloud/compression/compression.hpp>
#include <cloudini_lib/cloudini.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

using Bytes=std::vector<std::uint8_t>;
using Clock=std::chrono::steady_clock;
volatile std::size_t cloudini_benchmark_sink=0;
struct Input {
 apexcloud::PointCloud<float> cloud;
 Bytes packed;
 bool intensity;
 Input(std::size_t n,const std::string& distribution,bool attribute):cloud(n),packed(n*(attribute?16:12)),intensity(attribute){
  std::mt19937 rng(42);std::uniform_real_distribution<float> u(-50,50);
  if(attribute)cloud.attributes["intensity"].resize(1,n);
  for(std::size_t i=0;i<n;++i){
   for(int d=0;d<3;++d){
    // Structured packets contain runs of sixteen equal scan-like grid points.
    const auto k=i/16;
    const float v=distribution=="uniform"?u(rng):float(d==0?k%256:d==1?(k/256)%64:k/16384)*0.03125f;
    cloud.points(d,i)=v;std::memcpy(packed.data()+i*(attribute?16:12)+d*4,&v,4);
   }
   if(attribute){const float v=distribution=="uniform"?u(rng):float((i/16)%256);cloud.attributes.at("intensity")(0,i)=v;std::memcpy(packed.data()+i*16+12,&v,4);}
  }
 }
};
struct Error {double max_coordinate=0,rmse=0,max_attribute=0;bool bit_exact=true;};
Error validate(const Input& source,const Bytes& decoded,bool lossless){
 if(decoded.size()!=source.packed.size())throw std::runtime_error("decoded payload size mismatch");
 Error result;long double squared=0;const auto stride=source.intensity?16:12;
 result.bit_exact=std::memcmp(decoded.data(),source.packed.data(),decoded.size())==0;
 if(lossless&&!result.bit_exact)throw std::runtime_error("lossless raw-bit roundtrip failed");
 if(lossless)return result; // Compare object bits without evaluating NaN payloads.
 for(std::size_t i=0;i<source.cloud.size();++i)for(int d=0;d<(source.intensity?4:3);++d){
  float original=0,restored=0;std::memcpy(&original,source.packed.data()+i*stride+d*4,4);std::memcpy(&restored,decoded.data()+i*stride+d*4,4);
  if(!std::isfinite(restored))throw std::runtime_error("nonfinite decoded scalar");
  const double error=std::abs(double(original)-restored);
  const double ulp=std::abs(double(std::nextafter(original,std::numeric_limits<float>::infinity()))-original);
  if(!lossless&&error>0.0005+2*ulp)throw std::runtime_error("Cloudini 1mm quantization bound exceeded");
  if(d<3){result.max_coordinate=std::max(result.max_coordinate,error);squared+=error*error;}
  else result.max_attribute=std::max(result.max_attribute,error);
 }
 result.rmse=std::sqrt(static_cast<double>(squared/(3*source.cloud.size())));return result;
}
Bytes pack_apex(const apexcloud::PointCloud<float>& cloud,bool intensity){
 if(cloud.attributes.size()!=(intensity?1u:0u))throw std::runtime_error("Apex decoded attribute count mismatch");
 Bytes bytes(cloud.size()*(intensity?16:12));
 for(std::size_t i=0;i<cloud.size();++i){
  std::memcpy(bytes.data()+i*(intensity?16:12),cloud.points.col(i).data(),12);
  if(intensity){const auto& channel=cloud.attributes.at("intensity");if(channel.rows()!=1||channel.cols()!=cloud.points.cols())throw std::runtime_error("Apex decoded attribute dimensions mismatch");std::memcpy(bytes.data()+i*16+12,&channel(0,i),4);}
 }return bytes;
}
const Bytes& decoded_bytes(const Bytes& bytes,bool){return bytes;}
Bytes decoded_bytes(const apexcloud::PointCloud<float>& cloud,bool intensity){return pack_apex(cloud,intensity);}
Cloudini::EncodingInfo configuration(const Input& input,bool lossy){
 Cloudini::EncodingInfo info;info.width=static_cast<std::uint32_t>(input.cloud.size());info.height=1;info.point_step=input.intensity?16:12;
 info.version=6;info.use_threads=false;info.encoding_opt=lossy?Cloudini::EncodingOptions::LOSSY:Cloudini::EncodingOptions::LOSSLESS;info.compression_opt=Cloudini::CompressionOption::ZSTD;
 const std::vector<std::string> names=input.intensity?std::vector<std::string>{"x","y","z","intensity"}:std::vector<std::string>{"x","y","z"};
 for(std::size_t i=0;i<names.size();++i){Cloudini::PointField field;field.name=names[i];field.offset=static_cast<std::uint32_t>(4*i);field.type=Cloudini::FieldType::FLOAT32;if(lossy)field.resolution=0.001f;info.fields.push_back(field);}
 return info;
}
Bytes decode_cloudini(const Bytes& encoded,const Cloudini::EncodingInfo& expected){
 Cloudini::ConstBufferView view(encoded.data(),encoded.size());const auto info=Cloudini::DecodeHeader(view);
 if(info.width!=expected.width||info.height!=1||info.point_step!=expected.point_step||info.fields!=expected.fields||info.version!=6||info.encoding_opt!=expected.encoding_opt||info.compression_opt!=expected.compression_opt)throw std::runtime_error("Cloudini decoded schema mismatch");
 Bytes output;Cloudini::PointcloudDecoder().decode(info,view,output);return output;
}
void special_lossless_fixture(){
 Input input(8,"uniform",true);
 const std::uint32_t bits[]={0u,0x80000000u,0x7fc12345u,0xffc54321u,0x7f800000u,0xff800000u,1u,0x7f7fffffu};
 for(std::size_t i=0;i<8;++i){for(int d=0;d<3;++d){std::memcpy(&input.cloud.points(d,i),&bits[(i+d)%8],4);std::memcpy(input.packed.data()+16*i+4*d,&bits[(i+d)%8],4);}std::memcpy(&input.cloud.attributes.at("intensity")(0,i),&bits[i],4);std::memcpy(input.packed.data()+16*i+12,&bits[i],4);}
 const auto apex_encoded=apexcloud::compress(input.cloud);(void)validate(input,pack_apex(apexcloud::decompress<float>(apex_encoded),true),true);
 const auto info=configuration(input,false);Bytes encoded;Cloudini::PointcloudEncoder encoder(info);encoder.encode({input.packed.data(),input.packed.size()},encoded);(void)validate(input,decode_cloudini(encoded,info),true);
}
struct Timing{double median,minimum,maximum;};
Timing timing(std::vector<double> t){std::sort(t.begin(),t.end());const auto n=t.size();const double median=n%2?t[n/2]:(t[n/2-1]+t[n/2])/2;return {median,t.front(),t.back()};}
void row(std::ostream& out,const char* codec,const char* mode,const std::string& distribution,const Input& input,const char* operation,const Timing& t,std::size_t encoded_size,const Error& error){
 out<<codec<<','<<mode<<','<<distribution<<','<<input.cloud.size()<<','<<(input.intensity?"xyzi":"xyz")<<','<<operation<<",1,"<<t.median<<','<<t.minimum<<','<<t.maximum<<','<<input.packed.size()<<','<<encoded_size<<','<<double(input.packed.size())/encoded_size<<','<<double(input.packed.size())*1e3/t.median<<','<<error.max_coordinate<<','<<error.rmse<<','<<error.max_attribute<<','<<(error.bit_exact?"true":"false")<<'\n';
}
template<class Encode,class Decode>void benchmark(std::ostream& out,const char* codec,const char* mode,const std::string& distribution,const Input& input,std::size_t repeats,bool lossless,Encode encode,Decode decode){
 // One complete untimed roundtrip warms both paths and verifies the schema/data.
 const auto reference=encode();const auto error=validate(input,decoded_bytes(decode(reference),input.intensity),lossless);
 std::vector<double> enc_times,dec_times;
 for(std::size_t i=0;i<repeats;++i){
  auto start=Clock::now();auto compressed=encode();auto end=Clock::now();
  enc_times.push_back(std::chrono::duration<double,std::nano>(end-start).count());
  if(compressed!=reference)throw std::runtime_error("nondeterministic encoded output");
  start=Clock::now();auto restored=decode(compressed);end=Clock::now();
  dec_times.push_back(std::chrono::duration<double,std::nano>(end-start).count());
  const auto& packed=decoded_bytes(restored,input.intensity);(void)validate(input,packed,lossless);cloudini_benchmark_sink=compressed.size()+packed.size();
 }
 row(out,codec,mode,distribution,input,"encode",timing(enc_times),reference.size(),error);
 row(out,codec,mode,distribution,input,"decode",timing(dec_times),reference.size(),error);
}
int main(int argc,char**argv){try{
 std::vector<std::size_t> sizes{1000};std::size_t repeats=5;std::string output;
 for(int i=1;i<argc;++i){const std::string arg=argv[i];if(arg=="--sizes"){sizes.clear();while(i+1<argc&&argv[i+1][0]!='-')sizes.push_back(std::stoull(argv[++i]));}else if(arg=="--repeats"&&i+1<argc)repeats=std::stoull(argv[++i]);else if(arg=="--output"&&i+1<argc)output=argv[++i];else throw std::invalid_argument("usage: cloudini_compare [--sizes N ...] [--repeats N] [--output csv]");}
 if(sizes.empty()||repeats==0||repeats>1000)throw std::invalid_argument("positive sizes and 1..1000 repeats required");
 for(auto n:sizes)if(n==0||n>100000000)throw std::invalid_argument("size must be 1..100000000");
 special_lossless_fixture();
 std::ofstream file;if(!output.empty()){file.open(output);if(!file)throw std::runtime_error("cannot create output CSV");}std::ostream& out=output.empty()?std::cout:file;
 out<<std::setprecision(17)<<"codec,mode,distribution,n,attributes,operation,threads,median_ns,min_ns,max_ns,raw_bytes,encoded_bytes,raw_over_encoded,raw_MB_per_second,max_coordinate_error,coordinate_rmse,max_attribute_error,bit_exact\n";
 for(auto n:sizes)for(const auto& distribution:{std::string("uniform"),std::string("structured_repeated")})for(bool intensity:{false,true}){
  Input input(n,distribution,intensity);
  benchmark(out,"apexcloud","lossless_xor_uleb128_crc32",distribution,input,repeats,true,[&]{return apexcloud::compress(input.cloud);},[&](const Bytes& bytes){return apexcloud::decompress<float>(bytes);});
  for(bool lossy:{false,true}){const auto info=configuration(input,lossy);
   benchmark(out,"cloudini",lossy?"v6_lossy_1mm_zstd":"v6_lossless_zstd",distribution,input,repeats,!lossy,[&]{Bytes bytes;Cloudini::PointcloudEncoder encoder(info);encoder.encode({input.packed.data(),input.packed.size()},bytes);return bytes;},[&](const Bytes& bytes){return decode_cloudini(bytes,info);});
  }
 }
 out.flush();if(!out)throw std::runtime_error("failed writing CSV");return 0;
 }catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
