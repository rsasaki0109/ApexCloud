// SPDX-License-Identifier: MIT
// Median versus sliding-midpoint KD split rules on the same coordinates.
// Every query's full output (indices and distance bits) must be identical
// between the rules before timing. --max-range crops points farther than the
// given distance from the origin (used for the Aeva scan's far returns).
#include <apexcloud/spatial/kdtree.hpp>
#include <apexcloud/io/io.hpp>
#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <memory>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
using Cloud=apexcloud::PointCloud<double>;
using Rule=apexcloud::KDTreeSplitRule;
using Clock=std::chrono::steady_clock;
volatile std::uint64_t sink=0;
void require(bool yes,const std::string& reason){if(!yes)throw std::runtime_error(reason);}
std::uint64_t mix(std::uint64_t h,const apexcloud::Neighbor& n){std::uint64_t b;std::memcpy(&b,&n.squared_distance,8);return (h^n.index^b)*1099511628211ULL;}
template<class F> double timed(F&& f){const auto a=Clock::now();f();const auto b=Clock::now();return std::chrono::duration<double,std::milli>(b-a).count();}
} // namespace

int main(int argc,char** argv){try{
  std::string input,label="input";double max_range=0;std::size_t queries=10000;int repeats=7;
  for(int i=1;i<argc;++i){const std::string a=argv[i];require(i+1<argc,"missing value");const std::string v=argv[++i];
    if(a=="--input")input=v;else if(a=="--label")label=v;else if(a=="--max-range")max_range=std::stod(v);
    else if(a=="--queries")queries=std::stoull(v);else if(a=="--repeats")repeats=std::stoi(v);else throw std::runtime_error("unknown option "+a);}
  require(!input.empty()&&queries>0&&repeats>0&&max_range>=0,"invalid options");
  const auto full=apexcloud::read_ply<double>(input);
  std::vector<std::size_t> keep;
  for(std::size_t i=0;i<full.size();++i)if(max_range==0||full.points.col(static_cast<Eigen::Index>(i)).norm()<=max_range)keep.push_back(i);
  Cloud c(keep.size());for(std::size_t i=0;i<keep.size();++i)c.points.col(static_cast<Eigen::Index>(i))=full.points.col(static_cast<Eigen::Index>(keep[i]));
  std::vector<Eigen::Vector3d> q;std::mt19937_64 rng(7701);std::uniform_int_distribution<std::size_t> choose(0,c.size()-1);
  for(std::size_t i=0;i<queries;++i){Eigen::Vector3d p=c.points.col(static_cast<Eigen::Index>(choose(rng)));if(i%4)p+=Eigen::Vector3d(.013,.027,.039);q.push_back(p);}
  const std::vector<std::pair<Rule,const char*>> rules{{Rule::median,"median"},{Rule::midpoint,"midpoint"}};
  auto run_ops=[&](const apexcloud::KDTree<double>& t,const std::string& op)->std::uint64_t{
    apexcloud::KDTree<double>::QueryWorkspace w;w.reserve(64);std::uint64_t h=1;
    if(op=="nearest"){for(const auto& p:q)h=mix(h,*t.nearest(p));}
    else if(op=="knn10"||op=="knn64"){const std::size_t k=op=="knn10"?10:64;for(const auto& p:q)for(const auto& n:t.knn_into(p,k,w))h=mix(h,n);}
    else{for(const auto& p:q)for(const auto& n:t.radius_into(p,0.5,w))h=mix(h,n);}
    return h;
  };
  const std::vector<std::string> ops{"nearest","knn10","knn64","radius_0.5"};
  {  // validate identical outputs between rules
    apexcloud::KDTree<double> a(c,16,1,Rule::median),b(c,16,1,Rule::midpoint);
    for(const auto& op:ops)require(run_ops(a,op)==run_ops(b,op),op+" differs between split rules");
  }
  std::cerr<<label<<": outputs identical between split rules for "<<q.size()<<" queries\n";
  std::cout<<std::setprecision(12)<<"dataset,points,queries,operation,rule,repeat,milliseconds,equivalence_verified\n";
  for(int r=-1;r<repeats;++r){  // r = -1 is the warmup
    for(std::size_t j=0;j<rules.size();++j){
      const auto& [rule,name]=rules[(j+static_cast<std::size_t>(std::max(r,0)))%rules.size()];
      std::unique_ptr<apexcloud::KDTree<double>> t;
      const double build=timed([&]{t=std::make_unique<apexcloud::KDTree<double>>(c,16,1,rule);});
      if(r>=0)std::cout<<label<<','<<c.size()<<",1,build,"<<name<<','<<r<<','<<build<<",true\n";
      for(const auto& op:ops){std::uint64_t h=0;const double ms=timed([&]{h=run_ops(*t,op);});sink=h;
        if(r>=0)std::cout<<label<<','<<c.size()<<','<<q.size()<<','<<op<<','<<name<<','<<r<<','<<ms<<",true\n";}
    }
  }
  return 0;
}catch(const std::exception& e){std::cerr<<"split-rule benchmark failed: "<<e.what()<<'\n';return 1;}}
