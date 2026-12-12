#include <apexcloud/spatial/kdtree.hpp>
#include <iostream>
#include <algorithm>
#include <numeric>
#include <random>
#include <stdexcept>
using namespace apexcloud;
static void check(bool ok){if(!ok)throw std::runtime_error("spatial check failed");}
template<class F>void invalid(F f){bool yes=false;try{f();}catch(const std::invalid_argument&){yes=true;}check(yes);}
int main(){
 std::mt19937 rng(42);std::uniform_real_distribution<double> dist(-10,10);
 PointCloud<double> c(1001);for(Eigen::Index i=0;i<c.points.size();++i)c.points.data()[i]=dist(rng);
 c.points.col(5)=c.points.col(0);KDTree tree(c);
 KDTree<double>::QueryWorkspace workspace;workspace.reserve(1200);
 for(int trial=0;trial<100;++trial){Eigen::Vector3d q(dist(rng),dist(rng),dist(rng));
  std::vector<Neighbor> expected;for(std::size_t i=0;i<c.size();++i)expected.push_back({i,(c.points.col(i)-q).squaredNorm()});
  std::sort(expected.begin(),expected.end(),[](auto a,auto b){return a.squared_distance<b.squared_distance||(a.squared_distance==b.squared_distance&&a.index<b.index);});
  for(auto k:{std::size_t(0),std::size_t(1),std::size_t(2),std::size_t(3),std::size_t(4),std::size_t(7),std::size_t(10),std::size_t(17),std::size_t(64),std::size_t(1200)}){
   auto actual=tree.knn(q,k);const auto& reused=tree.knn_into(q,k,workspace);check(reused.size()==actual.size());for(std::size_t j=0;j<actual.size();++j){check(reused[j].index==actual[j].index);check(reused[j].squared_distance==actual[j].squared_distance);}
   check(actual.size()==std::min(k,c.size()));for(std::size_t i=0;i<actual.size();++i){check(actual[i].index==expected[i].index);check(std::abs(actual[i].squared_distance-expected[i].squared_distance)<1e-11);}}
  const auto closest=tree.nearest(q);check(closest&&closest->index==expected[0].index);check(std::abs(closest->squared_distance-expected[0].squared_distance)<1e-11);
  auto actual=tree.radius(q,3.0);std::size_t n=0;for(const auto& h:expected)if(h.squared_distance<=9){check(n<actual.size()&&actual[n++].index==h.index);}check(n==actual.size());
 }
 auto ties=tree.knn(c.points.col(0),2);check(ties[0].index==0&&ties[1].index==5);check(tree.radius(c.points.col(0),0).size()==2);
 const auto original=c.points.col(0).eval();c.points.setConstant(100);check(tree.nearest(original)->index==0);
 KDTree copied=tree;check(copied.nearest(original)->index==0);
 KDTree temporary(PointCloud<double>(1));check(temporary.nearest(Eigen::Vector3d::Zero())->index==0);
 PointCloud<float> empty;KDTree empty_tree(empty);check(!empty_tree.nearest(Eigen::Vector3f::Zero()));check(empty_tree.radius(Eigen::Vector3f::Zero(),1).empty());
 invalid([&]{tree.radius(original,-1);});invalid([&]{tree.radius(original,std::numeric_limits<double>::quiet_NaN());});
 invalid([&]{tree.nearest(Eigen::Vector3d::Constant(NAN));});
 invalid([&]{tree.knn_into(Eigen::Vector3d::Constant(NAN),0,workspace);});
 invalid([&]{tree.knn(Eigen::Vector3d(std::numeric_limits<double>::infinity(),0,0),1);});
 invalid([&]{PointCloud<float> bad(1);bad.points(0,0)=NAN;KDTree bad_tree(bad);});
 check(tree.nearest(original)->index==0);
 check(tree.knn_into(original,0,workspace).empty());
 KDTree<float>::QueryWorkspace empty_workspace;check(empty_tree.knn_into(Eigen::Vector3f::Zero(),5,empty_workspace).empty());
 check(tree.batch_knn(Eigen::Matrix<double,3,2>::Zero(),2).size()==2);
 check(tree.batch_radius(Eigen::Matrix<double,3,2>::Zero(),2).size()==2);
 invalid([&]{tree.batch_knn(Eigen::MatrixXd::Zero(2,3),1);});
 PointCloud<double> extremes(3);extremes.points.setZero();extremes.points.row(0)<<1e308,1e200,2e200;KDTree extreme_tree(extremes,1);
 check(extreme_tree.nearest(Eigen::Vector3d::Zero())->index==1);
 const auto& extreme_reused=extreme_tree.knn_into(Eigen::Vector3d::Zero(),3,workspace);check(extreme_reused[0].index==1&&extreme_reused[1].index==2&&extreme_reused[2].index==0);
 auto extreme_radius=extreme_tree.radius(Eigen::Vector3d::Zero(),1.5e200);check(extreme_radius.size()==1&&extreme_radius[0].index==1);
 check(extreme_tree.radius(Eigen::Vector3d(-1e308,0,0),5e307).empty());
 PointCloud<double> tiny(2);tiny.points.setZero();tiny.points.row(0)<<3e-200,1e-200;KDTree tiny_tree(tiny,1);check(tiny_tree.nearest(Eigen::Vector3d::Zero())->index==1);auto tiny_hits=tiny_tree.radius(Eigen::Vector3d::Zero(),1.5e-200);check(tiny_hits.size()==1&&tiny_hits[0].index==1);
 // Symmetric ties must visit both branches even when public squares saturate.
 for(double scale:{1.0,1e200,1e-200}){
  PointCloud<double> symmetric(4);symmetric.points.setZero();symmetric.points.row(0)<<scale,-scale,scale,-scale;KDTree symmetric_tree(symmetric,1);
  check(symmetric_tree.nearest(Eigen::Vector3d::Zero())->index==0);
  const auto& result=symmetric_tree.knn_into(Eigen::Vector3d::Zero(),4,workspace);
  for(std::size_t i=0;i<4;++i)check(result[i].index==i);
 }
 // Thin clouds exercise occupied-span axis selection without assuming tree layout.
 PointCloud<double> thin(4096);for(std::size_t i=0;i<thin.size();++i)thin.points.col(i)=Eigen::Vector3d(static_cast<double>(i%64),static_cast<double>(i/64),1e-9*static_cast<double>(i%3));
 KDTree thin_tree(thin);
 for(int trial=0;trial<32;++trial){const Eigen::Vector3d q(trial*1.713+.013,trial*.917+.027,.039);std::vector<Neighbor> oracle;
  for(std::size_t i=0;i<thin.size();++i)oracle.push_back({i,(thin.points.col(i)-q).squaredNorm()});
  std::sort(oracle.begin(),oracle.end(),[](auto a,auto b){return a.squared_distance<b.squared_distance||(a.squared_distance==b.squared_distance&&a.index<b.index);});
  const auto actual=thin_tree.knn(q,10);for(std::size_t j=0;j<actual.size();++j)check(actual[j].index==oracle[j].index);
  const auto within=thin_tree.radius(q,1.5);std::size_t count=0;for(const auto&hit:oracle)if(hit.squared_distance<=2.25){check(count<within.size()&&within[count++].index==hit.index);}check(count==within.size());
 }
 // Exercise both sides of every bucket boundary and caller-selected leaf sizes.
 for(std::size_t n:{0,1,7,8,9,15,16,17,31,32,33,127,257}){
  PointCloud<double> bucket_cloud(n);
  for(std::size_t i=0;i<n;++i)bucket_cloud.points.col(i)=Eigen::Vector3d(dist(rng),dist(rng),dist(rng));
  if(n>1)bucket_cloud.points.col(n-1)=bucket_cloud.points.col(0);
  for(std::size_t leaf:{std::size_t(1),std::size_t(2),std::size_t(3),std::size_t(8),std::size_t(16),std::size_t(32),std::numeric_limits<std::size_t>::max()}){
   KDTree bucket_tree(bucket_cloud,leaf);
   for(int trial=0;trial<5;++trial){
    const Eigen::Vector3d q=trial==0&&n?bucket_cloud.points.col(0).eval():Eigen::Vector3d(dist(rng),dist(rng),dist(rng));
    std::vector<Neighbor> oracle;
    for(std::size_t i=0;i<n;++i)oracle.push_back({i,(bucket_cloud.points.col(i)-q).squaredNorm()});
    std::sort(oracle.begin(),oracle.end(),[](auto a,auto b){return a.squared_distance<b.squared_distance||(a.squared_distance==b.squared_distance&&a.index<b.index);});
    const auto hits=bucket_tree.knn(q,n+3);check(hits.size()==n);
    for(std::size_t i=0;i<n;++i){check(hits[i].index==oracle[i].index);check(std::abs(hits[i].squared_distance-oracle[i].squared_distance)<1e-11);}
    const auto closest=bucket_tree.nearest(q);check(bool(closest)==bool(n));if(n)check(closest->index==oracle[0].index);
    const auto radius=bucket_tree.radius(q,2);std::size_t found=0;
    for(const auto& h:oracle)if(h.squared_distance<=4){check(found<radius.size()&&radius[found++].index==h.index);}
    check(found==radius.size());
   }
  }
 }
 invalid([&]{KDTree bad_leaf(c,0);});invalid([&]{KDTree bad_empty_leaf(empty,0);});
 PointCloud<double> coincident(257);coincident.points.setConstant(3);
 for(std::size_t leaf:{1,8,16,32}){
  KDTree coincident_tree(coincident,leaf);const Eigen::Vector3d q=Eigen::Vector3d::Constant(3);
  check(coincident_tree.nearest(q)->index==0);const auto hits=coincident_tree.knn(q,17);
  for(std::size_t i=0;i<hits.size();++i)check(hits[i].index==i&&hits[i].squared_distance==0);
  const auto radius=coincident_tree.radius(q,0);check(radius.size()==257);
  for(std::size_t i=0;i<radius.size();++i)check(radius[i].index==i);
 }
 // Float inputs must be promoted before subtracting, including opposite extremes.
 for(const auto& pair:std::vector<std::pair<Eigen::Vector3f,Eigen::Vector3f>>{
     {Eigen::Vector3f(.1f,.3f,.7f),Eigen::Vector3f(-.7f,.2f,-.1f)},
     {Eigen::Vector3f::Constant(std::numeric_limits<float>::max()),Eigen::Vector3f::Constant(-std::numeric_limits<float>::max())}}){
  double expected=0;
  for(int d=0;d<3;++d){const double delta=double(pair.first[d])-double(pair.second[d]);expected+=delta*delta;}
  const auto actual=detail::wide_squared_distance(pair.first,pair.second);check(double(actual)==expected);
 }
 // Scaled fallbacks use exact power-of-two scaling: equal distances at extreme
 // scales stay bit-identical regardless of coordinate magnitude, and opposite
 // DBL_MAX extremes are exactly four times the one-sided square.
 for(int exponent:{-600,-540,-515,-490,490,600}){
  const double s=std::ldexp(1.0,exponent);
  const auto unit=detail::wide_squared_distance(Eigen::Vector3d(0,0,s),Eigen::Vector3d::Zero().eval());
  for(const auto& pair:std::vector<std::pair<Eigen::Vector3d,Eigen::Vector3d>>{{{5,4,3},{5,4,2}},{{0,0,1},{0,0,2}},{{3,1,5},{3,0,5}},{{-5,7,1},{-4,7,1}}}){
   const auto d=detail::wide_squared_distance((pair.first*s).eval(),(pair.second*s).eval());check(d==unit&&!(d<unit)&&!(unit<d));
  }
  const auto half=detail::wide_squared_distance(Eigen::Vector3d(2.5*s,2*s,1.5*s),Eigen::Vector3d(2*s,2*s,s));
  const auto mirrored=detail::wide_squared_distance(Eigen::Vector3d(2.5*s,2*s,1.5*s),Eigen::Vector3d(3*s,2*s,2*s));
  check(half==mirrored&&half<unit&&detail::scaled_square(s)==unit);
  check(detail::scaled_difference_square(5*s,4*s)==unit);
 }
 {
  const double big=std::numeric_limits<double>::max();
  const auto one_sided=detail::wide_squared_distance(Eigen::Vector3d(big,0,0),Eigen::Vector3d::Zero().eval());
  const auto opposite=detail::wide_squared_distance(Eigen::Vector3d(big,0,0),Eigen::Vector3d(-big,0,0));
  check(opposite.value==one_sided.value&&opposite.exponent==one_sided.exponent+2&&one_sided<opposite);
  check(double(opposite)==std::numeric_limits<double>::infinity());
  check(detail::wide_squared_distance(Eigen::Vector3d(big,-big,1),Eigen::Vector3d(big,-big,1)).value==0);
 }
 // Analytic ranks remain meaningful even when public squared distances are 0/Inf.
 for(double scale:{1e-300,1e-200,1e-160,1e-155,1e-100,1.,1e100,1e150,1e153,1e160,1e200,1e300}){
  PointCloud<double> scaled(257);scaled.points.setZero();
  for(std::size_t i=0;i<scaled.size();++i)scaled.points(0,i)=(int(i%65)-32)*scale;
  for(std::size_t leaf:{1,16}){
   KDTree scaled_tree(scaled,leaf);
   for(double offset:{0.,.125}){
    const Eigen::Vector3d q(offset*scale,0,0);std::vector<std::size_t> rank(scaled.size());std::iota(rank.begin(),rank.end(),0);
    auto displacement=[&](std::size_t i){return std::abs(double(int(i%65)-32)-offset);};
    std::sort(rank.begin(),rank.end(),[&](auto a,auto b){return displacement(a)<displacement(b)||(displacement(a)==displacement(b)&&a<b);});
    check(scaled_tree.nearest(q)->index==rank[0]);
    for(std::size_t k:{1,2,3,4,7,8,10,17,64,256,300}){
     const auto& hits=scaled_tree.knn_into(q,k,workspace);check(hits.size()==std::min(k,rank.size()));
     for(std::size_t i=0;i<hits.size();++i)check(hits[i].index==rank[i]);
    }
    const auto hits=scaled_tree.radius(q,4*scale);std::size_t found=0;
    for(auto i:rank)if(displacement(i)<=4){check(found<hits.size()&&hits[found++].index==i);}
    check(found==hits.size());
   }
  }
 }
 // Cell-distance pruning and both kNN candidate sets (sorted k<=32, heap k>32)
 // on exact integer lattices: duplicate positions, queries on split planes and
 // half-integer queries equidistant from many points. Power-of-two scales keep
 // the ranks exact and push squared distances through overflow, underflow and
 // the boundaries where pruning falls back to scaled plane bounds.
 {
  std::vector<Eigen::Vector3i> lattice;
  for(int x=0;x<6;++x)for(int y=0;y<5;++y)for(int z=0;z<4;++z)for(int copy=0;copy<3;++copy)lattice.emplace_back(x,y,z);
  std::shuffle(lattice.begin(),lattice.end(),rng);
  const std::vector<Eigen::Vector3d> unit_queries{{0,0,0},{2,2,2},{2.5,2,1.5},{2.5,2.5,1.5},{3,1.5,2},{-1,-1,-1},{5,4,3},{6.5,0,1.5},{2.25,1.75,0.5}};
  for(int exponent:{0,-460,-470,-490,-515,-600,490,505,600}){
   const double scale=std::ldexp(1.0,exponent);
   PointCloud<double> grid(lattice.size());
   for(std::size_t i=0;i<lattice.size();++i)grid.points.col(i)=lattice[i].cast<double>()*scale;
   for(std::size_t leaf:{std::size_t(1),std::size_t(2),std::size_t(16)}){
    KDTree grid_tree(grid,leaf);
    for(const auto& unit:unit_queries){
     const Eigen::Vector3d q=unit*scale;
     // Unit-lattice squared distances are exact multiples of 1/16.
     auto unit_distance=[&](std::size_t i){return (lattice[i].cast<double>()-unit).squaredNorm();};
     std::vector<std::size_t> rank(lattice.size());std::iota(rank.begin(),rank.end(),0);
     std::sort(rank.begin(),rank.end(),[&](auto a,auto b){return unit_distance(a)<unit_distance(b)||(unit_distance(a)==unit_distance(b)&&a<b);});
     check(grid_tree.nearest(q)->index==rank[0]);
     for(std::size_t k:{1,2,3,5,8,24,31,32,33,40,64,100,360,400}){
      const auto& hits=grid_tree.knn_into(q,k,workspace);check(hits.size()==std::min(k,rank.size()));
      for(std::size_t i=0;i<hits.size();++i){
       check(hits[i].index==rank[i]);
       if(exponent==0)check(hits[i].squared_distance==unit_distance(rank[i]));
      }
      const auto copied=grid_tree.knn(q,k);check(copied.size()==hits.size());
      for(std::size_t i=0;i<hits.size();++i)check(copied[i].index==hits[i].index);
     }
     for(double r:{0.,1.,1.5,2.}){
      const auto within=grid_tree.radius(q,r*scale);std::size_t found=0;
      for(auto i:rank)if(unit_distance(i)<=r*r){check(found<within.size()&&within[found++].index==i);}
      check(found==within.size());
     }
    }
   }
  }
 }
 // Random property check against an exhaustive oracle that uses the defined
 // metric itself, ordered by (scaled distance, original index). Coarse random
 // coordinates create duplicates and exact cross-split ties at every scale.
 {
  std::uniform_int_distribution<int> coarse(-6,6);std::uniform_real_distribution<double> fine(-1,1);
  for(int exponent:{-530,-505,-300,0,300,512,520}){
   const double scale=std::ldexp(1.0,exponent);
   PointCloud<double> random_cloud(700);
   for(std::size_t i=0;i<random_cloud.size();++i)for(int d=0;d<3;++d)
    random_cloud.points(d,i)=(i%2?coarse(rng)*0.5:fine(rng))*scale;
   for(std::size_t leaf:{std::size_t(1),std::size_t(16)}){
    KDTree random_tree(random_cloud,leaf);
    for(int trial=0;trial<12;++trial){
     Eigen::Vector3d q;for(int d=0;d<3;++d)q[d]=(trial%3==0?coarse(rng)*0.25:fine(rng)*1.5)*scale;
     using Scaled=detail::ScaledSquaredDistance;std::vector<std::pair<Scaled,std::size_t>> oracle;
     for(std::size_t i=0;i<random_cloud.size();++i)oracle.push_back({detail::wide_squared_distance(random_cloud.points.col(i),q),i});
     std::sort(oracle.begin(),oracle.end(),[](const auto&a,const auto&b){return a.first<b.first||(a.first==b.first&&a.second<b.second);});
     check(random_tree.nearest(q)->index==oracle[0].second);
     for(std::size_t k:{1,10,32,33,100}){
      const auto& hits=random_tree.knn_into(q,k,workspace);check(hits.size()==k);
      for(std::size_t i=0;i<k;++i)check(hits[i].index==oracle[i].second&&hits[i].squared_distance==double(oracle[i].first));
     }
     // Scaled exponents are even, so this radius is representable at every scale.
     const auto& reference=oracle[40].first;
     const double r=std::sqrt(reference.value)*std::ldexp(1.0,reference.exponent/2);
     const auto r2=detail::scaled_square(r);const auto within=random_tree.radius(q,r);std::size_t found=0;
     for(const auto&[d2,i]:oracle)if(d2<=r2){check(found<within.size()&&within[found++].index==i);}
     check(found==within.size()&&found>0);
    }
   }
  }
 }
 // Root bounding-box offsets: queries outside the cloud on one or more axes,
 // including offsets whose squares or differences overflow, against the oracle.
 {
  PointCloud<double> slab(600);std::uniform_real_distribution<double> wide(-50,50);
  for(std::size_t i=0;i<slab.size();++i)slab.points.col(i)=Eigen::Vector3d(wide(rng),wide(rng)*1e-3,(i%3)*1e-6);
  slab.points.col(7)=slab.points.col(3);
  const double big=std::numeric_limits<double>::max();
  const std::vector<Eigen::Vector3d> outside{{0,1,0},{0,0,2},{60,-.5,.25},{-70,3,-4},{10,.06,0},{0,1e200,0},
    {1e300,-1e300,0},{-big,big,big},{0,0,-1e-300},{25,0.0499,1e-7}};
  for(std::size_t leaf:{std::size_t(1),std::size_t(16)}){
   KDTree slab_tree(slab,leaf);
   for(const auto& q:outside){
    using Scaled=detail::ScaledSquaredDistance;std::vector<std::pair<Scaled,std::size_t>> oracle;
    for(std::size_t i=0;i<slab.size();++i)oracle.push_back({detail::wide_squared_distance(slab.points.col(i),q),i});
    std::sort(oracle.begin(),oracle.end(),[](const auto&a,const auto&b){return a.first<b.first||(a.first==b.first&&a.second<b.second);});
    check(slab_tree.nearest(q)->index==oracle[0].second);
    for(std::size_t k:{1,5,32,33,64}){
     const auto& hits=slab_tree.knn_into(q,k,workspace);
     for(std::size_t i=0;i<k;++i)check(hits[i].index==oracle[i].second);
    }
    const auto& reference=oracle[20].first;
    const double r=std::sqrt(reference.value)*std::ldexp(1.0,reference.exponent/2);
    if(std::isfinite(r)){
     const auto r2=detail::scaled_square(r);const auto within=slab_tree.radius(q,r);std::size_t found=0;
     for(const auto&[d2,i]:oracle)if(d2<=r2){check(found<within.size()&&within[found++].index==i);}
     check(found==within.size()&&found>0);
    }
   }
  }
 }
 // Coincident leaves: many copies per position (beyond any leaf size), copies
 // of one position interleaved by index with others, +0/-0 coordinates and
 // scattered ordinary points. Ties must return the lowest original indices.
 {
  std::vector<std::size_t> owner(900);
  for(std::size_t i=0;i<owner.size();++i)owner[i]=i%5;
  std::shuffle(owner.begin(),owner.end(),rng);
  PointCloud<double> copies(owner.size()+40);
  const std::vector<Eigen::Vector3d> sites{{0,0,0},{1,0,0},{0,1,0},{1,1,0},{0.5,0.5,0}};
  for(std::size_t i=0;i<owner.size();++i){copies.points.col(i)=sites[owner[i]];if(owner[i]==0&&i%2)copies.points.col(i)=Eigen::Vector3d(-0.0,-0.0,0.0);}
  for(std::size_t i=owner.size();i<copies.size();++i)copies.points.col(i)=Eigen::Vector3d(dist(rng),dist(rng),dist(rng))*0.1;
  const std::vector<Eigen::Vector3d> probes_c{{0,0,0},{-0.0,0,0},{0.5,0.5,0},{0.25,0.25,0},{0.75,0.5,0.1},{1,1,0},{3,3,3}};
  for(std::size_t leaf:{std::size_t(1),std::size_t(4),std::size_t(16),std::size_t(64)}){
   KDTree copy_tree(copies,leaf);
   for(const auto& q:probes_c){
    // The oracle uses the library metric, so contraction settings cannot make
    // it disagree with the tree by an ulp.
    std::vector<Neighbor> oracle;
    for(std::size_t i=0;i<copies.size();++i)oracle.push_back({i,double(detail::wide_squared_distance(copies.points.col(i),q))});
    std::sort(oracle.begin(),oracle.end(),[](auto a,auto b){return a.squared_distance<b.squared_distance||(a.squared_distance==b.squared_distance&&a.index<b.index);});
    const auto best=copy_tree.nearest(q);check(best->index==oracle[0].index&&best->squared_distance==oracle[0].squared_distance);
    for(std::size_t k:{1,2,17,32,33,64,181,200,940,1000}){
     const auto& hits=copy_tree.knn_into(q,k,workspace);check(hits.size()==std::min(k,oracle.size()));
     for(std::size_t i=0;i<hits.size();++i)check(hits[i].index==oracle[i].index&&hits[i].squared_distance==oracle[i].squared_distance);
    }
    for(double r:{0.,0.5,std::sqrt(0.125),1.}){
     const auto within=copy_tree.radius(q,r);std::size_t found=0;
     for(const auto& h:oracle)if(h.squared_distance<=r*r){check(found<within.size()&&within[found].index==h.index&&within[found].squared_distance==h.squared_distance);++found;}
     check(found==within.size());
    }
   }
  }
  PointCloud<double> all_same(300);all_same.points.setConstant(-2.5);KDTree same_tree(all_same,8);
  check(same_tree.nearest(Eigen::Vector3d(1,2,3))->index==0);
  const auto& same_hits=same_tree.knn_into(Eigen::Vector3d(1,2,3),40,workspace);
  for(std::size_t i=0;i<same_hits.size();++i)check(same_hits[i].index==i);
 }
 // radius_into matches radius exactly and reuses one workspace across queries,
 // including after a larger kNN result and for an empty result.
 {
  KDTree<double>::QueryWorkspace reuse;
  for(int trial=0;trial<40;++trial){
   const Eigen::Vector3d q(dist(rng),dist(rng),dist(rng));const double r=trial%5==0?0.:std::abs(dist(rng))*0.4;
   const auto fresh=tree.radius(q,r);
   if(trial%7==0)tree.knn_into(q,50,reuse);
   const auto& reused=tree.radius_into(q,r,reuse);check(reused.size()==fresh.size());
   for(std::size_t i=0;i<fresh.size();++i)check(reused[i].index==fresh[i].index&&reused[i].squared_distance==fresh[i].squared_distance);
  }
  check(tree.radius_into(Eigen::Vector3d::Constant(1e6),1.0,reuse).empty());
  check(empty_tree.radius_into(Eigen::Vector3f::Zero(),1,empty_workspace).empty());
  invalid([&]{tree.radius_into(original,-1,reuse);});
  invalid([&]{tree.radius_into(Eigen::Vector3d::Constant(NAN),1,reuse);});
 }
 // Median ties on the split axis: runs placed wholly left or right, and runs
 // too large for either side that are split by original index.
 for(double share:{0.1,0.3,0.6,0.95}){
  PointCloud<double> ties(800);
  for(std::size_t i=0;i<ties.size();++i){
   const bool tied=(i*7919)%ties.size()<static_cast<std::size_t>(share*ties.size());
   ties.points.col(i)=Eigen::Vector3d(tied?1.5:std::floor(dist(rng)*4)/4,std::floor(dist(rng))*0.5,(i%3)*0.25);
  }
  for(std::size_t leaf:{std::size_t(1),std::size_t(8),std::size_t(16)}){
   KDTree tie_tree(ties,leaf);
   for(int trial=0;trial<10;++trial){
    const Eigen::Vector3d q=trial<3?ties.points.col(trial*37).eval():Eigen::Vector3d(std::floor(dist(rng)*4)/4,std::floor(dist(rng))*0.5,0.25*(trial%3));
    std::vector<Neighbor> oracle;
    for(std::size_t i=0;i<ties.size();++i)oracle.push_back({i,double(detail::wide_squared_distance(ties.points.col(i),q))});
    std::sort(oracle.begin(),oracle.end(),[](auto a,auto b){return a.squared_distance<b.squared_distance||(a.squared_distance==b.squared_distance&&a.index<b.index);});
    check(tie_tree.nearest(q)->index==oracle[0].index);
    for(std::size_t k:{1,9,32,33,64,100}){
     const auto& hits=tie_tree.knn_into(q,k,workspace);
     for(std::size_t i=0;i<hits.size();++i)check(hits[i].index==oracle[i].index&&hits[i].squared_distance==oracle[i].squared_distance);
    }
    for(double r:{0.,0.5,1.25}){
     const auto& within=tie_tree.radius_into(q,r,workspace);std::size_t found=0;
     for(const auto& h:oracle)if(h.squared_distance<=r*r){check(found<within.size()&&within[found].index==h.index);++found;}
     check(found==within.size());
    }
   }
  }
 }
 // Threaded construction and batch queries: identical results for any thread
 // count, on clouds large enough to take the parallel construction path.
 {
  PointCloud<double> big(90000);std::uniform_real_distribution<double> wide(-50,50);
  for(std::size_t i=0;i<big.size();++i){
   if(i%7==0)big.points.col(i)=Eigen::Vector3d(std::floor(wide(rng)),std::floor(wide(rng)),0);  // ties
   else big.points.col(i)=Eigen::Vector3d(wide(rng),wide(rng),wide(rng)*0.1);
  }
  KDTree serial(big,16,1);
  Eigen::Matrix<double,3,Eigen::Dynamic> queries(3,300);
  for(Eigen::Index i=0;i<queries.cols();++i)queries.col(i)=i%3==0?big.points.col(i*101).eval():Eigen::Vector3d(wide(rng),wide(rng),wide(rng)*0.1);
  const auto serial_knn=serial.batch_knn(queries,24,1);const auto serial_radius=serial.batch_radius(queries,2.0,1);
  auto same_hits=[](const std::vector<Neighbor>& a,const std::vector<Neighbor>& b){
   check(a.size()==b.size());for(std::size_t i=0;i<a.size();++i)check(a[i].index==b[i].index&&a[i].squared_distance==b[i].squared_distance);};
  for(std::size_t threads:{std::size_t(2),std::size_t(3),std::size_t(4),std::size_t(0)}){
   KDTree threaded(big,16,threads);
   const auto knn_hits=threaded.batch_knn(queries,24,threads);const auto radius_hits=threaded.batch_radius(queries,2.0,threads);
   check(knn_hits.size()==serial_knn.size()&&radius_hits.size()==serial_radius.size());
   for(std::size_t i=0;i<knn_hits.size();++i){same_hits(knn_hits[i],serial_knn[i]);same_hits(radius_hits[i],serial_radius[i]);}
   for(Eigen::Index i=0;i<queries.cols();i+=17)check(threaded.nearest(queries.col(i))->index==serial.nearest(queries.col(i))->index);
  }
  Eigen::Matrix<double,3,Eigen::Dynamic> bad=queries;bad(1,150)=std::numeric_limits<double>::quiet_NaN();
  invalid([&]{serial.batch_knn(bad,3,4);});invalid([&]{serial.batch_radius(bad,1.0,4);});
  check(serial.batch_knn(Eigen::Matrix<double,3,Eigen::Dynamic>(3,0),3,4).empty());
  invalid([&]{KDTree bad_leaf(big,0,4);});
 }
 // Sliding-midpoint split rule: identical results to the oracle and to the
 // median rule on far outliers, exponential spacing (depth guard), duplicates,
 // quantized coordinates and threaded construction.
 {
  std::vector<PointCloud<double>> clouds;
  {PointCloud<double> c(3000);for(std::size_t i=0;i<c.size();++i)c.points.col(i)=i%2?Eigen::Vector3d(dist(rng),dist(rng),dist(rng)):Eigen::Vector3d(dist(rng)*1e7,dist(rng)*1e7,dist(rng)*1e8);clouds.push_back(c);}
  {PointCloud<double> c(1500);for(std::size_t i=0;i<c.size();++i)c.points.col(i)=Eigen::Vector3d(std::ldexp(1.0,static_cast<int>(i%900)-450),(i%7)*0.5,0);clouds.push_back(c);}
  {PointCloud<double> c(2500);for(std::size_t i=0;i<c.size();++i)c.points.col(i)=Eigen::Vector3d(std::floor(dist(rng)*4)/4,std::floor(dist(rng)*4)/4,(i%5)*0.25);clouds.push_back(c);}
  {PointCloud<double> c(40000);for(std::size_t i=0;i<c.size();++i)c.points.col(i)=i%3?Eigen::Vector3d(dist(rng),dist(rng),dist(rng)):Eigen::Vector3d(std::floor(dist(rng)),0,0);clouds.push_back(c);}
  for(const auto& cloud:clouds){
   KDTree median(cloud,16,1,KDTreeSplitRule::median),midpoint(cloud,16,1,KDTreeSplitRule::midpoint),threaded(cloud,4,4,KDTreeSplitRule::midpoint);
   for(int trial=0;trial<25;++trial){
    const Eigen::Vector3d q=trial%3==0?cloud.points.col((trial*977)%cloud.size()).eval():Eigen::Vector3d(dist(rng),dist(rng),dist(rng)*(trial%2?1.0:1e7));
    using Scaled=detail::ScaledSquaredDistance;std::vector<std::pair<Scaled,std::size_t>> oracle;
    for(std::size_t i=0;i<cloud.size();++i)oracle.push_back({detail::wide_squared_distance(cloud.points.col(i),q),i});
    std::sort(oracle.begin(),oracle.end(),[](const auto&a,const auto&b){return a.first<b.first||(a.first==b.first&&a.second<b.second);});
    for(const auto* tree:{&median,&midpoint,&threaded}){
     check(tree->nearest(q)->index==oracle[0].second);
     for(std::size_t k:{1,10,33,64,100}){
      const auto& hits=tree->knn_into(q,k,workspace);
      for(std::size_t i=0;i<hits.size();++i)check(hits[i].index==oracle[i].second&&hits[i].squared_distance==double(oracle[i].first));
     }
     const auto& reference=oracle[30].first;const double r=std::sqrt(reference.value)*std::ldexp(1.0,reference.exponent/2);
     const auto r2=detail::scaled_square(r);const auto& within=tree->radius_into(q,r,workspace);std::size_t found=0;
     for(const auto&[d2,i]:oracle)if(d2<=r2){check(found<within.size()&&within[found].index==i);++found;}
     check(found==within.size());
    }
   }
  }
 }
 // Large ranges use block partitions and two-pivot median selection. Clouds
 // above that size with a dominant value, sorted and reverse-sorted input,
 // few distinct values and extreme scales must match the oracle for 1 and 4
 // threads and both split rules (nearest uses the plain path when ordinary).
 {
  std::vector<PointCloud<double>> clouds;const std::size_t n=110000;
  {PointCloud<double> c(n);for(std::size_t i=0;i<n;++i)c.points.col(i)=Eigen::Vector3d(i%10?3.0:dist(rng),dist(rng),dist(rng));clouds.push_back(c);}
  {PointCloud<double> c(n);for(std::size_t i=0;i<n;++i)c.points.col(i)=Eigen::Vector3d(double(i)*1e-3,double(i%97)*1e-2,0);clouds.push_back(c);}
  {PointCloud<double> c(n);for(std::size_t i=0;i<n;++i)c.points.col(i)=Eigen::Vector3d(double(n-i)*1e-3,1,double(i%3));clouds.push_back(c);}
  {PointCloud<double> c(n);for(std::size_t i=0;i<n;++i)c.points.col(i)=Eigen::Vector3d(double(i%3),double(i%2),0);clouds.push_back(c);}
  {PointCloud<double> c(n);for(std::size_t i=0;i<n;++i)c.points.col(i)=Eigen::Vector3d(std::ldexp(dist(rng),i%2?-600:500),std::ldexp(dist(rng),-600),dist(rng));clouds.push_back(c);}
  for(const auto& cloud:clouds){
   const KDTree a(cloud,16,1),b(cloud,16,4),c(cloud,16,4,KDTreeSplitRule::midpoint);
   for(int trial=0;trial<12;++trial){
    const Eigen::Vector3d q=trial%2?cloud.points.col((trial*7919)%n).eval()+Eigen::Vector3d(1e-4,0,0):Eigen::Vector3d(dist(rng),dist(rng),dist(rng));
    using Scaled=detail::ScaledSquaredDistance;std::vector<std::pair<Scaled,std::size_t>> oracle;oracle.reserve(n);
    for(std::size_t i=0;i<n;++i)oracle.push_back({detail::wide_squared_distance(cloud.points.col(i),q),i});
    std::partial_sort(oracle.begin(),oracle.begin()+40,oracle.end(),[](const auto&x,const auto&y){return x.first<y.first||(x.first==y.first&&x.second<y.second);});
    for(const auto* tree:{&a,&b,&c}){
     const auto best=tree->nearest(q);check(best->index==oracle[0].second&&best->squared_distance==double(oracle[0].first));
     const auto& hits=tree->knn_into(q,40,workspace);check(hits.size()==40);
     for(std::size_t i=0;i<hits.size();++i)check(hits[i].index==oracle[i].second&&hits[i].squared_distance==double(oracle[i].first));
    }
   }
  }
 }
 // Unchecked plain search on lattice coordinates (zero or magnitude in
 // [2^-459, 2^500]): boundary magnitudes, ties and near-equal values must match
 // the oracle; one off-lattice point or query keeps the checked path.
 {
  const double lo=std::ldexp(1.0,-459),hi=std::ldexp(1.0,500);
  std::vector<double> values{0.0,lo,-lo,lo*3,std::nextafter(lo*2,1.0),hi,-hi,hi*0.75,1.0,std::nextafter(1.0,2.0),-2.5};
  std::uniform_int_distribution<std::size_t> pick(0,values.size()-1);
  for(int variant=0;variant<3;++variant){
   PointCloud<double> cloud(4000);
   for(std::size_t i=0;i<cloud.size();++i)cloud.points.col(i)=Eigen::Vector3d(values[pick(rng)],values[pick(rng)],values[pick(rng)]);
   if(variant==1)cloud.points(0,17)=std::ldexp(1.0,-470);  // off lattice: whole tree checked
   const KDTree tree(cloud,8,1),mid(cloud,8,1,KDTreeSplitRule::midpoint);
   for(int trial=0;trial<40;++trial){
    Eigen::Vector3d q(values[pick(rng)],values[pick(rng)],values[pick(rng)]);
    if(variant==1&&trial%3==0)q=Eigen::Vector3d(std::nextafter(std::ldexp(1.0,-470),1.0),cloud.points(1,17),cloud.points(2,17));  // delta 2^-522
    if(variant==2&&trial%2){q[1]=std::ldexp(1.0,-480);if(trial%4==1)q[1]=std::nextafter(lo,1.0)-lo;}  // off-lattice query
    using Scaled=detail::ScaledSquaredDistance;std::vector<std::pair<Scaled,std::size_t>> oracle;
    for(std::size_t i=0;i<cloud.size();++i)oracle.push_back({detail::wide_squared_distance(cloud.points.col(i),q),i});
    std::sort(oracle.begin(),oracle.end(),[](const auto&a,const auto&b){return a.first<b.first||(a.first==b.first&&a.second<b.second);});
    for(const auto* t:{&tree,&mid}){
     const auto best=t->nearest(q);check(best->index==oracle[0].second&&best->squared_distance==double(oracle[0].first));
     for(std::size_t k:{1,7,64,65}){
      const auto& hits=t->knn_into(q,k,workspace);check(hits.size()==k);
      for(std::size_t i=0;i<hits.size();++i)check(hits[i].index==oracle[i].second&&hits[i].squared_distance==double(oracle[i].first));
     }
     for(double r:{0.0,lo,1.0,2.0}){
      const auto r2=detail::scaled_square(r);const auto& within=t->radius_into(q,r,workspace);std::size_t found=0;
      for(const auto&[d2,i]:oracle)if(d2<=r2){check(found<within.size()&&within[found].index==i&&within[found].squared_distance==double(d2));++found;}
      check(found==within.size());
     }
    }
   }
  }
 }
 // Radius results sorted by distance buckets: many results, crowded buckets
 // (coincident points), tiny radii where the bucket scale overflows, and
 // ordinary radii must give exactly the (distance, index) oracle order.
 {
  PointCloud<double> cloud(3400);std::uniform_real_distribution<double> near(-1.0,1.0);
  for(std::size_t i=0;i<cloud.size();++i)
   cloud.points.col(i)=i%17==0?Eigen::Vector3d(1,2,3):Eigen::Vector3d(1+near(rng),2+near(rng),3+near(rng)*0.1);
  const KDTree tree(cloud,16,1);
  for(int trial=0;trial<12;++trial){
   const Eigen::Vector3d q=trial<4?Eigen::Vector3d(1,2,3):Eigen::Vector3d(1+near(rng),2+near(rng),3);
   for(double r:{0.0,std::ldexp(1.0,-511),std::ldexp(1.0,-500),0.05,0.3,1.0,3.0}){
    using Scaled=detail::ScaledSquaredDistance;std::vector<std::pair<Scaled,std::size_t>> oracle;
    const auto r2=detail::scaled_square(r);
    for(std::size_t i=0;i<cloud.size();++i){const auto d=detail::wide_squared_distance(cloud.points.col(i),q);if(d<=r2)oracle.push_back({d,i});}
    std::sort(oracle.begin(),oracle.end(),[](const auto&x,const auto&y){return x.first<y.first||(x.first==y.first&&x.second<y.second);});
    const auto& hits=tree.radius_into(q,r,workspace);check(hits.size()==oracle.size());
    for(std::size_t i=0;i<hits.size()&&i<oracle.size();++i)check(hits[i].index==oracle[i].second&&hits[i].squared_distance==double(oracle[i].first));
   }
  }
 }
 // radius_count equals radius_into(...).size(), capped, on lattice clouds (count
 // path) and off-lattice clouds (fallback), including coincident points.
 {
  std::uniform_real_distribution<double> u(-2.0,2.0);
  for(int variant=0;variant<2;++variant){
   PointCloud<double> cloud(2500);
   for(std::size_t i=0;i<cloud.size();++i)cloud.points.col(i)=i%9==0?Eigen::Vector3d(0.5,0.5,0):Eigen::Vector3d(u(rng),u(rng),u(rng)*0.2);
   if(variant==1)cloud.points(0,3)=std::ldexp(1.0,-470);  // off lattice
   const KDTree tree(cloud,8,1);
   for(int trial=0;trial<30;++trial){
    const Eigen::Vector3d q=trial%5==0?Eigen::Vector3d(0.5,0.5,0):Eigen::Vector3d(u(rng),u(rng),0);
    for(double r:{0.0,0.05,0.3,1.0,5.0}){
     const auto full=tree.radius_into(q,r,workspace).size();
     check(tree.radius_count(q,r)==full);
     for(std::size_t cap:{std::size_t(0),std::size_t(1),std::size_t(6),full,full+3})check(tree.radius_count(q,r,cap)==std::min(full,cap));
    }
   }
   invalid([&]{tree.radius_count(Eigen::Vector3d(0,0,0),-1.0);});
  }
 }
 // Node-box bounds: queries far off a thin curved surface (and outside the root
 // box) must match the oracle for nearest, kNN, radius and radius_count, at
 // ordinary and extreme scales (where box bounds fall back to visiting).
 {
  std::uniform_real_distribution<double> ang(0,6.283185307179586),hgt(0,1);
  for(int scale_exp:{0,-500,480}){
   const double s=std::ldexp(1.0,scale_exp);PointCloud<double> shell(20000);
   for(std::size_t i=0;i<shell.size();++i){const double a=ang(rng);shell.points.col(i)=s*Eigen::Vector3d(std::cos(a),std::sin(a)*0.5,hgt(rng)*0.3);}
   const KDTree tree(shell,16,1),mid(shell,16,1,KDTreeSplitRule::midpoint);
   for(int trial=0;trial<24;++trial){
    const double far_off=trial%3==0?0.05:(trial%3==1?0.4:3.0);
    const Eigen::Vector3d q=s*Eigen::Vector3d(0.3*std::cos(trial*0.7)+far_off*(trial%2?1:-1),0.2*std::sin(trial*1.3),0.15+far_off*0.5);
    using Scaled=detail::ScaledSquaredDistance;std::vector<std::pair<Scaled,std::size_t>> oracle;
    for(std::size_t i=0;i<shell.size();++i)oracle.push_back({detail::wide_squared_distance(shell.points.col(i),q),i});
    std::sort(oracle.begin(),oracle.end(),[](const auto&x,const auto&y){return x.first<y.first||(x.first==y.first&&x.second<y.second);});
    for(const auto* t:{&tree,&mid}){
     const auto best=t->nearest(q);check(best->index==oracle[0].second&&best->squared_distance==double(oracle[0].first));
     for(std::size_t k:{1,10,64,100}){
      const auto& hits=t->knn_into(q,k,workspace);check(hits.size()==k);
      for(std::size_t i=0;i<k;++i)check(hits[i].index==oracle[i].second&&hits[i].squared_distance==double(oracle[i].first));
     }
     const auto& ref=oracle[40].first;const double r=std::sqrt(ref.value)*std::ldexp(1.0,ref.exponent/2);
     const auto r2=detail::scaled_square(r);std::size_t expected=0;for(const auto&[d2,i]:oracle)expected+=d2<=r2;
     const auto& within=t->radius_into(q,r,workspace);check(within.size()==expected);
     for(std::size_t i=0;i<within.size();++i)check(within[i].index==oracle[i].second);
     check(t->radius_count(q,r)==expected&&t->radius_count(q,r,7)==std::min<std::size_t>(expected,7));
    }
   }
  }
 }
 // storage_order is a permutation of the input indices.
 {
  PointCloud<double> c(5000);std::mt19937_64 g(9);std::uniform_real_distribution<double> u(-3,3);
  for(Eigen::Index i=0;i<c.points.cols();++i)c.points.col(i)<<u(g),u(g),u(g);
  for(auto rule:{KDTreeSplitRule::median,KDTreeSplitRule::midpoint}){
   const KDTree<double> t(c,16,1,rule);auto o=t.storage_order();std::sort(o.begin(),o.end());
   bool permutation=o.size()==c.size();for(std::size_t i=0;permutation&&i<o.size();++i)permutation=o[i]==i;check(permutation);
  }
 }
 std::cout<<"spatial tests passed\n";
}
