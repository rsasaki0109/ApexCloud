#include <apexcloud/registration/ndt.hpp>
#include <cmath>
#include <iostream>
#include <limits>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>
static void check(bool ok,int line=__builtin_LINE()) {if(!ok)throw std::runtime_error("NDT check failed at line "+std::to_string(line));}
template<class F> static void bad(F&& f,int line=__builtin_LINE()) {
  bool threw=false;try{f();}catch(const std::invalid_argument&){threw=true;}check(threw,line);
}
int main() {
  constexpr double nan=std::numeric_limits<double>::quiet_NaN(),inf=std::numeric_limits<double>::infinity();
  // Gaussian fit: d1 exp(-d2 x^2/2) + d3 equals -log(c1 exp(-x^2/2) + c2) at x = 0
  // and x = 1 and tends to it as x grows (d3 = -log c2), evaluated here directly.
  for(double outlier:{0.05,0.3,0.55,0.9})for(double resolution:{0.1,0.5,1.0,2.0,10.0}){
    const auto fit=apexcloud::detail::ndt_gaussian_fit(outlier,resolution);
    const double c1=10*(1-outlier),c2=outlier/(resolution*resolution*resolution),d3=-std::log(c2);
    auto exact=[&](double x){return -std::log(c1*std::exp(-0.5*x*x)+c2);};
    auto approx=[&](double x){return fit.d1*std::exp(-0.5*fit.d2*x*x)+d3;};
    check(fit.d1<0&&fit.d2>0);
    check(std::abs(approx(0)-exact(0))<1e-12*std::max(1.0,std::abs(exact(0))));
    check(std::abs(approx(1)-exact(1))<1e-11*std::max(1.0,std::abs(exact(1))));
    check(std::abs(approx(40)-exact(40))<1e-9*std::max(1.0,std::abs(d3)));
  }
  bad([&]{(void)apexcloud::detail::ndt_gaussian_fit(0,1);});
  bad([&]{(void)apexcloud::detail::ndt_gaussian_fit(1,1);});
  bad([&]{(void)apexcloud::detail::ndt_gaussian_fit(nan,1);});
  bad([&]{(void)apexcloud::detail::ndt_gaussian_fit(0.5,0);});
  bad([&]{(void)apexcloud::detail::ndt_gaussian_fit(0.5,inf);});
  bad([&]{(void)apexcloud::detail::ndt_gaussian_fit(0.5,1e120);});  // c1 / c2 overflows

  // Voxel map: sample mean and covariance (n - 1), eigenvalue clamping,
  // dropped sparse and coincident voxels, first-appearance order.
  {
    std::vector<Eigen::Vector3d> pts;
    // Voxel (2,0,0) of size 1: a planar 3x3 grid, spacing 0.2, at z = 0.5.
    for(int a=-1;a<=1;++a)for(int b=-1;b<=1;++b)pts.emplace_back(2.5+0.2*a,0.5+0.1*b,0.5);
    // Voxel (-1,-1,-1): 6 coincident points. Voxel (0,0,0): 5 points.
    for(int i=0;i<6;++i)pts.emplace_back(-0.5,-0.5,-0.5);
    for(int i=0;i<5;++i)pts.emplace_back(0.1*i,0.1,0.1);
    // Voxel (0,3,0): a cube's 8 corners at +-0.25 about (0.5, 3.5, 0.5).
    for(int k=0;k<8;++k)pts.emplace_back(0.5+((k&1)?0.25:-0.25),3.5+((k&2)?0.25:-0.25),0.5+((k&4)?0.25:-0.25));
    apexcloud::PointCloud<double> c(pts.size());
    for(std::size_t i=0;i<pts.size();++i)c.points.col(static_cast<Eigen::Index>(i))=pts[i];
    const apexcloud::NDTVoxelMap map(c,1.0,6,0.01);
    check(map.size()==2&&map.resolution()==1.0);
    const auto& plane=map.voxels()[0];const auto& cube=map.voxels()[1];
    check(plane.points==9&&cube.points==8);
    check((plane.mean-Eigen::Vector3d(2.5,0.5,0.5)).norm()<1e-15&&(cube.mean-Eigen::Vector3d(0.5,3.5,0.5)).norm()<1e-15);
    // Plane: var x = 6 * 0.04 / 8 = 0.03, var y = 6 * 0.01 / 8 = 0.0075, z raised to 0.01 * 0.03.
    check((plane.covariance-Eigen::Vector3d(0.03,0.0075,3e-4).asDiagonal().toDenseMatrix()).norm()<1e-15);
    check((plane.covariance*plane.inverse_covariance-Eigen::Matrix3d::Identity()).norm()<1e-12);
    // Cube corners: each axis variance 8 * 0.0625 / 7.
    check((cube.covariance-Eigen::Matrix3d::Identity()*(0.5/7)).norm()<1e-15);
    check(map.find(Eigen::Vector3d(2.9,0.1,0.9))==&plane&&!map.find(Eigen::Vector3d(-0.5,-0.5,-0.5))&&!map.find(Eigen::Vector3d(0.2,0.1,0.1)));
    check(!map.find(Eigen::Vector3d(1e300,0,0)));
    // Neighbours: from (1.5,0.5,0.5) the plane is a +x face neighbour; from
    // (1.5,1.5,0.5) an edge neighbour, found only with 27.
    auto count=[&](const Eigen::Vector3d& p,int n){int k=0;map.for_each_neighbor(p,n,[&](const auto&){++k;});return k;};
    check(count({1.5,0.5,0.5},1)==0&&count({1.5,0.5,0.5},7)==1&&count({1.5,1.5,0.5},7)==0&&count({1.5,1.5,0.5},27)==1);
    check(count({1e300,0,0},27)==0);
    bad([&]{count({0,0,0},3);});
    // A ratio of 1 makes every kept distribution isotropic at its largest variance.
    const apexcloud::NDTVoxelMap round(c,1.0,6,1.0);
    check((round.voxels()[0].covariance-0.03*Eigen::Matrix3d::Identity()).norm()<1e-15);
    // min_points 5 keeps voxel (0,0,0): collinear points along x, variance 0.025.
    const apexcloud::NDTVoxelMap five(c,1.0,5,0.01);
    check(five.size()==3&&five.voxels()[1].points==5&&std::abs(five.voxels()[1].covariance(0,0)-0.025)<1e-15);
    check(std::abs(five.voxels()[1].covariance(1,1)-2.5e-4)<1e-15&&std::abs(five.voxels()[1].covariance(2,2)-2.5e-4)<1e-15);
    // Far from the origin, two passes keep the covariance accurate.
    auto shifted=c;shifted.points.colwise()+=Eigen::Vector3d(1e6,-2e6,3e6);
    const apexcloud::NDTVoxelMap far(shifted,1.0,6,0.01);
    check(far.size()==2&&(far.voxels()[0].covariance-plane.covariance).norm()<1e-9);
    bad([&]{apexcloud::NDTVoxelMap m(c,0.0);});
    bad([&]{apexcloud::NDTVoxelMap m(c,nan);});
    bad([&]{apexcloud::NDTVoxelMap m(c,1.0,2);});
    bad([&]{apexcloud::NDTVoxelMap m(c,1.0,6,0.0);});
    bad([&]{apexcloud::NDTVoxelMap m(c,1.0,6,1.5);});
    auto broken=c;broken.points(1,3)=nan;bad([&]{apexcloud::NDTVoxelMap m(broken,1.0);});
    auto huge=c;huge.points(0,0)=1e300;
    bool overflow=false;try{apexcloud::NDTVoxelMap m(huge,1e-3);}catch(const std::overflow_error&){overflow=true;}check(overflow);

    // Score: a point at a voxel mean scores -d1 from that voxel; one at
    // Mahalanobis distance 1 scores -d1 exp(-d2/2).
    apexcloud::NDTOptions o;o.neighbor_voxels=1;
    const auto fit=apexcloud::detail::ndt_gaussian_fit(o.outlier_ratio,o.resolution);
    apexcloud::PointCloud<double> probe(2);probe.points.col(0)=plane.mean;probe.points.col(1)=cube.mean+Eigen::Vector3d(0,0,std::sqrt(0.5/7));
    check(std::abs(apexcloud::ndt_score(probe,map,o)-(-fit.d1-fit.d1*std::exp(-0.5*fit.d2)))<1e-12);
    Eigen::Matrix4d lift=Eigen::Matrix4d::Identity();lift(2,3)=-std::sqrt(0.5/7);
    probe.points.col(0)=cube.mean+Eigen::Vector3d(0,0,2*std::sqrt(0.5/7));probe.points.col(1)=Eigen::Vector3d(50,50,50);
    check(std::abs(apexcloud::ndt_score(probe,map,o,lift)-(-fit.d1*std::exp(-0.5*fit.d2)))<1e-12);
    auto other=o;other.resolution=0.5;bad([&]{(void)apexcloud::ndt_score(probe,map,other);});
    Eigen::Matrix4d skewed=Eigen::Matrix4d::Identity();skewed(0,1)=0.1;bad([&]{(void)apexcloud::ndt_score(probe,map,o,skewed);});
  }

  // Registration on the walls-and-cylinder scene: a resampled source moved by a
  // known motion is recovered; the score rises; the result does not depend on
  // the thread count; the prebuilt-map overload gives the same pose.
  auto scene=[](double phase){
    std::vector<Eigen::Vector3d> pts;
    for(int a=0;a<60;++a)for(int b=0;b<60;++b){
      const double u=(a+phase)*0.1,v=(b+phase)*0.1;
      pts.emplace_back(u,v,0);pts.emplace_back(u,0,v);pts.emplace_back(0,u,v);
    }
    for(int a=0;a<120;++a)for(int b=0;b<30;++b){
      const double th=(a+phase)*2*3.14159265358979323846/120,z=(b+phase)*0.1;
      pts.emplace_back(3+0.8*std::cos(th),3+0.8*std::sin(th),z);
    }
    apexcloud::PointCloud<double> c(pts.size());
    for(std::size_t i=0;i<pts.size();++i)c.points.col(static_cast<Eigen::Index>(i))=pts[i];
    return c;
  };
  Eigen::Matrix4d truth=Eigen::Matrix4d::Identity();
  truth.topLeftCorner<3,3>()=Eigen::AngleAxisd(0.06,Eigen::Vector3d(0.2,-0.5,1).normalized()).toRotationMatrix();
  truth.topRightCorner<3,1>()=Eigen::Vector3d(0.12,-0.08,0.05);
  const Eigen::Matrix4d inverse=truth.inverse();
  auto moved=[&](apexcloud::PointCloud<double> c){c.points=(inverse.topLeftCorner<3,3>()*c.points).colwise()+inverse.topRightCorner<3,1>();return c;};
  auto errors=[&](const Eigen::Matrix4d& t){const Eigen::Matrix4d d=truth.inverse()*t;
    return std::pair<double,double>{Eigen::AngleAxisd(Eigen::Matrix3d(d.topLeftCorner<3,3>())).angle(),d.topRightCorner<3,1>().norm()};};
  // Small noise gives the planar voxels thickness, as in real scans.
  auto noisy=[](apexcloud::PointCloud<double> c,unsigned seed){
    std::mt19937 rng(seed);std::normal_distribution<double> n(0,0.005);
    for(Eigen::Index i=0;i<c.points.cols();++i)for(int d=0;d<3;++d)c.points(d,i)+=n(rng);
    return c;
  };
  const auto target=noisy(scene(0.0),1),source=noisy(moved(scene(0.5)),2);
  apexcloud::NDTOptions o;o.resolution=0.5;o.max_correspondence_distance=0.3;
  const auto r=apexcloud::ndt(source,target,o);
  std::cout<<"NDT error: "<<errors(r.transformation).first<<" rad, "<<errors(r.transformation).second<<" m, "<<r.iterations<<" iterations"<<std::endl;
  check(r.converged&&errors(r.transformation).first<3e-3&&errors(r.transformation).second<1e-2&&r.fitness>0.95&&r.rmse<0.08);
  const apexcloud::NDTVoxelMap map(target,o.resolution,o.min_points_per_voxel,o.covariance_eigenvalue_ratio);
  const double before=apexcloud::ndt_score(source,map,o),after=apexcloud::ndt_score(source,map,o,r.transformation);
  const double at_truth=apexcloud::ndt_score(source,map,o,truth);
  std::cout<<"NDT score: initial "<<before<<", result "<<after<<", truth "<<at_truth<<std::endl;
  check(after>before*1.5&&after>=at_truth*0.999);
  for(std::size_t threads:{std::size_t(3),std::size_t(0)}){auto t=o;t.threads=threads;
    const auto other=apexcloud::ndt(source,target,t);check(other.iterations==r.iterations&&other.transformation==r.transformation);}
  const auto prebuilt=apexcloud::ndt(source,map,o);
  check(prebuilt.transformation==r.transformation&&prebuilt.iterations==r.iterations&&prebuilt.fitness>0.9&&prebuilt.rmse<o.resolution);
  // max_correspondence_distance only filters the reported metrics.
  auto tight=o;tight.max_correspondence_distance=0.01;
  const auto strict=apexcloud::ndt(source,map,tight);
  check(strict.transformation==r.transformation&&strict.fitness<0.5&&strict.rmse<=0.01&&strict.correspondences<prebuilt.correspondences);
  // The single-voxel search also recovers the full motion. The 27-voxel search
  // is checked from halfway: from the full motion at this resolution it stops
  // in a local optimum 0.15 m off in z (score 7940 against 10881 at the truth),
  // where the tilted floor's thin distributions no longer reach the points.
  Eigen::Matrix4d halfway=Eigen::Matrix4d::Identity();
  halfway.topLeftCorner<3,3>()=Eigen::AngleAxisd(0.03,Eigen::Vector3d(0.2,-0.5,1).normalized()).toRotationMatrix();
  halfway.topRightCorner<3,1>()=0.5*truth.topRightCorner<3,1>();
  for(int neighbors:{1,27}){auto t=o;t.neighbor_voxels=neighbors;
    const auto other=apexcloud::ndt(source,target,t,neighbors==1?Eigen::Matrix4d::Identity():halfway);
    std::cout<<"NDT "<<neighbors<<" voxels: "<<errors(other.transformation).first<<" rad, "<<errors(other.transformation).second<<" m"<<std::endl;
    check(other.converged&&errors(other.transformation).first<3e-3&&errors(other.transformation).second<1e-2);}
  // A good initial guess stays put; one relative tolerance of 1 stops after a step.
  const auto refined=apexcloud::ndt(source,target,o,r.transformation);
  check(refined.converged&&errors(refined.transformation).second<errors(r.transformation).second+1e-4);
  auto single=o;single.relative_cost_tolerance=1;
  const auto one=apexcloud::ndt(source,target,single);check(one.converged&&one.iterations==1);
  // Far outside the map there is no scoring voxel: no step, not converged.
  auto far=source;far.points.row(0).array()+=100;
  const auto lost=apexcloud::ndt(far,target,o);check(!lost.converged&&lost.iterations==0&&lost.fitness==0);
  // Invalid options and inputs.
  auto with=[&](auto edit){auto t=o;edit(t);bad([&]{apexcloud::ndt(source,target,t);});};
  with([](auto& t){t.resolution=0;});with([](auto& t){t.resolution=inf;});
  with([](auto& t){t.min_points_per_voxel=2;});with([](auto& t){t.covariance_eigenvalue_ratio=0;});
  with([](auto& t){t.covariance_eigenvalue_ratio=nan;});with([](auto& t){t.outlier_ratio=1;});
  with([](auto& t){t.outlier_ratio=nan;});with([](auto& t){t.neighbor_voxels=9;});
  with([](auto& t){t.max_iterations=0;});with([](auto& t){t.max_correspondence_distance=0;});
  with([](auto& t){t.max_correspondence_distance=nan;});with([](auto& t){t.translation_tolerance=-1;});
  with([](auto& t){t.rotation_tolerance=nan;});with([](auto& t){t.relative_cost_tolerance=inf;});
  auto other_resolution=o;other_resolution.resolution=0.25;bad([&]{apexcloud::ndt(source,map,other_resolution);});
  Eigen::Matrix4d scaled=Eigen::Matrix4d::Identity();scaled(0,0)=2;bad([&]{apexcloud::ndt(source,target,o,scaled);});
  auto broken=source;broken.points(2,5)=nan;bad([&]{apexcloud::ndt(broken,target,o);});
  bad([&]{apexcloud::ndt(apexcloud::PointCloud<double>(0),target,o);});
  // A target whose voxels are all too sparse leaves an empty map.
  apexcloud::PointCloud<double> sparse(5);sparse.points.setRandom();
  bad([&]{apexcloud::ndt(source,sparse,o);});
  // Float clouds register too.
  apexcloud::PointCloud<float> fs(source.size()),ft(target.size());
  fs.points=source.points.cast<float>();ft.points=target.points.cast<float>();
  const auto rf=apexcloud::ndt(fs,ft,o);
  check(rf.converged&&errors(rf.transformation).first<3e-3&&errors(rf.transformation).second<1e-2);
  std::cout<<"ndt passed\n";
}
