#include <apexcloud/registration/icp.hpp>
#include <apexcloud/registration/gicp.hpp>
#include <apexcloud/registration/point_to_plane.hpp>
#include <apexcloud/registration/vgicp.hpp>
#include <apexcloud/registration/odometry.hpp>
#include <apexcloud/registration/deskew.hpp>
#include <apexcloud/registration/global.hpp>
#include <apexcloud/features/fpfh.hpp>
#include <apexcloud/features/normals.hpp>
#include <algorithm>
#include <iostream>
#include <random>
#include <stdexcept>
#include <string>
static void check(bool ok,int line=__builtin_LINE()) {if(!ok)throw std::runtime_error("registration check failed at line "+std::to_string(line));}
int main() {
  apexcloud::PointCloud<double> source(100);
  std::mt19937 random(17);std::uniform_real_distribution<double>d(-3,3);
  for(int i=0;i<100;++i)source.points.col(i)<<d(random),d(random),d(random);
  Eigen::Matrix4d truth=Eigen::Matrix4d::Identity();
  truth.topLeftCorner<3,3>()=Eigen::AngleAxisd(0.03,Eigen::Vector3d(1,2,3).normalized()).toRotationMatrix();
  truth.topRightCorner<3,1>()<<0.03,-0.05,0.02;
  const auto target=apexcloud::transform(source,truth);
  const auto fit=apexcloud::icp(source,target);
  check(fit.converged && fit.transformation.isApprox(truth,1e-8) && fit.rmse<1e-8 && fit.fitness==1);
  auto empty=apexcloud::icp(apexcloud::PointCloud<float>{},target);
  check(!empty.converged && empty.correspondences==0 && std::isinf(empty.rmse));
  apexcloud::PointCloud<double> line(10);
  for(int i=0;i<10;++i)line.points.col(i)<<i,0,0;
  auto degenerate=apexcloud::icp(line,line);
  check(!degenerate.converged);
  Eigen::Matrix4d scaled=Eigen::Matrix4d::Identity();scaled(0,0)=2;
  bool threw=false;try{apexcloud::icp(source,target,{},scaled);}catch(const std::invalid_argument&){threw=true;}
  check(threw);
  // Squared distances overflow double, but the final RMSE is representable.
  apexcloud::PointCloud<double> huge_source(1),huge_target(1);
  huge_source.points.col(0)<<1e200,0,0;huge_target.points.setZero();
  apexcloud::ICPOptions options;options.max_correspondence_distance=1.5e200;
  auto huge=apexcloud::icp(huge_source,huge_target,options);
  check(huge.correspondences==1 && std::abs(huge.rmse/1e200-1)<1e-12);
  // GICP on structured scenes: three orthogonal walls plus a cylinder, sampled
  // on independent grids so source and target points never coincide.
  {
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
    const auto target=scene(0.0);auto source=scene(0.5);
    Eigen::Matrix4d truth=Eigen::Matrix4d::Identity();
    truth.topLeftCorner<3,3>()=Eigen::AngleAxisd(0.06,Eigen::Vector3d(0.2,-0.5,1).normalized()).toRotationMatrix();
    truth.topRightCorner<3,1>()=Eigen::Vector3d(0.12,-0.08,0.05);
    // source = truth^-1 * (resampled scene), so the true source->target transform is `truth`.
    const Eigen::Matrix4d inverse=truth.inverse();
    source.points=(inverse.topLeftCorner<3,3>()*source.points).colwise()+inverse.topRightCorner<3,1>();
    apexcloud::GICPOptions options;options.max_correspondence_distance=0.5;
    const auto result=apexcloud::gicp(source,target,options);
    check(result.converged);
    const Eigen::Matrix3d dr=result.transformation.topLeftCorner<3,3>()*truth.topLeftCorner<3,3>().transpose();
    const double rot_err=Eigen::AngleAxisd(dr).angle(),trans_err=(result.transformation.topRightCorner<3,1>()-truth.topRightCorner<3,1>()).norm();
    // Resampled surfaces leave a small bias; the walls and cylinder still pin all six DOF.
    check(rot_err<2e-3&&trans_err<5e-3);
    // Grids offset by half a 0.1 cell: nearest distances are at most the half diagonal (~0.0707).
    check(result.fitness>0.95&&std::isfinite(result.rmse)&&result.rmse<0.075);
    // Identical result for any thread count (fixed chunked reduction order).
    for(std::size_t threads:{std::size_t(2),std::size_t(4),std::size_t(0)}){
      auto threaded=options;threaded.threads=threads;
      const auto other=apexcloud::gicp(source,target,threaded);
      check(other.iterations==result.iterations&&other.transformation==result.transformation);
    }
    // Starting at the true transform converges immediately to (almost) the same pose.
    const auto warm=apexcloud::gicp(source,target,options,result.transformation);
    check(warm.converged&&warm.iterations<=3&&(warm.transformation-result.transformation).norm()<1e-6);
    // Invalid options and inputs.
    auto bad=options;bad.covariance_neighbors=2;
    bool threw=false;try{apexcloud::gicp(source,target,bad);}catch(const std::invalid_argument&){threw=true;}check(threw);
    bad=options;bad.covariance_epsilon=0;threw=false;try{apexcloud::gicp(source,target,bad);}catch(const std::invalid_argument&){threw=true;}check(threw);
    bad=options;bad.max_correspondence_distance=-1;threw=false;try{apexcloud::gicp(source,target,bad);}catch(const std::invalid_argument&){threw=true;}check(threw);
    Eigen::Matrix4d skewed=Eigen::Matrix4d::Identity();skewed(0,1)=0.5;
    threw=false;try{apexcloud::gicp(source,target,options,skewed);}catch(const std::invalid_argument&){threw=true;}check(threw);
    apexcloud::PointCloud<double> tiny(5);tiny.points.setRandom();
    threw=false;try{apexcloud::gicp(tiny,target,options);}catch(const std::invalid_argument&){threw=true;}check(threw);
    auto nan_source=source;nan_source.points(0,3)=std::numeric_limits<double>::quiet_NaN();
    threw=false;try{apexcloud::gicp(nan_source,target,options);}catch(const std::invalid_argument&){threw=true;}check(threw);
    // No correspondences within range: not converged, infinite rmse, zero fitness.
    auto far_source=source;far_source.points.row(0).array()+=100;
    const auto far=apexcloud::gicp(far_source,target,options);
    check(!far.converged&&far.fitness==0&&!std::isfinite(far.rmse));
  }
  // SE(3) exp/log: round trips, small angles, composition along one twist.
  {
    std::mt19937_64 g(3);std::normal_distribution<double> n(0,1);
    for(int i=0;i<200;++i){
      apexcloud::Twist xi;for(int k=0;k<6;++k)xi[k]=n(g)*(i%4==0?1e-7:0.8);
      if(xi.head<3>().norm()>3.0)xi.head<3>()*=2.5/xi.head<3>().norm();
      const Eigen::Matrix4d t=apexcloud::se3_exp(xi);
      check((t.topLeftCorner<3,3>().transpose()*t.topLeftCorner<3,3>()).isApprox(Eigen::Matrix3d::Identity(),1e-12));
      check((apexcloud::se3_log(t)-xi).norm()<1e-9*(1+xi.norm()));
      check((apexcloud::se3_exp(0.3*xi)*apexcloud::se3_exp(0.7*xi)-t).norm()<1e-9*(1+xi.norm()));
    }
    check(apexcloud::se3_exp(apexcloud::Twist::Zero()).isIdentity());
    // Pure translation: exp is the translation itself.
    apexcloud::Twist tr=apexcloud::Twist::Zero();tr.tail<3>()<<1,2,3;
    check(apexcloud::se3_exp(tr).topRightCorner<3,1>().isApprox(Eigen::Vector3d(1,2,3)));
  }
  // Deskew: a static scene seen by a sensor under constant velocity is restored
  // exactly in the reference frame; identity motion and zero times are no-ops.
  {
    std::mt19937_64 g(9);std::uniform_real_distribution<double> u(-20,20),tt(-0.05,0.05);
    apexcloud::Twist xi;xi<<0.02,-0.05,0.4,6.0,1.5,-0.2;  // per second: rad and m
    const std::size_t count=5000;apexcloud::PointCloud<double> world(count),seen(count);Eigen::VectorXd times(count);
    seen.attributes["intensity"].resize(1,count);
    for(std::size_t i=0;i<count;++i){
      world.points.col(i)<<u(g),u(g),u(g)*0.2;times[i]=tt(g);
      const Eigen::Matrix4d pose=apexcloud::se3_exp(xi*times[i]);  // sensor at t in the reference frame
      seen.points.col(i)=pose.topLeftCorner<3,3>().transpose()*(world.points.col(i)-pose.topRightCorner<3,1>());
      seen.attributes["intensity"](0,i)=double(i);
    }
    const double duration=0.1;const Eigen::Matrix4d motion=apexcloud::se3_exp(xi*duration);
    const auto fixed=apexcloud::deskew(seen,times,motion,duration,1),fixed4=apexcloud::deskew(seen,times,motion,duration,4);
    check((fixed.points-world.points).cwiseAbs().maxCoeff()<1e-9);
    check(fixed.points==fixed4.points&&fixed.attributes.at("intensity")==seen.attributes.at("intensity"));
    check(apexcloud::deskew(seen,times,Eigen::Matrix4d::Identity(),duration).points==seen.points);
    check((apexcloud::deskew(seen,Eigen::VectorXd::Zero(count),motion,duration).points-seen.points).cwiseAbs().maxCoeff()<1e-15);
    // Wrong motion scale leaves a residual, so the test above is not vacuous.
    check((apexcloud::deskew(seen,times,motion,2*duration).points-world.points).cwiseAbs().maxCoeff()>1e-3);
    auto bad=[&](auto&& f){bool threw=false;try{f();}catch(const std::invalid_argument&){threw=true;}check(threw);};
    bad([&]{apexcloud::deskew(seen,Eigen::VectorXd(3),motion,duration);});
    bad([&]{apexcloud::deskew(seen,times,motion,0.0);});
    bad([&]{apexcloud::deskew(seen,times,Eigen::Matrix4d(2*Eigen::Matrix4d::Identity()),duration);});
    Eigen::VectorXd nan_times=times;nan_times[5]=std::numeric_limits<double>::quiet_NaN();
    bad([&]{apexcloud::deskew(seen,nan_times,motion,duration);});
  }
  // Feature-space tree: exact nearest column with ties to the lower index,
  // unusable columns skipped, against brute force (with duplicate columns).
  {
    std::mt19937_64 g(8);std::uniform_int_distribution<int> q(0,4);
    Eigen::MatrixXd pool(7,900),queries(7,300);
    for(Eigen::Index j=0;j<pool.cols();++j)for(int r=0;r<7;++r)pool(r,j)=q(g);
    for(Eigen::Index j=0;j<queries.cols();++j)for(int r=0;r<7;++r)queries(r,j)=q(g)+0.5*(j%2);
    std::vector<unsigned char> ok(900,1),qok(300,1);for(std::size_t j=0;j<900;j+=7)ok[j]=0;qok[3]=0;
    const auto got=apexcloud::detail::nearest_features(queries,pool,ok,qok,3);
    for(std::size_t i=0;i<300;++i){
      std::size_t best=std::numeric_limits<std::size_t>::max();double d=std::numeric_limits<double>::infinity();
      if(qok[i])for(std::size_t j=0;j<900;++j)if(ok[j]){const double e=(queries.col(i)-pool.col(j)).squaredNorm();if(e<d){d=e;best=j;}}
      check(got[i]==best);
    }
  }
  // Same at FPFH scale: 33 dimensions, values up to 100, duplicate columns.
  {
    std::mt19937_64 g(81);std::uniform_real_distribution<double> v(0,100);
    Eigen::MatrixXd pool(33,1500),queries(33,400);
    for(Eigen::Index j=0;j<pool.cols();++j){if(j%10==9){pool.col(j)=pool.col(j-3);continue;}for(int r=0;r<33;++r)pool(r,j)=r%3?v(g)*0.1:v(g);}
    for(Eigen::Index j=0;j<queries.cols();++j){if(j%5==0){queries.col(j)=pool.col(j*3);continue;}for(int r=0;r<33;++r)queries(r,j)=r%3?v(g)*0.1:v(g);}
    std::vector<unsigned char> ok(1500,1),qok(400,1);
    const auto got=apexcloud::detail::nearest_features(queries,pool,ok,qok,2);
    for(std::size_t i=0;i<400;++i){
      std::size_t best=0;double d=std::numeric_limits<double>::infinity();
      for(std::size_t j=0;j<1500;++j){const double e=(queries.col(i)-pool.col(j)).squaredNorm();if(e<d){d=e;best=j;}}
      check(got[i]==best);
    }
  }
  // Global registration: FPFH + RANSAC recovers a large rigid motion of an
  // asymmetric scene, identically for any thread count.
  {
    // Randomly sampled surfaces: regular grids would give many identical FPFH.
    std::vector<Eigen::Vector3d> pts;std::mt19937_64 rg(21);std::uniform_real_distribution<double> u(0,1);
    const double pi=3.14159265358979323846;
    for(int i=0;i<3000;++i)pts.emplace_back(6*u(rg),6*u(rg),0);                                   // floor
    for(int i=0;i<1200;++i)pts.emplace_back(0,6*u(rg),2.5*u(rg));                                 // wall
    for(int i=0;i<600;++i){const double a=u(rg),b=u(rg);const int f=i%3;
      if(f==0)pts.emplace_back(2+1.2*a,3+0.8*b,1.0);else if(f==1)pts.emplace_back(2+1.2*a,3,1.0*b);else pts.emplace_back(3.2,3+0.8*a,1.0*b);}  // box
    for(int i=0;i<1200;++i){const double th=2*pi*u(rg),z=2*u(rg)-1,r=std::sqrt(1-z*z);pts.emplace_back(4.5+0.7*r*std::cos(th),1.2+0.7*r*std::sin(th),0.7+0.7*z);}  // sphere
    for(int i=0;i<800;++i){const double th=2*pi*u(rg);pts.emplace_back(1.2+0.4*std::cos(th),4.6+0.4*std::sin(th),2*u(rg));}  // cylinder
    for(int i=0;i<600;++i){const double th=pi*u(rg),z=1.5*u(rg);pts.emplace_back(5.2+0.5*std::cos(th),4.5+0.9*std::sin(th),z);}  // half cylinder
    apexcloud::PointCloud<double> target(pts.size());for(std::size_t i=0;i<pts.size();++i)target.points.col(i)=pts[i];
    Eigen::Matrix4d truth=Eigen::Matrix4d::Identity();
    truth.topLeftCorner<3,3>()=(Eigen::AngleAxisd(2.1,Eigen::Vector3d::UnitZ())*Eigen::AngleAxisd(0.4,Eigen::Vector3d::UnitX())).toRotationMatrix();
    truth.topRightCorner<3,1>()<<10,-5,3;
    // Source: the same points moved by truth^-1 and shuffled.
    std::vector<std::size_t> perm(pts.size());for(std::size_t i=0;i<perm.size();++i)perm[i]=i;
    std::mt19937_64 sh(4);std::shuffle(perm.begin(),perm.end(),sh);
    const Eigen::Matrix4d inv=truth.inverse();apexcloud::PointCloud<double> source(pts.size());
    for(std::size_t i=0;i<perm.size();++i)source.points.col(i)=inv.topLeftCorner<3,3>()*pts[perm[i]]+inv.topRightCorner<3,1>();
    const auto tn=apexcloud::estimate_normals(target,15),sn=apexcloud::estimate_normals(source,15);
    const auto tf=apexcloud::compute_fpfh(target,tn.normals,0.5,2),sf=apexcloud::compute_fpfh(source,sn.normals,0.5,2);
    apexcloud::FeatureRANSACOptions o;o.max_correspondence_distance=0.15;o.seed=7;o.threads=1;
    const auto r1=apexcloud::feature_ransac(source,sf.histograms,target,tf.histograms,o);
    o.threads=4;const auto r4=apexcloud::feature_ransac(source,sf.histograms,target,tf.histograms,o);
    check(r1.converged&&r1.transformation==r4.transformation&&r1.iterations==r4.iterations&&r1.correspondences==r4.correspondences);
    // RANSAC alone lands in the right basin; its accuracy is of the inlier
    // threshold's scale (near-threshold wrong matches can join the best
    // consensus set, and floating-point contraction changes which), so the
    // precise check follows a local refinement.
    auto coarse_ok=[&](const Eigen::Matrix4d& t){const Eigen::Matrix4d d=truth.inverse()*t;
      return Eigen::AngleAxisd(Eigen::Matrix3d(d.topLeftCorner<3,3>())).angle()<0.09&&d.topRightCorner<3,1>().norm()<0.5;};
    auto refined_ok=[&](const Eigen::Matrix4d& t){apexcloud::GICPOptions refine;refine.max_correspondence_distance=0.5;
      const Eigen::Matrix4d d=truth.inverse()*apexcloud::gicp(source,target,refine,t).transformation;
      return Eigen::AngleAxisd(Eigen::Matrix3d(d.topLeftCorner<3,3>())).angle()<1e-3&&d.topRightCorner<3,1>().norm()<1e-2;};
    check(coarse_ok(r1.transformation)&&refined_ok(r1.transformation));
    check(r1.correspondences>=10&&r1.fitness>0&&r1.fitness<=1&&r1.rmse<=o.max_correspondence_distance);
    // A different seed still recovers the motion (not a lucky draw).
    o.seed=12345;const auto r2=apexcloud::feature_ransac(source,sf.histograms,target,tf.histograms,o);
    check(r2.converged&&coarse_ok(r2.transformation)&&refined_ok(r2.transformation));
    // Too few matches: not converged, identity transform. Invalid inputs throw.
    apexcloud::PointCloud<double> two(2);two.points<<0,1,0,0,0,0;Eigen::MatrixXd f2=Eigen::MatrixXd::Ones(33,2);
    const auto none=apexcloud::feature_ransac(two,f2,two,f2);check(!none.converged&&none.transformation.isIdentity());
    auto bad=[&](auto&& f){bool threw=false;try{f();}catch(const std::invalid_argument&){threw=true;}check(threw);};
    bad([&]{apexcloud::feature_ransac(source,sf.histograms.leftCols(5),target,tf.histograms);});
    apexcloud::FeatureRANSACOptions wrong;wrong.confidence=1.0;bad([&]{apexcloud::feature_ransac(source,sf.histograms,target,tf.histograms,wrong);});
    wrong=apexcloud::FeatureRANSACOptions{};wrong.max_correspondence_distance=0;bad([&]{apexcloud::feature_ransac(source,sf.histograms,target,tf.histograms,wrong);});
  }
  // Point-to-plane ICP, robust kernels and VGICP on the walls-and-cylinder scene.
  {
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
    auto bad=[&](auto&& f){bool threw=false;try{f();}catch(const std::invalid_argument&){threw=true;}check(threw);};
    const auto target=scene(0.0),same=moved(scene(0.0)),resampled=moved(scene(0.5));
    // Kernel weights (analytical values).
    using K=apexcloud::RobustKernel;
    check(apexcloud::detail::robust_weight(K::huber,0.1,0.05)==1&&apexcloud::detail::robust_weight(K::huber,0.1,0.1)==1&&
          std::abs(apexcloud::detail::robust_weight(K::huber,0.1,0.4)-0.25)<1e-15&&
          std::abs(apexcloud::detail::robust_weight(K::cauchy,0.1,0.1)-0.5)<1e-15&&apexcloud::detail::robust_weight(K::none,0.1,9)==1);
    // Point-to-plane, exact correspondences: the true pose is a zero-residual
    // minimum, reached to rounding; a Huber kernel changes nothing there.
    apexcloud::PointToPlaneOptions po;po.max_correspondence_distance=0.5;
    const auto exact=apexcloud::point_to_plane_icp(same,target,po);
    check(exact.converged&&errors(exact.transformation).first<1e-9&&errors(exact.transformation).second<1e-9&&exact.rmse<1e-8);
    auto huber=po;huber.robust_kernel=K::huber;huber.robust_scale=0.05;
    const auto exact_huber=apexcloud::point_to_plane_icp(same,target,huber);
    check(exact_huber.converged&&errors(exact_huber.transformation).second<1e-9);
    // Resampled surfaces: the same accuracy bound as GICP; thread-count equality;
    // precomputed normals give the identical result.
    const auto p2l=apexcloud::point_to_plane_icp(resampled,target,po);
    check(p2l.converged&&errors(p2l.transformation).first<2e-3&&errors(p2l.transformation).second<5e-3&&p2l.fitness>0.95);
    const auto normals=apexcloud::estimate_normals(target,20).normals;
    check(apexcloud::point_to_plane_icp(resampled,target,normals,po).transformation==p2l.transformation);
    for(std::size_t threads:{std::size_t(3),std::size_t(0)}){auto t=po;t.threads=threads;
      const auto other=apexcloud::point_to_plane_icp(resampled,target,t);check(other.iterations==p2l.iterations&&other.transformation==p2l.transformation);}
    // Zero tolerances run exactly max_iterations.
    auto fixed=po;fixed.translation_tolerance=fixed.rotation_tolerance=fixed.relative_cost_tolerance=0;fixed.max_iterations=7;
    check(apexcloud::point_to_plane_icp(resampled,target,fixed).iterations==7);
    // One plane constrains only z, roll and pitch: rank-deficient, so no step.
    apexcloud::PointCloud<double> plane(400);
    for(int i=0;i<400;++i)plane.points.col(i)<<(i%20)*0.1,(i/20)*0.1,0;
    const auto flat=apexcloud::point_to_plane_icp(plane,plane,po);
    check(!flat.converged&&flat.iterations==0&&flat.transformation.isIdentity());
    // NaN normals give no correspondences.
    Eigen::Matrix<double,3,Eigen::Dynamic> nan_normals=Eigen::Matrix<double,3,Eigen::Dynamic>::Constant(3,target.points.cols(),std::numeric_limits<double>::quiet_NaN());
    const auto none=apexcloud::point_to_plane_icp(resampled,target,nan_normals,po);
    check(!none.converged&&none.iterations==0);
    bad([&]{apexcloud::point_to_plane_icp(resampled,target,normals.leftCols(10),po);});
    auto scaled=normals;scaled.col(0)*=2;bad([&]{apexcloud::point_to_plane_icp(resampled,target,scaled,po);});
    auto partial=normals;partial(1,0)=std::numeric_limits<double>::quiet_NaN();bad([&]{apexcloud::point_to_plane_icp(resampled,target,partial,po);});
    auto zero_scale=huber;zero_scale.robust_scale=0;bad([&]{apexcloud::point_to_plane_icp(resampled,target,zero_scale);});
    auto bad_kernel=po;bad_kernel.robust_kernel=static_cast<K>(7);bad([&]{apexcloud::point_to_plane_icp(resampled,target,bad_kernel);});
    // Outliers: 30% of the floor points lifted 0.25 m (all within the
    // correspondence distance). Least squares is pulled towards them; the
    // Huber and Cauchy kernels down-weight them and stay close to the truth.
    auto lifted=scene(0.5);
    for(Eigen::Index i=0;i<lifted.points.cols();i+=3)if(i%10<3)lifted.points(2,i)+=0.25;
    lifted=moved(lifted);
    const double plain_error=errors(apexcloud::point_to_plane_icp(lifted,target,po).transformation).second;
    const double huber_error=errors(apexcloud::point_to_plane_icp(lifted,target,huber).transformation).second;
    auto cauchy=po;cauchy.robust_kernel=K::cauchy;cauchy.robust_scale=0.05;
    const double cauchy_error=errors(apexcloud::point_to_plane_icp(lifted,target,cauchy).transformation).second;
    std::cout<<"outlier translation error: plain "<<plain_error<<" huber "<<huber_error<<" cauchy "<<cauchy_error<<'\n';
    check(plain_error>0.02&&huber_error<plain_error/2&&cauchy_error<plain_error/4);
    apexcloud::GICPOptions go;go.max_correspondence_distance=0.5;
    const double gicp_plain=errors(apexcloud::gicp(lifted,target,go).transformation).second;
    auto gicp_huber=go;gicp_huber.robust_kernel=K::huber;gicp_huber.robust_scale=1.0;
    const double gicp_robust=errors(apexcloud::gicp(lifted,target,gicp_huber).transformation).second;
    std::cout<<"GICP outlier translation error: plain "<<gicp_plain<<" huber "<<gicp_robust<<'\n';
    check(gicp_robust<gicp_plain/2);
    auto gicp_bad=gicp_huber;gicp_bad.robust_scale=std::numeric_limits<double>::infinity();bad([&]{apexcloud::gicp(lifted,target,gicp_bad);});

    // Gaussian voxel map: per-voxel means and mean covariances, negative
    // coordinates, first-appearance order, out-of-range lookups.
    {
      apexcloud::PointCloud<double> c(4);c.points<<0.2,0.6,-0.1,1e300, 0.2,0.4,-0.1,0, 0.1,0.3,-0.9,0;
      std::vector<Eigen::Matrix3d> cov{Eigen::Matrix3d::Identity(),3*Eigen::Matrix3d::Identity(),Eigen::Matrix3d::Zero(),Eigen::Matrix3d::Zero()};
      bool overflow=false;try{apexcloud::GaussianVoxelMap m(c,cov,1.0);}catch(const std::overflow_error&){overflow=true;}check(overflow);
      c.points.col(3)<<-0.5,-0.3,-0.1;  // same voxel (-1,-1,-1) as point 2
      const apexcloud::GaussianVoxelMap map(c,cov,1.0);
      check(map.size()==2);
      const auto* v0=map.find(Eigen::Vector3d(0.9,0.9,0.9));const auto* v1=map.find(Eigen::Vector3d(-0.01,-1e-9,-0.5));
      check(v0==&map.voxels()[0]&&v1==&map.voxels()[1]&&v0->points==2&&v1->points==2);
      check((v0->mean-Eigen::Vector3d(0.4,0.3,0.2)).norm()<1e-15&&(v0->covariance-2*Eigen::Matrix3d::Identity()).norm()==0);
      check((v1->mean-Eigen::Vector3d(-0.3,-0.2,-0.5)).norm()<1e-15&&v1->covariance.isZero());
      check(!map.find(Eigen::Vector3d(1.5,0,0))&&!map.find(Eigen::Vector3d(1e300,0,0))&&!map.find(Eigen::Vector3d(-1e300,0,0)));
      // Neighbour search: (1.5,0,0) has voxel 0 as -x face neighbour; voxel
      // (-1,-1,-1) is a corner neighbour of (0,0,0), found only with 27.
      check(map.nearest(Eigen::Vector3d(1.5,0,0),1)==nullptr&&map.nearest(Eigen::Vector3d(1.5,0,0),7)==v0);
      check(map.nearest(Eigen::Vector3d(0.9,0.9,0.9),1)==v0&&map.nearest(Eigen::Vector3d(0.01,0.01,0.01),7)==v0);
      check(map.nearest(Eigen::Vector3d(-1.5,0.5,0.5),7)==nullptr&&map.nearest(Eigen::Vector3d(-1.5,0.5,0.5),27)==v1);
      // In empty voxel (0,-1,-1): voxel 1 is its -x face neighbour, voxel 0 an
      // edge neighbour whose mean is closer (squared 0.3075 against 0.3475).
      check(map.nearest(Eigen::Vector3d(0.05,-0.05,-0.05),7)==v1&&map.nearest(Eigen::Vector3d(0.05,-0.05,-0.05),27)==v0);
      check(!map.nearest(Eigen::Vector3d(1e300,0,0),27));
      bad([&]{(void)map.nearest(Eigen::Vector3d::Zero(),3);});
      bad([&]{apexcloud::GaussianVoxelMap m(c,{cov[0]},1.0);});
      bad([&]{apexcloud::GaussianVoxelMap m(c,cov,0.0);});
    }
    // VGICP: recovers the motion of the resampled scene; thread-count equality;
    // the prebuilt-map overload gives the same pose. The walls lie on voxel
    // faces here, which the default 7-voxel search handles.
    apexcloud::VGICPOptions vo;vo.voxel_size=0.5;vo.max_correspondence_distance=1.0;
    const auto vg=apexcloud::vgicp(resampled,target,vo);
    std::cout<<"VGICP error: "<<errors(vg.transformation).first<<" rad, "<<errors(vg.transformation).second<<" m, "<<vg.iterations<<" iterations\n";
    check(vg.converged&&errors(vg.transformation).first<2e-3&&errors(vg.transformation).second<5e-3&&vg.fitness>0.95);
    for(std::size_t threads:{std::size_t(2),std::size_t(0)}){auto t=vo;t.threads=threads;
      const auto other=apexcloud::vgicp(resampled,target,t);check(other.iterations==vg.iterations&&other.transformation==vg.transformation);}
    for(int neighbors:{1,27}){
      // Off the voxel faces, the single-voxel and 27-voxel searches agree with the truth too.
      const Eigen::Vector3d shift(0.13,0.21,0.17);
      auto shifted_target=target;shifted_target.points.colwise()+=shift;
      auto shifted_source=resampled;shifted_source.points.colwise()+=truth.topLeftCorner<3,3>().transpose()*shift;
      auto o=vo;o.neighbor_voxels=neighbors;
      const auto r=apexcloud::vgicp(shifted_source,shifted_target,o);
      check(r.converged&&errors(r.transformation).first<2e-3&&errors(r.transformation).second<5e-3);
    }
    {
      const apexcloud::KDTree<double> tree(target);
      const apexcloud::GaussianVoxelMap map(target,apexcloud::detail::gicp_covariances(target,tree,20,1e-3,1),0.5);
      const auto prebuilt=apexcloud::vgicp(resampled,map,vo);
      check(prebuilt.transformation==vg.transformation&&prebuilt.iterations==vg.iterations&&prebuilt.correspondences>0&&prebuilt.rmse<0.5);
      auto other_size=vo;other_size.voxel_size=0.25;bad([&]{apexcloud::vgicp(resampled,map,other_size);});
    }
    // Local-map odometry: a sensor moving 0.3 m and 0.02 rad per 0.1 s frame
    // through the static scene (alternate frames resampled) is tracked to a
    // small fraction of the 2.7 m path; keyframes follow the thresholds and the
    // map keeps at most `keyframes` of them.
    {
      apexcloud::LocalMapOdometryOptions oo;oo.scan_voxel=0.1;oo.keyframes=3;oo.keyframe_translation=0.5;
      oo.registration.voxel_size=0.5;oo.registration.max_correspondence_distance=1.0;
      Eigen::Matrix4d step=Eigen::Matrix4d::Identity();
      step.topLeftCorner<3,3>()=Eigen::AngleAxisd(0.02,Eigen::Vector3d::UnitZ()).toRotationMatrix();step.topRightCorner<3,1>()<<0.3,0.05,0;
      auto frame=[&](int i,const Eigen::Matrix4d& pose){auto c=scene(i%2?0.5:0.0);const Eigen::Matrix4d inv=pose.inverse();
        c.points=(inv.topLeftCorner<3,3>()*c.points).colwise()+inv.topRightCorner<3,1>();return c;};
      apexcloud::LocalMapOdometry odometry(oo),zero_times(oo);
      Eigen::Matrix4d pose=Eigen::Matrix4d::Identity();std::size_t keyframes=0;
      for(int i=0;i<10;++i){
        if(i)pose=pose*step;
        const auto scan=frame(i,pose);
        const auto out=odometry.add(scan,0.1*i);
        const auto same=zero_times.add(scan,0.1*i,Eigen::VectorXd::Zero(static_cast<Eigen::Index>(scan.size())));
        check(same.pose==out.pose);  // zero point times: deskewing is the identity
        check(i==0?out.keyframe&&out.pose.isIdentity():out.registration.converged&&(pose.inverse()*out.pose).topRightCorner<3,1>().norm()<2e-3);
        keyframes+=out.keyframe;
      }
      const Eigen::Matrix4d d=pose.inverse()*odometry.pose();
      const double rot=Eigen::AngleAxisd(Eigen::Matrix3d(d.topLeftCorner<3,3>())).angle(),off=d.topRightCorner<3,1>().norm();
      std::cout<<"odometry final error: "<<rot<<" rad, "<<off<<" m, keyframes "<<keyframes<<'\n';
      check(rot<2e-3&&off<1e-2);
      check(keyframes>=5&&keyframes<=6&&odometry.keyframes()==3);  // a keyframe every second frame (0.6 m >= 0.5 m)
      bad([&]{odometry.add(frame(0,pose),0.5);});  // stamp not increasing
      bad([&]{odometry.add(frame(0,pose),2.0,Eigen::VectorXd::Zero(3));});
      auto wrong=oo;wrong.keyframes=0;bad([&]{apexcloud::LocalMapOdometry o(wrong);});
      wrong=oo;wrong.registration.voxel_size=-1;bad([&]{apexcloud::LocalMapOdometry o(wrong);});
      wrong=oo;wrong.map_type=static_cast<apexcloud::LocalMapType>(5);bad([&]{apexcloud::LocalMapOdometry o(wrong);});
      bool logic=false;try{(void)odometry.map_points();}catch(const std::logic_error&){logic=true;}check(logic);

      // The same trajectory with the point map (GICP on a kd-tree of the
      // thinned keyframe points): same accuracy bounds; thread-count equality;
      // the map keeps one point per scan_voxel cell.
      auto po2=oo;po2.map_type=apexcloud::LocalMapType::points;
      apexcloud::LocalMapOdometry points(po2);auto threaded_options=po2;threaded_options.registration.threads=3;
      apexcloud::LocalMapOdometry points_threaded(threaded_options);
      pose.setIdentity();
      for(int i=0;i<10;++i){
        if(i)pose=pose*step;
        const auto scan=frame(i,pose);
        const auto out=points.add(scan,0.1*i);
        check(points_threaded.add(scan,0.1*i).pose==out.pose);
        check(i==0?out.keyframe&&out.pose.isIdentity():out.registration.converged&&(pose.inverse()*out.pose).topRightCorner<3,1>().norm()<2e-3);
      }
      const Eigen::Matrix4d pd=pose.inverse()*points.pose();
      const double prot=Eigen::AngleAxisd(Eigen::Matrix3d(pd.topLeftCorner<3,3>())).angle(),poff=pd.topRightCorner<3,1>().norm();
      std::cout<<"point-map odometry final error: "<<prot<<" rad, "<<poff<<" m, map points "<<points.map_points().size()<<'\n';
      check(prot<2e-3&&poff<1e-2&&points.keyframes()==3);
      check(apexcloud::voxel_downsample(points.map_points(),po2.scan_voxel).size()==points.map_points().size());
      logic=false;try{(void)points.map();}catch(const std::logic_error&){logic=true;}check(logic);
    }
    // GICP against a prepared target equals the plain call bit for bit;
    // mismatched or invalid target data are rejected.
    {
      apexcloud::GICPOptions o;o.max_correspondence_distance=0.5;
      const apexcloud::KDTree<double> tree(target);
      auto cov=apexcloud::detail::gicp_covariances(target,tree,o.covariance_neighbors,o.covariance_epsilon,1);
      const auto plain=apexcloud::gicp(resampled,target,o);
      const auto prepared=apexcloud::gicp(resampled,target,tree,cov,o);
      check(prepared.transformation==plain.transformation&&prepared.iterations==plain.iterations&&prepared.rmse==plain.rmse);
      auto shorter=cov;shorter.pop_back();bad([&]{apexcloud::gicp(resampled,target,tree,shorter,o);});
      auto skew=cov;skew[3](0,1)+=1;bad([&]{apexcloud::gicp(resampled,target,tree,skew,o);});
      auto nan=cov;nan[2](1,1)=std::numeric_limits<double>::quiet_NaN();bad([&]{apexcloud::gicp(resampled,target,tree,nan,o);});
      apexcloud::PointCloud<double> few(30);few.points=target.points.leftCols(30);
      const apexcloud::KDTree<double> other(few);bad([&]{apexcloud::gicp(resampled,target,other,cov,o);});
    }
    auto far_source=resampled;far_source.points.row(0).array()+=100;
    const auto far=apexcloud::vgicp(far_source,target,vo);check(!far.converged&&far.iterations==0&&far.fitness==0);
    auto vbad=vo;vbad.voxel_size=0;bad([&]{apexcloud::vgicp(resampled,target,vbad);});
    vbad=vo;vbad.covariance_neighbors=2;bad([&]{apexcloud::vgicp(resampled,target,vbad);});
    vbad=vo;vbad.robust_kernel=K::cauchy;vbad.robust_scale=-1;bad([&]{apexcloud::vgicp(resampled,target,vbad);});
    vbad=vo;vbad.neighbor_voxels=9;bad([&]{apexcloud::vgicp(resampled,target,vbad);});

    // Cost-decrease convergence. The Gauss-Newton model cost is a sum of
    // squares, so the decrease it predicts, b^T H^-1 b, never exceeds the
    // current cost: a relative tolerance of 1 stops after the first step.
    // The default (1e-6) stops no later than the step test alone and lands
    // within a small distance of its pose; exact data still reach rounding
    // (checked above with the defaults).
    {
      auto expect=[&](const apexcloud::RegistrationResult& strict,const apexcloud::RegistrationResult& relaxed,
                      const apexcloud::RegistrationResult& single){
        const Eigen::Matrix4d d=strict.transformation.inverse()*relaxed.transformation;
        const double rot=Eigen::AngleAxisd(Eigen::Matrix3d(d.topLeftCorner<3,3>())).angle(),off=d.topRightCorner<3,1>().norm();
        check(strict.converged&&relaxed.converged&&relaxed.iterations<=strict.iterations&&rot<1e-4&&off<1e-4);
        check(single.converged&&single.iterations==1);
      };
      auto p_strict=po;p_strict.relative_cost_tolerance=0;auto p_one=po;p_one.relative_cost_tolerance=1;
      expect(apexcloud::point_to_plane_icp(resampled,target,p_strict),p2l,apexcloud::point_to_plane_icp(resampled,target,p_one));
      auto g_strict=go;g_strict.relative_cost_tolerance=0;auto g_one=go;g_one.relative_cost_tolerance=1;
      expect(apexcloud::gicp(resampled,target,g_strict),apexcloud::gicp(resampled,target,go),apexcloud::gicp(resampled,target,g_one));
      auto v_strict=vo;v_strict.relative_cost_tolerance=0;auto v_one=vo;v_one.relative_cost_tolerance=1;
      expect(apexcloud::vgicp(resampled,target,v_strict),vg,apexcloud::vgicp(resampled,target,v_one));
      for(double value:{-1e-6,std::numeric_limits<double>::quiet_NaN(),std::numeric_limits<double>::infinity()}){
        auto p=po;p.relative_cost_tolerance=value;bad([&]{apexcloud::point_to_plane_icp(resampled,target,p);});
        auto g=go;g.relative_cost_tolerance=value;bad([&]{apexcloud::gicp(resampled,target,g);});
        auto v=vo;v.relative_cost_tolerance=value;bad([&]{apexcloud::vgicp(resampled,target,v);});
      }
    }
  }
  // Correspondence 2-cycle in the Gauss-Newton loop: the "correspondence" is
  // (1,0,0) left of x = 0.5 and the origin right of it, and each exact step
  // jumps onto it, so poses alternate 0, 1, 0, ... The loop stops when a step
  // returns to the pose of two iterations earlier, at the lower-cost pose
  // (cost weighted 2 left of 0.5, so x = 1). All-zero tolerances still run every
  // iteration.
  {
    auto cycle=[](double rot_tol,double trans_tol,double rel_tol){
      apexcloud::RegistrationResult r;
      apexcloud::detail::gauss_newton(6,10,rot_tol,trans_tol,rel_tol,1,r,
        [](std::size_t,const Eigen::Matrix3d&,const Eigen::Vector3d& t,apexcloud::detail::LinearSystem& p){
          const Eigen::Vector3d target=t.x()<0.5?Eigen::Vector3d(1,0,0):Eigen::Vector3d::Zero();
          p.h+=Eigen::Matrix<double,6,6>::Identity()/6;p.b.tail<3>()+=(t-target)/6;
          p.cost+=(t.x()<0.5?2.0:1.0)*(t-target).squaredNorm()/6;return true;
        });
      return r;
    };
    const auto stopped=cycle(1e-7,1e-7,1e-6);
    check(stopped.converged&&stopped.iterations==2&&stopped.transformation.topRightCorner<3,1>().isApprox(Eigen::Vector3d(1,0,0))&&
          stopped.transformation.topLeftCorner<3,3>().isIdentity());
    const auto fixed=cycle(0,0,0);
    check(!fixed.converged&&fixed.iterations==10);
  }
  std::cout<<"registration passed\n";
}
