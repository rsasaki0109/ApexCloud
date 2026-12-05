#include <apexcloud/registration/icp.hpp>
#include <apexcloud/registration/gicp.hpp>
#include <apexcloud/registration/deskew.hpp>
#include <apexcloud/registration/global.hpp>
#include <apexcloud/features/fpfh.hpp>
#include <apexcloud/features/normals.hpp>
#include <algorithm>
#include <iostream>
#include <random>
#include <stdexcept>
static void check(bool ok) {if(!ok)throw std::runtime_error("registration check failed");}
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
  std::cout<<"registration passed\n";
}
