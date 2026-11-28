#include <apexcloud/geometry/change_detection.hpp>
#include <iostream>
#include <stdexcept>
using namespace apexcloud;
static void check(bool ok){if(!ok)throw std::runtime_error("change detection check failed");}
template<typename Exception,typename F>void throws(F f){bool ok=false;try{f();}catch(const Exception&){ok=true;}check(ok);}
int main(){
 PointCloud<double> before(5);before.points<<-0.1,0.1,0.9,2.1,2.9, 0,0,0,0,0, 0,0,0,0,0;
 PointCloud<float> after(5);after.points<<-0.9,0.2,0.3,3.1,3.2, 0,0,0,0,0, 0,0,0,0,0;
 auto changes=change_detection(before,after,1);check(changes.added==std::vector<VoxelCoord>{{3,0,0}});check(changes.removed==std::vector<VoxelCoord>{{2,0,0}});
 auto same=change_detection(before,before,1);check(same.added.empty()&&same.removed.empty());
 PointCloud<double> empty;auto all_added=change_detection(empty,before,1);check(all_added.removed.empty());check(all_added.added==std::vector<VoxelCoord>({{-1,0,0},{0,0,0},{2,0,0}}));
 auto all_removed=change_detection(before,empty,1);check(all_removed.added.empty()&&all_removed.removed==all_added.added);
 check(change_detection(empty,empty,1).added.empty());
 PointCloud<double> boundary(3);boundary.points<<-1,-0.0001,0, 0,0,0, 0,0,0;auto boundary_changes=change_detection(empty,boundary,1);check(boundary_changes.added==std::vector<VoxelCoord>({{-1,0,0},{0,0,0}}));
 throws<std::invalid_argument>([&]{change_detection(before,after,0);});throws<std::invalid_argument>([&]{change_detection(before,after,NAN);});throws<std::invalid_argument>([&]{change_detection(before,after,-1);});
 PointCloud<double> bad(1);bad.points(0,0)=NAN;throws<std::invalid_argument>([&]{change_detection(bad,before,1);});throws<std::invalid_argument>([&]{change_detection(before,bad,1);});bad.points(0,0)=1e200;throws<std::overflow_error>([&]{change_detection(before,bad,1);});
 std::cout<<"change detection tests passed\n";
}
