// SPDX-License-Identifier: MIT
#pragma once

#include <apexcloud/core/cloud.hpp>
#include <apexcloud/parallel/parallel.hpp>
#include <algorithm>
#include <array>
#include <cstdint>
#include <cmath>
#include <limits>
#include <memory>
#include <numeric>
#include <optional>
#include <thread>
#include <exception>
#include <stdexcept>
#include <utility>
#include <vector>

namespace apexcloud {
struct Neighbor {
  std::size_t index;
  // May be infinity if the exact square exceeds double range. Internal search
  // comparisons use binary scaling to preserve ordering and radius membership.
  double squared_distance;
};
namespace detail {
// Common distances use an ordinary double. Only overflow/underflow cases use
// a binary scale, so correctness does not depend on a wider long double type.
struct ScaledSquaredDistance {
  double value=0;
  int exponent=0;
  explicit operator double() const { return exponent==0?value:std::ldexp(value,exponent); }
  friend bool operator<(const ScaledSquaredDistance&a,const ScaledSquaredDistance&b) {
    if(a.exponent==b.exponent)return a.value<b.value;
    if(a.value==0||b.value==0)return a.value<b.value;
    int ae=0,be=0;
    const double am=std::frexp(a.value,&ae),bm=std::frexp(b.value,&be);
    ae+=a.exponent;be+=b.exponent;
    return ae<be||(ae==be&&am<bm);
  }
  friend bool operator==(const ScaledSquaredDistance&a,const ScaledSquaredDistance&b) {
    return !(a<b)&&!(b<a);
  }
  friend bool operator<=(const ScaledSquaredDistance&a,const ScaledSquaredDistance&b) {return !(b<a);}
};
template <class A, class B> inline bool neighbor_less(const A& a, const B& b) {
  return a.squared_distance < b.squared_distance ||
         (a.squared_distance == b.squared_distance && a.index < b.index);
}
// Same ordering as neighbor_less for scaled candidates. Equal exponents (the
// ordinary case) compare values directly; scaled operator< handles the rest.
template <class A, class B> inline bool scaled_neighbor_less(const A& a, const B& b) {
  const auto& x=a.squared_distance;const auto& y=b.squared_distance;
  if(x.exponent==y.exponent)return x.value<y.value||(x.value==y.value&&a.index<b.index);
  return neighbor_less(a,b);
}
// Squared distances are defined as sum=0; sum+=dx*dx; sum+=dy*dy; sum+=dz*dz,
// evaluated as if the double exponent range were unbounded. When every nonzero
// delta has magnitude at least 2^-511 (so every square is normal) and the sum
// is finite, ordinary arithmetic is exactly that evaluation. Otherwise deltas
// are scaled by an exact power of two, so equal and mirrored distances remain
// bit-identical at any coordinate scale and the result is monotone in each
// |delta|. Identical coordinates give an ordinary zero.
inline constexpr double kMinOrdinaryDelta=0x1p-511;
// The single ordinary-arithmetic expression for a squared distance. Every
// distance in the library goes through it, so floating-point contraction
// settings affect all code paths identically.
inline double plain_square_sum(double dx,double dy,double dz) {
  double sum=0;sum+=dx*dx;sum+=dy*dy;sum+=dz*dz;return sum;
}
inline bool ordinary_delta(double delta) {return delta==0||std::abs(delta)>=kMinOrdinaryDelta;}
// a-b as value*2^exponent, correctly rounded as with an unbounded exponent.
struct ScaledDelta { double value=0; int exponent=0; };
inline ScaledDelta scaled_delta(double a,double b) {
  const double delta=a-b;
  if(std::isfinite(delta))return {delta,0};
  // Halving finite values beyond DBL_MAX/2 is exact; a subnormal partner loses
  // at most bits far below the rounding of the huge difference.
  return {a*0.5-b*0.5,1};
}
inline ScaledSquaredDistance emulated_square_sum(const ScaledDelta* deltas,int count) {
  int top=std::numeric_limits<int>::min();
  for(int d=0;d<count;++d)if(deltas[d].value!=0){
    int e=0;std::frexp(deltas[d].value,&e);top=std::max(top,e+deltas[d].exponent);
  }
  if(top==std::numeric_limits<int>::min())return {0,0};
  // The largest scaled delta lies in [0.5,1). Smaller terms that become
  // subnormal are below half an ulp of the sum and cannot change its rounding.
  double sum=0;
  for(int d=0;d<count;++d){const double v=std::ldexp(deltas[d].value,deltas[d].exponent-top);sum+=v*v;}
  return {sum,2*top};
}
inline ScaledSquaredDistance scaled_square(double value) {
  const double square=value*value;
  if(square<=std::numeric_limits<double>::max()&&ordinary_delta(value))return {square,0};
  const ScaledDelta delta{value,0};return emulated_square_sum(&delta,1);
}
inline ScaledSquaredDistance scaled_difference_square(double a,double b) {
  const double delta=a-b,square=delta*delta;
  if(square<=std::numeric_limits<double>::max()&&ordinary_delta(delta))return {square,0};
  const auto scaled=scaled_delta(a,b);return emulated_square_sum(&scaled,1);
}
template <class A, class B>
ScaledSquaredDistance wide_squared_distance(const Eigen::MatrixBase<A>& a, const Eigen::MatrixBase<B>& b) {
  // Most queries need only an ordinary squared norm; scaling is evaluated only
  // outside the range where ordinary arithmetic is exact-exponent arithmetic.
  double delta[3];bool ordinary=true;
  for(int d=0;d<3;++d){delta[d]=double(a.derived().coeff(d))-double(b.derived().coeff(d));ordinary=ordinary&&ordinary_delta(delta[d]);}
  const double sum=plain_square_sum(delta[0],delta[1],delta[2]);
  if(ordinary&&sum<=std::numeric_limits<double>::max())return {sum,0};
  ScaledDelta deltas[3];
  for(int d=0;d<3;++d)deltas[d]=scaled_delta(a.derived().coeff(d),b.derived().coeff(d));
  return emulated_square_sum(deltas,3);
}
}

// Median (default) balances point counts per split. Sliding midpoint halves the
// occupied span instead; it builds faster and measured faster queries on
// heavily quantized or far-return scans, but slower ones on dense Velodyne
// scans. Query results are identical for either rule.
enum class KDTreeSplitRule { median, midpoint };
// Owns its coordinates: subsequent source mutation and destruction are safe.
// Exact Euclidean queries; ties are ordered by original point index.
template <typename Scalar = float> class KDTree {
  // Internal nodes split two ranges; leaves scan contiguous reordered coordinates.
  // Left children immediately follow their parent in preorder.
  // `box` (in the padding after `axis`) is the node's slot in boxes_, assigned
  // only to nodes that carry a box.
  struct Node { std::size_t first=0,last=0; std::ptrdiff_t right=-1; double split=0; int axis=-1; std::uint32_t box=0; };
  // Leaves have a negative axis; coincident leaves hold more than leaf_size_
  // points with identical coordinates, sorted by original index.
  static constexpr int kCoincidentLeaf=-2;
  Eigen::Matrix<double, 3, Eigen::Dynamic> points_;
  std::vector<std::size_t> order_;
  std::vector<Node> nodes_;
  std::ptrdiff_t root_=-1;
  std::size_t leaf_size_;
  KDTreeSplitRule split_rule_=KDTreeSplitRule::median;
  // Bounding box of all points. Initial per-axis offsets from the query to it
  // bound every point's delta, so cells inherit them until a split replaces
  // that axis (a split inside the box is never closer to q than the box).
  Eigen::Vector3d lower_=Eigen::Vector3d::Zero(),upper_=Eigen::Vector3d::Zero();
  // Tight point bounding boxes {lower[3], upper[3]} of large nodes and their
  // children, stored compactly in preorder (Node::box is the slot): the boxes
  // a descent reads then share cache lines instead of being spread over an
  // array as long as nodes_, which kept near queries a few percent slower. At a node with at least kBoxNodeMin points
  // whose box does not contain the query, the search orders and prunes the two
  // children by the distance to their boxes instead of the split plane: around
  // thin surfaces a split cell is much larger than its points, and a query far
  // off the surface could not discard it.
  static constexpr std::size_t kBoxNodeMin=512,kBoxFillMin=256;
  std::vector<std::array<double,6>> boxes_;
  // Slots in preorder for exactly the nodes fill_boxes visits.
  void assign_boxes(std::ptrdiff_t id,std::size_t& next) {
    auto& n=nodes_[static_cast<std::size_t>(id)];
    if(next>std::numeric_limits<std::uint32_t>::max())throw std::length_error("KDTree: too many bounding-box nodes");
    n.box=static_cast<std::uint32_t>(next++);
    if(n.axis>=0&&n.last-n.first>=kBoxFillMin){assign_boxes(id+1,next);assign_boxes(n.right,next);}
  }
  const std::array<double,6>& box(std::ptrdiff_t id) const {return boxes_[nodes_[static_cast<std::size_t>(id)].box];}
  void fill_boxes(std::ptrdiff_t id) {
    const auto& n=nodes_[static_cast<std::size_t>(id)];auto& b=boxes_[n.box];
    if(n.axis<0||n.last-n.first<kBoxFillMin){
      for(int d=0;d<3;++d){b[d]=points_(d,static_cast<Eigen::Index>(n.first));b[3+d]=b[d];}
      for(auto pos=n.first+1;pos<n.last;++pos)for(int d=0;d<3;++d){
        const double v=points_(d,static_cast<Eigen::Index>(pos));b[d]=std::min(b[d],v);b[3+d]=std::max(b[3+d],v);
      }
      // Children of a node at the fill threshold are filled too: a node of at
      // least kBoxNodeMin points has children that the search reads.
      if(n.axis>=0&&n.last-n.first>=kBoxNodeMin){fill_boxes(id+1);fill_boxes(n.right);}
      return;
    }
    fill_boxes(id+1);fill_boxes(n.right);
    const auto& l=box(id+1);const auto& r=box(n.right);
    for(int d=0;d<3;++d){b[d]=std::min(l[d],r[d]);b[3+d]=std::max(l[3+d],r[3+d]);}
  }
  // Children of a box node, closer box first, with each child's per-axis offsets
  // fl(q - face) to its box. Faces are point coordinates, so the same argument as
  // for split planes holds: |offset| <= |fl(q - p)| for every point p inside.
  struct BoxChildren {std::ptrdiff_t first,second;double first_offset[3],second_offset[3],first_bound,second_bound;};
  bool box_children(const Node& n,std::ptrdiff_t id,const Eigen::Vector3d& q,BoxChildren& out) const {
    if(n.last-n.first<kBoxNodeMin)return false;
    // A query inside the node's own box (the usual case near the surface) is
    // served as well by the cheaper split-plane order and bounds.
    const auto& own=boxes_[n.box];
    if(q[0]>=own[0]&&q[0]<=own[3]&&q[1]>=own[1]&&q[1]<=own[4]&&q[2]>=own[2]&&q[2]<=own[5])return false;
    auto fill=[&](std::ptrdiff_t child,double* offset){
      const auto& b=box(child);
      for(int d=0;d<3;++d)offset[d]=q[d]<b[d]?q[d]-b[d]:(q[d]>b[3+d]?q[d]-b[3+d]:0.0);
      return offset[0]*offset[0]+offset[1]*offset[1]+offset[2]*offset[2];
    };
    out.first=id+1;out.second=n.right;
    out.first_bound=fill(out.first,out.first_offset);out.second_bound=fill(out.second,out.second_offset);
    if(out.second_bound<out.first_bound){
      std::swap(out.first,out.second);std::swap(out.first_bound,out.second_bound);
      for(int d=0;d<3;++d)std::swap(out.first_offset[d],out.second_offset[d]);
    }
    return true;
  }
  // Box bounds share the split-plane bounds' range and shrink; outside the range
  // (tiny, huge or overflowed) the child is always visited.
  static bool box_may_contain_plain(double bound,double worst) {
    return !(bound>=kMinBound&&bound<=kMaxBound)||bound*kBoundShrink<=worst;
  }
  static bool box_may_contain(double bound,const detail::ScaledSquaredDistance& limit) {
    return !(bound>=kMinBound&&bound<=kMaxBound)||detail::ScaledSquaredDistance{bound*kBoundShrink,0}<=limit;
  }
  // Lattice coordinates: zero, or magnitude in [2^-459, 2^500]. Such values are
  // multiples of 2^-511, so a nonzero difference of two of them is at least
  // 2^-511 (also after rounding) and at most 2^501; every squared distance
  // between lattice points is then ordinary, and plain search needs no checks.
  bool lattice_=false;
  static bool lattice_value(double c) {const double a=std::abs(c);return a==0||(a>=0x1p-459&&a<=0x1p500);}
  bool lattice_query(const Eigen::Vector3d& q) const {return lattice_&&lattice_value(q[0])&&lattice_value(q[1])&&lattice_value(q[2]);}
  void initial_offsets(const Eigen::Vector3d& q,double* offset) const {
    for(int d=0;d<3;++d)offset[d]=q[d]<lower_[d]?q[d]-lower_[d]:(q[d]>upper_[d]?q[d]-upper_[d]:0.0);
  }
  std::size_t node_count(std::size_t n) const {
    if(!n)return 0;
    if(n<=leaf_size_)return 1;
    return 1+node_count(n/2)+node_count(n-n/2);
  }
  // Construction partitions contiguous records instead of indices into the
  // coordinate matrix, avoiding an indirection per comparison and box update.
  struct BuildRecord { double p[3]; std::size_t index; };
  static void record_box(const BuildRecord* records,std::size_t first,std::size_t last,double* lower,double* upper) {
    for(int d=0;d<3;++d)lower[d]=upper[d]=records[first].p[d];
    for(auto pos=first+1;pos<last;++pos)for(int d=0;d<3;++d){
      const double v=records[pos].p[d];lower[d]=std::min(lower[d],v);upper[d]=std::max(upper[d],v);
    }
  }
  // Large ranges are processed in fixed blocks whose layout depends only on the
  // range, never on the thread count, so every result below is identical for
  // any number of workers.
  static constexpr std::size_t kBuildBlock=16384;
  static std::size_t build_blocks(std::size_t first,std::size_t last) {return (last-first+kBuildBlock-1)/kBuildBlock;}
  static void parallel_box(const BuildRecord* records,std::size_t first,std::size_t last,double* box,std::size_t workers) {
    if(workers<=1||last-first<2*kBuildBlock){record_box(records,first,last,box,box+3);return;}
    const auto blocks=build_blocks(first,last);
    std::vector<std::array<double,6>> parts(blocks);
    parallel_for(blocks,[&](std::size_t b){
      record_box(records,first+b*kBuildBlock,std::min(last,first+(b+1)*kBuildBlock),parts[b].data(),parts[b].data()+3);
    },std::min(workers,blocks));
    for(int d=0;d<6;++d)box[d]=parts[0][d];
    for(std::size_t b=1;b<blocks;++b)for(int d=0;d<3;++d){box[d]=std::min(box[d],parts[b][d]);box[3+d]=std::max(box[3+d],parts[b][3+d]);}
  }
  // In-place partition (true elements first) of a large range: each block is
  // partitioned on its own, then misplaced elements are swapped pairwise in
  // block order. Returns the boundary.
  template<class Predicate>
  static std::size_t block_partition(BuildRecord* records,std::size_t first,std::size_t last,Predicate pred,std::size_t workers) {
    if(last-first<2*kBuildBlock)
      return static_cast<std::size_t>(std::partition(records+first,records+last,pred)-records);
    const auto blocks=build_blocks(first,last);
    std::vector<std::size_t> split(blocks);
    parallel_for(blocks,[&](std::size_t b){
      const auto lo=first+b*kBuildBlock,hi=std::min(last,first+(b+1)*kBuildBlock);
      split[b]=static_cast<std::size_t>(std::partition(records+lo,records+hi,pred)-records);
    },std::min(workers,blocks));
    std::size_t boundary=first;
    for(std::size_t b=0;b<blocks;++b)boundary+=split[b]-(first+b*kBuildBlock);
    // False elements left of the boundary and true elements right of it, as
    // ordered lists of segments; their totals are equal.
    struct Segment {std::size_t begin,end,before;};
    std::vector<Segment> wrong_left,wrong_right;std::size_t left_total=0,right_total=0;
    for(std::size_t b=0;b<blocks;++b){
      const auto lo=first+b*kBuildBlock,hi=std::min(last,first+(b+1)*kBuildBlock);
      const auto fb=split[b],fe=std::min(hi,boundary);
      if(fb<fe){wrong_left.push_back({fb,fe,left_total});left_total+=fe-fb;}
      const auto tb=std::max(lo,boundary),te=split[b];
      if(tb<te){wrong_right.push_back({tb,te,right_total});right_total+=te-tb;}
    }
    if(left_total!=right_total)throw std::logic_error("KDTree block partition mismatch");
    if(!left_total)return boundary;
    auto locate=[](const std::vector<Segment>& list,std::size_t rank){
      auto it=std::upper_bound(list.begin(),list.end(),rank,[](std::size_t r,const Segment& s){return r<s.before;});
      return static_cast<std::size_t>(it-list.begin())-1;
    };
    const auto pieces=std::max<std::size_t>(1,std::min(blocks,left_total/kBuildBlock));
    parallel_for(pieces,[&](std::size_t piece){
      const auto rb=left_total*piece/pieces,re=left_total*(piece+1)/pieces;
      if(rb==re)return;
      auto li=locate(wrong_left,rb),ri=locate(wrong_right,rb);
      auto lp=wrong_left[li].begin+(rb-wrong_left[li].before),rp=wrong_right[ri].begin+(rb-wrong_right[ri].before);
      for(auto r=rb;r<re;++r){
        if(lp==wrong_left[li].end){++li;lp=wrong_left[li].begin;}
        if(rp==wrong_right[ri].end){++ri;rp=wrong_right[ri].begin;}
        std::swap(records[lp++],records[rp++]);
      }
    },std::min(workers,pieces));
    return boundary;
  }
  // Places the value-order statistic at `mid` with values <= it before and >= it
  // after, like nth_element by value. Large ranges first narrow the range around
  // `mid` with two pivots from a fixed sample (block partitions), then finish
  // with nth_element on the remainder.
  static void select_median(BuildRecord* records,std::size_t first,std::size_t mid,std::size_t last,int axis,std::size_t workers) {
    auto lo=first,hi=last;
    constexpr std::size_t kSample=1024,kMargin=64,kMaxSample=kSample;
    while(hi-lo>=kParallelBuildMin){
      const auto n=hi-lo;
      constexpr std::size_t count=kSample,margin=kMargin;
      std::vector<double> sample(kMaxSample);  // heap: keeps the recursive build frame small
      for(std::size_t i=0;i<count;++i)sample[i]=records[lo+(2*i+1)*n/(2*count)].p[axis];
      std::sort(sample.begin(),sample.begin()+count);
      const auto rank=(mid-lo)*count/n;
      const double p1=sample[rank>margin?rank-margin:0],p2=sample[std::min(count-1,rank+margin)];
      const auto a=block_partition(records,lo,hi,[axis,p1](const BuildRecord& r){return r.p[axis]<p1;},workers);
      if(mid<a){hi=a;continue;}
      const auto b=block_partition(records,a,hi,[axis,p2](const BuildRecord& r){return r.p[axis]<=p2;},workers);
      if(mid>=b){lo=b;continue;}
      const bool stalled=a==lo&&b==hi;
      lo=a;hi=b;
      if(stalled){if(p1==p2)return;break;}  // all values equal, or concentrated within [p1, p2]
    }
    std::nth_element(records+lo,records+mid,records+hi,[axis](const BuildRecord& x,const BuildRecord& y){return x.p[axis]<y.p[axis];});
  }
  // `box`, when given, is the precomputed {lower[3], upper[3]} of the range.
  // Nodes are appended to `nodes` in preorder. With spawn_depth > 0 the two
  // subtrees of a large node are built concurrently into separate arrays and
  // spliced afterwards; record ranges are disjoint and each range is processed
  // exactly as in a serial build, so the tree is identical for any thread count.
  static constexpr std::size_t kParallelBuildMin=32768;
  static constexpr std::size_t kSampleMedianMin=1024,kSampleMedianCount=1023;
  std::ptrdiff_t build(BuildRecord* records,std::size_t first,std::size_t last,const double* box,
                       std::vector<Node>& nodes,bool root,unsigned spawn_depth) {
    if(first==last)return -1;
    const auto id=static_cast<std::ptrdiff_t>(nodes.size());
    nodes.push_back({first,last});
    const bool leaf=last-first<=leaf_size_;
    // Every internal node needs its box for axis selection; the root's box is
    // also the search's initial bound, so a root leaf computes it as well.
    if(leaf&&!root)return id;
    double lower[3],upper[3];
    const std::size_t workers=spawn_depth>0?std::size_t{1}<<spawn_depth:1;
    if(box){for(int d=0;d<3;++d){lower[d]=box[d];upper[d]=box[3+d];}}
    else{double b[6];parallel_box(records,first,last,b,workers);for(int d=0;d<3;++d){lower[d]=b[d];upper[d]=b[3+d];}}
    if(root){lower_=Eigen::Vector3d(lower[0],lower[1],lower[2]);upper_=Eigen::Vector3d(upper[0],upper[1],upper[2]);}
    if(leaf)return id;
    // Identical coordinates (== on every axis, so +0/-0 give equal distances):
    // one leaf ordered by original index. Every point has the same distance, so
    // searches take points in index order and stop at the first rejection.
    if(lower[0]==upper[0]&&lower[1]==upper[1]&&lower[2]==upper[2]){
      std::sort(records+first,records+last,[](const BuildRecord& a,const BuildRecord& b){return a.index<b.index;});
      nodes[id].axis=kCoincidentLeaf;return id;
    }
    int axis=0;auto widest=detail::scaled_difference_square(upper[0],lower[0]);
    for(int d=1;d<3;++d){
      const auto width=detail::scaled_difference_square(upper[d],lower[d]);
      if(widest<width){axis=d;widest=width;}
    }
    std::size_t boundary=first;double split=0;double left_box[6];const double* left_hint=nullptr;
    if(split_rule_==KDTreeSplitRule::midpoint){
      // Sliding midpoint: split the occupied span in half; values below go left.
      // An overflowing span or a nearly empty side falls back to the median below.
      const double middle=lower[axis]+(upper[axis]-lower[axis])*0.5;
      if(std::isfinite(middle)){
        boundary=block_partition(records,first,last,[axis,middle](const BuildRecord& r){return r.p[axis]<middle;},workers);
        split=middle;
        // Bound the depth (~64 ln n) on pathological spacings: a side with less
        // than 1/64 of the points takes the median split instead.
        if(std::min(boundary-first,last-boundary)<(last-first)/64)boundary=first;
      }
    }
    if((boundary==first||boundary==last)&&last-first>=kSampleMedianMin){
      // Large ranges split at the median of a fixed, evenly spaced sample: one
      // partition instead of a full selection. The halves stay within a few
      // percent of equal; a pivot that leaves either side with less than a
      // quarter of the points (heavy ties) falls back to the exact median below.
      // The sample lives on the heap: a 1023-element array in this recursive
      // frame overflows 1 MB stacks (Windows) on deep pathological trees.
      const auto count=last-first;
      const std::size_t taken=std::min(kSampleMedianCount,(count/8)|1);
      std::vector<double> sample(taken);
      for(std::size_t i=0;i<taken;++i)sample[i]=records[first+(2*i+1)*count/(2*taken)].p[axis];
      std::nth_element(sample.begin(),sample.begin()+static_cast<std::ptrdiff_t>(taken/2),sample.end());
      const double pivot=sample[taken/2];
      const auto cut=block_partition(records,first,last,[axis,pivot](const BuildRecord& r){return r.p[axis]<pivot;},workers);
      if(cut-first>=count/4&&last-cut>=count/4){
        boundary=cut;split=pivot;
        if(boundary-first>leaf_size_){parallel_box(records,first,boundary,left_box,workers);left_hint=left_box;}
      }
    }
    if(boundary==first||boundary==last){
      // Median by axis value. Without ties this is the plain median split.
      const auto mid=first+(last-first)/2;
      select_median(records,first,mid,last,axis,workers);
      split=records[mid].p[axis];boundary=mid;
      // The left child's box doubles as the tie check: copies of the median value
      // are split across children only if the left half reaches it. Otherwise all
      // of them are already on the right and the box is passed down unchanged.
      bool left_ties=false;
      const bool left_internal=mid-first>leaf_size_;
      if(left_internal){parallel_box(records,first,mid,left_box,workers);left_ties=left_box[3+axis]==split;}
      else{double high=records[first].p[axis];for(auto pos=first+1;pos<mid;++pos)high=std::max(high,records[pos].p[axis]);left_ties=high==split;}
      if(left_ties){
        // One partition of the left half finds where the equal run starts. Move
        // the boundary there (all copies of the median value go right) when the
        // left side keeps at least a quarter of the points; otherwise keep the
        // median. Either split is valid, since search never relies on tie layout.
        const auto lo=block_partition(records,first,mid,[axis,split](const BuildRecord& r){return r.p[axis]<split;},workers);
        if(lo>first&&lo-first>=(last-first)/4)boundary=lo;
      }
      left_hint=left_internal&&boundary==mid?left_box:nullptr;
    }
    // Left values are <= split and right values are >= split for every choice.
    nodes[id].axis=axis;nodes[id].split=split;
    if(spawn_depth>0&&last-first>=kParallelBuildMin){
      std::vector<Node> left_nodes,right_nodes;std::exception_ptr left_error;
      {
        std::jthread worker([&]{
          try{build(records,first,boundary,left_hint,left_nodes,false,spawn_depth-1);}
          catch(...){left_error=std::current_exception();}
        });
        build(records,boundary,last,nullptr,right_nodes,false,spawn_depth-1);
      }
      if(left_error)std::rethrow_exception(left_error);
      auto splice=[&nodes](const std::vector<Node>& part){
        const auto offset=static_cast<std::ptrdiff_t>(nodes.size());
        for(auto node:part){if(node.right>=0)node.right+=offset;nodes.push_back(node);}
        return part.empty()?std::ptrdiff_t{-1}:offset;
      };
      splice(left_nodes);
      const auto right=splice(right_nodes);nodes[id].right=right;
      return id;
    }
    build(records,first,boundary,left_hint,nodes,false,spawn_depth);
    const auto right=build(records,boundary,last,nullptr,nodes,false,spawn_depth);nodes[id].right=right;
    return id;
  }
  template <typename Derived> static Eigen::Vector3d query(const Eigen::MatrixBase<Derived>& q) {
    if(q.size()!=3) throw std::invalid_argument("query must have three coordinates");
    Eigen::Vector3d out; for(int i=0;i<3;++i) out[i]=static_cast<double>(q.derived().coeff(i));
    if(!out.allFinite()) throw std::invalid_argument("query must be finite");
    return out;
  }
  struct Candidate { std::size_t index; detail::ScaledSquaredDistance squared_distance; };
  struct Worse { bool operator()(const Candidate&a,const Candidate&b) const {return detail::scaled_neighbor_less(a,b);} };
  // k <= 64 keeps an ascending array (in-order extraction) with element-wise
  // insertion; larger k keeps a max heap. Both order by (scaled distance,
  // original index).
  static constexpr std::size_t kSortedCandidateLimit=64;
  // The replacement is better than the previous root. One downward sift
  // restores the max heap without pop_heap followed by a second upward sift.
  static void replace_worst(std::vector<Candidate>& heap,const Candidate& candidate) {
    std::size_t parent=0;
    while(parent<heap.size()/2){
      auto child=2*parent+1;
      if(child+1<heap.size()&&detail::scaled_neighbor_less(heap[child],heap[child+1]))++child;
      if(!detail::scaled_neighbor_less(candidate,heap[child]))break;
      heap[parent]=heap[child];parent=child;
    }
    heap[parent]=candidate;
  }
  // Candidate-set strategy, fixed per query so the hot loop has no extra branch.
  enum CandidateSet { kHeapSet, kLinearSet };
  template<int Set> static const Candidate& worst(const std::vector<Candidate>& set) {
    if constexpr(Set==kHeapSet)return set.front(); else return set.back();
  }
  // Precondition: the set is not full, or the candidate precedes its worst entry.
  template<int Set> static void insert(std::vector<Candidate>& set,std::size_t k,const Candidate& candidate) {
    if constexpr(Set==kLinearSet){
      if(set.size()<k)set.push_back(candidate);
      auto pos=set.size()-1;
      while(pos>0&&detail::scaled_neighbor_less(candidate,set[pos-1])){set[pos]=set[pos-1];--pos;}
      set[pos]=candidate;
    }else if(set.size()<k){
      set.push_back(candidate);std::push_heap(set.begin(),set.end(),Worse{});
    }else replace_worst(set,candidate);
  }
  // Ordinary-double squared distance, in the same arithmetic and axis order as
  // the fast path of detail::wide_squared_distance. An ordinary value is that
  // function's exact result; other values take the scaled fallback.
  static double plain_squared_distance(const double* p,const Eigen::Vector3d& q) {
    return detail::plain_square_sum(p[0]-q[0],p[1]-q[1],p[2]-q[2]);
  }

  // Distance of reordered point `pos`, reusing an already computed plain value
  // whenever ordinary arithmetic is the exact-exponent evaluation.
  detail::ScaledSquaredDistance stored_distance(std::size_t pos,const Eigen::Vector3d& q,double plain) const {
    const double* p=points_.data()+3*pos;
    if(plain<=std::numeric_limits<double>::max()&&detail::ordinary_delta(p[0]-q[0])&&
       detail::ordinary_delta(p[1]-q[1])&&detail::ordinary_delta(p[2]-q[2]))return {plain,0};
    return detail::wide_squared_distance(points_.col(static_cast<Eigen::Index>(pos)),q);
  }
  // Plain-double rejection threshold for an ordinary limit (exponent 0: zero or
  // at least DBL_MIN). Plain values differ from stored ones only through
  // subnormal squares, i.e. by a few ulps of the sum plus 2^-1073, so a plain
  // value beyond limit*(1+2^-48) is strictly farther; for a zero limit any
  // positive plain value has a nonzero delta. Overflowed plain values exceed
  // every finite limit. Scaled limits return +inf: every candidate is examined.
  static constexpr double kRejectSlack=1.0+0x1p-48;
  static double plain_limit(const detail::ScaledSquaredDistance& d) {
    return d.exponent==0?d.value*kRejectSlack:std::numeric_limits<double>::infinity();
  }
  static bool reject(double plain,double limit) {return plain>limit;}
  // Each offset is fl(q-split) for a split plane separating q from the cell, so
  // |offset| <= |fl(q-p)| for every point p inside (subtraction rounds
  // monotonically). The sum of squared offsets is a lower bound up to a few
  // roundings; shrinking it by 2^-40 keeps it below every stored distance
  // independent of evaluation order or contraction. Tiny and huge bounds, where
  // that relative argument does not hold, use the scaled single-plane bound.
  static constexpr double kBoundShrink=1.0-0x1p-40,kMinBound=0x1p-900,kMaxBound=0x1p1000;
  // True when the far cell may contain a point no farther than `limit`.
  // Visiting on equality preserves original-index tie ordering.
  static bool may_contain(const double* offset,const Eigen::Vector3d& q,const Node& n,const detail::ScaledSquaredDistance& limit) {
    const double bound=offset[0]*offset[0]+offset[1]*offset[1]+offset[2]*offset[2];
    if(bound>=kMinBound&&bound<=kMaxBound)return detail::ScaledSquaredDistance{bound*kBoundShrink,0}<=limit;
    return detail::scaled_difference_square(q[n.axis],n.split)<=limit;
  }
  // Plain kNN path for the common case in which every examined distance is
  // ordinary: candidates are the public {index, double distance} pairs, ordered
  // by (distance, index), which equals the scaled order for exponent-0 values.
  // Returns false at the first non-ordinary distance; the caller then reruns the
  // exact scaled search, so results never differ.
  static bool plain_less(const Neighbor& a,const Neighbor& b) {
    return a.squared_distance<b.squared_distance||(a.squared_distance==b.squared_distance&&a.index<b.index);
  }
  template<int Set> static void insert_plain(std::vector<Neighbor>& set,std::size_t k,const Neighbor& candidate) {
    static_assert(Set==kLinearSet);
    if(set.size()<k)set.push_back(candidate);
    auto pos=set.size()-1;
    // Strict distance order first; equal distances (rare) then order by index.
    while(pos>0&&candidate.squared_distance<set[pos-1].squared_distance){set[pos]=set[pos-1];--pos;}
    while(pos>0&&candidate.squared_distance==set[pos-1].squared_distance&&candidate.index<set[pos-1].index){set[pos]=set[pos-1];--pos;}
    set[pos]=candidate;
  }
  static bool may_contain_plain(const double* offset,const Eigen::Vector3d& q,const Node& n,double worst) {
    if(worst==std::numeric_limits<double>::infinity())return true;  // nearest's sentinel: no bound yet
    const double bound=offset[0]*offset[0]+offset[1]*offset[1]+offset[2]*offset[2];
    if(bound>=kMinBound&&bound<=kMaxBound)return bound*kBoundShrink<=worst;
    return detail::scaled_difference_square(q[n.axis],n.split)<=detail::ScaledSquaredDistance{worst,0};
  }
  // Checked=false requires lattice_query(q): every distance is then ordinary,
  // so the per-candidate checks and the rejection slack are not needed.
  template<int Set,bool Checked=true> bool search_knn_plain(std::ptrdiff_t id,const Eigen::Vector3d& q,std::size_t k,std::vector<Neighbor>& set,double* offset) const {
    constexpr double slack=Checked?kRejectSlack:1.0;
    const auto& n=nodes_[id];
    if(n.axis<0){
      const double* data=points_.data();
      double limit=set.size()<k?std::numeric_limits<double>::infinity():set.back().squared_distance*slack;
      if(n.axis==kCoincidentLeaf){
        const double plain=plain_squared_distance(data+3*n.first,q);
        if(reject(plain,limit))return true;
        if(Checked&&!ordinary_point(n.first,q,plain))return false;
        for(auto pos=n.first;pos<n.last;++pos){
          const Neighbor candidate{order_[pos],plain};
          if(set.size()==k&&!plain_less(candidate,set.back()))break;
          insert_plain<Set>(set,k,candidate);
        }
        return true;
      }
      for(auto pos=n.first;pos<n.last;++pos){
        const double* p=data+3*pos;
        const double dx=p[0]-q[0],dy=p[1]-q[1],dz=p[2]-q[2];
        const double plain=detail::plain_square_sum(dx,dy,dz);
        if(reject(plain,limit))continue;
        if constexpr(Checked){if(!(plain<=std::numeric_limits<double>::max()&&detail::ordinary_delta(dx)&&detail::ordinary_delta(dy)&&detail::ordinary_delta(dz)))return false;}
        const Neighbor candidate{order_[pos],plain};
        if(set.size()<k||plain_less(candidate,set.back())){
          insert_plain<Set>(set,k,candidate);
          if(set.size()==k)limit=set.back().squared_distance*slack;
        }
      }
      return true;
    }
    if(BoxChildren b;box_children(n,id,q,b)){
      if((set.size()<k||box_may_contain_plain(b.first_bound,set.back().squared_distance))&&
         !search_knn_plain<Set,Checked>(b.first,q,k,set,b.first_offset)&&Checked)return false;
      if(set.size()<k||box_may_contain_plain(b.second_bound,set.back().squared_distance))
        return search_knn_plain<Set,Checked>(b.second,q,k,set,b.second_offset)||!Checked;
      return true;
    }
    const bool left_first=q[n.axis]<=n.split;
    const auto near=left_first?id+1:n.right,far=left_first?n.right:id+1;
    if(!search_knn_plain<Set,Checked>(near,q,k,set,offset)&&Checked)return false;
    const double previous=offset[n.axis];offset[n.axis]=q[n.axis]-n.split;
    bool ok=true;
    if(set.size()<k||may_contain_plain(offset,q,n,set.back().squared_distance))ok=search_knn_plain<Set,Checked>(far,q,k,set,offset);
    offset[n.axis]=previous;
    return ok;
  }
  template<int Set> void search_knn(std::ptrdiff_t id,const Eigen::Vector3d& q,std::size_t k,std::vector<Candidate>& set,double* offset) const {
    const auto& n=nodes_[id];
    if(n.axis<0){
      const double* data=points_.data();
      double limit=set.size()<k?std::numeric_limits<double>::infinity():plain_limit(worst<Set>(set).squared_distance);
      if(n.axis==kCoincidentLeaf){
        const double plain=plain_squared_distance(data+3*n.first,q);
        if(reject(plain,limit))return;
        const auto distance=stored_distance(n.first,q,plain);
        for(auto pos=n.first;pos<n.last;++pos){
          const Candidate candidate{order_[pos],distance};
          // Later points share the distance and have larger indices.
          if(set.size()==k&&!detail::scaled_neighbor_less(candidate,worst<Set>(set)))break;
          insert<Set>(set,k,candidate);
        }
        return;
      }
      for(auto pos=n.first;pos<n.last;++pos){
        const double plain=plain_squared_distance(data+3*pos,q);
        if(reject(plain,limit))continue;
        const Candidate candidate{order_[pos],stored_distance(pos,q,plain)};
        if(set.size()<k||detail::scaled_neighbor_less(candidate,worst<Set>(set))){
          insert<Set>(set,k,candidate);
          if(set.size()==k)limit=plain_limit(worst<Set>(set).squared_distance);
        }
      }
      return;
    }
    if(BoxChildren b;box_children(n,id,q,b)){
      if(set.size()<k||box_may_contain(b.first_bound,worst<Set>(set).squared_distance))search_knn<Set>(b.first,q,k,set,b.first_offset);
      if(set.size()<k||box_may_contain(b.second_bound,worst<Set>(set).squared_distance))search_knn<Set>(b.second,q,k,set,b.second_offset);
      return;
    }
    const bool left_first=q[n.axis]<=n.split;
    const auto near=left_first?id+1:n.right,far=left_first?n.right:id+1;
    search_knn<Set>(near,q,k,set,offset);
    const double previous=offset[n.axis];offset[n.axis]=q[n.axis]-n.split;
    if(set.size()<k||may_contain(offset,q,n,worst<Set>(set).squared_distance))
      search_knn<Set>(far,q,k,set,offset);
    offset[n.axis]=previous;
  }
  void search_nearest(std::ptrdiff_t id,const Eigen::Vector3d& q,Candidate& best,double* offset) const {
    const auto& n=nodes_[id];
    if(n.axis<0){
      const double* data=points_.data();
      double limit=plain_limit(best.squared_distance);
      if(n.axis==kCoincidentLeaf){
        // The first point has the smallest index among equal distances.
        const double plain=plain_squared_distance(data+3*n.first,q);
        if(reject(plain,limit))return;
        const Candidate candidate{order_[n.first],stored_distance(n.first,q,plain)};
        if(detail::scaled_neighbor_less(candidate,best))best=candidate;
        return;
      }
      for(auto pos=n.first;pos<n.last;++pos){
        const double plain=plain_squared_distance(data+3*pos,q);
        if(reject(plain,limit))continue;
        const Candidate candidate{order_[pos],stored_distance(pos,q,plain)};
        if(detail::scaled_neighbor_less(candidate,best)){best=candidate;limit=plain_limit(best.squared_distance);}
      }
      return;
    }
    if(BoxChildren b;box_children(n,id,q,b)){
      if(box_may_contain(b.first_bound,best.squared_distance))search_nearest(b.first,q,best,b.first_offset);
      if(box_may_contain(b.second_bound,best.squared_distance))search_nearest(b.second,q,best,b.second_offset);
      return;
    }
    const bool left_first=q[n.axis]<=n.split;
    const auto near=left_first?id+1:n.right,far=left_first?n.right:id+1;
    search_nearest(near,q,best,offset);
    const double previous=offset[n.axis];offset[n.axis]=q[n.axis]-n.split;
    if(may_contain(offset,q,n,best.squared_distance))search_nearest(far,q,best,offset);
    offset[n.axis]=previous;
  }
  // Plain nearest-neighbour path: `best` holds an ordinary distance and every
  // examined distance must be ordinary, otherwise it returns false and the
  // caller reruns the exact scaled search. (distance, index) order on ordinary
  // doubles equals the scaled order, so a completed plain search is exact.
  template<bool Checked=true> bool search_nearest_plain(std::ptrdiff_t id,const Eigen::Vector3d& q,Neighbor& best,double* offset) const {
    constexpr double slack=Checked?kRejectSlack:1.0;
    const auto& n=nodes_[id];
    if(n.axis<0){
      const double* data=points_.data();
      double limit=best.squared_distance*slack;
      if(n.axis==kCoincidentLeaf){
        const double plain=plain_squared_distance(data+3*n.first,q);
        if(reject(plain,limit))return true;
        if(Checked&&!ordinary_point(n.first,q,plain))return false;
        const Neighbor candidate{order_[n.first],plain};
        if(plain_less(candidate,best))best=candidate;
        return true;
      }
      for(auto pos=n.first;pos<n.last;++pos){
        const double* p=data+3*pos;
        const double dx=p[0]-q[0],dy=p[1]-q[1],dz=p[2]-q[2];
        const double plain=detail::plain_square_sum(dx,dy,dz);
        if(reject(plain,limit))continue;
        if constexpr(Checked){if(!(plain<=std::numeric_limits<double>::max()&&detail::ordinary_delta(dx)&&detail::ordinary_delta(dy)&&detail::ordinary_delta(dz)))return false;}
        const Neighbor candidate{order_[pos],plain};
        if(plain_less(candidate,best)){best=candidate;limit=plain*slack;}
      }
      return true;
    }
    if(BoxChildren b;box_children(n,id,q,b)){
      // best starts as +inf (see nearest()), which every bound passes.
      if(box_may_contain_plain(b.first_bound,best.squared_distance)&&!search_nearest_plain<Checked>(b.first,q,best,b.first_offset)&&Checked)return false;
      if(box_may_contain_plain(b.second_bound,best.squared_distance))return search_nearest_plain<Checked>(b.second,q,best,b.second_offset)||!Checked;
      return true;
    }
    const bool left_first=q[n.axis]<=n.split;
    const auto near=left_first?id+1:n.right,far=left_first?n.right:id+1;
    if(!search_nearest_plain<Checked>(near,q,best,offset)&&Checked)return false;
    const double previous=offset[n.axis];offset[n.axis]=q[n.axis]-n.split;
    bool ok=true;
    if(may_contain_plain(offset,q,n,best.squared_distance))ok=search_nearest_plain<Checked>(far,q,best,offset);
    offset[n.axis]=previous;
    return ok;
  }
  // Radius results lie in [0, r2]. floor(d * m / r2) is nondecreasing in d, so a
  // counting sort into m buckets followed by an exact (distance, index)
  // insertion sort inside each bucket gives the lexicographic order. Squared
  // distances of points on surfaces are roughly uniform in [0, r2], so buckets
  // hold about one point each; small outputs and crowded buckets use a
  // comparison sort, so the worst case stays O(n log n).
  template<class Workspace> static void sort_radius_results(std::vector<Neighbor>& out,double r2,Workspace& w) {
    const std::size_t n=out.size();
    if(n<48||!(r2>0)||n>std::numeric_limits<std::uint32_t>::max()){sort_by_distance_then_index(out);return;}
    const double scale=static_cast<double>(n)/r2;
    if(!std::isfinite(scale)){sort_by_distance_then_index(out);return;}
    // d <= r2, so d*scale is finite and at most about n.
    auto bucket=[&](double d){return std::min(n-1,static_cast<std::size_t>(d*scale));};
    auto& counts=w.buckets_;counts.assign(n+1,0);
    for(const auto& x:out)++counts[bucket(x.squared_distance)+1];
    for(std::size_t b=0;b<n;++b)counts[b+1]+=counts[b];
    auto& sorted=w.sorted_;sorted.resize(n);
    for(const auto& x:out)sorted[counts[bucket(x.squared_distance)]++]=x;
    // counts[b] is now the end of bucket b; insertion sort is local to buckets
    // because elements never move across a bucket boundary.
    std::size_t begin=0;
    for(std::size_t b=0;b<n;++b){
      const std::size_t end=counts[b];
      if(end-begin>16){  // crowded bucket (ties, clustered distances): O(m log m)
        std::sort(sorted.begin()+static_cast<std::ptrdiff_t>(begin),sorted.begin()+static_cast<std::ptrdiff_t>(end),plain_less);
        begin=end;continue;
      }
      for(std::size_t i=begin+1;i<end;++i){
        const Neighbor x=sorted[i];std::size_t j=i;
        while(j>begin&&plain_less(x,sorted[j-1])){sorted[j]=sorted[j-1];--j;}
        sorted[j]=x;
      }
      begin=end;
    }
    out.swap(sorted);
  }
  // (distance, index) order: a distance-only sort, then index order inside the
  // (rare) runs of equal distances. Same result as one lexicographic sort.
  static void sort_by_distance_then_index(std::vector<Neighbor>& out) {
    std::sort(out.begin(),out.end(),[](const Neighbor& a,const Neighbor& b){return a.squared_distance<b.squared_distance;});
    for(std::size_t i=0;i+1<out.size();){
      std::size_t j=i+1;
      while(j<out.size()&&out[j].squared_distance==out[i].squared_distance)++j;
      if(j-i>1)std::sort(out.begin()+static_cast<std::ptrdiff_t>(i),out.begin()+static_cast<std::ptrdiff_t>(j),
                         [](const Neighbor& a,const Neighbor& b){return a.index<b.index;});
      i=j;
    }
  }
  // True when the stored distance of reordered point `pos` is its plain value.
  bool ordinary_point(std::size_t pos,const Eigen::Vector3d& q,double plain) const {
    const double* p=points_.data()+3*pos;
    return plain<=std::numeric_limits<double>::max()&&detail::ordinary_delta(p[0]-q[0])&&
           detail::ordinary_delta(p[1]-q[1])&&detail::ordinary_delta(p[2]-q[2]);
  }
  // Radius search for an ordinary squared radius r2 (exponent 0), writing
  // {index, distance} directly. It stops and returns false at the first
  // non-ordinary distance; the caller then reruns the exact scaled search.
  // Count-only radius traversal for lattice queries (every distance ordinary, so
  // plain comparisons are exact); stops once `cap` points are counted.
  void count_radius_lattice(std::ptrdiff_t id,const Eigen::Vector3d& q,double r2,std::size_t cap,std::size_t& count,double* offset) const {
    if(count>=cap)return;
    const auto& n=nodes_[id];
    if(n.axis<0){
      const double* data=points_.data();
      if(n.axis==kCoincidentLeaf){
        if(plain_squared_distance(data+3*n.first,q)<=r2)count+=n.last-n.first;
        return;
      }
      for(auto pos=n.first;pos<n.last&&count<cap;++pos)count+=plain_squared_distance(data+3*pos,q)<=r2;
      return;
    }
    if(BoxChildren b;box_children(n,id,q,b)){
      if(box_may_contain_plain(b.first_bound,r2))count_radius_lattice(b.first,q,r2,cap,count,b.first_offset);
      if(count<cap&&box_may_contain_plain(b.second_bound,r2))count_radius_lattice(b.second,q,r2,cap,count,b.second_offset);
      return;
    }
    const bool left_first=q[n.axis]<=n.split;
    const auto near=left_first?id+1:n.right,far=left_first?n.right:id+1;
    count_radius_lattice(near,q,r2,cap,count,offset);
    if(count>=cap)return;
    const double previous=offset[n.axis];offset[n.axis]=q[n.axis]-n.split;
    if(may_contain_plain(offset,q,n,r2))count_radius_lattice(far,q,r2,cap,count,offset);
    offset[n.axis]=previous;
  }
  template<bool Checked=true> bool search_radius_plain(std::ptrdiff_t id,const Eigen::Vector3d&q,const detail::ScaledSquaredDistance& r2,double limit,std::vector<Neighbor>& out,double* offset) const {
    const auto& n=nodes_[id];
    if(n.axis<0){
      const double* data=points_.data();const double r2v=r2.value;
      if(n.axis==kCoincidentLeaf){
        const double plain=plain_squared_distance(data+3*n.first,q);
        if(reject(plain,limit))return true;
        if(Checked&&!ordinary_point(n.first,q,plain))return false;
        if(plain<=r2v)for(auto pos=n.first;pos<n.last;++pos)out.push_back({order_[pos],plain});
        return true;
      }
      for(auto pos=n.first;pos<n.last;++pos){
        const double plain=plain_squared_distance(data+3*pos,q);
        if(reject(plain,limit))continue;
        // Zero deltas are ordinary, so identical coordinates stay on this path.
        if(Checked&&!ordinary_point(pos,q,plain))return false;
        if(plain<=r2v)out.push_back({order_[pos],plain});
      }
      return true;
    }
    if(BoxChildren b;box_children(n,id,q,b)){
      // r2 is ordinary (exponent 0) on this path.
      if(box_may_contain_plain(b.first_bound,r2.value)&&!search_radius_plain<Checked>(b.first,q,r2,limit,out,b.first_offset)&&Checked)return false;
      if(box_may_contain_plain(b.second_bound,r2.value))return search_radius_plain<Checked>(b.second,q,r2,limit,out,b.second_offset)||!Checked;
      return true;
    }
    const bool left_first=q[n.axis]<=n.split;
    const auto near=left_first?id+1:n.right,far=left_first?n.right:id+1;
    if(!search_radius_plain<Checked>(near,q,r2,limit,out,offset)&&Checked)return false;
    const double previous=offset[n.axis];offset[n.axis]=q[n.axis]-n.split;
    bool ok=true;
    // r2 is ordinary (exponent 0) on this path, so the plain cell test is exact.
    if(may_contain_plain(offset,q,n,r2.value))ok=search_radius_plain<Checked>(far,q,r2,limit,out,offset);
    offset[n.axis]=previous;
    return ok;
  }
  void search_radius(std::ptrdiff_t id,const Eigen::Vector3d&q,detail::ScaledSquaredDistance r2,std::vector<Candidate>& out,double* offset) const {
    const auto& n=nodes_[id];
    if(n.axis<0){
      const double* data=points_.data();const double limit=plain_limit(r2);
      if(n.axis==kCoincidentLeaf){
        const double plain=plain_squared_distance(data+3*n.first,q);
        if(reject(plain,limit))return;
        const auto d2=stored_distance(n.first,q,plain);
        if(d2<=r2)for(auto pos=n.first;pos<n.last;++pos)out.push_back({order_[pos],d2});
        return;
      }
      for(auto pos=n.first;pos<n.last;++pos){
        const double plain=plain_squared_distance(data+3*pos,q);
        if(reject(plain,limit))continue;
        const auto d2=stored_distance(pos,q,plain);
        if(d2<=r2)out.push_back({order_[pos],d2});
      }
      return;
    }
    if(BoxChildren b;box_children(n,id,q,b)){
      if(box_may_contain(b.first_bound,r2))search_radius(b.first,q,r2,out,b.first_offset);
      if(box_may_contain(b.second_bound,r2))search_radius(b.second,q,r2,out,b.second_offset);
      return;
    }
    const bool left_first=q[n.axis]<=n.split;
    const auto near=left_first?id+1:n.right,far=left_first?n.right:id+1;
    search_radius(near,q,r2,out,offset);
    const double previous=offset[n.axis];offset[n.axis]=q[n.axis]-n.split;
    if(may_contain(offset,q,n,r2))search_radius(far,q,r2,out,offset);
    offset[n.axis]=previous;
  }

public:
  // One workspace per concurrent caller. Buffers retain capacity between queries;
  // reserve(k) prepares allocation-free queries with at most k results. Returned
  // references remain valid only until this workspace is reused or destroyed.
  class QueryWorkspace {
    friend class KDTree;
    std::vector<Candidate> candidates_;
    std::vector<Neighbor> results_;
    std::vector<Neighbor> sorted_;          // radius bucket-sort output
    std::vector<std::uint32_t> buckets_;   // radius bucket counts
  public:
    void reserve(std::size_t k) {candidates_.reserve(k);results_.reserve(k);}
  };
  // A positive leaf size trades traversal against contiguous brute-force work.
  // Construction temporarily holds one 32-byte record per point next to the
  // final coordinates and indices.
  // `threads` (0 = hardware concurrency) builds large subtrees concurrently;
  // the resulting tree and every query result are identical to threads = 1.
  explicit KDTree(const PointCloud<Scalar>& cloud,std::size_t leaf_size=16,std::size_t threads=1,
                  KDTreeSplitRule split_rule=KDTreeSplitRule::median):leaf_size_(leaf_size),split_rule_(split_rule) {
    if(!leaf_size_)throw std::invalid_argument("KDTree leaf size must be positive");
    const auto n=static_cast<std::size_t>(cloud.points.cols());
    if(threads==0)threads=std::max(1u,std::thread::hardware_concurrency());
    // Default-initialised storage, so the first touch (page faults) of the
    // records happens inside the possibly parallel fill below.
    std::unique_ptr<BuildRecord[]> storage(new BuildRecord[n?n:1]);
    BuildRecord* const records=storage.get();
    // Fixed-size chunks fill the records and reduce the root box; min/max do
    // not depend on the reduction order, so the box is identical for any count.
    const std::size_t chunks=n<kParallelBuildMin?1:std::min<std::size_t>(threads,64);
    const std::size_t workers=std::min(threads,chunks);
    std::vector<std::array<double,6>> boxes(chunks);
    std::vector<char> lattice(chunks,1);
    parallel_for(chunks,[&](std::size_t chunk){
      const auto begin=n*chunk/chunks,end=n*(chunk+1)/chunks;
      bool on_lattice=true;
      for(auto i=begin;i<end;++i){
        for(int d=0;d<3;++d)records[i].p[d]=static_cast<double>(cloud.points(d,static_cast<Eigen::Index>(i)));
        records[i].index=i;
        if(!std::isfinite(records[i].p[0])||!std::isfinite(records[i].p[1])||!std::isfinite(records[i].p[2]))
          throw std::invalid_argument("KDTree coordinates must be finite");
        on_lattice=on_lattice&&lattice_value(records[i].p[0])&&lattice_value(records[i].p[1])&&lattice_value(records[i].p[2]);
      }
      lattice[chunk]=on_lattice;
      if(begin<end)record_box(records,begin,end,boxes[chunk].data(),boxes[chunk].data()+3);
    },workers);
    double box[6];
    if(n){
      bool first=true;
      for(std::size_t chunk=0;chunk<chunks;++chunk){
        if(n*chunk/chunks==n*(chunk+1)/chunks)continue;
        for(int d=0;d<3;++d){
          box[d]=first?boxes[chunk][d]:std::min(box[d],boxes[chunk][d]);
          box[3+d]=first?boxes[chunk][3+d]:std::max(box[3+d],boxes[chunk][3+d]);
        }
        first=false;
      }
    }
    lattice_=std::all_of(lattice.begin(),lattice.end(),[](char v){return v!=0;});
    nodes_.reserve(node_count(n));
    unsigned spawn_depth=0;while(spawn_depth<16&&(std::size_t{1}<<spawn_depth)<threads)++spawn_depth;
    root_=build(records,0,n,box,nodes_,true,spawn_depth);
    // Keep original indices separately, but make each leaf's XYZ contiguous.
    points_.resize(3,static_cast<Eigen::Index>(n));order_.resize(n);
    parallel_for(chunks,[&](std::size_t chunk){
      const auto begin=n*chunk/chunks,end=n*(chunk+1)/chunks;
      for(auto pos=begin;pos<end;++pos){
        for(int d=0;d<3;++d)points_(d,static_cast<Eigen::Index>(pos))=records[pos].p[d];
        order_[pos]=records[pos].index;
      }
    },workers);
    if(root_>=0){
      // Balanced trees give about 4 * n / kBoxFillMin boxes; very unbalanced
      // splits (midpoint rule) can give up to 2 * n, checked in assign_boxes.
      std::size_t slots=0;assign_boxes(root_,slots);
      boxes_.resize(slots);fill_boxes(root_);
    }
  }
  std::size_t size() const noexcept {return order_.size();}
  bool empty() const noexcept {return order_.empty();}
  // Original point indices in the tree's storage (leaf) order. Neighbouring
  // entries are spatially close, so batches of queries at the indexed points
  // run with better cache locality in this order than in input order.
  const std::vector<std::size_t>& storage_order() const noexcept {return order_;}
  template<typename Derived> const std::vector<Neighbor>& knn_into(
      const Eigen::MatrixBase<Derived>& q,std::size_t k,QueryWorkspace& workspace) const {
    const auto v=query(q);
    auto& heap=workspace.candidates_;auto& out=workspace.results_;
    heap.clear();out.clear();k=std::min(k,size());
    if(k==0) return out;
    workspace.reserve(k);double offset[3];initial_offsets(v,offset);
    if(k<=kSortedCandidateLimit){
      if(lattice_query(v)){search_knn_plain<kLinearSet,false>(root_,v,k,out,offset);return out;}
      const bool plain=search_knn_plain<kLinearSet>(root_,v,k,out,offset);
      if(plain)return out;
      out.clear();initial_offsets(v,offset);
      search_knn<kLinearSet>(root_,v,k,heap,offset);
      out.resize(heap.size());
      for(std::size_t i=0;i<heap.size();++i)out[i]={heap[i].index,static_cast<double>(heap[i].squared_distance)};
      return out;
    }
    search_knn<kHeapSet>(root_,v,k,heap,offset);
    out.resize(heap.size());
    // Extract using scaled distances before converting to public double values.
    auto pos=out.size();
    while(!heap.empty()){
      std::pop_heap(heap.begin(),heap.end(),Worse{});const auto h=heap.back();heap.pop_back();
      out[--pos]={h.index,static_cast<double>(h.squared_distance)};
    }
    return out;
  }
  template<typename Derived> std::vector<Neighbor> knn(const Eigen::MatrixBase<Derived>& q,std::size_t k) const {
    QueryWorkspace workspace;knn_into(q,k,workspace);return std::move(workspace.results_);
  }
  template<typename Derived> std::optional<Neighbor> nearest(const Eigen::MatrixBase<Derived>&q) const {
    const auto v=query(q);if(empty())return std::nullopt;
    {
      // +inf sentinel: the first examined point replaces it, and an overflowed
      // distance (not ordinary) sends the query to the scaled search.
      Neighbor plain{0,std::numeric_limits<double>::infinity()};double offset[3];initial_offsets(v,offset);
      if(lattice_query(v)){search_nearest_plain<false>(root_,v,plain,offset);return plain;}
      if(search_nearest_plain(root_,v,plain,offset))return plain;
    }
    Candidate best{order_[0],stored_distance(0,v,plain_squared_distance(points_.data(),v))};double offset[3];initial_offsets(v,offset);
    search_nearest(root_,v,best,offset);
    return Neighbor{best.index,static_cast<double>(best.squared_distance)};
  }
  // Radius is an ordinary (unsquared) distance. Boundary points are included.
  // Results are sorted by distance then original index. The returned reference
  // stays valid until the workspace is reused or destroyed; buffers keep their
  // capacity, so repeated queries of similar size do not allocate.
  // Number of points within the (inclusive) radius, the size radius_into would
  // return, capped at `cap`: the search stops once `cap` points are found.
  template<typename Derived> std::size_t radius_count(const Eigen::MatrixBase<Derived>& q,double r,
      std::size_t cap=std::numeric_limits<std::size_t>::max()) const {
    const auto v=query(q);
    if(!std::isfinite(r)||r<0) throw std::invalid_argument("radius must be finite and nonnegative");
    if(empty()||cap==0)return 0;
    const auto r2=detail::scaled_square(r);
    if(r2.exponent==0&&lattice_query(v)){
      std::size_t count=0;double offset[3];initial_offsets(v,offset);
      count_radius_lattice(root_,v,r2.value,cap,count,offset);
      return std::min(count,cap);
    }
    QueryWorkspace workspace;return std::min(radius_into(q,r,workspace).size(),cap);
  }
  template<typename Derived> const std::vector<Neighbor>& radius_into(
      const Eigen::MatrixBase<Derived>& q,double r,QueryWorkspace& workspace) const {
    const auto v=query(q);
    if(!std::isfinite(r)||r<0) throw std::invalid_argument("radius must be finite and nonnegative");
    auto& candidates=workspace.candidates_;auto& out=workspace.results_;
    candidates.clear();out.clear();
    if(empty())return out;
    const auto r2=detail::scaled_square(r);double offset[3];
    if(r2.exponent==0){
      // Common case: every distance is ordinary, so results are written and
      // sorted directly as (double distance, original index).
      initial_offsets(v,offset);
      const bool done=lattice_query(v)?(search_radius_plain<false>(root_,v,r2,r2.value,out,offset),true)
                                      :search_radius_plain(root_,v,r2,plain_limit(r2),out,offset);
      if(done){
        sort_radius_results(out,r2.value,workspace);
        return out;
      }
      out.clear();
    }
    initial_offsets(v,offset);search_radius(root_,v,r2,candidates,offset);
    std::sort(candidates.begin(),candidates.end(),[](const auto&a,const auto&b){return detail::scaled_neighbor_less(a,b);});
    out.resize(candidates.size());
    for(std::size_t i=0;i<candidates.size();++i)out[i]={candidates[i].index,static_cast<double>(candidates[i].squared_distance)};
    return out;
  }
  template<typename Derived> std::vector<Neighbor> radius(const Eigen::MatrixBase<Derived>&q,double r) const {
    QueryWorkspace workspace;radius_into(q,r,workspace);return std::move(workspace.results_);
  }
  // Batch queries split the columns into one contiguous chunk per thread, each
  // with its own workspace. Results are identical for any thread count; a
  // worker exception is rethrown after all workers join.
  template<typename Derived> std::vector<std::vector<Neighbor>> batch_knn(const Eigen::MatrixBase<Derived>&q,std::size_t k,std::size_t threads=1)const {
    if(q.rows()!=3)throw std::invalid_argument("batch query must be 3 by N");
    std::vector<std::vector<Neighbor>> out(static_cast<std::size_t>(q.cols()));
    for_chunks(out.size(),threads,[&](std::size_t begin,std::size_t end){
      QueryWorkspace workspace;
      for(auto i=begin;i<end;++i){const auto& hits=knn_into(q.col(static_cast<Eigen::Index>(i)),k,workspace);out[i].assign(hits.begin(),hits.end());}
    });
    return out;
  }
  template<typename Derived> std::vector<std::vector<Neighbor>> batch_radius(const Eigen::MatrixBase<Derived>&q,double r,std::size_t threads=1)const {
    if(q.rows()!=3)throw std::invalid_argument("batch query must be 3 by N");
    if(!std::isfinite(r)||r<0)throw std::invalid_argument("radius must be finite and nonnegative");
    std::vector<std::vector<Neighbor>> out(static_cast<std::size_t>(q.cols()));
    for_chunks(out.size(),threads,[&](std::size_t begin,std::size_t end){
      QueryWorkspace workspace;
      for(auto i=begin;i<end;++i){const auto& hits=radius_into(q.col(static_cast<Eigen::Index>(i)),r,workspace);out[i].assign(hits.begin(),hits.end());}
    });
    return out;
  }
private:
  template<class Function> static void for_chunks(std::size_t count,std::size_t threads,Function fn) {
    if(threads==0)threads=std::max(1u,std::thread::hardware_concurrency());
    threads=std::max<std::size_t>(1,std::min(threads,count));
    parallel_for(threads,[&](std::size_t t){
      const auto begin=count*t/threads,end=count*(t+1)/threads;fn(begin,end);
    },threads);
  }
};
template<typename S> KDTree(const PointCloud<S>&)->KDTree<S>;
template<typename S> KDTree(const PointCloud<S>&,std::size_t)->KDTree<S>;
template<typename S> KDTree(const PointCloud<S>&,std::size_t,std::size_t)->KDTree<S>;
template<typename S> KDTree(const PointCloud<S>&,std::size_t,std::size_t,KDTreeSplitRule)->KDTree<S>;
} // namespace apexcloud
