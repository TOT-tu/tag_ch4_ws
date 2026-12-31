#include "tag_ch4_dynamic_filter/core.hpp"
#include <laser_geometry/laser_geometry.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <opencv2/video/tracking.hpp>
#include <opencv2/imgproc.hpp>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace ch4 {
using P=cv::Point2f;
Mode parse(const std::string &name) {
  for(int i=0;i<6;i++) if(names[i]==name) return Mode(i);
  throw std::invalid_argument(name);
}
struct Cell {
  unsigned clear_at=0, hit_at=0, counted=0;
  int free_count=0, occupied=0;
  bool free=false;
};
struct Track {
  cv::KalmanFilter k{4,2};
  P anchor, prediction;
  int moving=0;
  int old_hit;
  unsigned born;
  double span;
  double expires=-1;
  bool used=false;
  Track(P p,int hit,unsigned frame,double width)
  :anchor(p),prediction(p),old_hit(hit),born(frame),span(width) {
    cv::setIdentity(k.measurementMatrix);
    cv::setIdentity(k.measurementNoiseCov,cv::Scalar(.0016));
    cv::setIdentity(k.processNoiseCov,cv::Scalar(.001));
    cv::setIdentity(k.errorCovPost,cv::Scalar(.5));
    k.statePost.at<float>(0)=p.x;
    k.statePost.at<float>(1)=p.y;
  }
  void predict(float dt) {
    used=false;
    k.transitionMatrix.at<float>(0,2)=k.transitionMatrix.at<float>(1,3)=dt;
    auto x=k.predict();
    prediction={x.at<float>(0),x.at<float>(1)};
  }
  bool update(P p,double t,Mode mode,bool spatial) {
    used=true;
    cv::Mat m=(cv::Mat_<float>(2,1)<<p.x,p.y);
    auto x=k.correct(m);
    bool fast=std::hypot(x.at<float>(2),x.at<float>(3))>.20;

    moving=fast ? moving+1 : 0;
    bool confirmed=moving>=3 && cv::norm(p-anchor)>=.10;
    if(mode==Mode::KF) return confirmed;
    // Expiry can only be extended by an independently corroborated motion.
    confirmed=confirmed && spatial;
    if(confirmed) expires=t+16;
    return confirmed || (mode!=Mode::NoMemory && t<expires);
  }
};
struct Filter::State {
  Mode mode;
  double res, last=-1;
  unsigned frame=0;
  // Fixed 64 m square centred at first observation. Fail open outside it.
  int side;
  P origin;
  std::vector<Cell> grid;
  laser_geometry::LaserProjection projector;
  std::vector<Track> tracks;
  explicit State(Mode m):mode(m),res(m==Mode::Ray?.05:.10),side(std::lround(64/res)),
      grid(m==Mode::KF?0:side*side) {}
  cv::Point pixel(P p) const {
    return {int(std::floor((p.x-origin.x)/res)),int(std::floor((p.y-origin.y)/res))};
  }
  int key(cv::Point p) const {
    return p.inside({0,0,side,side}) ? p.y*side+p.x : -1;
  }
  bool motion(P p,double t,int hit,double width,bool free_support,bool foreground,bool clipped) {
    // A split/merge must not inherit another object's dwell label.
    double best=std::min(.18, .075+1.2*(t-last));
    Track *match=nullptr;
    for(auto &tr:tracks) if(!tr.used) {
      if(std::abs(width-tr.span)>.15) continue;
      double d=cv::norm(p-tr.prediction);
      if(d<best){best=d;match=&tr;}
    }
    if(match) {
      match->span=width;
      bool vacated=false;
      if(mode!=Mode::KF && match->old_hit>=0) {
        // Require three successive, endpoint-protected traversals AFTER
        // the first measured surface hit (not the centroid inside it).
        const Cell &z=grid[match->old_hit];
        vacated=z.clear_at==frame && z.free_count>=3 && frame-match->born>=3;
      }
      // At a foreground cut the apparent centroid alone is unreliable.
      // A larger displacement is required for vacancy-only promotion.
      bool spatial=free_support || (vacated && (!foreground || cv::norm(p-match->anchor)>=.20));
      if(clipped) spatial=free_support && vacated;
      return match->update(p,t,mode,spatial);
    }
    tracks.emplace_back(p,hit,frame,width);
    tracks.back().used=true;
    return false;
  }
};
Filter::Filter(Mode m):s(std::make_unique<State>(m)) {}
Filter::~Filter()=default;

Output Filter::process(const Scan &in,Pose pose) {
  const double t=in.header.stamp.sec+1e-9*in.header.stamp.nanosec;
  if(s->last>=0 && t<=s->last) s=std::make_unique<State>(s->mode);
  else if(s->last>=0 && t-s->last>.25) {
    s->tracks.clear();
    s->frame+=2;  // Break streaks without losing previously verified free cells.
  }
  auto &a=*s;
  P base(pose.x,pose.y);
  if(!a.frame) a.origin=base-P(32,32);
  for(auto &tr:a.tracks) tr.predict(t-a.last);

  unsigned f=++a.frame;
  Output out{in};
  auto cell=a.pixel(base);
  if(a.key(cell)<0){out.fallback=true;a.tracks.clear();a.last=t;return out;}
  const bool ray=a.mode==Mode::Ray, kf=a.mode==Mode::KF;
  sensor_msgs::msg::PointCloud2 cloud;
  a.projector.projectLaser(in,cloud,in.range_max,laser_geometry::channel_option::Index);
  if(!cloud.width){a.last=t;out.fallback=true;a.tracks.clear();return out;}
  sensor_msgs::PointCloud2ConstIterator<float> x(cloud,"x"),y(cloud,"y");
  sensor_msgs::PointCloud2ConstIterator<int32_t> idx(cloud,"index");
  struct Beam {int i,key;P p; bool prior_free;};
  std::vector<Beam> beams;
  beams.reserve(cloud.width);
  float c=std::cos(pose.yaw),sn=std::sin(pose.yaw);
  for(unsigned j=0;j<cloud.width;++j,++x,++y,++idx) {
    P v(c*(*x)-sn*(*y),sn*(*x)+c*(*y));
    int k=a.key(a.pixel(base+v));
    beams.push_back({*idx,k,base+v,!kf && k>=0 && a.grid[k].free});
    if(!kf && k>=0) a.grid[k].hit_at=f;
  }
  // Accumulate at most one free observation per cell and scan. Never use masked rays.
  if(!kf) for(const auto &b:beams) {
    float range=in.ranges[b.i];
    if(range<=(ray?0:.20)) continue;
    P end=ray?b.p:b.p-(b.p-base)*(.20f/range);
    cv::LineIterator it(cv::Size(a.side,a.side),cell,a.pixel(end),8);
    for(int n=0;n<it.count-(ray?1:0);n++,++it) {
      Cell &z=a.grid[a.key(it.pos())];
      if(z.clear_at==f || z.hit_at==f) continue;
      z.free_count=z.clear_at+1==f?z.free_count+1:1;
      z.clear_at=f;
      if(ray || z.free_count>=3) z.free=true;
    }
  }
  size_t dropped=0;
  for(size_t l=0,h;l<beams.size();l=h) {
    h=l+1;
    while(h<beams.size() && beams[h].i==beams[h-1].i+1 &&
          cv::norm(beams[h].p-beams[h-1].p)<.12) ++h;
    P center{};
    cv::Point2f lo=beams[l].p,hi=lo;
    int votes=0;
    for(size_t j=l;j<h;j++) {
      const auto &b=beams[j];
      center+=b.p;
      lo.x=std::min(lo.x,b.p.x);lo.y=std::min(lo.y,b.p.y);
      hi.x=std::max(hi.x,b.p.x);hi.y=std::max(hi.y,b.p.y);
      if(b.prior_free) votes++;
    }
    double width=cv::norm(hi-lo);
    bool compact=h-l>=3 && width>=.12 && width<=.75;
    // Signed jump out of the cluster: positive = foreground silhouette,
    // negative = a nearer occluder clipping a background surface.
    auto jump=[&](int i,int step) {
      int j=i+step;
      if(j<0 || j>=int(in.ranges.size())) return 0;
      float d=in.ranges[j];
      if(!std::isfinite(d) || d<in.range_min || d>=in.range_max) return 0;
      float delta=d-in.ranges[i];
      return delta>.12f ? 1 : delta<-.12f ? -1 : 0;
    };
    int left=jump(beams[l].i,-1),right=jump(beams[h-1].i,1);
    bool clipped=left<0 || right<0;
    bool foreground=left>0 || right>0;
    bool support=votes*2>=int(h-l);
    bool moving=!ray && a.mode!=Mode::NoMotion && compact && (!kf || !clipped) &&
        a.motion(center*(1.f/(h-l)),t,beams[(l+h)/2].key,width,support,foreground,clipped);
    bool group=compact && support && !clipped;
    for(size_t j=l;j<h;j++) {
      const auto &b=beams[j];
      bool remove=moving;
      if(!kf && b.key>=0) {
        auto &z=a.grid[b.key];
        if(ray) z.free=false;  // Latest endpoint supersedes older free evidence.
        if(!ray && z.counted!=f) {
          z.occupied=(!moving && z.counted+1==f)?z.occupied+1:(!moving?1:0);
          z.counted=f;
          z.free_count=0;
          if(a.mode!=Mode::NoRecovery && z.occupied>=10) z.free=false;
        }
        remove|=ray?b.prior_free:group && (a.mode==Mode::NoRecovery || z.occupied<10);
      }
      if(remove){out.scan.ranges[b.i]=std::numeric_limits<float>::quiet_NaN();dropped++;}
    }
  }
  a.last=t;
  auto &tr=a.tracks;
  tr.erase(std::remove_if(tr.begin(),tr.end(),[](auto &v){return !v.used;}),tr.end());
  if(!ray && !kf && (beams.size()-dropped<30 || (beams.size()-dropped)*5<beams.size()*3)){
    out.scan=in;
    out.fallback=true;
  }
  return out;
}
}
