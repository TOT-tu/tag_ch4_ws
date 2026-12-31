#include "tag_ch4_dynamic_filter/core.hpp"
#include <cassert>
#include <cmath>
#include <algorithm>
#ifdef NDEBUG
#error Assertions required
#endif
using namespace ch4;
Scan frame(int n,float range,int width=16) {
  Scan a;
  a.header.stamp.sec=n/20;
  a.header.stamp.nanosec=(n%20)*50000000;
  a.angle_min=-.8;a.angle_increment=.01;a.angle_max=.8;
  a.range_min=.05;a.range_max=10;
  a.ranges.assign(161,6.f);
  std::fill_n(a.ranges.begin()+30,width,range);
  return a;
}
int main(int argc,char **argv){
  assert(argc==2);
  std::string name=argv[1];
  Filter f(Mode::Full),other(Mode::NoMemory);
  auto apply=[](Filter &a,Scan b){return a.process(b,{0,0,0});};
  if(name=="forward_gap"){
    for(int i=0;i<4;i++)apply(f,frame(i,6));
    assert(std::isnan(apply(f,frame(12,2)).scan.ranges[35]));
    assert(std::isfinite(apply(f,frame(1,2)).scan.ranges[35]));
    Filter streak(Mode::Full),track(Mode::Full);
    for(int i:{0,1,10}) apply(streak,frame(i,6));
    assert(std::isfinite(apply(streak,frame(11,2)).scan.ranges[35]));
    // Receding surface confirmed by vacancy only, no prior free behind it.
    for(int i=0;i<=30;i++){
      auto s=frame(i==30?40:i,2.f+.03f*std::min(i,29));
      std::fill(s.ranges.begin(),s.ranges.begin()+30,INFINITY);
      std::fill(s.ranges.begin()+46,s.ranges.begin()+90,INFINITY);
      auto v=apply(track,s);
      assert(!v.fallback);
      if(i>=28) assert(std::isnan(v.scan.ranges[35])==(i!=30));
    }
    return 0;
  }
  if(name=="vacancy" || name=="occluded" || name=="unsupported"){
    // Receding patch with no previously seen background behind it.
    // Only its old range can be cleared, never the new, farther range.
    for(int i=0;i<28;i++){
      auto scan=frame(i,2.f+.03f*i);
      std::fill(scan.ranges.begin(),scan.ranges.begin()+30,name=="occluded"?1.f:INFINITY);
      std::fill(scan.ranges.begin()+46,scan.ranges.begin()+90,INFINITY);
      if(name=="unsupported"){
        // Lateral centroid shift along a constant-radius foreground wall.
        std::fill(scan.ranges.begin(),scan.ranges.begin()+90,INFINITY);
        std::fill_n(scan.ranges.begin()+15+i,16,2.f);
      }
      auto v=apply(f,scan);
      assert(!v.fallback);
      if(name=="forward_gap"){
    for(int i=0;i<4;i++)apply(f,frame(i,6));
    assert(std::isnan(apply(f,frame(12,2)).scan.ranges[35]));
    assert(std::isfinite(apply(f,frame(1,2)).scan.ranges[35]));
    Filter streak(Mode::Full),track(Mode::Full);
    for(int i:{0,1,10}) apply(streak,frame(i,6));
    assert(std::isfinite(apply(streak,frame(11,2)).scan.ranges[35]));
    // Receding surface confirmed by vacancy only, no prior free behind it.
    for(int i=0;i<=30;i++){
      auto s=frame(i==30?40:i,2.f+.03f*std::min(i,29));
      std::fill(s.ranges.begin(),s.ranges.begin()+30,INFINITY);
      std::fill(s.ranges.begin()+46,s.ranges.begin()+90,INFINITY);
      auto v=apply(track,s);
      assert(!v.fallback);
      if(i>=28) assert(std::isnan(v.scan.ranges[35])==(i!=30));
    }
    return 0;
  }
  if(name=="vacancy"){
        if(i>20) assert(std::isnan(v.scan.ranges[35]));
      } else assert(v.scan.ranges==scan.ranges);
    }
    return 0;
  }
  if(name=="ray_hit"){
    Filter ray(Mode::Ray);
    apply(ray,frame(0,6));
    auto s=frame(1,2);
    assert(std::isnan(apply(ray,s).scan.ranges[35]));
    for(int i=2;i<8;i++)assert(std::isfinite(apply(ray,frame(i,2)).scan.ranges[35]));
    return 0;
  }
  if(name=="kf_wall"){
    Filter kf(Mode::KF);
    for(int i=0;i<28;i++){
      auto s=frame(i,2.f+.03f*i,90);
      assert(apply(kf,s).scan.ranges==s.ranges);
    }
    return 0;
  }
  if(name=="first"){
    auto s=frame(0,2);
    for(int i=0;i<161;i+=2)s.ranges[i]=4;
    for(int i=0;i<6;i++){
      Filter first{Mode(i)};
      assert(apply(first,s).scan.ranges==s.ranges);
    }
    return 0;
  }
  if(name=="cylinder"){
    for(int i=0;i<40;i++){
      auto s=frame(i,6);
      float x=2, y=-.5f+.03f*(i-10);
      int hits=0;
      if(i>=10)for(int j=0;j<161;j++){
        float a=s.angle_min+j*s.angle_increment;
        float d=x*std::sin(a)-y*std::cos(a);
        if(std::abs(d)<.2){
          s.ranges[j]=x*std::cos(a)+y*std::sin(a)-std::sqrt(.04-d*d);
          hits++;
        }
      }
      auto result=apply(f,s);
      if(i>15){
        assert(hits>10 && !result.fallback);
        for(int j=0;j<161;j++)assert(std::isnan(result.scan.ranges[j])==(s.ranges[j]<5));
      }
    }
    return 0;
  }
  for(int i=0;i<10;i++) {
    auto s=frame(i,6);
    apply(f,s);apply(other,s);
  }
  if(name=="wall" || name=="long") {
    for(int i=10;i<35;i++){
      auto s=frame(i,2,name=="wall"?2:90);
      auto v=apply(f,s);
      assert(!v.fallback && v.scan.ranges==s.ranges);
    }
  } else if(name=="moving" || name=="dwell"){
    for(int i=10;i<=110;i++){
      auto s=frame(i,2+.03*std::min(20,i-10));
      auto v=apply(f,s),u=apply(other,s);
      assert(!v.fallback && std::isnan(v.scan.ranges[35]));
      if(i==110 && name=="dwell") assert(std::isfinite(u.scan.ranges[35]));
      if(i==30 && name=="moving") return 0;
    }
  } else if(name=="fallback"){
    auto s=frame(10,2,75);
    for(int i=45;i<105;i+=15)s.ranges[i]=INFINITY;
    auto v=apply(f,s);
    assert(v.fallback && v.scan.ranges==s.ranges);
    s=frame(11,2);std::fill(s.ranges.begin()+20,s.ranges.end(),INFINITY);
    assert(apply(f,s).fallback);
  } else {
    assert(name=="recovery");
    Filter ab(Mode::NoRecovery);
    for(int i=0;i<10;i++)apply(ab,frame(i,6));
    for(int i=10;i<22;i++){
      auto s=frame(i,2);
      auto v=apply(f,s),u=apply(ab,s);
      if(i>=19)assert(std::isfinite(v.scan.ranges[35]) && std::isnan(u.scan.ranges[35]));
    }
  }
}
