#include "tag_ch4_dynamic_filter/core.hpp"
#include <openssl/evp.h>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <nlohmann/json.hpp>
#include <yaml-cpp/yaml.h>
#include <chrono>
#include <fstream>
#include <filesystem>
#include <iostream>
#include <map>
#include <cstring>

namespace fs=std::filesystem;
using Json=nlohmann::json;
using namespace ch4;
using Ns=int64_t;
using Track=std::map<Ns,Pose>;
using Event=std::map<Ns,char>;

void check(bool ok,const char *what){
  if(!ok) throw std::runtime_error(what);
}
template<class F> void each(fs::path path,F fn){
  std::ifstream in(path);
  check(in.good(),"input");
  for(std::string line;std::getline(in,line);)
    if(!line.empty() && (line[0]=='{' || line[0]=='[')) fn(Json::parse(line));
  check(in.eof(),"read");
}
bool at(const Track &track,Ns t,Ns max_gap,Pose &out){
  auto b=track.lower_bound(t);
  if(b==track.end())return false;
  if(b->first==t){out=b->second;return true;}
  if(b==track.begin())return false;
  auto a=std::prev(b);
  if(b->first-a->first>max_gap)return false;
  double f=double(t-a->first)/(b->first-a->first);
  Pose p=a->second,q=b->second;
  out={p.x+f*(q.x-p.x),p.y+f*(q.y-p.y),p.yaw+f*std::remainder(q.yaw-p.yaw,2*M_PI)};
  return true;
}
Scan decode(const Json &line){
  Scan s;
  Ns t=line.at(0);
  s.header.stamp.sec=t/1000000000;
  s.header.stamp.nanosec=t%1000000000;
  s.header.frame_id="scan_link";
  s.angle_min=line.at(1);s.angle_increment=line.at(2);
  s.range_min=.05;s.range_max=10;
  std::string raw=line.at(3);
  std::vector<unsigned char> bytes(raw.size());
  check(EVP_DecodeBlock(bytes.data(),reinterpret_cast<const unsigned char*>(raw.data()),raw.size())==2880,"720 rays");
  s.ranges.resize(720);
  std::memcpy(s.ranges.data(),bytes.data(),2880);
  s.angle_max=s.angle_min+719*s.angle_increment;
  return s;
}
struct Reference{
  cv::Mat distance;
  double x,y,res;
  explicit Reference(fs::path yaml){
    auto meta=YAML::LoadFile(yaml);
    x=meta["origin"][0].as<double>();y=meta["origin"][1].as<double>();
    res=meta["resolution"].as<double>();
    check(meta["origin"][2].as<double>()==0,"rotated grid");
    auto grid=cv::imread((yaml.parent_path()/meta["image"].as<std::string>()).string(),0);
    check(!grid.empty(),"PGM");
    cv::flip(grid,grid,0);
    cv::distanceTransform(grid!=0,distance,cv::DIST_L2,cv::DIST_MASK_PRECISE);
  }
  bool wall(double u,double v) const {
    int i=std::floor((u-x)/res),j=std::floor((v-y)/res);
    return i>=0 && j>=0 && i<distance.cols && j<distance.rows && distance.at<float>(j,i)*res<=.10;
  }
};
struct Truth {
  Track robot,body[2];
  Event events[2];
  explicit Truth(fs::path ep){
    each(ep/"truth.jsonl",[&](const Json &v){
      int i=0;
      for(auto name:{"mogi_bot","ch4_aisle","ch4_cross"}){
        const auto &p=v.at(1).at(name);
        (i?body[i-1]:robot)[v.at(0).get<Ns>()]={p[0],p[1],p[3]};
        i++;
      }
    });
    each(ep/"motion.log",[&](const Json &v){
      std::string name=v.at("event");
      auto &log=events[v.at("body")=="aisle"?0:1];
      log[std::llround(v.at("sim_s").get<double>()*1e9)]=name=="DWELL"?'D':name=="YIELD"?'Y':'M';
    });
  }
  std::string labels(const Reference &ref,Ns t,const Scan &s){
    Pose p,b[2];char phase[2];
    check(at(robot,t,60000000,p),"world coverage");
    for(int j=0;j<2;j++){
      check(at(body[j],t,60000000,b[j]),"body");
      auto it=events[j].upper_bound(t);
      char state=it==events[j].begin()?'P':std::prev(it)->second;
      Pose l,r;
      bool moving=at(body[j],t-30000000,60000000,l) && at(body[j],t+30000000,60000000,r)
        && std::hypot(l.x-r.x,l.y-r.y)>.006;
      phase[j]=state=='D'?'D':moving?'M':state=='Y'?'Y':'P';
    }
    std::string tags(s.ranges.size(),'I');
    for(size_t i=0;i<tags.size();i++){
      float d=s.ranges[i];
      if(!std::isfinite(d)||d<s.range_min||d>=s.range_max)continue;
      double a=p.yaw+s.angle_min+i*double(s.angle_increment),c=cos(a),sn=sin(a);
      bool wall=ref.wall(p.x+c*d,p.y+sn*d);
      double best=1e6;int id=-1;
      for(int j=0;j<2;j++){
        double x=b[j].x-p.x,y=b[j].y-p.y;
        double along=x*c+y*sn,off=x*sn-y*c;
        if(along<=0||std::abs(off)>.20)continue;
        double z=along-std::sqrt(std::max(0.,.04-off*off));
        if(z<best){id=j;best=z;}
      }
      tags[i]=id>=0 && std::abs(best-d)<=.07 ? (wall?'U':phase[id])
               : wall && d<best-.07?'S':'U';
    }
    return tags;
  }
};
int main(int argc,char **argv){
  check(argc==4,"replay EPISODE MAP_YAML OUT");
  cv::setNumThreads(1);
  fs::path ep=argv[1],out=argv[3];
  Reference ref(argv[2]);Truth truth(ep);Track tf;
  each(ep/"tf.jsonl",[&](const Json &v){
    const auto &p=v.at("map_base");
    tf[v.at("tf_ns").get<Ns>()]={p[0],p[1],p[2]};
  });
  check(fs::create_directory(out),"output already exists");
  std::ofstream frames(out/"frames.csv"),masks(out/"beams.csv");
  frames<<"stamp,method,us,fallback,dynamic,moving,dwell,static,removed_dyn,removed_mov,removed_dwell,removed_static,unknown,removed_unknown,invalid\n";
  masks<<"stamp,label";
  std::vector<std::unique_ptr<Filter>> filters;
  for(auto &name:names){
    filters.push_back(std::make_unique<Filter>(parse(name)));
    masks<<','<<name;
  }
  masks<<'\n';
  int count=0,skip=0;
  Ns last=0;
  each(ep/"scan.jsonl",[&](const Json &v){
    Ns t=v.at(0);
    check(t>last,"non-increasing scan");last=t;
    Scan s=decode(v);Pose pose;
    auto tags=truth.labels(ref,t,s);
    masks<<t<<','<<tags;
    if(!at(tf,t,250000000,pose)){
      skip++;masks<<",NA,NA,NA,NA,NA,NA\n";return;
    }
    count++;
    std::string bits[6];
    for(int a=0;a<6;a++){
      int j=(a+count)%6;
      auto start=std::chrono::steady_clock::now();
      auto result=filters[j]->process(s,pose);
      double us=std::chrono::duration<double,std::micro>(std::chrono::steady_clock::now()-start).count();
      int n[11]={};
      for(size_t i=0;i<tags.size();i++){
        bool drop=std::isfinite(s.ranges[i])&&std::isnan(result.scan.ranges[i]);
        bits[j]+=drop?'1':'0';
        char k=tags[i];
        if(k=='I'){n[10]++;continue;}
        if(k=='U'){n[8]++;n[9]+=drop;continue;}
        if(k=='S'){n[3]++;n[7]+=drop;continue;}
        n[0]++;n[4]+=drop;
        if(k=='M'){n[1]++;n[5]+=drop;}
        if(k=='D'){n[2]++;n[6]+=drop;}
      }
      frames<<t<<','<<names[j]<<','<<us<<','<<result.fallback;
      for(int x:n)frames<<','<<x;
      frames<<'\n';
    }
    for(auto &b:bits)masks<<','<<b;
    masks<<'\n';
  });
  frames.flush();masks.flush();
  check(count && frames.good() && masks.good(),"evidence");
  std::cout<<ep<<" matched="<<count<<" no_tf="<<skip<<std::endl;
}
