// Read-only M3/M4 ablation, no publishers or controller. Native binary frame format from dump.inc.
#include "ht_cost/xytheta_next_station.h"
#include <fstream>
#include <sstream>
#include <iostream>
#include <map>
#include <set>
#include <iomanip>
#include <filesystem>
#include <cassert>
using namespace ht_cost_ns;
using namespace std;
constexpr int n=241,N=n*n;
using Ids=set<int>;
template<class T> void readarray(ifstream& in,vector<T>& a){a.resize(N);if(!in.read((char*)a.data(),N*sizeof(T)))throw runtime_error("short grid");}
void readvec(istringstream& s,vector<int>& v){int m;s>>m;v.resize(m);for(auto& a:v)s>>a;}
struct Result{Ids ids;int timeout=0;map<int,string> reasons;};
string show(const Ids& ids){string s;for(auto a:ids)s+=(s.empty()?"":"|")+to_string(a);return s.empty()?"-":s;}
int main(int argc,char** argv){
 if(argc<3)return 1;
 ifstream in(argv[1]);assert(in);
 Pose2 p;Map m;m.rows=m.cols=n;KnownVisibilityMap v;v.rows=v.cols=n;
 HtGateParams gate; SparseGraphConfig cfg; cfg.planner.max_search_seconds=1.5;
 if(getenv("R1_SEC"))cfg.planner.max_search_seconds=atof(getenv("R1_SEC"));
 if(getenv("R1_EXP"))cfg.planner.max_expansions=atoi(getenv("R1_EXP"));
 M4VisibilityConfig vis;vis.max_sensor_range_m=7.5;
 map<int,CandidateInput> q;map<int,Pose2> b;
 Ids orig,accepted,verified;vector<int> k; string line;double actual_cx=0,actual_cy=0;
 while(getline(in,line)){
   istringstream f(line);string tag;f>>tag;
   if(tag=="F"){
     double stamp;int sel,t,r,g;f>>stamp>>m.stamp>>m.resolution>>m.center_x>>m.center_y>>sel>>t>>r>>g>>p.x>>p.y>>p.yaw;
     actual_cx=m.center_x;actual_cy=m.center_y;
   }
   if(tag=="Q"){int id; f>>id;auto& c=q[id];c.viewpoint_id=id;f>>c.position.x>>c.position.y>>c.position.z;readvec(f,c.covered_ground_cells);readvec(f,c.covered_frontier_cells);}
   if(tag=="A"){int id,ok,missing;f>>id>>ok>>missing;if(ok)verified.insert(id);}
   if(tag=="K"){double val;int j,s;f>>j>>val>>s;vector<int> a,b;readvec(f,a);readvec(f,b);orig.insert(a.begin(),a.end());int id;while(f>>id)k.push_back(id);}
   if(tag=="B"){int id,cluster,ok;f>>id>>cluster>>ok;if(!ok)continue;string y;for(int j=0;j<10;j++)f>>y; auto& a=b[id];f>>a.x>>a.y>>a.yaw;assert(f);if(cluster>=0)accepted.insert(id);}
 }
 ifstream bin(argv[2],ios::binary);assert(bin);
 if(argc>=5){m.center_x=stod(argv[3]);m.center_y=stod(argv[4]);}
 v.center_x=m.center_x;v.center_y=m.center_y;v.resolution=m.resolution;
 for(auto& pr:m.probabilities)readarray(bin,pr);
 readarray(bin,m.valid);readarray(bin,m.physical_valid);readarray(bin,v.known_obstacle);readarray(bin,v.observed_ground);readarray(bin,v.known_elevation_m);
 v.known_obstacle_top_m.assign(N,NAN);assert(m.wellFormed()&&v.wellFormed());
 prepareMapFootprints(m,v.known_obstacle);
 vector<CandidateInput> Q;for(auto& kv:q)Q.push_back(kv.second);
 map<pair<Ids,bool>,Result> results;
 auto plan=[&](Ids added,bool ablate=false)->Result{
   auto key=make_pair(added,ablate); if(results.count(key))return results.at(key);
   Map local;const Map* view=&m;
   auto gt=gate;gt.max_direction_score_ablation=ablate;
   if(!added.empty()){
    MissingCluster missing;for(int j:added){double x,y;v.cellCenter(j/n,j%n,x,y);missing.cells.push_back({j/n,j%n,x,y});}
    auto opt=vis.unlock;opt.max_direction_score_ablation=ablate;
    local=buildCounterfactualMapForCluster(m,v.known_obstacle,missing,gate,opt); view=&local;
   }
   XYThetaSparseGraph graph;graph.evaluateCandidatesFromAnchor(p,{p.yaw},Q,view,gt,1,cfg);
   Result r;r.timeout=graph.metrics().search_timeout_count;
   for(auto& o:graph.audits()){if(o.round_trip_feasible)r.ids.insert(o.viewpoint_id);r.reasons[o.viewpoint_id]=o.summary_reason;}
   results[key]=r;return r;
 };
 Ids full;
 for(int a:k){double x=actual_cx+(120-a/n)*m.resolution,y=actual_cy+(120-a%n)*m.resolution;int r,c;if(v.worldToCell(x,y,r,c))full.insert(r*n+c);}
 auto base=plan({},argc>=5 && getenv("R2_MAX")!=nullptr);cout<<"BASE "<<show(base.ids)<<" "<<base.timeout<<" "<<show(orig)<<" "<<show(verified)<<" "<<full.size()<<"\n";
 for(auto& kv:base.reasons)cout<<"R "<<kv.first<<" "<<kv.second<<"\n";
 if(argc>=5){
    if(argc>=6){ifstream tr(argv[5]);while(getline(tr,line)){istringstream l(line);string t;l>>t;if(t!="TR")continue;int id,leg;l>>id>>leg;Pose2 a,prev;int count=0,bad=0;while(l>>a.x>>a.y>>a.yaw){if(!count)prev=a;if(evaluateMotionSupport(&m,gate,prev,a)!=Support::KNOWN)bad++;count++;prev=a;}cout<<"M "<<id<<" "<<leg<<" "<<count<<" "<<bad<<"\n";}}
    return 0;
 }
 auto all=plan(full);auto iso=plan({},true);auto alliso=plan(full,true);
 auto diff=[](Ids a,Ids rem){for(auto j:rem)a.erase(j);return a;};
 auto gains=[&](Ids a,int c){
   set<int64_t> tokens;for(int j:a)for(auto t:m4_detail::candidateGainTokens(q.at(j)))tokens.insert(t);
   if(q.count(c))for(auto t:m4_detail::candidateGainTokens(q.at(c)))tokens.erase(t);
   return tokens.size();
 };
 cout<<"ALL "<<show(diff(all.ids,base.ids))<<" "<<all.timeout<<" "<<show(iso.ids)<<" "<<show(diff(alliso.ids,iso.ids))<<" "<<iso.timeout+alliso.timeout<<"\n";
 // Optional retrospective estimate with empirically observed K cells.
 if(const char* file=getenv("R2_MASKS")){
   ifstream mask(file);assert(mask);
   while(getline(mask,line)){
     istringstream fields(line);int id,j;string label;Ids added;
     fields>>id>>label;assert(fields&&b.count(id));
     while(fields>>j){assert(full.count(j));added.insert(j);}
     auto part=plan(added),apart=plan(added,true);
     auto real=diff(part.ids,base.ids),ab=diff(apart.ids,iso.ids);
     cout<<"ORACLE "<<id<<" "<<label<<" "<<added.size()<<" "<<gains(diff(all.ids,base.ids),id)
         <<" "<<gains(real,id)<<" "<<gains(ab,id)<<" "<<show(real)<<" "<<show(ab)
         <<" "<<part.timeout<<" "<<apart.timeout<<"\n";
   }
   return 0;
 }
 b[-1]=p;
 for(auto& kv:b){
  int id=kv.first;auto pose=kv.second;
  Ids sub;int rr,cc;
  if(v.worldToCell(pose.x,pose.y,rr,cc)&&v.observed_ground[rr*n+cc]){
   for(int j:full){
    double x,y;v.cellCenter(j/n,j%n,x,y); GridCell g{j/n,j%n,x,y};
    if(m4_vis_detail::isMissingCellVisibleFromPose(v,pose,v.known_elevation_m[rr*n+cc],rr,cc,g,vis))sub.insert(j);
   }
  }
  auto partial=plan(sub);auto apart=plan(sub,true);
  auto more=diff(partial.ids,base.ids), moreiso=diff(apart.ids,iso.ids);
  cout<<"V "<<id<<" "<<full.size()<<" "<<sub.size()<<" "<<gains(diff(all.ids,base.ids),id)<<" "<<gains(more,id)<<" "<<gains(moreiso,id)<<" "<<show(more)<<" "<<show(moreiso)<<" "<<partial.timeout<<" "<<apart.timeout<<" "<<show(sub)<<"\n";
 }
}
