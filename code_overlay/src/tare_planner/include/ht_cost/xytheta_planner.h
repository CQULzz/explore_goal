#pragma once

#include "ht_cost/ht_cost_core.h"
#include <chrono>
#include <cstring>
#include <cstdint>
#include <limits>
#include <queue>
#include <type_traits>
#include <unordered_map>

namespace ht_cost_ns {

struct Pose2 {
  double x=0, y=0, yaw=0;
};

inline double wrapYaw(double yaw) {
  if (!std::isfinite(yaw))return std::numeric_limits<double>::quiet_NaN();
  yaw=std::remainder(yaw,2*kPi);
  if (yaw<=-kPi)yaw+=2*kPi;
  return yaw;
}

// Short-lived execution failures constrain motions, rather than marking a
// whole position or every possible heading impassable. A new observation can
// restore an edge after the cooldown; HT remains the authoritative hard gate.
struct ExecutionFailureMemory {
  struct Failure {Pose2 a,b;double expires;};
  std::vector<Failure> edges;
  void add(Pose2 a,Pose2 b,double now) {
    edges.erase(std::remove_if(edges.begin(),edges.end(),
      [&](const Failure& f){return f.expires<=now;}),edges.end());
    if (edges.size()>=32) edges.erase(edges.begin());
    edges.push_back({a,b,now+6});
  }
  bool permits(Pose2 a,Pose2 b,double now) const {
    const double dx=b.x-a.x,dy=b.y-a.y,l2=dx*dx+dy*dy;
    for (const auto& f:edges) {
      if (now>=f.expires || now<f.expires-6) continue;
      const double fx=f.b.x-f.a.x,fy=f.b.y-f.a.y;
      if ((l2>1e-8)!=(fx*fx+fy*fy>1e-8)) continue;
      const double x=(f.a.x+f.b.x)*.5,y=(f.a.y+f.b.y)*.5;
      const double t=l2>1e-8 ? std::clamp(((x-a.x)*dx+(y-a.y)*dy)/l2,0.,1.):0.;
      if (std::hypot(a.x+t*dx-x,a.y+t*dy-y)>.08) continue;
      if (std::abs(wrapYaw(a.yaw+wrapYaw(b.yaw-a.yaw)*.5-
                           f.a.yaw-wrapYaw(f.b.yaw-f.a.yaw)*.5))>kPi/8) continue;
      if (l2>1e-8 && std::abs(wrapYaw(std::atan2(dy,dx)-std::atan2(fy,fx)))>kPi/8) continue;
      return false;
    }
    return true;
  }
};

enum class XYThetaTermination { INVALID_INPUT, INVALID_START, REACHED, TIME_LIMIT, EXPANSION_LIMIT, EXHAUSTED };
inline const char* terminationName(XYThetaTermination value) {
  switch(value) {
    case XYThetaTermination::INVALID_INPUT:return "INVALID_INPUT";
    case XYThetaTermination::INVALID_START:return "INVALID_START";
    case XYThetaTermination::REACHED:return "REACHED";
    case XYThetaTermination::TIME_LIMIT:return "TIME_LIMIT";
    case XYThetaTermination::EXPANSION_LIMIT:return "EXPANSION_LIMIT";
    default:return "EXHAUSTED";
  }
}
struct XYThetaPlan {
  std::vector<Pose2> poses;
  double seconds=std::numeric_limits<double>::infinity();
  int expanded=0;
  int dominated_edges_pruned=0;
  bool reached=false;
  bool direct_connection=false;
  XYThetaTermination termination=XYThetaTermination::INVALID_INPUT;
};

struct XYThetaConfig {
  double cell=0.3;
  int headings=16;
  // Explicit motion angles are independent of the search-key resolution.
  // Empty retains the historical coupled controls for archived regressions.
  std::vector<double> turn_angles;
  double drive_step=0.4;
  double forward_speed=0.5;
  double reverse_speed=0.25;
  double max_yaw_rate=0.8;
  double goal_radius=0.4;
  double max_radius=7.0;
  int max_expansions=8000;
  double max_search_seconds=0.2;
  // The production HT caller enables checked spin/straight connections.
  // Keep archived graph-only queries reproducible unless explicitly enabled.
  bool try_direct_connection=false;
};

namespace lattice_detail {

// With a fixed control table the exact expansion pose and step offset
// determine both continuous endpoints and signed velocity. Direct connectors
// and terminal spins have no such address.
struct SampleAddress {
  Pose2 origin;
  size_t offset;
};

// The index is used only for the original best-g comparison. Continuous
// poses, including intermediate yaw, are never snapped to a bin.
class Search {
  struct Key {
    int x, y, h;
    bool operator==(Key k) const { return x == k.x && y == k.y && h == k.h; }
  };
  struct Hash {
    size_t operator()(Key k) const {
      return uint32_t(k.x) * 0x9e3779b1u ^ uint32_t(k.y) * 0xc2b2ae3du ^ uint32_t(k.h);
    }
  };
  struct Control {
    double v, omega, dt, cost;
    size_t offset, n;
  };
  // One increment per integration step, never a summed displacement.
  struct Step { double dx, dy, yaw; int heading; };
  const XYThetaConfig& cfg_;
  const Pose2 start_;
  const double yaw_step_;
  std::vector<Control> controls_;
  std::vector<Pose2> samples_;
  size_t stride_ = 0;
  std::unordered_map<uint64_t, std::vector<Step>> tables_;
  int radius_ = 0;
  std::vector<double> dense_;
  std::unordered_map<Key, double, Hash> sparse_;

  int heading(double yaw) const {
    const int h = static_cast<int>(std::llround(wrapYaw(yaw) / yaw_step_));
    return (h % cfg_.headings + cfg_.headings) % cfg_.headings;
  }
  Key key(Pose2 pose, int h) const {
    return {int(std::llround((pose.x - start_.x) / cfg_.cell)),
            int(std::llround((pose.y - start_.y) / cfg_.cell)), h};
  }
  double& cost(Key k) {
    if (!dense_.empty() && k.x >= -radius_ && k.x <= radius_ &&
        k.y >= -radius_ && k.y <= radius_) {
      const size_t cell = size_t(k.x + radius_) * (2 * radius_ + 1) + k.y + radius_;
      return dense_[cell * cfg_.headings + k.h];
    }
    return sparse_.try_emplace(k, std::numeric_limits<double>::infinity()).first->second;
  }

  const std::vector<Step>& increments(double initial) {
    uint64_t bits;
    static_assert(sizeof(bits) == sizeof(initial), "64-bit double required");
    std::memcpy(&bits, &initial, sizeof(bits));
    auto it = tables_.find(bits);
    if (it != tables_.end()) return it->second;
    // Limit memory for unusual configurations with many distinct angles.
    if ((tables_.size() + 1) * stride_ > 65536) tables_.clear();
    auto& steps = tables_[bits];
    steps.reserve(stride_);
    for (const auto& c : controls_) {
      double yaw = initial;
      const double dtheta = c.omega * c.dt;
      for (size_t i = 0; i < c.n; ++i) {
        double dx, dy;
        if (std::abs(c.omega) < 1e-9) {
          dx = c.v * c.dt * std::cos(yaw);
          dy = c.v * c.dt * std::sin(yaw);
        } else {
          dx = c.v / c.omega * (std::sin(yaw + dtheta) - std::sin(yaw));
          dy = -c.v / c.omega * (std::cos(yaw + dtheta) - std::cos(yaw));
        }
        yaw = wrapYaw(yaw + dtheta);
        steps.push_back({dx, dy, yaw, i + 1 == c.n ? heading(yaw) : 0});
      }
    }
    return steps;
  }

 public:
  struct State { Pose2 pose; std::vector<Pose2> edge; int parent; double g; };
  std::vector<State> states;

  Search(Pose2 start, const XYThetaConfig& cfg, const std::vector<double>& angles)
      : cfg_(cfg), start_(start), yaw_step_(2 * kPi / cfg.headings) {
    auto add = [&](double v, double omega, double duration) {
      if (std::abs(omega) > cfg.max_yaw_rate + 1e-9) return;
      const auto n = size_t(std::max(2., std::ceil(std::max(
          std::abs(v) * duration / 0.1, std::abs(omega) * duration / 0.12))));
      controls_.push_back({v, omega, duration / n, duration * (v < 0 ? 1.15 : 1.), stride_, n});
      stride_ += n;
      if (n > samples_.size()) samples_.resize(n);
    };
    const double forward = cfg.drive_step / cfg.forward_speed;
    const double reverse = cfg.drive_step / cfg.reverse_speed;
    for (size_t i = 0; i < angles.size(); ++i) {
      const double a = angles[i];
      add(0, cfg.max_yaw_rate, a / cfg.max_yaw_rate);
      add(0, -cfg.max_yaw_rate, a / cfg.max_yaw_rate);
      if (!i) add(cfg.forward_speed, 0, forward);
      add(cfg.forward_speed, a / forward, forward);
      add(cfg.forward_speed, -a / forward, forward);
      if (!i) add(-cfg.reverse_speed, 0, reverse);
      add(-cfg.reverse_speed, a / reverse, reverse);
      add(-cfg.reverse_speed, -a / reverse, reverse);
    }
    const double r = std::ceil(cfg.max_radius / cfg.cell);
    const double count = (2 * r + 1) * (2 * r + 1) * cfg.headings;
    if (count <= 262144) {
      radius_ = int(r);
      dense_.assign(size_t(count), std::numeric_limits<double>::infinity());
    }
    cost(key(start, heading(start.yaw))) = 0;
    states.push_back({start, {}, -1, 0});
  }

  bool stale(Pose2 pose, double g) { return g > cost(key(pose, heading(pose.yaw))) + 1e-9; }

  template<class Valid, class Enqueue>
  void expand(int index, double goal_cost, XYThetaPlan& out, Valid& valid, Enqueue enqueue) {
    // Copy just these scalars. Appending states may reallocate the vector.
    const Pose2 current = states[index].pose;
    const double g = states[index].g;
    const auto& steps = increments(current.yaw);
    for (const auto& c : controls_) {
      const double candidate = g + c.cost;
      if (candidate >= goal_cost - 1e-9) continue;
      Pose2 pose = current;
      bool feasible = true;
      for (size_t i = 0; i < c.n; ++i) {
        const auto& step = steps[c.offset + i];
        pose = {pose.x + step.dx, pose.y + step.dy, step.yaw};
        const double x = pose.x - start_.x, y = pose.y - start_.y;
        // Clearly interior samples need no square root. At the boundary
        // use the original hypot comparison, including exact equality.
        if (x*x + y*y >= cfg_.max_radius * cfg_.max_radius * (1. - 1e-12) &&
            std::hypot(x, y) > cfg_.max_radius) { feasible = false; break; }
        samples_[i] = pose;
      }
      if (!feasible) continue;
      double& best = cost(key(pose, steps[c.offset + c.n - 1].heading));
      if (candidate >= best - 1e-9) { ++out.dominated_edges_pruned; continue; }
      Pose2 previous = current;
      for (size_t i = 0; i < c.n; ++i) {
        if constexpr (std::is_invocable_r_v<bool, Valid&, Pose2, Pose2, double, const SampleAddress*>) {
          const SampleAddress address{current, c.offset + i};
          feasible = valid(previous, samples_[i], c.v, &address);
        } else {
          feasible = valid(previous, samples_[i], c.v);
        }
        if (!feasible) break;
        previous = samples_[i];
      }
      if (!feasible) continue;
      best = candidate;
      const int next = static_cast<int>(states.size());
      states.push_back({pose, {samples_.begin(), samples_.begin() + c.n}, index, candidate});
      enqueue(pose, candidate, next);
    }
  }
};

}  // namespace lattice_detail

// Hybrid A*: the key is discrete (x,y,theta), while each stored state and
// primitive trajectory remain continuous. Constant(v,omega), including v=0
// spin, is differential-drive kinematics; acceleration transitions are not
// represented in these states. The follower limits and checks actual commands.
template<class Valid>
XYThetaPlan planXYTheta(Pose2 start,Point goal,const XYThetaConfig& cfg,Valid valid) {
  XYThetaPlan out;
  for(double v:{cfg.cell,cfg.drive_step,cfg.forward_speed,cfg.reverse_speed,
                cfg.max_yaw_rate,cfg.goal_radius,cfg.max_radius,cfg.max_search_seconds})
    if(!std::isfinite(v) || v<=0)return out;
  if (!std::isfinite(start.x) || !std::isfinite(start.y) || !std::isfinite(start.yaw) ||
      !std::isfinite(goal.x) || !std::isfinite(goal.y) || cfg.cell<=0 ||
      cfg.headings<8 || cfg.drive_step<=0 || cfg.forward_speed<=0 ||
      cfg.reverse_speed<=0 || cfg.max_yaw_rate<=0 || cfg.max_expansions<=0)
    return out;
  start.yaw=wrapYaw(start.yaw);
  if (!valid(start,start,0)) {out.termination=XYThetaTermination::INVALID_START;return out;}
  const double yaw_step=2*kPi/cfg.headings;
  const auto turn_angles=cfg.turn_angles.empty() ? std::vector<double>{yaw_step}:cfg.turn_angles;
  for (double angle:turn_angles)
    if (!std::isfinite(angle) || angle<=0 || angle>kPi/2) return out;
  out.termination=XYThetaTermination::EXHAUSTED;
  const auto deadline=std::chrono::steady_clock::now()+
      std::chrono::duration<double>(cfg.max_search_seconds);
  const double direct_distance=std::hypot(goal.x-start.x,goal.y-start.y);
  if (cfg.try_direct_connection && std::isfinite(direct_distance) &&
      direct_distance<=cfg.max_radius && direct_distance<.05*std::numeric_limits<int>::max()) {
    const double distance=direct_distance;
    if (distance<=cfg.goal_radius) {
      out.poses={start};out.seconds=0;out.reached=true;
      out.direct_connection=true;out.termination=XYThetaTermination::REACHED;return out;
    }
    struct Connection {double heading,rotation,seconds;bool reverse;};
    std::array<Connection,2> connections;
    const double bearing=std::atan2(goal.y-start.y,goal.x-start.x);
    for (int i=0;i<2;++i) {
      const bool reverse=i!=0;
      const double heading=wrapYaw(bearing+(reverse?kPi:0));
      const double rotation=wrapYaw(heading-start.yaw);
      connections[i]={heading,rotation,std::abs(rotation)/cfg.max_yaw_rate+
        distance/(reverse?cfg.reverse_speed:cfg.forward_speed)*(reverse?1.15:1.0),reverse};
    }
    if (connections[1].seconds<connections[0].seconds) std::swap(connections[0],connections[1]);
    // These are actual differential-drive motions: spin at bounded yaw rate,
    // then translate along the body axis (forward or reverse). Every segment
    // uses the caller's unchanged HT, geometry and failure-memory predicate.
    for (const auto& connection:connections) {
      Pose2 previous=start;
      std::vector<Pose2> poses{start};
      bool feasible=true,timed_out=false;
      auto append=[&](Pose2 next,double v) {
        if (std::chrono::steady_clock::now()>deadline) {
          timed_out=true;return false;
        }
        if (std::hypot(next.x-start.x,next.y-start.y)>cfg.max_radius ||
            !valid(previous,next,v)) return false;
        poses.push_back(next);previous=next;return true;
      };
      const int turns=static_cast<int>(std::ceil(std::abs(connection.rotation)/.05));
      for (int i=1;i<=turns && feasible;++i) {
        Pose2 next=start;next.yaw=wrapYaw(start.yaw+connection.rotation*i/turns);
        feasible=append(next,0);
      }
      const int steps=std::max(1,static_cast<int>(std::ceil(distance/.05)));
      for (int i=1;i<=steps && feasible;++i) {
        Pose2 next{start.x+(goal.x-start.x)*i/steps,
                   start.y+(goal.y-start.y)*i/steps,connection.heading};
        feasible=append(next,connection.reverse?-cfg.reverse_speed:cfg.forward_speed);
      }
      if (feasible) {
        out.poses=std::move(poses);out.seconds=connection.seconds;out.reached=true;
        out.direct_connection=true;out.termination=XYThetaTermination::REACHED;return out;
      }
      if (timed_out) {out.termination=XYThetaTermination::TIME_LIMIT;return out;}
    }
  }
  lattice_detail::Search search(start, cfg, turn_angles);
  auto& states = search.states;
  using QueueItem=std::pair<double,int>;
  std::priority_queue<QueueItem,std::vector<QueueItem>,std::greater<QueueItem>> open;
  auto heuristic=[&](Pose2 p) {return std::hypot(goal.x-p.x,goal.y-p.y)/cfg.forward_speed;};
  open.emplace(heuristic(start),0);
  while (!open.empty() && out.expanded<cfg.max_expansions) {
    if ((out.expanded&31)==0 && std::chrono::steady_clock::now()>deadline) {
      out.termination=XYThetaTermination::TIME_LIMIT;break;
    }
    const int index=open.top().second;open.pop();
    const Pose2 current_pose = states[index].pose;
    const double current_g = states[index].g;
    if (search.stale(current_pose, current_g)) continue;
    ++out.expanded;
    if (std::hypot(goal.x-current_pose.x,goal.y-current_pose.y)<=cfg.goal_radius) {
      std::vector<int> chain;
      for (int i=index;i>=0;i=states[i].parent) chain.push_back(i);
      std::reverse(chain.begin(),chain.end());
      out.poses.push_back(start);
      for (size_t i=1;i<chain.size();++i)
        out.poses.insert(out.poses.end(),states[chain[i]].edge.begin(),states[chain[i]].edge.end());
      out.seconds=current_g;out.reached=true;out.termination=XYThetaTermination::REACHED;return out;
    }
    search.expand(index, std::numeric_limits<double>::infinity(), out, valid,
                  [&](Pose2 pose, double candidate, int next) {
                    open.emplace(candidate + heuristic(pose), next);
                  });
  }
  if (out.termination!=XYThetaTermination::TIME_LIMIT && !open.empty() && out.expanded>=cfg.max_expansions)
    out.termination=XYThetaTermination::EXPANSION_LIMIT;
  return out;
}
}  // namespace ht_cost_ns
