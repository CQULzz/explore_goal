#pragma once

#include "ht_cost/directed_graph.h"
#include "ht_cost/heading_reserve.h"
#include "ht_cost/ht_motion_diagnostics.h"
#include "ht_cost/xytheta_planner.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <queue>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace ht_cost_ns {

enum class EdgeStatus {
  KNOWN_FEASIBLE,
  KNOWN_BLOCKED,
  INSUFFICIENT_OBSERVATION,
  SEARCH_TIMEOUT,
  MAP_INVALID
};

inline const char* edgeStatusName(EdgeStatus status) {
  switch (status) {
    case EdgeStatus::KNOWN_FEASIBLE: return "KNOWN_FEASIBLE";
    case EdgeStatus::KNOWN_BLOCKED: return "KNOWN_BLOCKED";
    case EdgeStatus::INSUFFICIENT_OBSERVATION: return "INSUFFICIENT_OBSERVATION";
    case EdgeStatus::SEARCH_TIMEOUT: return "SEARCH_TIMEOUT";
    default: return "MAP_INVALID";
  }
}

enum class MotionDirection {
  IN_PLACE_TURN,
  FORWARD_ONLY,
  REVERSE_ONLY,
  MIXED
};

inline const char* motionDirectionName(MotionDirection dir) {
  switch (dir) {
    case MotionDirection::IN_PLACE_TURN: return "IN_PLACE_TURN";
    case MotionDirection::FORWARD_ONLY: return "FORWARD_ONLY";
    case MotionDirection::REVERSE_ONLY: return "REVERSE_ONLY";
    default: return "MIXED";
  }
}

enum class ReturnMode {
  NONE,
  REVERSE_RETRACE,
  TURN_AND_RETURN,
  DETOUR_RETURN
};

inline const char* returnModeName(ReturnMode mode) {
  switch (mode) {
    case ReturnMode::NONE: return "NONE";
    case ReturnMode::REVERSE_RETRACE: return "REVERSE_RETRACE";
    case ReturnMode::TURN_AND_RETURN: return "TURN_AND_RETURN";
    default: return "DETOUR_RETURN";
  }
}

enum class NodeRole {
  ANCHOR_P,
  HISTORY_ANCHOR,
  CANDIDATE_VIEWPOINT,
  SUPPLEMENT_SAMPLE,
  TRANSIT_WAYPOINT
};

struct SparseNode {
  int id = -1;
  int viewpoint_id = -1;
  NodeRole role = NodeRole::CANDIDATE_VIEWPOINT;
  Pose2 pose{};
  std::vector<double> compatible_yaws;
};

struct SparseEdge {
  int id = -1;
  int from_node = -1;
  int to_node = -1;
  Pose2 start_pose{};
  Pose2 end_pose{};
  Point goal_xy{};
  std::vector<double> target_yaws;
  double goal_radius = 0;
  MotionDirection direction = MotionDirection::FORWARD_ONLY;
  std::vector<Pose2> trajectory;
  std::vector<int> segment_gears;
  double duration_sec = std::numeric_limits<double>::infinity();
  double path_length_m = 0.0;
  std::vector<int> traversed_cells;
  std::vector<GridCell> missing_cells;
  EdgeStatus status = EdgeStatus::MAP_INVALID;
  SupportDiagnosis diagnosis;
  double map_stamp = -1.0;
  uint64_t map_version = 0;
};

struct CandidateInput {
  int viewpoint_id = -1;
  Point position{};
  double direct_gain_cells = 0.0;
  std::vector<int> covered_ground_cells;
  std::vector<int> covered_frontier_cells;
  bool is_supplement_candidate = false;
  int target_missing_cluster_id = -1;
  double visible_missing_ratio = 0.0;
};

struct CandidateRouteAudit {
  int viewpoint_id = -1;
  Point target_position{};
  int arrival_node_id = -1;
  int outbound_edge_id = -1;
  int return_edge_id = -1;
  EdgeStatus outbound_status = EdgeStatus::MAP_INVALID;
  EdgeStatus return_status = EdgeStatus::MAP_INVALID;
  ReturnMode return_mode = ReturnMode::NONE;
  Pose2 arrival_pose{};
  Pose2 return_terminal_pose{};
  double outbound_seconds = std::numeric_limits<double>::infinity();
  double return_seconds = std::numeric_limits<double>::infinity();
  bool round_trip_feasible = false;
  bool deferred_by_missing_observation = false;
  bool resolvable_for_m4 = false;
  std::vector<GridCell> blocking_missing_cells;
  std::string summary_reason;
};

struct GraphAuditMetrics {
  int total_candidates = 0;
  int outbound_feasible_count = 0;
  int round_trip_feasible_count = 0;
  int filtered_by_return_check_count = 0;
  int deferred_insufficient_obs_count = 0;
  int resolvable_m4_target_count = 0;
  int known_blocked_count = 0;
  int search_timeout_count = 0;
  int time_limit_count = 0;
  int expansion_limit_count = 0;
  int map_invalid_count = 0;
};

struct GlobalReturnReport {
  bool checked = false;
  bool local_return_to_p_ok = false;
  bool history_p_to_start_ok = false;
  bool full_return_to_start_ok = false;
  int verified_history_hops = 0;
  int total_history_hops = 0;
  double total_return_seconds = std::numeric_limits<double>::infinity();
  std::string failure_reason;
};

struct PreExecutionCheckResult {
  bool ok = false;
  EdgeStatus prefix_status = EdgeStatus::MAP_INVALID;
  EdgeStatus return_status = EdgeStatus::MAP_INVALID;
  ReturnMode return_mode = ReturnMode::NONE;
  std::vector<Pose2> verified_prefix;
  std::vector<Pose2> verified_prefix_return;
  std::vector<Pose2> verified_return;
  std::string reason;
};

// Optional, caller-owned one-step trace. No logging in the sampling loop.
struct SearchMeasurement {
  int from, to;
  const char* pass;
  XYThetaTermination termination;
  int expanded;
  size_t checks;
  double ms;
  size_t hits;
};

struct StepTrace {
  std::vector<SearchMeasurement> searches;
  double m3_ms = 0, m4_ms = 0, m5_ms = 0;
};

using SearchDeadline = std::chrono::time_point<std::chrono::steady_clock, std::chrono::duration<double>>;

struct SparseGraphConfig {
  StepTrace* trace = nullptr;
  // Set only on the local copy used for a bounded decision.
  SearchDeadline deadline = SearchDeadline::max();
  bool bounded() const { return deadline != SearchDeadline::max(); }
  bool expired() const { return bounded() && std::chrono::steady_clock::now() >= deadline; }

  SearchDeadline share(size_t remaining) const {
    if (!bounded() || remaining <= 1) return deadline;
    const auto now = std::chrono::steady_clock::now();
    if (now >= deadline) return deadline;
    return now + (deadline - now) / double(remaining);
  }

  XYThetaConfig queryConfig() const {
    auto query = planner;
    if (bounded()) query.max_search_seconds = std::min(
        planner.max_search_seconds, std::chrono::duration<double>(deadline - std::chrono::steady_clock::now()).count());
    return query;
  }

  XYThetaConfig planner{};
  double return_pos_radius = 0.35;
  double return_yaw_tolerance = 0.15;
  double heading_reserve_margin = 0.0;
  double detour_deviation_m = 0.65;
  // Per Decision D6, formal M3 routes and anchor P promotion strictly require
  // real LiDAR-measured Support::KNOWN ground by default (never promoting
  // unmeasured 60s StartupPrior cells into permanent retreat anchors).
  bool allow_active_startup_prior = false;

  SparseGraphConfig() {
    planner.cell = 0.3;
    planner.headings = 32;
    planner.turn_angles = {kPi / 16.0, kPi / 8.0};
    planner.drive_step = 0.4;
    planner.forward_speed = 0.5;
    planner.reverse_speed = 0.25;
    planner.max_yaw_rate = 0.8;
    planner.goal_radius = 0.35;
    planner.max_radius = 7.0;
    planner.max_expansions = 8000;
    planner.max_search_seconds = 0.2;
    planner.try_direct_connection = true;
  }
};

using CollisionPredicate = std::function<bool(Pose2, double)>;

namespace sparse_detail {

// Necessary condition only. Every continuous XYtheta route projects onto an
// 8-connected chain of cells. Ignore headings, dynamics and search radius here:
// connectivity never grants permission, but disconnection proves a search
// cannot succeed. The outer ring lets the relaxed test go around the window.
inline bool mayConnectXY(const Map& m, size_t start, Point goal, double radius,
                         bool relax_unknown, const SparseGraphConfig& cfg) {
  // Running out of time can never prove disconnection.
  if (cfg.expired()) return true;
  const double dx = goal.x - m.center_x, dy = goal.y - m.center_y;
  const double co = std::cos(m.yaw), si = std::sin(m.yaw);
  const double gr = 0.5 * m.rows - (co * dx + si * dy) / m.resolution;
  const double gc = 0.5 * m.cols - (co * dy - si * dx) / m.resolution;
  const double reach = radius / m.resolution;
  if (gr < 0 || gr >= m.rows || gc < 0 || gc >= m.cols) return true;
  const int stride = m.cols + 2;
  std::vector<unsigned char> seen(static_cast<size_t>(m.rows + 2) * stride);
  std::queue<std::pair<int, int>> frontier;
  auto enqueue = [&](int r, int c) {
    if (r < -1 || r > m.rows || c < -1 || c > m.cols) return;
    auto& mark = seen[static_cast<size_t>(r + 1) * stride + c + 1];
    if (mark) return;
    mark = 1;
    if (r < 0 || r == m.rows || c < 0 || c == m.cols) {
      if (!relax_unknown) return;
    } else {
      const size_t i = static_cast<size_t>(r) * m.cols + c;
      if (m.blocked_footprint[0][i]) return;
      if (!relax_unknown && (!m.valid[i] || m.unknown_footprint[i])) return;
    }
    frontier.emplace(r, c);
  };
  enqueue(static_cast<int>(start / m.cols), static_cast<int>(start % m.cols));
  size_t visited = 0;
  while (!frontier.empty()) {
    if ((++visited & 127) == 0 && cfg.expired()) return true;
    const auto [r, c] = frontier.front();
    frontier.pop();
    // Include every cell whose closed square intersects the goal disk.
    const double dr = std::max(0., std::abs(r + .5 - gr) - .5);
    const double dc = std::max(0., std::abs(c + .5 - gc) - .5);
    if (dr * dr + dc * dc <= reach * reach + 1e-9) return true;
    for (int y = r - 1; y <= r + 1; ++y)
      for (int x = c - 1; x <= c + 1; ++x) enqueue(y, x);
  }
  return false;
}

inline int segmentGear(Pose2 a, Pose2 b) {
  const double dx = b.x - a.x, dy = b.y - a.y;
  if (std::hypot(dx, dy) < 1e-4) return 0;
  return (dx * std::cos(a.yaw) + dy * std::sin(a.yaw)) >= 0.0 ? 1 : -1;
}

inline double segmentSpeed(Pose2 a, Pose2 b, const XYThetaConfig& cfg) {
  const int gear = segmentGear(a, b);
  return gear > 0 ? cfg.forward_speed : (gear < 0 ? -cfg.reverse_speed : 0.);
}

// The planner's objective includes a reverse preference penalty. Report the
// physical duration of its sampled constant-(v,omega) controls separately.
inline double trajectorySeconds(const std::vector<Pose2>& poses, const XYThetaConfig& cfg) {
  double seconds = 0.;
  for (size_t i = 1; i < poses.size(); ++i) {
    const auto a = poses[i - 1], b = poses[i];
    const double speed = std::abs(segmentSpeed(a, b, cfg));
    const double half = std::abs(wrapYaw(b.yaw - a.yaw)) / 2;
    if (speed == 0.) {
      seconds += 2 * half / cfg.max_yaw_rate;
    } else {
      const double chord = std::hypot(a.x - b.x, a.y - b.y);
      seconds += chord * (half > 1e-9 ? half / std::sin(half) : 1.) / speed;
    }
  }
  return seconds;
}

inline void classifyMotionProfile(const std::vector<Pose2>& poses,
                                  MotionDirection& dir,
                                  std::vector<int>& gears,
                                  double& length_m) {
  gears.clear();
  length_m = 0.0;
  bool has_fwd = false, has_rev = false, has_turn = false;
  for (size_t i = 1; i < poses.size(); ++i) {
    const int g = segmentGear(poses[i - 1], poses[i]);
    gears.push_back(g);
    length_m += std::hypot(poses[i].x - poses[i - 1].x, poses[i].y - poses[i - 1].y);
    if (g > 0) has_fwd = true;
    else if (g < 0) has_rev = true;
    else if (std::abs(wrapYaw(poses[i].yaw - poses[i - 1].yaw)) > 1e-6) has_turn = true;
  }
  if (has_fwd && has_rev) dir = MotionDirection::MIXED;
  else if (has_rev) dir = MotionDirection::REVERSE_ONLY;
  else if (has_fwd) dir = MotionDirection::FORWARD_ONLY;
  else dir = has_turn ? MotionDirection::IN_PLACE_TURN : MotionDirection::FORWARD_ONLY;
}

inline double maxPolylineDeviation(const std::vector<Pose2>& candidate,
                                   const std::vector<Pose2>& reference) {
  if (candidate.empty() || reference.empty()) return 0.0;
  double max_dev = 0.0;
  for (const auto& p : candidate) {
    double best = std::numeric_limits<double>::infinity();
    for (const auto& q : reference) {
      best = std::min(best, std::hypot(p.x - q.x, p.y - q.y));
    }
    max_dev = std::max(max_dev, best);
  }
  return max_dev;
}

inline ReturnMode classifyReturnMode(const std::vector<Pose2>& outbound,
                                     const std::vector<Pose2>& ret_poses,
                                     double detour_deviation_m) {
  if (ret_poses.size() < 2) return ReturnMode::REVERSE_RETRACE;
  MotionDirection dir = MotionDirection::FORWARD_ONLY;
  std::vector<int> gears;
  double len = 0.0;
  classifyMotionProfile(ret_poses, dir, gears, len);
  const double dev = maxPolylineDeviation(ret_poses, outbound);
  if (dev > detour_deviation_m) {
    return ReturnMode::DETOUR_RETURN;
  }
  bool any_fwd = false;
  for (int g : gears) {
    if (g > 0) {
      any_fwd = true;
      break;
    }
  }
  if (!any_fwd) {
    return ReturnMode::REVERSE_RETRACE;
  }
  return ReturnMode::TURN_AND_RETURN;
}

inline bool yawCompatible(double yaw,
                          const std::vector<double>& compatible_yaws,
                          double yaw_tolerance) {
  if (compatible_yaws.empty()) return true;
  for (double target : compatible_yaws) {
    if (std::abs(wrapYaw(yaw - target)) <= yaw_tolerance + 1e-9) {
      return true;
    }
  }
  return false;
}

template <class Valid>
bool tryCheckedSpinToCompatibleYaw(Pose2 from,
                                   const std::vector<double>& compatible_yaws,
                                   double yaw_tolerance,
                                   double max_yaw_rate,
                                   Valid& valid,
                                   std::vector<Pose2>& spin_poses,
                                   double& spin_seconds) {
  spin_poses.clear();
  spin_seconds = 0.0;
  if (yawCompatible(from.yaw, compatible_yaws, yaw_tolerance)) {
    return true;
  }
  double best_time = std::numeric_limits<double>::infinity();
  std::vector<Pose2> best_samples;
  for (double target : compatible_yaws) {
    const double delta = wrapYaw(target - from.yaw);
    // Try both shortest-arc spin and opposite-way spin in case one side has a
    // blocked intermediate heading channel while the other 270 deg sweep is clear!
    const double candidates[2] = {
        delta,
        delta >= 0.0 ? (delta - 2.0 * kPi) : (delta + 2.0 * kPi)};
    for (double rot : candidates) {
      const double duration = std::abs(rot) / max_yaw_rate;
      if (duration >= best_time - 1e-9) continue;
      const int steps = std::max(1, static_cast<int>(std::ceil(std::abs(rot) / 0.05)));
      Pose2 prev = from;
      std::vector<Pose2> samples;
      samples.reserve(static_cast<size_t>(steps));
      bool ok = true;
      for (int i = 1; i <= steps; ++i) {
        Pose2 next = from;
        next.yaw = wrapYaw(from.yaw + rot * static_cast<double>(i) / steps);
        if (!valid(prev, next, 0.0)) {
          ok = false;
          break;
        }
        samples.push_back(next);
        prev = next;
      }
      if (ok && yawCompatible(prev.yaw, compatible_yaws, yaw_tolerance)) {
        best_time = duration;
        best_samples = std::move(samples);
      }
    }
  }
  if (!std::isfinite(best_time)) return false;
  spin_poses = std::move(best_samples);
  spin_seconds = best_time;
  return true;
}

// Pose-aware extension of planXYTheta: when compatible_yaws is non-empty,
// reaching (goal.x, goal.y) within pos_radius ALSO requires arriving at (or
// spinning via valid intermediate headings into) one of compatible_yaws.
template <class Valid>
XYThetaPlan planXYThetaToPose(Pose2 start,
                              Point goal,
                              const std::vector<double>& compatible_yaws,
                              double pos_radius,
                              double yaw_tolerance,
                              const XYThetaConfig& base_cfg,
                              Valid valid) {
  XYThetaConfig cfg = base_cfg;
  cfg.goal_radius = pos_radius;
  if (compatible_yaws.empty()) {
    return planXYTheta(start, goal, cfg, valid);
  }
  XYThetaPlan out;
  for (double v : {cfg.cell, cfg.drive_step, cfg.forward_speed, cfg.reverse_speed,
                   cfg.max_yaw_rate, cfg.goal_radius, cfg.max_radius,
                   cfg.max_search_seconds, yaw_tolerance}) {
    if (!std::isfinite(v) || v <= 0.0) return out;
  }
  if (!std::isfinite(start.x) || !std::isfinite(start.y) || !std::isfinite(start.yaw) ||
      !std::isfinite(goal.x) || !std::isfinite(goal.y) || cfg.headings < 8 ||
      cfg.max_expansions <= 0) {
    return out;
  }
  start.yaw = wrapYaw(start.yaw);
  if (!valid(start, start, 0.0)) {
    out.termination = XYThetaTermination::INVALID_START;
    return out;
  }
  const double yaw_step = 2.0 * kPi / cfg.headings;
  const auto turn_angles =
      cfg.turn_angles.empty() ? std::vector<double>{yaw_step} : cfg.turn_angles;
  for (double angle : turn_angles) {
    if (!std::isfinite(angle) || angle <= 0.0 || angle > kPi / 2.0) return out;
  }
  out.termination = XYThetaTermination::EXHAUSTED;
  const auto deadline = std::chrono::steady_clock::now() +
                        std::chrono::duration<double>(cfg.max_search_seconds);

  double best_goal_cost = std::numeric_limits<double>::infinity();
  std::vector<Pose2> best_goal_poses;
  bool best_direct = false;

  const double direct_distance = std::hypot(goal.x - start.x, goal.y - start.y);
  if (cfg.try_direct_connection && std::isfinite(direct_distance) &&
      direct_distance <= cfg.max_radius) {
    if (direct_distance <= cfg.goal_radius) {
      std::vector<Pose2> spin_poses;
      double spin_sec = 0.0;
      if (tryCheckedSpinToCompatibleYaw(start, compatible_yaws, yaw_tolerance,
                                        cfg.max_yaw_rate, valid, spin_poses, spin_sec)) {
        out.poses = {start};
        out.poses.insert(out.poses.end(), spin_poses.begin(), spin_poses.end());
        out.seconds = spin_sec;
        out.reached = true;
        out.direct_connection = true;
        out.termination = XYThetaTermination::REACHED;
        return out;
      }
    } else {
      struct Connection {
        double heading;
        double rotation;
        double seconds;
        bool reverse;
      };
      std::array<Connection, 2> connections;
      const double bearing = std::atan2(goal.y - start.y, goal.x - start.x);
      for (int i = 0; i < 2; ++i) {
        const bool reverse = (i != 0);
        const double heading = wrapYaw(bearing + (reverse ? kPi : 0.0));
        const double rotation = wrapYaw(heading - start.yaw);
        connections[i] = {
            heading,
            rotation,
            std::abs(rotation) / cfg.max_yaw_rate +
                direct_distance / (reverse ? cfg.reverse_speed : cfg.forward_speed) *
                    (reverse ? 1.15 : 1.0),
            reverse};
      }
      if (connections[1].seconds < connections[0].seconds) {
        std::swap(connections[0], connections[1]);
      }
      for (const auto& conn : connections) {
        Pose2 previous = start;
        std::vector<Pose2> poses{start};
        bool feasible = true, timed_out = false;
        auto append = [&](Pose2 next, double v) {
          if (std::chrono::steady_clock::now() > deadline) {
            timed_out = true;
            return false;
          }
          if (std::hypot(next.x - start.x, next.y - start.y) > cfg.max_radius ||
              !valid(previous, next, v)) {
            return false;
          }
          poses.push_back(next);
          previous = next;
          return true;
        };
        const int turns = static_cast<int>(std::ceil(std::abs(conn.rotation) / 0.05));
        for (int i = 1; i <= turns && feasible; ++i) {
          Pose2 next = start;
          next.yaw = wrapYaw(start.yaw + conn.rotation * i / turns);
          feasible = append(next, 0.0);
        }
        const int steps = std::max(1, static_cast<int>(std::ceil(direct_distance / 0.05)));
        for (int i = 1; i <= steps && feasible; ++i) {
          Pose2 next{
              start.x + (goal.x - start.x) * i / steps,
              start.y + (goal.y - start.y) * i / steps,
              conn.heading};
          feasible = append(next, conn.reverse ? -cfg.reverse_speed : cfg.forward_speed);
        }
        if (timed_out) {
          out.termination = XYThetaTermination::TIME_LIMIT;
          return out;
        }
        if (feasible) {
          std::vector<Pose2> spin_poses;
          double spin_sec = 0.0;
          if (tryCheckedSpinToCompatibleYaw(poses.back(), compatible_yaws, yaw_tolerance,
                                            cfg.max_yaw_rate, valid, spin_poses, spin_sec)) {
            const double total_sec = conn.seconds + spin_sec;
            if (total_sec < best_goal_cost) {
              poses.insert(poses.end(), spin_poses.begin(), spin_poses.end());
              best_goal_cost = total_sec;
              best_goal_poses = std::move(poses);
              best_direct = true;
            }
          }
        }
      }
      // Retain a very slow direct reverse as a verified fallback while
      // allowing a cheaper forward route around a heading restriction.
      if (best_goal_cost <= direct_distance / cfg.forward_speed + 2 * kPi / cfg.max_yaw_rate) {
        out.poses = std::move(best_goal_poses);
        out.seconds = best_goal_cost;
        out.reached = true;
        out.direct_connection = best_direct;
        out.termination = XYThetaTermination::REACHED;
        return out;
      }
    }
  }

  lattice_detail::Search search(start, cfg, turn_angles);
  auto& states = search.states;
  using QueueItem = std::pair<double, int>;
  std::priority_queue<QueueItem, std::vector<QueueItem>, std::greater<QueueItem>> open;
  auto heuristic = [&](Pose2 p) {
    const double d = std::max(0.0, std::hypot(goal.x - p.x, goal.y - p.y) - cfg.goal_radius);
    return d / cfg.forward_speed;
  };
  open.emplace(heuristic(start), 0);

  while (!open.empty() && out.expanded < cfg.max_expansions) {
    if ((out.expanded & 31) == 0 && std::chrono::steady_clock::now() > deadline) {
      if (!std::isfinite(best_goal_cost)) {
        out.termination = XYThetaTermination::TIME_LIMIT;
      }
      break;
    }
    const auto top = open.top();
    if (top.first >= best_goal_cost - 1e-9) {
      break;
    }
    const int index = top.second;
    open.pop();
    const Pose2 current_pose = states[index].pose;
    const double current_g = states[index].g;
    if (search.stale(current_pose, current_g)) continue;
    ++out.expanded;

    if (std::hypot(goal.x - current_pose.x, goal.y - current_pose.y) <= cfg.goal_radius) {
      std::vector<Pose2> spin_poses;
      double spin_sec = 0.0;
      if (tryCheckedSpinToCompatibleYaw(current_pose, compatible_yaws, yaw_tolerance,
                                        cfg.max_yaw_rate, valid, spin_poses, spin_sec)) {
        const double total_cost = current_g + spin_sec;
        if (total_cost < best_goal_cost) {
          std::vector<int> chain;
          for (int i = index; i >= 0; i = states[i].parent) chain.push_back(i);
          std::reverse(chain.begin(), chain.end());
          std::vector<Pose2> full{start};
          for (size_t i = 1; i < chain.size(); ++i) {
            full.insert(full.end(), states[chain[i]].edge.begin(), states[chain[i]].edge.end());
          }
          full.insert(full.end(), spin_poses.begin(), spin_poses.end());
          best_goal_cost = total_cost;
          best_goal_poses = std::move(full);
          best_direct = false;
        }
        if (spin_sec <= 1e-9) {
          break;
        }
      }
    }

    search.expand(index, best_goal_cost, out, valid,
                  [&](Pose2 pose, double candidate, int next) {
                    open.emplace(candidate + heuristic(pose), next);
                  });
  }

  if (std::isfinite(best_goal_cost)) {
    out.poses = std::move(best_goal_poses);
    out.seconds = best_goal_cost;
    out.reached = true;
    out.direct_connection = best_direct;
    out.termination = XYThetaTermination::REACHED;
    return out;
  }
  if (out.termination != XYThetaTermination::TIME_LIMIT &&
      !open.empty() && out.expanded >= cfg.max_expansions) {
    out.termination = XYThetaTermination::EXPANSION_LIMIT;
  }
  return out;
}

// The angular reserve is part of edge feasibility even when the nominal
// channel stays unchanged. Reuse the construction rule on cached edges.
inline bool hasHeadingReserve(Pose2 start, Pose2 prev, Pose2 next, const Map* map,
                              const HtGateParams& gate, const SparseGraphConfig& cfg) {
  return cfg.heading_reserve_margin <= 0.0 || successorHeadingReserve(
      start, prev, next, cfg.heading_reserve_margin, [&](Pose2 p) {
        const Support support = evaluatePoseSupport(map, gate, p.x, p.y, p.yaw);
        return support == Support::KNOWN ||
               (support == Support::STARTUP_PRIOR && cfg.allow_active_startup_prior);
      });
}

// Per-batch, read-only probes only. No map, traversal permission, candidate
// reachability, collision callback or failure-memory result is memoized.
// All callers share one immutable HT snapshot, gate and control table.
class ProbeCache {
  using Origin = std::array<uint64_t, 3>;
  struct Hash {
    size_t operator()(const Origin& key) const {
      uint64_t h = key[0] * 0x9e3779b185ebca87ULL + key[1];
      h = (h ^ (h >> 32)) * 0xc2b2ae3d27d4eb4fULL + key[2];
      return h ^ (h >> 32);
    }
  };
  using Row = std::array<unsigned char, 96>;
  std::unordered_map<Origin, Row, Hash> rows_;
  Origin last_{};
  Row* current_ = nullptr;

  unsigned char* entry(const lattice_detail::SampleAddress* sample) {
    if (!sample || sample->offset >= Row{}.size()) return nullptr;
    Origin origin;
    std::memcpy(&origin[0], &sample->origin.x, sizeof(double));
    std::memcpy(&origin[1], &sample->origin.y, sizeof(double));
    std::memcpy(&origin[2], &sample->origin.yaw, sizeof(double));
    if (!current_ || origin != last_) {
      if (rows_.size() >= 24576) {
        const auto found = rows_.find(origin);
        if (found == rows_.end()) return nullptr;
        current_ = &found->second;
      } else {
        current_ = &rows_[origin];
      }
      last_ = origin;
    }
    return &(*current_)[sample->offset];
  }

 public:
  size_t hits = 0;
  ProbeCache() = default;
  ProbeCache(const ProbeCache&) = delete;
  ProbeCache& operator=(const ProbeCache&) = delete;

  bool permits(const Map* map, const HtGateParams& gate, Pose2 a, Pose2 b,
               const lattice_detail::SampleAddress* sample, bool window) {
    auto* slot = entry(sample);
    constexpr unsigned char outside = 128;
    Support raw;
    bool crossed = false;
    if (slot && *slot) {
      ++hits;
      raw = static_cast<Support>((*slot & ~outside) - 1);
      crossed = (*slot & outside) != 0;
    } else {
      // Only a successful diagnostic trajectory needs sorted cell evidence.
      SupportDiagnosis d;
      raw = detail::motionSupportCore<false>(map, gate, a, b, window || slot ? &d : nullptr);
      crossed = d.outside_window;
      if (slot) *slot = (static_cast<unsigned char>(raw) + 1) | (crossed ? outside : 0);
    }
    return (!window || !crossed) &&
           (raw == Support::KNOWN || raw == Support::STARTUP_PRIOR || raw == Support::UNKNOWN);
  }
};

}  // namespace sparse_detail

class XYThetaSparseGraph {
 public:
  void clear() {
    nodes_.clear();
    edges_.clear();
    audits_.clear();
    transit_waypoints_.clear();
    transit_targets_.clear();
    transit_yaws_.clear();
    metrics_ = {};
  }

  int addNode(Pose2 pose,
              NodeRole role,
              int viewpoint_id = -1,
              std::vector<double> compatible_yaws = {}) {
    SparseNode node;
    node.id = static_cast<int>(nodes_.size());
    node.viewpoint_id = viewpoint_id;
    node.role = role;
    node.pose = {pose.x, pose.y, wrapYaw(pose.yaw)};
    if (compatible_yaws.empty() &&
        (role == NodeRole::ANCHOR_P || role == NodeRole::HISTORY_ANCHOR)) {
      node.compatible_yaws.push_back(node.pose.yaw);
    } else {
      for (double y : compatible_yaws) node.compatible_yaws.push_back(wrapYaw(y));
    }
    nodes_.push_back(std::move(node));
    return static_cast<int>(nodes_.size() - 1);
  }

  // Plan and diagnose a single directed XYtheta edge from start_pose to goal_xy
  // (with optional compatible target yaws). Never uses straight-line distance
  // as a substitute for actual trajectory verification.
  SparseEdge buildAndVerifyEdge(int from_node,
                                int to_node,
                                Pose2 start_pose,
                                Point goal_xy,
                                const std::vector<double>& target_compatible_yaws,
                                double goal_pos_radius,
                                const Map* map,
                                const HtGateParams& gate_params,
                                uint64_t map_version,
                                const SparseGraphConfig& cfg,
                                const CollisionPredicate& collision_fn = {},
                                const ExecutionFailureMemory* failures = nullptr,
                                double now_sec = 0.0) {
    sparse_detail::ProbeCache cache;
    return buildEdge(cache, from_node, to_node, start_pose, goal_xy, target_compatible_yaws,
                     goal_pos_radius, map, gate_params, map_version, cfg, collision_fn, failures, now_sec);
  }

 private:
  using Address = lattice_detail::SampleAddress;

  template<class Valid>
  XYThetaPlan query(const SparseEdge& edge, const SparseGraphConfig& cfg,
                    sparse_detail::ProbeCache& cache, const char* pass, Valid valid) {
    using Clock = std::chrono::steady_clock;
    const auto started = cfg.trace ? Clock::now() : Clock::time_point{};
    size_t checks = 0;
    const size_t before = cache.hits;
    XYThetaPlan plan;
    if (!cfg.expired()) {
      plan = sparse_detail::planXYThetaToPose(
          edge.start_pose, edge.goal_xy, edge.target_yaws, edge.goal_radius,
          cfg.return_yaw_tolerance, cfg.queryConfig(),
          [&](Pose2 p, Pose2 q, double v, const Address* sample = nullptr) {
            if (cfg.trace) ++checks;
            return valid(p, q, v, sample);
          });
    }
    // Covers expiry inside callbacks, a direct connector, a terminal spin
    // or an empty open set, even before the next periodic time check.
    if (cfg.expired()) {
      plan.reached = false;
      plan.poses.clear();
      plan.termination = XYThetaTermination::TIME_LIMIT;
    }
    if (cfg.trace) {
      auto viewpoint = [&](int i) {
        return i >= 0 && size_t(i) < nodes_.size() ? nodes_[i].viewpoint_id : -1;
      };
      cfg.trace->searches.push_back({viewpoint(edge.from_node), viewpoint(edge.to_node), pass,
          plan.termination, plan.expanded, checks,
          std::chrono::duration<double, std::milli>(Clock::now() - started).count(), cache.hits - before});
    }
    return plan;
  }

  SparseEdge buildEdge(sparse_detail::ProbeCache& cache, int from_node, int to_node,
                       Pose2 start_pose, Point goal_xy, const std::vector<double>& target_compatible_yaws,
                       double goal_pos_radius, const Map* map, const HtGateParams& gate_params,
                       uint64_t map_version, const SparseGraphConfig& cfg,
                       const CollisionPredicate& collision_fn, const ExecutionFailureMemory* failures,
                       double now_sec, std::vector<int>* pending = nullptr) {
    SparseEdge edge;
    edge.id = static_cast<int>(edges_.size());
    edge.from_node = from_node;
    edge.to_node = to_node;
    edge.start_pose = start_pose;
    edge.end_pose = start_pose;
    edge.goal_xy = goal_xy;
    edge.target_yaws = target_compatible_yaws;
    edge.goal_radius = goal_pos_radius;
    edge.map_stamp = map ? map->stamp : -1.0;
    edge.map_version = map_version;

    if (!gate_params.enabled || !gate_params.ready || !detail::preparedMap(map)) {
      edge.status = EdgeStatus::MAP_INVALID;
      edge.diagnosis.raw_support = Support::FAULT;
      edge.diagnosis.permitted = false;
      edge.diagnosis.map_fault = true;
      edge.diagnosis.fault_reason = detail::mapFaultReason(gate_params);
      edge.diagnosis.primary_missing_kind = MissingSupportKind::MAP_FAULT;
      edges_.push_back(edge);
      return edge;
    }

    auto strictPermits = [&](Support s) {
      if (s == Support::KNOWN) return true;
      if (s == Support::STARTUP_PRIOR && cfg.allow_active_startup_prior) return true;
      return false;
    };

    auto strictValid = [&](Pose2 prev, Pose2 next, double v, const Address*) {
      if (collision_fn && collision_fn(next, v)) return false;
      if (failures && !failures->permits(prev, next, now_sec)) return false;
      const Support s = evaluateMotionSupport(map, gate_params, prev, next);
      if (!strictPermits(s)) return false;
      return sparse_detail::hasHeadingReserve(start_pose, prev, next, map, gate_params, cfg);
    };

    // Pass 1: Search strictly over already-verified terrain (automatically finds
    // any verified alternative detour before declaring blockage or occlusion).
    // The configuration-mode inflated obstacle mask is common to all eight
    // headings. Do not use this shortcut for legacy point scores or priors.
    size_t start_cell = 0;
    int channel = 0;
    const bool disconnected = gate_params.configuration_scores &&
        !cfg.allow_active_startup_prior && std::isfinite(goal_xy.x) && std::isfinite(goal_xy.y) &&
        goal_pos_radius > 0 && map->cellAndChannel(start_pose.x, start_pose.y, start_pose.yaw,
                                                 start_cell, channel) &&
        evaluatePoseSupport(map, gate_params, start_pose.x, start_pose.y, start_pose.yaw) == Support::KNOWN &&
        !sparse_detail::mayConnectXY(*map, start_cell, goal_xy, goal_pos_radius, false, cfg);
    XYThetaPlan strict_plan;
    if (disconnected) {
      if (!sparse_detail::mayConnectXY(*map, start_cell, goal_xy, goal_pos_radius, true, cfg) &&
          !cfg.expired()) {
        edge.status = EdgeStatus::KNOWN_BLOCKED;
        edge.diagnosis.raw_support = Support::BLOCKED;
        edge.diagnosis.blocked_obstacle = true;
        edge.diagnosis.permitted = false;
        edges_.push_back(edge);
        return edge;
      }
      strict_plan.termination = XYThetaTermination::EXHAUSTED;
    } else {
      strict_plan = query(edge, cfg, cache, "strict", strictValid);
    }

    if (strict_plan.reached && !strict_plan.poses.empty()) {
      edge.status = EdgeStatus::KNOWN_FEASIBLE;
      edge.trajectory = strict_plan.poses;
      edge.end_pose = strict_plan.poses.back();
      edge.duration_sec = sparse_detail::trajectorySeconds(edge.trajectory, cfg.planner);
      sparse_detail::classifyMotionProfile(
          edge.trajectory, edge.direction, edge.segment_gears, edge.path_length_m);
      edge.diagnosis = diagnoseTrajectorySupport(map, gate_params, edge.trajectory);
      edge.traversed_cells = edge.diagnosis.traversed_cells;
      edges_.push_back(edge);
      return edge;
    }

    if (strict_plan.termination == XYThetaTermination::TIME_LIMIT ||
        strict_plan.termination == XYThetaTermination::EXPANSION_LIMIT) {
      edge.status = EdgeStatus::SEARCH_TIMEOUT;
      edge.diagnosis = diagnoseMotionSupport(map, gate_params, start_pose, start_pose);
      edge.diagnosis.fault_reason = terminationName(strict_plan.termination);
      edges_.push_back(edge);
      return edge;
    }

    if (strict_plan.termination == XYThetaTermination::INVALID_START) {
      if (collision_fn && collision_fn(start_pose, 0.0)) {
        edge.status = EdgeStatus::KNOWN_BLOCKED;
        edge.diagnosis.raw_support = Support::BLOCKED;
        edge.diagnosis.blocked_obstacle = true;
        edge.diagnosis.permitted = false;
      } else {
        edge.diagnosis = diagnoseMotionSupport(map, gate_params, start_pose, start_pose);
        if (edge.diagnosis.map_fault) {
          edge.status = EdgeStatus::MAP_INVALID;
        } else if (edge.diagnosis.isKnownBlocked()) {
          edge.status = EdgeStatus::KNOWN_BLOCKED;
        } else {
          edge.status = EdgeStatus::INSUFFICIENT_OBSERVATION;
          edge.missing_cells = edge.diagnosis.missing_footprint_cells;
        }
      }
      edges_.push_back(edge);
      return edge;
    }

    if (pending) {
      // Keep the edge and audit indices stable. A deferred probe cannot
      // produce a feasible trajectory, including when it runs out of time.
      edge.status = EdgeStatus::SEARCH_TIMEOUT;
      edge.diagnosis.fault_reason = "TIME_LIMIT";
      pending->push_back(edge.id);
    } else {
      diagnoseProbe(edge, cache, map, gate_params, cfg, collision_fn, failures, now_sec);
    }
    edges_.push_back(edge);
    return edge;
  }

  void diagnoseProbe(SparseEdge& edge, sparse_detail::ProbeCache& cache,
                     const Map* map, const HtGateParams& gate_params, const SparseGraphConfig& cfg,
                     const CollisionPredicate& collision_fn, const ExecutionFailureMemory* failures,
                     double now_sec, size_t remaining = 1) {
    edge.diagnosis = {};
    // Pass 2 (Read-only diagnostic probe): Allow UNKNOWN cells while keeping ALL
    // known obstacles, known low-score headings (including intermediate turn
    // headings), failure memory, and collision hard-blocked. Never executed!
    // Pass 2a prefers in-window unknown corridors so the probe never bypasses an
    // interior occlusion K by sneaking outside the local HT map border.
    auto probe = [&](bool window) {
      // Recalculate on the second pass too. The first in-window search
      // often warms the cache for later candidates.
      auto budget = cfg;
      budget.deadline = cfg.share(remaining);
      return query(edge, budget, cache, window ? "window" : "relaxed",
          [&](Pose2 prev, Pose2 next, double v, const Address* sample) {
            if (collision_fn && collision_fn(next, v)) return false;
            if (failures && !failures->permits(prev, next, now_sec)) return false;
            return cache.permits(map, gate_params, prev, next, sample, window);
          });
    };

    XYThetaPlan probe_plan = probe(true);
    if (!probe_plan.reached &&
        probe_plan.termination != XYThetaTermination::TIME_LIMIT &&
        probe_plan.termination != XYThetaTermination::EXPANSION_LIMIT) {
      probe_plan = probe(false);
    }

    if (probe_plan.reached && !probe_plan.poses.empty()) {
      edge.diagnosis = diagnoseTrajectorySupport(map, gate_params, probe_plan.poses);
      edge.traversed_cells = edge.diagnosis.traversed_cells;
      if (edge.diagnosis.map_fault) {
        edge.status = EdgeStatus::MAP_INVALID;
      } else if (edge.diagnosis.isKnownBlocked()) {
        edge.status = EdgeStatus::KNOWN_BLOCKED;
      } else {
        edge.status = EdgeStatus::INSUFFICIENT_OBSERVATION;
        if (edge.diagnosis.resolvableByObservation()) {
          edge.missing_cells = edge.diagnosis.missing_footprint_cells;
        }
      }
      return;
    }

    if (probe_plan.termination == XYThetaTermination::TIME_LIMIT ||
        probe_plan.termination == XYThetaTermination::EXPANSION_LIMIT) {
      edge.status = EdgeStatus::SEARCH_TIMEOUT;
      edge.diagnosis.fault_reason = terminationName(probe_plan.termination);
      return;
    }

    // Even with all unknown cells relaxed, known obstacles/directional constraints
    // or invalid inputs blocked every path.
    edge.status = probe_plan.termination == XYThetaTermination::INVALID_INPUT
                      ? EdgeStatus::MAP_INVALID
                      : EdgeStatus::KNOWN_BLOCKED;
    edge.diagnosis.raw_support =
        edge.status == EdgeStatus::KNOWN_BLOCKED ? Support::BLOCKED : Support::FAULT;
    edge.diagnosis.permitted = false;
  }

 public:
  // Evaluate a batch of candidate viewpoints from anchor P (node 0), checking
  // both outbound P -> V and return V_arrival -> P (with P's compatible yaws).
  void evaluateCandidatesFromAnchor(Pose2 anchor_p,
                                    const std::vector<double>& anchor_compatible_yaws,
                                    const std::vector<CandidateInput>& candidates,
                                    const Map* map,
                                    const HtGateParams& gate_params,
                                    uint64_t map_version,
                                    const SparseGraphConfig& cfg,
                                    const CollisionPredicate& collision_fn = {},
                                    const ExecutionFailureMemory* failures = nullptr,
                                    double now_sec = 0.0,
                                    const std::vector<Pose2>& transit_waypoints = {},
                                    const std::unordered_map<int, std::vector<double>>&
                                        candidate_target_yaws = {}) {
    clear();
    const int anchor_id = addNode(anchor_p, NodeRole::ANCHOR_P, -1, anchor_compatible_yaws);
    const auto p_compat = nodes_[anchor_id].compatible_yaws;

    if (!transit_waypoints.empty()) {
      // A deferred edge can represent just the second leg. Retain the
      // original request, not the transient edge's substituted start pose.
      transit_waypoints_ = transit_waypoints;
      transit_yaws_ = candidate_target_yaws;
      for (const auto& c : candidates) {
        CandidateInput request;
        request.viewpoint_id = c.viewpoint_id;
        request.position = c.position;
        request.is_supplement_candidate = c.is_supplement_candidate;
        transit_targets_.push_back(std::move(request));
      }
    }
    // Optional intermediate verified transit nodes for multi-hop sparse routing.
    std::vector<int> transit_ids;
    for (const auto& wp : transit_waypoints) {
      const int tid = addNode(wp, NodeRole::TRANSIT_WAYPOINT, -1, {wp.yaw});
      transit_ids.push_back(tid);
    }
    for (int tid : transit_ids) {
      buildAndVerifyEdge(anchor_id, tid, anchor_p,
                         {nodes_[tid].pose.x, nodes_[tid].pose.y, 0.0},
                         nodes_[tid].compatible_yaws, cfg.planner.goal_radius,
                         map, gate_params, map_version, cfg, collision_fn, failures, now_sec);
      buildAndVerifyEdge(tid, anchor_id, nodes_[tid].pose,
                         {anchor_p.x, anchor_p.y, 0.0},
                         p_compat, cfg.return_pos_radius,
                         map, gate_params, map_version, cfg, collision_fn, failures, now_sec);
    }

    sparse_detail::ProbeCache outbound_probes;
    // Transit routing depends on immediate leg diagnoses. Keep that mode
    // and the unbounded T7 oracle in their original order.
    const bool strict_first = cfg.bounded() && transit_ids.empty();
    std::vector<int> pending;
    auto batch = cfg;
    for (const auto& cand : candidates) {
      if (strict_first) batch.deadline = cfg.share(candidates.size() - audits_.size());
      CandidateRouteAudit audit;
      audit.viewpoint_id = cand.viewpoint_id;
      audit.target_position = cand.position;

      const NodeRole role = cand.is_supplement_candidate
                                ? NodeRole::SUPPLEMENT_SAMPLE
                                : NodeRole::CANDIDATE_VIEWPOINT;
      const int placeholder_node = addNode(
          {cand.position.x, cand.position.y, anchor_p.yaw}, role, cand.viewpoint_id, {});

      const auto yaws_it = candidate_target_yaws.find(cand.viewpoint_id);
      const std::vector<double> empty_yaws;
      const std::vector<double>& target_yaws =
          (yaws_it != candidate_target_yaws.end()) ? yaws_it->second : empty_yaws;

      SparseEdge out_edge = buildEdge(
          outbound_probes, anchor_id, placeholder_node, anchor_p, cand.position, target_yaws,
          cfg.planner.goal_radius, map, gate_params, map_version, batch,
          collision_fn, failures, now_sec, strict_first ? &pending : nullptr);

      // If direct single-shot search exhausted/timed-out, check verified transit hops.
      if (out_edge.status != EdgeStatus::KNOWN_FEASIBLE && !transit_ids.empty()) {
        int best_deferred_edge_id = -1;
        for (int tid : transit_ids) {
          const SparseEdge* first_leg = findFeasibleEdge(anchor_id, tid);
          if (!first_leg) continue;
          // buildAndVerifyEdge appends to edges_ and may invalidate pointers.
          const int first_id = first_leg->id;
          SparseEdge second_leg = buildAndVerifyEdge(
              tid, placeholder_node, first_leg->end_pose, cand.position, target_yaws,
              cfg.planner.goal_radius, map, gate_params, map_version, cfg,
              collision_fn, failures, now_sec);
          if (second_leg.status == EdgeStatus::KNOWN_FEASIBLE) {
            SparseEdge combined = combineFeasibleEdges(edges_[first_id], second_leg);
            edges_.push_back(combined);
            out_edge = combined;
            best_deferred_edge_id = -1;
            break;
          }
          if (best_deferred_edge_id < 0 &&
              out_edge.status != EdgeStatus::INSUFFICIENT_OBSERVATION &&
              second_leg.status == EdgeStatus::INSUFFICIENT_OBSERVATION) {
            SparseEdge deferred = second_leg;
            deferred.id = static_cast<int>(edges_.size());
            deferred.from_node = anchor_id;
            deferred.to_node = placeholder_node;
            deferred.start_pose = anchor_p;
            edges_.push_back(deferred);
            best_deferred_edge_id = deferred.id;
          }
        }
        if (best_deferred_edge_id >= 0) {
          out_edge = edges_[static_cast<size_t>(best_deferred_edge_id)];
        }
      }

      audit.outbound_edge_id = out_edge.id;
      if (out_edge.status != EdgeStatus::KNOWN_FEASIBLE) {
        audits_.push_back(std::move(audit));
        continue;
      }

      // Outbound succeeded! Lock the actual arrival pose (x_arr, y_arr, yaw_arr)
      // on the node and plan the return leg from that EXACT arrival pose back
      // to P with compatible heading continuity.
      nodes_[placeholder_node].pose = out_edge.end_pose;
      audit.arrival_node_id = placeholder_node;

      sparse_detail::ProbeCache return_probes;
      SparseEdge ret_edge = buildEdge(
          return_probes, placeholder_node, anchor_id, out_edge.end_pose,
          {anchor_p.x, anchor_p.y, 0.0}, p_compat, cfg.return_pos_radius,
          map, gate_params, map_version, batch, collision_fn, failures, now_sec,
          strict_first ? &pending : nullptr);

      if (ret_edge.status != EdgeStatus::KNOWN_FEASIBLE && !transit_ids.empty()) {
        int best_deferred_ret_id = -1;
        for (int tid : transit_ids) {
          SparseEdge to_transit = buildAndVerifyEdge(
              placeholder_node, tid, out_edge.end_pose,
              {nodes_[tid].pose.x, nodes_[tid].pose.y, 0.0},
              nodes_[tid].compatible_yaws, cfg.planner.goal_radius,
              map, gate_params, map_version, cfg, collision_fn, failures, now_sec);
          if (to_transit.status == EdgeStatus::KNOWN_FEASIBLE) {
            // Reaching a transit tolerance disk does not put us at its centre.
            const SparseEdge back = buildAndVerifyEdge(
                tid, anchor_id, to_transit.end_pose, {anchor_p.x, anchor_p.y, 0.0},
                p_compat, cfg.return_pos_radius, map, gate_params, map_version, cfg,
                collision_fn, failures, now_sec);
            if (back.status == EdgeStatus::KNOWN_FEASIBLE) {
              SparseEdge combined = combineFeasibleEdges(to_transit, back);
              edges_.push_back(combined);
              ret_edge = combined;
              best_deferred_ret_id = -1;
              break;
            }
            if (best_deferred_ret_id < 0 &&
                ret_edge.status != EdgeStatus::INSUFFICIENT_OBSERVATION &&
                back.status == EdgeStatus::INSUFFICIENT_OBSERVATION) {
              SparseEdge deferred = back;
              deferred.id = static_cast<int>(edges_.size());
              deferred.from_node = placeholder_node;
              deferred.to_node = anchor_id;
              deferred.start_pose = out_edge.end_pose;
              edges_.push_back(deferred);
              best_deferred_ret_id = deferred.id;
            }
          } else if (best_deferred_ret_id < 0 &&
                     ret_edge.status != EdgeStatus::INSUFFICIENT_OBSERVATION &&
                     to_transit.status == EdgeStatus::INSUFFICIENT_OBSERVATION &&
                     findFeasibleEdge(tid, anchor_id) != nullptr) {
            SparseEdge deferred = to_transit;
            deferred.id = static_cast<int>(edges_.size());
            deferred.from_node = placeholder_node;
            deferred.to_node = anchor_id;
            deferred.start_pose = out_edge.end_pose;
            edges_.push_back(deferred);
            best_deferred_ret_id = deferred.id;
          }
        }
        if (best_deferred_ret_id >= 0) {
          ret_edge = edges_[static_cast<size_t>(best_deferred_ret_id)];
        }
      }

      audit.return_edge_id = ret_edge.id;
      audits_.push_back(std::move(audit));
    }
    // Recompute each allocation from the actual time left. Neither a cheap
    // candidate nor a skipped strict search consumes a fixed time slice.
    sparse_detail::ProbeCache return_probes;
    for (size_t i = 0; i < pending.size(); ++i) {
      auto& edge = edges_[pending[i]];
      auto& cache = edge.from_node == anchor_id ? outbound_probes : return_probes;
      diagnoseProbe(edge, cache, map, gate_params, cfg, collision_fn, failures, now_sec,
                    pending.size() - i);
    }
    refreshAudits(map, gate_params, cfg, collision_fn, failures, now_sec);
  }

  // Re-verify existing edges whose traversed footprint cells changed on a new map
  // snapshot. Returns the IDs of edges whose verification status changed.
  std::vector<int> revalidateOnMapUpdate(const Map* old_map,
                                         const Map* new_map,
                                         const HtGateParams& new_gate_params,
                                         uint64_t new_map_version,
                                         const SparseGraphConfig& cfg,
                                         const CollisionPredicate& collision_fn = {},
                                         const ExecutionFailureMemory* failures = nullptr,
                                         double now_sec = 0.0) {
    std::vector<int> changed_edge_ids;
    if (!transit_waypoints_.empty()) {
      // A new first-leg arrival can change every subsequent pose, yaw and
      // return leg. Rebuild only transit batches, retaining the direct fast
      // path below. Edge IDs in a rebuilt batch are snapshot-local.
      XYThetaSparseGraph next;
      next.evaluateCandidatesFromAnchor(nodes_.front().pose, nodes_.front().compatible_yaws,
          transit_targets_, new_map, new_gate_params, new_map_version, cfg, collision_fn,
          failures, now_sec, transit_waypoints_, transit_yaws_);
      for (const auto& edge : next.edges_) {
        const size_t i = static_cast<size_t>(edge.id);
        if (i >= edges_.size() || edges_[i].status != edge.status ||
            edges_[i].from_node != edge.from_node || edges_[i].to_node != edge.to_node)
          changed_edge_ids.push_back(edge.id);
      }
      *this = std::move(next);
      return changed_edge_ids;
    }
    const bool geometry_shifted =
        !detail::preparedMap(old_map) || !detail::preparedMap(new_map) ||
        old_map->heading_offset != new_map->heading_offset ||
        old_map->channel_order != new_map->channel_order ||
        old_map->rows != new_map->rows || old_map->cols != new_map->cols ||
        std::abs(old_map->resolution - new_map->resolution) > 1e-9 ||
        std::abs(old_map->center_x - new_map->center_x) > 1e-6 ||
        std::abs(old_map->center_y - new_map->center_y) > 1e-6 ||
        std::abs(wrapYaw(old_map->yaw - new_map->yaw)) > 1e-6;

    for (auto& edge : edges_) {
      bool affected = cfg.heading_reserve_margin > 0.0 || geometry_shifted || !new_gate_params.enabled || !new_gate_params.ready ||
                      collision_fn || failures || edge.status != EdgeStatus::KNOWN_FEASIBLE ||
                      new_gate_params.startup_prior.initialized || edge.diagnosis.used_startup_prior;
      if (!affected) {
        for (int idx : edge.traversed_cells) {
          if (idx < 0 || static_cast<size_t>(idx) >= new_map->valid.size()) {
            affected = true;
            break;
          }
          const size_t u = static_cast<size_t>(idx);
          if (old_map->valid[u] != new_map->valid[u] ||
              (!old_map->physical_valid.empty() && !new_map->physical_valid.empty() &&
               old_map->physical_valid[u] != new_map->physical_valid[u]) ||
              (!old_map->unknown_footprint.empty() && !new_map->unknown_footprint.empty() &&
               old_map->unknown_footprint[u] != new_map->unknown_footprint[u])) {
            affected = true;
            break;
          }
          for (int k = 0; k < 8; ++k) {
            if ((!old_map->blocked_footprint[k].empty() && !new_map->blocked_footprint[k].empty() &&
                 old_map->blocked_footprint[k][u] != new_map->blocked_footprint[k][u]) ||
                old_map->probabilities[k][u] != new_map->probabilities[k][u]) {
              affected = true;
              break;
            }
          }
          if (affected) break;
        }
      }
      if (!affected) {
        edge.map_version = new_map_version;
        edge.map_stamp = new_map->stamp;
        continue;
      }

      const EdgeStatus prev_status = edge.status;
      edge.map_stamp = new_map ? new_map->stamp : -1.0;
      edge.map_version = new_map_version;

      if (!new_gate_params.enabled || !new_gate_params.ready || !detail::preparedMap(new_map)) {
        edge.status = EdgeStatus::MAP_INVALID;
        edge.missing_cells.clear();
        edge.diagnosis = {};
        edge.diagnosis.raw_support = Support::FAULT;
        edge.diagnosis.map_fault = true;
        edge.diagnosis.permitted = false;
      } else if (edge.trajectory.empty()) {
        // A deferred probe deliberately stored no executable trajectory.
        // Re-run the actual search on the new map instead of reusing old K.
        XYThetaSparseGraph scratch;
        const int id = edge.id;
        edge = scratch.buildAndVerifyEdge(
            edge.from_node, edge.to_node, edge.start_pose, edge.goal_xy, edge.target_yaws,
            edge.goal_radius, new_map, new_gate_params, new_map_version, cfg,
            collision_fn, failures, now_sec);
        edge.id = id;
      } else {
        bool collision_hit = false;
        bool memory_hit = false, margin_hit = false;
        for (size_t i = 0; i < edge.trajectory.size(); ++i) {
          const double v = i == 0 ? 0.0 : sparse_detail::segmentSpeed(
              edge.trajectory[i - 1], edge.trajectory[i], cfg.planner);
          if (collision_fn && collision_fn(edge.trajectory[i], v)) {
            collision_hit = true;
            break;
          }
          if (i > 0 && !sparse_detail::hasHeadingReserve(
                  edge.start_pose, edge.trajectory[i - 1], edge.trajectory[i],
                  new_map, new_gate_params, cfg)) {
            margin_hit = true;
            break;
          }
          if (i > 0 && failures &&
              !failures->permits(edge.trajectory[i - 1], edge.trajectory[i], now_sec)) {
            memory_hit = true;
            break;
          }
        }
        edge.diagnosis = diagnoseTrajectorySupport(new_map, new_gate_params, edge.trajectory);
        edge.traversed_cells = edge.diagnosis.traversed_cells;
        if (collision_hit || memory_hit || margin_hit || edge.diagnosis.isKnownBlocked()) {
          edge.status = EdgeStatus::KNOWN_BLOCKED;
          edge.missing_cells.clear();
        } else if (edge.diagnosis.map_fault) {
          edge.status = EdgeStatus::MAP_INVALID;
          edge.missing_cells.clear();
        } else if (edge.diagnosis.raw_support == Support::KNOWN ||
                   (edge.diagnosis.raw_support == Support::STARTUP_PRIOR &&
                    cfg.allow_active_startup_prior)) {
          edge.status = EdgeStatus::KNOWN_FEASIBLE;
          edge.missing_cells.clear();
        } else {
          edge.status = EdgeStatus::INSUFFICIENT_OBSERVATION;
          edge.missing_cells = edge.diagnosis.resolvableByObservation()
                                   ? edge.diagnosis.missing_footprint_cells
                                   : std::vector<GridCell>{};
        }
      }
      if (edge.status != prev_status) {
        changed_edge_ids.push_back(edge.id);
      }
    }
    // A newly observed route must acquire its own return from the actual
    // arrival before it can enter the verified set. Append after iteration.
    for (auto& audit : audits_) {
      const auto& out = edges_[audit.outbound_edge_id];
      if (out.status != EdgeStatus::KNOWN_FEASIBLE || audit.return_edge_id >= 0) continue;
      audit.arrival_node_id = out.to_node;
      nodes_[out.to_node].pose = out.end_pose;
      const auto& anchor = nodes_[out.from_node];
      const auto ret = buildAndVerifyEdge(out.to_node, out.from_node, out.end_pose,
          {anchor.pose.x, anchor.pose.y, 0.}, anchor.compatible_yaws, cfg.return_pos_radius,
          new_map, new_gate_params, new_map_version, cfg, collision_fn, failures, now_sec);
      audit.return_edge_id = ret.id;
    }
    refreshAudits(new_map, new_gate_params, cfg, collision_fn, failures, now_sec);
    return changed_edge_ids;
  }

  // Before sending a short trajectory segment to M6, recheck BOTH the short
  // outbound prefix and the return route back to P on the newest map snapshot.
  static PreExecutionCheckResult reverifyShortExecutionAndReturn(
      const std::vector<Pose2>& planned_outbound,
      const std::vector<Pose2>& planned_return,
      Pose2 current_robot,
      Pose2 anchor_p,
      const std::vector<double>& anchor_compatible_yaws,
      double prefix_length_m,
      const Map* latest_map,
      const HtGateParams& latest_gate_params,
      const SparseGraphConfig& cfg,
      const CollisionPredicate& collision_fn = {},
      const ExecutionFailureMemory* failures = nullptr,
      double now_sec = 0.0,
      size_t last_prefix_sample = std::numeric_limits<size_t>::max()) {
    PreExecutionCheckResult res;
    if (!latest_gate_params.enabled || !latest_gate_params.ready ||
        latest_gate_params.max_direction_score_ablation || !detail::preparedMap(latest_map)) {
      res.prefix_status = EdgeStatus::MAP_INVALID;
      res.return_status = EdgeStatus::MAP_INVALID;
      res.reason = "HELD_MAP_INVALID";
      return res;
    }
    if (planned_outbound.size() < 2 || !last_prefix_sample) {
      res.prefix_status = EdgeStatus::KNOWN_BLOCKED;
      res.reason = "EMPTY_OUTBOUND_TRAJECTORY";
      return res;
    }
    if (!std::isfinite(prefix_length_m) || prefix_length_m <= 0) {
      res.reason = "INVALID_PREFIX_LENGTH";
      return res;
    }
    if (std::hypot(planned_outbound.front().x - current_robot.x,
                   planned_outbound.front().y - current_robot.y) > 0.5) {
      res.prefix_status = EdgeStatus::KNOWN_BLOCKED;
      res.reason = "ANCHOR_DRIFT_EXCEEDED";
      return res;
    }

    auto strictPermits = [&](Support s) {
      return s == Support::KNOWN ||
             (s == Support::STARTUP_PRIOR && cfg.allow_active_startup_prior);
    };

    std::vector<Pose2> prefix{current_robot};
    double acc_dist = 0.0;
    Pose2 prev = current_robot;
    for (size_t i = 1; i < planned_outbound.size(); ++i) {
      const Pose2 next = planned_outbound[i];
      const int g = sparse_detail::segmentGear(prev, next);
      const double v = g > 0 ? cfg.planner.forward_speed
                             : (g < 0 ? -cfg.planner.reverse_speed : 0.0);
      if (collision_fn && collision_fn(next, v)) {
        res.prefix_status = EdgeStatus::KNOWN_BLOCKED;
        res.reason = "PREFIX_COLLISION_BLOCKED";
        return res;
      }
      if (failures && !failures->permits(prev, next, now_sec)) {
        res.prefix_status = EdgeStatus::KNOWN_BLOCKED;
        res.reason = "PREFIX_FAILURE_MEMORY_BLOCKED";
        return res;
      }
      const Support s = evaluateMotionSupport(latest_map, latest_gate_params, prev, next);
      if (!strictPermits(s)) {
        res.prefix_status = (s == Support::BLOCKED)
                                ? EdgeStatus::KNOWN_BLOCKED
                                : (s == Support::FAULT ? EdgeStatus::MAP_INVALID
                                                       : EdgeStatus::INSUFFICIENT_OBSERVATION);
        res.reason = (s == Support::BLOCKED) ? "PREFIX_HT_BLOCKED" : "PREFIX_HT_UNSUPPORTED";
        return res;
      }
      acc_dist += std::hypot(next.x - prev.x, next.y - prev.y);
      prefix.push_back(next);
      prev = next;
      if (i >= last_prefix_sample || acc_dist >= prefix_length_m) break;
    }
    res.prefix_status = EdgeStatus::KNOWN_FEASIBLE;
    res.verified_prefix = prefix;

    // First verify whether the existing planned return still holds if we are checking
    // the full target arrival, AND verify return from the short prefix endpoint!
    const Pose2 check_from = prefix.back();
    const std::vector<double> compat =
        anchor_compatible_yaws.empty() ? std::vector<double>{anchor_p.yaw} : anchor_compatible_yaws;

    auto validFn = [&](Pose2 a, Pose2 b, double v) {
      if (collision_fn && collision_fn(b, v)) return false;
      if (failures && !failures->permits(a, b, now_sec)) return false;
      return strictPermits(evaluateMotionSupport(latest_map, latest_gate_params, a, b));
    };

    // Check fast reverse retrace of the verified prefix first (zero search overhead!).
    bool reverse_prefix_ok = std::hypot(current_robot.x - anchor_p.x, current_robot.y - anchor_p.y)
                             <= cfg.return_pos_radius;
    std::vector<Pose2> rev_prefix;
    rev_prefix.reserve(prefix.size());
    for (size_t i = prefix.size(); i-- > 0;) {
      rev_prefix.push_back(prefix[i]);
    }
    for (size_t i = 1; i < rev_prefix.size(); ++i) {
      if (!validFn(rev_prefix[i - 1], rev_prefix[i],
                   sparse_detail::segmentSpeed(rev_prefix[i - 1], rev_prefix[i], cfg.planner))) {
        reverse_prefix_ok = false;
        break;
      }
    }
    if (reverse_prefix_ok &&
        !sparse_detail::yawCompatible(rev_prefix.back().yaw, compat, cfg.return_yaw_tolerance)) {
      reverse_prefix_ok = false;
    }

    // Also check that if planned_return was provided (from full goal arrival),
    // either planned_return is still valid on latest_map OR a fresh return from
    // check_from (and goal arrival if full outbound remains valid) exists.
    const Pose2 arrival = planned_outbound.back();
    bool full_return_still_ok = !planned_return.empty() &&
        std::hypot(planned_return.front().x - arrival.x, planned_return.front().y - arrival.y) <= 1e-6 &&
        std::abs(wrapYaw(planned_return.front().yaw - arrival.yaw)) <= 1e-6 &&
        validFn(arrival, arrival, 0.);
    if (full_return_still_ok) {
      for (size_t i = 1; i < planned_return.size(); ++i) {
        const double v = sparse_detail::segmentSpeed(planned_return[i - 1], planned_return[i], cfg.planner);
        if (!validFn(planned_return[i - 1], planned_return[i], v)) {
          full_return_still_ok = false;
          break;
        }
      }
      if (full_return_still_ok &&
          (std::hypot(planned_return.back().x - anchor_p.x,
                      planned_return.back().y - anchor_p.y) > cfg.return_pos_radius + 1e-6 ||
           !sparse_detail::yawCompatible(planned_return.back().yaw, compat, cfg.return_yaw_tolerance))) {
        full_return_still_ok = false;
      }
    }

    if (!full_return_still_ok) {
      // Old backup return route was invalidated by new map observation! Try to
      // replan a fresh return from the goal arrival pose before permitting motion.
      const XYThetaPlan replanned_goal_ret = sparse_detail::planXYThetaToPose(
          planned_outbound.back(), {anchor_p.x, anchor_p.y, 0.0}, compat,
          cfg.return_pos_radius, cfg.return_yaw_tolerance, cfg.planner, validFn);
      if (!replanned_goal_ret.reached) {
        res.return_status = (replanned_goal_ret.termination == XYThetaTermination::TIME_LIMIT ||
                             replanned_goal_ret.termination == XYThetaTermination::EXPANSION_LIMIT)
                                ? EdgeStatus::SEARCH_TIMEOUT
                                : EdgeStatus::KNOWN_BLOCKED;
        res.reason = "OLD_RETURN_INVALIDATED_NO_REPLACEMENT";
        return res;
      }
      res.verified_return = replanned_goal_ret.poses;
      res.return_mode = sparse_detail::classifyReturnMode(
          planned_outbound, res.verified_return, cfg.detour_deviation_m);
    } else if (!planned_return.empty()) {
      res.verified_return = planned_return;
      res.return_mode = sparse_detail::classifyReturnMode(
          planned_outbound, res.verified_return, cfg.detour_deviation_m);
    }

    if (!reverse_prefix_ok) {
      const XYThetaPlan prefix_ret = sparse_detail::planXYThetaToPose(
          check_from, {anchor_p.x, anchor_p.y, 0.0}, compat,
          cfg.return_pos_radius, cfg.return_yaw_tolerance, cfg.planner, validFn);
      if (!prefix_ret.reached) {
        res.return_status = (prefix_ret.termination == XYThetaTermination::TIME_LIMIT ||
                             prefix_ret.termination == XYThetaTermination::EXPANSION_LIMIT)
                                ? EdgeStatus::SEARCH_TIMEOUT
                                : EdgeStatus::KNOWN_BLOCKED;
        res.reason = "PREFIX_RETURN_UNAVAILABLE";
        return res;
      }
      res.verified_prefix_return = prefix_ret.poses;
    } else {
      res.verified_prefix_return = std::move(rev_prefix);
    }

    res.return_status = EdgeStatus::KNOWN_FEASIBLE;
    res.ok = true;
    res.reason = "EXECUTION_AND_RETURN_VERIFIED";
    return res;
  }

  // Separate audit of returning from candidate -> P (local) vs P -> P_{k-1} -> ... -> S (start).
  static GlobalReturnReport checkHistoricalReturnToStart(
      bool local_return_to_p_ok,
      double local_return_seconds,
      Pose2 arrival_at_p,
      const std::vector<Pose2>& history_anchors_p_to_start,
      const Map* map,
      const HtGateParams& gate_params,
      const SparseGraphConfig& cfg,
      const CollisionPredicate& collision_fn = {}) {
    GlobalReturnReport rep;
    rep.checked = true;
    rep.local_return_to_p_ok = local_return_to_p_ok;
    if (history_anchors_p_to_start.size() < 2) {
      rep.total_history_hops = 0;
      rep.history_p_to_start_ok = true;
      rep.full_return_to_start_ok = local_return_to_p_ok;
      rep.total_return_seconds = local_return_to_p_ok ? local_return_seconds : std::numeric_limits<double>::infinity();
      if (!local_return_to_p_ok) rep.failure_reason = "LOCAL_RETURN_TO_P_FAILED";
      return rep;
    }
    rep.total_history_hops = static_cast<int>(history_anchors_p_to_start.size() - 1);
    if (!gate_params.enabled || !gate_params.ready || gate_params.max_direction_score_ablation ||
        !detail::preparedMap(map)) {
      rep.failure_reason = "MAP_INVALID_FOR_HISTORY_CHECK";
      return rep;
    }
    auto validFn = [&](Pose2 a, Pose2 b, double v) {
      if (collision_fn && collision_fn(b, v)) return false;
      const Support s = evaluateMotionSupport(map, gate_params, a, b);
      return s == Support::KNOWN ||
             (s == Support::STARTUP_PRIOR && cfg.allow_active_startup_prior);
    };
    Pose2 current = local_return_to_p_ok ? arrival_at_p : history_anchors_p_to_start.front();
    double history_sec = 0.0;
    for (size_t i = 1; i < history_anchors_p_to_start.size(); ++i) {
      const Pose2 next_anchor = history_anchors_p_to_start[i];
      const XYThetaPlan hop = sparse_detail::planXYThetaToPose(
          current, {next_anchor.x, next_anchor.y, 0.0}, {next_anchor.yaw},
          cfg.return_pos_radius, cfg.return_yaw_tolerance, cfg.planner, validFn);
      if (!hop.reached || hop.poses.empty()) {
        rep.history_p_to_start_ok = false;
        rep.full_return_to_start_ok = false;
        rep.failure_reason = "HISTORY_HOP_" + std::to_string(i - 1) + "_BROKEN";
        return rep;
      }
      ++rep.verified_history_hops;
      history_sec += sparse_detail::trajectorySeconds(hop.poses, cfg.planner);
      current = hop.poses.back();
    }
    rep.history_p_to_start_ok = true;
    rep.full_return_to_start_ok = local_return_to_p_ok && rep.history_p_to_start_ok;
    rep.total_return_seconds = rep.full_return_to_start_ok
                                   ? (local_return_seconds + history_sec)
                                   : std::numeric_limits<double>::infinity();
    if (!local_return_to_p_ok) rep.failure_reason = "LOCAL_RETURN_TO_P_FAILED";
    return rep;
  }

  const std::vector<SparseNode>& nodes() const { return nodes_; }
  const std::vector<SparseEdge>& edges() const { return edges_; }
  const std::vector<CandidateRouteAudit>& audits() const { return audits_; }
  const GraphAuditMetrics& metrics() const { return metrics_; }

  const SparseEdge* edgeById(int id) const {
    if (id < 0 || static_cast<size_t>(id) >= edges_.size()) return nullptr;
    return &edges_[static_cast<size_t>(id)];
  }

  // Decision D6: A candidate pose can only be promoted to permanent retreat
  // anchor P' if it rests on real LiDAR-observed Support::KNOWN terrain, never
  // on an unmeasured StartupPrior disk or geometric_fallback UNKNOWN cell.
  static bool canPromoteToRetreatAnchor(const Map* map,
                                        const HtGateParams& gate_params,
                                        Pose2 candidate_anchor,
                                        const CollisionPredicate& collision_fn = {}) {
    if (!gate_params.enabled || !gate_params.ready || gate_params.max_direction_score_ablation ||
        !detail::preparedMap(map)) return false;
    if (collision_fn && collision_fn(candidate_anchor, 0.0)) return false;
    HtGateParams strict_params = gate_params;
    strict_params.startup_prior = StartupPrior{};
    strict_params.geometric_fallback = false;
    return evaluatePoseSupport(
               map, strict_params, candidate_anchor.x, candidate_anchor.y, candidate_anchor.yaw) ==
           Support::KNOWN;
  }

 private:
  // A new map can invalidate either leg independently. Derive both the
  // public candidate flags and the aggregate counts from the same edges.
  void refreshAudits(const Map* map, const HtGateParams& gate_params,
                     const SparseGraphConfig& cfg, const CollisionPredicate& collision_fn,
                     const ExecutionFailureMemory* failures, double now_sec) {
    metrics_ = {};
    metrics_.total_candidates = static_cast<int>(audits_.size());
    auto timeout = [&](const SparseEdge& edge) {
      ++metrics_.search_timeout_count;
      if (edge.diagnosis.fault_reason == "EXPANSION_LIMIT") ++metrics_.expansion_limit_count;
      if (edge.diagnosis.fault_reason == "TIME_LIMIT") ++metrics_.time_limit_count;
    };
    for (auto& audit : audits_) {
      const auto& out_edge = edges_[audit.outbound_edge_id];
      const auto anchor_p = nodes_[out_edge.from_node].pose;
      audit.return_status = EdgeStatus::MAP_INVALID;
      audit.round_trip_feasible = false;
      audit.deferred_by_missing_observation = false;
      audit.resolvable_for_m4 = false;
      audit.blocking_missing_cells.clear();
      audit.return_mode = ReturnMode::NONE;
      audit.outbound_seconds = audit.return_seconds = std::numeric_limits<double>::infinity();
      audit.outbound_status = out_edge.status;

      if (out_edge.status != EdgeStatus::KNOWN_FEASIBLE) {
        if (out_edge.status == EdgeStatus::INSUFFICIENT_OBSERVATION) {
          ++metrics_.deferred_insufficient_obs_count;
          audit.deferred_by_missing_observation = true;
          audit.resolvable_for_m4 = out_edge.diagnosis.resolvableByObservation();
          if (audit.resolvable_for_m4) {
            ++metrics_.resolvable_m4_target_count;
            audit.blocking_missing_cells = out_edge.missing_cells;
            audit.summary_reason = "DEFERRED_OUTBOUND_TRUE_OCCLUSION";
          } else if (out_edge.diagnosis.outside_window) {
            audit.summary_reason = "DEFERRED_OUTBOUND_OUTSIDE_WINDOW";
          } else if (out_edge.diagnosis.context_invalid) {
            audit.summary_reason = "DEFERRED_OUTBOUND_CONTEXT_INVALID";
          } else {
            audit.summary_reason = "DEFERRED_OUTBOUND_INSUFFICIENT_OBS";
          }
        } else if (out_edge.status == EdgeStatus::KNOWN_BLOCKED) {
          ++metrics_.known_blocked_count;
          audit.summary_reason = out_edge.diagnosis.blocked_obstacle
                                     ? "REJECTED_OUTBOUND_KNOWN_OBSTACLE"
                                     : "REJECTED_OUTBOUND_KNOWN_HEADING_BLOCKED";
        } else if (out_edge.status == EdgeStatus::SEARCH_TIMEOUT) {
          timeout(out_edge);
          audit.summary_reason = "DEFERRED_OUTBOUND_SEARCH_TIMEOUT";
        } else {
          ++metrics_.map_invalid_count;
          audit.summary_reason = "HELD_MAP_INVALID";
        }
        continue;
      }
      ++metrics_.outbound_feasible_count;
      audit.arrival_pose = out_edge.end_pose;
      audit.outbound_seconds = out_edge.duration_sec;
      if (audit.return_edge_id < 0) {
        audit.summary_reason = "RETURN_REPLAN_REQUIRED";
        ++metrics_.filtered_by_return_check_count;
        continue;
      }
      const auto& ret_edge = edges_[audit.return_edge_id];
      audit.return_status = ret_edge.status;

      if (ret_edge.status == EdgeStatus::KNOWN_FEASIBLE) {
        ++metrics_.round_trip_feasible_count;
        audit.round_trip_feasible = true;
        audit.return_terminal_pose = ret_edge.end_pose;
        audit.return_seconds = ret_edge.duration_sec;
        audit.return_mode = sparse_detail::classifyReturnMode(
            out_edge.trajectory, ret_edge.trajectory, cfg.detour_deviation_m);
        audit.summary_reason = "ROUND_TRIP_VERIFIED";
      } else {
        ++metrics_.filtered_by_return_check_count;
        if (ret_edge.status == EdgeStatus::INSUFFICIENT_OBSERVATION) {
          ++metrics_.deferred_insufficient_obs_count;
          audit.deferred_by_missing_observation = true;
          audit.resolvable_for_m4 = ret_edge.diagnosis.resolvableByObservation();
          if (audit.resolvable_for_m4) {
            ++metrics_.resolvable_m4_target_count;
            audit.blocking_missing_cells = ret_edge.missing_cells;
            audit.summary_reason = "DEFERRED_RETURN_TRUE_OCCLUSION";
          } else {
            audit.summary_reason = "DEFERRED_RETURN_INSUFFICIENT_OBS";
          }
        } else if (ret_edge.status == EdgeStatus::KNOWN_BLOCKED) {
          ++metrics_.known_blocked_count;
          // Distinguish whether position P was reachable with incompatible yaw vs
          // completely unreachable on return.
          const XYThetaPlan pos_only = sparse_detail::planXYThetaToPose(
              out_edge.end_pose, {anchor_p.x, anchor_p.y, 0.0}, {},
              cfg.return_pos_radius, cfg.return_yaw_tolerance, cfg.queryConfig(),
              [&](Pose2 prev, Pose2 next, double v) {
                if (collision_fn && collision_fn(next, v)) return false;
                if (failures && !failures->permits(prev, next, now_sec)) return false;
                const Support s = evaluateMotionSupport(map, gate_params, prev, next);
                return s == Support::KNOWN ||
                       (s == Support::STARTUP_PRIOR && cfg.allow_active_startup_prior);
              });
          audit.summary_reason = pos_only.reached
                                     ? "REJECTED_RETURN_HEADING_INCOMPATIBLE"
                                     : "REJECTED_RETURN_KNOWN_BLOCKED";
        } else if (ret_edge.status == EdgeStatus::SEARCH_TIMEOUT) {
          timeout(ret_edge);
          audit.summary_reason = "DEFERRED_RETURN_SEARCH_TIMEOUT";
        } else {
          ++metrics_.map_invalid_count;
          audit.summary_reason = "HELD_RETURN_MAP_INVALID";
        }
      }
    }
  }

  const SparseEdge* findFeasibleEdge(int from, int to) const {
    const SparseEdge* best = nullptr;
    for (const auto& e : edges_) {
      if (e.from_node == from && e.to_node == to && e.status == EdgeStatus::KNOWN_FEASIBLE) {
        if (!best || e.duration_sec < best->duration_sec) best = &e;
      }
    }
    return best;
  }

  SparseEdge combineFeasibleEdges(const SparseEdge& a, const SparseEdge& b) const {
    SparseEdge out;
    out.id = static_cast<int>(edges_.size());
    out.from_node = a.from_node;
    out.to_node = b.to_node;
    out.start_pose = a.start_pose;
    out.end_pose = b.end_pose;
    out.goal_xy = b.goal_xy;
    out.goal_radius = b.goal_radius;
    out.target_yaws = b.target_yaws;
    out.trajectory = a.trajectory;
    if (!b.trajectory.empty()) {
      out.trajectory.insert(out.trajectory.end(), b.trajectory.begin() + 1, b.trajectory.end());
    }
    sparse_detail::classifyMotionProfile(
        out.trajectory, out.direction, out.segment_gears, out.path_length_m);
    out.duration_sec = a.duration_sec + b.duration_sec;
    out.traversed_cells = a.traversed_cells;
    out.traversed_cells.insert(
        out.traversed_cells.end(), b.traversed_cells.begin(), b.traversed_cells.end());
    std::sort(out.traversed_cells.begin(), out.traversed_cells.end());
    out.traversed_cells.erase(
        std::unique(out.traversed_cells.begin(), out.traversed_cells.end()),
        out.traversed_cells.end());
    out.status = EdgeStatus::KNOWN_FEASIBLE;
    out.diagnosis = a.diagnosis;
    out.diagnosis.traversed_cells = out.traversed_cells;
    out.map_stamp = a.map_stamp;
    out.map_version = a.map_version;
    return out;
  }

  std::vector<Pose2> transit_waypoints_;
  std::vector<CandidateInput> transit_targets_;
  std::unordered_map<int, std::vector<double>> transit_yaws_;
  std::vector<SparseNode> nodes_;
  std::vector<SparseEdge> edges_;
  std::vector<CandidateRouteAudit> audits_;
  GraphAuditMetrics metrics_;
};

}  // namespace ht_cost_ns
