#pragma once

#include "ht_cost/xytheta_next_station.h"
#include <memory>
#include <stdexcept>

namespace ht_cost_ns {

// Native TARE uses the disabled switch. Never expose the replay-only
// outbound proxy or a direction ablation as an execution strategy.
inline ExplorationStrategyMode executionStrategy(const std::string& name) {
  for (auto mode : {ExplorationStrategyMode::ROUND_TRIP_ONLY,
                    ExplorationStrategyMode::AREA_SUPPLEMENT,
                    ExplorationStrategyMode::DIRECTIONAL_XYTHETA})
    if (name == explorationStrategyModeName(mode)) return mode;
  throw std::invalid_argument("Invalid ht_xytheta_strategy: " + name);
}

// Published atomically with the decoded map. All arrays use its unrolled
// row/column indices, including when the GridMap circular buffer wraps.
struct ExplorationSnapshot {
  std::shared_ptr<const Map> map;
  KnownVisibilityMap visibility;
  std::vector<unsigned char> uncertain_rejected;
  std::vector<unsigned char> unmeasured_footprint;
  HtGateParams gate;
  uint64_t version = 0;
  bool measured(Pose2 pose) const {
    size_t i;
    int channel;
    if (!map || !map->cellAndChannel(pose.x, pose.y, pose.yaw, i, channel)) return false;
    const size_t n = static_cast<size_t>(map->rows) * map->cols;
    if (!unmeasured_footprint.empty())
      return unmeasured_footprint.size() == n && !unmeasured_footprint[i];
    // Offline frames may supply raw ground instead of a dilated mask.
    // Use the same conservative disk and out-of-map rule as the decoder.
    const double r = std::ceil(gate.footprint_radius / map->resolution) + 1;
    if (!(r >= 1 && r <= 101) || gate.footprint_radius < 0 ||
        visibility.observed_ground.size() != n || visibility.known_elevation_m.size() != n ||
        (!uncertain_rejected.empty() && uncertain_rejected.size() != n)) return false;
    for (int x = -int(r); x <= int(r); ++x) for (int y = -int(r); y <= int(r); ++y) {
      if (std::hypot(x, y) * map->resolution >
          gate.footprint_radius + std::sqrt(2.) * map->resolution) continue;
      const int row = int(i / map->cols) + x, col = int(i % map->cols) + y;
      if (row < 0 || col < 0 || row >= map->rows || col >= map->cols) return false;
      const size_t j = size_t(row) * map->cols + col;
      if (!visibility.observed_ground[j] || !std::isfinite(visibility.known_elevation_m[j]) ||
          (!uncertain_rejected.empty() && uncertain_rejected[j])) return false;
    }
    return true;
  }
};

// PlanningEnv numbers the two sets independently on every coverage update.
// Keep IDs separate all the way through M4's union and direct-view subtraction.
template <class ViewPoints>
std::vector<CandidateInput> tareExplorationCandidates(
    ViewPoints& views, Pose2 robot, const Map& map, const XYThetaConfig& cfg,
    int surfaces, int frontiers, bool use_frontier) {
  struct Entry { int id; Point position; size_t gain; double distance; };
  std::vector<Entry> pool;
  for (int id : views.GetViewPointCandidateIndices()) {
    if (!views.InRange(id) || views.ViewPointVisited(id) ||
        !views.ViewPointInExploringCell(id)) continue;
    const auto p = views.GetViewPointPosition(id);
    const double d = std::hypot(p.x - robot.x, p.y - robot.y);
    size_t cell;
    int channel;
    if (!std::isfinite(p.z) || d <= cfg.goal_radius || d > cfg.max_radius ||
        !map.cellAndChannel(p.x, p.y, robot.yaw, cell, channel)) continue;
    const size_t gain = views.GetViewPointCoveredPointList(id).size() +
        (use_frontier ? views.GetViewPointCoveredFrontierPointList(id).size() : 0);
    pool.push_back({id, {p.x, p.y, p.z}, gain, d});
  }

  // Bound XYtheta searches, reserving space for nearby side views, including
  // zero direct gain. Do not pre-filter unknown Q: M3 must see the occlusion.
  constexpr size_t limit = 8;
  auto by_distance = [](const Entry& a, const Entry& b) {
    return a.distance == b.distance ? a.id < b.id : a.distance < b.distance;
  };
  if (pool.size() > limit) {
    std::partial_sort(pool.begin(), pool.begin() + limit - 2, pool.end(),
        [&](const Entry& a, const Entry& b) {
          return a.gain == b.gain ? by_distance(a, b) : a.gain > b.gain;
        });
    std::partial_sort(pool.begin() + limit - 2, pool.begin() + limit, pool.end(), by_distance);
    pool.resize(limit);
  }
  std::vector<CandidateInput> result;
  auto copy_ids = [](const std::vector<int>& source, int count, std::vector<int>& dest) {
    for (int id : source) if (id >= 0 && id < count) dest.push_back(id);
  };
  for (const auto& item : pool) {
    CandidateInput candidate;
    candidate.viewpoint_id = item.id;
    candidate.position = item.position;
    copy_ids(views.GetViewPointCoveredPointList(item.id), surfaces, candidate.covered_ground_cells);
    if (use_frontier)
      copy_ids(views.GetViewPointCoveredFrontierPointList(item.id), frontiers,
               candidate.covered_frontier_cells);
    result.push_back(std::move(candidate));
  }
  return result;
}

// Shared by the ROS adapter and the standalone integration test. A selected
// goal is not publication permission. Only the rechecked prefix goes to M6.
class XYThetaExploration {
 public:
  SparseGraphConfig graph;
  M4VisibilityConfig observation;
  M5DecisionConfig scoring;
  double cycle_seconds = 0.35;

  const NextStationDecision& decision() const { return decision_; }
  const GraphAuditMetrics& metrics() const { return metrics_; }
  const std::string& reason() const { return reason_; }
  const std::vector<Pose2>& prefix() const { return prefix_; }

  bool hold(std::string reason) {
    reason_ = std::move(reason);
    decision_ = {};
    prefix_.clear();
    commitment_.clear();
    pending_scan_ = {};
    return false;
  }

  bool plan(const ExplorationSnapshot* frame, Pose2 robot,
            const std::vector<CandidateInput>& candidates, double now,
            const CollisionPredicate& collision, const ExecutionFailureMemory& failures) {
    metrics_ = {};
    cursor_ = issued_end_ = 0;
    prefix_.clear();
    if (!usable(frame)) return hold("XYTHETA_MAP_UNAVAILABLE");
    if (!acceptTime(*frame, now)) return hold("XYTHETA_MAP_STALE_OR_REWOUND");
    if (!frame->measured(robot)) return hold("XYTHETA_UNMEASURED_ANCHOR");
    const auto promotion = evaluateAnchorPromotionAtPose(
        robot, anchor_, frame->map.get(), frame->gate, collision);
    if (!promotion.promoted) return hold(promotion.reason);
    anchor_ = promotion.active_anchor;
    if (pending_scan_.cluster_id >= 0 && frame->map->stamp > plan_stamp_ &&
        std::hypot(robot.x - decision_.selected_arrival_pose.x,
                   robot.y - decision_.selected_arrival_pose.y) <= graph.planner.goal_radius) {
      // Compare the next observed cluster against the size before this visit.
      scans_.recordCompletedScan(pending_scan_, {robot.x, robot.y, 0.0},
                                 static_cast<int>(pending_scan_.cells.size()), now);
    }
    pending_scan_ = {};
    plan_stamp_ = frame->map->stamp;
    if (candidates.empty()) return hold("XYTHETA_NO_LOCAL_CANDIDATES");
    const bool round_trip_only = scoring.strategy == ExplorationStrategyMode::ROUND_TRIP_ONLY;
    if ((!round_trip_only && scoring.strategy != ExplorationStrategyMode::AREA_SUPPLEMENT &&
         scoring.strategy != ExplorationStrategyMode::DIRECTIONAL_XYTHETA) ||
        graph.allow_active_startup_prior || observation.unlock.max_direction_score_ablation)
      return hold("XYTHETA_INVALID_EXECUTION_POLICY");

    // Per-edge limits alone multiply with the candidate count. Give M4 a
    // share, and fail closed if the aggregate wall-clock budget is exhausted.
    using Clock = std::chrono::steady_clock;
    const auto deadline = Clock::now() + std::chrono::duration<double>(cycle_seconds);
    auto bounded = graph;
    bounded.planner.max_search_seconds = std::min(
        graph.planner.max_search_seconds, cycle_seconds * 0.6 / candidates.size());
    auto m4 = observation;
    m4.unlock.max_clusters_to_evaluate = 1;
    m4.max_ring_samples_per_cluster = std::min(2, m4.max_ring_samples_per_cluster);
    m4.max_sampling_seconds = std::min(m4.max_sampling_seconds, cycle_seconds * 0.25);
    auto blocked = [&](Pose2 p, double v) {
      return Clock::now() >= deadline || (collision && collision(p, v));
    };
    auto result = decideNextStationEndToEnd(
        anchor_, {anchor_.yaw}, candidates, *frame->map, frame->visibility.known_obstacle,
        frame->visibility, frame->gate, frame->version, bounded, m4, scoring, &scans_,
        &commitment_, now, frame->uncertain_rejected, {}, {}, blocked, &failures);
    metrics_ = result.m3_graph.metrics();
    if (Clock::now() >= deadline) return hold("XYTHETA_CYCLE_TIMEOUT");
    // ROUND_TRIP_ONLY deliberately skips the M4 stage.
    if (!round_trip_only && !result.m4_result.valid_input) return hold(result.m4_result.error_reason);
    decision_ = std::move(result.m5_decision);
    if (!decision_.has_target) {
      if (metrics_.search_timeout_count) return hold("XYTHETA_SEARCH_TIMEOUT");
      return hold(decision_.decision_reason);
    }
    if (decision_.selected_outbound_trajectory.size() < 2 ||
        decision_.selected_return_trajectory.empty()) return hold("XYTHETA_EMPTY_ROUTE");
    // Rolling grid indices and Tier-2 IDs are recycled. Match the next
    // commitment by world position, never by an index from a previous map.
    auto committed = decision_;
    committed.selected_candidate_id = -1;
    commitment_.commit(committed, now, scoring.commitment_match_radius_m);
    if (decision_.selected_kind == DecisionCandidateKind::SUPPLEMENT_VIEWPOINT) {
      for (const auto& cluster : result.m4_result.unlock_result.all_clusters)
        if (cluster.cluster_id == decision_.selected_cluster_id) pending_scan_ = cluster;
    }
    reason_ = decision_.decision_reason;
    return true;
  }

  // Heartbeats recheck the same issued prefix, never splice the moving
  // robot back to sample #1 or renew a stale plan with a new path stamp.
  template <class MotionAllowed>
  bool verify(const ExplorationSnapshot* latest, Pose2 current, double length,
              double now, const CollisionPredicate& collision,
              const ExecutionFailureMemory& failures, MotionAllowed allowed) {
    if (!usable(latest) || !acceptTime(*latest, now))
      return hold("XYTHETA_MAP_STALE_OR_REWOUND");
    if (!decision_.has_target) return false;
    if (!latest->measured(anchor_) || !XYThetaSparseGraph::canPromoteToRetreatAnchor(
            latest->map.get(), latest->gate, current, collision) || !allowed(current, current))
      return hold("XYTHETA_CURRENT_POSE_UNSUPPORTED");
    const auto& path = decision_.selected_outbound_trajectory;
    if (!std::isfinite(length) || length <= 0) return hold("INVALID_PREFIX_LENGTH");
    // Freeze the nominal end on first issue. A heartbeat may trim the
    // executed part, but cannot authorize any extra sample.
    if (!issued_end_) {
      double distance = 0.;
      for (size_t i = 1; i < path.size(); ++i) {
        issued_end_ = i;
        distance += std::hypot(path[i].x - path[i-1].x, path[i].y - path[i-1].y);
        if (distance >= length) break;
      }
    }
    // Project only on consecutive segments. Do not jump to a later leg
    // of a loop, skip a turn, or search behind the last consumed sample.
    while (cursor_ < issued_end_) {
      const auto& a = path[cursor_];
      const auto& b = path[cursor_ + 1];
      const double dx = b.x - a.x, dy = b.y - a.y;
      const double d2 = dx * dx + dy * dy;
      if (d2 > 1e-10) {
        const double along = (current.x - a.x) * dx + (current.y - a.y) * dy;
        if (along + 1e-10 < d2) break;
        if (std::abs((current.x - a.x) * dy - (current.y - a.y) * dx) > .5 * std::sqrt(d2))
          return hold("XYTHETA_PATH_DRIFT");
      } else {
        const double turn = wrapYaw(b.yaw - a.yaw);
        if (std::hypot(current.x - a.x, current.y - a.y) > .5 ||
            wrapYaw(current.yaw - a.yaw) * turn + 1e-10 < turn * turn) break;
      }
      ++cursor_;
    }
    const auto& last = path[cursor_];
    if (std::hypot(current.x - last.x, current.y - last.y) > .5)
      return hold("XYTHETA_PATH_DRIFT");
    if (cursor_ == issued_end_) return hold("XYTHETA_PREFIX_COMPLETE");

    // Densify the actual join to the next unconsumed pose for geometry,
    // HT, failure memory and the live gate, including pure rotations.
    const auto& next = path[cursor_ + 1];
    const double dx = next.x - current.x, dy = next.y - current.y;
    const double turn = wrapYaw(next.yaw - current.yaw);
    const int steps = std::max(1, int(std::ceil(std::max(std::hypot(dx, dy), std::abs(turn)) / .05)));
    std::vector<Pose2> remaining{current};
    for (int i = 1; i < steps; ++i) {
      const double t = double(i) / steps;
      remaining.push_back({current.x + t * dx, current.y + t * dy, wrapYaw(current.yaw + t * turn)});
    }
    remaining.insert(remaining.end(), path.begin() + cursor_ + 1, path.end());
    auto checked = XYThetaSparseGraph::reverifyShortExecutionAndReturn(
        remaining, decision_.selected_return_trajectory, current, anchor_, {anchor_.yaw},
        std::numeric_limits<double>::max(), latest->map.get(), latest->gate, graph, collision,
        &failures, now, issued_end_ - cursor_ + steps - 1);
    if (!checked.ok) return hold(checked.reason);
    // The production motionSupport and heading margin remain independent
    // vetoes on both the command and its two verified escape routes.
    for (const auto* path : {&checked.verified_prefix, &checked.verified_prefix_return,
                             &checked.verified_return}) {
      if (path->empty()) return hold("XYTHETA_EMPTY_VERIFIED_PATH");
      Pose2 previous = path->front();
      for (Pose2 p : *path) {
        if (!allowed(previous, p) ||
            !successorHeadingReserve(path->front(), previous, p, graph.heading_reserve_margin,
                [&](Pose2 q) {
                  return evaluatePoseSupport(latest->map.get(), latest->gate, q.x, q.y, q.yaw)
                         == Support::KNOWN && allowed(q, q);
                })) return hold("XYTHETA_EXECUTION_GATE_REJECTED");
        previous = p;
      }
    }
    prefix_ = std::move(checked.verified_prefix);
    decision_.selected_return_trajectory = std::move(checked.verified_return);
    return true;
  }

 private:
  static bool usable(const ExplorationSnapshot* frame) {
    return frame && frame->map && frame->gate.enabled && frame->gate.ready &&
           !frame->gate.max_direction_score_ablation && detail::preparedMap(frame->map.get());
  }
  Pose2 anchor_{};
  // Remember even a frame which revokes a plan. A hold is not a new mission.
  bool acceptTime(const ExplorationSnapshot& frame, double now) {
    const double stamp = frame.map->stamp;
    if (!std::isfinite(now) || stamp < 0 || stamp > now || stamp < newest_stamp_ ||
        frame.version < newest_version_ ||
        (stamp == newest_stamp_ && frame.version != newest_version_)) return false;
    newest_stamp_ = stamp;
    newest_version_ = frame.version;
    return true;
  }
  uint64_t newest_version_ = 0;
  double newest_stamp_ = -1.;
  double plan_stamp_ = -1;
  NextStationCommitmentMemory commitment_;
  SupplementScanMemory scans_;
  MissingCluster pending_scan_;
  NextStationDecision decision_;
  GraphAuditMetrics metrics_;
  std::string reason_ = "XYTHETA_WAIT_PLAN";
  size_t cursor_ = 0, issued_end_ = 0;
  std::vector<Pose2> prefix_;
};

}  // namespace ht_cost_ns
