#pragma once

#include "ht_cost/xytheta_active_observation.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace ht_cost_ns {

enum class ExplorationStrategyMode {
  // Original outbound-only baseline: ignores return check and active supplement.
  BASELINE_OUTBOUND_ONLY,
  // M3 round-trip filter only (lambda = 0, no active supplement observation).
  ROUND_TRIP_ONLY,
  // Round-trip + area-based supplement heuristic (uses missing cell count/area
  // instead of directional connectivity unlock gain N).
  AREA_SUPPLEMENT,
  // Full method: M3 round-trip + M4 directional connectivity unlock N + M5 unified score.
  DIRECTIONAL_XYTHETA
};

inline const char* explorationStrategyModeName(ExplorationStrategyMode mode) {
  switch (mode) {
    case ExplorationStrategyMode::BASELINE_OUTBOUND_ONLY: return "BASELINE_OUTBOUND_ONLY";
    case ExplorationStrategyMode::ROUND_TRIP_ONLY: return "ROUND_TRIP_ONLY";
    case ExplorationStrategyMode::AREA_SUPPLEMENT: return "AREA_SUPPLEMENT";
    default: return "DIRECTIONAL_XYTHETA";
  }
}

enum class DecisionCandidateKind {
  ORDINARY_VIEWPOINT,
  SUPPLEMENT_VIEWPOINT
};

inline const char* decisionCandidateKindName(DecisionCandidateKind kind) {
  return kind == DecisionCandidateKind::SUPPLEMENT_VIEWPOINT
             ? "SUPPLEMENT_VIEWPOINT"
             : "ORDINARY_VIEWPOINT";
}

struct M5DecisionConfig {
  ExplorationStrategyMode strategy = ExplorationStrategyMode::DIRECTIONAL_XYTHETA;
  // Unified score: (G + lambda * r * N) / (t_go + t_return + t_obs)
  double lambda = 0.5;
  // Configurable observation dwell time t_obs (seconds); default 1.5s, settable
  // to 0.0s for pure travel-time arithmetic checks (Decision D7).
  double observation_seconds = 1.5;
  // Unified spatial cell/point resolution (meters) enforced across G and N (Decision D3).
  double gain_cell_resolution_m = 0.10;
  // Conversion weight used ONLY in AREA_SUPPLEMENT baseline mode:
  // N_area = missing_cluster_cells * area_proxy_gain_per_missing_cell.
  double area_proxy_gain_per_missing_cell = 4.0;
  // Anti-oscillation commitment hysteresis thresholds.
  bool enable_hysteresis = true;
  double switch_margin_ratio = 0.12;
  double switch_margin_abs = 0.05;
  double commitment_match_radius_m = 0.45;
  double max_commitment_hold_sec = 20.0;
  // Minimum strictly positive score required to accept a target (0.0 allows zero-gain
  // only if explicitly desired; default > 0 rejects completely zero-information moves).
  double min_acceptable_score = 1e-9;
};

struct M5CandidateInput {
  int candidate_id = -1;
  DecisionCandidateKind kind = DecisionCandidateKind::ORDINARY_VIEWPOINT;
  int target_cluster_id = -1;
  Point target_position{};
  Pose2 arrival_pose{};
  Pose2 return_terminal_pose{};
  ReturnMode return_mode = ReturnMode::NONE;
  bool outbound_feasible = false;
  bool round_trip_feasible = false;
  bool can_promote_to_anchor_p = false;
  bool require_trajectories = false;
  std::vector<Pose2> verified_outbound_trajectory;
  std::vector<Pose2> verified_return_trajectory;
  double direct_gain_g = 0.0;
  double visible_ratio_r = 0.0;
  double unlocked_gain_n = 0.0;
  double outbound_seconds = std::numeric_limits<double>::infinity();
  double return_seconds = std::numeric_limits<double>::infinity();
  // Negative means inherit M5DecisionConfig::observation_seconds.
  double observation_seconds_override = -1.0;
  // Optional resolution metadata (<= 0 means inherit config resolution).
  double gain_resolution_m = 0.0;
  double unlocked_gain_resolution_m = 0.0;
  std::string upstream_reason;
};

struct M5CandidateScoreRecord {
  int candidate_id = -1;
  DecisionCandidateKind kind = DecisionCandidateKind::ORDINARY_VIEWPOINT;
  int target_cluster_id = -1;
  Point target_position{};
  Pose2 arrival_pose{};
  ReturnMode return_mode = ReturnMode::NONE;
  bool eligible = false;
  bool selected = false;
  bool hysteresis_retained = false;
  double direct_gain_g = 0.0;
  double effective_lambda = 0.0;
  double visible_ratio_r = 0.0;
  double unlocked_gain_n = 0.0;
  double supplement_gain_term = 0.0;
  double total_gain_numerator = 0.0;
  double outbound_seconds = std::numeric_limits<double>::infinity();
  double return_seconds = std::numeric_limits<double>::infinity();
  double observation_seconds = 0.0;
  double total_seconds_denominator = std::numeric_limits<double>::infinity();
  double score = -std::numeric_limits<double>::infinity();
  std::string rejection_reason;
};

struct NextStationDecision {
  bool valid_config = false;
  bool has_target = false;
  ExplorationStrategyMode strategy = ExplorationStrategyMode::DIRECTIONAL_XYTHETA;
  int selected_candidate_id = -1;
  DecisionCandidateKind selected_kind = DecisionCandidateKind::ORDINARY_VIEWPOINT;
  int selected_cluster_id = -1;
  Point selected_target_position{};
  Pose2 selected_arrival_pose{};
  Pose2 selected_return_terminal_pose{};
  ReturnMode selected_return_mode = ReturnMode::NONE;
  bool selected_can_promote_to_anchor_p = false;
  bool hysteresis_held_previous = false;
  double selected_score = -std::numeric_limits<double>::infinity();
  double best_raw_score = -std::numeric_limits<double>::infinity();
  int best_raw_candidate_id = -1;
  std::vector<Pose2> selected_outbound_trajectory;
  std::vector<Pose2> selected_return_trajectory;
  std::vector<M5CandidateScoreRecord> candidate_records;
  int eligible_count = 0;
  int rejected_count = 0;
  std::string decision_reason;
  double elapsed_seconds = 0.0;
};

// Lightweight hysteresis memory preventing flip-flopping between nearly-tied
// candidates across consecutive planning cycles.
class NextStationCommitmentMemory {
 public:
  struct CommittedTarget {
    bool active = false;
    int candidate_id = -1;
    DecisionCandidateKind kind = DecisionCandidateKind::ORDINARY_VIEWPOINT;
    Point position{};
    double committed_at_sec = 0.0;
    double last_score = 0.0;
  };

  void clear() { current_ = {}; }

  void commit(const NextStationDecision& decision, double now_sec) {
    if (!decision.has_target || !std::isfinite(now_sec)) {
      current_ = {};
      return;
    }
    if (current_.active && matches(current_, decision.selected_candidate_id,
                                   decision.selected_target_position, 0.45)) {
      current_.candidate_id = decision.selected_candidate_id;
      current_.kind = decision.selected_kind;
      current_.position = decision.selected_target_position;
      current_.last_score = decision.selected_score;
      return;
    }
    current_.active = true;
    current_.candidate_id = decision.selected_candidate_id;
    current_.kind = decision.selected_kind;
    current_.position = decision.selected_target_position;
    current_.committed_at_sec = now_sec;
    current_.last_score = decision.selected_score;
  }

  static bool matches(const CommittedTarget& committed,
                      int candidate_id,
                      Point pos,
                      double match_radius_m) {
    if (!committed.active) return false;
    if (committed.candidate_id >= 0 && candidate_id == committed.candidate_id) {
      return true;
    }
    return std::hypot(committed.position.x - pos.x, committed.position.y - pos.y) <=
           match_radius_m;
  }

  const CommittedTarget& current() const { return current_; }

 private:
  CommittedTarget current_{};
};

// Decision D6 & D7: Decide whether arriving at pose B (after confirming K) can
// safely promote B to the new retreat anchor P' so exploration proceeds directly
// toward Q without mechanically reversing back to old P.
struct AnchorPromotionResult {
  bool promoted = false;
  Pose2 active_anchor{};
  std::string reason;
};

inline AnchorPromotionResult evaluateAnchorPromotionAtPose(
    Pose2 current_pose,
    Pose2 previous_anchor_p,
    const Map* map,
    const HtGateParams& gate_params,
    const CollisionPredicate& collision_fn = {}) {
  AnchorPromotionResult res;
  res.active_anchor = previous_anchor_p;
  if (!gate_params.enabled || !gate_params.ready ||
      gate_params.max_direction_score_ablation || !detail::preparedMap(map)) {
    res.reason = "KEEP_OLD_ANCHOR_MAP_UNREADY";
    return res;
  }
  if (!XYThetaSparseGraph::canPromoteToRetreatAnchor(map, gate_params, current_pose,
                                                     collision_fn)) {
    res.reason = "KEEP_OLD_ANCHOR_NOT_MEASURED_KNOWN";
    return res;
  }
  res.promoted = true;
  res.active_anchor = {current_pose.x, current_pose.y, wrapYaw(current_pose.yaw)};
  res.reason = "PROMOTED_VERIFIED_KNOWN_ANCHOR";
  return res;
}

namespace m5_detail {

inline bool decisionConfigValid(const M5DecisionConfig& cfg) {
  if (!std::isfinite(cfg.lambda) || cfg.lambda < 0.0) return false;
  if (!std::isfinite(cfg.observation_seconds) || cfg.observation_seconds < 0.0) return false;
  if (!std::isfinite(cfg.gain_cell_resolution_m) || cfg.gain_cell_resolution_m <= 0.0) {
    return false;
  }
  if (!std::isfinite(cfg.area_proxy_gain_per_missing_cell) ||
      cfg.area_proxy_gain_per_missing_cell < 0.0) {
    return false;
  }
  if (!std::isfinite(cfg.switch_margin_ratio) || cfg.switch_margin_ratio < 0.0 ||
      !std::isfinite(cfg.switch_margin_abs) || cfg.switch_margin_abs < 0.0 ||
      !std::isfinite(cfg.commitment_match_radius_m) || cfg.commitment_match_radius_m < 0.0 ||
      !std::isfinite(cfg.max_commitment_hold_sec) || cfg.max_commitment_hold_sec < 0.0 ||
      !std::isfinite(cfg.min_acceptable_score) || cfg.min_acceptable_score < 0.0) {
    return false;
  }
  return true;
}

}  // namespace m5_detail

// Core M5 unified scorer & selector: evaluates ordinary candidates A and
// supplement candidates B with the exact same formula, validates units and
// non-positive denominators, applies optional commitment hysteresis, and
// outputs full per-candidate score breakdown and rejection reasons.
inline NextStationDecision selectNextStation(
    const std::vector<M5CandidateInput>& candidates,
    const M5DecisionConfig& cfg = {},
    NextStationCommitmentMemory* commitment = nullptr,
    double now_sec = 0.0) {
  const auto started = std::chrono::steady_clock::now();
  NextStationDecision out;
  out.strategy = cfg.strategy;

  if (!m5_detail::decisionConfigValid(cfg)) {
    out.valid_config = false;
    out.decision_reason = "INVALID_M5_CONFIG";
    return out;
  }
  out.valid_config = true;

  if (candidates.empty()) {
    out.decision_reason = "NO_CANDIDATES_PROVIDED";
    if (commitment) commitment->clear();
    out.elapsed_seconds =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
    return out;
  }

  out.candidate_records.reserve(candidates.size());
  std::vector<size_t> eligible_indices;

  for (size_t i = 0; i < candidates.size(); ++i) {
    const auto& c = candidates[i];
    M5CandidateScoreRecord rec;
    rec.candidate_id = c.candidate_id;
    rec.kind = c.kind;
    rec.target_cluster_id = c.target_cluster_id;
    rec.target_position = c.target_position;
    rec.arrival_pose = c.arrival_pose;
    rec.return_mode = c.return_mode;
    rec.direct_gain_g = c.direct_gain_g;
    rec.visible_ratio_r = c.visible_ratio_r;
    rec.unlocked_gain_n = c.unlocked_gain_n;
    rec.outbound_seconds = c.outbound_seconds;
    rec.return_seconds = c.return_seconds;

    auto reject = [&](const std::string& reason) {
      rec.eligible = false;
      rec.rejection_reason = reason;
      ++out.rejected_count;
      out.candidate_records.push_back(std::move(rec));
    };

    // 1. Strategy-level feasibility gates
    if (cfg.strategy == ExplorationStrategyMode::BASELINE_OUTBOUND_ONLY) {
      if (c.kind == DecisionCandidateKind::SUPPLEMENT_VIEWPOINT) {
        reject("IGNORED_BY_BASELINE_NO_SUPPLEMENT");
        continue;
      }
      if (!c.outbound_feasible) {
        reject(c.upstream_reason.empty() ? "REJECTED_OUTBOUND_INFEASIBLE" : c.upstream_reason);
        continue;
      }
      if (c.require_trajectories && c.verified_outbound_trajectory.empty()) {
        reject("REJECTED_MISSING_OUTBOUND_TRAJECTORY");
        continue;
      }
    } else {
      if (cfg.strategy == ExplorationStrategyMode::ROUND_TRIP_ONLY &&
          c.kind == DecisionCandidateKind::SUPPLEMENT_VIEWPOINT) {
        reject("IGNORED_BY_ROUND_TRIP_ONLY_STRATEGY");
        continue;
      }
      if (!c.round_trip_feasible) {
        reject(c.upstream_reason.empty() ? "REJECTED_NOT_ROUND_TRIP_VERIFIED" : c.upstream_reason);
        continue;
      }
      if (c.require_trajectories &&
          (c.verified_outbound_trajectory.empty() || c.verified_return_trajectory.empty())) {
        reject("REJECTED_MISSING_VERIFIED_TRAJECTORY");
        continue;
      }
    }

    // 2. Unit & resolution consistency check (Decision D3)
    if (c.gain_resolution_m > 0.0 &&
        (!std::isfinite(c.gain_resolution_m) ||
         std::abs(c.gain_resolution_m - cfg.gain_cell_resolution_m) > 1e-6)) {
      reject("REJECTED_GAIN_RESOLUTION_MISMATCH");
      continue;
    }
    if (c.unlocked_gain_resolution_m > 0.0 &&
        (!std::isfinite(c.unlocked_gain_resolution_m) ||
         std::abs(c.unlocked_gain_resolution_m - cfg.gain_cell_resolution_m) > 1e-6)) {
      reject("REJECTED_UNLOCKED_RESOLUTION_MISMATCH");
      continue;
    }

    // 3. Validate numeric domains (reject NaN/Inf, negative gains, out-of-range r, non-positive denom)
    if (!std::isfinite(c.direct_gain_g) || c.direct_gain_g < 0.0) {
      reject("REJECTED_INVALID_DIRECT_GAIN");
      continue;
    }
    if (!std::isfinite(c.visible_ratio_r) || c.visible_ratio_r < 0.0 ||
        c.visible_ratio_r > 1.0) {
      reject("REJECTED_INVALID_VISIBLE_RATIO");
      continue;
    }
    if (!std::isfinite(c.unlocked_gain_n) || c.unlocked_gain_n < 0.0) {
      reject("REJECTED_INVALID_UNLOCKED_GAIN");
      continue;
    }
    if (!std::isfinite(c.outbound_seconds) || c.outbound_seconds < 0.0) {
      reject("REJECTED_INVALID_OUTBOUND_TIME");
      continue;
    }
    const double eff_return =
        (cfg.strategy == ExplorationStrategyMode::BASELINE_OUTBOUND_ONLY)
            ? 0.0
            : c.return_seconds;
    if (!std::isfinite(eff_return) || eff_return < 0.0) {
      reject("REJECTED_INVALID_RETURN_TIME");
      continue;
    }
    const double eff_obs = (c.observation_seconds_override >= 0.0)
                               ? c.observation_seconds_override
                               : cfg.observation_seconds;
    if (!std::isfinite(eff_obs) || eff_obs < 0.0) {
      reject("REJECTED_INVALID_OBSERVATION_TIME");
      continue;
    }

    const double denom = c.outbound_seconds + eff_return + eff_obs;
    if (!std::isfinite(denom) || denom <= 0.0) {
      reject("REJECTED_NON_POSITIVE_DENOMINATOR");
      continue;
    }

    const double eff_lambda =
        (cfg.strategy == ExplorationStrategyMode::BASELINE_OUTBOUND_ONLY ||
         cfg.strategy == ExplorationStrategyMode::ROUND_TRIP_ONLY)
            ? 0.0
            : cfg.lambda;
    const double supp_term = eff_lambda * c.visible_ratio_r * c.unlocked_gain_n;
    const double numer = c.direct_gain_g + supp_term;
    const double score = numer / denom;
    if (!std::isfinite(score)) {
      reject("REJECTED_NON_FINITE_SCORE");
      continue;
    }
    if (score < cfg.min_acceptable_score) {
      reject("REJECTED_BELOW_MIN_SCORE");
      continue;
    }

    rec.eligible = true;
    rec.effective_lambda = eff_lambda;
    rec.supplement_gain_term = supp_term;
    rec.total_gain_numerator = numer;
    rec.return_seconds = eff_return;
    rec.observation_seconds = eff_obs;
    rec.total_seconds_denominator = denom;
    rec.score = score;
    ++out.eligible_count;
    eligible_indices.push_back(i);
    out.candidate_records.push_back(std::move(rec));
  }

  if (eligible_indices.empty()) {
    out.has_target = false;
    bool any_deferred = false;
    for (const auto& r : out.candidate_records) {
      if (r.rejection_reason.find("DEFERRED") != std::string::npos) {
        any_deferred = true;
        break;
      }
    }
    out.decision_reason =
        any_deferred ? "NO_VALID_CANDIDATE_ONLY_DEFERRED_REMAIN"
                     : "NO_VALID_ROUND_TRIP_CANDIDATE";
    if (commitment) commitment->clear();
    out.elapsed_seconds =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
    return out;
  }

  // Deterministic ranking of best raw eligible candidate.
  auto betterIdx = [&](size_t a, size_t b) {
    const auto& ra = out.candidate_records[a];
    const auto& rb = out.candidate_records[b];
    if (std::abs(ra.score - rb.score) > 1e-12) return ra.score > rb.score;
    if (std::abs(ra.total_seconds_denominator - rb.total_seconds_denominator) > 1e-9) {
      return ra.total_seconds_denominator < rb.total_seconds_denominator;
    }
    return ra.candidate_id < rb.candidate_id;
  };
  size_t best_idx = eligible_indices.front();
  for (size_t idx : eligible_indices) {
    if (betterIdx(idx, best_idx)) best_idx = idx;
  }
  out.best_raw_candidate_id = out.candidate_records[best_idx].candidate_id;
  out.best_raw_score = out.candidate_records[best_idx].score;

  // Optional anti-oscillation hysteresis check against previously committed target.
  size_t chosen_idx = best_idx;
  if (cfg.enable_hysteresis && commitment && commitment->current().active &&
      std::isfinite(now_sec)) {
    const auto& prev = commitment->current();
    const bool within_hold_time =
        now_sec >= prev.committed_at_sec &&
        (now_sec - prev.committed_at_sec) <= cfg.max_commitment_hold_sec;
    if (within_hold_time) {
      size_t prev_match_idx = candidates.size();
      for (size_t idx : eligible_indices) {
        const auto& rec = out.candidate_records[idx];
        if (NextStationCommitmentMemory::matches(
                prev, rec.candidate_id, rec.target_position, cfg.commitment_match_radius_m)) {
          if (prev_match_idx == candidates.size() || betterIdx(idx, prev_match_idx)) {
            prev_match_idx = idx;
          }
        }
      }
      if (prev_match_idx < candidates.size() && prev_match_idx != best_idx) {
        const double prev_score = out.candidate_records[prev_match_idx].score;
        const double best_score = out.candidate_records[best_idx].score;
        const double required_to_switch =
            prev_score * (1.0 + cfg.switch_margin_ratio) + cfg.switch_margin_abs;
        if (best_score < required_to_switch) {
          chosen_idx = prev_match_idx;
          out.hysteresis_held_previous = true;
          out.candidate_records[chosen_idx].hysteresis_retained = true;
        }
      }
    }
  }

  auto& chosen_rec = out.candidate_records[chosen_idx];
  const auto& chosen_in = candidates[chosen_idx];
  chosen_rec.selected = true;
  out.has_target = true;
  out.selected_candidate_id = chosen_rec.candidate_id;
  out.selected_kind = chosen_rec.kind;
  out.selected_cluster_id = chosen_rec.target_cluster_id;
  out.selected_target_position = chosen_rec.target_position;
  out.selected_arrival_pose = chosen_in.arrival_pose;
  out.selected_return_terminal_pose = chosen_in.return_terminal_pose;
  out.selected_return_mode = chosen_in.return_mode;
  out.selected_can_promote_to_anchor_p = chosen_in.can_promote_to_anchor_p;
  out.selected_score = chosen_rec.score;
  out.selected_outbound_trajectory = chosen_in.verified_outbound_trajectory;
  out.selected_return_trajectory = chosen_in.verified_return_trajectory;
  if (out.hysteresis_held_previous) {
    out.decision_reason = "SELECTED_BY_HYSTERESIS_COMMITMENT";
  } else if (out.selected_kind == DecisionCandidateKind::SUPPLEMENT_VIEWPOINT) {
    out.decision_reason = "SELECTED_SUPPLEMENT_OBSERVATION";
  } else {
    out.decision_reason = "SELECTED_ORDINARY_EXPLORATION";
  }

  if (commitment) {
    commitment->commit(out, now_sec);
  }

  out.elapsed_seconds =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
  return out;
}

// End-to-end Stage 1 -> Stage 2 -> Stage 3 (M3 -> M4 -> M5) unified pipeline!
// Feeds real M3 sparse road network audits and real M4 supplement evaluations
// into M5 under any of the four strategy modes (plus M4 direction ablation).
struct FullExplorationStepResult {
  XYThetaSparseGraph m3_graph;
  M4ActiveObservationResult m4_result;
  NextStationDecision m5_decision;
  double total_elapsed_seconds = 0.0;
};

inline FullExplorationStepResult decideNextStationEndToEnd(
    Pose2 anchor_p,
    const std::vector<double>& anchor_compatible_yaws,
    const std::vector<CandidateInput>& raw_candidates,
    const Map& base_map,
    const std::vector<unsigned char>& occupied,
    const KnownVisibilityMap& vis_map,
    const HtGateParams& formal_gate,
    uint64_t map_version,
    const SparseGraphConfig& graph_cfg,
    const M4VisibilityConfig& m4_cfg,
    const M5DecisionConfig& m5_cfg,
    const SupplementScanMemory* scan_memory = nullptr,
    NextStationCommitmentMemory* commitment = nullptr,
    double now_sec = 0.0,
    const std::vector<unsigned char>& uncertain_rejected = {},
    const std::vector<int>& already_counted_ground_cells = {},
    const std::vector<int>& already_counted_frontier_cells = {},
    const CollisionPredicate& collision_fn = {},
    const ExecutionFailureMemory* failures = nullptr,
    const std::vector<Pose2>& transit_waypoints = {}) {
  const auto started = std::chrono::steady_clock::now();
  FullExplorationStepResult res;

  if (formal_gate.max_direction_score_ablation) {
    res.m5_decision.valid_config = false;
    res.m5_decision.decision_reason = "FORMAL_GATE_MUST_NOT_USE_ABLATION";
    return res;
  }

  // Stage 1 (M3): Build formal sparse road network & verify outbound + return heading continuity.
  res.m3_graph.evaluateCandidatesFromAnchor(
      anchor_p, anchor_compatible_yaws, raw_candidates, &base_map, formal_gate,
      map_version, graph_cfg, collision_fn, failures, now_sec, transit_waypoints);

  // Stage 2 (M4): Run active supplement evaluation when strategy uses supplement observations.
  std::unordered_map<int, SupplementCandidate> best_tier1_supp_by_vid;
  std::vector<SupplementCandidate> tier2_supps;

  if (m5_cfg.strategy == ExplorationStrategyMode::DIRECTIONAL_XYTHETA) {
    if (m4_cfg.unlock.max_direction_score_ablation) {
      // Benefit-estimation-only ablation: discover blocked missing clusters K
      // using max-over-8-directions on a disposable read-only graph copy, while
      // formal M3 (res.m3_graph) and all Tier-1/Tier-2 B verification strictly
      // keep real vehicle headings (formal_gate.max_direction_score_ablation = false)!
      HtGateParams ab_gate = formal_gate;
      ab_gate.max_direction_score_ablation = true;
      XYThetaSparseGraph ab_discovery_graph;
      ab_discovery_graph.evaluateCandidatesFromAnchor(
          anchor_p, anchor_compatible_yaws, raw_candidates, &base_map, ab_gate,
          map_version, graph_cfg, collision_fn, failures, now_sec, transit_waypoints);

      // Run M4a unlock evaluation using ab_discovery_graph's clusters, then
      // evaluate Tier-1 (from formal res.m3_graph) and Tier-2 (verified under formal_gate)!
      res.m4_result.unlock_result = evaluateMissingRegionUnlockBenefits(
          anchor_p, anchor_compatible_yaws, raw_candidates, ab_discovery_graph,
          base_map, occupied, formal_gate, graph_cfg, m4_cfg.unlock,
          uncertain_rejected, already_counted_ground_cells,
          already_counted_frontier_cells, collision_fn, failures, now_sec,
          transit_waypoints);
      res.m4_result.valid_input = res.m4_result.unlock_result.valid_input;

      std::unordered_map<int, const CandidateInput*> cand_by_id;
      for (const auto& c : raw_candidates) cand_by_id[c.viewpoint_id] = &c;
      for (const auto& unlock : res.m4_result.unlock_result.cluster_evaluations) {
        if (unlock.suppressed || unlock.unlocked_potential_gain_n <= 0.0) continue;
        for (const auto& aud : res.m3_graph.audits()) {
          if (!aud.round_trip_feasible) continue;
          const auto it = cand_by_id.find(aud.viewpoint_id);
          if (it == cand_by_id.end()) continue;
          const CandidateInput& cand = *it->second;
          if (scan_memory &&
              scan_memory->isPoseSuppressed(unlock.cluster, cand.position, now_sec, m4_cfg)) {
            continue;
          }
          int vis_cnt = 0;
          const double r = computeVisibleMissingRatio(
              vis_map, aud.arrival_pose, unlock.cluster, m4_cfg, &vis_cnt);
          if (r < m4_cfg.min_visible_ratio) continue;
          const double net_n = unlockedGainDeductingDirectView(unlock, &cand);
          if (net_n <= 0.0) continue;
          const SparseEdge* out_e = res.m3_graph.edgeById(aud.outbound_edge_id);
          const SparseEdge* ret_e = res.m3_graph.edgeById(aud.return_edge_id);
          if (!out_e || !ret_e) continue;
          SupplementCandidate sc;
          sc.synthetic_viewpoint_id = cand.viewpoint_id;
          sc.from_existing_candidate = true;
          sc.existing_viewpoint_id = cand.viewpoint_id;
          sc.target_cluster_id = unlock.cluster_id;
          sc.position = cand.position;
          sc.arrival_pose = aud.arrival_pose;
          sc.return_terminal_pose = aud.return_terminal_pose;
          sc.return_mode = aud.return_mode;
          sc.outbound_seconds = aud.outbound_seconds;
          sc.return_seconds = aud.return_seconds;
          sc.verified_outbound_trajectory = out_e->trajectory;
          sc.verified_return_trajectory = ret_e->trajectory;
          sc.direct_gain_g = cand.direct_gain_cells;
          sc.visible_ratio_r = r;
          sc.unlocked_gain_n = net_n;
          sc.visible_missing_cell_count = vis_cnt;
          sc.round_trip_feasible = true;
          sc.can_promote_to_anchor_p = XYThetaSparseGraph::canPromoteToRetreatAnchor(
              &base_map, formal_gate, aud.arrival_pose, collision_fn);
          res.m4_result.supplement_candidates.push_back(sc);
          ++res.m4_result.tier1_reused_count;
        }
      }
    } else {
      res.m4_result = evaluateActiveSupplementObservations(
          anchor_p, anchor_compatible_yaws, raw_candidates, res.m3_graph, base_map,
          occupied, vis_map, formal_gate, map_version, graph_cfg, m4_cfg,
          scan_memory, now_sec, uncertain_rejected, already_counted_ground_cells,
          already_counted_frontier_cells, collision_fn, failures, transit_waypoints);
    }
    for (const auto& sc : res.m4_result.supplement_candidates) {
      if (sc.from_existing_candidate) {
        auto it = best_tier1_supp_by_vid.find(sc.existing_viewpoint_id);
        if (it == best_tier1_supp_by_vid.end() ||
            (sc.visible_ratio_r * sc.unlocked_gain_n) >
                (it->second.visible_ratio_r * it->second.unlocked_gain_n)) {
          best_tier1_supp_by_vid[sc.existing_viewpoint_id] = sc;
        }
      } else {
        tier2_supps.push_back(sc);
      }
    }
  } else if (m5_cfg.strategy == ExplorationStrategyMode::AREA_SUPPLEMENT) {
    // Area-based supplement baseline: clusters all M3 missing regions by area
    // WITHOUT evaluating directional connectivity unlock N! Uses area proxy
    // N_area = missing_cells * area_proxy_gain_per_missing_cell.
    res.m4_result.valid_input = true;
    res.m4_result.unlock_result.valid_input = true;
    res.m4_result.unlock_result.all_clusters =
        clusterMissingRegions(res.m3_graph, base_map, raw_candidates, m4_cfg.unlock);
    // Also detect any in-window unobserved pockets when directional block made M3
    // reject Q directly: find any unobserved physical_valid==0 patch inside map
    // if all_clusters is empty so the area-based heuristic faithfully chases
    // missing area even when directional connectivity is blocked!
    if (res.m4_result.unlock_result.all_clusters.empty() && detail::preparedMap(&base_map)) {
      MissingCluster raw_unobs;
      raw_unobs.cluster_id = 0;
      double sx = 0.0, sy = 0.0;
      const int margin =
          static_cast<int>(std::ceil(formal_gate.footprint_radius / base_map.resolution)) + 2;
      for (int r = margin; r < base_map.rows - margin; ++r) {
        for (int c = margin; c < base_map.cols - margin; ++c) {
          const size_t idx = static_cast<size_t>(r) * base_map.cols + c;
          if (!base_map.physical_valid[idx] &&
              (occupied.empty() || !occupied[idx])) {
            double wx = 0.0, wy = 0.0;
            cellCenterWorld(base_map, r, c, wx, wy);
            raw_unobs.cells.push_back({r, c, wx, wy});
            sx += wx;
            sy += wy;
          }
        }
      }
      if (!raw_unobs.cells.empty()) {
        raw_unobs.centroid = {sx / raw_unobs.cells.size(), sy / raw_unobs.cells.size(), 0.0};
        raw_unobs.area_m2 =
            raw_unobs.cells.size() * base_map.resolution * base_map.resolution;
        res.m4_result.unlock_result.all_clusters.push_back(std::move(raw_unobs));
      }
    }

    for (const auto& cluster : res.m4_result.unlock_result.all_clusters) {
      const double n_area =
          static_cast<double>(cluster.cells.size()) * m5_cfg.area_proxy_gain_per_missing_cell;
      for (size_t i = 0; i < res.m3_graph.audits().size() && i < raw_candidates.size(); ++i) {
        const auto& aud = res.m3_graph.audits()[i];
        const auto& cand = raw_candidates[i];
        if (!aud.round_trip_feasible) continue;
        if (scan_memory &&
            scan_memory->isPoseSuppressed(cluster, cand.position, now_sec, m4_cfg)) {
          ++res.m4_result.suppressed_repeat_pose_count;
          continue;
        }
        int vis_cnt = 0;
        const double r = computeVisibleMissingRatio(
            vis_map, aud.arrival_pose, cluster, m4_cfg, &vis_cnt);
        if (r < m4_cfg.min_visible_ratio) continue;
        const SparseEdge* out_e = res.m3_graph.edgeById(aud.outbound_edge_id);
        const SparseEdge* ret_e = res.m3_graph.edgeById(aud.return_edge_id);
        if (!out_e || !ret_e) continue;

        SupplementCandidate sc;
        sc.synthetic_viewpoint_id = cand.viewpoint_id;
        sc.from_existing_candidate = true;
        sc.existing_viewpoint_id = cand.viewpoint_id;
        sc.target_cluster_id = cluster.cluster_id;
        sc.position = cand.position;
        sc.arrival_pose = aud.arrival_pose;
        sc.return_terminal_pose = aud.return_terminal_pose;
        sc.return_mode = aud.return_mode;
        sc.outbound_seconds = aud.outbound_seconds;
        sc.return_seconds = aud.return_seconds;
        sc.verified_outbound_trajectory = out_e->trajectory;
        sc.verified_return_trajectory = ret_e->trajectory;
        sc.direct_gain_g = cand.direct_gain_cells;
        sc.visible_ratio_r = r;
        sc.unlocked_gain_n = n_area;
        sc.visible_missing_cell_count = vis_cnt;
        sc.round_trip_feasible = true;
        sc.can_promote_to_anchor_p = XYThetaSparseGraph::canPromoteToRetreatAnchor(
            &base_map, formal_gate, aud.arrival_pose, collision_fn);
        auto it = best_tier1_supp_by_vid.find(sc.existing_viewpoint_id);
        if (it == best_tier1_supp_by_vid.end() ||
            (sc.visible_ratio_r * sc.unlocked_gain_n) >
                (it->second.visible_ratio_r * it->second.unlocked_gain_n)) {
          best_tier1_supp_by_vid[sc.existing_viewpoint_id] = sc;
        }
      }
    }
  }

  // Assemble unified M5 candidate pool without duplicating Tier-1 upgraded candidates.
  std::vector<M5CandidateInput> m5_inputs;
  m5_inputs.reserve(raw_candidates.size() + tier2_supps.size());

  for (size_t i = 0; i < res.m3_graph.audits().size() && i < raw_candidates.size(); ++i) {
    const auto& aud = res.m3_graph.audits()[i];
    const auto& cand = raw_candidates[i];
    const SparseEdge* out_e = res.m3_graph.edgeById(aud.outbound_edge_id);
    const SparseEdge* ret_e = res.m3_graph.edgeById(aud.return_edge_id);

    M5CandidateInput mi;
    mi.candidate_id = cand.viewpoint_id;
    mi.target_position = cand.position;
    mi.arrival_pose = aud.arrival_pose;
    mi.return_terminal_pose = aud.return_terminal_pose;
    mi.return_mode = aud.return_mode;
    mi.outbound_feasible = (aud.outbound_status == EdgeStatus::KNOWN_FEASIBLE);
    mi.round_trip_feasible = aud.round_trip_feasible;
    mi.require_trajectories = true;
    mi.outbound_seconds = aud.outbound_seconds;
    mi.return_seconds = aud.return_seconds;
    mi.upstream_reason = aud.summary_reason;

    const auto tokens = m4_detail::candidateGainTokens(cand);
    mi.direct_gain_g = !tokens.empty()
                           ? static_cast<double>(tokens.size())
                           : cand.direct_gain_cells;

    if (out_e && !out_e->trajectory.empty()) {
      mi.verified_outbound_trajectory = out_e->trajectory;
    }
    if (ret_e && !ret_e->trajectory.empty()) {
      mi.verified_return_trajectory = ret_e->trajectory;
    }
    if (aud.round_trip_feasible) {
      mi.can_promote_to_anchor_p = XYThetaSparseGraph::canPromoteToRetreatAnchor(
          &base_map, formal_gate, aud.arrival_pose, collision_fn);
    }

    auto sit = best_tier1_supp_by_vid.find(cand.viewpoint_id);
    if (sit != best_tier1_supp_by_vid.end()) {
      mi.kind = DecisionCandidateKind::SUPPLEMENT_VIEWPOINT;
      mi.target_cluster_id = sit->second.target_cluster_id;
      mi.visible_ratio_r = sit->second.visible_ratio_r;
      mi.unlocked_gain_n = sit->second.unlocked_gain_n;
    } else {
      mi.kind = DecisionCandidateKind::ORDINARY_VIEWPOINT;
      mi.visible_ratio_r = 0.0;
      mi.unlocked_gain_n = 0.0;
    }
    m5_inputs.push_back(std::move(mi));
  }

  for (const auto& sc : tier2_supps) {
    M5CandidateInput mi;
    mi.candidate_id = sc.synthetic_viewpoint_id;
    mi.kind = DecisionCandidateKind::SUPPLEMENT_VIEWPOINT;
    mi.target_cluster_id = sc.target_cluster_id;
    mi.target_position = sc.position;
    mi.arrival_pose = sc.arrival_pose;
    mi.return_terminal_pose = sc.return_terminal_pose;
    mi.return_mode = sc.return_mode;
    mi.outbound_feasible = true;
    mi.round_trip_feasible = sc.round_trip_feasible;
    mi.can_promote_to_anchor_p = sc.can_promote_to_anchor_p;
    mi.require_trajectories = true;
    mi.verified_outbound_trajectory = sc.verified_outbound_trajectory;
    mi.verified_return_trajectory = sc.verified_return_trajectory;
    mi.direct_gain_g = sc.direct_gain_g;
    mi.visible_ratio_r = sc.visible_ratio_r;
    mi.unlocked_gain_n = sc.unlocked_gain_n;
    mi.outbound_seconds = sc.outbound_seconds;
    mi.return_seconds = sc.return_seconds;
    m5_inputs.push_back(std::move(mi));
  }

  // Stage 3 (M5): Run unified scorer & selector.
  res.m5_decision = selectNextStation(m5_inputs, m5_cfg, commitment, now_sec);
  res.total_elapsed_seconds =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
  return res;
}

}  // namespace ht_cost_ns
