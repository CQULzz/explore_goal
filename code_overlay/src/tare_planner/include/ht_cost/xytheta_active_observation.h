#pragma once

#include "ht_cost/xytheta_sparse_graph.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <queue>
#include <set>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace ht_cost_ns {

struct MissingCluster {
  int cluster_id = -1;
  std::vector<GridCell> cells;
  Point centroid{};
  double area_m2 = 0.0;
  std::vector<int> blocked_viewpoint_ids;
  double blocked_gain_hint = 0.0;
};

struct M4UnlockConfig {
  // Spatial clustering radius in grid cells (Chebyshev neighborhood) for
  // merging adjacent blocking missing footprint cells into one region K_i.
  int cluster_connect_radius_cells = 2;
  // Cap on how many top-ranked clusters K_i undergo counterfactual search.
  int max_clusters_to_evaluate = 4;
  // Receptive-field half-window W for neural ht_valid recovery (W = 25 matches
  // the 51x51 support filter in tools/ht_cupy_bridge/ht_support.py).
  int neural_context_half_window_cells = 25;
  double neural_context_min_ratio = 0.90;
  // Hypothetical traversability probability assigned ONLY inside the single
  // relaxed cluster K_i (and non-finite NaN channels of K_i-recovered context).
  float hypothetical_traversable_prob = 0.90f;
  // Ablation switch applied ONLY inside counterfactual benefit estimation
  // (max over 8 directional channels). Formal M3 / M6 paths never enable this.
  bool max_direction_score_ablation = false;
  // Optional compute cap for multi-cluster counterfactual evaluation (seconds).
  double max_total_eval_seconds = 1.5;
};

struct ClusterUnlockEvaluation {
  int cluster_id = -1;
  MissingCluster cluster;
  std::vector<int> newly_unlocked_viewpoint_ids;
  std::vector<int> outbound_only_unlocked_viewpoint_ids;
  std::vector<int64_t> deduplicated_unlocked_tokens;
  double unlocked_potential_gain_n = 0.0;
  int recovered_context_cell_count = 0;
  bool suppressed = false;
  std::string suppression_reason;
};

struct M4UnlockResult {
  bool valid_input = false;
  std::string error_reason;
  std::vector<MissingCluster> all_clusters;
  std::vector<ClusterUnlockEvaluation> cluster_evaluations;
  int truncated_cluster_count = 0;
  int suppressed_cluster_count = 0;
  double elapsed_seconds = 0.0;
};

namespace m4_detail {

inline int64_t encodeGroundToken(int cell_id) {
  return (int64_t(0) << 48) | static_cast<int64_t>(static_cast<uint32_t>(cell_id));
}

inline int64_t encodeFrontierToken(int cell_id) {
  return (int64_t(1) << 48) | static_cast<int64_t>(static_cast<uint32_t>(cell_id));
}

inline std::vector<int64_t> encodeTokenLists(const std::vector<int>& ground_cells,
                                             const std::vector<int>& frontier_cells) {
  std::vector<int64_t> out;
  out.reserve(ground_cells.size() + frontier_cells.size());
  for (int id : ground_cells) out.push_back(encodeGroundToken(id));
  for (int id : frontier_cells) out.push_back(encodeFrontierToken(id));
  std::sort(out.begin(), out.end());
  out.erase(std::unique(out.begin(), out.end()), out.end());
  return out;
}

inline std::vector<int64_t> candidateGainTokens(const CandidateInput& c) {
  return encodeTokenLists(c.covered_ground_cells, c.covered_frontier_cells);
}

inline bool configValid(const M4UnlockConfig& cfg, double min_probability) {
  if (cfg.cluster_connect_radius_cells < 1 || cfg.max_clusters_to_evaluate < 1 ||
      cfg.neural_context_half_window_cells < 0) {
    return false;
  }
  if (!std::isfinite(cfg.neural_context_min_ratio) ||
      cfg.neural_context_min_ratio <= 0.0 || cfg.neural_context_min_ratio > 1.0) {
    return false;
  }
  if (!std::isfinite(cfg.hypothetical_traversable_prob) ||
      cfg.hypothetical_traversable_prob < static_cast<float>(min_probability) ||
      cfg.hypothetical_traversable_prob > 1.0f) {
    return false;
  }
  if (!std::isfinite(cfg.max_total_eval_seconds) || cfg.max_total_eval_seconds <= 0.0) {
    return false;
  }
  return true;
}

// Recompute unknown_footprint (and point-score blocked_footprint when needed)
// using the exact circular disk kernel of prepareMapFootprints / HtCostMap.
inline void recomputeCounterfactualFootprints(Map& map,
                                              double footprint_radius,
                                              double min_probability,
                                              bool configuration_scores,
                                              bool max_direction_ablation) {
  const size_t size = static_cast<size_t>(map.rows) * static_cast<size_t>(map.cols);
  const int radius = static_cast<int>(std::ceil(footprint_radius / map.resolution)) + 1;
  const double limit = footprint_radius + std::sqrt(2.0) * map.resolution;
  std::vector<std::pair<int, int>> offsets;
  offsets.reserve(static_cast<size_t>((2 * radius + 1) * (2 * radius + 1)));
  for (int ix = -radius; ix <= radius; ++ix) {
    for (int iy = -radius; iy <= radius; ++iy) {
      if (std::hypot(ix * map.resolution, iy * map.resolution) <= limit) {
        offsets.emplace_back(ix, iy);
      }
    }
  }

  map.unknown_footprint.assign(size, 0);
  for (int r = 0; r < map.rows; ++r) {
    for (int c = 0; c < map.cols; ++c) {
      unsigned char unk = 0;
      for (const auto& off : offsets) {
        const int rr = r + off.first;
        const int cc = c + off.second;
        if (rr < 0 || cc < 0 || rr >= map.rows || cc >= map.cols ||
            !map.physical_valid[static_cast<size_t>(rr) * map.cols + cc]) {
          unk = 1;
          break;
        }
      }
      map.unknown_footprint[static_cast<size_t>(r) * map.cols + c] = unk;
    }
  }

  // In configuration_scores mode, blocked_footprint depends ONLY on physical
  // occupied obstacles, which relaxing K_i never alters; preserve base_map's
  // blocked_footprint intact so obstacles are never accidentally erased.
  if (configuration_scores) {
    return;
  }

  // In legacy point-score mode, blocked_footprint[k] dilates per-channel low
  // scores (or max-over-8-channels low scores under direction ablation).
  for (int k = 0; k < 8; ++k) {
    if (max_direction_ablation && k > 0) {
      map.blocked_footprint[k] = map.blocked_footprint[0];
      continue;
    }
    map.blocked_footprint[k].assign(size, 0);
    for (int r = 0; r < map.rows; ++r) {
      for (int c = 0; c < map.cols; ++c) {
        unsigned char blk = 0;
        for (const auto& off : offsets) {
          const int rr = r + off.first;
          const int cc = c + off.second;
          if (rr < 0 || cc < 0 || rr >= map.rows || cc >= map.cols) continue;
          const size_t idx = static_cast<size_t>(rr) * map.cols + cc;
          if (!map.valid[idx]) continue;
          float score = map.probabilities[k][idx];
          if (max_direction_ablation) {
            score = -1.0f;
            for (int ch = 0; ch < 8; ++ch) {
              score = std::max(score, map.probabilities[ch][idx]);
            }
          }
          if (score < min_probability) {
            blk = 1;
            break;
          }
        }
        map.blocked_footprint[k][static_cast<size_t>(r) * map.cols + c] = blk;
      }
    }
  }
}

}  // namespace m4_detail

// Step 1 (M4a): Cluster and deduplicate M3-resolvable TRUE_OCCLUSION missing
// footprint cells into coherent missing terrain regions {K_0, K_1, ...}.
inline std::vector<MissingCluster> clusterMissingRegions(
    const XYThetaSparseGraph& base_graph,
    const Map& map,
    const std::vector<CandidateInput>& all_candidates = {},
    const M4UnlockConfig& cfg = {}) {
  if (!detail::preparedMap(&map) || cfg.cluster_connect_radius_cells < 1) {
    return {};
  }

  std::unordered_map<int, double> cand_gain_by_id;
  for (const auto& c : all_candidates) {
    const auto tokens = m4_detail::candidateGainTokens(c);
    double hint = 0.0;
    if (!tokens.empty()) {
      hint = static_cast<double>(tokens.size());
    } else if (std::isfinite(c.direct_gain_cells) && c.direct_gain_cells > 0.0) {
      hint = c.direct_gain_cells;
    }
    cand_gain_by_id[c.viewpoint_id] = hint;
  }

  struct CellEntry {
    GridCell cell;
    std::vector<int> viewpoint_ids;
  };
  std::unordered_map<int64_t, CellEntry> cell_map;
  auto pack = [](int r, int c) -> int64_t {
    return (static_cast<int64_t>(r) << 32) | static_cast<uint32_t>(c);
  };

  for (const auto& aud : base_graph.audits()) {
    if (!aud.deferred_by_missing_observation || !aud.resolvable_for_m4) continue;
    for (const auto& mc : aud.blocking_missing_cells) {
      if (mc.row < 0 || mc.col < 0 || mc.row >= map.rows || mc.col >= map.cols) continue;
      const int64_t key = pack(mc.row, mc.col);
      auto& entry = cell_map[key];
      entry.cell = mc;
      entry.viewpoint_ids.push_back(aud.viewpoint_id);
    }
  }
  if (cell_map.empty()) return {};

  std::vector<int64_t> all_keys;
  all_keys.reserve(cell_map.size());
  for (const auto& kv : cell_map) all_keys.push_back(kv.first);
  std::sort(all_keys.begin(), all_keys.end());

  std::unordered_set<int64_t> visited;
  std::vector<MissingCluster> raw_clusters;
  const int rad = cfg.cluster_connect_radius_cells;

  for (int64_t start_key : all_keys) {
    if (visited.count(start_key)) continue;
    MissingCluster cluster;
    std::queue<int64_t> q;
    q.push(start_key);
    visited.insert(start_key);
    double sx = 0.0, sy = 0.0;

    while (!q.empty()) {
      const int64_t cur_k = q.front();
      q.pop();
      const auto& entry = cell_map[cur_k];
      cluster.cells.push_back(entry.cell);
      sx += entry.cell.x;
      sy += entry.cell.y;
      cluster.blocked_viewpoint_ids.insert(cluster.blocked_viewpoint_ids.end(),
                                           entry.viewpoint_ids.begin(),
                                           entry.viewpoint_ids.end());
      for (int dr = -rad; dr <= rad; ++dr) {
        for (int dc = -rad; dc <= rad; ++dc) {
          if (dr == 0 && dc == 0) continue;
          const int64_t nk = pack(entry.cell.row + dr, entry.cell.col + dc);
          if (!visited.count(nk) && cell_map.count(nk)) {
            visited.insert(nk);
            q.push(nk);
          }
        }
      }
    }

    std::sort(cluster.cells.begin(), cluster.cells.end());
    std::sort(cluster.blocked_viewpoint_ids.begin(), cluster.blocked_viewpoint_ids.end());
    cluster.blocked_viewpoint_ids.erase(
        std::unique(cluster.blocked_viewpoint_ids.begin(),
                    cluster.blocked_viewpoint_ids.end()),
        cluster.blocked_viewpoint_ids.end());

    double gain_hint = 0.0;
    for (int vid : cluster.blocked_viewpoint_ids) {
      auto it = cand_gain_by_id.find(vid);
      if (it != cand_gain_by_id.end()) gain_hint += it->second;
    }
    cluster.blocked_gain_hint = gain_hint;
    const double inv = 1.0 / static_cast<double>(cluster.cells.size());
    cluster.centroid = {sx * inv, sy * inv, 0.0};
    cluster.area_m2 =
        static_cast<double>(cluster.cells.size()) * map.resolution * map.resolution;
    raw_clusters.push_back(std::move(cluster));
  }

  std::sort(raw_clusters.begin(), raw_clusters.end(),
            [](const MissingCluster& a, const MissingCluster& b) {
              if (std::abs(a.blocked_gain_hint - b.blocked_gain_hint) > 1e-9) {
                return a.blocked_gain_hint > b.blocked_gain_hint;
              }
              if (a.blocked_viewpoint_ids.size() != b.blocked_viewpoint_ids.size()) {
                return a.blocked_viewpoint_ids.size() > b.blocked_viewpoint_ids.size();
              }
              if (a.cells.size() != b.cells.size()) {
                return a.cells.size() > b.cells.size();
              }
              return a.cells.front() < b.cells.front();
            });

  for (size_t i = 0; i < raw_clusters.size(); ++i) {
    raw_clusters[i].cluster_id = static_cast<int>(i);
  }
  return raw_clusters;
}

// Step 2 (M4a): Construct a read-only counterfactual Map copy relaxing ONLY
// a single missing cluster K_i (plus neighboring 51x51 neural ht_valid cells
// invalidated solely by K_i's missing physical support), while preserving all
// other missing regions, all known obstacles, all uncertain rejects, and all
// observed 8-direction heading probabilities.
inline Map buildCounterfactualMapForCluster(
    const Map& base_map,
    const std::vector<unsigned char>& occupied,
    const MissingCluster& cluster,
    const HtGateParams& base_gate,
    const M4UnlockConfig& cfg = {},
    const std::vector<unsigned char>& uncertain_rejected = {},
    int* recovered_context_count_out = nullptr) {
  if (recovered_context_count_out) *recovered_context_count_out = 0;
  if (!detail::preparedMap(&base_map)) {
    throw std::invalid_argument("Base map for M4 counterfactual copy must be prepared");
  }
  if (!m4_detail::configValid(cfg, base_gate.min_probability)) {
    throw std::invalid_argument("Invalid M4UnlockConfig parameters");
  }
  const size_t n = static_cast<size_t>(base_map.rows) * static_cast<size_t>(base_map.cols);
  const bool has_occupied = !occupied.empty();
  const bool has_uncertain = !uncertain_rejected.empty();
  if (has_occupied && occupied.size() != n) {
    throw std::invalid_argument("Occupied mask size mismatch in M4 counterfactual copy");
  }
  if (has_uncertain && uncertain_rejected.size() != n) {
    throw std::invalid_argument("Uncertain-rejected mask size mismatch in M4 counterfactual copy");
  }

  Map copy = base_map;
  int min_r = copy.rows, max_r = -1, min_c = copy.cols, max_c = -1;

  for (const auto& cell : cluster.cells) {
    if (cell.row < 0 || cell.col < 0 || cell.row >= copy.rows || cell.col >= copy.cols) {
      continue;
    }
    const size_t idx = static_cast<size_t>(cell.row) * copy.cols + cell.col;
    // Never clear a known physical obstacle or an explicit uncertain quality reject.
    if (has_occupied && occupied[idx]) continue;
    if (has_uncertain && uncertain_rejected[idx]) continue;
    // Never overwrite a cell that is already fully valid and physically observed.
    if (base_map.physical_valid[idx] && base_map.valid[idx]) continue;

    copy.physical_valid[idx] = 1;
    copy.valid[idx] = 1;
    for (int k = 0; k < 8; ++k) {
      if (!base_map.valid[idx] ||
          !std::isfinite(copy.probabilities[k][idx]) ||
          copy.probabilities[k][idx] < 0.0f ||
          copy.probabilities[k][idx] > 1.0f) {
        copy.probabilities[k][idx] = cfg.hypothetical_traversable_prob;
      }
    }
    min_r = std::min(min_r, cell.row);
    max_r = std::max(max_r, cell.row);
    min_c = std::min(min_c, cell.col);
    max_c = std::max(max_c, cell.col);
  }

  // Decision D5: Recompute 51x51 neural receptive-field ht_valid around K_i
  // matching tools/ht_cupy_bridge/ht_support.py:
  //   known = observed | occupied
  //   support = uniform_filter(known, size=2*W+1, mode='constant') >= min_ratio
  //   support &= ~maximum_filter(uncertain, size=2*W+1, mode='constant')
  const int W = cfg.neural_context_half_window_cells;
  int recovered_ctx = 0;
  if (W > 0 && max_r >= min_r && max_c >= min_c) {
    const int stride = copy.cols + 1;
    std::vector<int> pref_base(static_cast<size_t>(copy.rows + 1) * stride, 0);
    std::vector<int> pref_new(static_cast<size_t>(copy.rows + 1) * stride, 0);
    std::vector<int> pref_uncertain;
    if (has_uncertain) {
      pref_uncertain.assign(static_cast<size_t>(copy.rows + 1) * stride, 0);
    }

    for (int r = 0; r < copy.rows; ++r) {
      int sum_b = 0, sum_n = 0, sum_u = 0;
      for (int c = 0; c < copy.cols; ++c) {
        const size_t idx = static_cast<size_t>(r) * copy.cols + c;
        const bool occ = has_occupied && occupied[idx] != 0;
        sum_b += (base_map.physical_valid[idx] != 0 || occ) ? 1 : 0;
        sum_n += (copy.physical_valid[idx] != 0 || occ) ? 1 : 0;
        const size_t p_idx = static_cast<size_t>(r + 1) * stride + (c + 1);
        const size_t p_up = static_cast<size_t>(r) * stride + (c + 1);
        pref_base[p_idx] = pref_base[p_up] + sum_b;
        pref_new[p_idx] = pref_new[p_up] + sum_n;
        if (has_uncertain) {
          sum_u += (!occ && uncertain_rejected[idx] != 0) ? 1 : 0;
          pref_uncertain[p_idx] = pref_uncertain[p_up] + sum_u;
        }
      }
    }

    auto boxSum = [&](const std::vector<int>& pref, int r0, int c0, int r1, int c1) {
      r0 = std::max(0, r0);
      c0 = std::max(0, c0);
      r1 = std::min(copy.rows - 1, r1);
      c1 = std::min(copy.cols - 1, c1);
      if (r1 < r0 || c1 < c0) return 0;
      return pref[static_cast<size_t>(r1 + 1) * stride + (c1 + 1)] -
             pref[static_cast<size_t>(r0) * stride + (c1 + 1)] -
             pref[static_cast<size_t>(r1 + 1) * stride + c0] +
             pref[static_cast<size_t>(r0) * stride + c0];
    };

    const int r_lo = std::max(0, min_r - W), r_hi = std::min(copy.rows - 1, max_r + W);
    const int c_lo = std::max(0, min_c - W), c_hi = std::min(copy.cols - 1, max_c + W);

    for (int r = r_lo; r <= r_hi; ++r) {
      for (int c = c_lo; c <= c_hi; ++c) {
        const size_t idx = static_cast<size_t>(r) * copy.cols + c;
        // Preserve already-valid observed cells untouched (all 8 heading scores stay intact!).
        if (base_map.valid[idx] || copy.valid[idx]) continue;
        // Only observed non-obstacle ground can recover neural context from K_i.
        if (!base_map.physical_valid[idx] || (has_occupied && occupied[idx])) continue;
        // Preserve uncertain-reject receptive field veto!
        if (has_uncertain && boxSum(pref_uncertain, r - W, c - W, r + W, c + W) > 0) continue;

        const int wr0 = std::max(0, r - W), wr1 = std::min(copy.rows - 1, r + W);
        const int wc0 = std::max(0, c - W), wc1 = std::min(copy.cols - 1, c + W);
        const double box_area = static_cast<double>((wr1 - wr0 + 1) * (wc1 - wc0 + 1));
        const double old_ratio = boxSum(pref_base, wr0, wc0, wr1, wc1) / box_area;
        const double new_ratio = boxSum(pref_new, wr0, wc0, wr1, wc1) / box_area;
        if (old_ratio < cfg.neural_context_min_ratio &&
            new_ratio >= cfg.neural_context_min_ratio) {
          copy.valid[idx] = 1;
          ++recovered_ctx;
          for (int k = 0; k < 8; ++k) {
            const float p = copy.probabilities[k][idx];
            if (!std::isfinite(p) || p < 0.0f || p > 1.0f) {
              copy.probabilities[k][idx] = cfg.hypothetical_traversable_prob;
            }
          }
        }
      }
    }
  }
  if (recovered_context_count_out) *recovered_context_count_out = recovered_ctx;

  m4_detail::recomputeCounterfactualFootprints(
      copy, base_gate.footprint_radius, base_gate.min_probability,
      base_gate.configuration_scores, cfg.max_direction_score_ablation);
  return copy;
}

// Step 3 (M4a): Evaluate potential unlocked round-trip viewpoints and
// deduplicated gain N for ONE missing cluster K_i on an isolated local copy.
// The formal base_graph and base_map are taken by const reference and NEVER modified.
inline ClusterUnlockEvaluation evaluateClusterUnlockBenefit(
    const MissingCluster& cluster,
    Pose2 anchor_p,
    const std::vector<double>& anchor_compatible_yaws,
    const std::vector<CandidateInput>& all_candidates,
    const XYThetaSparseGraph& base_graph,
    const Map& base_map,
    const std::vector<unsigned char>& occupied,
    const HtGateParams& base_gate,
    const SparseGraphConfig& graph_cfg,
    const M4UnlockConfig& m4_cfg = {},
    const std::vector<unsigned char>& uncertain_rejected = {},
    const std::vector<int>& already_counted_ground_cells = {},
    const std::vector<int>& already_counted_frontier_cells = {},
    const CollisionPredicate& collision_fn = {},
    const ExecutionFailureMemory* failures = nullptr,
    double now_sec = 0.0,
    const std::vector<Pose2>& transit_waypoints = {}) {
  ClusterUnlockEvaluation out;
  out.cluster_id = cluster.cluster_id;
  out.cluster = cluster;

  if (!base_gate.enabled || !base_gate.ready || !detail::preparedMap(&base_map) ||
      !m4_detail::configValid(m4_cfg, base_gate.min_probability) || cluster.cells.empty()) {
    out.suppressed = true;
    out.suppression_reason = "SUPPRESSED_MAP_OR_CONFIG_INVALID";
    return out;
  }

  std::unordered_set<int> base_round_trip_ids;
  for (const auto& aud : base_graph.audits()) {
    if (aud.round_trip_feasible) {
      base_round_trip_ids.insert(aud.viewpoint_id);
    }
  }

  std::vector<CandidateInput> locked_candidates;
  std::unordered_set<int> seen_locked_ids;
  for (const auto& cand : all_candidates) {
    if (base_round_trip_ids.count(cand.viewpoint_id)) continue;
    if (!seen_locked_ids.insert(cand.viewpoint_id).second) continue;
    locked_candidates.push_back(cand);
  }
  if (locked_candidates.empty()) {
    out.suppressed = true;
    out.suppression_reason = "NO_LOCKED_CANDIDATES";
    return out;
  }

  const Map cf_map = buildCounterfactualMapForCluster(
      base_map, occupied, cluster, base_gate, m4_cfg, uncertain_rejected,
      &out.recovered_context_cell_count);

  HtGateParams cf_gate = base_gate;
  cf_gate.max_direction_score_ablation = m4_cfg.max_direction_score_ablation;

  // Counterfactual search runs strictly on a disposable local XYThetaSparseGraph;
  // hypothetical edges NEVER enter base_graph or any executable trajectory.
  XYThetaSparseGraph cf_graph;
  cf_graph.evaluateCandidatesFromAnchor(
      anchor_p, anchor_compatible_yaws, locked_candidates, &cf_map, cf_gate,
      999999ULL, graph_cfg, collision_fn, failures, now_sec, transit_waypoints);

  const auto already_vec =
      m4_detail::encodeTokenLists(already_counted_ground_cells, already_counted_frontier_cells);
  std::unordered_set<int64_t> already_set(already_vec.begin(), already_vec.end());

  std::set<int64_t> union_tokens;
  double fallback_scalar_sum = 0.0;
  bool any_explicit_tokens = false;

  for (size_t i = 0; i < cf_graph.audits().size() && i < locked_candidates.size(); ++i) {
    const auto& aud = cf_graph.audits()[i];
    const auto& cand = locked_candidates[i];
    if (!aud.round_trip_feasible) {
      if (aud.outbound_status == EdgeStatus::KNOWN_FEASIBLE) {
        out.outbound_only_unlocked_viewpoint_ids.push_back(cand.viewpoint_id);
      }
      continue;
    }
    out.newly_unlocked_viewpoint_ids.push_back(cand.viewpoint_id);

    const auto tokens = m4_detail::candidateGainTokens(cand);
    if (!tokens.empty()) {
      any_explicit_tokens = true;
      for (int64_t tok : tokens) {
        if (!already_set.count(tok)) {
          union_tokens.insert(tok);
        }
      }
    } else if (std::isfinite(cand.direct_gain_cells) && cand.direct_gain_cells > 0.0) {
      fallback_scalar_sum += cand.direct_gain_cells;
    }
  }

  std::sort(out.newly_unlocked_viewpoint_ids.begin(), out.newly_unlocked_viewpoint_ids.end());
  std::sort(out.outbound_only_unlocked_viewpoint_ids.begin(),
            out.outbound_only_unlocked_viewpoint_ids.end());

  if (out.newly_unlocked_viewpoint_ids.empty()) {
    out.unlocked_potential_gain_n = 0.0;
    out.suppressed = true;
    out.suppression_reason = "SUPPRESSED_ZERO_UNLOCK_GAIN";
    return out;
  }

  if (any_explicit_tokens) {
    out.deduplicated_unlocked_tokens.assign(union_tokens.begin(), union_tokens.end());
    out.unlocked_potential_gain_n =
        static_cast<double>(out.deduplicated_unlocked_tokens.size()) + fallback_scalar_sum;
  } else {
    out.unlocked_potential_gain_n = fallback_scalar_sum;
  }

  if (out.unlocked_potential_gain_n <= 0.0) {
    out.unlocked_potential_gain_n = 0.0;
    out.suppressed = true;
    out.suppression_reason = "SUPPRESSED_ZERO_UNLOCK_GAIN";
  }
  return out;
}

// Deduct any ground/frontier cells already directly counted in a candidate B's
// own observation G(B) so N(B, K_i) never double-counts B's direct coverage.
inline double unlockedGainDeductingTokens(
    const ClusterUnlockEvaluation& unlock_eval,
    const std::vector<int>& direct_ground_cells,
    const std::vector<int>& direct_frontier_cells) {
  if (unlock_eval.unlocked_potential_gain_n <= 0.0) return 0.0;
  if (unlock_eval.deduplicated_unlocked_tokens.empty()) {
    return unlock_eval.unlocked_potential_gain_n;
  }
  const auto direct_tokens =
      m4_detail::encodeTokenLists(direct_ground_cells, direct_frontier_cells);
  if (direct_tokens.empty()) return unlock_eval.unlocked_potential_gain_n;
  const auto& u_tokens = unlock_eval.deduplicated_unlocked_tokens;
  size_t overlap = 0;
  size_t i = 0, j = 0;
  while (i < u_tokens.size() && j < direct_tokens.size()) {
    if (u_tokens[i] == direct_tokens[j]) {
      ++overlap;
      ++i;
      ++j;
    } else if (u_tokens[i] < direct_tokens[j]) {
      ++i;
    } else {
      ++j;
    }
  }
  return std::max(0.0, unlock_eval.unlocked_potential_gain_n - static_cast<double>(overlap));
}

inline double unlockedGainDeductingDirectView(const ClusterUnlockEvaluation& unlock_eval,
                                              const CandidateInput* direct_view_b) {
  if (!direct_view_b) return std::max(0.0, unlock_eval.unlocked_potential_gain_n);
  return unlockedGainDeductingTokens(
      unlock_eval, direct_view_b->covered_ground_cells, direct_view_b->covered_frontier_cells);
}

// Step 4 (M4a): Batch entry point handling single-K and multi-K clustering,
// top-M budget capping, and independent per-cluster counterfactual unlock scoring.
inline M4UnlockResult evaluateMissingRegionUnlockBenefits(
    Pose2 anchor_p,
    const std::vector<double>& anchor_compatible_yaws,
    const std::vector<CandidateInput>& all_candidates,
    const XYThetaSparseGraph& base_graph,
    const Map& base_map,
    const std::vector<unsigned char>& occupied,
    const HtGateParams& base_gate,
    const SparseGraphConfig& graph_cfg,
    const M4UnlockConfig& m4_cfg = {},
    const std::vector<unsigned char>& uncertain_rejected = {},
    const std::vector<int>& already_counted_ground_cells = {},
    const std::vector<int>& already_counted_frontier_cells = {},
    const CollisionPredicate& collision_fn = {},
    const ExecutionFailureMemory* failures = nullptr,
    double now_sec = 0.0,
    const std::vector<Pose2>& transit_waypoints = {}) {
  const auto started = std::chrono::steady_clock::now();
  M4UnlockResult res;

  if (!base_gate.enabled || !base_gate.ready || !detail::preparedMap(&base_map)) {
    res.valid_input = false;
    res.error_reason = detail::mapFaultReason(base_gate);
    return res;
  }
  if (!m4_detail::configValid(m4_cfg, base_gate.min_probability)) {
    res.valid_input = false;
    res.error_reason = "INVALID_M4_CONFIG";
    return res;
  }
  const size_t n = static_cast<size_t>(base_map.rows) * static_cast<size_t>(base_map.cols);
  if ((!occupied.empty() && occupied.size() != n) ||
      (!uncertain_rejected.empty() && uncertain_rejected.size() != n)) {
    res.valid_input = false;
    res.error_reason = "MASK_SIZE_MISMATCH";
    return res;
  }

  res.valid_input = true;
  res.all_clusters = clusterMissingRegions(base_graph, base_map, all_candidates, m4_cfg);
  if (res.all_clusters.empty()) {
    res.elapsed_seconds =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
    return res;
  }

  const int total_clusters = static_cast<int>(res.all_clusters.size());
  const int eval_limit = std::min(total_clusters, m4_cfg.max_clusters_to_evaluate);
  res.truncated_cluster_count = std::max(0, total_clusters - eval_limit);

  for (int ci = 0; ci < eval_limit; ++ci) {
    const double elapsed =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
    if (ci > 0 && elapsed >= m4_cfg.max_total_eval_seconds) {
      res.truncated_cluster_count += (eval_limit - ci);
      break;
    }
    ClusterUnlockEvaluation eval = evaluateClusterUnlockBenefit(
        res.all_clusters[static_cast<size_t>(ci)], anchor_p, anchor_compatible_yaws,
        all_candidates, base_graph, base_map, occupied, base_gate, graph_cfg, m4_cfg,
        uncertain_rejected, already_counted_ground_cells, already_counted_frontier_cells,
        collision_fn, failures, now_sec, transit_waypoints);
    if (eval.suppressed) ++res.suppressed_cluster_count;
    res.cluster_evaluations.push_back(std::move(eval));
  }

  res.elapsed_seconds =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
  return res;
}

}  // namespace ht_cost_ns
