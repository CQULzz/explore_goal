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

inline double effectiveCandidateDirectGain(const CandidateInput& c) {
  const auto tokens = candidateGainTokens(c);
  if (!tokens.empty()) return static_cast<double>(tokens.size());
  return (std::isfinite(c.direct_gain_cells) && c.direct_gain_cells >= 0.0)
             ? c.direct_gain_cells
             : 0.0;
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
    cand_gain_by_id[c.viewpoint_id] = m4_detail::effectiveCandidateDirectGain(c);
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

// Cluster arbitrary in-window unobserved cells (physical_valid == 0 && !occupied)
// into separate connected components (Chebyshev radius cluster_connect_radius_cells)
// so area-based supplement fallbacks keep distinct unobserved pockets separated
// with accurate per-pocket centroids rather than averaging distant pockets together.
inline std::vector<MissingCluster> clusterUnobservedMapPockets(
    const Map& map,
    const std::vector<unsigned char>& occupied,
    double footprint_radius,
    const M4UnlockConfig& cfg = {}) {
  if (!detail::preparedMap(&map) || cfg.cluster_connect_radius_cells < 1 ||
      !std::isfinite(footprint_radius) || footprint_radius < 0.0) {
    return {};
  }
  const int margin =
      static_cast<int>(std::ceil(footprint_radius / map.resolution)) + 2;
  if (2 * margin >= map.rows || 2 * margin >= map.cols) {
    return {};
  }
  auto pack = [](int r, int c) -> int64_t {
    return (static_cast<int64_t>(r) << 32) | static_cast<uint32_t>(c);
  };
  std::unordered_map<int64_t, GridCell> cell_map;
  for (int r = margin; r < map.rows - margin; ++r) {
    for (int c = margin; c < map.cols - margin; ++c) {
      const size_t idx = static_cast<size_t>(r) * map.cols + c;
      if (!map.physical_valid[idx] && (occupied.empty() || !occupied[idx])) {
        double wx = 0.0, wy = 0.0;
        cellCenterWorld(map, r, c, wx, wy);
        cell_map[pack(r, c)] = {r, c, wx, wy};
      }
    }
  }
  if (cell_map.empty()) return {};

  std::vector<int64_t> all_keys;
  all_keys.reserve(cell_map.size());
  for (const auto& kv : cell_map) all_keys.push_back(kv.first);
  std::sort(all_keys.begin(), all_keys.end());

  std::unordered_set<int64_t> visited;
  std::vector<MissingCluster> clusters;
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
      const GridCell& cell = cell_map[cur_k];
      cluster.cells.push_back(cell);
      sx += cell.x;
      sy += cell.y;
      for (int dr = -rad; dr <= rad; ++dr) {
        for (int dc = -rad; dc <= rad; ++dc) {
          if (dr == 0 && dc == 0) continue;
          const int64_t nk = pack(cell.row + dr, cell.col + dc);
          if (!visited.count(nk) && cell_map.count(nk)) {
            visited.insert(nk);
            q.push(nk);
          }
        }
      }
    }

    std::sort(cluster.cells.begin(), cluster.cells.end());
    const double inv = 1.0 / static_cast<double>(cluster.cells.size());
    cluster.centroid = {sx * inv, sy * inv, 0.0};
    cluster.area_m2 =
        static_cast<double>(cluster.cells.size()) * map.resolution * map.resolution;
    clusters.push_back(std::move(cluster));
  }

  std::sort(clusters.begin(), clusters.end(),
            [](const MissingCluster& a, const MissingCluster& b) {
              if (a.cells.size() != b.cells.size()) {
                return a.cells.size() > b.cells.size();
              }
              return a.cells.front() < b.cells.front();
            });
  for (size_t i = 0; i < clusters.size(); ++i) {
    clusters[i].cluster_id = static_cast<int>(i);
  }
  return clusters;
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
        // K supplies hypothetical physical measurements. Both K and its
        // previously observed halo must pass the neural window independently.
        const bool filled = !base_map.physical_valid[idx] && copy.physical_valid[idx];
        if (!filled && (base_map.valid[idx] || !base_map.physical_valid[idx])) continue;
        if (has_occupied && occupied[idx]) continue;
        if (filled) copy.valid[idx] = 0;
        if (has_uncertain && boxSum(pref_uncertain, r - W, c - W, r + W, c + W) > 0) continue;

        const int wr0 = std::max(0, r - W), wr1 = std::min(copy.rows - 1, r + W);
        const int wc0 = std::max(0, c - W), wc1 = std::min(copy.cols - 1, c + W);
        const double box_area = static_cast<double>((wr1 - wr0 + 1) * (wc1 - wc0 + 1));
        const double old_ratio = boxSum(pref_base, wr0, wc0, wr1, wc1) / box_area;
        const double new_ratio = boxSum(pref_new, wr0, wc0, wr1, wc1) / box_area;
        if ((filled || old_ratio < cfg.neural_context_min_ratio) &&
            new_ratio >= cfg.neural_context_min_ratio) {
          copy.valid[idx] = 1;
          if (!filled) ++recovered_ctx;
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
    if (graph_cfg.expired() || (ci > 0 && elapsed >= m4_cfg.max_total_eval_seconds)) {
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

// ============================================================================
// T4 (M4b): Known-Only 3D LiDAR Visibility Raycasting (r), Two-Tier Verified B
// Sampling Within Round-Trip Region, and Fruitless Repeat-Scan Suppression
// ============================================================================

struct KnownVisibilityMap {
  int rows = 0;
  int cols = 0;
  double resolution = 0.0;
  double center_x = 0.0;
  double center_y = 0.0;
  double yaw = 0.0;
  // Strictly known/observed masks only: entries in known_elevation_m where
  // observed_ground == 0 and known_obstacle_top_m where known_obstacle == 0
  // are NEVER read, guaranteeing mathematically zero ground-truth leakage.
  std::vector<unsigned char> observed_ground;
  std::vector<unsigned char> known_obstacle;
  std::vector<float> known_elevation_m;
  std::vector<float> known_obstacle_top_m;

  static KnownVisibilityMap fromHtMap(const Map& map,
                                      const std::vector<unsigned char>& occupied,
                                      double default_ground_z = 0.0,
                                      double default_obstacle_height = 1.2) {
    KnownVisibilityMap v;
    v.rows = map.rows;
    v.cols = map.cols;
    v.resolution = map.resolution;
    v.center_x = map.center_x;
    v.center_y = map.center_y;
    v.yaw = map.yaw;
    const size_t n = static_cast<size_t>(std::max(0, map.rows)) *
                     static_cast<size_t>(std::max(0, map.cols));
    v.observed_ground = !map.physical_valid.empty() ? map.physical_valid : map.valid;
    if (v.observed_ground.size() != n) v.observed_ground.assign(n, 0);
    v.known_obstacle = occupied.size() == n ? occupied : std::vector<unsigned char>(n, 0);
    v.known_elevation_m.assign(n, std::numeric_limits<float>::quiet_NaN());
    v.known_obstacle_top_m.assign(n, std::numeric_limits<float>::quiet_NaN());
    for (size_t i = 0; i < n; ++i) {
      if (v.observed_ground[i]) {
        v.known_elevation_m[i] = static_cast<float>(default_ground_z);
      }
      if (v.known_obstacle[i]) {
        const float base = v.observed_ground[i] ? static_cast<float>(default_ground_z) : 0.0f;
        v.known_obstacle_top_m[i] = base + static_cast<float>(default_obstacle_height);
      }
    }
    return v;
  }

  bool wellFormed() const {
    if (rows <= 0 || cols <= 0 || !std::isfinite(resolution) || resolution <= 0.0 ||
        !std::isfinite(center_x) || !std::isfinite(center_y) || !std::isfinite(yaw)) {
      return false;
    }
    const size_t n = static_cast<size_t>(rows) * static_cast<size_t>(cols);
    return observed_ground.size() == n && known_obstacle.size() == n &&
           known_elevation_m.size() == n && known_obstacle_top_m.size() == n;
  }

  bool worldToCell(double wx, double wy, int& row, int& col) const {
    if (!wellFormed() || !std::isfinite(wx) || !std::isfinite(wy)) return false;
    const double dx = wx - center_x, dy = wy - center_y;
    const double co = std::cos(yaw), si = std::sin(yaw);
    const double mx = co * dx + si * dy;
    const double my = -si * dx + co * dy;
    const double rx = rows * 0.5 - mx / resolution;
    const double cy = cols * 0.5 - my / resolution;
    if (rx < 0.0 || cy < 0.0 || rx >= rows || cy >= cols) return false;
    row = static_cast<int>(std::floor(rx));
    col = static_cast<int>(std::floor(cy));
    return true;
  }

  bool cellCenter(int row, int col, double& wx, double& wy) const {
    if (!wellFormed() || row < 0 || col < 0 || row >= rows || col >= cols) return false;
    const double co = std::cos(yaw), si = std::sin(yaw);
    const double mx = (rows * 0.5 - row - 0.5) * resolution;
    const double my = (cols * 0.5 - col - 0.5) * resolution;
    wx = center_x + co * mx - si * my;
    wy = center_y + si * mx + co * my;
    return true;
  }
};

struct M4VisibilityConfig {
  M4UnlockConfig unlock{};

  // 3D LiDAR extrinsics & FOV model (Helios-32 downward-biased default)
  double sensor_height_m = 0.65;
  double sensor_pitch_offset_rad = 0.0;
  double min_sensor_range_m = 0.40;
  double max_sensor_range_m = 10.0;
  double horizontal_fov_rad = 2.0 * kPi;
  double min_vertical_angle_rad = -55.0 * kPi / 180.0;
  double max_vertical_angle_rad = 20.0 * kPi / 180.0;
  double target_surface_clearance_m = 0.05;
  double ground_occlusion_margin_m = 0.04;
  double default_obstacle_height_m = 1.20;
  int target_elevation_search_radius_cells = 10;

  // Two-tier B sampling & budget controls
  double min_visible_ratio = 0.15;
  std::vector<double> sample_radii_m{1.4, 2.2, 3.0};
  int sample_angles_count = 12;
  int max_ring_samples_per_cluster = 4;
  double max_sampling_seconds = 0.35;
  double duplicate_candidate_radius_m = 0.40;
  double min_ring_sample_spacing_m = 0.55;

  // Anti-repeat suppression thresholds
  double repeat_cluster_radius_m = 0.85;
  double repeat_pose_radius_m = 0.65;
  int min_evidence_reduction_cells = 2;
  double repeat_cooldown_sec = 25.0;
};

struct SupplementCandidate {
  int synthetic_viewpoint_id = -1;
  bool from_existing_candidate = false;
  int existing_viewpoint_id = -1;
  int target_cluster_id = -1;
  Point position{};
  Pose2 arrival_pose{};
  Pose2 return_terminal_pose{};
  ReturnMode return_mode = ReturnMode::NONE;
  double outbound_seconds = std::numeric_limits<double>::infinity();
  double return_seconds = std::numeric_limits<double>::infinity();
  std::vector<Pose2> verified_outbound_trajectory;
  std::vector<Pose2> verified_return_trajectory;
  double direct_gain_g = 0.0;
  double visible_ratio_r = 0.0;
  double unlocked_gain_n = 0.0;
  int visible_missing_cell_count = 0;
  bool round_trip_feasible = false;
  // Decision D6/D7: whether arriving at B rests on real Support::KNOWN ground
  // eligible to be promoted to new retreat anchor P' without reversing to old P.
  bool can_promote_to_anchor_p = false;
};

struct M4ActiveObservationResult {
  bool valid_input = false;
  std::string error_reason;
  M4UnlockResult unlock_result;
  std::vector<SupplementCandidate> supplement_candidates;
  int tier1_reused_count = 0;
  int tier2_pre_screened_count = 0;
  int tier2_m3_verified_queries = 0;
  int suppressed_repeat_pose_count = 0;
  int suppressed_no_visible_cluster_count = 0;
  double elapsed_seconds = 0.0;
};

// Suppresses fruitless repeat supplement scans at the same location when a
// recent scan produced no substantial reduction in missing cells on K.
class SupplementScanMemory {
 public:
  struct Record {
    Point cluster_centroid{};
    Point scan_pose{};
    int missing_cells_after_scan = 0;
    double stamp_sec = 0.0;
  };

  void clear() { records_.clear(); }

  void recordCompletedScan(Point cluster_centroid,
                           Point scan_pose,
                           int missing_cells_after_scan,
                           double now_sec) {
    if (!std::isfinite(cluster_centroid.x) || !std::isfinite(cluster_centroid.y) ||
        !std::isfinite(scan_pose.x) || !std::isfinite(scan_pose.y) ||
        !std::isfinite(now_sec) || missing_cells_after_scan < 0) {
      return;
    }
    for (auto& rec : records_) {
      if (std::hypot(rec.cluster_centroid.x - cluster_centroid.x,
                     rec.cluster_centroid.y - cluster_centroid.y) <= 0.6 &&
          std::hypot(rec.scan_pose.x - scan_pose.x,
                     rec.scan_pose.y - scan_pose.y) <= 0.5) {
        rec.missing_cells_after_scan = missing_cells_after_scan;
        rec.stamp_sec = now_sec;
        return;
      }
    }
    records_.push_back({cluster_centroid, scan_pose, missing_cells_after_scan, now_sec});
  }

  void recordCompletedScan(const MissingCluster& cluster,
                           Point scan_pose,
                           int missing_cells_after_scan,
                           double now_sec) {
    recordCompletedScan(cluster.centroid, scan_pose, missing_cells_after_scan, now_sec);
  }

  bool isPoseSuppressed(const MissingCluster& cluster,
                        Point candidate_b,
                        double now_sec,
                        const M4VisibilityConfig& cfg) const {
    if (!std::isfinite(now_sec) || !std::isfinite(candidate_b.x) ||
        !std::isfinite(candidate_b.y)) {
      return true;
    }
    const int cur_missing = static_cast<int>(cluster.cells.size());
    for (const auto& rec : records_) {
      if (now_sec < rec.stamp_sec) continue;
      if ((now_sec - rec.stamp_sec) > cfg.repeat_cooldown_sec) continue;
      const double dc = std::hypot(rec.cluster_centroid.x - cluster.centroid.x,
                                   rec.cluster_centroid.y - cluster.centroid.y);
      if (dc > cfg.repeat_cluster_radius_m) continue;
      const double db = std::hypot(rec.scan_pose.x - candidate_b.x,
                                   rec.scan_pose.y - candidate_b.y);
      if (db > cfg.repeat_pose_radius_m) continue;
      const int reduced = rec.missing_cells_after_scan - cur_missing;
      if (reduced < cfg.min_evidence_reduction_cells) {
        return true;
      }
    }
    return false;
  }

  const std::vector<Record>& records() const { return records_; }

 private:
  std::vector<Record> records_;
};

namespace m4_vis_detail {

inline bool visConfigValid(const M4VisibilityConfig& cfg, double min_probability) {
  if (!m4_detail::configValid(cfg.unlock, min_probability)) return false;
  for (double v : {cfg.sensor_height_m, cfg.min_sensor_range_m, cfg.max_sensor_range_m,
                   cfg.horizontal_fov_rad, cfg.max_sampling_seconds,
                   cfg.duplicate_candidate_radius_m, cfg.min_ring_sample_spacing_m,
                   cfg.repeat_cluster_radius_m, cfg.repeat_pose_radius_m,
                   cfg.repeat_cooldown_sec, cfg.default_obstacle_height_m}) {
    if (!std::isfinite(v) || v < 0.0) return false;
  }
  if (!std::isfinite(cfg.sensor_pitch_offset_rad) ||
      !std::isfinite(cfg.min_vertical_angle_rad) ||
      !std::isfinite(cfg.max_vertical_angle_rad) ||
      cfg.min_vertical_angle_rad >= cfg.max_vertical_angle_rad ||
      !std::isfinite(cfg.target_surface_clearance_m) ||
      !std::isfinite(cfg.ground_occlusion_margin_m) ||
      !std::isfinite(cfg.min_visible_ratio) ||
      cfg.min_visible_ratio < 0.0 || cfg.min_visible_ratio > 1.0 ||
      cfg.max_sensor_range_m <= cfg.min_sensor_range_m ||
      cfg.horizontal_fov_rad <= 0.0 ||
      cfg.sample_angles_count < 4 || cfg.max_ring_samples_per_cluster < 0 ||
      cfg.max_sampling_seconds <= 0.0 || cfg.target_elevation_search_radius_cells < 1 ||
      cfg.min_evidence_reduction_cells < 1) {
    return false;
  }
  return true;
}

// Estimate target surface elevation strictly from known observed non-obstacle
// ground cells in the nearest ring surrounding the unobserved cell. Unobserved
// cells are NEVER read. Uses conservative minimum of the nearest observed ring
// so an adjacent elevated mound rim does not artificially raise shadow floor z.
inline double estimateKnownTargetFloorZ(const KnownVisibilityMap& vis,
                                        int target_row,
                                        int target_col,
                                        double fallback_z,
                                        int max_radius_cells) {
  double min_z = std::numeric_limits<double>::infinity();
  bool found = false;
  for (int rad = 1; rad <= max_radius_cells && !found; ++rad) {
    for (int dr = -rad; dr <= rad; ++dr) {
      for (int dc = -rad; dc <= rad; ++dc) {
        if (std::max(std::abs(dr), std::abs(dc)) != rad) continue;
        const int r = target_row + dr, c = target_col + dc;
        if (r < 0 || c < 0 || r >= vis.rows || c >= vis.cols) continue;
        const size_t idx = static_cast<size_t>(r) * vis.cols + c;
        if (vis.observed_ground[idx] && !vis.known_obstacle[idx] &&
            std::isfinite(vis.known_elevation_m[idx])) {
          min_z = std::min(min_z, static_cast<double>(vis.known_elevation_m[idx]));
          found = true;
        }
      }
    }
  }
  return found ? min_z : fallback_z;
}

// Supercover 2D DDA + 3D elevation/obstacle occlusion raycast from sensor_pose
// to target cell. Strictly inspects ONLY known_obstacle and observed_ground cells.
inline bool isMissingCellVisibleFromPose(const KnownVisibilityMap& vis,
                                         Pose2 sensor_pose,
                                         double sensor_ground_z,
                                         int s_row,
                                         int s_col,
                                         const GridCell& target,
                                         const M4VisibilityConfig& cfg) {
  const double dx = target.x - sensor_pose.x;
  const double dy = target.y - sensor_pose.y;
  const double dist2 = dx * dx + dy * dy;
  const double dist = std::sqrt(dist2);
  if (!std::isfinite(dist) || dist < cfg.min_sensor_range_m || dist > cfg.max_sensor_range_m) {
    return false;
  }

  if (cfg.horizontal_fov_rad < 2.0 * kPi - 1e-6) {
    const double rel_bearing = wrapYaw(std::atan2(dy, dx) - sensor_pose.yaw);
    if (std::abs(rel_bearing) > 0.5 * cfg.horizontal_fov_rad + 1e-9) {
      return false;
    }
  }

  const double z_sensor = sensor_ground_z + cfg.sensor_height_m;
  const double z_target = estimateKnownTargetFloorZ(
                              vis, target.row, target.col, sensor_ground_z,
                              cfg.target_elevation_search_radius_cells) +
                          cfg.target_surface_clearance_m;
  const double pitch = std::atan2(z_target - z_sensor, dist) - cfg.sensor_pitch_offset_rad;
  if (pitch < cfg.min_vertical_angle_rad - 1e-9 || pitch > cfg.max_vertical_angle_rad + 1e-9) {
    return false;
  }

  // Supercover grid traversal from sensor world position to target cell center
  // (matches ht_motion_diagnostics.h so 1-cell walls/mounds cannot be tunneled).
  const double co = std::cos(vis.yaw), si = std::sin(vis.yaw), res = vis.resolution;
  auto gridPos = [&](double wx, double wy) {
    const double ox = wx - vis.center_x, oy = wy - vis.center_y;
    return std::pair<double, double>{
        vis.rows * 0.5 - (co * ox + si * oy) / res,
        vis.cols * 0.5 - (-si * ox + co * oy) / res};
  };
  const auto p0 = gridPos(sensor_pose.x, sensor_pose.y);
  const auto p1 = gridPos(target.x, target.y);
  const double dr = p1.first - p0.first, dc = p1.second - p0.second;
  int row = s_row, col = s_col;
  const int end_row = target.row, end_col = target.col;
  const int sr = (dr > 0.0) - (dr < 0.0), sc = (dc > 0.0) - (dc < 0.0);
  const double inf = std::numeric_limits<double>::infinity();
  const double delta_r = sr ? 1.0 / std::abs(dr) : inf;
  const double delta_c = sc ? 1.0 / std::abs(dc) : inf;
  double tr = sr ? ((sr > 0 ? row + 1 : row) - p0.first) / dr : inf;
  double tc = sc ? ((sc > 0 ? col + 1 : col) - p0.second) / dc : inf;

  auto blocksRay = [&](int r, int c) -> bool {
    if (r < 0 || c < 0 || r >= vis.rows || c >= vis.cols) return true;
    if ((r == s_row && c == s_col) || (r == end_row && c == end_col)) return false;
    const size_t idx = static_cast<size_t>(r) * vis.cols + c;
    const bool is_obs = vis.known_obstacle[idx] != 0;
    const bool is_obs_ground = vis.observed_ground[idx] != 0;
    // Strictly skip unobserved non-obstacle cells without reading any elevation!
    if (!is_obs && !is_obs_ground) return false;

    double cx = 0.0, cy = 0.0;
    vis.cellCenter(r, c, cx, cy);
    const double proj = ((cx - sensor_pose.x) * dx + (cy - sensor_pose.y) * dy) / dist2;
    const double t = std::max(0.0, std::min(1.0, proj));
    const double z_ray = z_sensor + t * (z_target - z_sensor);

    if (is_obs) {
      const double obs_top = std::isfinite(vis.known_obstacle_top_m[idx])
                                 ? static_cast<double>(vis.known_obstacle_top_m[idx])
                                 : (sensor_ground_z + cfg.default_obstacle_height_m);
      if (obs_top >= z_ray) return true;
    }
    if (is_obs_ground && std::isfinite(vis.known_elevation_m[idx])) {
      if (static_cast<double>(vis.known_elevation_m[idx]) >
          z_ray + cfg.ground_occlusion_margin_m) {
        return true;
      }
    }
    return false;
  };

  for (int step = 0; step <= vis.rows + vis.cols + 4; ++step) {
    if (blocksRay(row, col)) return false;
    if (row == end_row && col == end_col) return true;
    if (std::abs(tr - tc) < 1e-12) {
      if (blocksRay(row + sr, col) || blocksRay(row, col + sc)) return false;
      row += sr;
      col += sc;
      tr += delta_r;
      tc += delta_c;
    } else if (tr < tc) {
      row += sr;
      tr += delta_r;
    } else {
      col += sc;
      tc += delta_c;
    }
  }
  return false;
}

inline bool hasKnownPoseWithinFov(const Map& base_map,
                                  const HtGateParams& base_gate,
                                  Point pos,
                                  double facing_k,
                                  double horizontal_fov_rad,
                                  const CollisionPredicate& collision_fn,
                                  double& chosen_yaw_out) {
  const bool omni = horizontal_fov_rad >= 2.0 * kPi - 1e-6;
  std::vector<double> test_yaws;
  test_yaws.reserve(9);
  test_yaws.push_back(wrapYaw(facing_k));
  for (int k = 0; k < 8; ++k) {
    const double y = wrapYaw(base_map.yaw + base_map.heading_offset + k * (kPi / 4.0));
    if (omni || std::abs(wrapYaw(y - facing_k)) <= 0.5 * horizontal_fov_rad + 1e-9) {
      test_yaws.push_back(y);
    }
  }
  for (double y : test_yaws) {
    if (collision_fn && collision_fn({pos.x, pos.y, y}, 0.0)) continue;
    if (evaluatePoseSupport(&base_map, base_gate, pos.x, pos.y, y) == Support::KNOWN) {
      chosen_yaw_out = y;
      return true;
    }
  }
  return false;
}

}  // namespace m4_vis_detail

// Compute visible fraction r in [0, 1] of missing cluster K from candidate
// pose B using strictly known observed ground elevation and known obstacles.
inline double computeVisibleMissingRatio(const KnownVisibilityMap& vis_map,
                                         Pose2 sensor_pose,
                                         const MissingCluster& cluster,
                                         const M4VisibilityConfig& cfg = {},
                                         int* visible_count_out = nullptr) {
  if (visible_count_out) *visible_count_out = 0;
  if (!vis_map.wellFormed() || cluster.cells.empty() ||
      !std::isfinite(sensor_pose.x) || !std::isfinite(sensor_pose.y) ||
      !std::isfinite(sensor_pose.yaw) ||
      !m4_vis_detail::visConfigValid(cfg, 0.0)) {
    return 0.0;
  }

  int s_row = 0, s_col = 0;
  if (!vis_map.worldToCell(sensor_pose.x, sensor_pose.y, s_row, s_col)) {
    return 0.0;
  }
  const size_t s_idx = static_cast<size_t>(s_row) * vis_map.cols + s_col;
  if (!vis_map.observed_ground[s_idx] || vis_map.known_obstacle[s_idx]) {
    return 0.0;
  }
  const double ground_z = std::isfinite(vis_map.known_elevation_m[s_idx])
                              ? static_cast<double>(vis_map.known_elevation_m[s_idx])
                              : 0.0;

  int visible = 0;
  for (const auto& cell : cluster.cells) {
    if (cell.row < 0 || cell.col < 0 || cell.row >= vis_map.rows || cell.col >= vis_map.cols) {
      continue;
    }
    if (m4_vis_detail::isMissingCellVisibleFromPose(
            vis_map, sensor_pose, ground_z, s_row, s_col, cell, cfg)) {
      ++visible;
    }
  }
  if (visible_count_out) *visible_count_out = visible;
  return static_cast<double>(visible) / static_cast<double>(cluster.cells.size());
}

// Shared Stage 2b (M4b) two-tier supplement viewpoint generator operating on a
// pre-evaluated M4UnlockResult (used symmetrically by normal directional M4,
// benefit-estimation-only direction ablation, and area-proxy supplement modes).
// Formal M3 execution checks strictly enforce real vehicle headings
// (formal_gate.max_direction_score_ablation == false) and forward transit_waypoints.
inline M4ActiveObservationResult generateSupplementCandidatesFromUnlock(
    M4UnlockResult unlock_result,
    Pose2 anchor_p,
    const std::vector<double>& anchor_compatible_yaws,
    const std::vector<CandidateInput>& base_candidates,
    const XYThetaSparseGraph& base_graph,
    const Map& base_map,
    const KnownVisibilityMap& vis_map,
    const HtGateParams& formal_gate,
    uint64_t map_version,
    const SparseGraphConfig& graph_cfg,
    const M4VisibilityConfig& m4_cfg = {},
    const SupplementScanMemory* scan_memory = nullptr,
    double now_sec = 0.0,
    const CollisionPredicate& collision_fn = {},
    const ExecutionFailureMemory* failures = nullptr,
    const std::vector<Pose2>& transit_waypoints = {}) {
  const auto started = std::chrono::steady_clock::now();
  M4ActiveObservationResult out;

  if (!formal_gate.enabled || !formal_gate.ready || !detail::preparedMap(&base_map)) {
    out.valid_input = false;
    out.error_reason = detail::mapFaultReason(formal_gate);
    return out;
  }
  if (formal_gate.max_direction_score_ablation) {
    out.valid_input = false;
    out.error_reason = "FORMAL_GATE_MUST_NOT_USE_ABLATION";
    return out;
  }
  if (!vis_map.wellFormed()) {
    out.valid_input = false;
    out.error_reason = "INVALID_VISIBILITY_MAP";
    return out;
  }
  if (!m4_vis_detail::visConfigValid(m4_cfg, formal_gate.min_probability)) {
    out.valid_input = false;
    out.error_reason = "INVALID_M4_VISIBILITY_CONFIG";
    return out;
  }
  if (!unlock_result.valid_input) {
    out.valid_input = false;
    out.error_reason = unlock_result.error_reason;
    out.unlock_result = std::move(unlock_result);
    return out;
  }

  out.unlock_result = std::move(unlock_result);
  out.valid_input = true;

  // Map viewpoint_id -> CandidateInput for Tier 1 lookup.
  std::unordered_map<int, const CandidateInput*> cand_by_id;
  for (const auto& c : base_candidates) {
    cand_by_id[c.viewpoint_id] = &c;
  }

  const bool omni_fov = m4_cfg.horizontal_fov_rad >= 2.0 * kPi - 1e-6;
  int next_synth_id = 900000;

  for (auto& unlock : out.unlock_result.cluster_evaluations) {
    if (graph_cfg.expired()) break;
    if (unlock.suppressed || unlock.unlocked_potential_gain_n <= 0.0) {
      continue;
    }
    const auto& cluster = unlock.cluster;
    bool any_viable_b = false;
    bool any_suppressed_by_repeat = false;

    // Tier 1: Zero-cost reuse of existing M3 round-trip verified candidates.
    for (const auto& aud : base_graph.audits()) {
      if (graph_cfg.expired()) break;
      if (!aud.round_trip_feasible) continue;
      const auto it = cand_by_id.find(aud.viewpoint_id);
      if (it == cand_by_id.end()) continue;
      const CandidateInput& cand = *it->second;

      if (scan_memory &&
          scan_memory->isPoseSuppressed(cluster, cand.position, now_sec, m4_cfg)) {
        ++out.suppressed_repeat_pose_count;
        any_suppressed_by_repeat = true;
        continue;
      }

      int vis_cnt = 0;
      const double r = computeVisibleMissingRatio(
          vis_map, aud.arrival_pose, cluster, m4_cfg, &vis_cnt);
      if (r < m4_cfg.min_visible_ratio) continue;

      const double net_n = unlockedGainDeductingDirectView(unlock, &cand);
      if (net_n <= 0.0) continue;

      const SparseEdge* out_e = base_graph.edgeById(aud.outbound_edge_id);
      const SparseEdge* ret_e = base_graph.edgeById(aud.return_edge_id);
      if (!out_e || !ret_e || out_e->trajectory.empty() || ret_e->trajectory.empty()) continue;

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
      sc.direct_gain_g = m4_detail::effectiveCandidateDirectGain(cand);
      sc.visible_ratio_r = r;
      sc.unlocked_gain_n = net_n;
      sc.visible_missing_cell_count = vis_cnt;
      sc.round_trip_feasible = true;
      sc.can_promote_to_anchor_p = XYThetaSparseGraph::canPromoteToRetreatAnchor(
          &base_map, formal_gate, aud.arrival_pose, collision_fn);
      out.supplement_candidates.push_back(std::move(sc));
      ++out.tier1_reused_count;
      any_viable_b = true;
    }

    // Tier 2: Budget-bounded ring/sector sampling around K centroid.
    struct PreSample {
      Point pos;
      double eval_yaw;
      double visible_r;
      int visible_cnt;
      double dist_to_p;
    };
    std::vector<PreSample> pre_samples;
    const auto sampling_start = std::chrono::steady_clock::now();
    auto ring_cfg = graph_cfg;
    if (ring_cfg.bounded()) ring_cfg.deadline = std::min(ring_cfg.deadline, SearchDeadline(
        sampling_start + std::chrono::duration<double>(m4_cfg.max_sampling_seconds)));

    for (double rad : m4_cfg.sample_radii_m) {
      if (ring_cfg.expired()) break;
      if (!std::isfinite(rad) || rad <= 0.0) continue;
      for (int ai = 0; ai < m4_cfg.sample_angles_count; ++ai) {
        if (ring_cfg.expired()) break;
        const double theta = 2.0 * kPi * static_cast<double>(ai) / m4_cfg.sample_angles_count;
        const Point pos{cluster.centroid.x + rad * std::cos(theta),
                        cluster.centroid.y + rad * std::sin(theta), 0.0};
        const double dist_p = std::hypot(pos.x - anchor_p.x, pos.y - anchor_p.y);
        // An omnidirectional observation inside the goal tolerance yields
        // a one-pose route. Reserve the bounded slots for useful motion.
        if (omni_fov && dist_p <= graph_cfg.planner.goal_radius) continue;
        double min_hop_dist = dist_p;
        for (const auto& wp : transit_waypoints) {
          min_hop_dist = std::min(min_hop_dist, std::hypot(pos.x - wp.x, pos.y - wp.y));
        }
        if (min_hop_dist > graph_cfg.planner.max_radius - 0.1) continue;

        bool near_existing = false;
        for (const auto& c : base_candidates) {
          if (std::hypot(c.position.x - pos.x, c.position.y - pos.y) <
              m4_cfg.duplicate_candidate_radius_m) {
            near_existing = true;
            break;
          }
        }
        if (near_existing) continue;

        if (scan_memory &&
            scan_memory->isPoseSuppressed(cluster, pos, now_sec, m4_cfg)) {
          ++out.suppressed_repeat_pose_count;
          any_suppressed_by_repeat = true;
          continue;
        }

        const double facing_k =
            std::atan2(cluster.centroid.y - pos.y, cluster.centroid.x - pos.x);
        double known_yaw = facing_k;
        if (!m4_vis_detail::hasKnownPoseWithinFov(
                base_map, formal_gate, pos, facing_k, m4_cfg.horizontal_fov_rad,
                collision_fn, known_yaw)) {
          continue;
        }

        ++out.tier2_pre_screened_count;
        int vis_cnt = 0;
        const double r = computeVisibleMissingRatio(
            vis_map, {pos.x, pos.y, known_yaw}, cluster, m4_cfg, &vis_cnt);
        if (r < m4_cfg.min_visible_ratio) continue;

        pre_samples.push_back({pos, known_yaw, r, vis_cnt, dist_p});
      }
    }

    std::sort(pre_samples.begin(), pre_samples.end(),
              [](const PreSample& a, const PreSample& b) {
                const double sa = a.visible_r / (1.0 + 0.25 * a.dist_to_p);
                const double sb = b.visible_r / (1.0 + 0.25 * b.dist_to_p);
                if (std::abs(sa - sb) > 1e-9) return sa > sb;
                if (std::abs(a.dist_to_p - b.dist_to_p) > 1e-9) return a.dist_to_p < b.dist_to_p;
                return a.pos.x != b.pos.x ? a.pos.x < b.pos.x : a.pos.y < b.pos.y;
              });

    // Enforce spatial diversity across selected ring samples so multiple viewing
    // sectors get M3 verification budget rather than clustered pixels.
    std::vector<PreSample> diverse_samples;
    for (const auto& smp : pre_samples) {
      if (static_cast<int>(diverse_samples.size()) >= m4_cfg.max_ring_samples_per_cluster) {
        break;
      }
      bool too_close = false;
      for (const auto& picked : diverse_samples) {
        if (std::hypot(picked.pos.x - smp.pos.x, picked.pos.y - smp.pos.y) <
            m4_cfg.min_ring_sample_spacing_m) {
          too_close = true;
          break;
        }
      }
      if (!too_close) diverse_samples.push_back(smp);
    }

    // Formal M3 round-trip verification for each diverse Tier-2 sample on base_map
    // (strictly using formal_gate with max_direction_score_ablation = false and
    // supporting optional multi-hop transit_waypoints on both outbound and return).
    for (const auto& smp : diverse_samples) {
      const double sampling_elapsed =
          std::chrono::duration<double>(std::chrono::steady_clock::now() - sampling_start)
              .count();
      if (ring_cfg.expired() || sampling_elapsed >= m4_cfg.max_sampling_seconds) break;

      ++out.tier2_m3_verified_queries;
      const int synth_id = next_synth_id++;

      CandidateInput sample_cand;
      sample_cand.viewpoint_id = synth_id;
      sample_cand.position = smp.pos;
      sample_cand.is_supplement_candidate = true;
      std::unordered_map<int, std::vector<double>> sample_target_yaws;
      if (!omni_fov) {
        sample_target_yaws[synth_id] = {smp.eval_yaw};
      }

      XYThetaSparseGraph sample_graph;
      sample_graph.evaluateCandidatesFromAnchor(
          anchor_p, anchor_compatible_yaws, {sample_cand}, &base_map, formal_gate,
          map_version, ring_cfg, collision_fn, failures, now_sec, transit_waypoints,
          sample_target_yaws);
      if (sample_graph.audits().empty() || !sample_graph.audits().front().round_trip_feasible) {
        continue;
      }
      const CandidateRouteAudit& sample_aud = sample_graph.audits().front();
      const SparseEdge* out_edge = sample_graph.edgeById(sample_aud.outbound_edge_id);
      const SparseEdge* ret_edge = sample_graph.edgeById(sample_aud.return_edge_id);
      if (!out_edge || !ret_edge || out_edge->trajectory.empty() || ret_edge->trajectory.empty()) {
        continue;
      }

      // Re-evaluate visibility at actual verified arrival pose (x, y, yaw)!
      int actual_vis_cnt = 0;
      const double actual_r = computeVisibleMissingRatio(
          vis_map, sample_aud.arrival_pose, cluster, m4_cfg, &actual_vis_cnt);
      if (actual_r < m4_cfg.min_visible_ratio) continue;

      SupplementCandidate sc;
      sc.synthetic_viewpoint_id = synth_id;
      sc.from_existing_candidate = false;
      sc.existing_viewpoint_id = -1;
      sc.target_cluster_id = cluster.cluster_id;
      sc.position = smp.pos;
      sc.arrival_pose = sample_aud.arrival_pose;
      sc.return_terminal_pose = sample_aud.return_terminal_pose;
      sc.return_mode = sample_aud.return_mode;
      sc.outbound_seconds = sample_aud.outbound_seconds;
      sc.return_seconds = sample_aud.return_seconds;
      sc.verified_outbound_trajectory = out_edge->trajectory;
      sc.verified_return_trajectory = ret_edge->trajectory;
      sc.direct_gain_g = 0.0;
      sc.visible_ratio_r = actual_r;
      sc.unlocked_gain_n = unlock.unlocked_potential_gain_n;
      sc.visible_missing_cell_count = actual_vis_cnt;
      sc.round_trip_feasible = true;
      sc.can_promote_to_anchor_p = XYThetaSparseGraph::canPromoteToRetreatAnchor(
          &base_map, formal_gate, sample_aud.arrival_pose, collision_fn);
      out.supplement_candidates.push_back(std::move(sc));
      any_viable_b = true;
    }

    if (!any_viable_b) {
      unlock.suppressed = true;
      unlock.suppression_reason = any_suppressed_by_repeat
                                      ? "SUPPRESSED_REPEAT_NO_NEW_EVIDENCE"
                                      : "SUPPRESSED_NO_VISIBLE_ROUNDTRIP_VIEWPOINT";
      ++out.suppressed_no_visible_cluster_count;
      ++out.unlock_result.suppressed_cluster_count;
    }
  }

  // Deterministic ranking: highest effective expected unlock rate (r * N / (t_go + t_ret)) first.
  std::sort(out.supplement_candidates.begin(), out.supplement_candidates.end(),
            [](const SupplementCandidate& a, const SupplementCandidate& b) {
              const double da = std::max(1e-6, a.outbound_seconds + a.return_seconds);
              const double db = std::max(1e-6, b.outbound_seconds + b.return_seconds);
              const double va = (a.visible_ratio_r * a.unlocked_gain_n) / da;
              const double vb = (b.visible_ratio_r * b.unlocked_gain_n) / db;
              if (std::abs(va - vb) > 1e-9) return va > vb;
              return a.synthetic_viewpoint_id < b.synthetic_viewpoint_id;
            });

  const double stage_b_sec =
      std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
  out.elapsed_seconds = out.unlock_result.elapsed_seconds + stage_b_sec;
  return out;
}

// Full Stage 2 (M4a + M4b) pipeline:
// 1. Cluster M3-deferred TRUE_OCCLUSION cells and evaluate counterfactual
//    unlock gain N per cluster on isolated copies (formal base_graph untouched);
// 2. For each cluster with N > 0, run two-tier B generation:
//    - Tier 1: reuse already M3-verified round-trip candidates from base_graph;
//    - Tier 2: sparse ring/sector sampling around K within max_sampling_seconds,
//      pre-screened by known-only 3D visibility r and verified by formal M3
//      round-trip check on base_map;
// 3. Suppress zero-gain clusters, zero-visibility clusters, and fruitless
//    repeat scans recorded in SupplementScanMemory without new evidence.
inline M4ActiveObservationResult evaluateActiveSupplementObservations(
    Pose2 anchor_p,
    const std::vector<double>& anchor_compatible_yaws,
    const std::vector<CandidateInput>& base_candidates,
    const XYThetaSparseGraph& base_graph,
    const Map& base_map,
    const std::vector<unsigned char>& occupied,
    const KnownVisibilityMap& vis_map,
    const HtGateParams& base_gate,
    uint64_t map_version,
    const SparseGraphConfig& graph_cfg,
    const M4VisibilityConfig& m4_cfg = {},
    const SupplementScanMemory* scan_memory = nullptr,
    double now_sec = 0.0,
    const std::vector<unsigned char>& uncertain_rejected = {},
    const std::vector<int>& already_counted_ground_cells = {},
    const std::vector<int>& already_counted_frontier_cells = {},
    const CollisionPredicate& collision_fn = {},
    const ExecutionFailureMemory* failures = nullptr,
    const std::vector<Pose2>& transit_waypoints = {}) {
  M4ActiveObservationResult out;
  if (!base_gate.enabled || !base_gate.ready || !detail::preparedMap(&base_map)) {
    out.valid_input = false;
    out.error_reason = detail::mapFaultReason(base_gate);
    return out;
  }
  if (base_gate.max_direction_score_ablation) {
    out.valid_input = false;
    out.error_reason = "FORMAL_GATE_MUST_NOT_USE_ABLATION";
    return out;
  }
  if (!vis_map.wellFormed()) {
    out.valid_input = false;
    out.error_reason = "INVALID_VISIBILITY_MAP";
    return out;
  }
  if (!m4_vis_detail::visConfigValid(m4_cfg, base_gate.min_probability)) {
    out.valid_input = false;
    out.error_reason = "INVALID_M4_VISIBILITY_CONFIG";
    return out;
  }

  M4UnlockResult unlock_res = evaluateMissingRegionUnlockBenefits(
      anchor_p, anchor_compatible_yaws, base_candidates, base_graph, base_map,
      occupied, base_gate, graph_cfg, m4_cfg.unlock, uncertain_rejected,
      already_counted_ground_cells, already_counted_frontier_cells,
      collision_fn, failures, now_sec, transit_waypoints);
  if (!unlock_res.valid_input) {
    out.valid_input = false;
    out.error_reason = unlock_res.error_reason;
    out.unlock_result = std::move(unlock_res);
    return out;
  }

  return generateSupplementCandidatesFromUnlock(
      std::move(unlock_res), anchor_p, anchor_compatible_yaws, base_candidates,
      base_graph, base_map, vis_map, base_gate, map_version, graph_cfg, m4_cfg,
      scan_memory, now_sec, collision_fn, failures, transit_waypoints);
}

}  // namespace ht_cost_ns
