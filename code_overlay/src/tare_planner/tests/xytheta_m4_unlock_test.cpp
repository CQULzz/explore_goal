#include "ht_cost/xytheta_active_observation.h"
#include <cmath>
#include <iostream>
#include <limits>
#include <numeric>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

using namespace ht_cost_ns;

namespace {

int g_checks = 0;

void check(bool cond, const std::string& msg = "") {
  ++g_checks;
  if (!cond) {
    throw std::runtime_error("Failed check #" + std::to_string(g_checks) +
                             (msg.empty() ? "" : (": " + msg)));
  }
}

std::vector<int> rangeVec(int first, int last_inclusive) {
  std::vector<int> v;
  for (int i = first; i <= last_inclusive; ++i) v.push_back(i);
  return v;
}

Map makeUniformMap(int rows = 140, int cols = 140, double res = 0.1, float default_prob = 0.92f) {
  Map m;
  m.rows = rows;
  m.cols = cols;
  m.resolution = res;
  m.center_x = 0.0;
  m.center_y = 0.0;
  m.yaw = 0.0;
  m.heading_offset = 0.0;
  m.stamp = 300.0;
  const size_t n = static_cast<size_t>(rows) * static_cast<size_t>(cols);
  m.valid.assign(n, 1);
  m.physical_valid.assign(n, 1);
  for (int k = 0; k < 8; ++k) {
    m.probabilities[k].assign(n, default_prob);
  }
  return m;
}

void markWorldBoxObstacle(const Map& m,
                          std::vector<unsigned char>& occupied,
                          double x_min,
                          double x_max,
                          double y_min,
                          double y_max) {
  for (int r = 0; r < m.rows; ++r) {
    for (int c = 0; c < m.cols; ++c) {
      double wx = 0.0, wy = 0.0;
      cellCenterWorld(m, r, c, wx, wy);
      if (wx >= x_min && wx <= x_max && wy >= y_min && wy <= y_max) {
        occupied[static_cast<size_t>(r) * m.cols + c] = 1;
      }
    }
  }
}

std::set<std::pair<int, int>> markWorldBoxUnobserved(Map& m,
                                                     double x_min,
                                                     double x_max,
                                                     double y_min,
                                                     double y_max) {
  std::set<std::pair<int, int>> cells;
  for (int r = 0; r < m.rows; ++r) {
    for (int c = 0; c < m.cols; ++c) {
      double wx = 0.0, wy = 0.0;
      cellCenterWorld(m, r, c, wx, wy);
      if (wx >= x_min && wx <= x_max && wy >= y_min && wy <= y_max) {
        const size_t idx = static_cast<size_t>(r) * m.cols + c;
        m.physical_valid[idx] = 0;
        m.valid[idx] = 0;
        for (int k = 0; k < 8; ++k) {
          m.probabilities[k][idx] = std::numeric_limits<float>::quiet_NaN();
        }
        cells.insert({r, c});
      }
    }
  }
  return cells;
}

void setChannelScoreInBox(Map& m,
                          int channel,
                          float score,
                          double x_min,
                          double x_max,
                          double y_min,
                          double y_max) {
  for (int r = 0; r < m.rows; ++r) {
    for (int c = 0; c < m.cols; ++c) {
      double wx = 0.0, wy = 0.0;
      cellCenterWorld(m, r, c, wx, wy);
      if (wx >= x_min && wx <= x_max && wy >= y_min && wy <= y_max) {
        const size_t idx = static_cast<size_t>(r) * m.cols + c;
        if (m.valid[idx]) {
          m.probabilities[channel][idx] = score;
        }
      }
    }
  }
}

struct GraphSnapshot {
  size_t node_count = 0;
  size_t edge_count = 0;
  size_t audit_count = 0;
  std::vector<EdgeStatus> edge_statuses;
  std::vector<size_t> edge_traj_sizes;
  GraphAuditMetrics metrics{};

  static GraphSnapshot capture(const XYThetaSparseGraph& g) {
    GraphSnapshot s;
    s.node_count = g.nodes().size();
    s.edge_count = g.edges().size();
    s.audit_count = g.audits().size();
    s.metrics = g.metrics();
    for (const auto& e : g.edges()) {
      s.edge_statuses.push_back(e.status);
      s.edge_traj_sizes.push_back(e.trajectory.size());
    }
    return s;
  }

  bool operator==(const GraphSnapshot& o) const {
    return node_count == o.node_count && edge_count == o.edge_count &&
           audit_count == o.audit_count && edge_statuses == o.edge_statuses &&
           edge_traj_sizes == o.edge_traj_sizes &&
           metrics.total_candidates == o.metrics.total_candidates &&
           metrics.outbound_feasible_count == o.metrics.outbound_feasible_count &&
           metrics.round_trip_feasible_count == o.metrics.round_trip_feasible_count &&
           metrics.filtered_by_return_check_count == o.metrics.filtered_by_return_check_count &&
           metrics.deferred_insufficient_obs_count == o.metrics.deferred_insufficient_obs_count &&
           metrics.resolvable_m4_target_count == o.metrics.resolvable_m4_target_count &&
           metrics.known_blocked_count == o.metrics.known_blocked_count;
  }
};

struct HillsideGullyFixture {
  Map map;
  std::vector<unsigned char> occupied;
  HtGateParams gate;
  SparseGraphConfig cfg;
  Pose2 anchor_p{0.0, 0.0, 0.0};
  std::vector<CandidateInput> candidates;
  std::set<std::pair<int, int>> k_cells;
};

// Mountain gully bend on a hillside:
// - Inner ridge blocks direct P -> Q1/Q2 shortcut.
// - Outer cliff seals east bypass unless `open_alt_turning_apron` or `open_known_bypass` is true.
// - On the observed bend entrance (x in [1.9, 3.6], y in [-0.7, 0.7]), the hillside slopes
//   downhill toward SW so channels {3,4,5,6,7} are already unsafe (0.15 < 0.5) while
//   uphill/bend channels {0 (E), 1 (NE), 2 (N)} are traversable (0.90).
// - Setting `block_single_turn_heading = true` changes ONLY ONE channel (channel 1 = +45 deg)
//   at the observed bend entrance from 0.90 to 0.15 (< 0.5), blocking the required 0 -> +90 deg
//   turn while every cell still keeps max_k(prob) = 0.90 >= 0.5!
HillsideGullyFixture buildHillsideGullyFixture(bool block_single_turn_heading,
                                               bool open_alt_turning_apron,
                                               bool open_known_bypass) {
  HillsideGullyFixture f;
  f.map = makeUniformMap(140, 140, 0.1, 0.92f);  // [-7m, +7m] x [-7m, +7m]
  f.occupied.assign(static_cast<size_t>(f.map.rows * f.map.cols), 0);

  // Inner west ridge separating P/B from upper gully Q1/Q2
  markWorldBoxObstacle(f.map, f.occupied, 1.5, 2.1, 0.9, 4.8);
  // North cliff above Q1/Q2
  markWorldBoxObstacle(f.map, f.occupied, 1.5, 5.5, 3.8, 4.4);
  if (!open_alt_turning_apron && !open_known_bypass) {
    // Tight outer east cliff + south canyon rim sealing the L-bend so the
    // vehicle must enter east along y ~ 0 and turn north through the bend entrance!
    markWorldBoxObstacle(f.map, f.occupied, 3.7, 4.3, -1.6, 3.9);
    markWorldBoxObstacle(f.map, f.occupied, 1.5, 4.3, -1.6, -1.0);
  } else {
    // Wider east cliff at x = 5.4..5.9 (south rim stops at x=3.6 so east turning apron is open!)
    markWorldBoxObstacle(f.map, f.occupied, 5.4, 5.9, -1.6, 4.4);
    markWorldBoxObstacle(f.map, f.occupied, 1.5, 3.5, -1.6, -1.0);
  }

  // Enclosed obstacle ring around C = (-3.0, 0.0)
  markWorldBoxObstacle(f.map, f.occupied, -4.2, -1.8, -1.2, -0.9);
  markWorldBoxObstacle(f.map, f.occupied, -4.2, -1.8, 0.9, 1.2);
  markWorldBoxObstacle(f.map, f.occupied, -4.2, -3.9, -1.2, 1.2);
  markWorldBoxObstacle(f.map, f.occupied, -2.1, -1.8, -1.2, 1.2);

  // Occluded bend throat K across the gully bend:
  // When open_alt_turning_apron is true (and not open_known_bypass), K spans across
  // the throat [2.4, 5.3] x [0.85, 1.35] so BOTH the inner entrance and the outer
  // east turning apron still pass through K (hence Q1/Q2 remain deferred by K until
  // K is relaxed, while the outer turning apron avoids the blocked ch 1 at the inner
  // entrance!). When open_known_bypass is true, K stays [2.5, 3.1] so the east lane
  // x=4.5 completely bypasses K on KNOWN ground.
  if (open_alt_turning_apron && !open_known_bypass) {
    f.k_cells = markWorldBoxUnobserved(f.map, 2.4, 5.3, 0.85, 1.35);
  } else {
    f.k_cells = markWorldBoxUnobserved(f.map, 2.5, 3.1, 0.85, 1.35);
  }

  // Observed hillside cross-slope at the inner bend entrance [1.7, 3.7] x [-1.0, 0.8]:
  // Channels 3, 4, 5, 6, 7 are downhill/unsafe; channels 0 (E), 1 (NE), 2 (N) are safe.
  // Note: because the vehicle arrives facing east (ch 0) between the inner ridge (y>=0.9)
  // and south canyon rim (y<=-1.0), negotiating the L-bend north requires sweeping ch 0 -> ch 1 -> ch 2.
  for (int ch : {3, 4, 5, 6, 7}) {
    setChannelScoreInBox(f.map, ch, 0.15f, 1.6, 3.7, -1.1, 0.85);
  }
  if (block_single_turn_heading) {
    // Flip ONLY ONE heading channel (channel 1 = +45 deg, required turn-in from 0 -> +90)
    // in the already-observed inner bend entrance!
    setChannelScoreInBox(f.map, 1, 0.15f, 1.6, 3.7, -1.1, 0.85);
  }

  f.gate.configuration_scores = true;
  f.gate.footprint_radius = 0.5;
  f.gate.min_probability = 0.5;
  prepareMapFootprints(
      f.map, f.occupied, f.gate.footprint_radius, f.gate.min_probability, true);

  f.cfg.planner.cell = 0.35;
  f.cfg.planner.headings = 16;
  f.cfg.planner.turn_angles = {kPi / 8.0, kPi / 4.0};
  f.cfg.planner.max_radius = 6.5;
  f.cfg.planner.max_expansions = 15000;
  f.cfg.planner.max_search_seconds = 2.0;
  f.cfg.planner.goal_radius = 0.35;
  f.cfg.return_pos_radius = 0.35;
  f.cfg.return_yaw_tolerance = 0.2;

  CandidateInput cand_a;
  cand_a.viewpoint_id = 101;
  cand_a.position = {0.4, -2.4, 0.0};
  cand_a.direct_gain_cells = 60.0;
  cand_a.covered_ground_cells = rangeVec(1, 60);

  CandidateInput cand_b;
  cand_b.viewpoint_id = 102;
  cand_b.position = {0.9, 1.5, 0.0};
  cand_b.direct_gain_cells = 20.0;
  // Intentionally overlaps Q1 on ground cells [115..120] (6 cells) to verify
  // direct-observation overlap deduction in unlockedGainDeductingDirectView!
  cand_b.covered_ground_cells = rangeVec(101, 120);

  CandidateInput cand_q1;
  cand_q1.viewpoint_id = 103;
  cand_q1.position = {3.1, 2.3, 0.0};
  cand_q1.direct_gain_cells = 106.0;
  cand_q1.covered_ground_cells = rangeVec(115, 200);   // 86 ground cells
  cand_q1.covered_frontier_cells = rangeVec(10, 29);   // 20 frontier cells

  CandidateInput cand_q2;
  cand_q2.viewpoint_id = 104;
  cand_q2.position = {3.0, 2.9, 0.0};
  cand_q2.direct_gain_cells = 90.0;
  // Overlaps Q1 on 20 ground cells [181..200] + 10 frontier cells [20..29] = 30 duplicates!
  cand_q2.covered_ground_cells = rangeVec(181, 240);   // 60 ground cells
  cand_q2.covered_frontier_cells = rangeVec(20, 49);   // 30 frontier cells

  CandidateInput cand_c;
  cand_c.viewpoint_id = 105;
  cand_c.position = {-3.0, 0.0, 0.0};
  cand_c.direct_gain_cells = 100.0;
  cand_c.covered_ground_cells = rangeVec(500, 599);

  f.candidates = {cand_a, cand_b, cand_q1, cand_q2, cand_c};
  return f;
}

void testGullyBendUnlockDeduplicationAndNoLeakage() {
  const auto f = buildHillsideGullyFixture(false, false, false);
  XYThetaSparseGraph base_graph;
  base_graph.evaluateCandidatesFromAnchor(
      f.anchor_p, {0.0}, f.candidates, &f.map, f.gate, 1, f.cfg);

  check(base_graph.metrics().round_trip_feasible_count == 2, "A and B must pass M3 round-trip");
  check(base_graph.audits()[2].resolvable_for_m4 && base_graph.audits()[3].resolvable_for_m4,
        "Q1 and Q2 must be deferred by bend occlusion K");
  check(base_graph.audits()[4].outbound_status == EdgeStatus::KNOWN_BLOCKED,
        "enclosed C must be KNOWN_BLOCKED");

  const GraphSnapshot before = GraphSnapshot::capture(base_graph);

  M4UnlockConfig m4_cfg;
  m4_cfg.neural_context_half_window_cells = 0;  // map.valid already 1 outside K
  const M4UnlockResult res = evaluateMissingRegionUnlockBenefits(
      f.anchor_p, {0.0}, f.candidates, base_graph, f.map, f.occupied, f.gate, f.cfg, m4_cfg);

  // Formal road network must remain 100% untouched (zero hypothetical edges!).
  const GraphSnapshot after = GraphSnapshot::capture(base_graph);
  check(before == after, "M4a must NEVER mutate formal base_graph or leave hypothetical edges");

  check(res.valid_input, "M4a input must be valid");
  check(res.all_clusters.size() == 1, "Q1 and Q2 missing cells must merge into 1 cluster K");
  check(res.cluster_evaluations.size() == 1);
  const auto& ev = res.cluster_evaluations[0];
  check(!ev.suppressed, "nominal bend cluster must NOT be suppressed");
  check(ev.cluster.blocked_viewpoint_ids == std::vector<int>({103, 104}),
        "cluster K must record both blocked viewpoints Q1 and Q2");
  check(ev.newly_unlocked_viewpoint_ids == std::vector<int>({103, 104}),
        "relaxing K on copy must unlock both Q1 and Q2 with round-trip feasibility");

  // Exact deduplicated union:
  // Ground: [115..240] = 126, Frontier: [10..49] = 40 -> total 166 (not 106 + 90 = 196!)
  check(std::abs(ev.unlocked_potential_gain_n - 166.0) < 1e-9,
        "overlapping Q1+Q2 ground and frontier tokens must deduplicate to exact union 166");
  check(ev.deduplicated_unlocked_tokens.size() == 166);

  // Deduct cells already directly observed by candidate B ([115..120] = 6 cells):
  const double net_n_for_b = unlockedGainDeductingDirectView(ev, &f.candidates[1]);
  check(std::abs(net_n_for_b - 160.0) < 1e-9,
        "must deduct cells already counted in B's direct observation G(B): 166 - 6 = 160");

  // Also test deducting already_counted_ground_cells / frontier_cells directly in M4a call:
  const M4UnlockResult res_deducted = evaluateMissingRegionUnlockBenefits(
      f.anchor_p, {0.0}, f.candidates, base_graph, f.map, f.occupied, f.gate, f.cfg, m4_cfg,
      {}, rangeVec(115, 120), rangeVec(10, 14));
  check(std::abs(res_deducted.cluster_evaluations[0].unlocked_potential_gain_n - 155.0) < 1e-9,
        "already_counted ground (6) + frontier (5) must reduce N from 166 to 155");

  std::cout << "gully_nominal_unlock N=" << ev.unlocked_potential_gain_n
            << " net_for_B=" << net_n_for_b
            << " unlocked_views=" << ev.newly_unlocked_viewpoint_ids.size() << "\n";
}

void testSingleHeadingBlockZeroingAblationAndAlternateRoutes() {
  // 1. Nominal bend cluster reference (captured from nominal map so we can also
  //    probe M4a directly on the blocked-heading map even when M3 already rejects Q!).
  const auto f_nom = buildHillsideGullyFixture(false, false, false);
  XYThetaSparseGraph g_nom;
  g_nom.evaluateCandidatesFromAnchor(
      f_nom.anchor_p, {0.0}, f_nom.candidates, &f_nom.map, f_nom.gate, 1, f_nom.cfg);
  const auto nom_clusters = clusterMissingRegions(g_nom, f_nom.map, f_nom.candidates);
  check(nom_clusters.size() == 1);

  // 2. Single-heading block at observed bend entrance (ch 1 = +45 deg flipped from 0.90 to 0.15):
  //    Every cell still has max_k(prob) = 0.90 >= 0.5!
  const auto f_blk = buildHillsideGullyFixture(true, false, false);
  XYThetaSparseGraph g_blk;
  g_blk.evaluateCandidatesFromAnchor(
      f_blk.anchor_p, {0.0}, f_blk.candidates, &f_blk.map, f_blk.gate, 2, f_blk.cfg);

  // Full M3 -> M4a pipeline: Pass 2 already honors real directional heading constraints,
  // so Q1 and Q2 are NOT resolvable via K (0 resolvable M4 clusters -> N = 0)!
  std::cout << "blk_m3 Q1=" << g_blk.audits()[2].summary_reason
            << " Q2=" << g_blk.audits()[3].summary_reason << "\n";
  check(!g_blk.audits()[2].round_trip_feasible && !g_blk.audits()[2].resolvable_for_m4 &&
            !g_blk.audits()[3].round_trip_feasible && !g_blk.audits()[3].resolvable_for_m4,
        "single required turn heading < 0.5 at observed entrance blocks Q1/Q2 in M3");
  check(g_blk.audits()[2].outbound_status == EdgeStatus::KNOWN_BLOCKED &&
            g_blk.audits()[3].outbound_status == EdgeStatus::KNOWN_BLOCKED,
        "single-heading block must exhaust cleanly as KNOWN_BLOCKED (not SEARCH_TIMEOUT)");
  M4UnlockConfig m4_normal;
  m4_normal.neural_context_half_window_cells = 0;
  m4_normal.max_direction_score_ablation = false;
  const M4UnlockResult res_blk_pipeline = evaluateMissingRegionUnlockBenefits(
      f_blk.anchor_p, {0.0}, f_blk.candidates, g_blk, f_blk.map, f_blk.occupied,
      f_blk.gate, f_blk.cfg, m4_normal);
  check(res_blk_pipeline.valid_input && res_blk_pipeline.all_clusters.empty(),
        "blocked single heading yields zero resolvable M4 clusters");

  // Direct M4a counterfactual evaluation of cluster K on the single-heading-blocked map:
  // Normal directional M4a MUST compute N == 0!
  const ClusterUnlockEvaluation ev_blk_normal = evaluateClusterUnlockBenefit(
      nom_clusters[0], f_blk.anchor_p, {0.0}, f_blk.candidates, g_blk,
      f_blk.map, f_blk.occupied, f_blk.gate, f_blk.cfg, m4_normal);
  check(ev_blk_normal.newly_unlocked_viewpoint_ids.empty(),
        "single-heading block with no alternate path must unlock 0 viewpoints");
  check(ev_blk_normal.unlocked_potential_gain_n == 0.0 && ev_blk_normal.suppressed &&
            ev_blk_normal.suppression_reason == "SUPPRESSED_ZERO_UNLOCK_GAIN",
        "single-heading block must yield N == 0 and SUPPRESSED_ZERO_UNLOCK_GAIN");

  // Max-over-8-directions ablation on the EXACT SAME single-heading-blocked map:
  // Since max_k = 0.90 >= 0.5 at the bend entrance, ablation computes N == 166 > 0!
  M4UnlockConfig m4_ablation = m4_normal;
  m4_ablation.max_direction_score_ablation = true;
  const ClusterUnlockEvaluation ev_blk_ablation = evaluateClusterUnlockBenefit(
      nom_clusters[0], f_blk.anchor_p, {0.0}, f_blk.candidates, g_blk,
      f_blk.map, f_blk.occupied, f_blk.gate, f_blk.cfg, m4_ablation);
  check(ev_blk_ablation.newly_unlocked_viewpoint_ids == std::vector<int>({103, 104}),
        "max-direction ablation ignores single blocked channel and unlocks Q1/Q2");
  check(std::abs(ev_blk_ablation.unlocked_potential_gain_n - 166.0) < 1e-9,
        "max-direction ablation computes N == 166 > 0 on single-heading-blocked map");

  // 3. Alternate route A (outer turning apron avoids blocked ch 1, still passes through K):
  //    Keep the EXACT SAME ch 1 = 0.15 block at the inner entrance, open east apron ->
  //    normal directional M4a MUST still find the valid round-trip path through K and give N = 166!
  const auto f_alt_k = buildHillsideGullyFixture(true, true, false);
  XYThetaSparseGraph g_alt_k;
  g_alt_k.evaluateCandidatesFromAnchor(
      f_alt_k.anchor_p, {0.0}, f_alt_k.candidates, &f_alt_k.map, f_alt_k.gate, 3, f_alt_k.cfg);
  check(g_alt_k.audits()[2].resolvable_for_m4 && g_alt_k.audits()[3].resolvable_for_m4,
        "with alternate east turning apron into K, Q1/Q2 are deferred by K instead of blocked");
  const M4UnlockResult res_alt_k = evaluateMissingRegionUnlockBenefits(
      f_alt_k.anchor_p, {0.0}, f_alt_k.candidates, g_alt_k, f_alt_k.map, f_alt_k.occupied,
      f_alt_k.gate, f_alt_k.cfg, m4_normal);
  check(res_alt_k.valid_input && res_alt_k.cluster_evaluations.size() == 1);
  check(std::abs(res_alt_k.cluster_evaluations[0].unlocked_potential_gain_n - 166.0) < 1e-9,
        "alternate turning apron retains full N == 166 under normal directional M4a");

  // 4. Alternate route B (verified KNOWN bypass avoids K entirely while inner ch 1 is blocked):
  const auto f_bypass = buildHillsideGullyFixture(true, false, true);
  XYThetaSparseGraph g_bypass;
  g_bypass.evaluateCandidatesFromAnchor(
      f_bypass.anchor_p, {0.0}, f_bypass.candidates, &f_bypass.map, f_bypass.gate, 4, f_bypass.cfg);
  check(g_bypass.audits()[2].round_trip_feasible && g_bypass.audits()[3].round_trip_feasible,
        "verified east bypass reaches Q1/Q2 directly in M3 without needing K");

  std::cout << "single_heading_block N_normal=" << ev_blk_normal.unlocked_potential_gain_n
            << " N_maxdir_ablation=" << ev_blk_ablation.unlocked_potential_gain_n
            << " N_alt_apron=" << res_alt_k.cluster_evaluations[0].unlocked_potential_gain_n << "\n";
}

void testMultiClusterIsolationSerialKAndTopMCap() {
  // Construct 3 independent occluded corridors radiating from P = (0, 0, 0):
  // - East corridor (+X): K_east blocks Q_east1 (gain 80) + Q_east2 (gain 40) = 120;
  //   further east sits a SECOND serial occlusion K_east_deep blocking Q_serial (gain 90)!
  //   Relaxing K_east alone MUST unlock Q_east1 + Q_east2 (120) and MUST NOT unlock Q_serial!
  // - North corridor (+Y): K_north blocks Q_north (gain 50).
  // - South corridor (-Y): K_south blocks Q_south (gain 30).
  Map m = makeUniformMap(140, 140, 0.1, 0.92f);
  std::vector<unsigned char> occupied(static_cast<size_t>(m.rows * m.cols), 0);

  // Seal corridors with thin walls so each target is only reachable down its own corridor.
  // East corridor: y in [-0.9, +0.9], x in [0.9, 5.5]
  markWorldBoxObstacle(m, occupied, 1.0, 5.8, 0.9, 1.3);
  markWorldBoxObstacle(m, occupied, 1.0, 5.8, -1.3, -0.9);
  // North corridor: x in [-0.9, +0.9], y in [0.9, 4.5]
  markWorldBoxObstacle(m, occupied, -1.3, -0.9, 1.0, 4.8);
  markWorldBoxObstacle(m, occupied, 0.9, 1.3, 1.0, 4.8);
  // South corridor: x in [-0.9, +0.9], y in [-4.5, -0.9]
  markWorldBoxObstacle(m, occupied, -1.3, -0.9, -4.8, -1.0);
  markWorldBoxObstacle(m, occupied, 0.9, 1.3, -4.8, -1.0);
  // Outer back walls so corridors cannot loop around externally
  markWorldBoxObstacle(m, occupied, 5.5, 5.8, -1.3, 1.3);
  markWorldBoxObstacle(m, occupied, -1.3, 1.3, 4.5, 4.8);
  markWorldBoxObstacle(m, occupied, -1.3, 1.3, -4.8, -4.5);

  markWorldBoxUnobserved(m, 1.5, 1.9, -0.7, 0.7);    // K_east
  markWorldBoxUnobserved(m, 3.6, 4.0, -0.7, 0.7);    // K_east_deep (serial!)
  markWorldBoxUnobserved(m, -0.7, 0.7, 1.6, 2.0);    // K_north
  markWorldBoxUnobserved(m, -0.7, 0.7, -2.0, -1.6);  // K_south

  HtGateParams gate;
  gate.configuration_scores = true;
  gate.footprint_radius = 0.45;
  gate.min_probability = 0.5;
  prepareMapFootprints(m, occupied, gate.footprint_radius, gate.min_probability, true);

  SparseGraphConfig cfg;
  cfg.planner.max_radius = 6.2;
  cfg.planner.max_expansions = 10000;
  cfg.planner.max_search_seconds = 2.0;

  CandidateInput q_east1, q_east2, q_serial, q_north, q_south;
  q_east1.viewpoint_id = 201;
  q_east1.position = {2.8, 0.0, 0.0};
  q_east1.covered_ground_cells = rangeVec(1, 80);

  q_east2.viewpoint_id = 202;
  q_east2.position = {2.9, 0.1, 0.0};
  q_east2.covered_ground_cells = rangeVec(61, 120);  // 20 overlap with q_east1 -> union 120

  q_serial.viewpoint_id = 203;
  q_serial.position = {4.8, 0.0, 0.0};
  q_serial.covered_ground_cells = rangeVec(301, 390);  // 90 cells behind K_east + K_east_deep

  q_north.viewpoint_id = 204;
  q_north.position = {0.0, 3.2, 0.0};
  q_north.covered_ground_cells = rangeVec(401, 450);  // 50 cells

  q_south.viewpoint_id = 205;
  q_south.position = {0.0, -3.2, 0.0};
  q_south.covered_ground_cells = rangeVec(501, 530);  // 30 cells

  const std::vector<CandidateInput> cands{q_east1, q_east2, q_serial, q_north, q_south};
  XYThetaSparseGraph base_graph;
  base_graph.evaluateCandidatesFromAnchor({0.0, 0.0, 0.0}, {0.0}, cands, &m, gate, 1, cfg);
  check(base_graph.metrics().resolvable_m4_target_count == 5, "all 5 corridor targets deferred");

  // Full evaluation (max_clusters = 8)
  M4UnlockConfig m4_all;
  m4_all.neural_context_half_window_cells = 0;
  m4_all.max_clusters_to_evaluate = 8;
  const M4UnlockResult res_all = evaluateMissingRegionUnlockBenefits(
      {0.0, 0.0, 0.0}, {0.0}, cands, base_graph, m, occupied, gate, cfg, m4_all);
  check(res_all.valid_input && res_all.all_clusters.size() == 4,
        "must discover 4 separated clusters (K_east, K_east_deep, K_north, K_south)");
  check(res_all.truncated_cluster_count == 0);

  // Verify strict single-K isolation on every cluster:
  bool saw_east = false, saw_east_deep = false, saw_north = false, saw_south = false;
  for (const auto& ev : res_all.cluster_evaluations) {
    if (ev.cluster.centroid.x > 1.0 && ev.cluster.centroid.x < 2.5) {
      saw_east = true;
      // Relaxing K_east alone unlocks q_east1 & q_east2 (N = 120), NOT q_serial (still blocked by K_east_deep)!
      check(ev.newly_unlocked_viewpoint_ids == std::vector<int>({201, 202}),
            "K_east alone unlocks ONLY q_east1 & q_east2, not q_serial/q_north/q_south");
      check(std::abs(ev.unlocked_potential_gain_n - 120.0) < 1e-9);
    } else if (ev.cluster.centroid.x > 3.0) {
      saw_east_deep = true;
      // Relaxing K_east_deep alone unlocks NOTHING because K_east still blocks the entrance!
      check(ev.newly_unlocked_viewpoint_ids.empty() && ev.unlocked_potential_gain_n == 0.0 &&
                ev.suppressed,
            "K_east_deep alone unlocks 0 viewpoints while K_east remains unobserved");
    } else if (ev.cluster.centroid.y > 1.0) {
      saw_north = true;
      check(ev.newly_unlocked_viewpoint_ids == std::vector<int>({204}) &&
                std::abs(ev.unlocked_potential_gain_n - 50.0) < 1e-9);
    } else if (ev.cluster.centroid.y < -1.0) {
      saw_south = true;
      check(ev.newly_unlocked_viewpoint_ids == std::vector<int>({205}) &&
                std::abs(ev.unlocked_potential_gain_n - 30.0) < 1e-9);
    }
  }
  check(saw_east && saw_east_deep && saw_north && saw_south, "all 4 clusters audited");

  // Top-M truncation test (cap = 2): must evaluate top-2 highest-priority clusters and report truncated = 2
  M4UnlockConfig m4_cap = m4_all;
  m4_cap.max_clusters_to_evaluate = 2;
  const M4UnlockResult res_cap = evaluateMissingRegionUnlockBenefits(
      {0.0, 0.0, 0.0}, {0.0}, cands, base_graph, m, occupied, gate, cfg, m4_cap);
  check(res_cap.all_clusters.size() == 4);
  check(res_cap.cluster_evaluations.size() == 2);
  check(res_cap.truncated_cluster_count == 2, "must accurately report top-M truncated cluster count");

  std::cout << "multi_cluster clusters=" << res_all.all_clusters.size()
            << " top2_truncated=" << res_cap.truncated_cluster_count << "\n";
}

void testNeural51x51ContextRecoveryAndUncertainVeto() {
  // Real 0.04m resolution (160 x 160 = 6.4m x 6.4m) matching tools/ht_cupy_bridge/ht_support.py
  // with W = 25 (51x51 box = 2601 cells, threshold >= 0.90).
  const int R = 160, C = 160, W = 25;
  Map m = makeUniformMap(R, C, 0.04, 0.90f);
  const size_t n = static_cast<size_t>(R) * static_cast<size_t>(C);
  std::vector<unsigned char> occupied(n, 0);
  std::vector<unsigned char> uncertain_rejected(n, 0);

  // Place a 20x20 = 400-cell missing occlusion K at rows [70..89], cols [70..89]
  // (400 / 2601 = 15.38% > 10% -> drops 51x51 support below 0.90 around K!).
  MissingCluster k_cluster;
  k_cluster.cluster_id = 0;
  for (int r = 70; r <= 89; ++r) {
    for (int c = 70; c <= 89; ++c) {
      const size_t idx = static_cast<size_t>(r) * C + c;
      m.physical_valid[idx] = 0;
      double wx = 0.0, wy = 0.0;
      cellCenterWorld(m, r, c, wx, wy);
      k_cluster.cells.push_back({r, c, wx, wy});
    }
  }

  // Place a measured physical obstacle wall right next to K (rows [70..89], cols [62..67]):
  // Per ht_support.py, known = observed | occupied, so this obstacle counts as KNOWN context
  // and must NOT block halo recovery on observed ground between the wall and K!
  for (int r = 70; r <= 89; ++r) {
    for (int c = 62; c <= 67; ++c) {
      occupied[static_cast<size_t>(r) * C + c] = 1;
      m.physical_valid[static_cast<size_t>(r) * C + c] = 0;  // obstacle cell has non-ground physical_valid
    }
  }

  // Place ONE explicit uncertain quality-reject cell near the east side of K at (80, 102):
  // Cells within +/-25 of (80, 102) MUST stay valid == 0 even after K is relaxed!
  uncertain_rejected[static_cast<size_t>(80) * C + 102] = 1;

  // Set one observed valid cell far from K to have a distinct directional score (0.22 on ch 3)
  // to verify observed directional probabilities are never altered.
  const size_t watch_idx = static_cast<size_t>(30) * C + 30;
  m.probabilities[3][watch_idx] = 0.22f;

  // Compute ground-truth base_map.valid using the exact ht_support.py 51x51 rule!
  for (int r = 0; r < R; ++r) {
    for (int c = 0; c < C; ++c) {
      const int r0 = std::max(0, r - W), r1 = std::min(R - 1, r + W);
      const int c0 = std::max(0, c - W), c1 = std::min(C - 1, c + W);
      int known_cnt = 0;
      bool any_uncertain = false;
      for (int rr = r0; rr <= r1; ++rr) {
        for (int cc = c0; cc <= c1; ++cc) {
          const size_t j = static_cast<size_t>(rr) * C + cc;
          if (m.physical_valid[j] || occupied[j]) ++known_cnt;
          if (!occupied[j] && uncertain_rejected[j]) any_uncertain = true;
        }
      }
      const double ratio =
          static_cast<double>(known_cnt) / static_cast<double>((r1 - r0 + 1) * (c1 - c0 + 1));
      const size_t idx = static_cast<size_t>(r) * C + c;
      const bool ok = (ratio >= 0.90) && !any_uncertain && !occupied[idx];
      m.valid[idx] = ok ? 1 : 0;
      if (!ok) {
        for (int k = 0; k < 8; ++k) {
          m.probabilities[k][idx] = std::numeric_limits<float>::quiet_NaN();
        }
      }
    }
  }

  HtGateParams gate;
  gate.configuration_scores = true;
  gate.footprint_radius = 0.4;
  gate.min_probability = 0.5;
  prepareMapFootprints(m, occupied, gate.footprint_radius, gate.min_probability, true);

  // Confirm halo cell (80, 68) — physically observed ground nestled between the obstacle wall
  // (cols 62..67) and K (cols 70..89), outside the +/-25 radius of uncertain (80, 102) —
  // starts with base_map.valid == 0 because of K!
  const size_t halo_west = static_cast<size_t>(80) * C + 68;
  check(m.physical_valid[halo_west] == 1 && m.valid[halo_west] == 0,
        "west halo cell between wall and K must start valid==0 due to 51x51 context drop");

  // Confirm east cell (80, 95) — within +/-25 of BOTH K and uncertain (80, 102) — starts valid==0.
  const size_t halo_uncertain = static_cast<size_t>(80) * C + 95;
  check(m.physical_valid[halo_uncertain] == 1 && m.valid[halo_uncertain] == 0);

  M4UnlockConfig m4_cfg;
  m4_cfg.neural_context_half_window_cells = W;
  m4_cfg.neural_context_min_ratio = 0.90;
  int recovered_count = 0;
  const Map cf = buildCounterfactualMapForCluster(
      m, occupied, k_cluster, gate, m4_cfg, uncertain_rejected, &recovered_count);

  int vetoed_inside = 0, clear_inside = 0;
  for (const auto& cell : k_cluster.cells) {
    const size_t i = static_cast<size_t>(cell.row) * C + cell.col;
    if (!cf.physical_valid[i] || m.physical_valid[i]) continue;
    if (cell.col >= 77 && !cf.valid[i]) ++vetoed_inside;
    if (cell.col < 77 && cf.valid[i]) ++clear_inside;
  }
  check(vetoed_inside == 260 && clear_inside == 140,
        "within K only 140 of 400 hypothetical fills survive the quality veto");
  std::cout << "inside_k_vetoed=" << vetoed_inside << " inside_k_valid=" << clear_inside << "\n";
  check(recovered_count > 100, "relaxing K must recover the 51x51 neural context halo around K");
  check(cf.valid[halo_west] == 1,
        "west halo cell beside obstacle wall must recover valid==1 (obstacles count as known)");
  check(cf.valid[halo_uncertain] == 0,
        "cell within 51x51 of uncertain_rejected must remain valid==0 (veto preserved)");
  check(cf.blocked_footprint[0] == m.blocked_footprint[0],
        "physical obstacle blocked_footprint must remain 100% preserved");
  check(std::abs(cf.probabilities[3][watch_idx] - 0.22f) < 1e-6f,
        "observed directional probabilities must remain untouched");
  check(m.valid[halo_west] == 0 && m.physical_valid[static_cast<size_t>(80) * C + 80] == 0,
        "base_map must remain completely unmodified");

  // End-to-end D5 verification: place anchor P and target Q on opposite sides of K
  // on a 0.04m corridor where K's 51x51 halo drops observed ground beside K to valid==0!
  // Without D5 (W=0), relaxing K alone leaves the halo valid==0 so Q stays locked (N=0);
  // with D5 (W=25), relaxing K recovers the 51x51 halo and unlocks Q round-trip (N=80)!
  Map corr = makeUniformMap(R, C, 0.04, 0.90f);
  std::vector<unsigned char> corr_occ(n, 0);
  // Corridor walls along rows [0..56] and [103..159] (with 0.4m=10-cell footprint dilation,
  // wall-free center lane is rows [68..91]); missing occlusion K spans rows [68..92], cols [70..89]
  // (25x20 = 500 cells -> 51x51 ratio drops to 0.808 < 0.90 around K, creating a real D5 halo!).
  for (int r = 0; r < R; ++r) {
    for (int c = 0; c < C; ++c) {
      if (r < 57 || r >= 103) corr_occ[static_cast<size_t>(r) * C + c] = 1;
    }
  }
  for (int r = 68; r <= 92; ++r) {
    for (int c = 70; c <= 89; ++c) {
      corr.physical_valid[static_cast<size_t>(r) * C + c] = 0;
    }
  }
  // Compute base_map.valid with the exact 51x51 rule using 2D prefix sums
  const int stride = C + 1;
  std::vector<int> pref(static_cast<size_t>(R + 1) * stride, 0);
  for (int r = 0; r < R; ++r) {
    int rs = 0;
    for (int c = 0; c < C; ++c) {
      const size_t j = static_cast<size_t>(r) * C + c;
      rs += (corr.physical_valid[j] || corr_occ[j]) ? 1 : 0;
      pref[static_cast<size_t>(r + 1) * stride + (c + 1)] =
          pref[static_cast<size_t>(r) * stride + (c + 1)] + rs;
    }
  }
  for (int r = 0; r < R; ++r) {
    for (int c = 0; c < C; ++c) {
      const int r0 = std::max(0, r - W), r1 = std::min(R - 1, r + W);
      const int c0 = std::max(0, c - W), c1 = std::min(C - 1, c + W);
      const int sum = pref[static_cast<size_t>(r1 + 1) * stride + (c1 + 1)] -
                      pref[static_cast<size_t>(r0) * stride + (c1 + 1)] -
                      pref[static_cast<size_t>(r1 + 1) * stride + c0] +
                      pref[static_cast<size_t>(r0) * stride + c0];
      const double ratio =
          static_cast<double>(sum) / static_cast<double>((r1 - r0 + 1) * (c1 - c0 + 1));
      const size_t idx = static_cast<size_t>(r) * C + c;
      corr.valid[idx] = (ratio >= 0.90 && !corr_occ[idx]) ? 1 : 0;
      if (!corr.valid[idx]) {
        for (int k = 0; k < 8; ++k) {
          corr.probabilities[k][idx] = std::numeric_limits<float>::quiet_NaN();
        }
      }
    }
  }
  prepareMapFootprints(corr, corr_occ, gate.footprint_radius, gate.min_probability, true);
  // Note: col increases along -Y in canonical HT map, so col 130 -> y = -2.02, col 30 -> y = +1.98
  double p_wx = 0.0, p_wy = 0.0, q_wx = 0.0, q_wy = 0.0;
  cellCenterWorld(corr, 80, 130, p_wx, p_wy);
  cellCenterWorld(corr, 80, 30, q_wx, q_wy);
  SparseGraphConfig corr_cfg;
  corr_cfg.planner.max_radius = 5.0;
  corr_cfg.planner.max_search_seconds = 1.5;
  CandidateInput q_corr;
  q_corr.viewpoint_id = 601;
  q_corr.position = {q_wx, q_wy, 0.0};
  q_corr.covered_ground_cells = rangeVec(1, 80);

  XYThetaSparseGraph g_corr;
  g_corr.evaluateCandidatesFromAnchor(
      {p_wx, p_wy, kPi / 2.0}, {kPi / 2.0}, {q_corr}, &corr, gate, 1, corr_cfg);
  check(g_corr.audits()[0].resolvable_for_m4, "0.04m corridor Q deferred by K + 51x51 halo");

  M4UnlockConfig cfg_no_d5 = m4_cfg;
  cfg_no_d5.neural_context_half_window_cells = 0;
  const auto res_no_d5 = evaluateMissingRegionUnlockBenefits(
      {p_wx, p_wy, kPi / 2.0}, {kPi / 2.0}, {q_corr}, g_corr, corr, corr_occ,
      gate, corr_cfg, cfg_no_d5);
  check(res_no_d5.valid_input && res_no_d5.cluster_evaluations.size() == 1);
  check(res_no_d5.cluster_evaluations[0].unlocked_potential_gain_n == 0.0,
        "without D5 51x51 halo recovery (W=0), halo stays valid==0 so Q cannot unlock");

  M4UnlockConfig cfg_with_d5 = m4_cfg;
  cfg_with_d5.neural_context_half_window_cells = W;
  const auto res_with_d5 = evaluateMissingRegionUnlockBenefits(
      {p_wx, p_wy, kPi / 2.0}, {kPi / 2.0}, {q_corr}, g_corr, corr, corr_occ,
      gate, corr_cfg, cfg_with_d5);
  check(res_with_d5.valid_input && res_with_d5.cluster_evaluations.size() == 1);
  check(res_with_d5.cluster_evaluations[0].recovered_context_cell_count > 100 &&
            std::abs(res_with_d5.cluster_evaluations[0].unlocked_potential_gain_n - 80.0) < 1e-9,
        "with D5 51x51 halo recovery (W=25), halo recovers and Q unlocks round-trip N==80");

  std::cout << "context_51x51_recovered_cells=" << recovered_count
            << " d5_e2e_W0_N=" << res_no_d5.cluster_evaluations[0].unlocked_potential_gain_n
            << " d5_e2e_W25_N=" << res_with_d5.cluster_evaluations[0].unlocked_potential_gain_n
            << "\n";
}

void testReturnOnlyRejectionAndEdgeCases() {
  // 1. Outbound-only unlocked candidate (can drive east at yaw=0 across K to reach Q on cf_map,
  //    but cannot match P's required return yaw=pi because ch 1..7 including ch 4 (yaw=pi) are
  //    0.12 < 0.5 outside K — even if K itself were omnidirectional!) MUST NOT contribute to N!
  Map slot = makeUniformMap(120, 120, 0.1, 0.92f);
  std::vector<unsigned char> occ(static_cast<size_t>(slot.rows * slot.cols), 0);
  for (int ch : {1, 2, 3, 4, 5, 6, 7}) {
    std::fill(slot.probabilities[ch].begin(), slot.probabilities[ch].end(), 0.12f);
  }
  markWorldBoxUnobserved(slot, 0.8, 1.2, -0.5, 0.5);
  HtGateParams gate;
  gate.configuration_scores = true;
  gate.footprint_radius = 0.45;
  gate.min_probability = 0.5;
  prepareMapFootprints(slot, occ, gate.footprint_radius, gate.min_probability, true);

  SparseGraphConfig cfg;
  cfg.planner.max_radius = 5.0;
  cfg.return_pos_radius = 0.3;
  cfg.return_yaw_tolerance = 0.15;

  CandidateInput q_oneway;
  q_oneway.viewpoint_id = 301;
  q_oneway.position = {2.0, 0.0, 0.0};
  q_oneway.covered_ground_cells = rangeVec(1, 75);

  XYThetaSparseGraph g_slot;
  g_slot.evaluateCandidatesFromAnchor({0.0, 0.0, 0.0}, {kPi}, {q_oneway}, &slot, gate, 1, cfg);
  check(g_slot.audits()[0].resolvable_for_m4, "outbound deferred by K");

  M4UnlockConfig m4_cfg;
  m4_cfg.neural_context_half_window_cells = 0;
  const M4UnlockResult res_oneway = evaluateMissingRegionUnlockBenefits(
      {0.0, 0.0, 0.0}, {kPi}, {q_oneway}, g_slot, slot, occ, gate, cfg, m4_cfg);
  check(res_oneway.valid_input && res_oneway.cluster_evaluations.size() == 1);
  const auto& ev_ow = res_oneway.cluster_evaluations[0];
  check(ev_ow.newly_unlocked_viewpoint_ids.empty(),
        "outbound-only unlocked candidate without valid return MUST NOT count as unlocked");
  check(ev_ow.outbound_only_unlocked_viewpoint_ids == std::vector<int>({301}),
        "outbound-only candidate must be transparently audited");
  check(ev_ow.unlocked_potential_gain_n == 0.0 && ev_ow.suppressed,
        "outbound-only candidate yields N == 0");

  // 2. Non-resolvable deferrals (OUTSIDE_WINDOW & pure CONTEXT_INVALID) produce 0 M4 clusters!
  Map ctx_map = makeUniformMap(100, 100, 0.1, 0.92f);
  std::vector<unsigned char> ctx_occ(static_cast<size_t>(ctx_map.rows * ctx_map.cols), 0);
  // Wall of CONTEXT_INVALID across x = 1.5 (physical_valid == 1, valid == 0)
  for (int r = 0; r < ctx_map.rows; ++r) {
    for (int c = 0; c < ctx_map.cols; ++c) {
      double wx = 0.0, wy = 0.0;
      cellCenterWorld(ctx_map, r, c, wx, wy);
      if (wx >= 1.2 && wx <= 1.8) {
        ctx_map.valid[static_cast<size_t>(r) * ctx_map.cols + c] = 0;
      }
    }
  }
  prepareMapFootprints(ctx_map, ctx_occ, gate.footprint_radius, gate.min_probability, true);
  CandidateInput q_ctx, q_out;
  q_ctx.viewpoint_id = 401;
  q_ctx.position = {2.5, 0.0, 0.0};
  q_ctx.direct_gain_cells = 50.0;
  q_out.viewpoint_id = 402;
  q_out.position = {-4.8, 0.0, 0.0};  // footprint spills outside [-5, +5] window
  q_out.direct_gain_cells = 50.0;

  XYThetaSparseGraph g_nonres;
  g_nonres.evaluateCandidatesFromAnchor(
      {0.0, 0.0, 0.0}, {0.0}, {q_ctx, q_out}, &ctx_map, gate, 1, cfg);
  check(clusterMissingRegions(g_nonres, ctx_map, {q_ctx, q_out}).empty(),
        "OUTSIDE_WINDOW and pure CONTEXT_INVALID must produce 0 M4 clusters");

  // 3. Invalid config / unready gate / mismatched mask sizes rejected cleanly without throwing:
  HtGateParams unready = gate;
  unready.ready = false;
  unready.fault_status = "HT_MAP_STALE";
  const auto res_unready = evaluateMissingRegionUnlockBenefits(
      {0.0, 0.0, 0.0}, {0.0}, {q_oneway}, g_slot, slot, occ, unready, cfg, m4_cfg);
  check(!res_unready.valid_input && res_unready.error_reason == "HT_MAP_STALE");

  M4UnlockConfig bad_cfg = m4_cfg;
  bad_cfg.hypothetical_traversable_prob = 0.3f;  // < min_probability 0.5
  const auto res_bad = evaluateMissingRegionUnlockBenefits(
      {0.0, 0.0, 0.0}, {0.0}, {q_oneway}, g_slot, slot, occ, gate, cfg, bad_cfg);
  check(!res_bad.valid_input && res_bad.error_reason == "INVALID_M4_CONFIG");

  const std::vector<unsigned char> wrong_occ(10, 0);
  const auto res_mask = evaluateMissingRegionUnlockBenefits(
      {0.0, 0.0, 0.0}, {0.0}, {q_oneway}, g_slot, slot, wrong_occ, gate, cfg, m4_cfg);
  check(!res_mask.valid_input && res_mask.error_reason == "MASK_SIZE_MISMATCH");

  // 4. Negative or NaN scalar direct_gain_cells must never produce negative or NaN N:
  CandidateInput q_nan;
  q_nan.viewpoint_id = 501;
  q_nan.position = {2.0, 0.0, 0.0};
  q_nan.direct_gain_cells = std::numeric_limits<double>::quiet_NaN();
  XYThetaSparseGraph g_nan;
  g_nan.evaluateCandidatesFromAnchor({0.0, 0.0, 0.0}, {0.0}, {q_nan}, &slot, gate, 1, cfg);
  const auto res_nan = evaluateMissingRegionUnlockBenefits(
      {0.0, 0.0, 0.0}, {0.0}, {q_nan}, g_nan, slot, occ, gate, cfg, m4_cfg);
  check(res_nan.valid_input && res_nan.cluster_evaluations.size() == 1);
  check(res_nan.cluster_evaluations[0].unlocked_potential_gain_n == 0.0 &&
            res_nan.cluster_evaluations[0].suppressed,
        "NaN direct_gain_cells must safely clamp to N == 0 and suppress");

  // 5. Legacy point-score mode (configuration_scores=false): counterfactual copy preserves
  //    per-channel dilated low-score blocks normally, and takes max-over-8-channels under ablation.
  Map pm = makeUniformMap(80, 80, 0.1, 0.90f);
  markWorldBoxUnobserved(pm, 0.8, 1.1, -0.2, 0.2);
  setChannelScoreInBox(pm, 0, 0.15f, -0.2, 0.2, -0.2, 0.2);
  HtGateParams pgate;
  pgate.configuration_scores = false;
  pgate.footprint_radius = 0.4;
  pgate.min_probability = 0.5;
  prepareMapFootprints(pm, {}, pgate.footprint_radius, pgate.min_probability, false);
  MissingCluster pk;
  pk.cluster_id = 0;
  for (int r = 0; r < pm.rows; ++r) {
    for (int c = 0; c < pm.cols; ++c) {
      if (!pm.physical_valid[static_cast<size_t>(r) * pm.cols + c]) {
        double wx = 0.0, wy = 0.0;
        cellCenterWorld(pm, r, c, wx, wy);
        pk.cells.push_back({r, c, wx, wy});
      }
    }
  }
  M4UnlockConfig p_normal = m4_cfg;
  p_normal.max_direction_score_ablation = false;
  const Map pm_cf_normal = buildCounterfactualMapForCluster(pm, {}, pk, pgate, p_normal);
  check(evaluatePoseSupport(&pm_cf_normal, pgate, 0.0, 0.0, 0.0) == Support::BLOCKED,
        "point-score counterfactual preserves blocked channel 0 under normal mode");
  M4UnlockConfig p_ablation = m4_cfg;
  p_ablation.max_direction_score_ablation = true;
  HtGateParams pgate_ab = pgate;
  pgate_ab.max_direction_score_ablation = true;
  const Map pm_cf_ab = buildCounterfactualMapForCluster(pm, {}, pk, pgate, p_ablation);
  check(evaluatePoseSupport(&pm_cf_ab, pgate_ab, 0.0, 0.0, 0.0) == Support::KNOWN,
        "point-score counterfactual ablation uses max over 8 channels");
}

}  // namespace

int main() {
  testGullyBendUnlockDeduplicationAndNoLeakage();
  testSingleHeadingBlockZeroingAblationAndAlternateRoutes();
  testMultiClusterIsolationSerialKAndTopMCap();
  testNeural51x51ContextRecoveryAndUncertainVeto();
  testReturnOnlyRejectionAndEdgeCases();
  std::cout << "PASS: " << g_checks << " M4a counterfactual unlock checks\n";
  return 0;
}
