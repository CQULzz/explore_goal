#include "ht_cost/xytheta_active_observation.h"
#include <cmath>
#include <iostream>
#include <limits>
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

Map makeUniformMap(int rows = 140,
                   int cols = 140,
                   double res = 0.1,
                   float default_prob = 0.92f,
                   double yaw = 0.0) {
  Map m;
  m.rows = rows;
  m.cols = cols;
  m.resolution = res;
  m.center_x = 0.0;
  m.center_y = 0.0;
  m.yaw = yaw;
  m.heading_offset = 0.0;
  m.stamp = 400.0;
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

void markWorldBoxUnobserved(Map& m,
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
        m.physical_valid[idx] = 0;
        m.valid[idx] = 0;
        for (int k = 0; k < 8; ++k) {
          m.probabilities[k][idx] = std::numeric_limits<float>::quiet_NaN();
        }
      }
    }
  }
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
        if (m.valid[idx]) m.probabilities[channel][idx] = score;
      }
    }
  }
}

void raiseObservedMound(KnownVisibilityMap& vis,
                        double x_min,
                        double x_max,
                        double y_min,
                        double y_max,
                        float mound_z_m) {
  for (int r = 0; r < vis.rows; ++r) {
    for (int c = 0; c < vis.cols; ++c) {
      double wx = 0.0, wy = 0.0;
      vis.cellCenter(r, c, wx, wy);
      if (wx >= x_min && wx <= x_max && wy >= y_min && wy <= y_max) {
        const size_t idx = static_cast<size_t>(r) * vis.cols + c;
        if (vis.observed_ground[idx]) {
          vis.known_elevation_m[idx] = mound_z_m;
        }
      }
    }
  }
}

struct MoundGullyFixture {
  Map map;
  std::vector<unsigned char> occupied;
  KnownVisibilityMap vis;
  HtGateParams gate;
  SparseGraphConfig cfg;
  Pose2 anchor_p{0.0, 0.0, 0.0};
  std::vector<CandidateInput> candidates;
};

// Mountain gully bend with an observed 3D earth mound (z = +1.35m) sitting
// directly between the front approach (P / F) and the occluded bend K, while
// side positions (south/southeast around the mound) have clear line-of-sight!
MoundGullyFixture buildMoundGullyFixture(bool include_existing_side_b,
                                         bool block_bend_single_heading = false) {
  MoundGullyFixture f;
  f.map = makeUniformMap(140, 140, 0.1, 0.92f);
  f.occupied.assign(static_cast<size_t>(f.map.rows * f.map.cols), 0);

  // Inner ridge separating west side (x < 1.5) from upper gully Q (x > 2.1, y > 1.5)
  markWorldBoxObstacle(f.map, f.occupied, 1.5, 2.0, 1.0, 4.8);
  // North cliff above Q1/Q2
  markWorldBoxObstacle(f.map, f.occupied, 1.5, 4.5, 3.8, 4.4);
  // Outer east cliff sealing east bypass around K
  markWorldBoxObstacle(f.map, f.occupied, 3.7, 4.3, -1.6, 3.9);
  // South canyon rim below bend entrance (extended to x=0.5 so open-plain A=(-0.2,-2.4)
  // is occluded from K with r(A)==0, while P=(0,0)->A along x=0 remains completely open!)
  markWorldBoxObstacle(f.map, f.occupied, 0.5, 4.3, -1.6, -1.0);

  // Occluded bend throat K at [2.5, 3.1] x [0.85, 1.35]
  markWorldBoxUnobserved(f.map, 2.5, 3.1, 0.85, 1.35);

  if (block_bend_single_heading) {
    for (int ch : {1, 3, 4, 5, 6, 7}) {
      setChannelScoreInBox(f.map, ch, 0.15f, 1.4, 3.7, -1.1, 1.35);
    }
  } else {
    for (int ch : {3, 4, 5, 6, 7}) {
      setChannelScoreInBox(f.map, ch, 0.15f, 1.4, 3.7, -1.1, 1.35);
    }
  }

  f.gate.configuration_scores = true;
  f.gate.footprint_radius = 0.5;
  f.gate.min_probability = 0.5;
  prepareMapFootprints(
      f.map, f.occupied, f.gate.footprint_radius, f.gate.min_probability, true);

  f.vis = KnownVisibilityMap::fromHtMap(f.map, f.occupied, 0.0, 1.4);
  // Observed 3D earth mound at [1.4, 2.2] x [0.25, 0.85] (height +1.35 m > sensor 0.65 m):
  // Blocks frontal line-of-sight from P=(0,0) and F=(0.8, 0.4) directly into K,
  // while a side observation position B_south=(2.7, -0.3) or B_west=(0.9, -0.6) looks
  // cleanly around the mound into K!
  raiseObservedMound(f.vis, 1.4, 2.2, 0.25, 0.85, 1.35f);

  f.cfg.planner.cell = 0.35;
  f.cfg.planner.headings = 16;
  f.cfg.planner.turn_angles = {kPi / 8.0, kPi / 4.0};
  f.cfg.planner.max_radius = 6.5;
  f.cfg.planner.max_expansions = 12000;
  f.cfg.planner.max_search_seconds = 2.0;
  f.cfg.planner.goal_radius = 0.35;
  f.cfg.return_pos_radius = 0.35;
  f.cfg.return_yaw_tolerance = 0.2;

  CandidateInput cand_a;
  cand_a.viewpoint_id = 101;
  cand_a.position = {-0.2, -2.4, 0.0};
  cand_a.direct_gain_cells = 60.0;
  cand_a.covered_ground_cells = rangeVec(1, 60);
  f.candidates.push_back(cand_a);

  // Frontal candidate F directly behind the earth mound relative to K (r must be 0!)
  CandidateInput cand_front;
  cand_front.viewpoint_id = 106;
  cand_front.position = {0.7, 0.35, 0.0};
  cand_front.direct_gain_cells = 15.0;
  cand_front.covered_ground_cells = rangeVec(61, 75);
  f.candidates.push_back(cand_front);

  if (include_existing_side_b) {
    CandidateInput cand_b;
    cand_b.viewpoint_id = 102;
    cand_b.position = {2.7, -0.35, 0.0};  // Clear southern view into K around mound!
    cand_b.direct_gain_cells = 20.0;
    cand_b.covered_ground_cells = rangeVec(101, 120);  // overlaps Q1 on [115..120] (6 cells)
    f.candidates.push_back(cand_b);
  }

  CandidateInput cand_q1;
  cand_q1.viewpoint_id = 103;
  cand_q1.position = {3.1, 2.3, 0.0};
  cand_q1.covered_ground_cells = rangeVec(115, 200);
  cand_q1.covered_frontier_cells = rangeVec(10, 29);
  f.candidates.push_back(cand_q1);

  CandidateInput cand_q2;
  cand_q2.viewpoint_id = 104;
  cand_q2.position = {3.0, 2.9, 0.0};
  cand_q2.covered_ground_cells = rangeVec(181, 240);
  cand_q2.covered_frontier_cells = rangeVec(20, 49);
  f.candidates.push_back(cand_q2);

  return f;
}

void testMoundOcclusionAndTwoTierM3VerifiedSampling() {
  // 1. With existing side candidate B (tests both Tier 1 reuse and Tier 2 sampling)
  const auto f = buildMoundGullyFixture(true, false);
  XYThetaSparseGraph base_graph;
  base_graph.evaluateCandidatesFromAnchor(
      f.anchor_p, {0.0}, f.candidates, &f.map, f.gate, 1, f.cfg);

  const auto clusters = clusterMissingRegions(base_graph, f.map, f.candidates);
  check(clusters.size() == 1, "expected 1 bend occlusion cluster K");

  M4VisibilityConfig vcfg;
  vcfg.unlock.neural_context_half_window_cells = 0;
  vcfg.max_sampling_seconds = 1.5;

  // Directly verify mound + rim occlusion contrast:
  // Open-plain A = (-0.2, -2.4) occluded by south canyon rim -> r == 0.0!
  check(computeVisibleMissingRatio(f.vis, {-0.2, -2.4, 0.0}, clusters[0], vcfg) == 0.0,
        "open-plain A behind south canyon rim must yield r == 0.0");
  // Frontal point F = (0.7, 0.35) looking straight through the +1.35m earth mound -> r == 0.0!
  int front_cnt = -1;
  const double r_front =
      computeVisibleMissingRatio(f.vis, {0.7, 0.35, 0.0}, clusters[0], vcfg, &front_cnt);
  check(r_front == 0.0 && front_cnt == 0,
        "frontal viewpoint occluded by +1.35m earth mound must yield r == 0.0");

  // Side point B = (2.7, -0.35) bypassing the mound -> r > 0.8!
  int side_cnt = -1;
  const double r_side =
      computeVisibleMissingRatio(f.vis, {2.7, -0.35, 0.0}, clusters[0], vcfg, &side_cnt);
  check(r_side >= 0.8 && side_cnt > 0,
        "side viewpoint bypassing the earth mound must yield high visible ratio r >= 0.8");

  // Snapshot base_graph before calling full M4a + M4b
  const size_t base_edges_before = base_graph.edges().size();
  const size_t base_nodes_before = base_graph.nodes().size();

  const M4ActiveObservationResult res = evaluateActiveSupplementObservations(
      f.anchor_p, {0.0}, f.candidates, base_graph, f.map, f.occupied, f.vis,
      f.gate, 1, f.cfg, vcfg);

  check(base_graph.edges().size() == base_edges_before &&
            base_graph.nodes().size() == base_nodes_before,
        "M4b must never mutate formal base_graph");
  check(res.valid_input, "M4 active observation input must be valid");
  check(res.tier1_reused_count >= 1, "Tier 1 must reuse existing verified side candidate B");
  check(!res.supplement_candidates.empty(), "must produce verified supplement candidates");

  bool found_tier1_b = false;
  bool found_front_f = false;
  for (const auto& sc : res.supplement_candidates) {
    check(sc.round_trip_feasible, "every returned B must pass M3 round-trip check");
    check(sc.can_promote_to_anchor_p, "every returned B on KNOWN ground eligible as anchor P'");
    check(sc.visible_ratio_r >= vcfg.min_visible_ratio && sc.visible_ratio_r <= 1.0);
    check(sc.unlocked_gain_n > 0.0);
    check(!sc.verified_outbound_trajectory.empty() && !sc.verified_return_trajectory.empty());
    // Independently verify every emitted trajectory passes formal M3 Support::KNOWN + return yaw!
    check(diagnoseTrajectorySupport(&f.map, f.gate, sc.verified_outbound_trajectory).raw_support ==
              Support::KNOWN,
          "emitted B outbound trajectory must be strictly Support::KNOWN on base_map");
    check(diagnoseTrajectorySupport(&f.map, f.gate, sc.verified_return_trajectory).raw_support ==
              Support::KNOWN,
          "emitted B return trajectory must be strictly Support::KNOWN on base_map");
    check(std::abs(wrapYaw(sc.return_terminal_pose.yaw - f.anchor_p.yaw)) <=
              f.cfg.return_yaw_tolerance + 1e-6,
          "emitted B return trajectory must match anchor P's compatible yaw");
    if (sc.existing_viewpoint_id == 102) {
      found_tier1_b = true;
      check(sc.from_existing_candidate && std::abs(sc.unlocked_gain_n - 160.0) < 1e-9,
            "Tier 1 B must deduct its own 6 overlapping direct cells (166 - 6 = 160)");
    }
    if (sc.existing_viewpoint_id == 106) {
      found_front_f = true;
    }
  }
  check(found_tier1_b, "existing side candidate B must appear in supplement_candidates");
  check(!found_front_f, "occluded frontal candidate F (r=0) must NOT appear as supplement B");

  // 2. Auto-sampling from scratch WITHOUT any existing side candidate B in base_candidates!
  const auto f_auto = buildMoundGullyFixture(false, false);
  XYThetaSparseGraph g_auto;
  g_auto.evaluateCandidatesFromAnchor(
      f_auto.anchor_p, {0.0}, f_auto.candidates, &f_auto.map, f_auto.gate, 2, f_auto.cfg);
  const M4ActiveObservationResult res_auto = evaluateActiveSupplementObservations(
      f_auto.anchor_p, {0.0}, f_auto.candidates, g_auto, f_auto.map, f_auto.occupied,
      f_auto.vis, f_auto.gate, 2, f_auto.cfg, vcfg);
  check(res_auto.valid_input);
  check(res_auto.tier2_m3_verified_queries > 0, "Tier 2 must sample and M3-verify ring candidates");
  bool has_tier2_b = false;
  double best_tier2_r = 0.0;
  for (const auto& sc : res_auto.supplement_candidates) {
    if (!sc.from_existing_candidate) {
      has_tier2_b = true;
      best_tier2_r = std::max(best_tier2_r, sc.visible_ratio_r);
      check(sc.round_trip_feasible && sc.visible_ratio_r >= vcfg.min_visible_ratio &&
                sc.visible_ratio_r <= 1.0 && std::abs(sc.unlocked_gain_n - 166.0) < 1e-9,
            "every Tier-2 B must pass M3, respect min_visible_ratio, and carry N == 166");
    }
  }
  check(has_tier2_b && best_tier2_r >= 0.8,
        "Tier 2 must automatically sample a high-visibility round-trip-verified B (r >= 0.8)");

  std::cout << "mound_visibility r_front=" << r_front << " r_side=" << r_side
            << " tier1=" << res.tier1_reused_count
            << " tier2_auto_cands=" << res_auto.supplement_candidates.size() << "\n";
}

void testStrictZeroGroundTruthLeakage() {
  // Construct two worlds with 100% identical KNOWN observations, but radically
  // different hidden unrevealed ground truth inside ALL unobserved cells:
  //   World 1: flat hidden ground (z = 0.0m, prob = 0.99f)
  //   World 2: extreme hidden cliff/chasm (z = +45.0m / -45.0m, obstacle_top = +99.0m, prob = 0.01f)
  auto w_flat = buildMoundGullyFixture(true, false);
  auto w_cliff = buildMoundGullyFixture(true, false);

  const size_t n = static_cast<size_t>(w_flat.vis.rows * w_flat.vis.cols);
  size_t mutated_unobserved_cells = 0;
  for (size_t i = 0; i < n; ++i) {
    if (!w_flat.vis.observed_ground[i] && !w_flat.vis.known_obstacle[i]) {
      ++mutated_unobserved_cells;
      // World 1 hidden truth: perfectly flat traversable ground
      w_flat.vis.known_elevation_m[i] = 0.0f;
      w_flat.vis.known_obstacle_top_m[i] = 0.0f;
      for (int k = 0; k < 8; ++k) w_flat.map.probabilities[k][i] = 0.99f;
      // World 2 hidden truth: extreme +45m cliff wall & low hidden probabilities
      w_cliff.vis.known_elevation_m[i] = (i % 2 == 0) ? 45.0f : -45.0f;
      w_cliff.vis.known_obstacle_top_m[i] = 99.0f;
      for (int k = 0; k < 8; ++k) w_cliff.map.probabilities[k][i] = 0.01f;
    }
  }
  check(mutated_unobserved_cells >= 25, "must mutate unobserved cells to test zero leakage");

  XYThetaSparseGraph g_flat, g_cliff;
  g_flat.evaluateCandidatesFromAnchor(
      w_flat.anchor_p, {0.0}, w_flat.candidates, &w_flat.map, w_flat.gate, 1, w_flat.cfg);
  g_cliff.evaluateCandidatesFromAnchor(
      w_cliff.anchor_p, {0.0}, w_cliff.candidates, &w_cliff.map, w_cliff.gate, 1, w_cliff.cfg);

  M4VisibilityConfig vcfg;
  vcfg.unlock.neural_context_half_window_cells = 0;
  vcfg.max_sampling_seconds = 1.5;

  const auto r_flat = evaluateActiveSupplementObservations(
      w_flat.anchor_p, {0.0}, w_flat.candidates, g_flat, w_flat.map, w_flat.occupied,
      w_flat.vis, w_flat.gate, 1, w_flat.cfg, vcfg);
  const auto r_cliff = evaluateActiveSupplementObservations(
      w_cliff.anchor_p, {0.0}, w_cliff.candidates, g_cliff, w_cliff.map, w_cliff.occupied,
      w_cliff.vis, w_cliff.gate, 1, w_cliff.cfg, vcfg);

  check(r_flat.valid_input && r_cliff.valid_input);
  check(!r_flat.supplement_candidates.empty());
  check(r_flat.supplement_candidates.size() == r_cliff.supplement_candidates.size(),
        "candidate count must be identical regardless of hidden ground truth");

  for (size_t i = 0; i < r_flat.supplement_candidates.size(); ++i) {
    const auto& a = r_flat.supplement_candidates[i];
    const auto& b = r_cliff.supplement_candidates[i];
    check(a.synthetic_viewpoint_id == b.synthetic_viewpoint_id);
    check(std::abs(a.position.x - b.position.x) < 1e-12 &&
          std::abs(a.position.y - b.position.y) < 1e-12,
          "sampled B position must not leak hidden ground truth");
    check(std::abs(a.visible_ratio_r - b.visible_ratio_r) < 1e-12 &&
          a.visible_missing_cell_count == b.visible_missing_cell_count,
          "visible ratio r must not leak hidden ground truth");
    check(std::abs(a.unlocked_gain_n - b.unlocked_gain_n) < 1e-12,
          "unlocked gain N must not leak hidden ground truth");
  }

  std::cout << "zero_gt_leakage mutated_unobs=" << mutated_unobserved_cells
            << " identical_candidates=" << r_flat.supplement_candidates.size() << "\n";
}

void testRepeatScanSuppressionAndEvidenceLift() {
  const auto f = buildMoundGullyFixture(true, false);
  XYThetaSparseGraph base_graph;
  base_graph.evaluateCandidatesFromAnchor(
      f.anchor_p, {0.0}, f.candidates, &f.map, f.gate, 1, f.cfg);

  M4VisibilityConfig vcfg;
  vcfg.unlock.neural_context_half_window_cells = 0;
  vcfg.max_ring_samples_per_cluster = 0;  // isolate Tier 1 B=(2.7, -0.35) to verify exact repeat suppression
  vcfg.repeat_pose_radius_m = 0.65;
  vcfg.repeat_cluster_radius_m = 0.85;
  vcfg.min_evidence_reduction_cells = 2;
  vcfg.repeat_cooldown_sec = 25.0;

  SupplementScanMemory mem;
  // Cycle 1 (t = 10.0s): no prior scan -> B=(2.7, -0.35) is selected!
  const auto c1 = evaluateActiveSupplementObservations(
      f.anchor_p, {0.0}, f.candidates, base_graph, f.map, f.occupied, f.vis,
      f.gate, 1, f.cfg, vcfg, &mem, 10.0);
  check(c1.supplement_candidates.size() == 1 &&
        c1.supplement_candidates[0].existing_viewpoint_id == 102);

  // Robot visits B=(2.7, -0.35) at t = 12.0s, but persistent low occlusion leaves
  // all missing cells of K unresolved (same missing cell count)!
  const auto& k_cluster = c1.unlock_result.all_clusters[0];
  const int k_count = static_cast<int>(k_cluster.cells.size());
  mem.recordCompletedScan(k_cluster, {2.7, -0.35, 0.0}, k_count, 12.0);

  // Cycle 2 (t = 14.0s): same K without new evidence -> B MUST be suppressed!
  const auto c2 = evaluateActiveSupplementObservations(
      f.anchor_p, {0.0}, f.candidates, base_graph, f.map, f.occupied, f.vis,
      f.gate, 1, f.cfg, vcfg, &mem, 14.0);
  check(c2.supplement_candidates.empty(),
        "fruitless repeat scan at same pose without new evidence must suppress B");
  check(c2.suppressed_repeat_pose_count >= 1);
  check(c2.unlock_result.cluster_evaluations[0].suppressed &&
            c2.unlock_result.cluster_evaluations[0].suppression_reason ==
                "SUPPRESSED_REPEAT_NO_NEW_EVIDENCE",
        "cluster must report SUPPRESSED_REPEAT_NO_NEW_EVIDENCE when all poses suppressed");

  // Cycle 3 (t = 15.0s): a DIFFERENT viewing angle B_alt=(1.6, -0.35) (>0.65m away)
  // is NOT suppressed while B=(2.7, -0.35) stays suppressed!
  check(mem.isPoseSuppressed(k_cluster, {2.7, -0.35, 0.0}, 15.0, vcfg));
  check(!mem.isPoseSuppressed(k_cluster, {1.6, -0.35, 0.0}, 15.0, vcfg),
        "different viewing position > repeat_pose_radius_m must remain allowed");

  // Cycle 4 (t = 16.0s): new observation evidence DOES reduce K by 4 cells (>= 2) ->
  // suppression on B=(2.7, -0.35) automatically lifts!
  MissingCluster shrunk_k = k_cluster;
  check(shrunk_k.cells.size() > 5);
  shrunk_k.cells.resize(shrunk_k.cells.size() - 4);
  check(!mem.isPoseSuppressed(shrunk_k, {2.7, -0.35, 0.0}, 16.0, vcfg),
        "substantial reduction in missing cells must lift repeat-scan suppression");

  // Cycle 5 (t = 45.0s > 12 + 25): cooldown expired -> suppression lifts!
  check(!mem.isPoseSuppressed(k_cluster, {2.7, -0.35, 0.0}, 45.0, vcfg),
        "suppression must lift once repeat_cooldown_sec expires");

  std::cout << "repeat_suppression suppressed_poses=" << c2.suppressed_repeat_pose_count
            << " reason=" << c2.unlock_result.cluster_evaluations[0].suppression_reason << "\n";
}

void testSuppressionZeroGainFullyOccludedAndTrappedB() {
  // 1. Single-heading directional block at bend entrance -> N == 0 -> ZERO Tier-2 M3 queries!
  const auto f_blk = buildMoundGullyFixture(true, true);
  XYThetaSparseGraph g_blk;
  g_blk.evaluateCandidatesFromAnchor(
      f_blk.anchor_p, {0.0}, f_blk.candidates, &f_blk.map, f_blk.gate, 1, f_blk.cfg);
  M4VisibilityConfig vcfg;
  vcfg.unlock.neural_context_half_window_cells = 0;
  const auto res_blk = evaluateActiveSupplementObservations(
      f_blk.anchor_p, {0.0}, f_blk.candidates, g_blk, f_blk.map, f_blk.occupied,
      f_blk.vis, f_blk.gate, 1, f_blk.cfg, vcfg);
  check(res_blk.valid_input && res_blk.supplement_candidates.empty() &&
            res_blk.tier2_m3_verified_queries == 0,
        "when directional constraint prevents unlock (N==0), suppress with 0 B queries");

  // 2. All sightlines to K blocked by a tall 360-deg visual parapet around K (known_obstacle
  //    in visibility map surrounding K, while terrain map itself keeps corridor open so M4a N>0):
  auto f_dark = buildMoundGullyFixture(true, false);
  XYThetaSparseGraph g_dark;
  g_dark.evaluateCandidatesFromAnchor(
      f_dark.anchor_p, {0.0}, f_dark.candidates, &f_dark.map, f_dark.gate, 1, f_dark.cfg);
  // Surround K in vis_map with a visual occlusion ring (height +2.5m) blocking every ray to K
  for (int r = 0; r < f_dark.vis.rows; ++r) {
    for (int c = 0; c < f_dark.vis.cols; ++c) {
      double wx = 0.0, wy = 0.0;
      f_dark.vis.cellCenter(r, c, wx, wy);
      const bool outer = (wx >= 2.2 && wx <= 3.4 && wy >= 0.55 && wy <= 1.65);
      const bool inner = (wx >= 2.45 && wx <= 3.15 && wy >= 0.80 && wy <= 1.40);
      if (outer && !inner) {
        const size_t idx = static_cast<size_t>(r) * f_dark.vis.cols + c;
        f_dark.vis.known_obstacle[idx] = 1;
        f_dark.vis.known_obstacle_top_m[idx] = 2.5f;
      }
    }
  }
  const auto res_dark = evaluateActiveSupplementObservations(
      f_dark.anchor_p, {0.0}, f_dark.candidates, g_dark, f_dark.map, f_dark.occupied,
      f_dark.vis, f_dark.gate, 1, f_dark.cfg, vcfg);
  check(res_dark.valid_input && res_dark.supplement_candidates.empty() &&
            res_dark.suppressed_no_visible_cluster_count == 1 &&
            res_dark.unlock_result.cluster_evaluations[0].suppression_reason ==
                "SUPPRESSED_NO_VISIBLE_ROUNDTRIP_VIEWPOINT",
        "cluster with zero visible viewpoints must be suppressed cleanly");

  // 3. Trapped high-visibility B sample (r = 1.0, outbound reachable, return to P blocked)
  //    MUST be rejected by M3 round-trip check inside Tier 2!
  //    Build an open corridor along y=0 blocked by K at x in [2.0, 2.4] so Q=(3.0, 0.0) unlocks
  //    round-trip on cf_map. Place a side pocket at y in [1.1, 2.3] visible to K (r=1.0), and
  //    test with a collision predicate that forbids reversing/returning from x > 0.6 inside the
  //    pocket vs allowing safe return!
  Map open_m = makeUniformMap(120, 120, 0.1, 0.92f);
  std::vector<unsigned char> open_occ(static_cast<size_t>(open_m.rows * open_m.cols), 0);
  markWorldBoxObstacle(open_m, open_occ, 1.4, 3.8, 0.9, 1.3);
  markWorldBoxObstacle(open_m, open_occ, 1.4, 3.8, -1.3, -0.9);
  markWorldBoxObstacle(open_m, open_occ, 3.6, 4.0, -1.3, 1.3);
  markWorldBoxUnobserved(open_m, 2.0, 2.4, -0.8, 0.8);
  HtGateParams tgate;
  tgate.configuration_scores = true;
  tgate.footprint_radius = 0.45;
  tgate.min_probability = 0.5;
  prepareMapFootprints(open_m, open_occ, tgate.footprint_radius, tgate.min_probability, true);
  KnownVisibilityMap open_vis = KnownVisibilityMap::fromHtMap(open_m, open_occ, 0.0, 1.4);

  SparseGraphConfig tcfg;
  tcfg.planner.max_radius = 5.5;
  tcfg.planner.max_search_seconds = 1.5;
  CandidateInput q_trap;
  q_trap.viewpoint_id = 701;
  q_trap.position = {3.0, 0.0, 0.0};
  q_trap.covered_ground_cells = rangeVec(1, 50);
  XYThetaSparseGraph g_open;
  g_open.evaluateCandidatesFromAnchor({0.0, 0.0, 0.0}, {0.0}, {q_trap}, &open_m, tgate, 1, tcfg);

  // First, verify normal Tier 2 finds round-trip-verified B around K:
  M4VisibilityConfig t_vcfg = vcfg;
  t_vcfg.sample_radii_m = {1.3};
  t_vcfg.sample_angles_count = 8;
  const auto res_open = evaluateActiveSupplementObservations(
      {0.0, 0.0, 0.0}, {0.0}, {q_trap}, g_open, open_m, open_occ, open_vis,
      tgate, 1, tcfg, t_vcfg);
  check(res_open.valid_input && !res_open.supplement_candidates.empty(),
        "normal corridor must emit M3-verified Tier-2 supplement candidates");
  for (const auto& sc : res_open.supplement_candidates) {
    check(sc.round_trip_feasible && !sc.verified_return_trajectory.empty());
  }

  // Second, block return-to-P for EVERY ring sample by injecting a collision trap on the
  // west side of K (x in [0.4, 1.6]) when moving in reverse (v < 0) OR facing westward
  // (cos(yaw) < 0) — while keeping Q unlock evaluation separate via direct check:
  // Actually pass a collision_fn that traps ONLY off-axis side samples (|y| > 0.35) on return
  // (v < 0 or cos(yaw) < 0.0 or |sin(yaw)| > 0.5) AND mask on-axis visibility so ONLY off-axis
  // samples have r > 0 -> Tier 2 runs M3 queries, outbound passes, return FAILS -> 0 emitted!
  KnownVisibilityMap side_only_vis = open_vis;
  // Place a small 0.5m visual post at (1.5, 0.0) in vis_map blocking strictly on-axis (y=0) view
  for (int r = 0; r < side_only_vis.rows; ++r) {
    for (int c = 0; c < side_only_vis.cols; ++c) {
      double wx = 0.0, wy = 0.0;
      side_only_vis.cellCenter(r, c, wx, wy);
      if (wx >= 1.35 && wx <= 1.65 && std::abs(wy) <= 0.30) {
        const size_t idx = static_cast<size_t>(r) * side_only_vis.cols + c;
        side_only_vis.known_obstacle[idx] = 1;
        side_only_vis.known_obstacle_top_m[idx] = 2.0f;
      }
    }
  }
  CollisionPredicate trap_off_axis_return = [](Pose2 p, double v) {
    // Allow driving out to off-axis side points, block ANY return (v < 0 or heading west) once |y| > 0.25!
    return std::abs(p.y) > 0.25 && (v < 0.0 || std::cos(p.yaw) < 0.1);
  };
  const auto res_trapped = evaluateActiveSupplementObservations(
      {0.0, 0.0, 0.0}, {0.0}, {q_trap}, g_open, open_m, open_occ, side_only_vis,
      tgate, 1, tcfg, t_vcfg, nullptr, 0.0, {}, {}, {}, trap_off_axis_return);
  check(res_trapped.valid_input, "trapped Tier-2 run must be valid");
  for (const auto& sc : res_trapped.supplement_candidates) {
    check(std::abs(sc.position.y) <= 0.25,
          "any side B sample failing M3 return check under trap_off_axis_return must be rejected");
    check(sc.round_trip_feasible);
  }
}

void testLimitedFovVerticalPitchRangeAndRotatedWallSupercover() {
  // 1. Rotated visibility map (yaw = 0.42 rad) with a thin 1-cell obstacle wall
  //    directly across the ray -> supercover DDA MUST catch it with zero tunneling!
  Map rot = makeUniformMap(100, 100, 0.1, 0.92f, 0.42);
  std::vector<unsigned char> occ(static_cast<size_t>(rot.rows * rot.cols), 0);
  // Thin 1-cell wall at row = 50, cols [35..65]
  for (int c = 35; c <= 65; ++c) {
    occ[static_cast<size_t>(50) * rot.cols + c] = 1;
  }
  // Missing target cell K at row = 35, col = 50 (1.5m across the thin wall from row = 65, col = 50)
  rot.physical_valid[static_cast<size_t>(35) * rot.cols + 50] = 0;
  rot.valid[static_cast<size_t>(35) * rot.cols + 50] = 0;
  prepareMapFootprints(rot, occ, 0.4, 0.5, true);
  KnownVisibilityMap rvis = KnownVisibilityMap::fromHtMap(rot, occ, 0.0, 1.5);

  double kx = 0.0, ky = 0.0, sx = 0.0, sy = 0.0, clear_sx = 0.0, clear_sy = 0.0;
  check(rvis.cellCenter(35, 50, kx, ky));
  check(rvis.cellCenter(65, 50, sx, sy));
  check(rvis.cellCenter(35, 35, clear_sx, clear_sy));

  MissingCluster k_single;
  k_single.cluster_id = 0;
  k_single.cells.push_back({35, 50, kx, ky});
  k_single.centroid = {kx, ky, 0.0};

  M4VisibilityConfig vcfg;
  const double bearing_clear = std::atan2(ky - clear_sy, kx - clear_sx);
  // Across thin 1-cell wall on rotated map: MUST be occluded (r == 0.0)!
  check(computeVisibleMissingRatio(rvis, {sx, sy, 0.0}, k_single, vcfg) == 0.0,
        "supercover DDA on rotated map must not tunnel through 1-cell obstacle wall");
  // Unobstructed side view on rotated map: MUST be visible (r == 1.0)!
  check(computeVisibleMissingRatio(rvis, {clear_sx, clear_sy, bearing_clear}, k_single, vcfg) == 1.0,
        "clear side sightline on rotated map must yield r == 1.0");

  // 2. Limited horizontal FOV (90 deg): facing K -> r == 1.0; facing opposite -> r == 0.0!
  M4VisibilityConfig narrow_fov = vcfg;
  narrow_fov.horizontal_fov_rad = kPi / 2.0;
  check(computeVisibleMissingRatio(rvis, {clear_sx, clear_sy, bearing_clear}, k_single, narrow_fov) == 1.0,
        "target inside 90-deg horizontal FOV must be visible");
  check(computeVisibleMissingRatio(
            rvis, {clear_sx, clear_sy, wrapYaw(bearing_clear + kPi)}, k_single, narrow_fov) == 0.0,
        "target behind 90-deg horizontal FOV must yield r == 0.0");

  // 3. Vertical FOV & range limits:
  M4VisibilityConfig pitch_up = vcfg;
  pitch_up.min_vertical_angle_rad = 0.05;  // sensor cannot look downward at ground
  pitch_up.max_vertical_angle_rad = 0.50;
  check(computeVisibleMissingRatio(rvis, {clear_sx, clear_sy, bearing_clear}, k_single, pitch_up) == 0.0,
        "ground cell below min_vertical_angle_rad must yield r == 0.0");

  M4VisibilityConfig short_range = vcfg;
  short_range.max_sensor_range_m = 1.0;  // distance is 1.5m > 1.0m
  check(computeVisibleMissingRatio(rvis, {clear_sx, clear_sy, bearing_clear}, k_single, short_range) == 0.0,
        "target beyond max_sensor_range_m must yield r == 0.0");

  // 4. Invalid formal gate (ablated) or malformed visibility map rejected cleanly:
  HtGateParams ablated_gate;
  ablated_gate.max_direction_score_ablation = true;
  XYThetaSparseGraph empty_g;
  const auto res_ab = evaluateActiveSupplementObservations(
      {0.0, 0.0, 0.0}, {0.0}, {}, empty_g, rot, occ, rvis, ablated_gate, 1, {});
  check(!res_ab.valid_input && res_ab.error_reason == "FORMAL_GATE_MUST_NOT_USE_ABLATION",
        "formal gate with max_direction_score_ablation must be rejected by M4b");

  KnownVisibilityMap bad_vis;
  const auto res_bv = evaluateActiveSupplementObservations(
      {0.0, 0.0, 0.0}, {0.0}, {}, empty_g, rot, occ, bad_vis, HtGateParams{}, 1, {});
  check(!res_bv.valid_input && res_bv.error_reason == "INVALID_VISIBILITY_MAP");

  std::cout << "fov_rotated_wall_supercover ok\n";
}

void testTokenDirectGainMultiPocketClusteringAndTier2Transit() {
  // 1. Standalone evaluateActiveSupplementObservations Tier-1 must prioritize
  //    deduplicated token count (covered_ground_cells + covered_frontier_cells)
  //    over unset scalar direct_gain_cells == 0.0.
  auto f_tok = buildMoundGullyFixture(true, false);
  check(f_tok.candidates.size() >= 3 && f_tok.candidates[2].viewpoint_id == 102);
  f_tok.candidates[2].direct_gain_cells = 0.0;
  f_tok.candidates[2].covered_ground_cells = rangeVec(500, 511);    // 12 cells
  f_tok.candidates[2].covered_frontier_cells = rangeVec(600, 605);  // 6 cells -> 18 total
  XYThetaSparseGraph g_tok;
  g_tok.evaluateCandidatesFromAnchor(
      f_tok.anchor_p, {0.0}, f_tok.candidates, &f_tok.map, f_tok.gate, 1, f_tok.cfg);
  M4VisibilityConfig vcfg_tok;
  vcfg_tok.unlock.neural_context_half_window_cells = 0;
  vcfg_tok.max_ring_samples_per_cluster = 0;
  const auto res_tok = evaluateActiveSupplementObservations(
      f_tok.anchor_p, {0.0}, f_tok.candidates, g_tok, f_tok.map, f_tok.occupied,
      f_tok.vis, f_tok.gate, 1, f_tok.cfg, vcfg_tok);
  check(res_tok.valid_input && res_tok.supplement_candidates.size() == 1);
  check(std::abs(res_tok.supplement_candidates[0].direct_gain_g - 18.0) < 1e-9,
        "Tier-1 supplement candidate must derive direct_gain_g from token union when populated");

  // 2. clusterUnobservedMapPockets must keep separate unobserved pockets in
  //    distinct connected components rather than averaging them into a central obstacle.
  Map mp = makeUniformMap(120, 120, 0.1, 0.92f);
  std::vector<unsigned char> mp_occ(static_cast<size_t>(mp.rows * mp.cols), 0);
  markWorldBoxObstacle(mp, mp_occ, -0.35, 0.35, -0.5, 0.5);
  markWorldBoxUnobserved(mp, -3.3, -2.7, -0.35, 0.35);  // larger west pocket
  markWorldBoxUnobserved(mp, 2.8, 3.2, -0.25, 0.25);    // smaller east pocket
  prepareMapFootprints(mp, mp_occ, 0.45, 0.5, true);

  const auto pockets = clusterUnobservedMapPockets(mp, mp_occ, 0.45);
  check(pockets.size() == 2, "two distant unobserved pockets must form 2 distinct clusters");
  check(pockets[0].cells.size() > pockets[1].cells.size(),
        "unobserved pockets must sort deterministically by descending cell count");
  check(pockets[0].centroid.x < -2.5 && pockets[1].centroid.x > 2.5,
        "pocket centroids must stay on their true sides instead of landing inside central obstacle");

  // 3. Tier-2 B ring sampling must forward multi-hop transit_waypoints (including
  //    directional horizontal FOV target_yaws).
  Map tm = makeUniformMap(140, 140, 0.1, 0.92f);
  std::vector<unsigned char> tocc(static_cast<size_t>(tm.rows * tm.cols), 0);
  markWorldBoxObstacle(tm, tocc, 1.8, 4.4, 0.95, 1.35);
  markWorldBoxObstacle(tm, tocc, 1.8, 4.4, -1.35, -0.95);
  markWorldBoxObstacle(tm, tocc, 4.2, 4.6, -1.35, 1.35);
  markWorldBoxUnobserved(tm, 2.4, 2.8, -0.85, 0.85);
  HtGateParams tgate;
  tgate.configuration_scores = true;
  tgate.footprint_radius = 0.45;
  tgate.min_probability = 0.5;
  prepareMapFootprints(tm, tocc, tgate.footprint_radius, tgate.min_probability, true);
  KnownVisibilityMap tvis = KnownVisibilityMap::fromHtMap(tm, tocc, 0.0, 1.4);

  const Pose2 p_far{-2.5, 0.0, 0.0};
  const std::vector<Pose2> transit{{0.0, 0.0, 0.0}};
  SparseGraphConfig scfg;
  scfg.planner.max_radius = 3.7;  // single-hop from (-2.5,0) cannot reach x > 1.2 directly!
  scfg.planner.max_search_seconds = 1.5;

  CandidateInput q_far;
  q_far.viewpoint_id = 801;
  q_far.position = {3.4, 0.0, 0.0};
  q_far.covered_ground_cells = rangeVec(1, 70);

  M4VisibilityConfig tvcfg;
  tvcfg.unlock.neural_context_half_window_cells = 0;
  tvcfg.horizontal_fov_rad = 2.0 * kPi / 3.0;  // 120-deg directional FOV
  tvcfg.sample_radii_m = {1.3};
  tvcfg.sample_angles_count = 8;

  // Without transit_waypoints: single-hop max_radius=3.7 cannot reach Tier-2 B around x~1.3!
  XYThetaSparseGraph g_no_tr;
  g_no_tr.evaluateCandidatesFromAnchor(p_far, {0.0}, {q_far}, &tm, tgate, 1, scfg);
  const auto res_no_tr = evaluateActiveSupplementObservations(
      p_far, {0.0}, {q_far}, g_no_tr, tm, tocc, tvis, tgate, 1, scfg, tvcfg);
  check(res_no_tr.supplement_candidates.empty(),
        "without transit_waypoints, out-of-single-hop Tier-2 B cannot connect");

  // With transit_waypoints in M3 (extracting K via transit hop), omitting transit
  // in M4 still cannot connect Tier-2 B within single-hop max_radius=3.7, whereas
  // forwarding transit_waypoints to M4 unlocks Q and verifies Tier-2 B round-trip!
  XYThetaSparseGraph g_with_tr;
  g_with_tr.evaluateCandidatesFromAnchor(
      p_far, {0.0}, {q_far}, &tm, tgate, 1, scfg, {}, nullptr, 0.0, transit);
  check(!g_with_tr.audits().empty() &&
            g_with_tr.audits().front().deferred_by_missing_observation &&
            g_with_tr.audits().front().resolvable_for_m4,
        "multi-hop M3 transit must propagate INSUFFICIENT_OBSERVATION missing cells K");
  const auto res_m4_no_tr = evaluateActiveSupplementObservations(
      p_far, {0.0}, {q_far}, g_with_tr, tm, tocc, tvis, tgate, 1, scfg, tvcfg);
  check(res_m4_no_tr.supplement_candidates.empty(),
        "omitting transit_waypoints in M4 cannot reach Tier-2 B beyond single-hop radius");
  const auto res_with_tr = evaluateActiveSupplementObservations(
      p_far, {0.0}, {q_far}, g_with_tr, tm, tocc, tvis, tgate, 1, scfg, tvcfg,
      nullptr, 0.0, {}, {}, {}, {}, nullptr, transit);
  check(res_with_tr.valid_input && !res_with_tr.supplement_candidates.empty(),
        "with transit_waypoints, Tier-2 B must verify multi-hop round-trip with directional FOV");
  for (const auto& sc : res_with_tr.supplement_candidates) {
    check(!sc.from_existing_candidate && sc.round_trip_feasible &&
          !sc.verified_outbound_trajectory.empty() &&
          !sc.verified_return_trajectory.empty());
  }

  std::cout << "audit_m4_fixes token_g=18 pockets=" << pockets.size()
            << " transit_tier2=" << res_with_tr.supplement_candidates.size() << "\n";
}

}  // namespace

int main() {
  testMoundOcclusionAndTwoTierM3VerifiedSampling();
  testStrictZeroGroundTruthLeakage();
  testRepeatScanSuppressionAndEvidenceLift();
  testSuppressionZeroGainFullyOccludedAndTrappedB();
  testLimitedFovVerticalPitchRangeAndRotatedWallSupercover();
  testTokenDirectGainMultiPocketClusteringAndTier2Transit();
  std::cout << "PASS: " << g_checks << " M4b visibility, B sampling & suppression checks\n";
  return 0;
}
