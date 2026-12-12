#include "ht_cost/xytheta_next_station.h"
#include <cmath>
#include <iostream>
#include <limits>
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

void near(double a, double b, double tol = 1e-6, const std::string& msg = "") {
  check(std::isfinite(a) && std::isfinite(b) && std::abs(a - b) <= tol, msg);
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
  m.stamp = 500.0;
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
        if (vis.observed_ground[idx]) vis.known_elevation_m[idx] = mound_z_m;
      }
    }
  }
}

// Mandatory Test 1:
// Both A and B have total time = 10 s, lambda = 0.5.
// - A: G = 60, r = 0 -> score = 6.0
// - B: G = 20, r = 0.8, N = 140 -> score = 7.6 -> must select B!
// - Set N = 0 -> B scores 2.0 -> must switch to A!
void testMandatoryFormulaTenSecondCase() {
  M5DecisionConfig cfg;
  cfg.strategy = ExplorationStrategyMode::DIRECTIONAL_XYTHETA;
  cfg.lambda = 0.5;
  cfg.observation_seconds = 0.0;
  cfg.enable_hysteresis = false;

  M5CandidateInput a;
  a.candidate_id = 1;
  a.kind = DecisionCandidateKind::ORDINARY_VIEWPOINT;
  a.target_position = {0.0, -3.0, 0.0};
  a.outbound_feasible = true;
  a.round_trip_feasible = true;
  a.direct_gain_g = 60.0;
  a.visible_ratio_r = 0.0;
  a.unlocked_gain_n = 140.0;
  a.outbound_seconds = 4.0;
  a.return_seconds = 6.0;

  M5CandidateInput b;
  b.candidate_id = 2;
  b.kind = DecisionCandidateKind::SUPPLEMENT_VIEWPOINT;
  b.target_cluster_id = 0;
  b.target_position = {2.5, 0.0, 0.0};
  b.outbound_feasible = true;
  b.round_trip_feasible = true;
  b.direct_gain_g = 20.0;
  b.visible_ratio_r = 0.8;
  b.unlocked_gain_n = 140.0;
  b.outbound_seconds = 4.0;
  b.return_seconds = 6.0;

  const NextStationDecision d1 = selectNextStation({a, b}, cfg);
  check(d1.valid_config && d1.has_target, "must select a valid target");
  check(d1.selected_candidate_id == 2 &&
            d1.selected_kind == DecisionCandidateKind::SUPPLEMENT_VIEWPOINT,
        "B (7.6) must beat A (6.0) when N = 140");
  near(d1.candidate_records[0].score, 6.0, 1e-9, "A score must be exactly 6.0");
  near(d1.candidate_records[1].supplement_gain_term, 56.0, 1e-9, "B supplement term 0.5*0.8*140=56");
  near(d1.candidate_records[1].score, 7.6, 1e-9, "B score must be exactly 7.6");

  // Now set N = 0 -> B drops to (20 + 0) / 10 = 2.0 < 6.0 -> must switch to A!
  b.unlocked_gain_n = 0.0;
  const NextStationDecision d2 = selectNextStation({a, b}, cfg);
  check(d2.valid_config && d2.has_target);
  check(d2.selected_candidate_id == 1 &&
            d2.selected_kind == DecisionCandidateKind::ORDINARY_VIEWPOINT,
        "when N = 0, A (6.0) must beat B (2.0)");
  near(d2.candidate_records[0].score, 6.0, 1e-9);
  near(d2.candidate_records[1].score, 2.0, 1e-9, "B score must drop to exactly 2.0");

  // Also verify configurable t_obs = 1.5s when t_go + t_return = 8.5s (total still 10.0s):
  cfg.observation_seconds = 1.5;
  a.outbound_seconds = 3.5;
  a.return_seconds = 5.0;
  b.outbound_seconds = 3.5;
  b.return_seconds = 5.0;
  b.unlocked_gain_n = 140.0;
  const NextStationDecision d3 = selectNextStation({a, b}, cfg);
  check(d3.selected_candidate_id == 2);
  near(d3.candidate_records[0].total_seconds_denominator, 10.0, 1e-9);
  near(d3.candidate_records[1].total_seconds_denominator, 10.0, 1e-9);
  near(d3.candidate_records[0].score, 6.0, 1e-9);
  near(d3.candidate_records[1].score, 7.6, 1e-9);

  std::cout << "mandatory_test1 A=" << d1.candidate_records[0].score
            << " B_N140=" << d1.candidate_records[1].score
            << " B_N0=" << d2.candidate_records[1].score << "\n";
}

struct GullyEndToEndFixture {
  Map map;
  std::vector<unsigned char> occupied;
  KnownVisibilityMap vis;
  HtGateParams gate;
  SparseGraphConfig graph_cfg;
  M4VisibilityConfig m4_cfg;
  M5DecisionConfig m5_cfg;
  Pose2 anchor_p{0.0, 0.0, 0.0};
  std::vector<CandidateInput> candidates;
};

GullyEndToEndFixture buildGullyEndToEndFixture(bool block_single_turn_heading,
                                               bool open_alt_turning_apron,
                                               bool open_known_bypass,
                                               bool confirm_k_observed = false) {
  GullyEndToEndFixture f;
  f.map = makeUniformMap(140, 140, 0.1, 0.92f);
  f.occupied.assign(static_cast<size_t>(f.map.rows * f.map.cols), 0);

  // Inner ridge & north cliff
  markWorldBoxObstacle(f.map, f.occupied, 1.5, 2.0, 1.0, 4.8);
  markWorldBoxObstacle(f.map, f.occupied, 1.5, 5.5, 3.8, 4.4);
  if (!open_alt_turning_apron && !open_known_bypass) {
    // Tight outer east cliff + south rim sealing L-bend entrance
    markWorldBoxObstacle(f.map, f.occupied, 3.7, 4.3, -1.6, 3.9);
    markWorldBoxObstacle(f.map, f.occupied, 0.5, 4.3, -1.6, -1.0);
  } else {
    // Open outer east apron/bypass at x in [3.7, 5.3]
    markWorldBoxObstacle(f.map, f.occupied, 5.4, 5.9, -1.6, 4.4);
    markWorldBoxObstacle(f.map, f.occupied, 0.5, 3.5, -1.6, -1.0);
  }

  if (!confirm_k_observed) {
    if (open_alt_turning_apron && !open_known_bypass) {
      markWorldBoxUnobserved(f.map, 2.4, 5.3, 0.85, 1.35);
    } else {
      markWorldBoxUnobserved(f.map, 2.5, 3.1, 0.85, 1.35);
    }
  }

  // Hillside cross-slope at the observed inner bend entrance:
  // Channels 3..7 already unsafe (0.15); ONLY channel 1 (NE, +45 deg) flips from
  // 0.92 -> 0.15 when block_single_turn_heading == true!
  for (int ch : {3, 4, 5, 6, 7}) {
    setChannelScoreInBox(f.map, ch, 0.15f, 1.4, 3.7, -1.1, 1.35);
  }
  if (block_single_turn_heading) {
    setChannelScoreInBox(f.map, 1, 0.15f, 1.4, 3.7, -1.1, 1.35);
  }

  f.gate.configuration_scores = true;
  f.gate.footprint_radius = 0.5;
  f.gate.min_probability = 0.5;
  prepareMapFootprints(
      f.map, f.occupied, f.gate.footprint_radius, f.gate.min_probability, true);

  f.vis = KnownVisibilityMap::fromHtMap(f.map, f.occupied, 0.0, 1.4);
  // Observed 3D earth mound blocking frontal view from P / F into K
  raiseObservedMound(f.vis, 1.4, 2.2, 0.25, 0.85, 1.35f);

  f.graph_cfg.planner.cell = 0.35;
  f.graph_cfg.planner.headings = 16;
  f.graph_cfg.planner.turn_angles = {kPi / 8.0, kPi / 4.0};
  f.graph_cfg.planner.max_radius = 6.5;
  f.graph_cfg.planner.max_expansions = 12000;
  f.graph_cfg.planner.max_search_seconds = 2.0;
  f.graph_cfg.planner.goal_radius = 0.35;
  f.graph_cfg.return_pos_radius = 0.35;
  f.graph_cfg.return_yaw_tolerance = 0.2;

  f.m4_cfg.unlock.neural_context_half_window_cells = 0;
  f.m4_cfg.max_sampling_seconds = 1.5;

  f.m5_cfg.strategy = ExplorationStrategyMode::DIRECTIONAL_XYTHETA;
  f.m5_cfg.lambda = 0.5;
  f.m5_cfg.observation_seconds = 1.5;
  f.m5_cfg.enable_hysteresis = false;

  // Open plain A: good direct gain G = 60, cannot see K (r = 0)
  CandidateInput cand_a;
  cand_a.viewpoint_id = 101;
  cand_a.position = {-0.2, -2.4, 0.0};
  cand_a.direct_gain_cells = 60.0;
  cand_a.covered_ground_cells = rangeVec(1, 60);

  // Side observation point B: modest direct gain G = 20, clear view of K (r = 1.0)
  CandidateInput cand_b;
  cand_b.viewpoint_id = 102;
  cand_b.position = {2.7, -0.35, 0.0};
  cand_b.direct_gain_cells = 20.0;
  cand_b.covered_ground_cells = rangeVec(101, 120);

  // High-value targets Q1, Q2 behind the occluded bend K (union = 220 unknown cells!)
  CandidateInput cand_q1;
  cand_q1.viewpoint_id = 103;
  cand_q1.position = {3.1, 2.3, 0.0};
  cand_q1.covered_ground_cells = rangeVec(115, 254);   // 140 ground (6 overlap with B)
  cand_q1.covered_frontier_cells = rangeVec(10, 39);   // 30 frontier

  CandidateInput cand_q2;
  cand_q2.viewpoint_id = 104;
  cand_q2.position = {3.0, 2.9, 0.0};
  cand_q2.covered_ground_cells = rangeVec(220, 304);   // 85 ground (35 overlap with Q1)
  cand_q2.covered_frontier_cells = rangeVec(25, 54);   // 30 frontier (15 overlap with Q1)

  f.candidates = {cand_a, cand_b, cand_q1, cand_q2};
  return f;
}

// Mandatory Test 2:
// Fixed map, start P, and occlusion K. Flip ONLY ONE required intermediate
// heading (NE, channel 1) at the observed bend entrance to < 0.5 with no
// alternate path. M3 + M4 compute connectivity change themselves (NO hardcoded
// N or IDs!) and drive M5 from selecting B to selecting A. Also verify ablation,
// 4-strategy comparison, and alternate route retention!
void testMandatoryEndToEndSingleHeadingFlipAndStrategies() {
  // Case 2A: Nominal bend (NE ch 1 = 0.92) -> M3->M4->M5 selects supplement B!
  const auto f_nom = buildGullyEndToEndFixture(false, false, false);
  const auto step_nom = decideNextStationEndToEnd(
      f_nom.anchor_p, {0.0}, f_nom.candidates, f_nom.map, f_nom.occupied, f_nom.vis,
      f_nom.gate, 1, f_nom.graph_cfg, f_nom.m4_cfg, f_nom.m5_cfg);
  check(step_nom.m5_decision.valid_config && step_nom.m5_decision.has_target);
  check(step_nom.m5_decision.selected_kind == DecisionCandidateKind::SUPPLEMENT_VIEWPOINT,
        "nominal bend: M3->M4->M5 must autonomously prefer supplement observation B");
  check(!step_nom.m5_decision.selected_outbound_trajectory.empty() &&
            !step_nom.m5_decision.selected_return_trajectory.empty());
  check(diagnoseTrajectorySupport(&f_nom.map, f_nom.gate,
                                  step_nom.m5_decision.selected_outbound_trajectory)
                .raw_support == Support::KNOWN,
        "selected B outbound trajectory must be strictly verified Support::KNOWN");
  check(diagnoseTrajectorySupport(&f_nom.map, f_nom.gate,
                                  step_nom.m5_decision.selected_return_trajectory)
                .raw_support == Support::KNOWN,
        "selected B return trajectory must be strictly verified Support::KNOWN");
  const Point nom_b_pos = step_nom.m5_decision.selected_target_position;

  // Case 2B: Flip ONLY ONE observed heading channel (NE ch 1 -> 0.15 < 0.5), no alternate route!
  // M3->M4 automatically compute N = 0 -> M5 switches from supplement B to ordinary open plain A!
  const auto f_blk = buildGullyEndToEndFixture(true, false, false);
  const auto step_blk = decideNextStationEndToEnd(
      f_blk.anchor_p, {0.0}, f_blk.candidates, f_blk.map, f_blk.occupied, f_blk.vis,
      f_blk.gate, 2, f_blk.graph_cfg, f_blk.m4_cfg, f_blk.m5_cfg);
  check(step_blk.m5_decision.valid_config && step_blk.m5_decision.has_target);
  check(step_blk.m5_decision.selected_kind == DecisionCandidateKind::ORDINARY_VIEWPOINT,
        "single-heading block at bend entrance must automatically switch M5 from B to A");
  check(step_blk.m5_decision.selected_target_position.y < -1.5,
        "selected ordinary target must be open-plain A (y < -1.5), not bend side B");
  check(std::hypot(step_blk.m5_decision.selected_target_position.x - nom_b_pos.x,
                   step_blk.m5_decision.selected_target_position.y - nom_b_pos.y) > 1.5,
        "selected target physically switched away from B to A");

  // Strategy & ablation contrasts on the EXACT SAME single-heading-blocked map:
  // 1) Max-direction benefit ablation (max_direction_score_ablation = true ONLY in M4 benefit):
  //    formal M3/M6 keeps real headings, yet ablated benefit estimator mis-computes N > 0 -> picks B!
  auto m4_ab = f_blk.m4_cfg;
  m4_ab.unlock.max_direction_score_ablation = true;
  const auto step_ab = decideNextStationEndToEnd(
      f_blk.anchor_p, {0.0}, f_blk.candidates, f_blk.map, f_blk.occupied, f_blk.vis,
      f_blk.gate, 2, f_blk.graph_cfg, m4_ab, f_blk.m5_cfg);
  check(step_ab.m5_decision.has_target &&
            step_ab.m5_decision.selected_kind == DecisionCandidateKind::SUPPLEMENT_VIEWPOINT,
        "max-direction ablation in M4 ignores blocked NE heading and mistakenly picks B");

  // 2) AREA_SUPPLEMENT strategy: ignores directional connectivity -> chases K area -> picks B!
  auto m5_area = f_blk.m5_cfg;
  m5_area.strategy = ExplorationStrategyMode::AREA_SUPPLEMENT;
  m5_area.area_proxy_gain_per_missing_cell = 8.0;
  const auto step_area = decideNextStationEndToEnd(
      f_blk.anchor_p, {0.0}, f_blk.candidates, f_blk.map, f_blk.occupied, f_blk.vis,
      f_blk.gate, 2, f_blk.graph_cfg, f_blk.m4_cfg, m5_area);
  check(step_area.m5_decision.has_target &&
            step_area.m5_decision.selected_kind == DecisionCandidateKind::SUPPLEMENT_VIEWPOINT,
        "AREA_SUPPLEMENT ignores blocked NE heading and mistakenly picks B");

  // 3) ROUND_TRIP_ONLY strategy on NOMINAL map: ignores active supplement -> picks A (misses B)!
  auto m5_rt = f_nom.m5_cfg;
  m5_rt.strategy = ExplorationStrategyMode::ROUND_TRIP_ONLY;
  const auto step_rt = decideNextStationEndToEnd(
      f_nom.anchor_p, {0.0}, f_nom.candidates, f_nom.map, f_nom.occupied, f_nom.vis,
      f_nom.gate, 1, f_nom.graph_cfg, f_nom.m4_cfg, m5_rt);
  check(step_rt.m5_decision.has_target &&
            step_rt.m5_decision.selected_kind == DecisionCandidateKind::ORDINARY_VIEWPOINT,
        "ROUND_TRIP_ONLY skips supplement observation even on nominal open bend");

  // 4) BASELINE_OUTBOUND_ONLY strategy on NOMINAL map: ignores return time & supplement -> picks A!
  auto m5_base = f_nom.m5_cfg;
  m5_base.strategy = ExplorationStrategyMode::BASELINE_OUTBOUND_ONLY;
  const auto step_base = decideNextStationEndToEnd(
      f_nom.anchor_p, {0.0}, f_nom.candidates, f_nom.map, f_nom.occupied, f_nom.vis,
      f_nom.gate, 1, f_nom.graph_cfg, f_nom.m4_cfg, m5_base);
  check(step_base.m5_decision.has_target &&
            step_base.m5_decision.selected_kind == DecisionCandidateKind::ORDINARY_VIEWPOINT);

  // Case 2C-1: Alternate outer turning apron into K (keeping NE ch 1 = 0.15 at inner entrance!)
  // -> M3->M4 retains connectivity via outer apron -> M5 STILL selects supplement B!
  const auto f_alt_k = buildGullyEndToEndFixture(true, true, false);
  const auto step_alt_k = decideNextStationEndToEnd(
      f_alt_k.anchor_p, {0.0}, f_alt_k.candidates, f_alt_k.map, f_alt_k.occupied, f_alt_k.vis,
      f_alt_k.gate, 3, f_alt_k.graph_cfg, f_alt_k.m4_cfg, f_alt_k.m5_cfg);
  check(step_alt_k.m5_decision.has_target &&
            step_alt_k.m5_decision.selected_kind == DecisionCandidateKind::SUPPLEMENT_VIEWPOINT,
        "with alternate turning apron around blocked NE entrance, M5 retains supplement B");

  // Case 2C-2: Verified KNOWN east bypass avoiding K entirely -> M3 unlocks Q1/Q2 directly ->
  // M5 directly selects behind-bend target Q (y > 1.5)!
  const auto f_bypass = buildGullyEndToEndFixture(true, false, true);
  const auto step_bypass = decideNextStationEndToEnd(
      f_bypass.anchor_p, {0.0}, f_bypass.candidates, f_bypass.map, f_bypass.occupied,
      f_bypass.vis, f_bypass.gate, 4, f_bypass.graph_cfg, f_bypass.m4_cfg, f_bypass.m5_cfg);
  check(step_bypass.m5_decision.has_target &&
            step_bypass.m5_decision.selected_target_position.y > 1.5,
        "when verified bypass exists around K, M5 directly selects high-gain Q");

  std::cout << "mandatory_test2 nom=" << decisionCandidateKindName(step_nom.m5_decision.selected_kind)
            << "(" << step_nom.m5_decision.selected_score << ")"
            << " blk=" << decisionCandidateKindName(step_blk.m5_decision.selected_kind)
            << "(" << step_blk.m5_decision.selected_score << ")"
            << " ab=" << decisionCandidateKindName(step_ab.m5_decision.selected_kind)
            << " area=" << decisionCandidateKindName(step_area.m5_decision.selected_kind)
            << " alt_apron=" << decisionCandidateKindName(step_alt_k.m5_decision.selected_kind)
            << " bypass_y=" << step_bypass.m5_decision.selected_target_position.y << "\n";
}

void testValidationNoCandidatesAndHysteresis() {
  // 1. Invalid M5 config rejected cleanly
  M5DecisionConfig bad_cfg;
  bad_cfg.lambda = -0.1;
  check(!selectNextStation({}, bad_cfg).valid_config);
  bad_cfg.lambda = 0.5;
  bad_cfg.gain_cell_resolution_m = 0.0;
  check(!selectNextStation({}, bad_cfg).valid_config);

  // 2. Reject invalid candidate numeric domains, non-positive denominator, resolution mismatch,
  //    and non-round-trip candidates; when none remain, output NO trajectory and clear reason!
  M5DecisionConfig cfg;
  cfg.observation_seconds = 0.0;
  cfg.gain_cell_resolution_m = 0.10;
  cfg.enable_hysteresis = false;

  auto baseCand = [](int id) {
    M5CandidateInput c;
    c.candidate_id = id;
    c.outbound_feasible = true;
    c.round_trip_feasible = true;
    c.direct_gain_g = 30.0;
    c.outbound_seconds = 3.0;
    c.return_seconds = 3.0;
    return c;
  };

  auto c_nan_g = baseCand(1);
  c_nan_g.direct_gain_g = std::numeric_limits<double>::quiet_NaN();
  auto c_bad_r = baseCand(2);
  c_bad_r.visible_ratio_r = 1.2;
  auto c_zero_den = baseCand(3);
  c_zero_den.outbound_seconds = 0.0;
  c_zero_den.return_seconds = 0.0;
  auto c_res_mis = baseCand(4);
  c_res_mis.gain_resolution_m = 0.25;
  auto c_no_rt = baseCand(5);
  c_no_rt.round_trip_feasible = false;
  c_no_rt.upstream_reason = "REJECTED_RETURN_HEADING_INCOMPATIBLE";
  auto c_missing_traj = baseCand(6);
  c_missing_traj.require_trajectories = true;

  const auto none_valid = selectNextStation(
      {c_nan_g, c_bad_r, c_zero_den, c_res_mis, c_no_rt, c_missing_traj}, cfg);
  check(none_valid.valid_config && !none_valid.has_target,
        "all-invalid candidate pool must emit has_target == false");
  check(none_valid.selected_outbound_trajectory.empty() &&
            none_valid.selected_return_trajectory.empty(),
        "no legal candidate must emit empty motion trajectories");
  check(none_valid.eligible_count == 0 && none_valid.rejected_count == 6);
  check(none_valid.candidate_records[0].rejection_reason == "REJECTED_INVALID_DIRECT_GAIN");
  check(none_valid.candidate_records[1].rejection_reason == "REJECTED_INVALID_VISIBLE_RATIO");
  check(none_valid.candidate_records[2].rejection_reason == "REJECTED_NON_POSITIVE_DENOMINATOR");
  check(none_valid.candidate_records[3].rejection_reason == "REJECTED_GAIN_RESOLUTION_MISMATCH");
  check(none_valid.candidate_records[4].rejection_reason == "REJECTED_RETURN_HEADING_INCOMPATIBLE");
  check(none_valid.candidate_records[5].rejection_reason == "REJECTED_MISSING_VERIFIED_TRAJECTORY");

  // 3. Anti-oscillation commitment hysteresis:
  M5DecisionConfig hcfg;
  hcfg.observation_seconds = 0.0;
  hcfg.enable_hysteresis = true;
  hcfg.switch_margin_ratio = 0.12;
  hcfg.switch_margin_abs = 0.05;
  hcfg.max_commitment_hold_sec = 20.0;

  NextStationCommitmentMemory mem;
  auto cand1 = baseCand(10);
  cand1.target_position = {1.0, 0.0, 0.0};
  cand1.direct_gain_g = 60.0;
  cand1.outbound_seconds = 5.0;
  cand1.return_seconds = 5.0;  // score = 6.0

  auto cand2 = baseCand(20);
  cand2.target_position = {-1.0, 0.0, 0.0};
  cand2.direct_gain_g = 55.0;
  cand2.outbound_seconds = 5.0;
  cand2.return_seconds = 5.0;  // score = 5.5

  const auto cyc1 = selectNextStation({cand1, cand2}, hcfg, &mem, 10.0);
  check(cyc1.selected_candidate_id == 10 && !cyc1.hysteresis_held_previous);

  // Cycle 2: cand2 edges slightly ahead (6.3 < 6.0*1.12 + 0.05 = 6.77) -> hold cand1!
  cand2.direct_gain_g = 63.0;
  const auto cyc2 = selectNextStation({cand1, cand2}, hcfg, &mem, 12.0);
  check(cyc2.selected_candidate_id == 10 && cyc2.hysteresis_held_previous &&
            cyc2.best_raw_candidate_id == 20,
        "hysteresis must hold previous target against marginal noise to avoid flip-flopping");

  // Cycle 3: cand2 improves decisively to 7.6 >= 6.77 -> switch cleanly to cand2!
  cand2.direct_gain_g = 76.0;
  const auto cyc3 = selectNextStation({cand1, cand2}, hcfg, &mem, 14.0);
  check(cyc3.selected_candidate_id == 20 && !cyc3.hysteresis_held_previous,
        "decisive gain improvement must overcome hysteresis margin");

  // Cycle 4: committed cand2 becomes blocked -> immediately release and pick cand1!
  cand2.round_trip_feasible = false;
  const auto cyc4 = selectNextStation({cand1, cand2}, hcfg, &mem, 16.0);
  check(cyc4.selected_candidate_id == 10 && !cyc4.hysteresis_held_previous,
        "infeasible committed target must immediately release hysteresis");

  std::cout << "validation_and_hysteresis rejected=6 hold_ok switch_ok\n";
}

void testPostSupplementAnchorPromotionD6D7() {
  // Decision D6: StartupPrior-only cell cannot be promoted to permanent retreat anchor P'.
  Map m_prior = makeUniformMap(100, 100, 0.1, 0.92f);
  std::vector<unsigned char> occ_p(static_cast<size_t>(m_prior.rows * m_prior.cols), 0);
  markWorldBoxUnobserved(m_prior, 0.8, 1.2, -0.3, 0.3);
  HtGateParams gate_prior;
  gate_prior.configuration_scores = true;
  gate_prior.footprint_radius = 0.45;
  gate_prior.min_probability = 0.5;
  gate_prior.startup_prior.radius = 1.5;
  gate_prior.startup_prior.lifetime = 60.0;
  gate_prior.startup_prior.assume_traversable = true;
  gate_prior.startup_prior.initialize({1.0, 0.0, 0.0}, 500.0);
  prepareMapFootprints(m_prior, occ_p, gate_prior.footprint_radius, gate_prior.min_probability, true);

  const auto promo_deny = evaluateAnchorPromotionAtPose(
      {1.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, &m_prior, gate_prior);
  check(!promo_deny.promoted && promo_deny.reason == "KEEP_OLD_ANCHOR_NOT_MEASURED_KNOWN",
        "Decision D6: StartupPrior cell must NOT promote to permanent anchor P'");

  // Decision D7: Robot arrives at verified KNOWN B = (2.7, -0.35, 0.0) and confirms K is
  // traversable on map v2 -> promote B to P' and proceed directly to Q without reversing to P!
  const auto f_v2 = buildGullyEndToEndFixture(false, false, false, true);
  const Pose2 b_pose{2.7, -0.35, 0.0};
  const auto promo_ok = evaluateAnchorPromotionAtPose(
      b_pose, f_v2.anchor_p, &f_v2.map, f_v2.gate);
  check(promo_ok.promoted && promo_ok.reason == "PROMOTED_VERIFIED_KNOWN_ANCHOR");
  near(promo_ok.active_anchor.x, b_pose.x, 1e-9);
  near(promo_ok.active_anchor.y, b_pose.y, 1e-9);

  // Plan directly from promoted anchor P' = B to Q1/Q2 (excluding already-visited B):
  const std::vector<CandidateInput> post_b_cands{f_v2.candidates[0], f_v2.candidates[2],
                                                 f_v2.candidates[3]};
  const auto next_step = decideNextStationEndToEnd(
      promo_ok.active_anchor, {promo_ok.active_anchor.yaw}, post_b_cands, f_v2.map,
      f_v2.occupied, f_v2.vis, f_v2.gate, 5, f_v2.graph_cfg, f_v2.m4_cfg, f_v2.m5_cfg);
  check(next_step.m5_decision.has_target &&
            next_step.m5_decision.selected_target_position.y > 1.5,
        "Decision D7: after confirming K at B, proceed directly from P'=B to Q without reversing to old P");
  check(!next_step.m5_decision.selected_outbound_trajectory.empty());
  near(next_step.m5_decision.selected_outbound_trajectory.front().x, b_pose.x, 1e-6);

  std::cout << "anchor_promotion_d6_d7 promoted_B_to_Q_ok\n";
}

void testTier2SymmetryMultiPocketAreaAndCustomCommitRadius() {
  // 1. Tier-2 ring-sampling symmetry across DIRECTIONAL_XYTHETA, max-direction
  //    ablation, and AREA_SUPPLEMENT when NO pre-existing Tier-1 B candidate sits near K:
  auto f_nom = buildGullyEndToEndFixture(false, false, false);
  auto f_blk = buildGullyEndToEndFixture(true, false, false);
  // Remove pre-existing Tier-1 side candidate B (candidates[1]), keeping only A and Q1/Q2!
  const std::vector<CandidateInput> no_tier1_b_nom{
      f_nom.candidates[0], f_nom.candidates[2], f_nom.candidates[3]};
  const std::vector<CandidateInput> no_tier1_b_blk{
      f_blk.candidates[0], f_blk.candidates[2], f_blk.candidates[3]};

  const auto nom_tier2 = decideNextStationEndToEnd(
      f_nom.anchor_p, {0.0}, no_tier1_b_nom, f_nom.map, f_nom.occupied, f_nom.vis,
      f_nom.gate, 10, f_nom.graph_cfg, f_nom.m4_cfg, f_nom.m5_cfg);
  check(nom_tier2.m5_decision.has_target &&
            nom_tier2.m5_decision.selected_kind == DecisionCandidateKind::SUPPLEMENT_VIEWPOINT &&
            nom_tier2.m5_decision.selected_candidate_id >= 900000,
        "DIRECTIONAL_XYTHETA must select auto-sampled Tier-2 B when no Tier-1 B exists");

  const auto blk_dir = decideNextStationEndToEnd(
      f_blk.anchor_p, {0.0}, no_tier1_b_blk, f_blk.map, f_blk.occupied, f_blk.vis,
      f_blk.gate, 11, f_blk.graph_cfg, f_blk.m4_cfg, f_blk.m5_cfg);
  check(blk_dir.m5_decision.has_target &&
            blk_dir.m5_decision.selected_kind == DecisionCandidateKind::ORDINARY_VIEWPOINT &&
            blk_dir.m5_decision.selected_candidate_id == f_blk.candidates[0].viewpoint_id,
        "with NE turn heading blocked and no Tier-1 B, DIRECTIONAL_XYTHETA must pick ordinary A");

  auto m4_ab = f_blk.m4_cfg;
  m4_ab.unlock.max_direction_score_ablation = true;
  const auto blk_ab_tier2 = decideNextStationEndToEnd(
      f_blk.anchor_p, {0.0}, no_tier1_b_blk, f_blk.map, f_blk.occupied, f_blk.vis,
      f_blk.gate, 12, f_blk.graph_cfg, m4_ab, f_blk.m5_cfg);
  check(blk_ab_tier2.m4_result.tier2_m3_verified_queries > 0 &&
            blk_ab_tier2.m5_decision.has_target &&
            blk_ab_tier2.m5_decision.selected_kind == DecisionCandidateKind::SUPPLEMENT_VIEWPOINT &&
            blk_ab_tier2.m5_decision.selected_candidate_id >= 900000,
        "max-direction ablation must run symmetric Tier-2 B ring sampling under formal M3 checks");

  auto m5_area = f_blk.m5_cfg;
  m5_area.strategy = ExplorationStrategyMode::AREA_SUPPLEMENT;
  m5_area.area_proxy_gain_per_missing_cell = 8.0;
  const auto blk_area_tier2 = decideNextStationEndToEnd(
      f_blk.anchor_p, {0.0}, no_tier1_b_blk, f_blk.map, f_blk.occupied, f_blk.vis,
      f_blk.gate, 13, f_blk.graph_cfg, f_blk.m4_cfg, m5_area);
  check(blk_area_tier2.m4_result.tier2_m3_verified_queries > 0 &&
            blk_area_tier2.m5_decision.has_target &&
            blk_area_tier2.m5_decision.selected_kind == DecisionCandidateKind::SUPPLEMENT_VIEWPOINT &&
            blk_area_tier2.m5_decision.selected_candidate_id >= 900000,
        "AREA_SUPPLEMENT must run symmetric Tier-2 B ring sampling under formal M3 checks");

  // 2. AREA_SUPPLEMENT fallback with two distant unobserved pockets & central obstacle:
  //    separate pockets must stay separate clusters (not merged onto central obstacle).
  Map dual_m = makeUniformMap(120, 120, 0.1, 0.92f);
  std::vector<unsigned char> dual_occ(static_cast<size_t>(dual_m.rows * dual_m.cols), 0);
  markWorldBoxObstacle(dual_m, dual_occ, -0.35, 0.35, -1.6, -0.8);
  markWorldBoxUnobserved(dual_m, -2.9, -2.3, -1.5, -0.9);  // larger west pocket
  markWorldBoxUnobserved(dual_m, 2.4, 2.8, -1.4, -1.0);    // smaller east pocket
  HtGateParams dgate;
  dgate.configuration_scores = true;
  dgate.footprint_radius = 0.45;
  dgate.min_probability = 0.5;
  prepareMapFootprints(dual_m, dual_occ, dgate.footprint_radius, dgate.min_probability, true);
  KnownVisibilityMap dvis = KnownVisibilityMap::fromHtMap(dual_m, dual_occ, 0.0, 1.4);

  CandidateInput small_a;
  small_a.viewpoint_id = 301;
  small_a.position = {0.0, 2.0, 0.0};
  small_a.direct_gain_cells = 4.0;

  SparseGraphConfig dg_cfg;
  dg_cfg.planner.max_radius = 5.5;
  M4VisibilityConfig dm4_cfg;
  dm4_cfg.unlock.neural_context_half_window_cells = 0;
  dm4_cfg.sample_radii_m = {1.3};
  dm4_cfg.sample_angles_count = 10;
  M5DecisionConfig dm5_cfg;
  dm5_cfg.strategy = ExplorationStrategyMode::AREA_SUPPLEMENT;
  dm5_cfg.area_proxy_gain_per_missing_cell = 6.0;

  const auto dual_step = decideNextStationEndToEnd(
      {0.0, 0.4, 0.0}, {0.0}, {small_a}, dual_m, dual_occ, dvis, dgate, 14,
      dg_cfg, dm4_cfg, dm5_cfg);
  check(dual_step.m4_result.unlock_result.all_clusters.size() == 2,
        "AREA_SUPPLEMENT fallback must split two distant unobserved pockets into 2 clusters");
  check(dual_step.m4_result.unlock_result.all_clusters[0].centroid.x < -2.0 &&
            dual_step.m4_result.unlock_result.all_clusters[1].centroid.x > 2.0,
        "AREA_SUPPLEMENT pocket centroids must not average into central obstacle");
  check(dual_step.m5_decision.has_target &&
            dual_step.m5_decision.selected_kind == DecisionCandidateKind::SUPPLEMENT_VIEWPOINT &&
            dual_step.m5_decision.selected_candidate_id >= 900000,
        "AREA_SUPPLEMENT must sample and select a valid Tier-2 B around the larger pocket");

  // 3. NextStationCommitmentMemory::commit must honor cfg.commitment_match_radius_m
  //    rather than a hardcoded 0.45m radius when preserving committed_at_sec hold timer.
  M5DecisionConfig rcfg;
  rcfg.observation_seconds = 0.0;
  rcfg.enable_hysteresis = true;
  rcfg.commitment_match_radius_m = 1.20;  // wider than default 0.45m
  rcfg.max_commitment_hold_sec = 5.0;
  rcfg.switch_margin_ratio = 0.25;
  rcfg.switch_margin_abs = 0.0;

  auto mkSynth = [](int id, double x, double g) {
    M5CandidateInput c;
    c.candidate_id = id;
    c.kind = DecisionCandidateKind::SUPPLEMENT_VIEWPOINT;
    c.target_position = {x, 0.0, 0.0};
    c.outbound_feasible = true;
    c.round_trip_feasible = true;
    c.direct_gain_g = g;
    c.outbound_seconds = 5.0;
    c.return_seconds = 5.0;
    return c;
  };

  NextStationCommitmentMemory rmem;
  // t = 0.0s: commit to synthetic id=900000 at x=2.0 (score 6.0)
  const auto r0 = selectNextStation({mkSynth(900000, 2.0, 60.0)}, rcfg, &rmem, 0.0);
  check(r0.selected_candidate_id == 900000);
  near(rmem.current().committed_at_sec, 0.0, 1e-9);

  // t = 3.0s: re-sampled Tier-2 id=900001 shifts by 0.80m (>0.45m, <=1.20m) to x=2.8
  // -> must match existing commitment and preserve committed_at_sec == 0.0!
  const auto r1 = selectNextStation({mkSynth(900001, 2.8, 60.0)}, rcfg, &rmem, 3.0);
  check(r1.selected_candidate_id == 900001);
  near(rmem.current().committed_at_sec, 0.0, 1e-9,
       "commit() must use cfg.commitment_match_radius_m so committed_at_sec does not reset");

  // t = 6.0s (> max_commitment_hold_sec = 5.0 from t=0.0): a slightly better rival
  // (score 6.3 < 6.0*1.25 = 7.5) must now switch cleanly because hold window expired!
  M5CandidateInput rival = mkSynth(10, -1.5, 63.0);
  rival.kind = DecisionCandidateKind::ORDINARY_VIEWPOINT;
  const auto r2 = selectNextStation({mkSynth(900001, 2.8, 60.0), rival}, rcfg, &rmem, 6.0);
  check(r2.selected_candidate_id == 10 && !r2.hysteresis_held_previous,
        "expired hold window must allow switch once committed_at_sec is preserved accurately");

  std::cout << "audit_m5_fixes tier2_symmetry_ok dual_pockets="
            << dual_step.m4_result.unlock_result.all_clusters.size()
            << " commit_radius_timer_ok\n";
}

}  // namespace

int main() {
  testMandatoryFormulaTenSecondCase();
  testMandatoryEndToEndSingleHeadingFlipAndStrategies();
  testValidationNoCandidatesAndHysteresis();
  testPostSupplementAnchorPromotionD6D7();
  testTier2SymmetryMultiPocketAreaAndCustomCommitRadius();
  std::cout << "PASS: " << g_checks << " M5 unified decision & strategy checks\n";
  return 0;
}
