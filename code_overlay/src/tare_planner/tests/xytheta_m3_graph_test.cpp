#include "ht_cost/xytheta_sparse_graph.h"
#include <cmath>
#include <fstream>
#include <iostream>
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

Map makeBaseMap(int rows = 140, int cols = 140, double res = 0.1, float default_prob = 0.92f) {
  Map m;
  m.rows = rows;
  m.cols = cols;
  m.resolution = res;
  m.center_x = 0.0;
  m.center_y = 0.0;
  m.yaw = 0.0;
  m.heading_offset = 0.0;
  m.stamp = 200.0;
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
        cells.insert({r, c});
      }
    }
  }
  return cells;
}

struct GullyFixture {
  Map map;
  std::vector<unsigned char> occupied;
  HtGateParams gate;
  SparseGraphConfig cfg;
  Pose2 anchor_p{0.0, 0.0, 0.0};
  CandidateInput cand_a{101, {0.4, -2.4, 0.0}, 60.0, {}, {}, false, -1, 0.0};
  CandidateInput cand_b{102, {0.9, 1.5, 0.0}, 20.0, {}, {}, true, 0, 0.8};
  CandidateInput cand_q{103, {3.4, 2.3, 0.0}, 140.0, {}, {}, false, -1, 0.0};
  CandidateInput cand_c{104, {-3.0, 0.0, 0.0}, 50.0, {}, {}, false, -1, 0.0};
  std::set<std::pair<int, int>> k_cells;
};

GullyFixture buildGullyBendFixture(bool open_southeast_detour) {
  GullyFixture f;
  f.map = makeBaseMap(140, 140, 0.1, 0.92f);  // [-7m, +7m] x [-7m, +7m]
  f.occupied.assign(static_cast<size_t>(f.map.rows * f.map.cols), 0);

  // Inner ridge separating P/B from Q so direct shortcut P -> Q is blocked;
  // vehicle must drive east to x ~ 2.8m and turn north through the bend K.
  markWorldBoxObstacle(f.map, f.occupied, 1.5, 2.1, 0.9, 4.8);
  // North/west boundary of upper gully around Q so Q is only reachable from south bend
  // (or from the optional southeast detour when open_southeast_detour == true).
  markWorldBoxObstacle(f.map, f.occupied, 1.5, 5.2, 3.7, 4.3);
  if (!open_southeast_detour) {
    // Outer east cliff of the gully bend sealing any wide east detour around K.
    markWorldBoxObstacle(f.map, f.occupied, 3.7, 4.3, -1.5, 3.8);
  } else {
    // Shift outer east cliff further out to x = 5.4..5.8 so x = 4.4 is an open
    // verified bypass lane around K!
    markWorldBoxObstacle(f.map, f.occupied, 5.4, 5.9, -1.5, 4.3);
    // Still block K's immediate east edge only up to 3.4? No, K itself is [2.4..3.2, 0.7..1.3],
    // so with outer cliff at x=5.4, a 0.6m-radius vehicle can drive east to x=4.4, north to y=2.3,
    // and reach Q=(3.4, 2.3) entirely on KNOWN ground without touching K!
  }

  // Known obstacle ring completely enclosing C = (-3.0, 0.0) so C is KNOWN_BLOCKED.
  markWorldBoxObstacle(f.map, f.occupied, -4.2, -1.8, -1.2, -0.9);
  markWorldBoxObstacle(f.map, f.occupied, -4.2, -1.8, 0.9, 1.2);
  markWorldBoxObstacle(f.map, f.occupied, -4.2, -3.9, -1.2, 1.2);
  markWorldBoxObstacle(f.map, f.occupied, -2.1, -1.8, -1.2, 1.2);

  // Occluded bend patch K across the gully bend throat [2.5, 3.1] x [0.8, 1.3].
  f.k_cells = markWorldBoxUnobserved(f.map, 2.5, 3.1, 0.8, 1.3);

  f.gate.configuration_scores = true;
  f.gate.footprint_radius = 0.5;
  f.gate.min_probability = 0.5;
  prepareMapFootprints(
      f.map, f.occupied, f.gate.footprint_radius, f.gate.min_probability, true);

  f.cfg.planner.max_radius = 6.5;
  f.cfg.planner.max_expansions = 10000;
  f.cfg.planner.max_search_seconds = 2.0;  // offline tests use a separate expansion-limit case
  f.cfg.planner.goal_radius = 0.35;
  f.cfg.return_pos_radius = 0.35;
  f.cfg.return_yaw_tolerance = 0.2;
  return f;
}

void dumpGraphJson(const std::string& path,
                   const GullyFixture& f,
                   const XYThetaSparseGraph& graph) {
  std::ofstream out(path);
  if (!out) throw std::runtime_error("Cannot open JSON output path: " + path);
  out << "{\n";
  out << "  \"map\": {\"rows\": " << f.map.rows << ", \"cols\": " << f.map.cols
      << ", \"resolution\": " << f.map.resolution
      << ", \"footprint_radius\": " << f.gate.footprint_radius << "},\n";

  out << "  \"obstacle_cells\": [";
  bool first = true;
  for (int r = 0; r < f.map.rows; ++r) {
    for (int c = 0; c < f.map.cols; ++c) {
      if (f.occupied[static_cast<size_t>(r) * f.map.cols + c]) {
        double wx = 0.0, wy = 0.0;
        cellCenterWorld(f.map, r, c, wx, wy);
        if (!first) out << ",";
        first = false;
        out << "[" << wx << "," << wy << "]";
      }
    }
  }
  out << "],\n";

  out << "  \"true_k_cells\": [";
  first = true;
  for (const auto& rc : f.k_cells) {
    double wx = 0.0, wy = 0.0;
    cellCenterWorld(f.map, rc.first, rc.second, wx, wy);
    if (!first) out << ",";
    first = false;
    out << "{\"row\":" << rc.first << ",\"col\":" << rc.second
        << ",\"x\":" << wx << ",\"y\":" << wy << "}";
  }
  out << "],\n";

  out << "  \"nodes\": [\n";
  for (size_t i = 0; i < graph.nodes().size(); ++i) {
    const auto& n = graph.nodes()[i];
    out << "    {\"id\":" << n.id << ",\"viewpoint_id\":" << n.viewpoint_id
        << ",\"role\":" << static_cast<int>(n.role)
        << ",\"x\":" << n.pose.x << ",\"y\":" << n.pose.y << ",\"yaw\":" << n.pose.yaw << "}"
        << (i + 1 < graph.nodes().size() ? "," : "") << "\n";
  }
  out << "  ],\n";

  out << "  \"edges\": [\n";
  for (size_t i = 0; i < graph.edges().size(); ++i) {
    const auto& e = graph.edges()[i];
    out << "    {\"id\":" << e.id << ",\"from\":" << e.from_node << ",\"to\":" << e.to_node
        << ",\"status\":\"" << edgeStatusName(e.status) << "\""
        << ",\"direction\":\"" << motionDirectionName(e.direction) << "\""
        << ",\"duration_sec\":" << (std::isfinite(e.duration_sec) ? e.duration_sec : -1.0)
        << ",\"path_length_m\":" << e.path_length_m
        << ",\"trajectory\":[";
    for (size_t j = 0; j < e.trajectory.size(); ++j) {
      const auto& p = e.trajectory[j];
      if (j) out << ",";
      out << "[" << p.x << "," << p.y << "," << p.yaw << "]";
    }
    out << "],\"missing_cells\":[";
    for (size_t j = 0; j < e.missing_cells.size(); ++j) {
      const auto& mc = e.missing_cells[j];
      if (j) out << ",";
      out << "[" << mc.x << "," << mc.y << "]";
    }
    out << "]}" << (i + 1 < graph.edges().size() ? "," : "") << "\n";
  }
  out << "  ],\n";

  out << "  \"audits\": [\n";
  for (size_t i = 0; i < graph.audits().size(); ++i) {
    const auto& a = graph.audits()[i];
    out << "    {\"viewpoint_id\":" << a.viewpoint_id
        << ",\"target\":[" << a.target_position.x << "," << a.target_position.y << "]"
        << ",\"outbound_edge_id\":" << a.outbound_edge_id
        << ",\"return_edge_id\":" << a.return_edge_id
        << ",\"outbound_status\":\"" << edgeStatusName(a.outbound_status) << "\""
        << ",\"return_status\":\"" << edgeStatusName(a.return_status) << "\""
        << ",\"return_mode\":\"" << returnModeName(a.return_mode) << "\""
        << ",\"round_trip_feasible\":" << (a.round_trip_feasible ? "true" : "false")
        << ",\"resolvable_for_m4\":" << (a.resolvable_for_m4 ? "true" : "false")
        << ",\"outbound_seconds\":" << (std::isfinite(a.outbound_seconds) ? a.outbound_seconds : -1.0)
        << ",\"return_seconds\":" << (std::isfinite(a.return_seconds) ? a.return_seconds : -1.0)
        << ",\"missing_cell_count\":" << a.blocking_missing_cells.size()
        << ",\"summary_reason\":\"" << a.summary_reason << "\"}"
        << (i + 1 < graph.audits().size() ? "," : "") << "\n";
  }
  out << "  ],\n";

  const auto& m = graph.metrics();
  out << "  \"metrics\": {"
      << "\"total_candidates\":" << m.total_candidates
      << ",\"outbound_feasible_count\":" << m.outbound_feasible_count
      << ",\"round_trip_feasible_count\":" << m.round_trip_feasible_count
      << ",\"filtered_by_return_check_count\":" << m.filtered_by_return_check_count
      << ",\"deferred_insufficient_obs_count\":" << m.deferred_insufficient_obs_count
      << ",\"resolvable_m4_target_count\":" << m.resolvable_m4_target_count
      << ",\"known_blocked_count\":" << m.known_blocked_count
      << ",\"search_timeout_count\":" << m.search_timeout_count << "}\n";
  out << "}\n";
}

void testGullyBendAndVerifiedDetour(const std::string& json_dump_path) {
  // 1. Occluded bend with NO alternative corridor:
  //    A & B -> ROUND_TRIP_VERIFIED
  //    Q     -> DEFERRED_OUTBOUND_TRUE_OCCLUSION (with missing cells inside K)
  //    C     -> REJECTED_OUTBOUND_KNOWN_OBSTACLE
  const GullyFixture f = buildGullyBendFixture(false);
  XYThetaSparseGraph graph;
  graph.evaluateCandidatesFromAnchor(
      f.anchor_p, {0.0}, {f.cand_a, f.cand_b, f.cand_q, f.cand_c},
      &f.map, f.gate, 1, f.cfg);

  check(graph.audits().size() == 4, "expected 4 candidate audits");
  const auto& aud_a = graph.audits()[0];
  const auto& aud_b = graph.audits()[1];
  const auto& aud_q = graph.audits()[2];
  const auto& aud_c = graph.audits()[3];
  for (const auto& audit : graph.audits()) {
    const auto* edge = graph.edgeById(audit.outbound_edge_id);
    std::cout << "view=" << audit.viewpoint_id << " " << audit.summary_reason
              << " missing=" << audit.blocking_missing_cells.size()
              << (edge->diagnosis.fault_reason.empty() ? "" : " " + edge->diagnosis.fault_reason)
              << std::endl;
    if (audit.round_trip_feasible) {
      const auto* ret = graph.edgeById(audit.return_edge_id);
      check(edge->trajectory.size() >= 2 && ret && ret->trajectory.size() >= 2);
      check(edge->end_pose.x == ret->start_pose.x && edge->end_pose.y == ret->start_pose.y &&
            edge->end_pose.yaw == ret->start_pose.yaw, "exact arrival is the return start");
      check(edge->segment_gears.size() + 1 == edge->trajectory.size() &&
            !edge->traversed_cells.empty() && edge->map_version == 1 && edge->map_stamp == f.map.stamp);
    }
  }

  check(aud_a.round_trip_feasible && aud_a.summary_reason == "ROUND_TRIP_VERIFIED",
        "A must pass round-trip verification");
  check(std::abs(wrapYaw(aud_a.return_terminal_pose.yaw - f.anchor_p.yaw)) <=
            f.cfg.return_yaw_tolerance + 1e-6,
        "A return terminal yaw must match P's compatible yaw");

  check(aud_b.round_trip_feasible && aud_b.summary_reason == "ROUND_TRIP_VERIFIED",
        "B must pass round-trip verification");
  check(std::abs(wrapYaw(aud_b.return_terminal_pose.yaw - f.anchor_p.yaw)) <=
            f.cfg.return_yaw_tolerance + 1e-6,
        "B return terminal yaw must match P's compatible yaw");

  check(!aud_q.round_trip_feasible &&
            aud_q.outbound_status == EdgeStatus::INSUFFICIENT_OBSERVATION,
        "Q must be deferred by INSUFFICIENT_OBSERVATION, not KNOWN_BLOCKED");
  check(aud_q.deferred_by_missing_observation && aud_q.resolvable_for_m4,
        "Q occlusion must be marked resolvable for M4");
  check(aud_q.summary_reason == "DEFERRED_OUTBOUND_TRUE_OCCLUSION",
        "Q summary reason must be DEFERRED_OUTBOUND_TRUE_OCCLUSION");
  check(!aud_q.blocking_missing_cells.empty(), "Q must report blocking missing cells");
  check(aud_q.blocking_missing_cells.size() == f.k_cells.size(), "recover all 30 K cells");
  const auto* q_edge = graph.edgeById(aud_q.outbound_edge_id);
  check(q_edge->trajectory.empty() && !std::isfinite(q_edge->duration_sec),
        "a diagnostic probe is not a verified edge");
  for (const auto& mc : aud_q.blocking_missing_cells) {
    check(f.k_cells.count({mc.row, mc.col}) == 1,
          "every reported missing cell for Q must belong to occluded patch K");
  }

  check(!aud_c.round_trip_feasible &&
            aud_c.outbound_status == EdgeStatus::KNOWN_BLOCKED &&
            !aud_c.resolvable_for_m4,
        "C must be KNOWN_BLOCKED and not sent to M4");
  check(aud_c.summary_reason == "REJECTED_OUTBOUND_KNOWN_OBSTACLE");

  // Honest measurement on static reversible terrain: both outbound-feasible
  // targets (A and B) also pass return check -> filtered_by_return_check_count == 0.
  check(graph.metrics().outbound_feasible_count == 2);
  check(graph.metrics().round_trip_feasible_count == 2);
  check(graph.metrics().filtered_by_return_check_count == 0);
  std::cout << "static_filtered_by_return_check_count="
            << graph.metrics().filtered_by_return_check_count << std::endl;

  if (!json_dump_path.empty()) {
    dumpGraphJson(json_dump_path, f, graph);
  }

  // 2. Search timeout has a distinct status/reason from KNOWN_BLOCKED and INSUFFICIENT_OBSERVATION.
  SparseGraphConfig tight_cfg = f.cfg;
  tight_cfg.planner.try_direct_connection = false;
  tight_cfg.planner.max_expansions = 2;
  XYThetaSparseGraph timeout_graph;
  timeout_graph.evaluateCandidatesFromAnchor(
      f.anchor_p, {0.0}, {f.cand_b}, &f.map, f.gate, 1, tight_cfg);
  check(timeout_graph.audits()[0].outbound_status == EdgeStatus::SEARCH_TIMEOUT,
        "tight expansion budget must yield SEARCH_TIMEOUT");
  check(timeout_graph.audits()[0].summary_reason == "DEFERRED_OUTBOUND_SEARCH_TIMEOUT");
  check(timeout_graph.metrics().search_timeout_count == 1);
  std::cout << "limited_search=" << timeout_graph.audits()[0].summary_reason << std::endl;

  // 3. Verified detour preference: when an alternate KNOWN corridor around K is open,
  //    Pass 1 must find the verified detour so Q succeeds immediately without triggering M4!
  const GullyFixture f_detour = buildGullyBendFixture(true);
  XYThetaSparseGraph detour_graph;
  detour_graph.evaluateCandidatesFromAnchor(
      f_detour.anchor_p, {0.0}, {f_detour.cand_q}, &f_detour.map, f_detour.gate, 2, f_detour.cfg);
  const auto& aud_q_detour = detour_graph.audits()[0];
  check(aud_q_detour.round_trip_feasible,
        "when verified detour exists around K, Q must be ROUND_TRIP_VERIFIED");
  check(!aud_q_detour.deferred_by_missing_observation &&
            aud_q_detour.blocking_missing_cells.empty(),
        "verified detour must not falsely trigger M4 missing-cell deferral");
  std::cout << "open_bypass=" << aud_q_detour.summary_reason << std::endl;

  // Only a real measurement in the new snapshot may clear the deferred K.
  Map measured = f.map;
  for (const auto& rc : f.k_cells) {
    const int i = rc.first * measured.cols + rc.second;
    measured.physical_valid[i] = measured.valid[i] = 1;
  }
  prepareMapFootprints(measured, f.occupied, f.gate.footprint_radius);
  graph.revalidateOnMapUpdate(&f.map, &measured, f.gate, 2, f.cfg);
  const auto& observed_q = graph.audits()[2];
  check(observed_q.round_trip_feasible && observed_q.blocking_missing_cells.empty() &&
        observed_q.return_edge_id >= 0, "newly observed Q needs a fresh verified return");
  check(graph.metrics().round_trip_feasible_count == 3 && graph.metrics().resolvable_m4_target_count == 0);
}

void testReturnHeadingContinuityAndReturnModes() {
  Map m = makeBaseMap(120, 120, 0.1, 0.92f);
  std::vector<unsigned char> occupied(static_cast<size_t>(m.rows * m.cols), 0);
  HtGateParams gate;
  gate.configuration_scores = true;
  gate.footprint_radius = 0.45;
  gate.min_probability = 0.5;

  // 1. Return position reachable ONLY with yaw = pi while P requires yaw = 0,
  //    and intermediate spin channels at P (and everywhere along the narrow slot)
  //    block turning!
  //    How can outbound reach V=(1.8, 0.0) if returning arrives at yaw = pi?
  //    Let's test BOTH:
  //    (a) Direct `planXYThetaToPose` / `buildAndVerifyEdge` from V_arr=(1.6, 0.0, pi)
  //        back to P=(0.0, 0.0) with compatible_yaws={0.0} inside a narrow slot where
  //        channels 0 and 4 (yaw=0 and yaw=pi) are traversable (0.9), while all
  //        turning channels {1,2,3,5,6,7} have score 0.1 (< 0.5)!
  //        Then driving forward from (1.6, 0.0, pi) to (0.0, 0.0, pi) reaches P's XY
  //        position easily, yet CANNOT align to P's required yaw=0!
  Map slot_map = makeBaseMap(120, 120, 0.1, 0.92f);
  for (int k : {1, 2, 3, 5, 6, 7}) {
    std::fill(slot_map.probabilities[k].begin(), slot_map.probabilities[k].end(), 0.12f);
  }
  prepareMapFootprints(slot_map, occupied, gate.footprint_radius, gate.min_probability, true);

  SparseGraphConfig cfg;
  // Keep the complete slot search inside the map, including the body disk.
  // Starting at x=1.6, a 5 m search could leave the x=6 boundary, turn
  // on unknown ground, and re-enter with a different heading.
  cfg.planner.max_radius = 3.5;
  cfg.planner.max_search_seconds = 2;
  cfg.return_pos_radius = 0.30;
  cfg.return_yaw_tolerance = 0.15;

  XYThetaSparseGraph g_heading;
  const int p_id = g_heading.addNode({0.0, 0.0, 0.0}, NodeRole::ANCHOR_P, -1, {0.0});
  const int v_id = g_heading.addNode({1.6, 0.0, kPi}, NodeRole::CANDIDATE_VIEWPOINT, 201, {});
  // Position-only return (empty compatible_yaws) succeeds at yaw = pi:
  const SparseEdge pos_only_edge = g_heading.buildAndVerifyEdge(
      v_id, p_id, {1.6, 0.0, kPi}, {0.0, 0.0, 0.0}, {},
      cfg.return_pos_radius, &slot_map, gate, 1, cfg);
  check(pos_only_edge.status == EdgeStatus::KNOWN_FEASIBLE,
        "position-only return reaches (0,0) with yaw=pi");
  // Pose-aware return requiring P's compatible yaw = 0.0 MUST reject!
  const SparseEdge yaw_checked_edge = g_heading.buildAndVerifyEdge(
      v_id, p_id, {1.6, 0.0, kPi}, {0.0, 0.0, 0.0}, {0.0},
      cfg.return_pos_radius, &slot_map, gate, 1, cfg);
  check(yaw_checked_edge.status == EdgeStatus::KNOWN_BLOCKED,
        std::string("incompatible return: ") + edgeStatusName(yaw_checked_edge.status) +
        " " + yaw_checked_edge.diagnosis.fault_reason);

  auto makeCand = [](int id, double x, double y, double gain = 30.0) {
    CandidateInput c;
    c.viewpoint_id = id;
    c.position = {x, y, 0.0};
    c.direct_gain_cells = gain;
    return c;
  };
  // (b) End-to-end candidate filtering count > 0 when outbound succeeds along yaw=0
  //     in slot_map, and returning to P with compatible_yaw={pi} fails because turning is blocked!
  XYThetaSparseGraph g_filter;
  const CandidateInput cand_slot = makeCand(202, 1.6, 0.0, 45.0);
  g_filter.evaluateCandidatesFromAnchor(
      {0.0, 0.0, 0.0}, {kPi}, {cand_slot}, &slot_map, gate, 1, cfg);
  check(g_filter.metrics().outbound_feasible_count == 1, "outbound along yaw=0 succeeds");
  check(g_filter.metrics().round_trip_feasible_count == 0, "round-trip rejected due to return yaw");
  check(g_filter.metrics().filtered_by_return_check_count == 1,
        "filtered_by_return_check_count must accurately record candidates rejected by return check");
  check(g_filter.audits()[0].summary_reason == "REJECTED_RETURN_HEADING_INCOMPATIBLE",
        "must report REJECTED_RETURN_HEADING_INCOMPATIBLE when XY is reachable but yaw cannot match");
  std::cout << "incompatible_filtered_by_return_check_count="
            << g_filter.metrics().filtered_by_return_check_count << std::endl;

  // 2. Verify all three ReturnMode classifications:
  cfg.planner.max_radius = 5.0;
  prepareMapFootprints(m, occupied, gate.footprint_radius, gate.min_probability, true);

  // Mode A: REVERSE_RETRACE on short straight segment
  XYThetaSparseGraph g_rev;
  g_rev.evaluateCandidatesFromAnchor(
      {0.0, 0.0, 0.0}, {0.0}, {makeCand(301, 1.2, 0.0, 30.0)}, &m, gate, 1, cfg);
  check(g_rev.audits()[0].round_trip_feasible);
  check(g_rev.audits()[0].return_mode == ReturnMode::REVERSE_RETRACE,
        "short straight return without spin must classify as REVERSE_RETRACE");
  check(std::abs(g_rev.audits()[0].return_seconds - 1.2 / cfg.planner.reverse_speed) < 1e-6,
        "reverse time must exclude search penalties");

  // Mode B: TURN_AND_RETURN when forward speed is much faster than reverse on open corridor
  SparseGraphConfig fast_fwd_cfg = cfg;
  fast_fwd_cfg.planner.forward_speed = 0.9;
  fast_fwd_cfg.planner.reverse_speed = 0.12;
  fast_fwd_cfg.planner.max_yaw_rate = 1.5;
  XYThetaSparseGraph g_turn;
  g_turn.evaluateCandidatesFromAnchor(
      {0.0, 0.0, 0.0}, {0.0}, {makeCand(302, 3.6, 0.0, 30.0)}, &m, gate, 1, fast_fwd_cfg);
  check(g_turn.audits()[0].round_trip_feasible);
  check(g_turn.audits()[0].return_mode == ReturnMode::TURN_AND_RETURN,
        "spinning 180 deg and driving forward back along same corridor must be TURN_AND_RETURN");

  // Mode C: DETOUR_RETURN when direct return along y=0 is blocked by directional gate
  // while upper parallel lane y=+1.3m is open!
  Map loop_map = makeBaseMap(120, 120, 0.1, 0.92f);
  for (int r = 0; r < loop_map.rows; ++r) {
    for (int c = 0; c < loop_map.cols; ++c) {
      double wx = 0.0, wy = 0.0;
      cellCenterWorld(loop_map, r, c, wx, wy);
      if (wx >= 0.8 && wx <= 2.4 && std::abs(wy) <= 0.65) {
        loop_map.probabilities[4][static_cast<size_t>(r) * loop_map.cols + c] = 0.15f;
      }
    }
  }
  prepareMapFootprints(loop_map, occupied, gate.footprint_radius, gate.min_probability, true);
  SparseGraphConfig loop_cfg = fast_fwd_cfg;
  loop_cfg.planner.reverse_speed = 0.05;  // slow reverse remains legal
  XYThetaSparseGraph g_detour;
  g_detour.evaluateCandidatesFromAnchor(
      {0.0, 0.0, 0.0}, {0.0}, {makeCand(303, 3.2, 0.0, 30.0)}, &loop_map, gate, 1, loop_cfg);
  check(g_detour.audits()[0].round_trip_feasible, "loop detour return must be feasible");
  check(g_detour.audits()[0].return_mode == ReturnMode::DETOUR_RETURN,
        "returning via upper loop lane > 0.65m away from outbound must be DETOUR_RETURN");
  std::cout << "return_modes=" << returnModeName(g_rev.audits()[0].return_mode) << ","
            << returnModeName(g_turn.audits()[0].return_mode) << ","
            << returnModeName(g_detour.audits()[0].return_mode) << std::endl;

  SparseGraphConfig hops = cfg;
  hops.planner.max_radius = 1.8;
  hops.planner.max_expansions = 2;
  XYThetaSparseGraph transit;
  transit.evaluateCandidatesFromAnchor({0,0,0}, {0}, {makeCand(304, 3.2, 0)}, &m, gate, 3,
                                       hops, {}, nullptr, 0., {{1.6,0,0}});
  check(transit.audits()[0].round_trip_feasible, "verified transit legs bypass single-hop radius");
  check(std::abs(transit.audits()[0].outbound_seconds - 3.2 / hops.planner.forward_speed) < 1e-6);
}

void testStartupPriorAnchorRuleAndDynamicRevalidation() {
  Map m1 = makeBaseMap(120, 120, 0.1, 0.92f);
  std::vector<unsigned char> occupied1(static_cast<size_t>(m1.rows * m1.cols), 0);
  // Unobserved startup patch around (0.8, 0.0)
  markWorldBoxUnobserved(m1, 0.6, 1.0, -0.3, 0.3);

  HtGateParams gate;
  gate.configuration_scores = true;
  gate.footprint_radius = 0.45;
  gate.min_probability = 0.5;
  gate.startup_prior.radius = 1.5;
  gate.startup_prior.lifetime = 60.0;
  gate.startup_prior.assume_traversable = true;
  gate.startup_prior.initialize({0.8, 0.0, 0.0}, 200.0);
  prepareMapFootprints(m1, occupied1, gate.footprint_radius, gate.min_probability, true);

  // Decision D6: Unobserved cell inside active StartupPrior must NEVER be promoted to anchor P'!
  check(!XYThetaSparseGraph::canPromoteToRetreatAnchor(&m1, gate, {0.8, 0.0, 0.0}),
        "unmeasured StartupPrior cell must NOT be promoted to permanent retreat anchor P");
  check(XYThetaSparseGraph::canPromoteToRetreatAnchor(&m1, gate, {-2.0, 0.0, 0.0}),
        "real LiDAR-observed Support::KNOWN cell CAN be promoted to retreat anchor P");
  gate.startup_prior = {}; // subsequent fully observed frames have no active prior

  // Map update revalidation & pre-execution short-prefix + return reverification:
  Map m_clean = makeBaseMap(120, 120, 0.1, 0.92f);
  std::vector<unsigned char> occ_clean(static_cast<size_t>(m_clean.rows * m_clean.cols), 0);
  prepareMapFootprints(m_clean, occ_clean, gate.footprint_radius, gate.min_probability, true);

  SparseGraphConfig cfg;
  cfg.planner.max_radius = 6.0;
  XYThetaSparseGraph graph;
  CandidateInput c401{}, c402{};
  c401.viewpoint_id = 401;
  c401.position = {2.4, 0.0, 0.0};
  c401.direct_gain_cells = 40.0;
  c402.viewpoint_id = 402;
  c402.position = {0.0, -2.4, 0.0};
  c402.direct_gain_cells = 40.0;
  graph.evaluateCandidatesFromAnchor(
      {0.0, 0.0, 0.0}, {0.0}, {c401, c402},
      &m_clean, gate, 10, cfg);
  check(graph.audits()[0].round_trip_feasible && graph.audits()[1].round_trip_feasible);

  const SparseEdge out_401 = *graph.edgeById(graph.audits()[0].outbound_edge_id);
  const SparseEdge ret_401 = *graph.edgeById(graph.audits()[0].return_edge_id);

  // Pre-execution check on clean map succeeds:
  const auto pre_ok = XYThetaSparseGraph::reverifyShortExecutionAndReturn(
      out_401.trajectory, ret_401.trajectory, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0},
      1.0, &m_clean, gate, cfg);
  check(pre_ok.ok && pre_ok.reason == "EXECUTION_AND_RETURN_VERIFIED");
  check(!pre_ok.verified_prefix_return.empty() &&
        pre_ok.verified_prefix_return.front().x == pre_ok.verified_prefix.back().x &&
        pre_ok.verified_return.front().x == out_401.end_pose.x, "two distinct return origins");
  auto ablation = gate;
  ablation.max_direction_score_ablation = true;
  check(!XYThetaSparseGraph::canPromoteToRetreatAnchor(&m_clean, ablation, {0,0,0}));
  check(!XYThetaSparseGraph::reverifyShortExecutionAndReturn(
      out_401.trajectory, ret_401.trajectory, {}, {}, {0}, 1., &m_clean, ablation, cfg).ok);

  // Now map v11 discovers an obstacle at (1.8, 0.0), blocking candidate 401's corridor
  // while leaving candidate 402 (south corridor) completely untouched!
  Map m_blocked = m_clean;
  std::vector<unsigned char> occ_blocked = occ_clean;
  markWorldBoxObstacle(m_blocked, occ_blocked, 1.7, 1.9, -0.2, 0.2);
  prepareMapFootprints(m_blocked, occ_blocked, gate.footprint_radius, gate.min_probability, true);

  const std::vector<int> changed =
      graph.revalidateOnMapUpdate(&m_clean, &m_blocked, gate, 11, cfg);
  check(!changed.empty(), "revalidateOnMapUpdate must flag affected edges on 401");
  check(graph.edgeById(graph.audits()[0].outbound_edge_id)->status == EdgeStatus::KNOWN_BLOCKED);
  check(graph.edgeById(graph.audits()[1].outbound_edge_id)->status == EdgeStatus::KNOWN_FEASIBLE,
        "unaffected south corridor edges must remain KNOWN_FEASIBLE");
  check(!graph.audits()[0].round_trip_feasible && graph.audits()[1].round_trip_feasible &&
        graph.metrics().round_trip_feasible_count == 1, "invalidate candidate and metrics together");
  check(graph.edgeById(graph.audits()[1].outbound_edge_id)->map_version == 11);
  graph.revalidateOnMapUpdate(&m_blocked, &m_clean, gate, 12, cfg);
  check(graph.metrics().round_trip_feasible_count == 2, "both routes restored on a clear map");
  auto stale = gate;
  stale.ready = false;
  graph.revalidateOnMapUpdate(&m_clean, &m_clean, stale, 13, cfg);
  check(graph.metrics().map_invalid_count == 2 && graph.metrics().round_trip_feasible_count == 0,
        "stale frame vetoes identical cached cells");

  Map m_island = m_clean;
  auto island = occ_clean;
  markWorldBoxObstacle(m_island, island, 1.1, 1.3, -0.1, 0.1);
  prepareMapFootprints(m_island, island, gate.footprint_radius);
  auto replan_cfg = cfg;
  replan_cfg.planner.max_search_seconds = 2;
  const auto replacement = XYThetaSparseGraph::reverifyShortExecutionAndReturn(
      out_401.trajectory, ret_401.trajectory, {}, {}, {0}, 0.3, &m_island, gate, replan_cfg);
  check(replacement.ok && replacement.return_mode == ReturnMode::DETOUR_RETURN &&
        diagnoseTrajectorySupport(&m_island, gate, replacement.verified_return).raw_support == Support::KNOWN,
        "island breaks old return, verified detour must replace it");
  std::cout << "island_replacement=" << returnModeName(replacement.return_mode) << std::endl;

  // And if a dynamic map update seals EVERY return route from goal arrival (2.4, 0.0) back to P
  // (e.g. obstacle wall across x = 1.6, y in [-5, +5]) while short prefix [0 -> 0.8m] is still clear,
  // reverifyShortExecutionAndReturn must catch that old return failed with no replacement!
  Map m_trap = m_clean;
  std::vector<unsigned char> occ_trap = occ_clean;
  markWorldBoxObstacle(m_trap, occ_trap, 1.5, 1.8, -5.5, 5.5);
  prepareMapFootprints(m_trap, occ_trap, gate.footprint_radius, gate.min_probability, true);

  const auto pre_trap = XYThetaSparseGraph::reverifyShortExecutionAndReturn(
      out_401.trajectory, ret_401.trajectory, {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0}, {0.0},
      0.6, &m_trap, gate, cfg);
  check(!pre_trap.ok && pre_trap.reason == "OLD_RETURN_INVALIDATED_NO_REPLACEMENT",
        "must abort before advancing when old return route is invalidated with no replacement");
  std::cout << "closed_wall=" << pre_trap.reason << " " << edgeStatusName(pre_trap.return_status)
            << std::endl;

  // The large wall can exhaust the bounded search. Also enclose the arrival
  // in a small pocket so a complete search can prove the absence of a route.
  markWorldBoxObstacle(m_trap, occ_trap, 3.2, 3.5, -1.2, 1.2);
  markWorldBoxObstacle(m_trap, occ_trap, 1.5, 3.5, -1.2, -0.8);
  markWorldBoxObstacle(m_trap, occ_trap, 1.5, 3.5, 0.8, 1.2);
  prepareMapFootprints(m_trap, occ_trap, gate.footprint_radius);
  check(evaluatePoseSupport(&m_trap, gate, out_401.end_pose.x, out_401.end_pose.y,
                            out_401.end_pose.yaw) == Support::KNOWN, "arrival itself is safe");
  const auto enclosed = XYThetaSparseGraph::reverifyShortExecutionAndReturn(
      out_401.trajectory, ret_401.trajectory, {}, {}, {0}, 0.6, &m_trap, gate, replan_cfg);
  check(!enclosed.ok && enclosed.prefix_status == EdgeStatus::KNOWN_FEASIBLE &&
        enclosed.return_status == EdgeStatus::KNOWN_BLOCKED &&
        enclosed.reason == "OLD_RETURN_INVALIDATED_NO_REPLACEMENT");
  std::cout << "enclosed=" << enclosed.reason << " " << edgeStatusName(enclosed.return_status)
            << std::endl;

  // Separate reporting of local return to P vs historical P -> P1 -> Start chain:
  const std::vector<Pose2> history_chain{{0.0, 0.0, 0.0}, {-1.5, 0.0, 0.0}, {-3.0, 0.0, 0.0}};
  const auto glob_ok = XYThetaSparseGraph::checkHistoricalReturnToStart(
      true, 4.2, {0.0, 0.0, 0.0}, history_chain, &m_clean, gate, cfg);
  check(glob_ok.local_return_to_p_ok && glob_ok.history_p_to_start_ok &&
        glob_ok.full_return_to_start_ok && glob_ok.verified_history_hops == 2);

  // Now block historical hop (-1.5, 0) -> (-3.0, 0) while local return to P=(0,0) remains valid:
  Map m_hist_broken = m_clean;
  std::vector<unsigned char> occ_hist = occ_clean;
  markWorldBoxObstacle(m_hist_broken, occ_hist, -2.4, -2.1, -6.0, 6.0);
  prepareMapFootprints(m_hist_broken, occ_hist, gate.footprint_radius, gate.min_probability, true);
  const auto glob_split = XYThetaSparseGraph::checkHistoricalReturnToStart(
      true, 4.2, {0.0, 0.0, 0.0}, history_chain, &m_hist_broken, gate, cfg);
  check(glob_split.local_return_to_p_ok, "local return to P remains true");
  check(!glob_split.history_p_to_start_ok && !glob_split.full_return_to_start_ok,
        "broken history chain P -> Start reported separately from local return to P");
  check(glob_split.verified_history_hops == 1 && glob_split.failure_reason == "HISTORY_HOP_1_BROKEN");
}

void testProbeReuse() {
  Map map = makeBaseMap(40, 40);
  HtGateParams gate;
  gate.footprint_radius = .3;
  prepareMapFootprints(map, {}, gate.footprint_radius, gate.min_probability, true);
  const Pose2 edge{1.85, 0, 0}, inside{.1, .1, 0};
  lattice_detail::SampleAddress index{edge, 3};
  sparse_detail::ProbeCache cache;
  check(!cache.permits(&map, gate, edge, edge, &index, true) && cache.hits == 0,
        "in-window probe must reject an unobserved footprint outside");
  check(cache.permits(&map, gate, edge, edge, &index, false) && cache.hits == 1,
        "reuse raw support without copying the window veto");
  check(!cache.permits(&map, gate, edge, edge, &index, true) && cache.hits == 2,
        "relaxed lookup never clears outside bit");
  index.origin.x = std::nextafter(edge.x, 0.);
  check(!cache.permits(&map, gate, index.origin, index.origin, &index, true) && cache.hits == 2,
        "adjacent floats are distinct even in one search key");
  ++index.offset;
  check(!cache.permits(&map, gate, index.origin, index.origin, &index, true) && cache.hits == 2,
        "different controls have distinct addresses");
  index.offset = 10000;
  for (int n = 0; n < 2; ++n)
    check(cache.permits(&map, gate, inside, inside, &index, true) && cache.hits == 2,
          "large tables fall back to the normal check");
  for (int n = 0; n < 2; ++n)
    check(cache.permits(&map, gate, inside, inside, nullptr, true) && cache.hits == 2,
          "connectors have no implicit sample address");
  index = {inside, 0};
  check(cache.permits(&map, gate, inside, inside, &index, true));
  for (auto& layer : map.blocked_footprint) std::fill(layer.begin(), layer.end(), 1);
  sparse_detail::ProbeCache fresh;
  check(!fresh.permits(&map, gate, inside, inside, &index, false) && fresh.hits == 0,
        "fresh evaluation sees changed terrain even for identical poses");
}

void testLatticeStorageAndExactYaw() {
  XYThetaConfig cfg;
  cfg.max_search_seconds = 2;
  cfg.turn_angles = {kPi / 8, kPi / 4};
  cfg.max_expansions = 600;
  for (double yaw : {0., -0., kPi, -kPi + 1e-14, .318}) {
    const Pose2 start{-.7, .12, yaw};
    for (bool returning : {false, true}) {
      std::vector<double> yaws;
      if (returning) yaws.push_back(yaw - .41);
      std::vector<double> dense, sparse;
      auto run = [&](double radius, std::vector<double>& log) {
        cfg.max_radius = radius;
        return sparse_detail::planXYThetaToPose(start, {.62, .94, 0}, yaws, .31, .15, cfg,
            [&](Pose2 p, Pose2 q, double v) {
              log.insert(log.end(), {p.x, p.y, p.yaw, q.x, q.y, q.yaw, v});
              return true;
            });
      };
      // Both radii exceed the explored region. The larger one forces sparse costs.
      const auto a = run(10., dense);
      const auto b = run(1000., sparse);
      check(dense.size() > 7 && dense.size() == sparse.size() &&
            std::memcmp(dense.data(), sparse.data(), dense.size() * sizeof(double)) == 0,
            "same continuous samples, controls and callback order");
      check(a.termination == b.termination && a.expanded == b.expanded &&
            a.dominated_edges_pruned == b.dominated_edges_pruned && a.seconds == b.seconds,
            "same search for dense and sparse costs");
    }
  }
}

}  // namespace

int main(int argc, char** argv) {
  std::string json_dump_path;
  for (int i = 1; i + 1 < argc; ++i) {
    if (std::string(argv[i]) == "--dump-json") {
      json_dump_path = argv[i + 1];
    }
  }
  testProbeReuse();
  testLatticeStorageAndExactYaw();
  testGullyBendAndVerifiedDetour(json_dump_path);
  testReturnHeadingContinuityAndReturnModes();
  testStartupPriorAnchorRuleAndDynamicRevalidation();
  std::cout << "PASS: " << g_checks << " M3b sparse graph & round-trip checks\n";
  return 0;
}
