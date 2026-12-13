// T7: matched, open-loop map replay. No ROS, vehicle, or simulator.
#include "ht_cost/xytheta_integration.h"

#include <array>
#include <ctime>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <sstream>
#include <stdexcept>

namespace {
using namespace ht_cost_ns;
using Mode = ExplorationStrategyMode;
using Targets = std::array<std::string, 5>;

struct Policy {
  Mode mode;
  bool ablate;
  const char* name;
};
constexpr Policy policies[] = {
    {Mode::BASELINE_OUTBOUND_ONLY, false, "outbound"},
    {Mode::ROUND_TRIP_ONLY, false, "return"},
    {Mode::AREA_SUPPLEMENT, false, "area"},
    {Mode::DIRECTIONAL_XYTHETA, false, "direction"},
    {Mode::DIRECTIONAL_XYTHETA, true, "max8"}};

Targets same(const std::string& label) { return {label, label, label, label, label}; }
const Targets hidden = {"A", "A", "ring+", "ring+", "ring+"};
const Targets low_ne = {"A", "A", "ring+", "A", "ring+"};

// Every method sees this same immutable frame. Expected labels are test
// oracles only and are never arguments to the planner.
struct Frame {
  std::string scene, event;
  Targets expected;
  Map map;
  std::vector<unsigned char> occupied;
  KnownVisibilityMap vis;
  HtGateParams gate;
  SparseGraphConfig graph;
  M4VisibilityConfig obs;
  M5DecisionConfig score;
  Pose2 anchor{};
  std::vector<double> yaws{0.};
  std::vector<CandidateInput> candidates;
  std::vector<std::string> operations;
  int obstacle_count = 0;
  bool snapshot = false;

  Frame(std::string s, std::string e, Targets targets)
      : scene(std::move(s)), event(std::move(e)), expected(std::move(targets)) {
    map.rows = map.cols = 140;
    map.resolution = .1;
    map.valid.assign(140 * 140, 1);
    map.physical_valid = map.valid;
    occupied.assign(map.valid.size(), 0);
    for (auto& ch : map.probabilities) ch.assign(map.valid.size(), .92f);
    graph.planner.max_search_seconds = 3.;
    obs.unlock.max_total_eval_seconds = 6.;
    obs.unlock.max_clusters_to_evaluate = 1;
    obs.max_ring_samples_per_cluster = 2;
    obs.max_sampling_seconds = 3.;
    // Same scale as the T5 single-heading comparison. The area proxy
    // is not a count of newly reachable surface/frontier points.
    score.area_proxy_gain_per_missing_cell = 8.;
  }

  // Retain the ordered generator recipe, including the channel and bounds.
  void paint(const std::string& op, double x0, double x1, double y0, double y1,
             int k = -1, float value = 0) {
    std::ostringstream line;
    line << "[\"" << op << "\"," << x0 << ',' << x1 << ',' << y0 << ',' << y1
         << ',' << k << ',' << value << ']';
    operations.push_back(line.str());
    for (int i = 0; i < map.rows * map.cols; ++i) {
      double x = 0., y = 0.;
      cellCenterWorld(map, i / map.cols, i % map.cols, x, y);
      if (x < x0 || x > x1 || y < y0 || y > y1) continue;
      if (op == "occupied") occupied[i] = 1;
      else if (op == "missing") {
        map.valid[i] = map.physical_valid[i] = 0;
        for (auto& ch : map.probabilities) ch[i] = std::numeric_limits<float>::quiet_NaN();
      } else if (op == "observed_channel") {
        if (map.valid[i]) map.probabilities.at(k)[i] = value;
      } else if (op == "mound") {
        if (vis.observed_ground.at(i)) vis.known_elevation_m[i] = value;
      } else throw std::logic_error("unknown map operation");
    }
  }

  void prepare() {
    score.gain_cell_resolution_m = map.resolution;
    prepareMapFootprints(map, occupied, gate.footprint_radius, gate.min_probability, true);
    vis = KnownVisibilityMap::fromHtMap(map, occupied, 0., 1.4);
    obstacle_count = std::count(occupied.begin(), occupied.end(), 1);
  }
};

CandidateInput view(int id, double x, double y, int first, int last,
                    int frontier_first = 0, int frontier_last = -1) {
  CandidateInput c;
  c.viewpoint_id = id;
  c.position = {x, y, 0.};
  for (int j = first; j <= last; ++j) c.covered_ground_cells.push_back(j);
  for (int j = frontier_first; j <= frontier_last; ++j) c.covered_frontier_cells.push_back(j);
  return c;
}

// T5's L-bend. OPEN and CLIFF are future observations, deliberately
// absent from the initial map. No hidden terrain is passed to M4.
enum class Terrain { HIDDEN, OPEN, CLIFF, LOW_NE, BYPASS };
Frame bend(const std::string& scene, const std::string& event, Targets targets, Terrain terrain) {
  Frame f(scene, event, std::move(targets));
  const bool bypass = terrain == Terrain::BYPASS;
  f.paint("occupied", 1.5, 2., 1., 4.8);
  f.paint("occupied", 1.5, 5.5, 3.8, 4.4);
  if (bypass) {
    f.paint("occupied", 5.4, 5.9, -1.6, 4.4);
    f.paint("occupied", .5, 3.5, -1.6, -1.);
  } else {
    f.paint("occupied", 3.7, 4.3, -1.6, 3.9);
    f.paint("occupied", .5, 4.3, -1.6, -1.);
  }
  if (terrain != Terrain::OPEN)
    f.paint(terrain == Terrain::CLIFF ? "occupied" : "missing", 2.5, 3.1, .85, 1.35);
  for (int k : {3, 4, 5, 6, 7})
    f.paint("observed_channel", 1.4, 3.7, -1.1, 1.35, k, .15f);
  if (terrain == Terrain::LOW_NE || bypass)
    f.paint("observed_channel", 1.4, 3.7, -1.1, 1.35, 1, .15f);
  f.gate.footprint_radius = .5;
  f.prepare();
  f.paint("mound", 1.4, 2.2, .25, .85, -1, 1.35f);
  auto& p = f.graph.planner;
  p.cell = .35;
  p.headings = 16;
  p.turn_angles = {kPi / 8., kPi / 4.};
  p.max_radius = 6.5;
  // Let a bounded 16-heading search prove disconnection. The T5 limit
  // of 12,000 expansions times out on the blocked-turn map.
  p.max_expansions = 30000;
  f.graph.return_yaw_tolerance = .2;
  f.obs.unlock.neural_context_half_window_cells = 0;
  if (scene == "persistent") f.obs.max_ring_samples_per_cluster = 0;
  f.candidates = {view(101, -.2, -2.4, 1, 60), view(102, 2.7, -.35, 101, 120),
                  view(103, 3.1, 2.3, 115, 254, 10, 39),
                  view(104, 3., 2.9, 220, 304, 25, 54)};
  return f;
}

using Sequence = std::vector<Frame>;
Sequence corridor(const std::string& scene, const std::string& after, Targets targets) {
  Frame a(scene, "initial", same("V"));
  a.gate.footprint_radius = .45;
  a.graph.planner.max_radius = 5.;
  a.graph.return_pos_radius = .30;
  a.candidates = {view(201, 2.4, 0., 1, 40)};
  if (scene == "reverse") {
    a.graph.planner.max_radius = 3.5;
    a.candidates[0].position.x = 1.2;
    for (int k : {1, 2, 3, 5, 6, 7})
      a.paint("observed_channel", -7., 7., -7., 7., k, .12f);
  }
  Frame b = a;
  b.event = after;
  b.expected = std::move(targets);
  if (scene == "reverse") b.yaws = {kPi};  // old path requires opposite yaw
  if (scene == "detour") b.paint("occupied", 1.1, 1.3, -.1, .1);
  if (scene == "cut") {
    b.paint("occupied", 1.5, 1.8, -7., 7.);
    b.paint("occupied", 3.2, 3.5, -1.2, 1.2);
    b.paint("occupied", 1.5, 3.5, -1.2, -.8);
    b.paint("occupied", 1.5, 3.5, .8, 1.2);
  }
  if (scene == "empty") b.candidates.clear();
  if (scene == "budget") {
    a.graph.planner.try_direct_connection = b.graph.planner.try_direct_connection = false;
    b.graph.planner.max_expansions = 2;
  }
  a.prepare();
  b.prepare();
  return {a, b};
}

// Match tests/ht_ros_test.cpp::capturedGrid. The archive did not store
// ht_obstacle. Only for this legacy file, infer it from eight exact zeros.
Frame archived(std::istream& file) {
  Frame f("archive", "mixed_turn_stop", {"exit", "exit", "exit+", "exit", "exit"});
  f.snapshot = true;
  auto& m = f.map;
  if (!(file >> m.rows >> m.cols >> m.resolution >> m.center_x >> m.center_y >>
        f.anchor.x >> f.anchor.y >> f.anchor.yaw) || m.rows != 241 || m.cols != 241)
    throw std::runtime_error("bad mixed-turn snapshot header");
  const int n = m.rows * m.cols;
  m.valid.resize(n);
  m.physical_valid.resize(n);
  for (auto& ch : m.probabilities) ch.resize(n);
  f.occupied.assign(n, 0);
  for (int i = 0; i < n; ++i) {
    bool zero = true;
    for (auto& ch : m.probabilities) {
      if (!(file >> ch[i]) || !std::isfinite(ch[i]) || ch[i] < 0 || ch[i] > 1)
        throw std::runtime_error("bad snapshot probability");
      zero &= ch[i] == 0.f;
    }
    int valid, physical;
    if (!(file >> valid >> physical) || (valid & ~1) || (physical & ~1))
      throw std::runtime_error("invalid snapshot mask");
    m.valid[i] = valid;
    m.physical_valid[i] = physical;
    f.occupied[i] = zero;
  }
  std::string extra;
  if (file >> extra) throw std::runtime_error("trailing snapshot data");
  f.yaws = {f.anchor.yaw};
  f.graph.planner.try_direct_connection = false;
  f.candidates = {view(301, f.anchor.x + 2., f.anchor.y, 1, 1)};
  // No archived terrain elevation, viewpoints or coverage IDs. Disable
  // ring samples, retain the original +2m exit query with one probe token.
  f.obs.max_ring_samples_per_cluster = 0;
  f.prepare();
  return f;
}

void pose(std::ostream& o, Pose2 p) { o << '[' << p.x << ',' << p.y << ',' << p.yaw << ']'; }
void number(std::ostream& o, double n) {
  if (std::isfinite(n)) o << n;
  else o << "null";
}
template <typename Range, typename Write>
void array(std::ostream& o, const Range& items, Write write) {
  o << '[';
  bool first = true;
  for (const auto& v : items) {
    if (!first) o << ',';
    write(v);
    first = false;
  }
  o << ']';
}

void inputs(std::ostream& o, const Frame& f) {
  const auto& p = f.graph.planner;
  o << "{\"source\":\"" << (f.snapshot ? "HISTORICAL_MIXED_TURN_STOP" : "SYNTHETIC_CONSTRUCTED")
    << "\",\"rows\":" << f.map.rows << ",\"cols\":" << f.map.cols
    << ",\"resolution_m\":" << f.map.resolution << ",\"center\":[" << f.map.center_x
    << ',' << f.map.center_y << "],\"occupied\":" << f.obstacle_count
    << ",\"observed\":" << std::count(f.map.physical_valid.begin(), f.map.physical_valid.end(), 1)
    << ",\"valid\":" << std::count(f.map.valid.begin(), f.map.valid.end(), 1)
    << ",\"operations\":";
  array(o, f.operations, [&](const auto& v){ o << v; });
  o << ",\"anchor\":";
  pose(o, f.anchor);
  o << ",\"compatible_yaws\":";
  array(o, f.yaws, [&](double v){ o << v; });
  o << ",\"radius_m\":" << f.gate.footprint_radius
    << ",\"threshold\":" << f.gate.min_probability
    << ",\"search\":{\"cell\":" << p.cell << ",\"headings\":" << p.headings
    << ",\"max_expansions\":" << p.max_expansions << ",\"max_radius\":" << p.max_radius
    << ",\"direct\":" << p.try_direct_connection << ",\"max_seconds\":" << p.max_search_seconds
    << ",\"goal_radius\":" << p.goal_radius << ",\"return_radius\":" << f.graph.return_pos_radius
    << ",\"yaw_tolerance\":" << f.graph.return_yaw_tolerance << ",\"turn_angles\":";
  array(o, p.turn_angles, [&](double a){ o << a; });
  o << "},\"ring_limit\":" << f.obs.max_ring_samples_per_cluster
    << ",\"context_half_window\":" << f.obs.unlock.neural_context_half_window_cells
    << ",\"candidates\":";
  array(o, f.candidates, [&](const CandidateInput& c) {
    o << "{\"id\":" << c.viewpoint_id << ",\"xy\":[" << c.position.x << ',' << c.position.y
      << "],\"surface\":";
    array(o, c.covered_ground_cells, [&](int v){ o << v; });
    o << ",\"frontier\":";
    array(o, c.covered_frontier_cells, [&](int v){ o << v; });
    o << '}';
  });
  o << '}';
}

std::string target(const NextStationDecision& d) {
  if (!d.has_target) return "none";
  if (d.selected_kind == DecisionCandidateKind::SUPPLEMENT_VIEWPOINT) {
    if (d.selected_candidate_id == 301) return "exit+";
    if (d.selected_candidate_id == 102) return "B+";
    return d.selected_candidate_id >= 900000 ? "ring+" : "other+";
  }
  switch (d.selected_candidate_id) {
    case 101: return "A";
    case 102: return "B";
    case 103: case 104: return "Q";
    case 201: return "V";
    case 301: return "exit";
    default: return "unexpected";
  }
}

struct History {
  NextStationCommitmentMemory commitment;
  SupplementScanMemory scans;
  NextStationDecision previous;
};
struct Audit {
  std::string recheck = "not_requested";
  std::vector<std::string> errors;
  void expect(bool ok, const std::string& label) {
    if (!ok) errors.push_back(label);
  }
};

// Check formal trajectories against original directional data, never the
// disposable benefit map. Do not silently count a timeout as a hard wall.
Audit validate(const Frame& f, const Policy& policy, const std::string& expected,
               const FullExplorationStepResult& r, const History& history) {
  Audit a;
  const auto& d = r.m5_decision;
  const auto& metrics = r.m3_graph.metrics();
  const auto& audits = r.m3_graph.audits();
  const bool base = policy.mode == Mode::BASELINE_OUTBOUND_ONLY;
  const bool supplement = policy.mode == Mode::DIRECTIONAL_XYTHETA ||
                          policy.mode == Mode::AREA_SUPPLEMENT;
  a.expect(!f.gate.max_direction_score_ablation && d.valid_config, "formal_gate_or_config");
  a.expect(!supplement || r.m4_result.valid_input, "invalid_observation_result");
  a.expect(target(d) == expected, "target");
  a.expect(metrics.total_candidates == static_cast<int>(f.candidates.size()) &&
           audits.size() == f.candidates.size(), "input_pool");
  a.expect(d.eligible_count + d.rejected_count == static_cast<int>(d.candidate_records.size()),
           "scored_pool");
  const bool incompatible = f.event == "opposite_yaw";
  const bool timeout = f.event == "two_expansions";
  a.expect(metrics.filtered_by_return_check_count == (incompatible ? 1 : 0), "return_filter");
  a.expect(metrics.search_timeout_count == (timeout ? 1 : 0), "timeout_count");
  const auto known = [&](const auto& path) {
    return !path.empty() && diagnoseTrajectorySupport(&f.map, f.gate, path).raw_support == Support::KNOWN;
  };
  if (d.has_target) {
    a.expect(known(d.selected_outbound_trajectory), "outbound_not_known");
    if (!base || !d.selected_return_trajectory.empty())
      a.expect(known(d.selected_return_trajectory), "return_not_known");
    a.expect(std::isfinite(d.selected_score) && d.selected_score > 0, "invalid_score");
  } else {
    a.expect(d.selected_outbound_trajectory.empty() && d.selected_return_trajectory.empty() &&
             d.eligible_count == 0 && !d.decision_reason.empty(), "unexplained_or_stale_path");
  }
  if (expected == "B+" || expected == "ring+" || expected == "exit+") {
    const auto it = std::find_if(d.candidate_records.begin(), d.candidate_records.end(),
                                 [](const auto& rec){ return rec.selected; });
    a.expect(it != d.candidate_records.end() && it->visible_ratio_r > 0 &&
             it->unlocked_gain_n > 0 && d.selected_can_promote_to_anchor_p, "supplement_evidence");
  }
  if (expected == "ring+")
    a.expect(r.m4_result.tier2_m3_verified_queries > 0 && d.selected_target_position.x > 1.4 &&
             d.selected_target_position.y < .85, "unverified_or_non_side_sample");
  if (f.event == "still_hidden" && supplement)
    a.expect(r.m4_result.suppressed_repeat_pose_count > 0, "repeat_not_suppressed");
  if (f.event == "low_ne" && !policy.ablate && policy.mode == Mode::DIRECTIONAL_XYTHETA) {
    a.expect(r.m4_result.supplement_candidates.empty(), "false_unlock_at_blocked_turn");
    for (const auto& ev : r.m4_result.unlock_result.cluster_evaluations)
      a.expect(ev.unlocked_potential_gain_n == 0, "positive_blocked_gain");
  }
  if (f.scene == "bend" || f.scene == "cliff" || f.scene == "persistent" || f.scene == "turn") {
    for (int i : {2, 3}) {
      const auto& audit = audits.at(i);
      if (f.event == "open" || f.event == "bypass")
        a.expect(audit.round_trip_feasible, "Q_not_reachable");
      else if (f.event == "cliff" || f.event == "low_ne")
        a.expect(audit.outbound_status == EdgeStatus::KNOWN_BLOCKED &&
                 (f.event != "low_ne" || audit.summary_reason == "REJECTED_OUTBOUND_KNOWN_HEADING_BLOCKED"),
                 "Q_not_blocked");
      else
        a.expect(audit.resolvable_for_m4 && !audit.round_trip_feasible, "Q_not_deferred");
    }
  }
  if (f.scene == "reverse" && !incompatible)
    a.expect(d.selected_return_mode == ReturnMode::REVERSE_RETRACE, "not_retracing");
  if (incompatible)
    a.expect(audits.at(0).summary_reason == "REJECTED_RETURN_HEADING_INCOMPATIBLE" &&
             d.has_target == base, "return_yaw_not_rejected");
  if (f.event == "empty")
    a.expect(d.decision_reason == "NO_CANDIDATES_PROVIDED", "empty_pool_reason");
  if (timeout)
    a.expect(audits.at(0).outbound_status == EdgeStatus::SEARCH_TIMEOUT &&
             audits.at(0).summary_reason == "DEFERRED_OUTBOUND_SEARCH_TIMEOUT" &&
             metrics.known_blocked_count == 0, "timeout_classification");
  if (f.event == "island" || f.event == "sealed") {
    const auto& prev = history.previous;
    const auto check = XYThetaSparseGraph::reverifyShortExecutionAndReturn(
        prev.selected_outbound_trajectory, prev.selected_return_trajectory,
        f.anchor, f.anchor, f.yaws, .3, &f.map, f.gate, f.graph);
    a.recheck = check.ok ? returnModeName(check.return_mode) : check.reason;
    a.expect(!prev.selected_return_trajectory.empty() && !known(prev.selected_return_trajectory),
             "old_route_not_invalidated");
    if (f.event == "island") {
      a.expect(check.ok && check.return_mode == ReturnMode::DETOUR_RETURN &&
               known(check.verified_return), "replacement_detour");
    } else {
      a.expect(!check.ok && check.prefix_status == EdgeStatus::KNOWN_FEASIBLE &&
               check.return_status == EdgeStatus::KNOWN_BLOCKED &&
               check.reason == "OLD_RETURN_INVALIDATED_NO_REPLACEMENT", "failed_to_hold");
    }
  }
  if (f.snapshot)
    a.expect(audits.at(0).round_trip_feasible && d.selected_outbound_trajectory.size() > 1 &&
             std::hypot(d.selected_arrival_pose.x - f.candidates.at(0).position.x,
                        d.selected_arrival_pose.y - f.anchor.y) <= f.graph.planner.goal_radius,
             "historical_exit_not_reached");
  return a;
}

void result(std::ostream& o, const Policy& policy, const std::string& expected,
            const FullExplorationStepResult& r, const Audit& a) {
  const auto& d = r.m5_decision;
  const auto& m = r.m3_graph.metrics();
  const auto& v = r.m4_result;
  o << "{\"policy\":" << std::quoted(policy.name)
    << ",\"strategy\":" << std::quoted(explorationStrategyModeName(policy.mode))
    << ",\"ablation\":" << policy.ablate << ",\"expected\":" << std::quoted(expected)
    << ",\"actual\":" << std::quoted(target(d)) << ",\"passed\":" << a.errors.empty()
    << ",\"errors\":";
  array(o, a.errors, [&](const auto& e){ o << std::quoted(e); });
  o << ",\"decision_ms\":" << r.total_elapsed_seconds * 1000.
    << ",\"raw_count\":" << m.total_candidates << ",\"pool\":" << d.candidate_records.size()
    << ",\"eligible\":" << d.eligible_count << ",\"outbound\":" << m.outbound_feasible_count
    << ",\"round_trip\":" << m.round_trip_feasible_count
    << ",\"filtered_by_return_check_count\":" << m.filtered_by_return_check_count
    << ",\"filtered_in_policy\":" << (policy.mode == Mode::BASELINE_OUTBOUND_ONLY ?
                                      0 : m.filtered_by_return_check_count)
    << ",\"timeouts\":" << m.search_timeout_count << ",\"blocked\":" << m.known_blocked_count
    << ",\"deferred\":" << m.deferred_insufficient_obs_count
    << ",\"suppressed\":" << v.suppressed_repeat_pose_count
    << ",\"tier2_queries\":" << v.tier2_m3_verified_queries
    << ",\"recheck\":" << std::quoted(a.recheck)
    << ",\"reason\":" << std::quoted(d.decision_reason)
    << ",\"selected_id\":" << d.selected_candidate_id
    << ",\"return_mode\":" << std::quoted(returnModeName(d.selected_return_mode))
    << ",\"audits\":";
  array(o, r.m3_graph.audits(), [&](const auto& item) {
    o << "{\"id\":" << item.viewpoint_id << ",\"reason\":" << std::quoted(item.summary_reason)
      << ",\"missing_rc\":";
    array(o, item.blocking_missing_cells, [&](const auto& c){ o << '[' << c.row << ',' << c.col << ']'; });
    o << '}';
  });
  o << ",\"clusters\":";
  array(o, v.unlock_result.cluster_evaluations, [&](const auto& ev){
    o << "{\"id\":" << ev.cluster_id << ",\"cells\":" << ev.cluster.cells.size()
      << ",\"gross_N\":" << ev.unlocked_potential_gain_n
      << ",\"suppression\":" << std::quoted(ev.suppression_reason) << ",\"unlocked\":";
    array(o, ev.newly_unlocked_viewpoint_ids, [&](int id){ o << id; });
    o << '}';
  });
  o << ",\"scores\":";
  array(o, d.candidate_records, [&](const auto& rec){
    o << "{\"id\":" << rec.candidate_id << ",\"xy\":[" << rec.target_position.x << ','
      << rec.target_position.y << "],\"kind\":" << std::quoted(decisionCandidateKindName(rec.kind))
      << ",\"G\":" << rec.direct_gain_g << ",\"r\":" << rec.visible_ratio_r
      << ",\"N\":" << rec.unlocked_gain_n << ",\"lambda\":" << rec.effective_lambda
      << ",\"go_s\":";
    number(o, rec.outbound_seconds);
    o << ",\"return_s\":"; number(o, rec.return_seconds);
    o << ",\"total_s\":"; number(o, rec.total_seconds_denominator);
    o << ",\"score\":"; number(o, rec.score);
    o << ",\"selected\":" << rec.selected << ",\"eligible\":" << rec.eligible
      << ",\"rejection\":" << std::quoted(rec.rejection_reason) << '}';
  });
  o << ",\"out_path\":";
  array(o, d.selected_outbound_trajectory, [&](Pose2 p){ pose(o, p); });
  o << ",\"return_path\":";
  array(o, d.selected_return_trajectory, [&](Pose2 p){ pose(o, p); });
  o << '}';
}

// Exercise T6's actual offline integration class independently of ranking
// comparisons: only the formal directional policy may enter this class.
std::string integration(const Frame& f, XYThetaExploration& planner) {
  if (f.scene != "cut" && f.scene != "detour" && f.scene != "budget" && f.scene != "empty")
    return "not_requested";
  ExplorationSnapshot frame;
  frame.version = static_cast<uint64_t>(f.map.stamp);
  frame.map = std::make_shared<Map>(f.map);
  frame.visibility = f.vis;
  frame.gate = f.gate;
  planner.graph = f.graph;
  planner.observation = f.obs;
  planner.scoring = f.score;
  ExecutionFailureMemory failures;
  auto allows = [&](Pose2 u, Pose2 v){
    return diagnoseTrajectorySupport(&f.map, f.gate, {u, v}).raw_support == Support::KNOWN;
  };
  const bool reuse = f.event == "sealed" || f.event == "island";
  const bool planned = reuse || planner.plan(&frame, f.anchor, f.candidates, f.map.stamp, {}, failures);
  const bool ok = planned && planner.verify(&frame, f.anchor, .3, f.map.stamp, {}, failures, allows);
  if (ok && !planner.prefix().empty()) return "VERIFIED";
  if (ok || !planner.prefix().empty() || planner.decision().has_target) return "STALE_OUTPUT";
  return planner.reason();
}

struct Replay {
  std::ostream& out;
  int frames = 0, rows = 0, failures = 0;
  void sequence(Sequence seq) {
    std::array<History, 5> history;
    XYThetaExploration planner;
    int index = 0;
    for (Frame& f : seq) {
      f.map.stamp = 500. + index * 3.;
      if (frames++) out << ",\n";
      out << "{\"scene\":" << std::quoted(f.scene) << ",\"frame\":" << index++
          << ",\"event\":" << std::quoted(f.event) << ",\"stamp\":" << f.map.stamp << ",\"input\":";
      inputs(out, f);
      const auto guard = integration(f, planner);
      std::string want = "not_requested";
      if (f.scene == "cut" || f.scene == "detour" || f.scene == "empty" || f.scene == "budget")
        want = "VERIFIED";
      if (f.event == "sealed") want = "OLD_RETURN_INVALIDATED_NO_REPLACEMENT";
      if (f.event == "empty") want = "XYTHETA_NO_LOCAL_CANDIDATES";
      if (f.event == "two_expansions") want = "XYTHETA_SEARCH_TIMEOUT";
      out << ",\"t6_expected\":" << std::quoted(want) << ",\"t6_actual\":" << std::quoted(guard)
          << ",\"results\":[";
      if (guard != want) {
        ++failures;
        std::cerr << f.scene << '/' << f.event << ": T6 expected " << want << " got " << guard << '\n';
      }
      std::cout << f.scene << '/' << f.event;
      for (size_t j = 0; j < history.size(); ++j) {
        const auto& policy = policies[j];
        auto& h = history[j];
        auto obs = f.obs;
        auto score = f.score;
        score.strategy = policy.mode;
        obs.unlock.max_direction_score_ablation = policy.ablate;
        const auto step = decideNextStationEndToEnd(
            f.anchor, f.yaws, f.candidates, f.map, f.occupied, f.vis, f.gate,
            static_cast<uint64_t>(f.map.stamp), f.graph, obs, score, &h.scans,
            &h.commitment, f.map.stamp);
        const auto audit = validate(f, policy, f.expected[j], step, h);
        const auto& d = step.m5_decision;
        std::cout << ' ' << target(d);
        if (!audit.errors.empty()) {
          ++failures;
          std::cerr << f.scene << '/' << f.event << '/' << policy.name << " expected "
                    << f.expected[j] << " got " << target(d) << ':';
          for (const auto& err : audit.errors) std::cerr << ' ' << err;
          std::cerr << '\n';
        }
        if (j) out << ',';
        result(out, policy, f.expected[j], step, audit);
        ++rows;
        if (f.scene == "persistent" && f.event == "hidden" &&
            d.selected_kind == DecisionCandidateKind::SUPPLEMENT_VIEWPOINT) {
          for (const auto& k : step.m4_result.unlock_result.all_clusters)
            if (k.cluster_id == d.selected_cluster_id)
              h.scans.recordCompletedScan(k, d.selected_target_position,
                                          static_cast<int>(k.cells.size()), f.map.stamp + 1.);
        }
        h.previous = d;
      }
      out << "]}";
      std::cout << std::endl;
    }
  }
};
// Use the same three fixtures and validation as T7. The measured iterations
// have no query trace. A separate warm-up records the detailed search costs.
struct TurnViews {
  const std::vector<CandidateInput>& views;
  std::array<int, 4> GetViewPointCandidateIndices() const { return {101, 102, 103, 104}; }
  bool InRange(int i) const { return i >= 101 && i <= 104; }
  bool ViewPointVisited(int) const { return false; }
  bool ViewPointInExploringCell(int) const { return true; }
  Point GetViewPointPosition(int i) const { return views.at(i - 101).position; }
  const auto& GetViewPointCoveredPointList(int i) const { return views.at(i - 101).covered_ground_cells; }
  const auto& GetViewPointCoveredFrontierPointList(int i) const { return views.at(i - 101).covered_frontier_cells; }
};

int benchmarkTurn(int rounds) {
  using Clock = std::chrono::steady_clock;
  if (rounds < 1 || rounds > 10000) throw std::invalid_argument("rounds out of range");
  Sequence cases{bend("turn", "hidden", hidden, Terrain::HIDDEN),
                 bend("turn", "low_ne", low_ne, Terrain::LOW_NE),
                 bend("turn", "bypass", {"Q", "Q", "ring+", "Q", "Q"}, Terrain::BYPASS)};
  for (size_t i = 0; i < cases.size(); ++i) cases[i].map.stamp = 500. + 3 * i;
  std::cout << "iter,variant,event,ms,cpu,action,id,eligible,roundtrips,blocked,timeouts,"
               "return_filter,status,verified,verify_ms,collect_ms,navigation_ms,navigated,m3_ms,m4_ms,m5_ms,time_limits,expansion_limits\n";
  std::cerr << "variant,event,from,to,pass,termination,expanded,checks,ms,cache_hits\n";
  auto elapsed = [](auto start) {
    return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
  };
  for (int i = 0; i <= rounds; ++i) for (int v = 0; v < 3; ++v) {
    const int k = (v + i) % 3;
    const auto label = k == 0 ? "T7" : (k == 1 ? "budget_only" : "runtime_params");
    History h;
    XYThetaExploration planner;
    ExecutionFailureMemory failures;
    for (auto& f : cases) {
      StepTrace trace;
      auto graph = f.graph;
      if (!i) graph.trace = &trace;
      if (k == 2) {
        auto& p = graph.planner;
        p.headings = 32;
        p.turn_angles = {kPi / 16., kPi / 8.};
        p.cell = .3;
        p.max_radius = 7.;
        p.max_expansions = 8000;
        p.max_search_seconds = .15;
        p.try_direct_connection = true;
        p.goal_radius = .35;
        graph.return_yaw_tolerance = .15;
      }
      auto score = f.score;
      score.strategy = Mode::DIRECTIONAL_XYTHETA;
      ExplorationSnapshot snap;
      snap.version = uint64_t(f.map.stamp);
      snap.map = std::make_shared<Map>(f.map);
      snap.visibility = f.vis;
      snap.gate = f.gate;
      planner.scoring = score;
      planner.graph = graph;
      planner.observation = f.obs;
      TurnViews views{f.candidates};
      auto t = Clock::now();
      auto candidates = tareExplorationCandidates(views, f.anchor, f.map, graph.planner, 305, 55, true);
      const double collect = elapsed(t);
      if (candidates.size() != f.candidates.size()) throw std::runtime_error("candidate collection");
      double ms, cpu, verification = 0, nav_ms = 0;
      int verified = -1, navigated = -1;
      GraphAuditMetrics metrics;
      NextStationDecision d;
      std::string reason;
      t = Clock::now();
      const auto t0 = std::clock();
      if (k == 0) {
        auto step = decideNextStationEndToEnd(f.anchor, f.yaws, candidates, f.map, f.occupied,
            f.vis, f.gate, snap.version, graph, f.obs, score, &h.scans, &h.commitment, f.map.stamp);
        cpu = (std::clock() - t0) * 1e3 / CLOCKS_PER_SEC;
        ms = 1000 * step.total_elapsed_seconds;
        const auto a = validate(f, policies[3], f.expected[3], step, h);
        if (!a.errors.empty()) throw std::runtime_error(f.event + ": " + a.errors.front());
        metrics = step.m3_graph.metrics();
        d = step.m5_decision;
        h.previous = d;
        reason = d.decision_reason;
      } else {
        const bool selected = planner.plan(&snap, f.anchor, candidates, f.map.stamp, {}, failures);
        ms = elapsed(t);
        cpu = (std::clock() - t0) * 1e3 / CLOCKS_PER_SEC;
        metrics = planner.metrics();
        d = planner.decision();
        reason = planner.reason();
        if (selected) {
          t = Clock::now();
          verified = planner.verify(&snap, f.anchor, 1.5, f.map.stamp, {}, failures,
              [&](Pose2 p, Pose2 q) { return evaluateMotionSupport(&f.map, f.gate, p, q) == Support::KNOWN; });
          verification = elapsed(t);
        } else verified = 0;
      }
      if (!i) for (const auto& s : trace.searches)
        std::cerr << label << ',' << f.event << ',' << s.from << ',' << s.to << ',' << s.pass
                  << ',' << terminationName(s.termination) << ',' << s.expanded << ',' << s.checks
                  << ',' << s.ms << ',' << s.hits << '\n';
      if (k != 0) {
        // A separate fresh planner. No change to selection history or M3 timings.
        XYThetaExploration nav;
        nav.graph = graph;
        nav.graph.trace = nullptr;
        const auto p = candidates.front().position;
        t = Clock::now();
        navigated = nav.plan(&snap, f.anchor, {}, f.map.stamp, {}, failures,
            [&] { return TareNavigation{true, {{p}}}; });
        nav_ms = elapsed(t);
      }
      std::cout << i << ',' << label << ',' << f.event << ',' << ms << ',' << cpu << ','
                << target(d) << ',' << d.selected_candidate_id << ',' << d.eligible_count << ','
                << metrics.round_trip_feasible_count << ',' << metrics.known_blocked_count << ','
                << metrics.search_timeout_count << ',' << metrics.filtered_by_return_check_count
                << ',' << reason << ',' << verified << ',' << verification << ',' << collect
                << ',' << nav_ms << ',' << navigated << ',' << trace.m3_ms << ',' << trace.m4_ms
                << ',' << trace.m5_ms << ',' << metrics.time_limit_count << ','
                << metrics.expansion_limit_count << '\n';
    }
  }
  return 0;
}

}  // namespace

int main(int argc, char** argv) try {
  std::ios::sync_with_stdio(false);
  if (argc == 3 && std::string(argv[1]) == "--turn-benchmark")
    return benchmarkTurn(std::stoi(argv[2]));
  std::string dump;
  bool piped = false;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--dump-json" && i + 1 < argc) dump = argv[++i];
    else if (arg == "--fixture-stdin") piped = true;
    else throw std::invalid_argument("usage: [--dump-json FILE] [--fixture-stdin]");
  }
  std::ifstream fixture;
  if (!piped) fixture.open("../../docs/fixes/fixtures/mixed_turn_stop.txt");
  auto snapshot = archived(piped ? std::cin : fixture);
  std::ostringstream json;
  json << std::boolalpha << std::setprecision(12)
       << "{\"schema\":1,\"fixture\":\"docs/fixes/fixtures/mixed_turn_stop.txt\","
          "\"lambda\":0.5,\"observation_s\":1.5,\"area_weight\":8,\"frames\":[\n";
  Replay replay{json};
  replay.sequence({bend("bend", "hidden", hidden, Terrain::HIDDEN),
                   bend("bend", "open", same("Q"), Terrain::OPEN)});
  replay.sequence({bend("cliff", "hidden", hidden, Terrain::HIDDEN),
                   bend("cliff", "cliff", same("A"), Terrain::CLIFF)});
  replay.sequence({bend("persistent", "hidden", {"A", "A", "B+", "B+", "B+"}, Terrain::HIDDEN),
                   bend("persistent", "still_hidden", same("A"), Terrain::HIDDEN)});
  replay.sequence({bend("turn", "hidden", hidden, Terrain::HIDDEN),
                   bend("turn", "low_ne", low_ne, Terrain::LOW_NE),
                   bend("turn", "bypass", {"Q", "Q", "ring+", "Q", "Q"}, Terrain::BYPASS)});
  replay.sequence(corridor("reverse", "opposite_yaw", {"V", "none", "none", "none", "none"}));
  replay.sequence(corridor("detour", "island", same("V")));
  replay.sequence(corridor("cut", "sealed", same("none")));
  replay.sequence(corridor("empty", "empty", same("none")));
  replay.sequence(corridor("budget", "two_expansions", same("none")));
  replay.sequence({snapshot});
  json << "\n],\"decisions\":" << replay.rows << ",\"failures\":" << replay.failures << "}\n";
  if (!dump.empty()) {
    std::ofstream os(dump);
    os.exceptions(std::ios::badbit | std::ios::failbit);
    os << json.str();
    os.close();
  }
  const bool ok = replay.frames == 20 && replay.rows == 100 && replay.failures == 0;
  std::cout << (ok ? "PASS" : "FAIL") << ": frames=" << replay.frames
            << " decisions=" << replay.rows << " failures=" << replay.failures << '\n';
  return ok ? 0 : 1;
} catch (const std::exception& e) {
  std::cerr << "T7: " << e.what() << '\n';
  return 2;
}
