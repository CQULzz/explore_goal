#include "ht_cost/xytheta_integration.h"
#include <iostream>
#include <numeric>
#include <stdexcept>

using namespace ht_cost_ns;

namespace {
int checks = 0;
void check(bool ok, const std::string& message) {
  ++checks;
  if (!ok) throw std::runtime_error(message);
}

// Only the M1/M2 inputs and M6 output are stubs. Selection, latest-frame
// verification, collision handling and prefix extraction use the ROS code.
struct Views {
  std::vector<int> ids{0, 1, 2, 3, 4, 5};
  std::vector<Point> points{{1.6, 0, 0.75}, {3.9, 0, 0.75}, {2.1, 0, 0},
                            {1, 0, 0}, {20, 0, 0}, {0, 0, 0}};
  std::vector<std::vector<int>> surface{{0, 0, 1, -1, 100}, {}, {}, {}, {}, {}};
  std::vector<std::vector<int>> frontier{{0, 1, 1, 5}, {0, 2, 3}, {}, {}, {}, {}};
  Views() {
    surface[1].resize(100);
    std::iota(surface[1].begin(), surface[1].end(), 0);
  }
  const auto& GetViewPointCandidateIndices() const { return ids; }
  bool InRange(int id) const { return id >= 0 && id < static_cast<int>(points.size()); }
  bool ViewPointVisited(int id) const { return id == 2; }
  bool ViewPointInExploringCell(int id) const { return id != 3; }
  Point GetViewPointPosition(int id) const { return points.at(id); }
  const auto& GetViewPointCoveredPointList(int id) const { return surface.at(id); }
  const auto& GetViewPointCoveredFrontierPointList(int id) const { return frontier.at(id); }
};

ExplorationSnapshot corridor(uint64_t version, bool gap, double wall = 100., double gap_x = 2.6) {
  ExplorationSnapshot frame;
  frame.version = version;
  auto m = std::make_shared<Map>();
  m->rows = 120;
  m->cols = 60;
  m->resolution = 0.1;
  m->stamp = static_cast<double>(version);
  const size_t n = m->rows * m->cols;
  m->valid.assign(n, 1);
  m->physical_valid.assign(n, 1);
  for (auto& ch : m->probabilities) ch.assign(n, 0.92f);
  std::vector<unsigned char> occupied(n);
  for (int i = 0; i < m->rows * m->cols; ++i) {
    double x = 0., y = 0.;
    cellCenterWorld(*m, i / m->cols, i % m->cols, x, y);
    occupied[i] = std::abs(y) > 0.7 || std::abs(x - wall) < 0.1;
    if (gap && std::abs(x - gap_x) < .2 && !occupied[i]) {
      m->physical_valid[i] = m->valid[i] = 0;
      for (auto& ch : m->probabilities) ch[i] = std::numeric_limits<float>::quiet_NaN();
    }
  }
  frame.gate.footprint_radius = 0.2;
  prepareMapFootprints(*m, occupied, frame.gate.footprint_radius);
  frame.visibility = KnownVisibilityMap::fromHtMap(*m, occupied);
  frame.map = std::move(m);
  return frame;
}

void run() {
  auto initial = corridor(1, true);
  auto clear = corridor(2, false);
  XYThetaExploration planner;
  planner.observation.max_ring_samples_per_cluster = 0; // isolate Tier-1
  const Pose2 robot{};
  ExecutionFailureMemory failures;
  Views views;
  auto candidates = tareExplorationCandidates(views, robot, *initial.map,
                                              planner.graph.planner, 100, 4, true);
  check(candidates.size() == 2, "visited, non-exploring, out-of-window and reached filtered");
  check(m4_detail::effectiveCandidateDirectGain(candidates[0]) == 4, "independent point namespaces");
  check(m4_detail::effectiveCandidateDirectGain(tareExplorationCandidates(
      views, robot, *initial.map, planner.graph.planner, 100, 4, false)[0]) == 2, "frontiers off");

  {
    using Clock = std::chrono::steady_clock;
    using Seconds = std::chrono::duration<double>;
    auto cfg = planner.graph;
    cfg.planner.max_search_seconds = 10;
    cfg.deadline = Clock::now() + Seconds(4);
    const auto early = cfg.share(4);
    const auto later = cfg.share(2);
    check(early < later && later < cfg.deadline && cfg.share(1) == cfg.deadline,
          "unused time transferred to remaining candidates");
    const auto left = cfg.queryConfig().max_search_seconds;
    check(left > 0 && left <= 4., "chrono conversion preserves seconds");
    cfg.planner.max_search_seconds = .15;
    check(cfg.queryConfig().max_search_seconds <= .15, "per-query cap remains in effect");

    StepTrace trace;
    cfg.trace = &trace;
    XYThetaSparseGraph graph;
    // Deliberately put an occluded Q before the reachable B.
    graph.evaluateCandidatesFromAnchor(robot, {0.}, {candidates[1], candidates[0]},
        initial.map.get(), initial.gate, 1, cfg);
    check(graph.audits().at(0).viewpoint_id == 1 && graph.audits()[0].resolvable_for_m4 &&
          graph.audits().at(1).viewpoint_id == 0 && graph.audits()[1].round_trip_feasible,
          "deferred probe preserves audit order and occlusion evidence");
    bool returned = false, diagnosed = false;
    for (const auto& s : trace.searches) {
      if (s.from == 0 && s.to == -1 && s.termination == XYThetaTermination::REACHED) returned = true;
      if (s.to == 1 && std::string(s.pass) == "window") {
        check(returned, "B return must precede the first diagnostic query");
        diagnosed = true;
      }
    }
    check(diagnosed, "window diagnostic still executed");
    cfg.deadline = Clock::now() - Seconds(1);
    graph.evaluateCandidatesFromAnchor(robot, {0.}, candidates, initial.map.get(), initial.gate, 1, cfg);
    check(graph.metrics().time_limit_count == 2 && graph.metrics().known_blocked_count == 0 &&
          graph.metrics().round_trip_feasible_count == 0, "past deadline has no obstruction proof");
    cfg.deadline = Clock::now() + Seconds(2);
    auto interrupted = graph.buildAndVerifyEdge(0, 1, robot, candidates[0].position, {}, .3,
        clear.map.get(), clear.gate, 2, cfg, [&](Pose2, double) {
          cfg.deadline = Clock::now() - Seconds(1);
          return true;
        });
    check(interrupted.status == EdgeStatus::SEARCH_TIMEOUT && interrupted.trajectory.empty(),
          "expiry inside a callback must not certify blockage");
    cfg.deadline = Clock::now() + Seconds(2);
    cfg.planner.try_direct_connection = false;
    cfg.planner.max_expansions = 1;
    graph.evaluateCandidatesFromAnchor(robot, {0.}, candidates, clear.map.get(), clear.gate, 2, cfg);
    check(graph.metrics().expansion_limit_count == 2 && graph.metrics().time_limit_count == 0 &&
          graph.metrics().search_timeout_count == 2, "expansion and time limits remain distinct");
  }

  auto select = [&](const ExplorationSnapshot& frame) {
    return planner.plan(&frame, robot, candidates, frame.map->stamp, {}, failures);
  };
  auto allow = [](Pose2, Pose2) { return true; };
  auto verify = [&](const ExplorationSnapshot& frame, double length) {
    return planner.verify(&frame, robot, length, frame.map->stamp, {}, failures, allow);
  };
  check(select(initial), "real M3-M5 pipeline: " + planner.reason());
  const auto& d = planner.decision();
  check(d.selected_candidate_id == 0 && d.selected_kind == DecisionCandidateKind::SUPPLEMENT_VIEWPOINT,
        "near B selected from hidden Q");
  check(d.candidate_records[0].direct_gain_g == 4 && d.candidate_records[0].unlocked_gain_n == 100,
        "deduplicate and deduct surface/frontier overlaps");
  check(planner.metrics().filtered_by_return_check_count == 0 &&
        planner.metrics().round_trip_feasible_count == 1, "reversible count");
  check(planner.prefix().empty(), "selection alone does not issue");
  check(verify(initial, 2.0), "verified short B");
  check(d.selected_target_position.x == 1.6 && planner.prefix().back().x == 1.6,
        "no short-path discard or extension");
  check(d.selected_return_trajectory.front().x == d.selected_arrival_pose.x, "actual return origin");
  std::cout << "B_x=" << d.selected_target_position.x << " G=" << d.candidate_records[0].direct_gain_g
            << " N=" << d.candidate_records[0].unlocked_gain_n
            << " filtered_by_return_check_count=" << planner.metrics().filtered_by_return_check_count << "\n";
  auto blocked = corridor(3, true, 0.9);
  check(!verify(blocked, 2.0) && planner.reason() == "PREFIX_HT_BLOCKED", "heartbeat invalidates");
  check(planner.prefix().empty() && !d.has_target && !verify(clear, 2.0), "no stale command recovery");

  // A new planning call must not undo a newer veto, even with a larger receipt ID.
  auto replay = clear;
  replay.version = 4;
  check(!planner.plan(&replay, robot, candidates, 3.1, {}, failures) &&
        planner.reason() == "XYTHETA_MAP_STALE_OR_REWOUND" && planner.prefix().empty(),
        "replan after a newer obstacle rejects delayed map");
  auto recovered = corridor(5, false);
  check(select(recovered) && verify(recovered, 1.), "replan on newer observation");
  auto older_version = recovered;
  older_version.version = 3;
  check(!select(older_version), "receipt version cannot rewind");
  // Each independent fixture below starts its own sensor timeline.
  auto restart = [&] {
    planner = XYThetaExploration{};
    planner.observation.max_ring_samples_per_cluster = 0;
  };
  restart();
  // Prefix stays safe but the retreat from the far target no longer exists.
  check(select(clear) && d.selected_candidate_id == 1, "confirmed Q");
  check(verify(clear, 1.0) && planner.prefix().back().x <= 1.051 && d.selected_target_position.x == 3.9,
        "short command, unmodified far goal");
  auto cut = corridor(4, false, 2.5);
  check(!verify(cut, 1.0) && planner.reason() == "OLD_RETURN_INVALIDATED_NO_REPLACEMENT",
        "safe prefix cannot bypass missing retreat");
  check(planner.prefix().empty(), "return failure revokes prefix");
  restart();
  check(select(clear) && !verify(initial, 1.0), "map rewind");
  auto newest = corridor(6, false);
  auto delayed = corridor(5, false);
  delayed.version = 7;
  check(select(clear) && verify(newest, 1.0) && !verify(delayed, 1.0) &&
        planner.reason() == "XYTHETA_MAP_STALE_OR_REWOUND", "delayed heartbeat frame");
  restart();
  check(select(clear) && !planner.verify(&clear, {1.8, 0, 0}, 1., 2., {}, failures, allow) &&
        planner.reason() == "XYTHETA_PATH_DRIFT", "heartbeat cannot renew a departed path");
  check(select(clear) && !planner.verify(&clear, robot, 1.0, 2., {}, failures,
        [](Pose2 a, Pose2 b) { return b.x >= a.x; }), "live gate also checks retreat");
  check(select(clear), "reselect");
  failures.add({0.3, 0, 0}, {0.35, 0, 0}, 2.);
  check(!verify(clear, 1.) && planner.reason() == "PREFIX_FAILURE_MEMORY_BLOCKED", "follower rejection");
  failures = {};
  check(select(clear) && !planner.verify(&clear, robot, 1., 2.,
        [](Pose2 p, double) { return p.x > 0.5; }, failures, allow), "geometry veto");

  restart();
  auto missing = initial;
  missing.gate.ready = false;
  check(!select(missing) && !d.has_target, "stale map");
  missing = initial;
  missing.gate.startup_prior.initialize({2.6, 0, 0}, 1.);
  missing.gate.startup_prior.assume_traversable = true;
  check(!planner.plan(&missing, {2.6, 0, 0}, candidates, 1., {}, failures), "no StartupPrior anchor");
  missing = initial;
  size_t center_index, edge_index;
  int channel;
  check(missing.map->cellAndChannel(0, 0, 0, center_index, channel) &&
        missing.map->cellAndChannel(.19, 0, 0, edge_index, channel), "anchor indices");
  missing.visibility.observed_ground[center_index] = 0;
  check(!missing.measured(robot) && !select(missing), "physical support alone is not measured");
  missing = initial;
  missing.visibility.observed_ground[edge_index] = 0;
  check(!missing.measured(robot) && !select(missing), "raw ground absent at footprint edge");
  missing = initial;
  missing.visibility.known_elevation_m[edge_index] = NAN;
  check(!select(missing), "nonfinite ground is not measured");
  missing = initial;
  missing.unmeasured_footprint.assign(missing.map->valid.size(), 1);
  check(!select(missing), "interpolated footprint cannot be an anchor");
  check(!planner.plan(&clear, robot, {}, 2., {}, failures) &&
        planner.reason() == "XYTHETA_NO_LOCAL_CANDIDATES", "empty pool");
  check(planner.prefix().empty() && !verify(clear, 2.), "no permission without a plan");
  restart();
  check(select(initial) && verify(initial, 2.), "issue B before promotion");
  const Pose2 at_b = d.selected_arrival_pose;
  const auto from_b = tareExplorationCandidates(views, at_b, *clear.map,
                                                planner.graph.planner, 100, 4, true);
  check(planner.plan(&clear, at_b, from_b, 2., {}, failures) && d.selected_candidate_id == 1 &&
        d.selected_outbound_trajectory.front().x == at_b.x &&
        std::abs(d.selected_return_trajectory.back().x - at_b.x) < 0.35,
        "measured B becomes the next retreat anchor");
  check(planner.verify(&clear, at_b, 1., 2., {}, failures, allow) &&
        planner.prefix().back().x > at_b.x, "drive toward Q without backtracking to P");
  planner.cycle_seconds = 1e-12;
  check(!select(clear) && planner.reason() == "XYTHETA_CYCLE_TIMEOUT", "bounded search");
  std::cout << "prefix_blocked=held retreat_cut=held empty_pool=held timeout=held\n";

  restart();
  planner.observation.max_ring_samples_per_cluster = 2;
  for (uint64_t i = 9; i <= 11; ++i) {
    const auto near_gap = corridor(i, true, 100., 2.2);
    check(select(near_gap) && verify(near_gap, 1.5) &&
          d.selected_outbound_trajectory.size() > 1 &&
          std::hypot(d.selected_arrival_pose.x, d.selected_arrival_pose.y) > 0.,
          "gap at 2.2 m must not repeatedly select P");
  }
  M5CandidateInput stationary;
  stationary.candidate_id = 1;
  stationary.outbound_feasible = stationary.round_trip_feasible = true;
  stationary.outbound_seconds = stationary.return_seconds = .4;
  stationary.direct_gain_g = 10.;
  stationary.require_trajectories = true;
  stationary.verified_outbound_trajectory = stationary.verified_return_trajectory = {robot};
  check(!selectNextStation({stationary}, {}).has_target, "singleton is not executable");
  stationary.verified_outbound_trajectory.push_back(robot);
  check(!selectNextStation({stationary}, {}).has_target, "repeated pose is not a motion");
  stationary.verified_outbound_trajectory.back().yaw = .4;
  stationary.verified_return_trajectory = {{0, 0, .4}, robot};
  check(selectNextStation({stationary}, {}).has_target, "retain real in-place turns");

  restart();
  auto diagonal = clear;
  auto directional = std::make_shared<Map>(*clear.map);
  for (auto& p : directional->probabilities[1]) p = .1f;
  diagonal.map = directional;
  const Pose2 north{0, 0, kPi / 2};
  check(select(diagonal) && evaluateMotionSupport(diagonal.map.get(), diagonal.gate, north, north)
        == Support::KNOWN, "supported north-facing robot");
  check(!planner.verify(&diagonal, north, 1., 2., {}, failures, allow) &&
        planner.reason() == "PREFIX_HT_BLOCKED", "reject blocked yaw on actual join");
  restart();
  check(select(clear) && verify(clear, 1.), "issued prefix");
  const auto end = planner.prefix().back();
  for (double x : {.4, .7}) {
    Pose2 actual{x, .01, 0};
    check(planner.verify(&clear, actual, 2., 2., {}, failures, allow) &&
          planner.prefix().front().x == x && planner.prefix().front().y == .01 &&
          planner.prefix()[1].x > x && planner.prefix().back().x == end.x,
          "progress trims executed samples without extending issue endpoint");
  }
  check(!planner.verify(&clear, robot, 1., 2., {}, failures, allow) &&
        planner.reason() == "XYTHETA_PATH_DRIFT", "no jump to consumed path");
  restart();
  check(select(clear) && !planner.verify(&clear, {.28, .21, 0}, 1., 2.,
        [](Pose2 p, double) { return p.y > .07 && p.y < .17; }, failures, allow),
        "collision inside actual joining segment");

  {
    const double yaw = .35;
    auto target = candidates.at(0);
    target.position = {1.4 * std::cos(yaw), 1.4 * std::sin(yaw), 0};
    SparseGraphConfig cfg;
    cfg.heading_reserve_margin = .10;
    XYThetaSparseGraph cached;
    cached.evaluateCandidatesFromAnchor({0, 0, yaw}, {yaw}, {target},
                                        clear.map.get(), clear.gate, 2, cfg);
    check(cached.audits()[0].round_trip_feasible, "initial angular reserve");
    const auto changes = cached.revalidateOnMapUpdate(
        clear.map.get(), diagonal.map.get(), diagonal.gate, 3, cfg);
    check(!changes.empty() && !cached.audits()[0].round_trip_feasible,
          "adjacent heading alone invalidates cached motion");
    cached.revalidateOnMapUpdate(diagonal.map.get(), clear.map.get(), clear.gate, 4, cfg);
    check(cached.audits()[0].round_trip_feasible, "restored margin permits the edge again");
  }

  {
    SparseGraphConfig cfg;
    cfg.planner.max_radius = 2.25;
    const std::vector<Pose2> transit{{2., 0, 0}};
    XYThetaSparseGraph cached, fresh;
    cached.evaluateCandidatesFromAnchor(robot, {0.}, {candidates[1]}, initial.map.get(),
                                       initial.gate, 1, cfg, {}, nullptr, 0., transit);
    check(cached.audits()[0].resolvable_for_m4, "second hop deferred");
    cached.revalidateOnMapUpdate(initial.map.get(), clear.map.get(), clear.gate, 2, cfg);
    fresh.evaluateCandidatesFromAnchor(robot, {0.}, {candidates[1]}, clear.map.get(),
                                      clear.gate, 2, cfg, {}, nullptr, 0., transit);
    const auto& audit = cached.audits()[0];
    check(fresh.audits()[0].round_trip_feasible && audit.round_trip_feasible &&
          audit.summary_reason == fresh.audits()[0].summary_reason,
          "recovered multi-hop must match fresh graph");
    const auto& out = cached.edges()[audit.outbound_edge_id];
    const auto& back = cached.edges()[audit.return_edge_id];
    check(out.end_pose.x == back.start_pose.x && out.end_pose.y == back.start_pose.y &&
          out.end_pose.yaw == back.start_pose.yaw &&
          std::hypot(back.end_pose.x, back.end_pose.y) <= cfg.return_pos_radius,
          "return from actual two-hop arrival");
    cached.revalidateOnMapUpdate(clear.map.get(), blocked.map.get(), blocked.gate, 3, cfg);
    check(!cached.audits()[0].round_trip_feasible, "closed first hop invalidates combined route");
  }

  for (double nonfinite : {std::numeric_limits<double>::quiet_NaN(),
                           std::numeric_limits<double>::infinity(),
                           -std::numeric_limits<double>::infinity()}) {
    for (auto member : {&M5CandidateInput::gain_resolution_m,
                        &M5CandidateInput::unlocked_gain_resolution_m,
                        &M5CandidateInput::observation_seconds_override}) {
      auto malformed = stationary;
      malformed.*member = nonfinite;
      const auto rejected = selectNextStation({malformed}, {});
      check(!rejected.has_target && rejected.rejected_count == 1,
            "nonfinite metadata cannot inherit defaults");
    }
  }
  auto inherited = stationary;
  inherited.gain_resolution_m = -1.;
  inherited.unlocked_gain_resolution_m = 0.;
  inherited.observation_seconds_override = -1.;
  check(selectNextStation({inherited}, {}).has_target, "finite inheritance sentinel");

  // S9. Exercise the shared planner without invoking the ROS publishers.
  {
    restart();
    std::vector<int> delegated;
    auto remote = views;
    remote.ids = {4};
    remote.frontier[4] = {-1, 4, 1};
    const auto nearby = tareExplorationCandidates(remote, robot, *clear.map,
        planner.graph.planner, 0, 4, true, &delegated);
    check(nearby.empty() && delegated == std::vector<int>{4},
          "local TARE delegation survives HT window clipping");
    remote.frontier[4] = {4};
    tareExplorationCandidates(remote, robot, *clear.map, planner.graph.planner, 0, 4, true, &delegated);
    check(delegated.empty(), "stale coverage indices cannot create a remote task");

    int requests = 0;
    auto ahead = [&] {
      ++requests;
      return TareNavigation{true, {{{0, 0, .75}, {20, 0, .75}}}};
    };
    check(planner.plan(&initial, robot, candidates, 1., {}, failures, ahead) &&
          d.selected_kind == DecisionCandidateKind::SUPPLEMENT_VIEWPOINT && requests == 0,
          "near B before navigation");
    check(planner.plan(&clear, robot, candidates, 2., {}, failures, ahead) &&
          d.selected_kind == DecisionCandidateKind::ORDINARY_VIEWPOINT && requests == 0,
          "direct A before navigation");
    check(planner.plan(&clear, robot, {}, 2., {}, failures, ahead) &&
          d.selected_kind == DecisionCandidateKind::TARE_NAVIGATION &&
          d.selected_target_position.x > 2. && d.selected_target_position.x < 6. &&
          d.selected_score == 0. && !d.selected_return_trajectory.empty() &&
          planner.prefix().empty() && verify(clear, 1.5), "long corridor, zero-gain verified prefix");
    check(!verify(blocked, 1.5) && !d.has_target, "sealed corridor revokes navigation");
    restart();
    CandidateInput spent;
    spent.viewpoint_id = 45;
    spent.position = {1.5, 0., 0.};
    check(planner.plan(&clear, robot, {spent}, 2., {}, failures, ahead) &&
          d.selected_kind == DecisionCandidateKind::TARE_NAVIGATION,
          "zero remaining local gain permits navigation");
    auto rooms = corridor(3, false);
    auto map = std::make_shared<Map>(*rooms.map);
    auto walls = rooms.visibility.known_obstacle;
    for (int i = 0; i < map->rows * map->cols; ++i) {
      double x = 0., y = 0.;
      cellCenterWorld(*map, i / map->cols, i % map->cols, x, y);
      walls[i] = std::abs(x - 1.5) < .1 && std::abs(y) > .55;
    }
    prepareMapFootprints(*map, walls, rooms.gate.footprint_radius);
    rooms.visibility = KnownVisibilityMap::fromHtMap(*map, walls);
    rooms.map = map;
    check(planner.plan(&rooms, robot, {}, 3., {}, failures, ahead) &&
          verify(rooms, 2.) && planner.prefix().back().x > 1.6,
          "two rooms joined by a known doorway");
    auto gully = corridor(4, false, 1.);
    auto backtrack = [] { return TareNavigation{true, {{{-2., 0., 0.}, {-14., 0., 0.}}}}; };
    check(planner.plan(&gully, robot, {}, 4., {}, failures, backtrack) &&
          d.selected_target_position.x < 0. && verify(gully, 1.5) &&
          planner.prefix().back().x < 0., "dead-end gully follows route back out");
    check(!planner.plan(&gully, robot, {}, 4., {}, failures, ahead) &&
          !d.has_target && planner.prefix().empty(), "cannot authorize sealed route");
    check(!planner.plan(&gully, robot, {}, 4., {}, failures,
                        [] { return TareNavigation{true, {}}; }) &&
          planner.reason() == "XYTHETA_TARE_ROUTE_UNAVAILABLE", "disconnected is pending");
    const int prior = requests;
    auto stale = gully;
    stale.gate.ready = false;
    check(!planner.plan(&stale, robot, {}, 4., {}, failures, ahead) && requests == prior,
          "map fault cannot trigger fallback");
    planner.cycle_seconds = 1e-12;
    check(!planner.plan(&gully, robot, {}, 4., {}, failures, ahead) &&
          planner.reason() == "XYTHETA_CYCLE_TIMEOUT", "same deadline applies to navigation");
    std::cout << "tare_route two_rooms corridor gully delegated sealed A_B_priority timeout ok\n";
  }

  // T8 simulation arms share the same real M3 gates and short-path verifier.
  for (auto name : {"ROUND_TRIP_ONLY", "AREA_SUPPLEMENT", "DIRECTIONAL_XYTHETA"}) {
    planner = XYThetaExploration{};
    planner.scoring.strategy = executionStrategy(name);
    planner.scoring.area_proxy_gain_per_missing_cell = 8.;
    planner.observation.max_ring_samples_per_cluster = 0;
    check(select(initial) && d.strategy == planner.scoring.strategy, "configured arm");
    const bool plain = d.strategy == ExplorationStrategyMode::ROUND_TRIP_ONLY;
    check((d.selected_kind == DecisionCandidateKind::ORDINARY_VIEWPOINT) == plain,
          "only the return-only arm skips M4");
    const double gain = d.candidate_records.front().unlocked_gain_n;
    check(plain ? gain == 0 : (d.strategy == ExplorationStrategyMode::AREA_SUPPLEMENT
          ? gain > 0 && gain != 100 : gain == 100), "strategy-specific gain");
    check(!d.selected_return_trajectory.empty() && verify(initial, 2.), "return and prefix");
    check(!verify(blocked, 2.) && planner.prefix().empty(), "same obstacle veto");
    std::cout << "arm=" << name << " N=" << gain << " obstacle=held\n";
  }
  for (auto name : {"BASELINE_OUTBOUND_ONLY", "MAX_DIRECTION", "", "typo"}) {
    bool rejected = false;
    try { executionStrategy(name); } catch (const std::invalid_argument&) { rejected = true; }
    check(rejected, "invalid or offline-only strategy rejected");
  }
  restart();
  planner.scoring.strategy = ExplorationStrategyMode::BASELINE_OUTBOUND_ONLY;
  check(!select(initial) && planner.reason() == "XYTHETA_INVALID_EXECUTION_POLICY", "no proxy");
  planner.scoring.strategy = ExplorationStrategyMode::AREA_SUPPLEMENT;
  planner.observation.unlock.max_direction_score_ablation = true;
  check(!select(initial) && planner.reason() == "XYTHETA_INVALID_EXECUTION_POLICY", "no ablation");
}
}  // namespace

int main() {
  try {
    run();
    std::cout << "PASS: " << checks << " XYtheta integration checks\n";
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "FAIL #" << checks << " " << e.what() << "\n";
    return 1;
  }
}
