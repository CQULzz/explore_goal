#include "ht_cost/ht_motion_diagnostics.h"
#include <cmath>
#include <fstream>
#include <iostream>
#include <random>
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

Map makeUniformMap(int rows,
                   int cols,
                   double res,
                   float default_prob = 0.9f,
                   double center_x = 0.0,
                   double center_y = 0.0,
                   double yaw = 0.0,
                   double heading_offset = 0.0) {
  Map m;
  m.rows = rows;
  m.cols = cols;
  m.resolution = res;
  m.center_x = center_x;
  m.center_y = center_y;
  m.yaw = yaw;
  m.heading_offset = heading_offset;
  m.stamp = 100.0;
  const size_t n = static_cast<size_t>(rows) * static_cast<size_t>(cols);
  m.valid.assign(n, 1);
  m.physical_valid.assign(n, 1);
  for (int k = 0; k < 8; ++k) {
    m.probabilities[k].assign(n, default_prob);
  }
  return m;
}

// Independent dilation oracle. Stamp each nonzero source pixel onto the
// destination, including the constant-one exterior of the unknown mask.
void testFootprintMasks(std::ostream* dump) {
  int comparisons = 0;
  if (dump) *dump << "[\n";
  for (double res : {0.04, 0.1, 0.25}) {
    for (bool configuration : {false, true}) {
      Map m = makeUniformMap(41, 53, res);
      std::vector<unsigned char> occupied(m.valid.size());
      occupied[0] = occupied[21 * m.cols + 9] = 1;
      m.physical_valid[20 * m.cols + 29] = 0;
      m.valid[4 * m.cols + 37] = 0;
      for (int k = 0; k < 8; ++k) {
        m.probabilities[k][(6 + k * 4) * m.cols + 18 + k] = 0.49f;
        m.probabilities[k][4 * m.cols + 37] = 0.1f;  // invalid score ignored
        m.probabilities[k][20 * m.cols + 37] = 0.5f; // inclusive threshold
      }
      prepareMapFootprints(m, occupied, 0.6, 0.5, configuration);
      const int radius = static_cast<int>(std::ceil(0.6 / res)) + 1;
      for (int layer = -1; layer < 8; ++layer) {
        std::vector<unsigned char> expected(m.valid.size());
        std::string sources(m.valid.size(), '0');
        for (int r = -radius; r < m.rows + radius; ++r) {
          for (int c = -radius; c < m.cols + radius; ++c) {
            const bool outside = r < 0 || r >= m.rows || c < 0 || c >= m.cols;
            const int i = r * m.cols + c;
            const bool source = layer < 0 ? (outside || !m.physical_valid[i])
                : !outside && (configuration ? occupied[i] :
                                  (m.valid[i] && m.probabilities[layer][i] < 0.5f));
            if (!source) continue;
            if (!outside) sources[i] = '1';
            for (int y = std::max(0, r - radius); y <= std::min(m.rows - 1, r + radius); ++y)
              for (int x = std::max(0, c - radius); x <= std::min(m.cols - 1, c + radius); ++x)
                if (std::hypot((y - r) * res, (x - c) * res) <= 0.6 + std::sqrt(2.) * res)
                  expected[y * m.cols + x] = 1;
          }
        }
        const auto& mask = layer < 0 ? m.unknown_footprint : m.blocked_footprint[layer];
        check(expected == mask, "dilated mask differs from source-pixel oracle");
        if (dump) {
          if (comparisons) *dump << ",\n";
          *dump << "{\"rows\":" << m.rows << ",\"cols\":" << m.cols
                << ",\"resolution\":" << res << ",\"radius\":0.6,\"configuration\":"
                << configuration << ",\"layer\":" << layer << ",\"source\":\"" << sources
                << "\",\"actual\":\"";
          for (auto pixel : mask) *dump << static_cast<int>(pixel);
          *dump << "\"}";
        }
        comparisons += static_cast<int>(expected.size());
      }
    }
  }
  if (dump) *dump << "\n]\n";
  std::cout << "footprint_cells=" << comparisons << " mismatches=0\n";
}

void testSeededMotionParity() {
  std::mt19937 rng(20261212);
  auto sample = [&]() { return 2.0 * rng() / rng.max() - 1.0; };
  int comparisons = 0;
  for (bool configuration : {false, true}) {
    for (double yaw : {-0.53, 0.37}) {
      for (double offset : {-0.23, 0.18}) {
        Map m = makeUniformMap(63, 71, 0.1, 0.91f, 0.3, -0.7, yaw, offset);
        m.channel_order = {{3, 0, 5, 1, 6, 4, 7, 2}};
        std::vector<unsigned char> occupied(m.valid.size());
        for (int k = 0; k < 8; ++k) {
          const int i = (11 + 5 * k) * m.cols + 21 + k;
          m.probabilities[k][i] = 0.2f;
          m.valid[i + 12] = m.physical_valid[i + 12] = 0;
          occupied[i + 25] = 1;
        }
        HtGateParams p;
        p.configuration_scores = configuration;
        prepareMapFootprints(m, occupied, p.footprint_radius, p.min_probability, configuration);
        for (int j = 0; j < 512; ++j) {
          p.require_reversible_motion = j % 2;
          p.geometric_fallback = (j / 2) % 2;
          p.fallback_exhausted = (j / 4) % 2;
          p.startup_prior = {};
          if (j % 3) {
            p.startup_prior.initialize({m.center_x, m.center_y, 0}, 100);
            p.startup_prior.assume_traversable = j % 3 == 1;
          }
          Pose2 a{m.center_x + 3 * sample(), m.center_y + 3 * sample(), kPi * sample()};
          Pose2 b{a.x + sample(), a.y + sample(), a.yaw + kPi * sample()};
          if (j < 32) {
            const double cut = yaw + offset + (j % 8 + 0.5) * kPi / 4;
            a.yaw = cut - 1e-7;
            b.yaw = cut + 1e-7;
            if (j >= 16) std::swap(a, b);
          }
          const auto s = evaluateMotionSupport(&m, p, a, b);
          const auto d = diagnoseMotionSupport(&m, p, a, b);
          SupportDiagnosis minimal;
          const auto probe = detail::motionSupportCore<false>(&m, p, a, b, &minimal);
          check(probe == s && minimal.outside_window == d.outside_window &&
                minimal.missing_footprint_cells.empty() && minimal.traversed_cells.empty(),
                "probe preserves support and window without collecting evidence");
          check(d.raw_support == s && d.permitted == p.permits(s), "seeded motion parity");
          check(!d.resolvableByObservation() ||
                (s == Support::UNKNOWN && d.primary_missing_kind == MissingSupportKind::TRUE_OCCLUSION &&
                 !d.outside_window && !d.isKnownBlocked()), "only real occlusions go to M4");
          for (const auto& cell : d.missing_footprint_cells) {
            size_t i = 0;
            int channel = -1;
            if (!m.cellAndChannel(cell.x, cell.y, a.yaw, i, channel) ||
                i != static_cast<size_t>(cell.row * m.cols + cell.col) || m.physical_valid[i])
              throw std::runtime_error("rotated missing cell does not map back to its source");
          }
          ++comparisons;
        }
      }
    }
  }
  std::cout << "seed=20261212 motion_cases=" << comparisons << " mismatches=0\n";
}

void testInvalidInputsAndPriority() {
  Map m = makeUniformMap(51, 51, 0.1);
  HtGateParams p;
  const Pose2 a{};
  auto fault = [&](const Map* map, Pose2 b) {
    const auto d = diagnoseMotionSupport(map, p, a, b);
    check(d.raw_support == Support::FAULT && d.map_fault && !d.permitted &&
          !d.resolvableByObservation() && d.fault_reason != "HT_MAP_FRESH");
  };
  fault(nullptr, a);
  fault(&m, a);  // no prepared masks
  p.configuration_scores = false;
  m.probabilities[0][25 * m.cols + 28] = 0.21f;
  prepareMapFootprints(m, {}, 0.6, 0.5, false);
  const auto low = diagnoseMotionSupport(&m, p, a, a);
  check(low.blocked_heading_score && !low.blocked_obstacle &&
        std::abs(low.first_blocked_score - 0.21) < 1e-6, "off-centre point score");
  fault(&m, {NAN, 0, 0});
  fault(&m, {0, 0, INFINITY});
  check(diagnoseTrajectorySupport(&m, p, {}).raw_support == Support::FAULT);
  m.blocked_footprint[5].pop_back();
  fault(&m, a);
  m.probabilities[5].pop_back();
  bool rejected = false;
  try { prepareMapFootprints(m, {}, 0.6, 0.5, false); }
  catch (const std::invalid_argument&) { rejected = true; }
  check(rejected, "short point layer must be rejected before indexing");
}

void testEquivalenceAndSweepSemantics() {
  // Rotated map with non-zero heading_offset and permuted channel_order.
  Map m = makeUniformMap(120, 120, 0.1, 0.88f, 1.5, -0.8, 0.31, -kPi / 8.0);
  m.channel_order = {{2, 3, 4, 5, 6, 7, 0, 1}};
  std::vector<unsigned char> occupied(static_cast<size_t>(m.rows * m.cols), 0);

  // Place one physical obstacle and one unobserved pocket away from center.
  occupied[30 * m.cols + 35] = 1;
  m.physical_valid[85 * m.cols + 80] = 0;
  m.valid[85 * m.cols + 80] = 0;

  // Block exactly one directional channel across the center patch so any turn
  // sweeping through that channel must be caught.
  const int blocked_logical_bin = 1;
  const int blocked_channel = m.channel_order[blocked_logical_bin];
  for (int r = 52; r <= 68; ++r) {
    for (int c = 52; c <= 68; ++c) {
      m.probabilities[blocked_channel][static_cast<size_t>(r) * m.cols + c] = 0.18f;
    }
  }

  HtGateParams cfg;
  cfg.configuration_scores = true;
  cfg.min_probability = 0.5;
  cfg.footprint_radius = 0.6;
  prepareMapFootprints(m, occupied, cfg.footprint_radius, cfg.min_probability, true);

  // 1. Reverse motion in configuration mode queries actual body yaw (not yaw + pi).
  const double safe_yaw = m.yaw + m.heading_offset + 0.0;  // logical bin 0 (unblocked)
  const Pose2 p0{m.center_x, m.center_y, safe_yaw};
  const Pose2 p_rev{
      m.center_x - 0.8 * std::cos(safe_yaw),
      m.center_y - 0.8 * std::sin(safe_yaw),
      safe_yaw};
  const Support fast_rev = evaluateMotionSupport(&m, cfg, p0, p_rev);
  const SupportDiagnosis diag_rev = diagnoseMotionSupport(&m, cfg, p0, p_rev);
  check(fast_rev == Support::KNOWN, "reverse motion with safe body yaw must be KNOWN");
  check(diag_rev.raw_support == fast_rev, "diagnose raw_support must match evaluateMotionSupport");
  check(diag_rev.permitted && !diag_rev.resolvableByObservation(), "KNOWN segment not M4 target");

  // 2. Intermediate heading sweep: start at bin 0 (safe), end at bin 2 (safe),
  // sweeping across bin 1 (blocked score 0.18 < 0.5). Both fast gate and diagnosis
  // must catch the intermediate channel cut!
  const double yaw_bin0 = m.yaw + m.heading_offset + 0.0;
  const double yaw_bin2 = m.yaw + m.heading_offset + (2.0 * kPi / 4.0);
  const Pose2 spin_start{m.center_x, m.center_y, yaw_bin0};
  const Pose2 spin_end{m.center_x, m.center_y, yaw_bin2};
  const Support fast_spin = evaluateMotionSupport(&m, cfg, spin_start, spin_end);
  const SupportDiagnosis diag_spin = diagnoseMotionSupport(&m, cfg, spin_start, spin_end);
  check(fast_spin == Support::BLOCKED, "intermediate turn channel < 0.5 must block spin");
  check(diag_spin.raw_support == Support::BLOCKED, "diag must report BLOCKED on intermediate spin");
  check(diag_spin.blocked_heading_score && !diag_spin.blocked_obstacle,
        "must distinguish directional heading score block from physical obstacle");
  check(diag_spin.first_blocked_channel == blocked_channel, "must record exact blocked channel");
  check(std::abs(diag_spin.first_blocked_score - 0.18) < 1e-5, "must record blocked score");
  check(!diag_spin.resolvableByObservation(), "known heading block cannot be sent to M4");

  // 3. Max-over-8-directions ablation (only for M4 counterfactual ablation; off by default).
  HtGateParams ablation_cfg = cfg;
  ablation_cfg.max_direction_score_ablation = true;
  check(evaluateMotionSupport(&m, ablation_cfg, spin_start, spin_end) == Support::KNOWN,
        "max-direction ablation takes max over 8 channels on valid cells");
  // Physical obstacle must STILL block even when max_direction_score_ablation is true!
  double obs_x = 0.0, obs_y = 0.0;
  check(cellCenterWorld(m, 30, 35, obs_x, obs_y));
  check(evaluatePoseSupport(&m, ablation_cfg, obs_x, obs_y, safe_yaw) == Support::BLOCKED,
        "physical obstacle remains hard-blocked under direction ablation");

  // 4. Legacy point-score mode with require_reversible_motion.
  Map mp = makeUniformMap(100, 100, 0.1, 0.9f);
  // Make +X channel (0) safe 0.9, but -X channel (4) low 0.2 across center.
  for (int r = 35; r <= 65; ++r) {
    for (int c = 35; c <= 65; ++c) {
      mp.probabilities[4][static_cast<size_t>(r) * mp.cols + c] = 0.2f;
    }
  }
  HtGateParams point_cfg;
  point_cfg.configuration_scores = false;
  point_cfg.require_reversible_motion = false;
  prepareMapFootprints(mp, {}, point_cfg.footprint_radius, point_cfg.min_probability, false);
  const Pose2 a{-0.4, 0.0, 0.0}, b{0.4, 0.0, 0.0};
  check(evaluateMotionSupport(&mp, point_cfg, a, b) == Support::KNOWN,
        "one-way point mode allows +X when channel 0 is high");
  point_cfg.require_reversible_motion = true;
  check(evaluateMotionSupport(&mp, point_cfg, a, b) == Support::BLOCKED,
        "reversible point mode rejects +X when reverse channel 4 is blocked");
  check(diagnoseMotionSupport(&mp, point_cfg, a, b).raw_support == Support::BLOCKED);
}

void testAllSevenDiagnosticCategories() {
  // 12m x 12m map at 0.1m resolution (120 x 120).
  Map m = makeUniformMap(120, 120, 0.1, 0.92f);
  std::vector<unsigned char> occupied(static_cast<size_t>(m.rows * m.cols), 0);

  // Region K (TRUE_OCCLUSION): 3x4 unobserved patch around rows [40..42], cols [58..61]
  // -> x in [+1.75, +1.95], y in [-0.15, +0.15].
  std::set<std::pair<int, int>> expected_k;
  for (int r = 40; r <= 42; ++r) {
    for (int c = 58; c <= 61; ++c) {
      const size_t idx = static_cast<size_t>(r) * m.cols + c;
      m.physical_valid[idx] = 0;
      m.valid[idx] = 0;
      expected_k.insert({r, c});
    }
  }

  // Region C (CONTEXT_INVALID): physical_valid == 1 everywhere in footprint,
  // but neural context valid == 0 at rows [78..80], cols [58..61] (x around -1.9).
  for (int r = 78; r <= 80; ++r) {
    for (int c = 58; c <= 61; ++c) {
      m.valid[static_cast<size_t>(r) * m.cols + c] = 0;
    }
  }

  // Region O (BLOCKED_OBSTACLE) adjacent to another unobserved cell to verify
  // known obstacle vetoes M4 resolvability.
  occupied[60 * m.cols + 25] = 1;
  m.physical_valid[60 * m.cols + 26] = 0;
  m.valid[60 * m.cols + 26] = 0;

  HtGateParams params;
  params.configuration_scores = true;
  params.footprint_radius = 0.6;
  params.min_probability = 0.5;
  prepareMapFootprints(m, occupied, params.footprint_radius, params.min_probability, true);

  // Case 1: TRUE_OCCLUSION (also verify geometric_fallback=true does NOT erase raw UNKNOWN!)
  HtGateParams fb_params = params;
  fb_params.geometric_fallback = true;
  fb_params.fallback_exhausted = false;
  const SupportDiagnosis d_occ =
      diagnoseMotionSupport(&m, fb_params, {0.8, 0.0, 0.0}, {2.6, 0.0, 0.0});
  check(d_occ.raw_support == Support::UNKNOWN,
        "raw_support must remain UNKNOWN even when geometric_fallback permits it");
  check(d_occ.permitted, "geometric_fallback permits UNKNOWN in boolean gate");
  check(d_occ.primary_missing_kind == MissingSupportKind::TRUE_OCCLUSION,
        "must classify in-window unobserved footprint as TRUE_OCCLUSION");
  check(d_occ.resolvableByObservation(), "TRUE_OCCLUSION must be resolvable for M4");
  std::set<std::pair<int, int>> got_k;
  for (const auto& cell : d_occ.missing_footprint_cells) {
    got_k.insert({cell.row, cell.col});
  }
  check(got_k == expected_k, "must extract exact 12 missing footprint cells of K");

  // Case 2: CONTEXT_INVALID (physical footprint 100% observed, neural valid == 0)
  const SupportDiagnosis d_ctx =
      diagnoseMotionSupport(&m, params, {-1.2, 0.0, kPi}, {-2.2, 0.0, kPi});
  check(d_ctx.raw_support == Support::UNKNOWN, "context invalid yields UNKNOWN");
  check(!d_ctx.true_occlusion && d_ctx.missing_footprint_cells.empty(),
        "context invalid has zero missing physical footprint cells");
  check(d_ctx.context_invalid, "context_invalid flag must be true");
  check(d_ctx.primary_missing_kind == MissingSupportKind::CONTEXT_INVALID,
        "must classify as CONTEXT_INVALID");
  check(!d_ctx.resolvableByObservation(),
        "CONTEXT_INVALID without missing physical footprint cannot be resolved by M4");

  // Case 3: OUTSIDE_WINDOW (both direct out-of-bounds and rim footprint spill)
  const SupportDiagnosis d_out_far =
      diagnoseMotionSupport(&m, params, {0.0, 0.0, 0.0}, {7.5, 0.0, 0.0});
  check(d_out_far.raw_support == Support::UNKNOWN && d_out_far.outside_window);
  check(d_out_far.primary_missing_kind == MissingSupportKind::OUTSIDE_WINDOW);
  check(!d_out_far.resolvableByObservation(), "out-of-window segment never sent to M4");

  // Rim pose at x = 5.7m inside [-6, +6]m map: cell is inside, 0.6m footprint spills out!
  const SupportDiagnosis d_out_rim =
      diagnoseMotionSupport(&m, params, {5.7, 0.0, 0.0}, {5.75, 0.0, 0.0});
  check(d_out_rim.raw_support == Support::UNKNOWN && d_out_rim.outside_window);
  check(d_out_rim.primary_missing_kind == MissingSupportKind::OUTSIDE_WINDOW);
  check(!d_out_rim.resolvableByObservation(), "rim footprint spill never sent to M4");

  // Case 4: STARTUP_PRIOR (both assume_traversable=true and assume_traversable=false)
  double kx = 0.0, ky = 0.0;
  check(cellCenterWorld(m, 41, 59, kx, ky));
  HtGateParams prior_assume = params;
  prior_assume.startup_prior.radius = 1.5;
  prior_assume.startup_prior.lifetime = 60.0;
  prior_assume.startup_prior.assume_traversable = true;
  prior_assume.startup_prior.initialize({kx, ky, 0.0}, 100.0);
  const SupportDiagnosis d_prior1 =
      diagnoseMotionSupport(&m, prior_assume, {kx - 0.2, ky, 0.0}, {kx + 0.2, ky, 0.0});
  check(d_prior1.raw_support == Support::STARTUP_PRIOR);
  check(d_prior1.primary_missing_kind == MissingSupportKind::STARTUP_PRIOR);
  check(!d_prior1.resolvableByObservation());

  HtGateParams prior_no_assume = prior_assume;
  prior_no_assume.startup_prior.assume_traversable = false;
  const Support fast_prior2 =
      evaluateMotionSupport(&m, prior_no_assume, {kx - 0.1, ky, 0.0}, {kx + 0.1, ky, 0.0});
  const SupportDiagnosis d_prior2 =
      diagnoseMotionSupport(&m, prior_no_assume, {kx - 0.1, ky, 0.0}, {kx + 0.1, ky, 0.0});
  check(fast_prior2 == Support::STARTUP_PRIOR && d_prior2.raw_support == Support::STARTUP_PRIOR,
        "unobserved cells wholly inside active startup disk yield STARTUP_PRIOR");
  check(!d_prior2.resolvableByObservation());

  // Case 5: BLOCKED_OBSTACLE overrides adjacent missing observation
  double ox = 0.0, oy = 0.0;
  check(cellCenterWorld(m, 60, 25, ox, oy));
  const SupportDiagnosis d_obs =
      diagnoseMotionSupport(&m, params, {ox, oy - 0.4, kPi / 2.0}, {ox, oy + 0.1, kPi / 2.0});
  check(d_obs.raw_support == Support::BLOCKED && d_obs.blocked_obstacle);
  check(!d_obs.resolvableByObservation(), "known obstacle vetoes M4 resolvability");

  // Case 6: MAP_FAULT (unready gate or non-finite pose)
  HtGateParams unready = params;
  unready.ready = false;
  unready.fault_status = "HT_MAP_STALE";
  const SupportDiagnosis d_fault =
      diagnoseMotionSupport(&m, unready, {0.0, 0.0, 0.0}, {0.5, 0.0, 0.0});
  check(d_fault.raw_support == Support::FAULT && d_fault.map_fault);
  check(d_fault.fault_reason == "HT_MAP_STALE");
  check(d_fault.primary_missing_kind == MissingSupportKind::MAP_FAULT);
  check(!d_fault.resolvableByObservation());

  // Case 7: Multi-pose trajectory diagnosis accumulates missing footprint cells across steps
  const std::vector<Pose2> traj{{0.0, 0.0, 0.0}, {1.2, 0.0, 0.0}, {2.0, 0.0, 0.0}, {2.8, 0.0, 0.0}};
  const SupportDiagnosis d_traj = diagnoseTrajectorySupport(&m, params, traj);
  check(d_traj.raw_support == Support::UNKNOWN && d_traj.resolvableByObservation());
  check(d_traj.missing_footprint_cells.size() == expected_k.size());
  const auto mixed = diagnoseTrajectorySupport(&m, params, {traj.back(), traj[2], {ox, oy, 0}});
  check(mixed.true_occlusion && mixed.blocked_obstacle && !mixed.resolvableByObservation() &&
        mixed.primary_missing_kind == MissingSupportKind::NONE, "known block vetoes earlier K");
}

}  // namespace

int main(int argc, char** argv) {
  std::ofstream masks;
  if (argc == 3 && std::string(argv[1]) == "--dump-json") {
    masks.exceptions(std::ios::failbit | std::ios::badbit);
    masks.open(argv[2]);
  }
  testEquivalenceAndSweepSemantics();
  testAllSevenDiagnosticCategories();
  testFootprintMasks(masks.is_open() ? &masks : nullptr);
  testSeededMotionParity();
  testInvalidInputsAndPriority();
  std::cout << "PASS: " << g_checks << " M3a diagnostics checks\n";
  return 0;
}
