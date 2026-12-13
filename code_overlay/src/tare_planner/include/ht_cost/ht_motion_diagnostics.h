#pragma once

#include "ht_cost/execution_policy.h"
#include "ht_cost/ht_cost_core.h"
#include "ht_cost/xytheta_planner.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace ht_cost_ns {

struct GridCell {
  int row = 0;
  int col = 0;
  double x = 0.0;
  double y = 0.0;
  bool operator==(const GridCell& other) const {
    return row == other.row && col == other.col;
  }
  bool operator<(const GridCell& other) const {
    return row != other.row ? row < other.row : col < other.col;
  }
};

inline bool cellCenterWorld(const Map& map, int row, int col, double& wx, double& wy) {
  if (row < 0 || col < 0 || row >= map.rows || col >= map.cols || !map.wellFormed()) {
    return false;
  }
  const double co = std::cos(map.yaw);
  const double si = std::sin(map.yaw);
  const double res = map.resolution;
  const double mx = (map.rows * 0.5 - row - 0.5) * res;
  const double my = (map.cols * 0.5 - col - 0.5) * res;
  wx = map.center_x + co * mx - si * my;
  wy = map.center_y + si * mx + co * my;
  return true;
}

// Pure C++17 footprint preparation matching HtCostMap::receive's cv::dilate
// disk kernel (hypot(ix*res, iy*res) <= footprint_radius + sqrt(2)*res).
inline void prepareMapFootprints(Map& map,
                                 const std::vector<unsigned char>& occupied,
                                 double footprint_radius = 0.6,
                                 double min_probability = 0.5,
                                 bool configuration_scores = true) {
  if (!map.wellFormed() || !std::isfinite(footprint_radius) || footprint_radius < 0 ||
      footprint_radius > 3 || !std::isfinite(min_probability) ||
      min_probability < 0 || min_probability > 1) {
    throw std::invalid_argument("Invalid HT map or footprint parameters");
  }
  const size_t size = static_cast<size_t>(map.rows) * static_cast<size_t>(map.cols);
  if (configuration_scores && !occupied.empty() && occupied.size() != size) {
    throw std::invalid_argument("HT map occupied mask size mismatch");
  }
  const double radius_cells = std::ceil(footprint_radius / map.resolution) + 1.0;
  if (!std::isfinite(radius_cells) || radius_cells > 101.0) {
    throw std::invalid_argument("HT footprint/map resolution outside supported range");
  }
  for (const auto& scores : map.probabilities) {
    for (size_t i = 0; i < size; ++i) {
      if (map.valid[i] && !(scores[i] >= 0 && scores[i] <= 1)) {
        throw std::invalid_argument("Invalid probability in claimed-valid HT cell");
      }
    }
  }
  if (map.physical_valid.empty()) map.physical_valid = map.valid;
  const int radius = static_cast<int>(radius_cells);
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

  for (int k = 0; k < 8; ++k) {
    if (configuration_scores && k > 0) {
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
          if (rr < 0 || cc < 0 || rr >= map.rows || cc >= map.cols) {
            continue;
          }
          const size_t idx = static_cast<size_t>(rr) * map.cols + cc;
          const bool source_blocked = configuration_scores
              ? (!occupied.empty() && occupied[idx] != 0)
              : (map.valid[idx] != 0 && map.probabilities[k][idx] < min_probability);
          if (source_blocked) {
            blk = 1;
            break;
          }
        }
        map.blocked_footprint[k][static_cast<size_t>(r) * map.cols + c] = blk;
      }
    }
  }
}

struct HtGateParams {
  bool enabled = true;
  bool ready = true;
  std::string fault_status = "HT_MAP_FRESH";
  bool configuration_scores = true;
  bool require_reversible_motion = false;
  bool geometric_fallback = false;
  bool fallback_exhausted = false;
  // Used ONLY inside M4 counterfactual benefit ablation (max over 8 channels);
  // formal M3 road-network verification and M6 execution keep this false.
  bool max_direction_score_ablation = false;
  double min_probability = 0.5;
  double footprint_radius = 0.6;
  StartupPrior startup_prior{};

  bool permits(Support s) const {
    return s == Support::KNOWN || s == Support::STARTUP_PRIOR ||
           (s == Support::UNKNOWN && geometric_fallback && !fallback_exhausted);
  }
};

enum class MissingSupportKind {
  NONE,
  TRUE_OCCLUSION,
  OUTSIDE_WINDOW,
  STARTUP_PRIOR,
  CONTEXT_INVALID,
  MAP_FAULT
};

inline const char* missingSupportKindName(MissingSupportKind kind) {
  switch (kind) {
    case MissingSupportKind::NONE: return "NONE";
    case MissingSupportKind::TRUE_OCCLUSION: return "TRUE_OCCLUSION";
    case MissingSupportKind::OUTSIDE_WINDOW: return "OUTSIDE_WINDOW";
    case MissingSupportKind::STARTUP_PRIOR: return "STARTUP_PRIOR";
    case MissingSupportKind::CONTEXT_INVALID: return "CONTEXT_INVALID";
    default: return "MAP_FAULT";
  }
}

struct SupportDiagnosis {
  Support raw_support = Support::KNOWN;
  bool permitted = true;
  bool map_fault = false;
  std::string fault_reason;
  bool blocked_obstacle = false;
  bool blocked_heading_score = false;
  int first_blocked_channel = -1;
  double first_blocked_score = std::numeric_limits<double>::quiet_NaN();
  bool outside_window = false;
  bool used_startup_prior = false;
  bool context_invalid = false;
  bool true_occlusion = false;
  MissingSupportKind primary_missing_kind = MissingSupportKind::NONE;
  std::vector<int> traversed_cells;
  std::vector<GridCell> missing_footprint_cells;

  bool isKnownBlocked() const {
    return blocked_obstacle || blocked_heading_score || raw_support == Support::BLOCKED;
  }

  // Only true in-window physical occlusions that are not already blocked by
  // known obstacles/headings or map/window limits can be resolved by M4.
  bool resolvableByObservation() const {
    return raw_support == Support::UNKNOWN && !map_fault && !isKnownBlocked() && !outside_window &&
           true_occlusion && !missing_footprint_cells.empty();
  }
};

namespace detail {

// Map::wellFormed checks the raw inputs only. A partial footprint cache
// cannot support a motion verdict, even if the centre cell is valid.
inline bool preparedMap(const Map* map) {
  if (!map || !map->wellFormed()) return false;
  const size_t n = map->valid.size();
  if (map->unknown_footprint.size() != n || map->physical_valid.size() != n) return false;
  for (const auto& layer : map->blocked_footprint)
    if (layer.size() != n) return false;
  return true;
}

inline std::string mapFaultReason(const HtGateParams& params) {
  if (params.fault_status.empty() || params.fault_status == "HT_MAP_FRESH") return "HT_MAP_INVALID";
  return params.fault_status;
}

inline bool effectiveScoreBlocked(const Map& map,
                                  const HtGateParams& params,
                                  size_t index,
                                  int channel,
                                  double& effective_score) {
  if (!map.valid[index]) {
    effective_score = std::numeric_limits<double>::quiet_NaN();
    return false;
  }
  if (params.max_direction_score_ablation) {
    float best = -1.0f;
    for (int k = 0; k < 8; ++k) {
      best = std::max(best, map.probabilities[k][index]);
    }
    effective_score = best;
    return best < params.min_probability;
  }
  effective_score = map.probabilities[channel][index];
  return effective_score < params.min_probability;
}

// Read-only probes need only raw support and the outside-window bit.
// Ordinary diagnostics and the execution gate keep the full implementation.
template<bool CollectCells = true>
inline Support supportDirectedCore(const Map* map,
                                   const HtGateParams& params,
                                   const Point& a,
                                   const Point& b,
                                   double heading,
                                   SupportDiagnosis* diag) {
  if (!params.enabled) {
    return Support::KNOWN;
  }
  if (!params.ready || !preparedMap(map) || !std::isfinite(heading) ||
      !std::isfinite(a.x) || !std::isfinite(a.y) || !std::isfinite(b.x) || !std::isfinite(b.y) ||
      !std::isfinite(params.footprint_radius) || params.footprint_radius < 0 ||
      params.footprint_radius / map->resolution > 100 ||
      !(params.min_probability >= 0 && params.min_probability <= 1)) {
    if (diag) {
      diag->map_fault = true;
      if (diag->fault_reason.empty()) {
        diag->fault_reason = mapFaultReason(params);
      }
    }
    return Support::FAULT;
  }
  const auto& prior = params.startup_prior;
  size_t first = 0, last = 0;
  int channel = 0, last_channel = 0;
  if (!map->cellAndChannel(a.x, a.y, heading, first, channel) ||
      !map->cellAndChannel(b.x, b.y, heading, last, last_channel)) {
    if (diag) {
      diag->outside_window = true;
    }
    return Support::UNKNOWN;
  }
  const double co = std::cos(map->yaw), si = std::sin(map->yaw), res = map->resolution;
  auto gridPosition = [&](Point p) {
    const double dx = p.x - map->center_x, dy = p.y - map->center_y;
    return std::pair<double, double>{
        map->rows * 0.5 - (co * dx + si * dy) / res,
        map->cols * 0.5 - (-si * dx + co * dy) / res};
  };
  const auto start = gridPosition(a), end = gridPosition(b);
  const double dr = end.first - start.first, dc = end.second - start.second;
  int row = static_cast<int>(first / map->cols), col = static_cast<int>(first % map->cols);
  const int end_row = static_cast<int>(last / map->cols), end_col = static_cast<int>(last % map->cols);
  const int sr = (dr > 0) - (dr < 0), sc = (dc > 0) - (dc < 0);
  const double inf = std::numeric_limits<double>::infinity();
  const double delta_r = sr ? 1.0 / std::abs(dr) : inf;
  const double delta_c = sc ? 1.0 / std::abs(dc) : inf;
  double tr = sr ? ((sr > 0 ? row + 1 : row) - start.first) / dr : inf;
  double tc = sc ? ((sc > 0 ? col + 1 : col) - start.second) / dc : inf;

  const int fp_radius = static_cast<int>(std::ceil(params.footprint_radius / res)) + 1;
  const double fp_limit = params.footprint_radius + std::sqrt(2.0) * res;

  Support result = Support::KNOWN;

  auto collectMissingFootprint = [&](int r, int c, double mx, double my, bool check_prior, bool& any_outside, bool& any_unobserved_outside_prior) {
    for (int ix = -fp_radius; ix <= fp_radius; ++ix) {
      for (int iy = -fp_radius; iy <= fp_radius; ++iy) {
        if (std::hypot(ix * res, iy * res) > fp_limit) continue;
        const int rr = r + ix, cc = c + iy;
        const bool outside = rr < 0 || cc < 0 || rr >= map->rows || cc >= map->cols;
        if (!outside && map->physical_valid[static_cast<size_t>(rr) * map->cols + cc]) continue;
        const double local_x = mx - ix * res, local_y = my - iy * res;
        const double wx = map->center_x + co * local_x - si * local_y;
        const double wy = map->center_y + si * local_x + co * local_y;
        const bool in_prior = check_prior && prior.contains(wx, wy);
        if (!in_prior) {
          any_unobserved_outside_prior = true;
          if (outside) {
            any_outside = true;
          } else if (diag && CollectCells) {
            diag->true_occlusion = true;
            diag->missing_footprint_cells.push_back({rr, cc, wx, wy});
          }
        }
      }
    }
  };

  auto inspect = [&](int r, int c) -> Support {
    if (r < 0 || c < 0 || r >= map->rows || c >= map->cols) {
      if (diag) diag->outside_window = true;
      return Support::UNKNOWN;
    }
    const size_t index = static_cast<size_t>(r) * map->cols + c;
    if (diag && CollectCells) {
      diag->traversed_cells.push_back(static_cast<int>(index));
    }
    const double mx = (map->rows * 0.5 - r - 0.5) * res;
    const double my = (map->cols * 0.5 - c - 0.5) * res;
    const double cx = map->center_x + co * mx - si * my;
    const double cy = map->center_y + si * mx + co * my;

    if (prior.assume_traversable && prior.contains(cx, cy)) {
      if (diag) diag->used_startup_prior = true;
      return Support::STARTUP_PRIOR;
    }
    if (map->blocked_footprint[channel][index]) {
      if (diag && CollectCells) {
        if (params.configuration_scores) {
          diag->blocked_obstacle = true;
        } else {
          diag->blocked_heading_score = true;
          if (diag->first_blocked_channel < 0) {
            // The low point can be off-centre in the dilated mask.
            for (int dr = -fp_radius; dr <= fp_radius && diag->first_blocked_channel < 0; ++dr) {
              for (int dc = -fp_radius; dc <= fp_radius; ++dc) {
                const int rr = r + dr, cc = c + dc;
                if (rr < 0 || rr >= map->rows || cc < 0 || cc >= map->cols ||
                    std::hypot(dr * res, dc * res) > fp_limit) continue;
                const size_t j = static_cast<size_t>(rr) * map->cols + cc;
                const float score = map->probabilities[channel][j];
                if (map->valid[j] && score < params.min_probability) {
                  diag->first_blocked_channel = channel;
                  diag->first_blocked_score = score;
                  break;
                }
              }
            }
          }
        }
      }
      return Support::BLOCKED;
    }
    double eff_score = 0.0;
    if (effectiveScoreBlocked(*map, params, index, channel, eff_score)) {
      if (diag) {
        diag->blocked_heading_score = true;
        if (diag->first_blocked_channel < 0) {
          diag->first_blocked_channel = channel;
          diag->first_blocked_score = eff_score;
        }
      }
      return Support::BLOCKED;
    }
    const bool unknown_fp = map->unknown_footprint[index] != 0;
    if (map->valid[index] && !unknown_fp) {
      return Support::KNOWN;
    }
    if (!prior.initialized || prior.retired) {
      if constexpr (!CollectCells) {
        // The nearest point outside a rectangular grid lies along one axis.
        // Use both limits of the original circular stencil. A live startup
        // prior still takes the full per-cell path below.
        const int distance = std::min({r + 1, c + 1, map->rows - r, map->cols - c});
        if (diag && unknown_fp && distance <= fp_radius &&
            std::hypot(distance * res, 0.) <= fp_limit) diag->outside_window = true;
        return Support::UNKNOWN;
      }
      if (diag) {
        if (!unknown_fp && !map->valid[index]) {
          diag->context_invalid = true;
        } else {
          bool any_out = false, any_unobs = false;
          collectMissingFootprint(r, c, mx, my, false, any_out, any_unobs);
          if (any_out) diag->outside_window = true;
          if (!any_unobs && !any_out && !map->valid[index]) diag->context_invalid = true;
        }
      }
      return Support::UNKNOWN;
    }
    if (!map->valid[index] && !prior.contains(cx, cy)) {
      if (diag) {
        if (!unknown_fp) {
          diag->context_invalid = true;
        } else {
          bool any_out = false, any_unobs = false;
          collectMissingFootprint(r, c, mx, my, true, any_out, any_unobs);
          if (any_out) diag->outside_window = true;
          if (!any_unobs && !any_out) diag->context_invalid = true;
        }
      }
      return Support::UNKNOWN;
    }
    bool any_out = false, any_unobs = false;
    collectMissingFootprint(r, c, mx, my, true, any_out, any_unobs);
    if (any_out && diag) diag->outside_window = true;
    if (any_unobs) {
      return Support::UNKNOWN;
    }
    if (diag) diag->used_startup_prior = true;
    return Support::STARTUP_PRIOR;
  };

  auto visit = [&](int r, int c) {
    const auto s = inspect(r, c);
    if (s == Support::BLOCKED || s == Support::FAULT) {
      result = s;
      // In fast gate mode, short-circuit immediately just like HtCostMap;
      // in diagnostic mode, stop on FAULT, and stop on BLOCKED as well since
      // known blockage already vetoes M4 resolvability.
      return false;
    }
    if (s == Support::UNKNOWN || (s == Support::STARTUP_PRIOR && result == Support::KNOWN)) {
      result = s;
    }
    return true;
  };

  for (int count = 0; count <= map->rows + map->cols + 4; ++count) {
    if (!visit(row, col)) return result;
    if (row == end_row && col == end_col) return result;
    if (std::abs(tr - tc) < 1e-12) {
      if (!visit(row + sr, col) || !visit(row, col + sc)) return result;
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
  if (diag) {
    diag->map_fault = true;
    diag->fault_reason = "HT_DDA_OVERFLOW";
  }
  return Support::FAULT;
}

template<bool CollectCells = true>
inline Support motionSupportCore(const Map* map,
                                 const HtGateParams& params,
                                 Pose2 a,
                                 Pose2 b,
                                 SupportDiagnosis* diag) {
  if (!params.enabled) return Support::KNOWN;
  const bool finite_pose = std::isfinite(a.x) && std::isfinite(a.y) && std::isfinite(a.yaw) &&
                           std::isfinite(b.x) && std::isfinite(b.y) && std::isfinite(b.yaw);
  if (!params.ready || !preparedMap(map) || !finite_pose) {
    if (diag) {
      diag->map_fault = true;
      if (diag->fault_reason.empty()) {
        diag->fault_reason = finite_pose ? mapFaultReason(params) : "HT_POSE_NONFINITE";
      }
    }
    return Support::FAULT;
  }

  const double angle = wrapYaw(b.yaw - a.yaw);
  std::vector<double> cuts{0.0, 1.0};
  if (std::abs(angle) > 1e-10) {
    const double offset = map->yaw + map->heading_offset;
    const double low = std::min(a.yaw, a.yaw + angle) - offset;
    const double high = std::max(a.yaw, a.yaw + angle) - offset;
    for (int k = static_cast<int>(std::floor(low / (kPi / 4) - 0.5));
         k <= static_cast<int>(std::ceil(high / (kPi / 4) - 0.5)); ++k) {
      const double t = (offset + (k + 0.5) * (kPi / 4) - a.yaw) / angle;
      if (t > 1e-10 && t < 1.0 - 1e-10) cuts.push_back(t);
    }
  }
  std::sort(cuts.begin(), cuts.end());
  auto point = [&](double t) {
    return Point{a.x + t * (b.x - a.x), a.y + t * (b.y - a.y), 0.0};
  };

  Support result = Support::KNOWN;
  auto merge = [&](Support s) {
    if (s == Support::FAULT || s == Support::BLOCKED) {
      result = s;
      return false;
    }
    if (s == Support::UNKNOWN || (s == Support::STARTUP_PRIOR && result == Support::KNOWN)) {
      result = s;
    }
    return true;
  };

  const Point pa{a.x, a.y, 0.0}, pb{b.x, b.y, 0.0};
  if (!merge(supportDirectedCore<CollectCells>(map, params, pa, pa, a.yaw, diag)) ||
      !merge(supportDirectedCore<CollectCells>(map, params, pb, pb, b.yaw, diag))) {
    return result;
  }
  for (size_t i = 1; i < cuts.size(); ++i) {
    const double mid_yaw = a.yaw + angle * (cuts[i - 1] + cuts[i]) * 0.5;
    if (!merge(supportDirectedCore<CollectCells>(map, params, point(cuts[i - 1]), point(cuts[i]), mid_yaw, diag))) {
      return result;
    }
  }
  if (!params.configuration_scores && std::hypot(b.x - a.x, b.y - a.y) > 1e-6) {
    const double disp_yaw = std::atan2(b.y - a.y, b.x - a.x);
    if (!merge(supportDirectedCore<CollectCells>(map, params, point(0.0), point(1.0), disp_yaw, diag))) {
      return result;
    }
    if (params.require_reversible_motion) {
      const double rev_yaw = std::atan2(a.y - b.y, a.x - b.x);
      merge(supportDirectedCore<CollectCells>(map, params, point(1.0), point(0.0), rev_yaw, diag));
    }
  }
  return result;
}

inline void finalizeDiagnosis(const HtGateParams& params, SupportDiagnosis& diag) {
  diag.permitted = params.permits(diag.raw_support);
  std::sort(diag.traversed_cells.begin(), diag.traversed_cells.end());
  diag.traversed_cells.erase(
      std::unique(diag.traversed_cells.begin(), diag.traversed_cells.end()),
      diag.traversed_cells.end());
  std::sort(diag.missing_footprint_cells.begin(), diag.missing_footprint_cells.end());
  diag.missing_footprint_cells.erase(
      std::unique(diag.missing_footprint_cells.begin(), diag.missing_footprint_cells.end()),
      diag.missing_footprint_cells.end());

  if (diag.map_fault || diag.raw_support == Support::FAULT) {
    diag.primary_missing_kind = MissingSupportKind::MAP_FAULT;
  } else if (diag.isKnownBlocked()) {
    diag.primary_missing_kind = MissingSupportKind::NONE;
  } else if (diag.outside_window) {
    diag.primary_missing_kind = MissingSupportKind::OUTSIDE_WINDOW;
  } else if (diag.true_occlusion && !diag.missing_footprint_cells.empty()) {
    diag.primary_missing_kind = MissingSupportKind::TRUE_OCCLUSION;
  } else if (diag.context_invalid) {
    diag.primary_missing_kind = MissingSupportKind::CONTEXT_INVALID;
  } else if (diag.used_startup_prior || diag.raw_support == Support::STARTUP_PRIOR) {
    diag.primary_missing_kind = MissingSupportKind::STARTUP_PRIOR;
  } else {
    diag.primary_missing_kind = MissingSupportKind::NONE;
  }
}

}  // namespace detail

inline Support evaluatePoseSupport(const Map* map,
                                   const HtGateParams& params,
                                   double x,
                                   double y,
                                   double yaw) {
  const Point p{x, y, 0.0};
  return detail::supportDirectedCore(map, params, p, p, yaw, nullptr);
}

inline Support evaluateMotionSupport(const Map* map,
                                     const HtGateParams& params,
                                     Pose2 a,
                                     Pose2 b) {
  return detail::motionSupportCore(map, params, a, b, nullptr);
}

inline SupportDiagnosis diagnoseMotionSupport(const Map* map,
                                              const HtGateParams& params,
                                              Pose2 a,
                                              Pose2 b) {
  SupportDiagnosis diag;
  diag.raw_support = detail::motionSupportCore(map, params, a, b, &diag);
  detail::finalizeDiagnosis(params, diag);
  return diag;
}

inline SupportDiagnosis diagnoseTrajectorySupport(const Map* map,
                                                  const HtGateParams& params,
                                                  const std::vector<Pose2>& poses) {
  SupportDiagnosis total;
  if (poses.empty()) {
    total.raw_support = Support::FAULT;
    total.map_fault = true;
    total.fault_reason = "EMPTY_TRAJECTORY";
    detail::finalizeDiagnosis(params, total);
    return total;
  }
  total.raw_support = Support::KNOWN;
  auto mergeSupport = [&](Support s) {
    if (total.raw_support == Support::FAULT) return;
    if (s == Support::FAULT) {
      total.raw_support = Support::FAULT;
    } else if (s == Support::BLOCKED) {
      total.raw_support = Support::BLOCKED;
    } else if (total.raw_support != Support::BLOCKED) {
      if (s == Support::UNKNOWN) {
        total.raw_support = Support::UNKNOWN;
      } else if (s == Support::STARTUP_PRIOR && total.raw_support == Support::KNOWN) {
        total.raw_support = Support::STARTUP_PRIOR;
      }
    }
  };
  auto absorb = [&](Pose2 a, Pose2 b) {
    Support seg = detail::motionSupportCore(map, params, a, b, &total);
    mergeSupport(seg);
  };
  absorb(poses.front(), poses.front());
  for (size_t i = 1; i < poses.size(); ++i) {
    if (total.raw_support == Support::FAULT) break;
    absorb(poses[i - 1], poses[i]);
  }
  detail::finalizeDiagnosis(params, total);
  return total;
}

}  // namespace ht_cost_ns
