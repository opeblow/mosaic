#include "mosaic/trajectory.hpp"

#include "mosaic/collision.hpp"
#include "mosaic/geometry.hpp"
#include "mosaic/uncertainty.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <sstream>
#include <unordered_map>

namespace mosaic {
namespace {

constexpr std::size_t kStateStride = 5;
constexpr std::size_t kObjStaticStride = 6;
constexpr std::size_t kPosStride = 2;
constexpr std::size_t kCovStride = 3;

using Pose3 = Pose2;

std::string format_reason(const char* prefix, const std::string& id, double value,
                          const char* suffix) {
  char buf[128];
  std::snprintf(buf, sizeof(buf), "%.2f", value);
  return std::string(prefix) + id + ":" + buf + suffix;
}

CandidateEvalResult evaluate_one(const BatchEvalSpec& s, std::size_t c,
                                 double hard_min_sep) {
  CandidateEvalResult r;
  const std::size_t state_begin = s.cand_offsets[c];
  const std::size_t state_end = s.cand_offsets[c + 1];
  const std::size_t num_steps = (state_end - state_begin) / kStateStride;

  const std::size_t num_obj = s.obj_hyp_offsets.size() - 1;
  double min_sep = std::numeric_limits<double>::infinity();
  double min_clearance = std::numeric_limits<double>::infinity();
  double min_ttc = std::numeric_limits<double>::infinity();
  double collision_risk = 0.0;
  bool valid = true;
  std::string reason;
  bool has_prev_ego = false;
  Pose3 prev_ego{};
  std::unordered_map<std::size_t, Pose3> prev_obj_poses;

  for (std::size_t i = 0; i < num_steps; ++i) {
    const std::size_t off = state_begin + i * kStateStride;
    const double ex = s.cand_states[off];
    const double ey = s.cand_states[off + 1];
    const double eyaw = s.cand_states[off + 2];
    const double dt_s = s.cand_states[off + 3];
    const double t_s = static_cast<double>(i) * dt_s;

    for (std::size_t m = 0; m < num_obj; ++m) {
      const std::size_t h_begin = s.obj_hyp_offsets[m];
      const std::size_t h_end = s.obj_hyp_offsets[m + 1];
      const std::size_t obj_off = m * kObjStaticStride;
      const double obj_mean_x = s.obj_static[obj_off];
      const double obj_mean_y = s.obj_static[obj_off + 1];
      const double obj_heading = s.obj_static[obj_off + 2];
      const double obj_cov_xx = s.obj_static[obj_off + 3];
      const double obj_cov_yy = s.obj_static[obj_off + 5];
      const double obj_l = s.obj_dims[m * 2];
      const double obj_w = s.obj_dims[m * 2 + 1];

      double clearance = std::numeric_limits<double>::infinity();
      double sep = std::numeric_limits<double>::infinity();
      bool has_chosen = false;
      Pose3 chosen{};

      if (h_end > h_begin) {
        for (std::size_t h = h_begin; h < h_end; ++h) {
          const double hyp_dt = s.hyp_dt[h];
          const double denom = std::max(hyp_dt, 1e-6);
          const int idx = static_cast<int>(std::nearbyint(t_s / denom));
          const std::size_t sample_begin = s.hyp_offsets[h];
          const std::size_t sample_end = s.hyp_offsets[h + 1];
          const std::size_t len = (sample_end - sample_begin) / kPosStride;
          if (idx < 0 || static_cast<std::size_t>(idx) >= len) {
            continue;
          }
          const std::size_t sample_idx = static_cast<std::size_t>(idx);
          const std::size_t pos_off = sample_begin + sample_idx * kPosStride;
          if (pos_off + 1 >= s.hyp_pos.size()) {
            continue;
          }
          const double ox = s.hyp_pos[pos_off];
          const double oy = s.hyp_pos[pos_off + 1];
          double heading = obj_heading;
          if (pos_off + 1 < s.hyp_vel.size()) {
            const double vx = s.hyp_vel[pos_off];
            const double vy = s.hyp_vel[pos_off + 1];
            if (std::hypot(vx, vy) > 0.3) {
              heading = std::atan2(vy, vx);
            }
          }
          const std::size_t cov_off = (sample_begin / kPosStride + sample_idx) * kCovStride;
          double cov_xx = 0.0;
          double cov_xy = 0.0;
          double cov_yy = 0.0;
          if (cov_off + 2 < s.hyp_cov.size()) {
            cov_xx = s.hyp_cov[cov_off];
            cov_xy = s.hyp_cov[cov_off + 1];
            cov_yy = s.hyp_cov[cov_off + 2];
          }
          const double u = uncertainty_radius(cov_xx, cov_xy, cov_yy, 2.0);
          const double cand = obb_clearance(ex, ey, eyaw, s.ego_l_m, s.ego_w_m,
                                            ox, oy, heading, obj_l, obj_w) - u;
          const double sc = std::hypot(ex - ox, ey - oy) - u;
          if (cand < clearance) {
            clearance = cand;
            chosen = Pose3{ox, oy, heading};
            has_chosen = true;
          }
          sep = std::min(sep, sc);
        }
        if (!std::isfinite(clearance)) {
          continue;
        }
      } else {
        const double u = 2.0 * std::sqrt(std::max({obj_cov_xx, obj_cov_yy, 0.0}));
        clearance = obb_clearance(ex, ey, eyaw, s.ego_l_m, s.ego_w_m,
                                  obj_mean_x, obj_mean_y, obj_heading, obj_l, obj_w) - u;
        sep = std::hypot(ex - obj_mean_x, ey - obj_mean_y) - u;
        chosen = Pose3{obj_mean_x, obj_mean_y, obj_heading};
        has_chosen = true;
      }

      min_sep = std::min(min_sep, sep);
      min_clearance = std::min(min_clearance, clearance);
      if (clearance <= s.safety_margin_m || sep < hard_min_sep) {
        valid = false;
        const std::string& obj_id = m < s.obj_ids.size() ? s.obj_ids[m] : std::to_string(m);
        reason = format_reason("hard_geometry_clearance:", obj_id, clearance, "m");
      }
      if (has_chosen && has_prev_ego) {
        const auto it = prev_obj_poses.find(m);
        if (it != prev_obj_poses.end()) {
          const Pose3& prev_obj = it->second;
          if (swept_obb_overlap(
                  Pose3{prev_ego.x_m, prev_ego.y_m, prev_ego.yaw_rad},
                  Pose3{ex, ey, eyaw},
                  VehicleDimensions{s.ego_l_m, s.ego_w_m},
                  Pose3{prev_obj.x_m, prev_obj.y_m, prev_obj.yaw_rad},
                  Pose3{chosen.x_m, chosen.y_m, chosen.yaw_rad},
                  VehicleDimensions{obj_l, obj_w}, 8)) {
            valid = false;
            if (reason.empty()) {
              const std::string& obj_id =
                  m < s.obj_ids.size() ? s.obj_ids[m] : std::to_string(m);
              reason = "hard_swept_collision:" + obj_id;
            }
          }
        }
      }
      if (has_chosen) {
        prev_obj_poses[m] = chosen;
      }
      if (sep < 8.0 || clearance < 8.0) {
        collision_risk = std::max(
            collision_risk, 1.0 - std::max(std::min(sep, clearance), 0.0) / 8.0);
      }
      if (i > 0 && has_chosen) {
        const std::size_t prev_off = state_begin + (i - 1) * kStateStride;
        const double prev_sep = std::hypot(s.cand_states[prev_off] - chosen.x_m,
                                           s.cand_states[prev_off + 1] - chosen.y_m);
        const double cur_raw_sep = std::hypot(ex - chosen.x_m, ey - chosen.y_m);
        if (prev_sep > cur_raw_sep && prev_sep > 1e-6) {
          const double ttc = static_cast<double>(i + 1) * dt_s * cur_raw_sep /
                             std::max(prev_sep - cur_raw_sep, 1e-6);
          min_ttc = std::min(min_ttc, ttc);
        }
      }
    }
    prev_ego = Pose3{ex, ey, eyaw};
    has_prev_ego = true;
  }

  double speeds_last = 0.0;
  std::vector<double> speeds;
  speeds.reserve(num_steps);
  for (std::size_t i = 0; i < num_steps; ++i) {
    const double sp = s.cand_states[state_begin + i * kStateStride + 4];
    speeds.push_back(sp);
    speeds_last = sp;
  }
  const double progress = num_steps > 0
      ? s.cand_states[state_begin + (num_steps - 1) * kStateStride] - s.ego_x_m
      : 0.0;
  const double speed_error = std::abs(speeds_last - s.target_speed_m_s);
  std::vector<double> accel_vals;
  for (std::size_t i = 1; i < num_steps; ++i) {
    const double dt = std::max(s.cand_states[state_begin + i * kStateStride + 3], 1e-6);
    accel_vals.push_back((speeds[i] - speeds[i - 1]) / dt);
  }
  std::vector<double> jerk_vals;
  for (std::size_t i = 1; i < accel_vals.size(); ++i) {
    const double dt = std::max(s.cand_states[state_begin + (i + 1) * kStateStride + 3], 1e-6);
    jerk_vals.push_back((accel_vals[i] - accel_vals[i - 1]) / dt);
  }
  double max_accel = 0.0;
  double max_jerk = 0.0;
  for (double a : accel_vals) {
    max_accel = std::max(max_accel, std::abs(a));
  }
  for (double j : jerk_vals) {
    max_jerk = std::max(max_jerk, std::abs(j));
  }
  if (max_accel > 6.5) {
    valid = false;
    if (reason.empty()) {
      reason = format_reason("accel_limit:", "", max_accel, "");
    }
  }
  double lane_target = 0.0;
  if (!s.lane_centers_y_m.empty()) {
    lane_target = s.lane_centers_y_m[0];
    double best = std::abs(lane_target - s.ego_y_m);
    for (double y : s.lane_centers_y_m) {
      const double d = std::abs(y - s.ego_y_m);
      if (d < best) {
        best = d;
        lane_target = y;
      }
    }
  }
  const double lane_dev = num_steps > 0
      ? std::abs(s.cand_states[state_begin + (num_steps - 1) * kStateStride + 1] - lane_target)
      : 0.0;
  if (min_ttc < 0.8) {
    valid = false;
    if (reason.empty()) {
      reason = format_reason("hard_min_ttc:", "", min_ttc, "s");
    }
  }

  r.valid = valid;
  r.rejection_reason = reason;
  r.cost_collision_risk = 8.0 * collision_risk;
  r.cost_separation_penalty =
      std::isfinite(min_sep)
          ? std::max(0.0, 3.0 - std::min(min_sep, min_clearance)) * 2.0
          : 0.0;
  r.cost_progress_penalty = std::max(0.0, 12.0 - progress) * 0.3;
  r.cost_speed_error = speed_error * 0.4;
  r.cost_comfort_accel = max_accel * 0.1;
  r.cost_comfort_jerk = max_jerk * 0.05;
  r.cost_lane_deviation = lane_dev * 0.2;
  r.cost_invalid = valid ? 0.0 : 1000.0;
  r.cost_total = r.cost_collision_risk + r.cost_separation_penalty +
                 r.cost_progress_penalty + r.cost_speed_error +
                 r.cost_comfort_accel + r.cost_comfort_jerk +
                 r.cost_lane_deviation + r.cost_invalid;
  const double ms = std::min(min_sep, min_clearance);
  r.min_separation_m =
      (std::isfinite(min_sep) || std::isfinite(min_clearance)) ? ms : 999.0;
  r.min_ttc_s = std::isfinite(min_ttc) ? min_ttc : 999.0;
  return r;
}

}  // namespace

std::vector<CandidateEvalResult> evaluate_candidates_batch(const BatchEvalSpec& spec) {
  const double hard_min_sep = spec.pedestrian_present ? 3.0 : 2.5;
  const std::size_t num_candidates = spec.cand_offsets.size() - 1;
  std::vector<CandidateEvalResult> out;
  out.reserve(num_candidates);
  for (std::size_t c = 0; c < num_candidates; ++c) {
    out.push_back(evaluate_one(spec, c, hard_min_sep));
  }
  return out;
}

}  // namespace mosaic
