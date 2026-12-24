#pragma once

#include <cstddef>
#include <string>
#include <vector>

namespace mosaic {

struct BatchEvalSpec {
  double ego_x_m = 0.0;
  double ego_y_m = 0.0;
  double ego_l_m = 4.5;
  double ego_w_m = 2.0;
  double safety_margin_m = 1.0;
  double target_speed_m_s = 0.0;
  bool pedestrian_present = false;
  std::vector<double> lane_centers_y_m;

  // Candidate states flattened with stride 5: [x_m, y_m, yaw_rad, dt_s, speed_m_s]
  // cand_offsets has length num_candidates + 1 (offsets into cand_states).
  std::vector<double> cand_states;
  std::vector<std::size_t> cand_offsets;

  // Objects: obj_ids length num_objects;
  // obj_dims stride 2 [length_m, width_m];
  // obj_static stride 6 [mean_x, mean_y, heading_rad, cov_xx, cov_xy, cov_yy];
  // obj_hyp_offsets has length num_objects + 1 (offsets into hypotheses).
  std::vector<std::string> obj_ids;
  std::vector<double> obj_dims;
  std::vector<double> obj_static;
  std::vector<std::size_t> obj_hyp_offsets;

  // Hypotheses: hyp_dt length num_hypotheses; hyp_offsets length num_hypotheses + 1
  // (offsets into sample arrays); hyp_pos stride 2, hyp_vel stride 2, hyp_cov stride 3.
  std::vector<double> hyp_dt;
  std::vector<std::size_t> hyp_offsets;
  std::vector<double> hyp_pos;
  std::vector<double> hyp_vel;
  std::vector<double> hyp_cov;
};

struct CandidateEvalResult {
  bool valid = true;
  std::string rejection_reason;
  double cost_collision_risk = 0.0;
  double cost_separation_penalty = 0.0;
  double cost_progress_penalty = 0.0;
  double cost_speed_error = 0.0;
  double cost_comfort_accel = 0.0;
  double cost_comfort_jerk = 0.0;
  double cost_lane_deviation = 0.0;
  double cost_invalid = 0.0;
  double cost_total = 0.0;
  double min_separation_m = 999.0;
  double min_ttc_s = 999.0;
};

std::vector<CandidateEvalResult> evaluate_candidates_batch(const BatchEvalSpec& spec);

}  // namespace mosaic
