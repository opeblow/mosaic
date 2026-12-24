#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <cmath>
#include <stdexcept>
#include <string>

#include "mosaic/collision.hpp"
#include "mosaic/geometry.hpp"
#include "mosaic/trajectory.hpp"
#include "mosaic/uncertainty.hpp"

namespace py = pybind11;
using namespace mosaic;

namespace {

void require_finite(double v, const char* name) {
  if (!std::isfinite(v)) {
    throw py::value_error(std::string("non-finite value for ") + name);
  }
}

void require_positive(double v, const char* name) {
  require_finite(v, name);
  if (v <= 0.0) {
    throw py::value_error(std::string("expected positive value for ") + name);
  }
}

void validate_obb_args(double ax, double ay, double ayaw, double al, double aw,
                       double bx, double by, double byaw, double bl, double bw) {
  require_finite(ax, "ax");
  require_finite(ay, "ay");
  require_finite(ayaw, "ayaw");
  require_positive(al, "al");
  require_positive(aw, "aw");
  require_finite(bx, "bx");
  require_finite(by, "by");
  require_finite(byaw, "byaw");
  require_positive(bl, "bl");
  require_positive(bw, "bw");
}

void validate_spec(const BatchEvalSpec& s) {
  require_finite(s.ego_x_m, "ego_x_m");
  require_finite(s.ego_y_m, "ego_y_m");
  require_positive(s.ego_l_m, "ego_l_m");
  require_positive(s.ego_w_m, "ego_w_m");
  require_finite(s.safety_margin_m, "safety_margin_m");
  require_finite(s.target_speed_m_s, "target_speed_m_s");
  if (s.cand_offsets.empty()) {
    throw py::value_error("cand_offsets must be non-empty");
  }
  if (s.cand_offsets.front() != 0 ||
      s.cand_states.size() % 5 != 0 ||
      s.cand_offsets.back() != s.cand_states.size()) {
    throw py::value_error("cand_offsets inconsistent with cand_states");
  }
  if (s.obj_hyp_offsets.empty()) {
    throw py::value_error("obj_hyp_offsets must be non-empty");
  }
  const std::size_t n_obj = s.obj_hyp_offsets.size() - 1;
  if (s.obj_dims.size() != n_obj * 2 || s.obj_static.size() != n_obj * 6 ||
      (!s.obj_ids.empty() && s.obj_ids.size() != n_obj)) {
    throw py::value_error("object arrays inconsistent with obj_hyp_offsets");
  }
  if (s.hyp_offsets.size() != s.hyp_dt.size() + 1) {
    throw py::value_error("hyp_offsets inconsistent with hyp_dt");
  }
  if (s.hyp_pos.size() % 2 != 0 ||
      s.hyp_offsets.back() != s.hyp_pos.size() ||
      s.hyp_cov.size() != (s.hyp_pos.size() / 2) * 3 ||
      s.hyp_vel.size() != s.hyp_pos.size()) {
    throw py::value_error("hypothesis sample arrays inconsistent");
  }
  for (double v : s.cand_states) {
    require_finite(v, "cand_states");
  }
}

}  // namespace

PYBIND11_MODULE(mosaic_native, m) {
  m.doc() = "MOSAIC native geometry, collision, uncertainty, and batch evaluation kernels";
  m.attr("__version__") = "0.1.0";

  py::class_<OBB>(m, "OBB")
      .def(py::init<>())
      .def(py::init<double, double, double, double, double>(),
           py::arg("x_m") = 0.0, py::arg("y_m") = 0.0, py::arg("yaw_rad") = 0.0,
           py::arg("length_m") = 0.0, py::arg("width_m") = 0.0)
      .def_readwrite("x_m", &OBB::x_m)
      .def_readwrite("y_m", &OBB::y_m)
      .def_readwrite("yaw_rad", &OBB::yaw_rad)
      .def_readwrite("length_m", &OBB::length_m)
      .def_readwrite("width_m", &OBB::width_m);

  py::class_<Pose2>(m, "Pose2")
      .def(py::init<>())
      .def(py::init<double, double, double>(),
           py::arg("x_m") = 0.0, py::arg("y_m") = 0.0, py::arg("yaw_rad") = 0.0)
      .def_readwrite("x_m", &Pose2::x_m)
      .def_readwrite("y_m", &Pose2::y_m)
      .def_readwrite("yaw_rad", &Pose2::yaw_rad);

  py::class_<VehicleDimensions>(m, "VehicleDimensions")
      .def(py::init<>())
      .def(py::init<double, double>(),
           py::arg("length_m") = 4.5, py::arg("width_m") = 2.0)
      .def_readwrite("length_m", &VehicleDimensions::length_m)
      .def_readwrite("width_m", &VehicleDimensions::width_m);

  m.def("obb_corners", &obb_corners, py::arg("x"), py::arg("y"), py::arg("yaw_rad"),
        py::arg("length_m"), py::arg("width_m"));

  m.def("obb_clearance",
        [](double ax, double ay, double ayaw, double al, double aw,
           double bx, double by, double byaw, double bl, double bw) {
          validate_obb_args(ax, ay, ayaw, al, aw, bx, by, byaw, bl, bw);
          return obb_clearance(ax, ay, ayaw, al, aw, bx, by, byaw, bl, bw);
        },
        py::arg("ax"), py::arg("ay"), py::arg("ayaw"), py::arg("al"), py::arg("aw"),
        py::arg("bx"), py::arg("by"), py::arg("byaw"), py::arg("bl"), py::arg("bw"));

  m.def("obb_overlap",
        [](double ax, double ay, double ayaw, double al, double aw,
           double bx, double by, double byaw, double bl, double bw, double tol) {
          validate_obb_args(ax, ay, ayaw, al, aw, bx, by, byaw, bl, bw);
          require_finite(tol, "tol");
          if (tol < 0.0) {
            throw py::value_error("tol must be >= 0");
          }
          return obb_overlap(ax, ay, ayaw, al, aw, bx, by, byaw, bl, bw, tol);
        },
        py::arg("ax"), py::arg("ay"), py::arg("ayaw"), py::arg("al"), py::arg("aw"),
        py::arg("bx"), py::arg("by"), py::arg("byaw"), py::arg("bl"), py::arg("bw"),
        py::arg("tol") = 1e-9);

  m.def("obb_projected_clearance",
        [](double ax, double ay, double ayaw, double al, double aw,
           double bx, double by, double byaw, double bl, double bw) {
          validate_obb_args(ax, ay, ayaw, al, aw, bx, by, byaw, bl, bw);
          return obb_projected_clearance(ax, ay, ayaw, al, aw, bx, by, byaw, bl, bw);
        },
        py::arg("ax"), py::arg("ay"), py::arg("ayaw"), py::arg("al"), py::arg("aw"),
        py::arg("bx"), py::arg("by"), py::arg("byaw"), py::arg("bl"), py::arg("bw"));

  m.def("swept_obb_overlap",
        [](const Pose2& prev_a, const Pose2& curr_a, const VehicleDimensions& dims_a,
           const Pose2& prev_b, const Pose2& curr_b, const VehicleDimensions& dims_b,
           int samples, double tol) {
          require_positive(dims_a.length_m, "dims_a.length_m");
          require_positive(dims_a.width_m, "dims_a.width_m");
          require_positive(dims_b.length_m, "dims_b.length_m");
          require_positive(dims_b.width_m, "dims_b.width_m");
          if (samples <= 0) {
            throw py::value_error("samples must be > 0");
          }
          require_finite(tol, "tol");
          return swept_obb_overlap(prev_a, curr_a, dims_a, prev_b, curr_b, dims_b,
                                   samples, tol);
        },
        py::arg("prev_a"), py::arg("curr_a"), py::arg("dims_a"),
        py::arg("prev_b"), py::arg("curr_b"), py::arg("dims_b"),
        py::arg("samples") = 12, py::arg("tol") = 1e-9);

  m.def("uncertainty_radius",
        [](double cxx, double cxy, double cyy, double k) {
          require_finite(cxx, "cxx");
          require_finite(cxy, "cxy");
          require_finite(cyy, "cyy");
          require_finite(k, "k");
          return uncertainty_radius(cxx, cxy, cyy, k);
        },
        py::arg("cxx"), py::arg("cxy"), py::arg("cyy"), py::arg("k") = 2.0);

  py::class_<BatchEvalSpec>(m, "BatchEvalSpec")
      .def(py::init<>())
      .def_readwrite("ego_x_m", &BatchEvalSpec::ego_x_m)
      .def_readwrite("ego_y_m", &BatchEvalSpec::ego_y_m)
      .def_readwrite("ego_l_m", &BatchEvalSpec::ego_l_m)
      .def_readwrite("ego_w_m", &BatchEvalSpec::ego_w_m)
      .def_readwrite("safety_margin_m", &BatchEvalSpec::safety_margin_m)
      .def_readwrite("target_speed_m_s", &BatchEvalSpec::target_speed_m_s)
      .def_readwrite("pedestrian_present", &BatchEvalSpec::pedestrian_present)
      .def_readwrite("lane_centers_y_m", &BatchEvalSpec::lane_centers_y_m)
      .def_readwrite("cand_states", &BatchEvalSpec::cand_states)
      .def_readwrite("cand_offsets", &BatchEvalSpec::cand_offsets)
      .def_readwrite("obj_ids", &BatchEvalSpec::obj_ids)
      .def_readwrite("obj_dims", &BatchEvalSpec::obj_dims)
      .def_readwrite("obj_static", &BatchEvalSpec::obj_static)
      .def_readwrite("obj_hyp_offsets", &BatchEvalSpec::obj_hyp_offsets)
      .def_readwrite("hyp_dt", &BatchEvalSpec::hyp_dt)
      .def_readwrite("hyp_offsets", &BatchEvalSpec::hyp_offsets)
      .def_readwrite("hyp_pos", &BatchEvalSpec::hyp_pos)
      .def_readwrite("hyp_vel", &BatchEvalSpec::hyp_vel)
      .def_readwrite("hyp_cov", &BatchEvalSpec::hyp_cov);

  py::class_<CandidateEvalResult>(m, "CandidateEvalResult")
      .def(py::init<>())
      .def_readonly("valid", &CandidateEvalResult::valid)
      .def_readonly("rejection_reason", &CandidateEvalResult::rejection_reason)
      .def_readonly("cost_collision_risk", &CandidateEvalResult::cost_collision_risk)
      .def_readonly("cost_separation_penalty", &CandidateEvalResult::cost_separation_penalty)
      .def_readonly("cost_progress_penalty", &CandidateEvalResult::cost_progress_penalty)
      .def_readonly("cost_speed_error", &CandidateEvalResult::cost_speed_error)
      .def_readonly("cost_comfort_accel", &CandidateEvalResult::cost_comfort_accel)
      .def_readonly("cost_comfort_jerk", &CandidateEvalResult::cost_comfort_jerk)
      .def_readonly("cost_lane_deviation", &CandidateEvalResult::cost_lane_deviation)
      .def_readonly("cost_invalid", &CandidateEvalResult::cost_invalid)
      .def_readonly("cost_total", &CandidateEvalResult::cost_total)
      .def_readonly("min_separation_m", &CandidateEvalResult::min_separation_m)
      .def_readonly("min_ttc_s", &CandidateEvalResult::min_ttc_s);

  m.def("evaluate_candidates_batch",
        [](const BatchEvalSpec& spec) {
          validate_spec(spec);
          return evaluate_candidates_batch(spec);
        },
        py::arg("spec"));
}
