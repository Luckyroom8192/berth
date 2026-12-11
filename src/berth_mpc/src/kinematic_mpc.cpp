#include "berth_mpc/kinematic_mpc.hpp"

#include <osqp.h>

#include <algorithm>
#include <utility>
#include <vector>

namespace berth::mpc {

namespace {

struct CscMatrix {
  std::vector<c_float> x;
  std::vector<c_int> i;
  std::vector<c_int> p;
};

using ColumnEntries = std::vector<std::vector<std::pair<c_int, c_float>>>;

CscMatrix packCsc(const ColumnEntries& cols) {
  CscMatrix m;
  m.p.resize(cols.size() + 1);
  for (std::size_t c = 0; c < cols.size(); ++c) {
    m.p[c] = static_cast<c_int>(m.x.size());
    for (const auto& [row, val] : cols[c]) {
      m.i.push_back(row);
      m.x.push_back(val);
    }
  }
  m.p[cols.size()] = static_cast<c_int>(m.x.size());
  return m;
}

}  // namespace

KinematicMpc::KinematicMpc(const MpcConfig& config) : cfg_(config) {}

bool KinematicMpc::isDockReached(const Pose2D& current, const Pose2D& dock) const {
  const Eigen::Vector3d e = toLocalError(current, dock);
  return e(0) >= -cfg_.dock_max_undershoot &&
         e(0) <= cfg_.dock_max_overshoot &&
         std::abs(e(1)) <= cfg_.dock_lateral_tol &&
         std::abs(e(2)) <= cfg_.dock_yaw_tol;
}

SolveResult KinematicMpc::solve(
    const Pose2D& current,
    const Control& prev_cmd,
    const std::vector<RefPoint>& ref,
    bool docking) const {
  const int N = cfg_.horizon;
  const double dt = cfg_.dt;
  if (N <= 0 || dt <= 0.0 || ref.size() < static_cast<std::size_t>(N + 1)) {
    return {};
  }

  const int sIdx = 3 * (N + 1) + 2 * N;
  const int n_vars = sIdx + (docking ? 1 : 0);
  const auto xIdx = [](int k) { return 3 * k; };
  const auto uIdx = [N](int k) { return 3 * (N + 1) + 2 * k; };

  // Diagonal quadratic objective: 0.5 * z^T P z + q^T z
  const double qx = docking ? cfg_.dock_q_x : cfg_.q_x;
  const double qy = docking ? cfg_.dock_q_y : cfg_.q_y;
  const double qyaw = docking ? cfg_.dock_q_yaw : cfg_.q_yaw;

  ColumnEntries P_cols(n_vars);
  std::vector<c_float> q(n_vars, 0.0);
  auto setDiagP = [&](int idx, double w) {
    P_cols[idx].emplace_back(static_cast<c_int>(idx), static_cast<c_float>(w));
  };

  for (int k = 0; k <= N; ++k) {
    const double scale = (k == N) ? cfg_.terminal_scale : 1.0;
    setDiagP(xIdx(k) + 0, scale * qx);
    setDiagP(xIdx(k) + 1, scale * qy);
    setDiagP(xIdx(k) + 2, scale * qyaw);
  }
  for (int k = 0; k < N; ++k) {
    setDiagP(uIdx(k) + 0, cfg_.r_v);
    setDiagP(uIdx(k) + 1, cfg_.r_omega);
    q[uIdx(k) + 0] = -cfg_.r_v * ref[k].v;
    q[uIdx(k) + 1] = -cfg_.r_omega * ref[k].omega;
  }

  if (docking) {
    setDiagP(sIdx, 5000.0);
    q[sIdx] = 500.0;
  }

  // Linear constraints: l <= A z <= u
  ColumnEntries A_cols(n_vars);
  std::vector<c_float> l;
  std::vector<c_float> u;
  c_int row = 0;

  auto addA = [&](c_int r, int col, double val) {
    if (val != 0.0) {
      A_cols[col].emplace_back(r, static_cast<c_float>(val));
    }
  };
  auto pushBounds = [&](double lo, double hi) {
    l.push_back(static_cast<c_float>(lo));
    u.push_back(static_cast<c_float>(hi));
    return row++;
  };

  // 1. Initial tracking error
  const Pose2D ref0{ref[0].x, ref[0].y, ref[0].yaw};
  const Eigen::Vector3d e0 = toLocalError(current, ref0);
  for (int j = 0; j < 3; ++j) {
    const c_int r = pushBounds(e0(j), e0(j));
    addA(r, xIdx(0) + j, 1.0);
  }

  // 2. Linearized unicycle error dynamics
  for (int k = 0; k < N; ++k) {
    const double vr = ref[k].v;
    const double wr = ref[k].omega;

    const c_int rx = pushBounds(-vr * dt, -vr * dt);
    addA(rx, xIdx(k) + 0, -1.0);
    addA(rx, xIdx(k) + 1, -wr * dt);
    addA(rx, xIdx(k + 1) + 0, 1.0);
    addA(rx, uIdx(k) + 0, -dt);

    const c_int ry = pushBounds(0.0, 0.0);
    addA(ry, xIdx(k) + 0, wr * dt);
    addA(ry, xIdx(k) + 1, -1.0);
    addA(ry, xIdx(k) + 2, -vr * dt);
    addA(ry, xIdx(k + 1) + 1, 1.0);

    const c_int rth = pushBounds(-wr * dt, -wr * dt);
    addA(rth, xIdx(k) + 2, -1.0);
    addA(rth, xIdx(k + 1) + 2, 1.0);
    addA(rth, uIdx(k) + 1, -dt);
  }

  // 3. Velocity limits (relaxed transiently if decelerating into dock speed)
  const double v_min = docking ? cfg_.dock_v_min : cfg_.v_min;
  const double v_max = docking ? cfg_.dock_v_max : cfg_.v_max;
  const double max_dv = cfg_.max_accel * dt;
  const double max_dw = cfg_.max_alpha * dt;

  for (int k = 0; k < N; ++k) {
    const double step_v_min = std::min(v_min, prev_cmd.v + (k + 1) * max_dv);
    const double step_v_max = std::max(v_max, prev_cmd.v - (k + 1) * max_dv);
    const c_int rv = pushBounds(step_v_min, step_v_max);
    addA(rv, uIdx(k) + 0, 1.0);

    const double step_w_min = std::min(-cfg_.omega_max, prev_cmd.omega + (k + 1) * max_dw);
    const double step_w_max = std::max(cfg_.omega_max, prev_cmd.omega - (k + 1) * max_dw);
    const c_int rw = pushBounds(step_w_min, step_w_max);
    addA(rw, uIdx(k) + 1, 1.0);
  }

  // 4. Acceleration limits
  for (int k = 0; k < N; ++k) {
    if (k == 0) {
      const c_int rv = pushBounds(prev_cmd.v - max_dv, prev_cmd.v + max_dv);
      addA(rv, uIdx(0) + 0, 1.0);

      const c_int rw = pushBounds(prev_cmd.omega - max_dw, prev_cmd.omega + max_dw);
      addA(rw, uIdx(0) + 1, 1.0);
    } else {
      const c_int rv = pushBounds(-max_dv, max_dv);
      addA(rv, uIdx(k - 1) + 0, -1.0);
      addA(rv, uIdx(k) + 0, 1.0);

      const c_int rw = pushBounds(-max_dw, max_dw);
      addA(rw, uIdx(k - 1) + 1, -1.0);
      addA(rw, uIdx(k) + 1, 1.0);
    }
  }

// 5. Softened longitudinal overshoot cap at dock stop points (s >= 0)
  if (docking) {
    const c_int rs = pushBounds(0.0, OSQP_INFTY);
    addA(rs, sIdx, 1.0);
    for (int k = 1; k <= N; ++k) {
      if (std::abs(ref[k].v) < 1e-4) {
        const c_int r = pushBounds(-OSQP_INFTY, cfg_.dock_max_overshoot);
        addA(r, xIdx(k) + 0, 1.0);
        addA(r, sIdx, -1.0);
      }
    }
  }

  CscMatrix P = packCsc(P_cols);
  CscMatrix A = packCsc(A_cols);

  OSQPData data{};
  data.n = static_cast<c_int>(n_vars);
  data.m = row;
  data.P = csc_matrix(data.n, data.n, static_cast<c_int>(P.x.size()),
                      P.x.data(), P.i.data(), P.p.data());
  data.q = q.data();
  data.A = csc_matrix(data.m, data.n, static_cast<c_int>(A.x.size()),
                      A.x.data(), A.i.data(), A.p.data());
  data.l = l.data();
  data.u = u.data();

  OSQPSettings settings{};
  osqp_set_default_settings(&settings);
  settings.verbose = 0;
  settings.eps_abs = 1e-4;
  settings.eps_rel = 1e-4;

  OSQPWorkspace* work = nullptr;
  SolveResult result{};
  if (osqp_setup(&work, &data, &settings) == 0 && work != nullptr) {
    osqp_solve(work);
    const c_int status = work->info->status_val;
    if (status == OSQP_SOLVED || status == OSQP_SOLVED_INACCURATE) {
      result.solved = true;
      result.cmd.v = work->solution->x[uIdx(0) + 0];
      result.cmd.omega = work->solution->x[uIdx(0) + 1];
    }
    osqp_cleanup(work);
  }

  // Free only the csc wrapper structs; std::vector owns the backing arrays.
  c_free(data.P);
  c_free(data.A);
  return result;
}

}  // namespace berth::mpc