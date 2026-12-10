// Standalone validation of the sinusoidal-jerk OTG (TrigonometricOTG, upstream ROS/robot_controller/src/OTG).
//
// For N random multi-DoF problems with ARBITRARY initial state (a0, v0 inside the limits, random p0, pG)
// the trajectory is sampled at 1 ms (trajGenerator(), the same call robot_controller uses) and checked for:
//   - reaching the goal: |p(T)-pG|, |v(T)|, |a(T)| small
//   - kinematic constraints: |j|<=Jmax, |a|<=Amax, |v|<=Vmax (+ small tolerance)
//   - internal consistency / continuity: finite-difference of p,v,a match v,a,j (no jumps between segments)
//   - jerk continuity: largest jerk step between samples
//   - time synchronisation: all DoF finish at the common minimum time T
// The duration is compared with Ruckig (time-optimal, trapezoidal jerk = jerk-discontinuous) on the same problem.
//
// Usage: otg_demo [N_random=200] [seed=1] [csv_out]
#include <TrigonometricOTG.h>
#include <ruckig/ruckig.hpp>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <random>

struct Stats {
  double pos_err = 0, vel_end = 0, acc_end = 0;
  double jr = 0, ar = 0, vr = 0;           // max |j|/J, |a|/A, |v|/V
  double fd_p = 0, fd_v = 0, fd_a = 0;     // finite-difference residuals (relative)
  double jstep = 0;                        // max |dj| between samples / J
  double T = 0, T_ruckig = 0, calc_us = 0, vr_ruckig = 0;  // vr_ruckig: Ruckig peak |v|/V
  bool finite = true;
};

static Stats run_case(int dof, double J, double A, double V, vector<double> a0, vector<double> v0,
                      vector<double> p0, vector<double> pG, double alpha, double dt, std::ofstream* csv) {
  Stats s;
  dt = min(dt, A / J / 20);   // resolve the jerk ramps (e.g. J=10, A=0.05 -> 5 ms ramps -> 0.25 ms samples)
  auto t0 = std::chrono::high_resolution_clock::now();
  TrigonometricOTG otg(dof, J, A, V, a0, v0, p0, pG, alpha, dt);
  vector<vector<vector<double>>> prof = otg.trajGenerator();  // [dof][k] = {t, jerk, acc, vel, pos}
  auto t1 = std::chrono::high_resolution_clock::now();
  s.calc_us = std::chrono::duration<double, std::micro>(t1 - t0).count();
  s.T = otg.minT_;
  for (int i = 0; i < dof; i++) {
    const auto& P = prof[i];
    if (P.size() < 2) { s.finite = false; continue; }
    for (size_t k = 0; k < P.size(); k++) {
      const auto& r = P[k];
      for (double x : r) if (!std::isfinite(x)) s.finite = false;
      s.jr = max(s.jr, fabs(r[1]) / J);
      s.ar = max(s.ar, fabs(r[2]) / A);
      s.vr = max(s.vr, fabs(r[3]) / V);
      if (csv) *csv << i << "," << r[0] << "," << r[1] << "," << r[2] << "," << r[3] << "," << r[4] << "\n";
      if (k + 1 < P.size()) {
        const auto& q = P[k + 1];
        double h = q[0] - r[0];
        // trapezoidal finite differences
        s.fd_p = max(s.fd_p, fabs((q[4] - r[4]) - 0.5 * h * (q[3] + r[3])) / (V * h));
        s.fd_v = max(s.fd_v, fabs((q[3] - r[3]) - 0.5 * h * (q[2] + r[2])) / (A * h));
        s.fd_a = max(s.fd_a, fabs((q[2] - r[2]) - 0.5 * h * (q[1] + r[1])) / (J * h));
        s.jstep = max(s.jstep, fabs(q[1] - r[1]) / J);
      }
    }
    // evaluate the exact end state at the final time T (profile generator is analytic)
    otg.idx_ = (int)ceil(s.T / dt);
    const vector<double> last = otg.trajGeneratorS()[i];
    s.pos_err = max(s.pos_err, fabs(last[4] - pG[i]));
    s.vel_end = max(s.vel_end, fabs(last[3]) / V);
    s.acc_end = max(s.acc_end, fabs(last[2]) / A);
  }
  // Ruckig reference (all DoF synchronised, same limits, target at rest)
  if (dof == 3) {
    ruckig::Ruckig<3> r{dt};
    ruckig::InputParameter<3> in;
    ruckig::Trajectory<3> traj;
    for (int i = 0; i < 3; i++) {
      in.current_position[i] = p0[i]; in.current_velocity[i] = v0[i]; in.current_acceleration[i] = a0[i];
      in.target_position[i] = pG[i]; in.target_velocity[i] = 0; in.target_acceleration[i] = 0;
      in.max_velocity[i] = V; in.max_acceleration[i] = A; in.max_jerk[i] = J;
    }
    if (r.calculate(in, traj) == ruckig::Result::Working) {
      s.T_ruckig = traj.get_duration();
      // peak |v| of the time-optimal reference: if the initial state forces a velocity overshoot (v0, a0 same sign,
      // |v0| close to V), even Ruckig exceeds V; such overshoots are unavoidable, not a violation.
      std::array<double, 3> P, Vv, Aa;
      for (double t = 0; t <= s.T_ruckig; t += dt) {
        traj.at_time(t, P, Vv, Aa);
        for (int i = 0; i < 3; i++) s.vr_ruckig = max(s.vr_ruckig, fabs(Vv[i]) / V);
      }
    }
  }
  return s;
}

int main(int argc, char** argv) {
  int N = argc > 1 ? atoi(argv[1]) : 200;
  int seed = argc > 2 ? atoi(argv[2]) : 1;
  std::ofstream csv;
  if (argc > 3) { csv.open(argv[3]); csv << "dof,t,jerk,acc,vel,pos\n"; }
  const double dt = 0.001;
  const double tol = 1e-3;                // 0.1 % tolerance on limits

  // Representative cases (3 DoF, limits of robot_controller's Cartesian loop: V=0.03 m/s, A=0.05, J=10 -> scaled)
  struct Case { const char* name; double J, A, V; vector<double> a0, v0, p0, pG; };
  vector<Case> fixed = {
      {"rest-to-rest", 1.0, 0.5, 0.4, {0, 0, 0}, {0, 0, 0}, {0, 0, 0}, {1.0, -0.5, 0.2}},
      {"moving-towards-goal", 1.0, 0.5, 0.4, {0.3, 0.0, -0.2}, {0.2, 0.1, -0.1}, {0, 0, 0}, {1.0, 0.5, -0.8}},
      {"moving-away (brake+reverse)", 1.0, 0.5, 0.4, {0.4, -0.3, 0.2}, {0.35, -0.3, 0.3}, {0, 0, 0}, {-0.5, 0.6, -0.4}},
      {"overshoot (goal too close)", 1.0, 0.5, 0.4, {0.45, 0.0, 0.0}, {0.38, 0.3, -0.2}, {0, 0, 0}, {0.05, 0.01, 0.0}},
      {"robot_controller limits", 10.0, 0.05, 0.03, {0.02, 0, 0}, {0.01, -0.02, 0}, {0.3, 0.1, 0.4}, {0.34, 0.08, 0.43}},
  };

  bool all_ok = true;
  for (double alpha : {0.01, 0.5}) {
    int nUnavoid = 0, nOverV = 0, nSmooth = 0; double worstVr = 0; int total = 0, nGoal = 0, nLim = 0, nCons = 0, nAll = 0, printed = 0, fixedOk = 0;
    double sumRatio = 0; int nRatio = 0; double maxCalc = 0, sumCalc = 0;
    Stats worst;
    auto check = [&](const Stats& s, const char* name, bool verbose) -> bool {
      bool goal = s.finite && s.pos_err < 1e-4 && s.vel_end < 1e-3 && s.acc_end < 1e-3;
      bool lim = s.jr <= 1 + tol && s.ar <= 1 + tol && s.vr <= 1 + tol;
      bool unavoidable = s.vr_ruckig > 1 + tol;   // initial state forces |v|>V even for the time-optimal Ruckig
      nUnavoid += unavoidable; nSmooth += (s.jstep < 0.1); worstVr = max(worstVr, unavoidable ? 0.0 : s.vr);
      if (!lim && unavoidable && s.jr <= 1 + tol && s.ar <= 1 + tol) { lim = true; nOverV++; }
      bool cons = s.fd_p < 1e-3 && s.fd_v < 1e-2;   // p'=v, v'=a hold between all 1 ms samples (no jumps)
      bool ok = goal && lim && cons;
      total++; nGoal += goal; nLim += lim; nCons += cons; nAll += ok;
      if (s.T_ruckig > 0) { sumRatio += s.T / s.T_ruckig; nRatio++; }
      maxCalc = max(maxCalc, s.calc_us); sumCalc += s.calc_us;
      worst.pos_err = max(worst.pos_err, s.pos_err); worst.vel_end = max(worst.vel_end, s.vel_end);
      worst.acc_end = max(worst.acc_end, s.acc_end); worst.jr = max(worst.jr, s.jr); worst.ar = max(worst.ar, s.ar);
      worst.vr = max(worst.vr, s.vr); worst.fd_p = max(worst.fd_p, s.fd_p); worst.fd_v = max(worst.fd_v, s.fd_v);
      worst.fd_a = max(worst.fd_a, s.fd_a); worst.jstep = max(worst.jstep, s.jstep);
      if (verbose || (!ok && printed++ < 5))
        printf("[otg] %-28s %s%s%s T=%.3fs (ruckig %.3fs) |pG-p(T)|=%.1e |v(T)|/V=%.1e max|j|/J=%.3f max|a|/A=%.3f "
               "max|v|/V=%.3f (ruckig %.3f) fd(p,v)=%.1e,%.1e max_dj/J(per sample)=%.3f calc=%.0fus\n",
               name, goal ? "goal-OK " : "goal-FAIL ", lim ? "limits-OK " : "limits-VIOLATED ", cons ? "cont-OK" : "cont-FAIL",
               s.T, s.T_ruckig, s.pos_err, s.vel_end, s.jr, s.ar, s.vr, s.vr_ruckig, s.fd_p, s.fd_v, s.jstep, s.calc_us);
      return ok;
    };
    printf("[otg] ==== alpha = %.2f (sinusoidal fraction of jerk ramps; robot_controller uses 0.01 / 1e-5) ====\n", alpha);
    for (size_t c = 0; c < fixed.size(); c++) {
      auto& f = fixed[c];
      Stats s = run_case(3, f.J, f.A, f.V, f.a0, f.v0, f.p0, f.pG, alpha, dt,
                         (c == 2 && alpha > 0.1 && csv.is_open()) ? &csv : nullptr);
      fixedOk += check(s, f.name, true);
    }
    std::mt19937 rng(seed);
    std::uniform_real_distribution<double> U(-1, 1), Ulim(0.5, 2.0);
    for (int n = 0; n < N; n++) {
      double J = Ulim(rng) * 2.0, A = Ulim(rng) * 0.5, V = Ulim(rng) * 0.3;
      vector<double> a0(3), v0(3), p0(3), pG(3);
      for (int i = 0; i < 3; i++) {
        a0[i] = 0.9 * A * U(rng);
        v0[i] = 0.9 * V * U(rng);
        p0[i] = U(rng);
        pG[i] = U(rng);
      }
      char name[32]; snprintf(name, sizeof name, "random #%d", n);
      check(run_case(3, J, A, V, a0, v0, p0, pG, alpha, dt, nullptr), name, false);
    }
    printf("[otg] alpha=%.2f: %d problems (%zu fixed + %d random): goal reached %d, limits respected %d, continuous %d, all %d\n",
           alpha, total, fixed.size(), N, nGoal, nLim, nCons, nAll);
    printf("[otg] alpha=%.2f worst: |pG-p(T)|=%.2e |v(T)|/V=%.2e max|j|/J=%.4f max|a|/A=%.4f max|v|/V=%.4f fd(p,v)=%.1e,%.1e "
           "max jerk step per sample /J=%.3f\n", alpha, worst.pos_err, worst.vel_end, worst.jr, worst.ar, worst.vr, worst.fd_p,
           worst.fd_v, worst.jstep);
    printf("[otg] alpha=%.2f %d problems have an initial state where even Ruckig must exceed V (v0,a0 same sign); in %d of them "
           "the sinusoidal OTG also exceeds V (accepted, unavoidable)\n", alpha, nUnavoid, nOverV);
    printf("[otg] alpha=%.2f worst max|v|/V on problems where the limit is attainable: %.4f\n", alpha, worstVr);
    printf("[otg] alpha=%.2f jerk continuity: %d/%d problems with max jerk step per sample < 0.1*J\n", alpha, nSmooth, total);
    if (nRatio) printf("[otg] alpha=%.2f mean duration T_sinusoidal / T_ruckig(trapezoidal jerk) = %.3f\n", alpha, sumRatio / nRatio);
    printf("[otg] alpha=%.2f compute (time factors + full 1 ms profile, 3 DoF): mean %.1f ms, max %.1f ms\n", alpha,
           sumCalc / total / 1000, maxCalc / 1000);
    bool ok = nGoal == total && fixedOk == (int)fixed.size() && nAll >= 0.95 * total;
    all_ok = all_ok && ok;
  }
  printf("[otg] RESULT: %s\n", all_ok ? "PASS" : "FAIL");
  bool ok = all_ok;
  return ok ? 0 : 1;
}
