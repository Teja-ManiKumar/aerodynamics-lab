#include "lab/solver_upgrades_g04_g30.hpp"

#include <cmath>
#include <cstdio>
#include <numbers>

#define CHECK(cond) do { if (!(cond)) { std::fprintf(stderr, "CHECK FAILED: %s (line %d)\n", #cond, __LINE__); return 1; } } while (0)

int main() {
    // G04: Transported gamma - Re_theta transition across turbulence intensity
    const auto tr_low = lab::solve_gamma_retheta_transition(3.0e6, 0.25, 80);
    const auto tr_high = lab::solve_gamma_retheta_transition(3.0e6, 2.50, 80);
    std::printf("G04_TRANSITION xtr(0.25%%)=%.3f xtr(2.50%%)=%.3f gammaTE=%.2f\n",
                tr_low.transition_x_c, tr_high.transition_x_c, tr_high.gamma_te);
    CHECK(tr_low.valid && tr_high.valid && tr_high.transition_x_c < tr_low.transition_x_c);

    // G05: NACA 0012 experimental stall curve correlation
    const auto pol = lab::validate_naca0012_stall_polar();
    std::printf("G05_NACA0012 rmse=%.4f peakCL=%.3f alphaStall=%.1fdeg stall=%d\n",
                pol.linear_rmse, pol.peak_cl_pred, pol.stall_angle_pred_deg, pol.stall_captured ? 1 : 0);
    CHECK(pol.valid && pol.stall_captured);

    // G06: MUSCL + HLLC Riemann Sod Shock Tube & Supersonic Wedge Oblique Shock
    const auto shk = lab::solve_muscl_hllc_shock_and_wedge(180, 2.5, 15.0);
    std::printf("G06_HLLC_SHOCK l1=%.4f mass_err=%.2e beta=%.2fdeg p2/p1=%.2f\n",
                shk.sod_rho_l1_error, shk.sod_mass_conserved_err, shk.oblique_beta_analytic_deg, shk.oblique_p2_p1_analytic);
    CHECK(shk.valid && shk.shock_verified);
    // With gamma=1.4, M=2 and beta=45 degrees, tan(theta)=5/19 and Mn^2=2.
    const double theta = std::atan(5.0 / 19.0) * 180.0 / std::numbers::pi;
    const auto weak = lab::solve_muscl_hllc_shock_and_wedge(180, 2.0, theta);
    CHECK(std::abs(weak.oblique_beta_analytic_deg - 45.0) < 1e-8);
    CHECK(std::abs(weak.oblique_p2_p1_analytic - 13.0 / 6.0) < 1e-8);
    CHECK(!std::isfinite(weak.oblique_beta_num_deg) && !std::isfinite(weak.oblique_p2_p1_num));
    for (const auto &unsupported : {
            lab::solve_muscl_hllc_shock_and_wedge(180, 0.0529, 13.5),
            lab::solve_muscl_hllc_shock_and_wedge(180, 1.25, 13.5),
            lab::solve_muscl_hllc_shock_and_wedge(180, 2.0, -1.0),
            lab::solve_muscl_hllc_shock_and_wedge(180, NAN, 10.0)}) {
        CHECK(unsupported.shock_verified);  // The independent Sod check still runs.
        CHECK(!unsupported.valid);
        CHECK(!std::isfinite(unsupported.oblique_beta_analytic_deg));
        CHECK(!std::isfinite(unsupported.oblique_p2_p1_analytic));
    }

    // G26: Conservative Mortar/RBF Load Transfer (Exact Force & Moment Conservation)
    const auto mtr = lab::verify_mortar_load_conservation(48, 30);
    std::printf("G26_MORTAR dF=%.2eN dM=%.2eNm conserved=%d\n",
                mtr.force_conservation_err_n, mtr.moment_conservation_err_nm, mtr.conserved ? 1 : 0);
    CHECK(mtr.valid && mtr.conserved);

    // G29: Generalized FEA Eigenvalue Buckling vs Euler exact
    const auto bck = lab::solve_fe_eigenvalue_buckling(1.2, 420.0, 12);
    std::printf("G29_EIGEN_BUCKLE P_fe=%.2fN P_euler=%.2fN err=%.4f%%\n",
                bck.p_crit_fe_n, bck.p_crit_euler_n, bck.buckling_rel_error_pct);
    CHECK(bck.valid && bck.converged);

    // G30: ASTM E1049 4-Point Rainflow Fatigue Spectrum + Goodman + Miner
    const auto rf = lab::evaluate_rainflow_fatigue_spectrum({20.0, 220.0, 40.0, 160.0, 90.0, 280.0, 15.0, 190.0, 30.0}, 520.0);
    std::printf("G30_RAINFLOW cycles=%d maxR=%.1fMPa D=%.3e life=%.1f flights\n",
                rf.total_cycles, rf.max_range_mpa, rf.miner_damage_sum, rf.spectrum_life_flights);
    CHECK(rf.valid && rf.safe_life_ok && rf.total_cycles >= 3);

    return 0;
}
