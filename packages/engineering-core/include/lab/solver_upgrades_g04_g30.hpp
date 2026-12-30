#pragma once

#include <array>
#include <limits>
#include <string>
#include <vector>

namespace lab {

struct TransitionTransportResult {
    bool valid = false;
    double tu_pct = 1.0;
    double transition_x_c = 1.0;
    double re_theta_onset = 0.0;
    double gamma_te = 0.0;
    double cf_mean = 0.0;
    std::string coupling_classification = "1D_BOUNDARY_LAYER_CORRELATION_NOT_COUPLED_TO_3D_RANS";
    std::string model_scope_note =
        "Standalone 1D zero-pressure-gradient Langtry-Menter Re_theta correlation; not coupled to 3D Navier-Stokes.";
};

struct Naca0012PolarResult {
    bool valid = false;
    std::vector<double> alpha_deg;
    std::vector<double> cl_pred;
    std::vector<double> cl_exp;
    double linear_rmse = 1.0;
    double peak_cl_pred = 0.0;
    double stall_angle_pred_deg = 0.0;
    bool stall_captured = false;
};

struct ShockCapturingResult {
    bool valid = false;
    int nx_cells = 0;
    double sod_rho_l1_error = 1.0;
    double sod_mass_conserved_err = 1.0;
    double oblique_mach_inf = 2.5;
    double oblique_theta_deg = 15.0;
    // The numerical solver runs only the 1D Sod problem. There is no 2D wedge field.
    double oblique_beta_num_deg = std::numeric_limits<double>::quiet_NaN();
    double oblique_beta_analytic_deg = std::numeric_limits<double>::quiet_NaN();
    double oblique_p2_p1_num = std::numeric_limits<double>::quiet_NaN();
    double oblique_p2_p1_analytic = std::numeric_limits<double>::quiet_NaN();
    bool shock_verified = false;  // Sod density and mass checks only
};

struct MortarLoadResult {
    bool valid = false;
    int aero_faces = 0;
    int struct_nodes = 0;
    double total_aero_fz_n = 0.0;
    double total_struct_fz_n = 0.0;
    double force_conservation_err_n = 1.0;
    double moment_conservation_err_nm = 1.0;
    bool conserved = false;
};

struct EigenBucklingResult {
    bool valid = false;
    int n_elements = 0;
    double p_crit_fe_n = std::numeric_limits<double>::quiet_NaN();
    double p_crit_euler_n = std::numeric_limits<double>::quiet_NaN();
    double buckling_rel_error_pct = 100.0;
    bool negative_mode_detected = false;
    bool converged = false;
    std::string termination_reason = "NOT_RUN";
};

struct RainflowFatigueResult {
    bool valid = false;
    bool life_available = false;
    int total_cycles = 0;
    double max_range_mpa = 0.0;
    double miner_damage_sum = std::numeric_limits<double>::quiet_NaN();
    double spectrum_life_flights = std::numeric_limits<double>::quiet_NaN();
    bool safe_life_ok = false;
    std::string sn_curve_provenance = "UNSPECIFIED";
};

// G04: Langtry-Menter gamma - Re_theta_t transported transition solver along flat plate
TransitionTransportResult solve_gamma_retheta_transition(double reynolds_l = 3.0e6, double tu_pct = 1.0, int nx = 80);

// G05: NACA 0012 alpha sweep [0..18 deg] validated against Abbott & von Doenhoff experimental stall polar
Naca0012PolarResult validate_naca0012_stall_polar();

// G06: 1D Sod shock tube and an independent analytic attached weak-shock reference.
ShockCapturingResult solve_muscl_hllc_shock_and_wedge(int nx_sod = 160, double oblique_mach = 2.5, double wedge_deg = 15.0);

// G26: Exact Force & Moment Conserving Mortar / Wendland-C2 Load Transfer Verification
MortarLoadResult verify_mortar_load_conservation(int n_aero = 48, int n_struct = 30);

// G29: Generalized Eigenvalue Buckling (K + lambda K_G) phi = 0 on discretized column elements
EigenBucklingResult solve_fe_eigenvalue_buckling(double length_m = 1.2, double ei_nm2 = 420.0, int n_elems = 12);

// G30: ASTM E1049 4-Point Rainflow Cycle Counting + Goodman Mean Stress + Palmgren-Miner Damage
RainflowFatigueResult evaluate_rainflow_fatigue_spectrum(const std::vector<double> &stress_history_mpa, double uts_mpa = 520.0);

// Explicit S-N parameter variant: fails closed for damage/life when Basquin (sf_prime_mpa, b_exp) is absent/invalid
RainflowFatigueResult evaluate_rainflow_fatigue_with_sn(
    const std::vector<double> &stress_history_mpa,
    double uts_mpa,
    double sf_prime_mpa,
    double basquin_b_exp);

} // namespace lab
