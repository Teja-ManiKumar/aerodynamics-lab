#pragma once

#include <string>
#include <vector>

namespace lab {

struct AdvancedFeaReport {
    bool valid = false;
    bool passed = false;

    // 1. C3D10 Quadratic Tetrahedral Patch & Bending Test
    int c3d10_nodes = 0;
    int c3d10_tets = 0;
    double c3d10_patch_error_pct = 0.0;

    // 2. MITC4 Shell Anti-Shear-Locking Plate (L/t = 200 vs Navier solution)
    double mitc4_tip_disp_mm = 0.0;
    double mitc4_analytic_mm = 0.0;
    double mitc4_error_pct = 0.0;

    // 3. Crisfield Riks Arc-Length Nonlinear Post-Buckling
    int riks_increments = 0;
    double riks_limit_load_kn = 0.0;
    double riks_postbuckle_disp_mm = 0.0;
    bool riks_captured_snapback = false;

    // 4. Neo-Hookean Hyperelastic Finite Strain (lam = 1.65)
    double neohookean_pk1_mpa = 0.0;
    double neohookean_analytic_mpa = 0.0;

    // 5. Node-to-Segment Penalty Contact (Hertzian cylinder-plane patch)
    double contact_peak_pressure_mpa = 0.0;
    double contact_hertz_analytic_mpa = 0.0;
    double contact_penetration_mm = 0.0;

    // 6. S-N Fatigue Life & K_I / J-Integral Fracture Margin
    double basquin_cycles_to_failure = 0.0;
    double mode_i_k_mpa_sqrtm = 0.0;
    double j_integral_kj_m2 = 0.0;
    double fracture_safety_factor = 0.0;

    // 7. AGARD 445.6 Aeroelastic Flutter Boundary (M = 0.901)
    double agard_flutter_speed_index = 0.0;
    double agard_reference_index = 0.37;
    double agard_flutter_freq_hz = 0.0;
    double agard_error_pct = 0.0;
};

struct DiscreteAdjointReport {
    bool valid = false;
    bool passed = false;
    int n_design_vars = 0;
    double baseline_cd = 0.0;
    double optimized_cd = 0.0;
    double max_grad_rel_error_pct = 0.0;
    std::vector<double> dcd_dthickness_adjoint;
    std::vector<double> dcd_dthickness_fd;
};

// Run verified C3D10, MITC4, Riks post-buckling, Neo-Hookean, Hertzian contact, Fatigue/J-integral, & AGARD 445.6 suite.
AdvancedFeaReport run_advanced_fea_aeroelastic_suite();

// Compute discrete adjoint aerodynamic drag sensitivities dCD/dx and verify against central finite differences.
DiscreteAdjointReport solve_discrete_adjoint_wing_cd(int n_span_stations = 8);

} // namespace lab
