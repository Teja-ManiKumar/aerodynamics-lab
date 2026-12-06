#pragma once

#include <limits>
#include <string>
#include <vector>

namespace lab {

struct RichardsonOrderAssessment {
    double observed_order_p = std::numeric_limits<double>::quiet_NaN();
    bool monotone_convergent = false;
    bool oscillatory = false;
    bool divergent = false;
    std::string regime = "unknown";
};

RichardsonOrderAssessment assess_richardson_order(double f_fine, double f_med, double f_coarse, double r = 1.5);
RichardsonOrderAssessment assess_richardson_order_unequal(double f_fine, double f_med, double f_coarse, double r21, double r32);

struct MmsGridLevel {
    int nx = 0;
    double h = 0.0;
    double l2_error = 0.0;
    double linf_error = 0.0;
};

struct MmsOrderReport {
    bool valid = false;
    bool passed = false;
    bool scalar_linear_solver_only = false;
    std::string equation_family;
    double observed_order_l2 = 0.0;
    double theoretical_order = 2.0;
    std::vector<MmsGridLevel> levels;
};

struct GciStudyReport {
    bool valid = false;
    bool passed = false;
    bool iterative_converged = true;
    std::string benchmark_name;
    double qoi_coarse = 0.0;
    double qoi_medium = 0.0;
    double qoi_fine = 0.0;
    double extrapolated_value = 0.0;
    double observed_order_p = 0.0;
    double r21 = 1.5;
    double r32 = 1.5;
    double gci_fine_pct = 0.0;
    double asymptotic_ratio = 1.0;
    double mass_imbalance_pct = 0.0;
    double momentum_imbalance_pct = 0.0;
    std::string convergence_regime = "unknown";
    std::string blocker_reason{};
    bool monotone_convergent = false;
    bool solver_gci_valid = false;
    bool has_independent_reference = false;
    bool discretization_only = true;
    double reference_value = 0.0;
    double error_vs_reference_pct = -1.0;
};

struct DirectCfdVerificationSuite {
    bool all_passed = false;
    MmsOrderReport viscous_uniform_flow;
    MmsOrderReport viscous_couette_flow;
    MmsOrderReport viscous_poiseuille_flow;
    MmsOrderReport viscous_3d_ns_mms;
    MmsOrderReport rans_uniform_flow;
    MmsOrderReport rans_1d_sod_shock_tube;
};

struct CanonicalVvDossier {
    bool all_passed = false;
    bool core_math_and_conservation_passed = false;
    MmsOrderReport cfd_poisson_mms;
    MmsOrderReport fea_elastic_mms;
    DirectCfdVerificationSuite direct_cfd_checks;
    GciStudyReport nasa_tmr_flat_plate;
    GciStudyReport nasa_tm4074_naca0012;
    GciStudyReport onera_m6_wing;
    GciStudyReport nafems_le1_membrane;
    double conservation_mass_error_pct = 0.0;
    double conservation_momentum_error_pct = 0.0;
    bool conservation_ok = false;
    bool restart_bit_exact_ok = false;
    bool rans_restart_bit_exact_ok = false;
    bool negative_ckpt_rejected_ok = false;
    std::string markdown_summary;
    std::string json_summary;
};

// Formal 4-grid MMS verification of linear scalar convection-diffusion Poisson solver (BiCGSTAB only).
MmsOrderReport run_cfd_mms_order_verification();

// Direct mathematical & analytical verification through production fluid solvers (viscous_3d_cfd & unstructured_compressible_rans).
DirectCfdVerificationSuite run_direct_cfd_solver_verification();

// Formal multi-grid MMS verification of 3D elasticity discretization (H8 & C3D10).
MmsOrderReport run_fea_mms_order_verification();

// Run complete mathematical + canonical benchmark verification dossier (MMS + 3-grid GCI + NAFEMS + NASA/ONERA).
CanonicalVvDossier run_canonical_vv_dossiers();

// Export full machine-readable JSON diagnostics (domain, grid spacing, forces, residuals, clamps, conservation) for both wing GCI studies.
bool export_vv_wing_studies_json(const std::string &out_path);

} // namespace lab
