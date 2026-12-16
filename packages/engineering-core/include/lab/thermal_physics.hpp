#pragma once

#include "lab/conformal_volume_mesher.hpp"
#include "lab/nonlinear_fea.hpp"

#include <array>
#include <limits>
#include <string>
#include <vector>

namespace lab {

struct StructuralMaterialSpec {
    std::string id;
    std::string name;
    std::string category;
    std::string version = "1.0";
    std::string source;
    std::string provenance_status = "UNVERIFIED_ESTIMATE";
    double density_kg_m3 = 0.0;
    double youngs_modulus_pa = 0.0;
    double poisson_ratio = 0.0;
    double yield_strength_pa = 0.0;
    double ultimate_strength_pa = 0.0;
    double thermal_expansion_per_k = std::numeric_limits<double>::quiet_NaN();
    double thermal_conductivity_w_mk = std::numeric_limits<double>::quiet_NaN();
    double specific_heat_j_kgk = std::numeric_limits<double>::quiet_NaN();
    double min_service_temp_c = std::numeric_limits<double>::quiet_NaN();
    double max_service_temp_c = std::numeric_limits<double>::quiet_NaN();
    double reference_temp_c = 25.0;
};

bool lookup_structural_material(const std::string &material_id, StructuralMaterialSpec &out_spec);

bool validate_structural_material(
    const StructuralMaterialSpec &spec,
    double operating_temp_c,
    bool require_thermal_props,
    std::string &out_reason);

bool compute_isotropic_moduli(
    double youngs_modulus_pa,
    double poisson_ratio,
    double &out_shear_modulus_pa,
    double &out_bulk_modulus_pa,
    std::string &out_reason);

bool evaluate_structural_material_at_temp(
    const StructuralMaterialSpec &spec,
    double operating_temp_c,
    bool require_thermal_props,
    StructuralMaterialSpec &out_spec,
    std::string &out_reason);

enum class ThermalBcType1d {
    DirichletTemp = 0,
    NeumannHeatFlux = 1, // Positive flux q_in enters the solid [W/m^2]
    RobinConvection = 2, // q_in = h * (T_inf - T_wall) [W/m^2]
    Radiation = 3,       // q_in = eps * sigma_sb * (T_surr^4 - T_wall^4) [W/m^2]
};

struct ThermalBoundary1d {
    ThermalBcType1d type = ThermalBcType1d::DirichletTemp;
    double temp_k = 300.0;
    double flux_in_w_m2 = 0.0;
    double h_w_m2k = 0.0;
    double emissivity = 0.85;
};

struct SteadyConduction1dConfig {
    double length_m = 1.0;
    int n_elements = 20;
    double k0_w_mk = 167.0;
    double k_temp_coeff_per_k = 0.0; // k(T) = k0 * (1 + beta * (T - t_ref_k))
    double t_ref_k = 298.15;
    double volumetric_heat_w_m3 = 0.0;
    ThermalBoundary1d left_bc{};
    ThermalBoundary1d right_bc{};
    int max_iters = 60;
    double tol = 1e-10;
};

struct SteadyConduction1dResult {
    bool valid = false;
    bool converged = false;
    int iterations = 0;
    std::string termination_reason = "NOT_RUN";
    std::vector<double> x_m{};
    std::vector<double> temp_k{};
    double left_flux_in_w_m2 = 0.0;  // Heat entering at x=0 (+x direction: -k dT/dx)
    double right_flux_in_w_m2 = 0.0; // Heat entering at x=L (-x direction: +k dT/dx)
    double total_source_w_m2 = 0.0;
    double energy_balance_err_w_m2 = std::numeric_limits<double>::quiet_NaN();
    double min_temp_k = std::numeric_limits<double>::quiet_NaN();
    double max_temp_k = std::numeric_limits<double>::quiet_NaN();
};

SteadyConduction1dResult solve_steady_heat_conduction_1d(const SteadyConduction1dConfig &cfg);

struct TransientThermal1dConfig {
    double length_m = 0.1;
    int n_elements = 16;
    double rho_kg_m3 = 2700.0;
    double cp_j_kgk = 896.0;
    double k0_w_mk = 167.0;
    double k_temp_coeff_per_k = 0.0;
    double t_ref_k = 298.15;
    double initial_temp_k = 350.0;
    double volumetric_heat_w_m3 = 0.0;
    ThermalBoundary1d left_bc{ThermalBcType1d::NeumannHeatFlux, 300.0, 0.0, 0.0, 0.0};
    ThermalBoundary1d right_bc{ThermalBcType1d::RobinConvection, 300.0, 0.0, 25.0, 0.0};
    double dt_s = 0.5;
    int n_steps = 100;
    double theta_scheme = 0.5; // 0.5 = Crank-Nicolson, 1.0 = Backward Euler
};

struct TransientThermal1dResult {
    bool valid = false;
    bool converged = false;
    std::string termination_reason = "NOT_RUN";
    double final_time_s = 0.0;
    std::vector<double> x_m{};
    std::vector<double> final_temp_k{};
    double mean_temp_k = std::numeric_limits<double>::quiet_NaN();
    double stored_energy_change_j_m2 = std::numeric_limits<double>::quiet_NaN();
    double net_boundary_and_source_energy_j_m2 = std::numeric_limits<double>::quiet_NaN();
    double energy_conservation_err_j_m2 = std::numeric_limits<double>::quiet_NaN();
    double min_temp_k = std::numeric_limits<double>::quiet_NaN();
    double max_temp_k = std::numeric_limits<double>::quiet_NaN();
};

TransientThermal1dResult solve_transient_heat_conduction_1d(const TransientThermal1dConfig &cfg);

struct Thermal3dConfig {
    double k_w_mk = 167.0;
    std::vector<double> elem_k_w_mk{}; // Optional per-element conductivity for heterogeneous regions
    double volumetric_heat_w_m3 = 0.0;
    std::vector<int> fixed_temp_face_ids{};
    std::vector<double> fixed_temp_face_values_k{};
    std::vector<int> convection_face_ids{};
    std::vector<double> convection_h_w_m2k{};
    std::vector<double> convection_t_inf_k{};
    std::vector<int> prescribed_flux_face_ids{};
    std::vector<double> prescribed_flux_w_m2{}; // Positive flux enters the solid boundary [W/m^2]
};

struct Thermal3dResult {
    bool valid = false;
    bool converged = false;
    std::string termination_reason = "NOT_RUN";
    std::string thermal_conductivity_model = "HOMOGENEOUS_ISOTROPIC_3D_STEADY";
    int n_nodes = 0;
    int n_elements = 0;
    double min_temp_k = std::numeric_limits<double>::quiet_NaN();
    double max_temp_k = std::numeric_limits<double>::quiet_NaN();
    double max_heat_flux_w_m2 = 0.0;
    double linear_rel_residual = std::numeric_limits<double>::quiet_NaN();
    double free_node_residual_l2_w = std::numeric_limits<double>::quiet_NaN();
    double q_volumetric_gen_w = 0.0;
    double q_prescribed_flux_in_w = 0.0;
    double q_convection_out_w = 0.0;
    double q_dirichlet_in_w = 0.0;
    double q_dirichlet_out_w = 0.0;
    double q_dirichlet_reaction_w = 0.0;
    double energy_balance_error_w = std::numeric_limits<double>::quiet_NaN();
    double net_boundary_plus_gen_w = std::numeric_limits<double>::quiet_NaN();
    std::vector<double> nodal_temp_k{};
    std::vector<double> elem_temp_k{};
};

Thermal3dResult solve_solid_heat_conduction_3d(
    const ConformalFeaMesh &mesh,
    const Thermal3dConfig &cfg);

struct CltLaminateResult {
    bool valid = false;
    std::string termination_reason = "NOT_RUN";
    double total_thickness_m = 0.0;
    double A[3][3]{};
    double B[3][3]{};
    double D[3][3]{};
    double N_th_n_m[3]{};
    double M_th_n[3]{};
    double b_coupling_frobenius_norm = 0.0;
    bool is_symmetric_layup = false;
    double ex_eff_pa = 0.0;
    double ey_eff_pa = 0.0;
    double gxy_eff_pa = 0.0;
    bool interlaminar_shear_available = false;
    std::string interlaminar_shear_status = "UNAVAILABLE_3D_TRANSVERSE_ILSS_NOT_MODELED_BY_2D_CLT";
    std::vector<PlyFailureSummary> ply_checks{};
};

CltLaminateResult evaluate_clt_laminate(
    const std::vector<CompositePlySpec> &plies,
    const std::array<double, 3> &midplane_strain,
    const std::array<double, 3> &curvature_1_m,
    double delta_temp_c);

struct SdofDynamicConfig {
    double mass_kg = 1.0;
    double stiffness_n_m = 100.0;
    double damping_ns_m = 0.0;
    double u0_m = 0.01;
    double v0_m_s = 0.0;
    double constant_force_n = 0.0;
    double dt_s = 0.001;
    int n_steps = 2000;
};

struct SdofDynamicResult {
    bool valid = false;
    std::string termination_reason = "NOT_RUN";
    double natural_freq_hz = 0.0;
    double damped_freq_hz = 0.0;
    double damping_ratio = 0.0;
    double final_u_m = 0.0;
    double final_v_m_s = 0.0;
    double max_abs_u_m = 0.0;
    double initial_mechanical_energy_j = 0.0;
    double final_mechanical_energy_j = 0.0;
    double energy_conservation_rel_err = std::numeric_limits<double>::quiet_NaN();
};

SdofDynamicResult solve_sdof_newmark_dynamics(const SdofDynamicConfig &cfg);

} // namespace lab
