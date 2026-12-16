#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace lab {

struct BatteryPack3dResult {
    bool valid = false;
    int total_cells = 0;
    int propagated_runaway_cells = 0;
    double trigger_cell_peak_c = 0.0;
    double neighbor_cell_peak_c = 0.0;
    double far_cell_peak_c = 0.0;
    double pack_terminal_v = 0.0;
    bool propagation_resolved = false;
};

struct Sph3dTankResult {
    bool valid = false;
    int particles = 0;
    std::array<double, 3> impulse_ns{0.0, 0.0, 0.0};
    double fluid_peak_temp_k = 0.0;
    double wall_final_temp_k = 0.0;
    bool contained_and_coupled = false;
};

struct RayTracedS2sResult {
    bool valid = false;
    int surfaces = 0;
    int rays_traced = 0;
    int escaped_rays = 0;
    int unenclosed_patches = 0;
    double max_row_sum_err = 1.0;
    double reciprocity_err = 1.0;
    double max_heat_flux_w_m2 = 0.0;
    double max_radiosity_residual_w_m2 = 1.0;
    bool radiosity_converged = false;
    std::string enclosure_status = "UNINITIALIZED";
};

struct ChemkinSpeciesResult {
    bool valid = false;
    int species_count = 6;
    double flame_temp_k = 0.0;
    double final_co_ppm = 0.0;
    double final_co2_mass_frac = 0.0;
    double final_h2o_mass_frac = 0.0;
    double mass_conservation_err = 1.0;
    bool converged = false;
};

struct MotorEmLossResult {
    bool valid = false;
    int mesh_dofs = 0;
    double peak_b_tesla = 0.0;
    double copper_loss_w = 0.0;
    double steinmetz_core_loss_w = 0.0;
    double total_em_loss_w = 0.0;
    double em_efficiency_pct = 0.0;
};

// Coupled 3D Finite-Volume Battery Pack Newman P2D + Arrhenius Thermal Runaway Propagation
BatteryPack3dResult solve_newman_p2d_thermal_abuse_3d(
    int nx_cells = 4,
    int ny_cells = 3,
    int nz_cells = 2,
    double c_rate = 5.0,
    double fault_heat_w = 65.0);

// 3D (x, y, z) Weakly-Compressible SPH Slosh + Wall CHT Inside Arbitrary Bounded CAD Geometry
Sph3dTankResult solve_sph_cht_coupled_3d(
    const std::vector<std::array<float, 3>> &tank_verts,
    const std::vector<std::uint32_t> &tank_indices,
    int n_particles = 216,
    std::array<double, 3> accel_m_s2 = {4.5, 2.2, -9.81});

// 3D BVH Monte-Carlo Ray-Traced View Factor Matrix & Full N-Surface Radiosity Solve on Arbitrary Geometry
RayTracedS2sResult solve_s2s_radiation_enclosure_3d(
    const std::vector<std::array<float, 3>> &verts,
    const std::vector<std::uint32_t> &indices,
    const std::vector<int> &patch_ids,
    double t_hot_k = 980.0,
    double t_cold_k = 320.0,
    double emissivity = 0.85,
    int rays_per_patch = 240);

// 6-Species (CH4/O2/CO/CO2/H2O/N2) Finite-Rate Arrhenius + NASA-7 Thermodynamic Combustion
ChemkinSpeciesResult solve_multispecies_chemkin_flame(double equivalence_ratio = 0.85, double inlet_t_k = 620.0);

// 3D Stator Vector-Potential Poisson Sparse EM Solve + Steinmetz Iron Hysteresis/Eddy & Copper Loss
MotorEmLossResult solve_3d_motor_em_losses(double stator_od_mm = 68.0, double current_rms_a = 28.0, double elec_freq_hz = 420.0);

} // namespace lab
