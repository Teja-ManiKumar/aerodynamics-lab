#pragma once

#include "lab/conformal_volume_mesher.hpp"

#include <array>
#include <cstdint>
#include <vector>

namespace lab {

struct WrappedMosaicMeshResult {
    bool valid = false;
    int input_dirty_gaps = 0;
    int wrapped_surface_tris = 0;
    int hexcore_cells = 0;
    int prism_bl_cells = 0;
    int boundary_cut_cells = 0;
    int omp_threads = 1;
    double prism_y_plus = 0.0;
    bool watertight_sealed = false;
};

struct ConformalCfdSolveResult {
    bool valid = false;
    bool converged = false;
    int n_cells = 0;
    int n_faces = 0;
    double mass_flux_imbalance_pct = 100.0;
    double cl = 0.0;
    double cd = 0.0;
    double peak_suction_cp = 0.0;
    double max_vel_m_s = 0.0;
    std::vector<double> cell_p_pa;
    std::vector<std::array<double, 3>> cell_vel_m_s;
    double surface_cp_pressure_scale_pa = 0.0; // denominator used to form tri_cp
    std::vector<float> tri_cp; // mapped back onto arbitrary input surface triangles
};

struct TfmCombustionResult {
    bool valid = false;
    int fvm_cells = 0;
    double equivalence_ratio = 1.0;
    double adiabatic_temp_k = 0.0;
    double peak_flame_temp_k = 0.0;
    double nox_ppm = 0.0;
    double species_sum_err = 1.0;
    bool converged = false;
};

struct DpmSprayResult {
    bool valid = false;
    int droplets_tracked = 0;
    double initial_diam_um = 0.0;
    double final_mean_diam_um = 0.0;
    double vapor_mass_frac_transferred = 0.0;
    bool mass_conserved = false;
};

struct NewmanAbuseResult {
    bool valid = false;
    double nominal_terminal_v = 0.0;
    double high_c_terminal_v = 0.0;
    double peak_temp_nominal_c = 0.0;
    double peak_temp_abuse_c = 0.0;
    bool thermal_runaway_detected = false;
};

struct SphChtResult {
    bool valid = false;
    int sph_particles = 0;
    double fluid_peak_temp_k = 0.0;
    double solid_wall_temp_k = 0.0;
    double total_slosh_impulse_ns = 0.0;
    bool energy_coupled = false;
};

struct S2SRadiationResult {
    bool valid = false;
    int surfaces = 0;
    double max_row_sum_err = 1.0;
    double reciprocity_err = 1.0;
    double net_radiative_flux_w_m2 = 0.0;
    bool radiosity_converged = false;
};

struct FwhAcousticsResult {
    bool valid = false;
    int time_steps = 0;
    int surface_tris_integrated = 0;
    double bpf_hz = 0.0;
    double peak_pressure_pa = 0.0;
    double oaspl_dba = 0.0;
    bool causal_retarded = false;
};

struct InSituPipelineResult {
    bool valid = false;
    int voxels = 0;
    double peak_vorticity_1_s = 0.0;
    double peak_q_criterion = 0.0;
    double max_total_pressure_pa = 0.0;
    bool zero_disk_io_ok = false;
};

// Fault-Tolerant Surface Wrapper + Mosaic Poly-Hexcore + BL Prism Mesher on arbitrary CAD triangles
WrappedMosaicMeshResult generate_wrapped_mosaic_mesh_from_surface(
    const std::vector<std::array<float, 3>> &verts,
    const std::vector<std::uint32_t> &indices,
    const std::vector<int> &tri_face_ids,
    double airspeed_m_s = 32.0,
    int dirty_gaps = 0);
WrappedMosaicMeshResult generate_wrapped_mosaic_mesh(double chord_m = 0.30, int dirty_gaps = 4);

// External-flow potential solve uses the generated mesh boundary patches.
// Nonempty legacy CAD face override lists cause the solve to return an invalid result.
ConformalCfdSolveResult solve_cfd_on_conformal_mesh(
    const ConformalCfdMesh &mesh,
    const std::vector<std::array<float, 3>> &surf_verts,
    const std::vector<std::uint32_t> &surf_indices,
    const std::vector<int> &inlet_cad_face_ids,
    const std::vector<int> &outlet_cad_face_ids,
    double airspeed_m_s = 32.0,
    double alpha_deg = 4.0);

// 3D FVM TFM Premixed Turbulent Flame Combustion + Zeldovich NOx
TfmCombustionResult solve_tfm_combustion_flame_3d(const ConformalCfdMesh &mesh, double equivalence_ratio = 0.85, double inlet_t_k = 620.0);
TfmCombustionResult solve_tfm_combustion_flame(double equivalence_ratio = 0.85, double inlet_t_k = 620.0);

// 3D FVM-Coupled Lagrangian Discrete Phase Model (DPM) Spray + Ranz-Marshall Evaporation
DpmSprayResult solve_lagrangian_dpm_spray_3d(
    const ConformalCfdMesh &mesh,
    const std::vector<std::array<double, 3>> &cell_vel_m_s,
    int n_droplets = 120,
    double init_diam_um = 65.0,
    double gas_temp_k = 780.0);
DpmSprayResult solve_lagrangian_dpm_spray(int n_droplets = 120, double init_diam_um = 65.0, double gas_temp_k = 780.0);

// Newman P2D Electrochemical Battery Model + Arrhenius 4-Reaction Thermal Runaway Abuse
NewmanAbuseResult solve_newman_p2d_thermal_abuse(double c_rate = 5.0, double abuse_ambient_c = 155.0);

// Weakly-Compressible SPH Sloshing Tank Coupled to CHT Solid Wall Energy
SphChtResult solve_sph_cht_coupled(int n_particles = 144, double lateral_accel_g = 0.45);

// Enclosure Surface-to-Surface (S2S) View Factor & Radiosity Matrix Solve
S2SRadiationResult solve_s2s_radiation_enclosure(double t_hot_k = 980.0, double t_cold_k = 320.0, double emiss = 0.82);

// Arbitrary 3D Surface Permeable/Loading Ffowcs Williams-Hawkings (FW-H) Retarded-Time Acoustics
FwhAcousticsResult solve_fwh_acoustic_propagation_3d(
    const std::vector<std::array<float, 3>> &verts,
    const std::vector<std::uint32_t> &indices,
    double rotor_rpm = 4800.0,
    int n_blades = 2,
    double total_thrust_n = 18.0,
    std::array<double, 3> observer_m = {0.0, 0.0, 15.0},
    double temperature_k = 288.15);
FwhAcousticsResult solve_fwh_acoustic_propagation(double rotor_rpm = 4800.0, int n_blades = 2, double thrust_n = 18.0, double mic_dist_m = 15.0);

// In-Situ Zero-Copy Green-Gauss Derived Field Pipeline over Arbitrary FVM Mesh
InSituPipelineResult run_insitu_filter_pipeline_3d(
    const ConformalCfdMesh &mesh,
    const std::vector<double> &cell_p_pa,
    const std::vector<std::array<double, 3>> &cell_vel_m_s);
InSituPipelineResult run_insitu_filter_pipeline(int n_axis = 20, double freestream_u = 35.0);

} // namespace lab
