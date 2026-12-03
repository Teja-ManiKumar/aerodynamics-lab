#pragma once

#include "lab/viscous_3d_cfd.hpp"

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace lab {

// 1. 3D SIMP Topology Optimization & TPMS Gyroid Lattice Synthesis
struct TopologyOptReport {
    bool valid = false;
    bool converged = false;
    int nx = 0, ny = 0, nz = 0;
    int iterations = 0;
    double target_volume_frac = 0.40;
    double final_volume_frac = 0.0;
    double initial_compliance_j = 0.0;
    double final_compliance_j = 0.0;
    double compliance_reduction_pct = 0.0;
    double lattice_rel_density = 0.0;
    std::vector<float> element_densities; // [0..1] density map per cell
    std::vector<std::array<float, 3>> solid_voxel_centers_m;
};

TopologyOptReport solve_simp_topology_opt(
    int nx = 14,
    int ny = 5,
    int nz = 5,
    double target_vol_frac = 0.40,
    double span_m = 0.84,
    double tip_load_n = 250.0);

// 2. Random Vibration PSD & Harmonic Modal Frequency Response (SOL 111 style + Miles' eq check)
struct RandomPsdReport {
    bool valid = false;
    bool passed = false;
    double fundamental_hz = 0.0;
    double damping_zeta = 0.03;
    double input_psd_g2_hz = 0.04;
    double g_rms = 0.0;
    double miles_analytic_g_rms = 0.0;
    double miles_agreement_pct = 0.0;
    double peak_disp_rms_mm = 0.0;
    double peak_stress_3sigma_mpa = 0.0;
    double fatigue_3sigma_fos = 0.0;
    std::vector<double> freq_hz;
    std::vector<double> response_psd_g2_hz;
};

RandomPsdReport solve_random_vibration_psd(
    double first_mode_hz = 62.0,
    double damping_zeta = 0.03,
    double input_psd_g2_hz = 0.04,
    double stress_per_g_mpa = 12.5);

// 3. Overset / Sliding Rotor Mesh Interface + Geometric Conservation Law (GCL) Verification
struct OversetSlidingReport {
    bool valid = false;
    bool gcl_passed = false;
    int donor_pairs = 0;
    double rotation_deg = 0.0;
    double gcl_freestream_error = 1.0;
    double flux_conservation_error_pct = 0.0;
    double rotor_slipstream_peak_m_s = 0.0;
};

OversetSlidingReport solve_overset_sliding_rotor_gcl(
    double rotor_radius_m = 0.22,
    double rotor_thrust_n = 14.0,
    double freestream_m_s = 16.0,
    double azimuth_deg = 37.5);

// 4. Closed-Loop 4-Bar Linkage + Rack-Pinion/Gear Mechanism Reactions & AGMA Tooth Stress
struct MechanismReactionReport {
    bool valid = false;
    bool kinematics_closed = false;
    double crank_angle_deg = 45.0;
    double rocker_angle_deg = 0.0;
    double min_transmission_angle_deg = 90.0;
    double pin_a_reaction_n = 0.0;
    double pin_b_reaction_n = 0.0;
    double actuator_torque_nm = 0.0;
    double gear_tangential_force_n = 0.0;
    double gear_radial_force_n = 0.0;
    double gear_lewis_stress_mpa = 0.0;
};

MechanismReactionReport solve_closed_loop_mechanism_reactions(
    double crank_angle_deg = 45.0,
    double external_load_n = 420.0,
    double gear_module_mm = 2.0,
    int pinion_teeth = 18);

// 5. Messinger Aircraft Ice Accretion & Aerodynamic Degradation
struct IcingAccretionReport {
    bool valid = false;
    double lwc_g_m3 = 0.65;
    double oat_c = -8.0;
    double droplet_mvd_um = 22.0;
    double collection_efficiency_beta0 = 0.0;
    double freezing_fraction_n0 = 0.0;
    double ice_thickness_mm = 0.0;
    double accreted_mass_kg = 0.0;
    double cl_max_penalty_pct = 0.0;
    double cd0_increase_pct = 0.0;
    std::string ice_regime = "Clean";
};

IcingAccretionReport solve_messinger_icing_accretion(
    double airspeed_m_s = 48.0,
    double wingspan_m = 1.80,
    double chord_m = 0.28,
    double oat_c = -8.0,
    double lwc_g_m3 = 0.65,
    double droplet_mvd_um = 22.0,
    double exposure_min = 12.0);

// 6. 3D Marching-Tetrahedra Iso-Surface Extraction & Quantitative Volumetric Point Probe
struct IsoSurfaceMesh {
    bool valid = false;
    int tri_count = 0;
    float iso_value = 0.0f;
    std::vector<std::array<float, 3>> verts;
    std::vector<std::array<float, 3>> normals;
    std::vector<std::uint32_t> indices;
};

struct VolumetricProbeSample {
    bool valid = false;
    bool in_solid = false;
    std::array<float, 3> pos_m{0.0f, 0.0f, 0.0f};
    float u_m_s = 0.0f;
    float v_m_s = 0.0f;
    float w_m_s = 0.0f;
    float speed_m_s = 0.0f;
    float cp = 0.0f;
    float mach = 0.0f;
    float temp_k = 288.15f;
};

// Extract leak-free triangulated iso-surface from volumetric 3D CFD field (`0=Mach, 1=Cp`).
IsoSurfaceMesh extract_cfd_isosurface_marching_tets(
    const ViscousCfdResult &cfd,
    int field_kind,
    float iso_value);

// Trilinearly sample quantitative flow quantities at any 3D physical probe location.
VolumetricProbeSample sample_cfd_point_probe(
    const ViscousCfdResult &cfd,
    const std::array<float, 3> &pos_m);

// 7. Recursive Coordinate Bisection (RCB) Partitioned Multi-Domain Halo-Exchange Verification
struct DomainDecompReport {
    bool valid = false;
    bool exact_match = false;
    int num_partitions = 4;
    int total_dofs = 0;
    double max_partition_mismatch = 1.0;
    int halo_exchanges = 0;
};

DomainDecompReport run_rcb_domain_decomposition_check(int n_partitions = 4);

} // namespace lab
