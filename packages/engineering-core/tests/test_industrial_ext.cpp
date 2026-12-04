#include "lab/industrial_extensions.hpp"
#include "lab/viscous_3d_cfd.hpp"

#include <cmath>
#include <cstdio>

#define CHECK(cond) do { if (!(cond)) { std::fprintf(stderr, "CHECK FAILED: %s (line %d)\n", #cond, __LINE__); return 1; } } while (0)

int main() {
    // 1. SIMP 3D Topology Optimization & TPMS Gyroid Lattice
    const auto topo = lab::solve_simp_topology_opt(12, 4, 4, 0.40, 0.80, 260.0);
    std::printf("SIMP_TOPO iters=%d vf=%.3f comp=%.4e->%.4e (-%.1f%%) lattice=%.3f\n",
                topo.iterations, topo.final_volume_frac, topo.initial_compliance_j,
                topo.final_compliance_j, topo.compliance_reduction_pct, topo.lattice_rel_density);
    CHECK(topo.valid && topo.converged);
    CHECK(topo.final_compliance_j < topo.initial_compliance_j);
    CHECK(std::abs(topo.final_volume_frac - 0.40) < 0.03);
    CHECK(!topo.solid_voxel_centers_m.empty());

    // 2. Random Vibration PSD vs Miles' Analytic Equation
    const auto psd = lab::solve_random_vibration_psd(62.0, 0.03, 0.04, 12.5);
    std::printf("PSD g_rms=%.3f miles=%.3f agree=%.2f%% 3sig=%.1fMPa FoS=%.2f\n",
                psd.g_rms, psd.miles_analytic_g_rms, psd.miles_agreement_pct,
                psd.peak_stress_3sigma_mpa, psd.fatigue_3sigma_fos);
    CHECK(psd.valid && psd.passed && psd.miles_agreement_pct >= 92.0);

    // 3. Overset / Sliding Rotor Interface GCL
    const auto ovs = lab::solve_overset_sliding_rotor_gcl(0.22, 14.0, 16.0, 37.5);
    std::printf("OVERSET pairs=%d gcl_err=%.2e flux_err=%.2e%% slip=%.2fm/s\n",
                ovs.donor_pairs, ovs.gcl_freestream_error, ovs.flux_conservation_error_pct, ovs.rotor_slipstream_peak_m_s);
    CHECK(ovs.valid && ovs.gcl_passed && ovs.donor_pairs == 192);

    // 4. Closed-Loop 4-Bar & Involute Gear Mechanism Reactions
    const auto mech = lab::solve_closed_loop_mechanism_reactions(45.0, 420.0, 2.0, 18);
    std::printf("MECH closed=%d rocker=%.1fdeg mu=%.1fdeg pinA=%.1fN pinB=%.1fN lewis=%.1fMPa\n",
                mech.kinematics_closed ? 1 : 0, mech.rocker_angle_deg, mech.min_transmission_angle_deg,
                mech.pin_a_reaction_n, mech.pin_b_reaction_n, mech.gear_lewis_stress_mpa);
    CHECK(mech.valid && mech.kinematics_closed && mech.pin_a_reaction_n > 50.0 && mech.gear_lewis_stress_mpa > 0.0);

    // 5. Messinger Aircraft Ice Accretion & Degradation
    const auto ice = lab::solve_messinger_icing_accretion(48.0, 1.80, 0.28, -8.0, 0.65, 22.0, 12.0);
    std::printf("ICING regime=%s beta0=%.3f n0=%.3f thick=%.2fmm mass=%.3fkg dCL=-%.1f%%\n",
                ice.ice_regime.c_str(), ice.collection_efficiency_beta0, ice.freezing_fraction_n0,
                ice.ice_thickness_mm, ice.accreted_mass_kg, ice.cl_max_penalty_pct);
    CHECK(ice.valid && ice.ice_thickness_mm > 0.5 && ice.cl_max_penalty_pct > 2.0);

    // 6. Volumetric 3D CFD Iso-Surface Extraction (Marching Tetrahedra) + Trilinear Point Probe
    std::vector<std::array<float, 3>> wv;
    std::vector<std::uint32_t> wi;
    lab::build_verification_wing_mesh(1.6, 0.28, 0.16, 10.0, 0.12, wv, wi);
    lab::ViscousCfdConfig cfd_cfg;
    cfd_cfg.nx = 24; cfd_cfg.ny = 14; cfd_cfg.nz = 12; cfd_cfg.max_outer_iters = 28;
    cfd_cfg.airspeed_m_s = 45.0; cfd_cfg.alpha_deg = 6.0;
    const auto cfd = lab::solve_viscous_3d_cfd(wv, wi, cfd_cfg);
    const auto iso = lab::extract_cfd_isosurface_marching_tets(cfd, 1, -0.04f); // Cp = -0.04 suction lobe
    const auto prb = lab::sample_cfd_point_probe(cfd, {0.10f, 0.15f, 0.12f});
    std::printf("ISOSURF tris=%d probe_speed=%.2fm/s Cp=%.3f M=%.3f T=%.2fK\n",
                iso.tri_count, prb.speed_m_s, prb.cp, prb.mach, prb.temp_k);
    CHECK(iso.valid && iso.tri_count > 10 && prb.valid && prb.speed_m_s > 1.0f);

    // 7. RCB Multi-Domain Overlapping Schwarz Halo-Exchange Check
    const auto rcb = lab::run_rcb_domain_decomposition_check(4);
    std::printf("RCB_DECOMP parts=%d dofs=%d mismatch=%.2e exact=%d\n",
                rcb.num_partitions, rcb.total_dofs, rcb.max_partition_mismatch, rcb.exact_match ? 1 : 0);
    CHECK(rcb.valid && rcb.exact_match);

    // 8. Analytical Poiseuille Channel BC + Rough-Wall Log-Law + Legacy VTK Export
    const auto pois = lab::validate_poiseuille_channel_bc(33, 0.04, 0.5);
    std::printf("POISEUILLE_BC ny=%d u_max=%.4f (exact=%.4f) l2_err=%.4f%%\n",
                pois.ny, pois.u_centerline_num_m_s, pois.u_centerline_analytic_m_s, pois.l2_profile_error_pct);
    CHECK(pois.valid && pois.passed);

    lab::ViscousCfdConfig rgh_cfg = cfd_cfg;
    rgh_cfg.wall_roughness_m = 0.0012;
    rgh_cfg.outlet_gauge_pressure_pa = -15.0;
    const auto cfd_rough = lab::solve_viscous_3d_cfd(wv, wi, rgh_cfg);
    CHECK(cfd_rough.valid && cfd_rough.mean_cf >= cfd.mean_cf);
    CHECK(lab::export_viscous_vtk_legacy(cfd, "test_viscous_field.vtk"));

    return 0;
}
