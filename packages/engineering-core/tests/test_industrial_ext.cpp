#include "lab/industrial_extensions.hpp"
#include "lab/viscous_3d_cfd.hpp"

#include "lab/ecosystem_bridges.hpp"

#include <cmath>
#include <limits>
#include <cstdio>
#include <fstream>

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

    // The cell centres are deliberately nonuniform. Cp=x and u=x+2y+3z.
    lab::ViscousCfdResult f;
    f.valid = true;
    f.nx = 3;
    f.ny = f.nz = 2;
    f.domain_max_m = {4, 2, 2};
    for (double x : {0.25, 1.0, 2.75}) {
        for (double y : {0.5, 1.5}) {
            for (double z : {0.5, 1.5}) {
                f.cell_centroids_m.push_back({x, y, z});
                f.field_cp.push_back(float(x));
                f.field_mach.push_back(0.15f);
                f.field_p_pa.push_back(13);
                f.field_solid.push_back(0);
                f.field_u.push_back(float(x + 2*y + 3*z));
                f.field_v.push_back(float(y));
                f.field_w.push_back(float(z));
                f.field_temp_k.push_back(300);
            }
        }
    }
    const auto p = lab::sample_cfd_point_probe(f, {2, 1, 1});
    CHECK(p.valid && p.cp == 2 && p.u_m_s == 7 && p.v_m_s == 1 && p.w_m_s == 1);
    const auto upper = lab::sample_cfd_point_probe(f, {2.75f, 1.5f, 1.5f});
    CHECK(upper.valid && upper.cp == 2.75f);
    CHECK(!lab::sample_cfd_point_probe(f, {22, 1, 1}).valid);
    const auto plane = lab::extract_cfd_isosurface_marching_tets(f, 1, 2);
    CHECK(plane.valid && plane.tri_count > 0);
    for (const auto &v : plane.verts) CHECK(std::abs(v[0] - 2) < 1e-6f);
    CHECK(!lab::extract_cfd_isosurface_marching_tets(f, 2, 2).valid);
    CHECK(lab::export_viscous_vts(f, "test_field.vts"));
    const std::string input_digest(64, 'a'), result_digest(64, 'b');
    const lab::ViscousFieldExportIdentity export_identity{
        "a381f0a7-7edf-4dda-a3b7-46dd682f88d2", input_digest, result_digest};
    CHECK(lab::export_viscous_vtk_legacy(f, "test_viscous_field.vtk", export_identity));
    CHECK(lab::export_viscous_vts(f, "test_field.vts", export_identity));
    CHECK(!lab::export_viscous_vts(f, "test_field.vts", {"bad--comment", input_digest, result_digest}));
    for (const char *path : {"test_viscous_field.vtk", "test_field.vts"}) {
        std::ifstream file(path);
        std::string line;
        CHECK(std::getline(file, line));
        CHECK(std::getline(file, line));
        CHECK(line.size() < 256 && line.find(export_identity.study_id) != std::string::npos);
        CHECK(line.find(input_digest) != std::string::npos && line.find(result_digest) != std::string::npos);
        CHECK(line.find("DEVELOPMENT | unvalidated | NOT CONVERGED") != std::string::npos);
    }
    CHECK(!lab::export_viscous_vts(f, "test_field.vts/subdir/field.vts"));
    f.field_solid.back() = 1;
    CHECK(!lab::sample_cfd_point_probe(f, {2, 1, 1}).valid);
    f.field_solid.back() = 0;
    f.cell_centroids_m.back()[0] = 2.7;
    CHECK(!lab::sample_cfd_point_probe(f, {2, 1, 1}).valid);
    f.field_mach.back() = std::numeric_limits<float>::infinity();
    CHECK(!lab::has_complete_viscous_field(f));
    f.field_mach.back() = 0.15f;
    f.field_v.pop_back();
    CHECK(!lab::sample_cfd_point_probe(f, {2, 1, 1}).valid);
    CHECK(!lab::extract_cfd_isosurface_marching_tets(f, 1, 2).valid);
    CHECK(!lab::export_viscous_vtk_legacy(f, "test_viscous_field.vtk"));
    CHECK(!lab::export_viscous_vts(f, "test_field.vts"));
    const auto timed = lab::export_paraview_pvd_cpp({{1e-8, "x&\"<.vts"}, {2e-8, "y.vts"}});
    CHECK(timed.find("x&amp;&quot;&lt;.vts") != std::string::npos);
    CHECK(timed.find("0.000000\"") == std::string::npos);
    CHECK(lab::export_paraview_pvd_cpp({{std::numeric_limits<double>::infinity(), "f"}}).empty());
    CHECK(lab::export_paraview_pvd_cpp({{1.0, ""}}).empty());
    CHECK(lab::export_openvsp_vsp3_cpp("A&B", 2, .3, .2, 0, .2).find("A&amp;B") != std::string::npos);

    const auto text = lab::format_xfoil_polar_cpp("Wing", .1, 1500000,
                                                 {{1, -.3, .01, .003, 0}, {2, -.2, .01, .004, .01}});
    const auto polar = lab::parse_xfoil_polar_cpp(text);
    CHECK(polar.valid && polar.airfoil == "Wing" && polar.mach == .1 && polar.reynolds == 1500000);
    CHECK(polar.ld_max == -20 && polar.alpha_at_cl_max_deg == 2 && std::isnan(polar.alpha_stall_deg));
    const auto reduced = lab::parse_xfoil_polar_cpp(
        "Mach = 0.12 Re = 1.5 e 6 Ncrit = 9\n alpha CL CD CM\n 5 1 .008 -.04\n");
    CHECK(reduced.valid && reduced.reynolds == 1500000 && reduced.rows.size() == 1);
    CHECK(std::isnan(reduced.rows[0].cdp) && reduced.rows[0].cm == -.04);
    CHECK(!lab::parse_xfoil_polar_cpp("0 1 0 0 0\n").valid);
    CHECK(!lab::parse_xfoil_polar_cpp("1 1 .01 0 0\n2 1 nan 0 0\n").valid);
    const auto short_log = lab::parse_flight_telemetry_csv_cpp("timestamp,alt\n1000,1\n1500,2\n");
    CHECK(short_log.valid && short_log.loop_rate_hz == 2000 && std::isnan(short_log.min_vbat_v));
    CHECK(lab::parse_flight_telemetry_csv_cpp("time_s,alt\n125000,2\n145000,0\n").duration_s == 20000);
    CHECK(lab::parse_flight_telemetry_csv_cpp("TimeUS,Alt\n6000,2\n8000,1\n").duration_s == .002);
    CHECK(!lab::parse_flight_telemetry_csv_cpp("timestamp,alt\n1000,2\n800,1\n").valid);
    CHECK(!lab::parse_flight_telemetry_csv_cpp("time_s,alt\n0,2\n800bad,1\n").valid);
    CHECK(!lab::parse_flight_telemetry_csv_cpp("timestamp,time_s\n1,1\n2,2\n").valid);
    CHECK(!lab::parse_flight_telemetry_csv_cpp("time_s,alt\n1,1\n1,2\n").valid);

    return 0;
}
