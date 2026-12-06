#include "lab/cad_enterprise_nx.hpp"
#include "lab/cfd_multiphysics_pro.hpp"
#include "lab/fea_enterprise_pro.hpp"

#include "lab/test_assert.hpp"
#include <cmath>
#include <iostream>

int main() {
    // 1. CAD Enterprise NX / CATIA / ICEM Surf Suite
    const auto conv = lab::solve_convergent_synchronous_edit(4.0, 18.0);
    LAB_CHECK(conv.valid && conv.watertight);
    LAB_CHECK(conv.boundary_edges == 0 && conv.non_manifold_edges == 0 && conv.degenerate_facets == 0);
    LAB_CHECK(conv.merged_facets > 100);
    LAB_CHECK(conv.edited_volume_cm3 > conv.base_volume_cm3);
    LAB_CHECK(conv.volume_delta_pct > 1.0);

    // Open-mesh watertightness regression guard: cube missing top face (10 triangles) must be rejected
    {
        const std::vector<std::array<float, 3>> open_v = {
            {0.0f, 0.0f, 0.0f}, {0.1f, 0.0f, 0.0f}, {0.1f, 0.1f, 0.0f}, {0.0f, 0.1f, 0.0f},
            {0.0f, 0.0f, 0.1f}, {0.1f, 0.0f, 0.1f}, {0.1f, 0.1f, 0.1f}, {0.0f, 0.1f, 0.1f},
        };
        const std::vector<std::uint32_t> open_i = {
            0, 2, 1, 0, 3, 2, // bottom
            0, 1, 5, 0, 5, 4, // side 1
            1, 2, 6, 1, 6, 5, // side 2
            2, 3, 7, 2, 7, 6, // side 3
            3, 0, 4, 3, 4, 7, // side 4 (top missing!)
        };
        const std::vector<int> open_f(10, 0);
        const auto open_res = lab::solve_convergent_synchronous_edit_on_mesh(open_v, open_i, open_f, 1, 2.0);
        LAB_CHECK(!open_res.watertight && !open_res.valid && open_res.boundary_edges == 4);
    }

    const auto class_a = lab::sculpt_class_a_bezier_surface(12.0, 4.5);
    LAB_CHECK(class_a.valid && class_a.micron_tolerance_ok);
    LAB_CHECK(class_a.rms_fit_error_um < 25.0);
    LAB_CHECK(class_a.max_g1_kink_deg < 0.5);

    // Unmeasured bounds must never report AS9102 completion without supplied measurements
    const auto pmi_plan = lab::convert_2d_drawing_to_3d_pmi_and_fai(1650.0, 280.0);
    LAB_CHECK(pmi_plan.valid && pmi_plan.total_characteristics == 5);
    LAB_CHECK(pmi_plan.measured_characteristics == 0 && pmi_plan.passed_characteristics == 0);
    LAB_CHECK(!pmi_plan.as9102_complete && pmi_plan.status == "UNMEASURED_PLAN_ONLY");

    // Supplied actual measurements inside tolerance complete AS9102
    const auto pmi_measured = lab::convert_2d_drawing_to_3d_pmi_and_fai(
        1650.0, 280.0, {1649.8, 280.1, 0.03, 0.06, 0.02});
    LAB_CHECK(pmi_measured.valid && pmi_measured.as9102_complete);
    LAB_CHECK(pmi_measured.measured_characteristics == 5 && pmi_measured.passed_characteristics == 5);

    const auto sm = lab::solve_aerospace_sheet_metal_features(1.6, 2.0, 22.0);
    LAB_CHECK(sm.valid && sm.bend_ok);
    LAB_CHECK(sm.developed_blank_mm > 20.0);
    LAB_CHECK(sm.rib_flange_buckling_fos > 1.2);

    const auto route_ok = lab::solve_schematic_to_3d_routing_drc(10.0, 6.5, 3.0);
    LAB_CHECK(route_ok.valid && route_ok.drc_passed && route_ok.drc_violations == 0);
    LAB_CHECK(route_ok.nodes_routed >= 3 && route_ok.pressure_drop_kpa > 0.0);

    const auto kw_ok = lab::evaluate_knowledgeware_rules(2.0, 1.45, 3.2, 2.5);
    LAB_CHECK(kw_ok.valid && kw_ok.all_passed && kw_ok.passed_rules == kw_ok.total_rules);
    const auto kw_fail = lab::evaluate_knowledgeware_rules(1.1, 1.02, 12.0, 0.5);
    LAB_CHECK(kw_fail.valid && !kw_fail.all_passed && kw_fail.passed_rules < kw_fail.total_rules);

    // 2. CFD Multiphysics Pro Suite
    const auto wrap = lab::generate_wrapped_mosaic_mesh(0.30, 4);
    LAB_CHECK(wrap.valid && wrap.watertight_sealed);
    LAB_CHECK(wrap.wrapped_surface_tris > 100 && wrap.hexcore_cells > 100 && wrap.boundary_cut_cells > 50 && wrap.prism_bl_cells == 0);
    LAB_CHECK(std::isnan(wrap.prism_y_plus));

    const auto tfm = lab::solve_tfm_combustion_flame(0.85, 620.0);
    LAB_CHECK(tfm.valid && tfm.converged);
    LAB_CHECK(tfm.adiabatic_temp_k > 1800.0 && tfm.peak_flame_temp_k > 1700.0);
    LAB_CHECK(tfm.species_sum_err < 1e-6 && tfm.nox_ppm > 0.0);

    const auto dpm = lab::solve_lagrangian_dpm_spray(120, 65.0, 780.0);
    LAB_CHECK(dpm.valid && dpm.mass_conserved);
    LAB_CHECK(dpm.final_mean_diam_um < dpm.initial_diam_um);
    LAB_CHECK(dpm.vapor_mass_frac_transferred > 0.01);

    const auto p2d = lab::solve_newman_p2d_thermal_abuse(5.0, 155.0);
    LAB_CHECK(p2d.valid);
    LAB_CHECK(p2d.high_c_terminal_v < p2d.nominal_terminal_v);
    LAB_CHECK(p2d.thermal_runaway_detected && p2d.peak_temp_abuse_c > 160.0);

    const auto sph = lab::solve_sph_cht_coupled(144, 0.45);
    LAB_CHECK(sph.valid && sph.energy_coupled);
    LAB_CHECK(sph.total_slosh_impulse_ns > 0.0);

    const auto s2s = lab::solve_s2s_radiation_enclosure(980.0, 320.0, 0.82);
    LAB_CHECK(s2s.valid && s2s.radiosity_converged);
    LAB_CHECK(s2s.max_row_sum_err < 1e-9 && s2s.reciprocity_err < 1e-9);
    LAB_CHECK(s2s.net_radiative_flux_w_m2 > 1000.0);

    const auto fwh = lab::solve_fwh_acoustic_propagation(4800.0, 2, 18.0, 15.0);
    LAB_CHECK(fwh.valid && fwh.causal_retarded);
    LAB_CHECK(std::abs(fwh.bpf_hz - 160.0) < 1e-6 && fwh.oaspl_dba > 30.0);

    const auto insitu = lab::run_insitu_filter_pipeline(20, 35.0);
    LAB_CHECK(insitu.valid && insitu.zero_disk_io_ok);
    LAB_CHECK(insitu.voxels > 100 && insitu.peak_vorticity_1_s > 0.0);

    // 3. FEA Enterprise Pro Suite
    const auto bolt = lab::solve_bolt_pretension_joint(6500.0, 2800.0);
    LAB_CHECK(bolt.valid && bolt.joint_sealed);
    LAB_CHECK(bolt.step2_residual_clamp_n > 1000.0);

    const auto czm = lab::solve_czm_dcb_delamination(280.0, 30.0);
    LAB_CHECK(czm.valid && czm.converged);
    LAB_CHECK(czm.analytical_g_ic_err_pct < 5.0 && czm.final_crack_len_mm > 30.0);

    const auto cyc = lab::solve_cyclic_sector_modes(18);
    LAB_CHECK(cyc.valid && cyc.bloch_verified && cyc.nd_freq_hz.size() == 5);
    LAB_CHECK(cyc.traveling_nd2_hz >= cyc.standing_nd0_hz);

    const auto mul = lab::solve_mullins_viscoelastic(1.45, 12.0);
    LAB_CHECK(mul.valid && mul.hysteresis_observed);
    LAB_CHECK(mul.softened_stress_cycle2_mpa < mul.peak_stress_cycle1_mpa);
    LAB_CHECK(mul.prony_relaxed_ratio < 0.99);

    const auto exp = lab::solve_explicit_self_contact_crush(12.0, 42.0);
    LAB_CHECK(exp.valid && exp.self_contact_prevented_pass);
    LAB_CHECK(exp.fold_lobes >= 2 && exp.absorbed_energy_j > 500.0);

    const auto cms = lab::solve_craig_bampton_and_vibroacoustic(10);
    LAB_CHECK(cms.valid && cms.reduced_accurate);
    LAB_CHECK(cms.reduced_cms_dofs < cms.full_dofs && cms.cms_rel_error_pct < 1.0);

    std::cout << "[PASS] All 20 Enterprise NX/CATIA CAD, CFD Multiphysics & FEA Pro verification tests passed.\n";
    return 0;
}
