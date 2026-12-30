#include "lab/verification_vv.hpp"
#include "lab/multiphysics_coupled.hpp"
#include "lab/viscous_3d_cfd.hpp"
#include "lab/test_assert.hpp"

#include <cmath>
#include <cstdio>
#include <string>
#include <stop_token>
#include <system_error>

static bool verify_phase5_conservative_telescoping_and_gauge() {
    std::vector<std::array<float, 3>> sv;
    std::vector<std::uint32_t> si;
    const double R = 0.10, pi = 3.14159265358979323846;
    const int n_lon = 24, n_lat = 12;
    sv.push_back({0.0f, 0.0f, static_cast<float>(R)});
    for (int ii = 1; ii < n_lat; ++ii) {
        const double phi = pi * ii / n_lat, z = R * std::cos(phi), rp = R * std::sin(phi);
        for (int jj = 0; jj < n_lon; ++jj) {
            const double th = 2.0 * pi * jj / n_lon;
            sv.push_back({static_cast<float>(rp * std::cos(th)), static_cast<float>(rp * std::sin(th)), static_cast<float>(z)});
        }
    }
    sv.push_back({0.0f, 0.0f, static_cast<float>(-R)});
    const int bot = static_cast<int>(sv.size()) - 1;
    for (int jj = 0; jj < n_lon; ++jj) si.insert(si.end(), {0u, static_cast<uint32_t>(1 + jj), static_cast<uint32_t>(1 + (jj + 1) % n_lon)});
    for (int ii = 0; ii < n_lat - 2; ++ii) {
        const int r0 = 1 + ii * n_lon, r1 = 1 + (ii + 1) * n_lon;
        for (int jj = 0; jj < n_lon; ++jj) {
            const int jn = (jj + 1) % n_lon;
            si.insert(si.end(), {uint32_t(r0 + jj), uint32_t(r1 + jj), uint32_t(r1 + jn), uint32_t(r0 + jj), uint32_t(r1 + jn), uint32_t(r0 + jn)});
        }
    }
    const int rl = 1 + (n_lat - 2) * n_lon;
    for (int jj = 0; jj < n_lon; ++jj) si.insert(si.end(), {uint32_t(rl + jj), static_cast<uint32_t>(bot), uint32_t(rl + (jj + 1) % n_lon)});

    lab::ViscousCfdConfig c0;
    c0.closure = lab::ViscousClosureMode::Laminar;
    c0.use_cut_cells = true; c0.stretch_farfield_grid = true;
    c0.custom_domain_bounds = true;
    c0.custom_dom_min_m = {-1.2, -1.0, -1.0}; c0.custom_dom_max_m = {2.0, 1.0, 1.0};
    c0.nx = 24; c0.ny = 18; c0.nz = 18; c0.max_outer_iters = 320;
    c0.airspeed_m_s = 1.0; c0.alpha_deg = 0.0;
    c0.air_density_kg_m3 = 1.0; c0.dynamic_viscosity_override_pa_s = 0.002;
    c0.chord_ref_m = 2.0 * R; c0.ref_area_m2 = pi * R * R;
    const auto r0 = lab::solve_viscous_3d_cfd(sv, si, c0);
    auto c1 = c0; c1.outlet_gauge_pressure_pa = 1000.0;
    const auto r1 = lab::solve_viscous_3d_cfd(sv, si, c1);
    bool ok = r0.valid && r1.valid && (r0.cut_cells > 0) &&
              std::isfinite(r0.interior_cell_mom_residual_sum_n[0]) &&
              (std::abs(r0.interior_noncons_mom_defect_n[0]) < 1e-11) &&
              (std::abs(r0.interior_noncons_mom_defect_n[1]) < 1e-11) &&
              (std::abs(r0.interior_noncons_mom_defect_n[2]) < 1e-11) &&
              (std::abs(r1.interior_noncons_mom_defect_n[0]) < 1e-11) &&
              (std::abs(r0.cd_total - r1.cd_total) < 1e-9) &&
              (std::abs(r0.outer_cv_report.disc_cv_cd - r1.outer_cv_report.disc_cv_cd) < 1e-9);
    // Open/non-watertight surface mesh MUST fail closed in cut-cell CFD
    auto si_open = si;
    si_open.resize(si_open.size() / 2);
    const auto r_open = lab::solve_viscous_3d_cfd(sv, si_open, c0);
    return ok && !r_open.valid && (r_open.mesh_status != lab::MeshStatus::OK);
}

static void verify_high_altitude_atmosphere() {
    lab::CoupledEnvExperimentCase experiment;
    experiment.duration_s = 0.02;
    experiment.n_segments = 1;
    experiment.altitude_m = 50000.0;
    const auto stratopause = lab::run_coupled_aircraft_environment_case(experiment);
    experiment.altitude_m = 60000.0;
    const auto mesosphere = lab::run_coupled_aircraft_environment_case(experiment);

    // U.S. Standard Atmosphere, 1976, Table I, geometric altitude, SI units.
    LAB_CHECK(std::abs(stratopause.air_temp_k - 270.650) < 0.001);
    LAB_CHECK(std::abs(stratopause.air_density_kg_m3 - 1.0269e-3) < 6e-8);
    LAB_CHECK(std::abs(mesosphere.air_temp_k - 247.021) < 0.001);
    LAB_CHECK(std::abs(mesosphere.air_density_kg_m3 - 3.0968e-4) < 6e-9);
    LAB_CHECK(std::abs(mesosphere.dynamic_viscosity_pa_s - 1.5837e-5) < 6e-10);

    lab::Coupled4WayParams fourway;
    fourway.altitude_m = 60000.0;
    fourway.ambient_temp_k = 300.0;
    const auto overridden = lab::solve_coupled_4way_multiphysics(fourway);
    LAB_CHECK(overridden.ambient_temp_used_k == 300.0);
    LAB_CHECK(std::abs(overridden.air_density_used_kg_m3 - 3.0968e-4 * 247.021 / 300.0) < 6e-9);

    experiment.altitude_m = 84500.0;
    const auto corrected = lab::run_coupled_aircraft_environment_case(experiment);
    LAB_CHECK(std::abs(corrected.air_temp_k - 189.867 * 0.999741) < 0.001);
    experiment.altitude_m = 84853.0;
    const auto unsupported = lab::run_coupled_aircraft_environment_case(experiment);
    LAB_CHECK(unsupported.aborted && unsupported.error_or_reason == "INVALID_ENVIRONMENT_INPUT");
}

int main(int argc, char **argv) {
    // A cancelled dossier must never be returned as a completed report.
    std::stop_source stop;
    stop.request_stop();
    bool cancelled = false;
    try {
        (void)lab::run_canonical_vv_dossiers(stop.get_token());
    } catch (const std::system_error &err) {
        cancelled = err.code() == std::errc::operation_canceled;
    }
    LAB_CHECK(cancelled);
    {
        lab::ViscousCfdConfig cfg;
        cfg.align_axes_to_thin_features = true;
        const auto bad = lab::solve_viscous_3d_cfd({{0.f, 0.f, 0.f}}, {0, 0, 0, 0, 0, 1}, cfg);
        LAB_CHECK(!bad.valid && !bad.coeffs_available && bad.mesh_status == lab::MeshStatus::INVALID_SURFACE);
    }
    if (argc >= 3 && std::string(argv[1]) == "--dump-wing-json") {
        return lab::export_vv_wing_studies_json(argv[2]) ? 0 : 1;
    }
    if (argc >= 3 && std::string(argv[1]) == "--dump-force-balance-json") {
        return lab::export_vv_force_balance_json(argv[2]) ? 0 : 1;
    }
    if (argc >= 3 && std::string(argv[1]) == "--dump-structural-json") {
        return lab::export_vv_structural_phase6a_json(argv[2]) ? 0 : 1;
    }
    if (argc >= 3 && std::string(argv[1]) == "--dump-structural-phase6-json") {
        return lab::export_vv_structural_phase6_thermal_json(argv[2]) ? 0 : 1;
    }
    if (argc >= 3 && std::string(argv[1]) == "--dump-phase7-json") {
        return lab::export_vv_phase7_json(argv[2]) ? 0 : 1;
    }
    if (argc >= 3 && std::string(argv[1]) == "--dump-phase8-json") {
        return lab::export_vv_phase8_json(argv[2]) ? 0 : 1;
    }
    if (argc >= 3 && std::string(argv[1]) == "--dump-phase9-json") {
        return lab::export_vv_phase9_json(argv[2]) ? 0 : 1;
    }
    if (argc >= 3 && std::string(argv[1]) == "--dump-phase10-json") {
        return lab::export_vv_phase10_json(argv[2]) ? 0 : 1;
    }
    if (argc >= 2 && std::string(argv[1]) == "--phase10-fast") {
        const auto p10 = lab::run_phase10_scientific_evidence_verification();
        std::printf("PHASE10_EVIDENCE passed=%d %s\n", p10.all_passed ? 1 : 0, p10.detail.c_str());
        return p10.all_passed ? 0 : 1;
    }
    if (argc >= 2 && std::string(argv[1]) == "--structural-fast") {
        const auto st = lab::run_structural_phase6a_verification();
        std::printf("STRUCTURAL_PHASE6A passed=%d %s\n", st.all_passed ? 1 : 0, st.detail.c_str());
        return st.all_passed ? 0 : 1;
    }
    if (argc >= 2 && std::string(argv[1]) == "--structural-phase6-fast") {
        const auto st6 = lab::run_structural_phase6_thermal_verification();
        std::printf("STRUCTURAL_PHASE6 passed=%d %s\n", st6.all_passed ? 1 : 0, st6.detail.c_str());
        return st6.all_passed ? 0 : 1;
    }
    if (argc >= 2 && std::string(argv[1]) == "--phase7-fast") {
        const auto p7 = lab::run_phase7_propulsion_flight_control_verification();
        std::printf("PHASE7 passed=%d %s\n", p7.all_passed ? 1 : 0, p7.detail.c_str());
        return p7.all_passed ? 0 : 1;
    }
    if (argc >= 2 && std::string(argv[1]) == "--phase8-fast") {
        verify_high_altitude_atmosphere();
        const auto p8 = lab::run_phase8_multiphysics_env_verification();
        std::printf("PHASE8 passed=%d %s\n", p8.all_passed ? 1 : 0, p8.detail.c_str());
        return p8.all_passed ? 0 : 1;
    }
    if (argc >= 2 && std::string(argv[1]) == "--phase9-fast") {
        const auto p9 = lab::run_phase9_invention_experimentation_verification();
        std::printf("PHASE9 passed=%d %s\n", p9.all_passed ? 1 : 0, p9.detail.c_str());
        return p9.all_passed ? 0 : 1;
    }
    if (argc >= 2 && std::string(argv[1]) == "--f7-fast") {
        const auto f7 = lab::run_phase7_credibility_uncertainty_verification();
        std::printf("F7_VV passed=%d %s\n", f7.all_passed ? 1 : 0, f7.detail.c_str());
        return f7.all_passed ? 0 : 1;
    }
    if (argc >= 2 && std::string(argv[1]) == "--f8-fast") {
        const auto f8 = lab::run_phase_f8_verification();
        std::printf("F8_VV passed=%d %s\n", f8.all_passed ? 1 : 0, f8.detail.c_str());
        return f8.all_passed ? 0 : 1;
    }
    if (argc >= 2 && std::string(argv[1]) == "--diag-fast") {
        const auto fc = lab::run_force_and_channel_verification();
        const auto cc = lab::run_cutcell_operator_and_refinement_verification();
        const auto dc = lab::run_direct_cfd_solver_verification();
        std::printf("FORCE_CHANNEL passed=%d %s\n", fc.all_passed ? 1 : 0, fc.detail.c_str());
        std::printf("CUTCELL_OP passed=%d %s\n", cc.all_passed ? 1 : 0, cc.detail.c_str());
        std::printf("DIRECT_CFD passed=%d sphere=%d hydro=(%d,%d,%d,%d) fixtures=(%d,%d) [%s]\n",
                    dc.all_passed ? 1 : 0,
                    dc.cutcell_srd_freestream_preservation.passed ? 1 : 0,
                    dc.hydrostatic_closed_box_regular_ok ? 1 : 0,
                    dc.hydrostatic_closed_box_stretched_ok ? 1 : 0,
                    dc.hydrostatic_closed_box_cutcell_ok ? 1 : 0,
                    dc.hydrostatic_multi_direction_ok ? 1 : 0,
                    dc.prod_cutcell_momentum_fixture_ok ? 1 : 0,
                    dc.prod_pressure_correction_pair_ok ? 1 : 0,
                    dc.cutcell_srd_freestream_preservation.equation_family.c_str());

        const bool p5_cons_ok = verify_phase5_conservative_telescoping_and_gauge();
        std::printf("PHASE5_CONSERVATION_FAST passed=%d\n", p5_cons_ok ? 1 : 0);
        return (fc.all_passed && cc.all_passed && dc.all_passed && p5_cons_ok) ? 0 : 1;
    }
    // 1. Unit tests for unclamped signed Richardson order assessment
    {
        const auto conv = lab::assess_richardson_order(1.0 + 0.0625, 1.0 + 0.25, 1.0 + 1.0, 2.0);
        LAB_CHECK(conv.monotone_convergent && !conv.oscillatory && !conv.divergent);
        LAB_CHECK(std::abs(conv.observed_order_p - 2.0) < 1e-6);

        const auto osc = lab::assess_richardson_order(1.0, 1.2, 0.9, 2.0);
        LAB_CHECK(!osc.monotone_convergent && osc.oscillatory && osc.regime == "oscillatory");

        const auto div = lab::assess_richardson_order(1.0, 1.5, 1.7, 2.0);
        LAB_CHECK(!div.monotone_convergent && div.divergent && div.observed_order_p < 0.0);
        LAB_CHECK(div.regime == "monotone_divergent");

        const auto zero = lab::assess_richardson_order(1.0, 1.0, 1.0, 2.0);
        LAB_CHECK(!zero.monotone_convergent && zero.regime == "indeterminate_zero_diff");

        // Celik (ASME 2008) unequal refinement ratio check for exact 2nd-order sequence
        const double r21 = 1.6, r32 = 1.4;
        const double f1 = 1.0 + 0.01, f2 = 1.0 + 0.01 * std::pow(r21, 2.0), f3 = 1.0 + 0.01 * std::pow(r21 * r32, 2.0);
        const auto celik = lab::assess_richardson_order_unequal(f1, f2, f3, r21, r32);
        LAB_CHECK(celik.monotone_convergent && std::abs(celik.observed_order_p - 2.0) < 1e-4);

        // f(h) = 2 + 0.1 h^p. The grid ratios may differ substantially in either direction.
        for (const auto &[fine_ratio, coarse_ratio] :
             std::array<std::pair<double, double>, 4>{{{1.2, 3.0}, {2.6, 1.1}, {1.3, 2.5}, {2.0, 1.3}}}) {
            for (double order : {0.5, 1.0, 2.0, 3.0}) {
                const double fine = 2.1;
                const double medium = 2.0 + 0.1 * std::pow(fine_ratio, order);
                const double coarse = 2.0 + 0.1 * std::pow(fine_ratio * coarse_ratio, order);
                const auto assessment = lab::assess_richardson_order_unequal(
                    fine, medium, coarse, fine_ratio, coarse_ratio);
                LAB_CHECK(assessment.monotone_convergent);
                LAB_CHECK(std::abs(assessment.observed_order_p - order) < 1e-8);
                const auto gci = lab::evaluate_spatial_gci_study(
                    "unequal_grid_fixture", coarse, medium, fine, fine_ratio, coarse_ratio, true, 2.0, 15.0);
                LAB_CHECK(gci.solver_gci_valid);
                LAB_CHECK(std::abs(gci.extrapolated_value - 2.0) < 1e-8);
                LAB_CHECK(std::abs(gci.gci_fine_pct - 125.0 * 0.1 / fine) < 1e-7);
            }
        }
        // h = 1, 1.25, 5 and f(h) = 2 + 1/h. This sequence has negative order.
        const auto inverse = lab::assess_richardson_order_unequal(3.0, 2.8, 2.2, 1.25, 4.0);
        LAB_CHECK(inverse.divergent && !inverse.monotone_convergent);
        LAB_CHECK(std::abs(inverse.observed_order_p + 1.0) < 1e-8);
    }

    // 1b. Production 9-Predicate Qualification Gate Tests (11 negative/single-failure rejections + 1 eligible pass)
    {
        auto make_eligible = []() {
            lab::GciStudyReport r;
            r.valid = true;
            r.benchmark_name = "Unit_Qualification_Candidate";
            r.qoi_coarse = 1.00; r.qoi_medium = 1.06; r.qoi_fine = 1.08;
            r.extrapolated_value = 1.085; r.observed_order_p = 1.58;
            r.gci_fine_pct = 2.5; r.asymptotic_ratio = 1.02;
            r.monotone_convergent = true; r.solver_gci_valid = true;
            r.has_independent_reference = true; r.discretization_only = false;
            r.reference_compatibility = "COMPARABLE_3D_BENCHMARK";
            r.reference_value = 1.08; r.error_vs_reference_pct = 0.0;
            r.mass_imbalance_available = true; r.momentum_imbalance_available = true;
            r.mass_imbalance_pct = 0.12; r.momentum_imbalance_vec_pct = 0.25;
            r.geometry_ok = true;
            r.geometry_diag_status = lab::DiagnosticState::Available;
            r.model_applicability_ok = true;
            r.numerical_admissibility_ok = true;
            r.iterative_converged = true;
            r.partial_iterative_convergence_detected = false;
            r.conservation_ok = true;
            r.mass_cons_diag_status = lab::DiagnosticState::Available;
            r.momentum_cons_diag_status = lab::DiagnosticState::Available;
            r.wall_y_plus_diag_status = lab::DiagnosticState::Available;
            r.force_balance_status = lab::DiagnosticState::Available;
            r.force_balance_consistent = true;
            r.asymptotic_range_verified = true;
            r.spatial_requirements_ok = true;
            r.reference_compatibility_ok = true;
            r.reference_comparison_ok = true;
            r.required_diagnostics_available = true;
            return r;
        };
        const lab::QualificationThresholds qt{15.0, 10.0, 1.0, 5.0, true, true};

        // 1. Eligible pass
        {
            auto cand = make_eligible();
            LAB_CHECK(lab::evaluate_production_qualification(cand, qt) && cand.passed && cand.blocker_reason.empty());
        }
        // 2-10: 9 single-predicate failure rejections
        for (int fail_idx = 0; fail_idx < 9; ++fail_idx) {
            auto cand = make_eligible();
            if (fail_idx == 0) cand.geometry_ok = false;
            else if (fail_idx == 1) cand.model_applicability_ok = false;
            else if (fail_idx == 2) cand.numerical_admissibility_ok = false;
            else if (fail_idx == 3) cand.iterative_converged = false;
            else if (fail_idx == 4) cand.conservation_ok = false;
            else if (fail_idx == 5) cand.spatial_requirements_ok = false;
            else if (fail_idx == 6) cand.reference_compatibility_ok = false;
            else if (fail_idx == 7) cand.reference_comparison_ok = false;
            else if (fail_idx == 8) cand.required_diagnostics_available = false;
            LAB_CHECK(!lab::evaluate_production_qualification(cand, qt) && !cand.passed && !cand.blocker_reason.empty());
        }
        // 11. Partial iterative convergence (e.g. fine converged while coarse failed) MUST reject
        {
            auto cand = make_eligible();
            cand.partial_iterative_convergence_detected = true;
            LAB_CHECK(!lab::evaluate_production_qualification(cand, qt) && !cand.passed);
        }
        // 12. Incompatible reference string override MUST reject even if error == 0%
        {
            auto cand = make_eligible();
            cand.reference_compatibility = "INCOMPATIBLE_REFERENCE_3D_AR3_VS_2D_AIRFOIL";
            LAB_CHECK(!lab::evaluate_production_qualification(cand, qt) && !cand.passed);
        }
        // 13-17. New force-balance & 3-grid multi-level acceptance gate negative tests (Section 14)
        {
            auto cand = make_eligible();
            cand.force_balance_consistent = false;
            LAB_CHECK(!lab::evaluate_production_qualification(cand, qt) && !cand.passed);

            auto cand_unavail = make_eligible();
            cand_unavail.force_balance_status = lab::DiagnosticState::Unavailable;
            LAB_CHECK(!lab::evaluate_production_qualification(cand_unavail, qt) && !cand_unavail.passed);

            auto make_good_grid = []() {
                lab::ViscousCfdResult gr;
                gr.valid = true; gr.converged = true;
                gr.axis_bounds_valid = true; gr.mesh_mapping_verified = true; gr.solid_contained_in_domain = true;
                gr.numerical_admissibility_ok = true; gr.model_applicability_ok = true; gr.conservation_ok = true;
                gr.volume_error_rel = 0.02; gr.area_error_rel = 0.02;
                gr.recomputed_final_cont_residual = 1e-6; gr.recomputed_final_momentum_residual = 1e-4;
                gr.phys_mom_norm_l2 = 1e-4;
                gr.coeffs_available = true;
                gr.mass_conservation_available = true; gr.momentum_conservation_available = true;
                gr.mass_imbalance_pct = 0.1; gr.momentum_imbalance_vec_pct = 0.2;
                gr.mass_cons_diag_status = lab::DiagnosticState::Available;
                gr.momentum_cons_diag_status = lab::DiagnosticState::Available;
                gr.wall_y_plus_diag_status = lab::DiagnosticState::NotApplicable;
                gr.outer_cv_report.status = lab::DiagnosticState::Available;
                gr.outer_cv_report.coeff_diff_status = lab::DiagnosticState::Available;
                gr.outer_cv_report.eps_f_star_phys = 0.01;
                gr.outer_cv_report.eps_f_star_disc = 0.01;
                gr.outer_cv_report.has_discrete_fluxes = true;
                return gr;
            };
            auto make_3grid_report = [](double p_obs) {
                lab::GciStudyReport rep;
                rep.valid = true; rep.qoi_coarse = 1.00; rep.qoi_medium = 1.04; rep.qoi_fine = 1.05;
                rep.observed_order_p = p_obs; rep.gci_fine_pct = 1.5;
                rep.monotone_convergent = true; rep.solver_gci_valid = true;
                rep.reference_compatibility = "DISCRETIZATION_GCI_NO_PHYSICAL_REF";
                return rep;
            };

            // Positive 3-grid baseline
            {
                auto grc = make_good_grid(), grm = make_good_grid(), grf = make_good_grid();
                auto rep = make_3grid_report(1.5);
                lab::qualify_3grid_viscous_study(rep, grc, grm, grf, 15.0, 100.0, false);
                LAB_CHECK(rep.passed && rep.force_balance_consistent && rep.geometry_ok);
            }
            // Nonfinite geometry error on fine grid MUST fail geometry_ok (no NaN bypass!)
            {
                auto grc = make_good_grid(), grm = make_good_grid(), grf = make_good_grid();
                grf.volume_error_rel = std::numeric_limits<double>::quiet_NaN();
                auto rep = make_3grid_report(1.5);
                lab::qualify_3grid_viscous_study(rep, grc, grm, grf, 15.0, 100.0, false);
                LAB_CHECK(!rep.geometry_ok && rep.geometry_diag_status == lab::DiagnosticState::Invalid && !rep.passed);
            }
            // Coarse grid missing diagnostics while fine grid is valid MUST reject
            {
                auto grc = make_good_grid(), grm = make_good_grid(), grf = make_good_grid();
                grc.coeffs_available = false;
                auto rep = make_3grid_report(1.5);
                lab::qualify_3grid_viscous_study(rep, grc, grm, grf, 15.0, 100.0, false);
                LAB_CHECK(!rep.required_diagnostics_available && !rep.passed);
            }
            // Coarse grid large CV force-balance disagreement MUST reject force_balance_consistent
            {
                auto grc = make_good_grid(), grm = make_good_grid(), grf = make_good_grid();
                grc.outer_cv_report.eps_f_star_phys = 0.25;
                auto rep = make_3grid_report(1.5);
                lab::qualify_3grid_viscous_study(rep, grc, grm, grf, 15.0, 100.0, false);
                LAB_CHECK(!rep.force_balance_consistent && !rep.passed);
            }
            // 12b. Provisional reference tag MUST fail physical validation when require_reference_comparison=true
            {
                auto cand = make_eligible();
                cand.reference_compatibility = "COMPARABLE_3D_STEADY_LAMINAR_SPHERE_JP1999_PROVISIONAL";
                LAB_CHECK(!lab::evaluate_production_qualification(cand, qt) && !cand.passed &&
                          cand.blocker_reason.find("provisional_reference_unverified") != std::string::npos);
            }
            // Apparent super-theoretical observed order (p=9.74) preserved raw & marks asymptotic_range_verified=false
            {
                auto grc = make_good_grid(), grm = make_good_grid(), grf = make_good_grid();
                auto rep = make_3grid_report(9.74429);
                lab::qualify_3grid_viscous_study(rep, grc, grm, grf, 15.0, 100.0, false);
                LAB_CHECK(std::abs(rep.observed_order_p - 9.74429) < 1e-6 &&
                          !rep.asymptotic_range_verified && !rep.passed);
            }
        }
    }

    // 1c. Physical-Model Metadata Contract (Uninitialized vs Laminar vs Hydrostatic vs SST)
    {
        lab::ViscousCfdResult uninit_res;
        LAB_CHECK(uninit_res.closure_name == "Unspecified" &&
                  uninit_res.turbulence_model_label == "Unspecified" &&
                  uninit_res.wall_treatment_label == "Unspecified" &&
                  !uninit_res.eddy_viscosity_enabled);

        std::vector<std::array<float, 3>> v; std::vector<std::uint32_t> idx;
        lab::build_verification_wing_mesh(1.2, 0.25, 0.25, 0.0, 0.12, v, idx);

        lab::ViscousCfdConfig cfg_lam;
        cfg_lam.closure = lab::ViscousClosureMode::Laminar;
        cfg_lam.nx = 14; cfg_lam.ny = 10; cfg_lam.nz = 10; cfg_lam.max_outer_iters = 8;
        const auto res_lam = lab::solve_viscous_3d_cfd(v, idx, cfg_lam);
        LAB_CHECK(res_lam.valid && res_lam.closure_name == "Laminar_NS" &&
                  res_lam.requested_closure == "Laminar" && res_lam.executed_closure == "Laminar" &&
                  res_lam.turbulence_model_label == "None_Laminar" &&
                  res_lam.turbulence_equation_status == "NotSolved_Laminar" &&
                  !res_lam.eddy_viscosity_enabled && !res_lam.wall_function_active && !res_lam.y_plus_applicable &&
                  res_lam.wall_treatment_label == "NoSlip_Viscous_Wall_Direct");

        lab::ViscousCfdConfig cfg_sst = cfg_lam;
        cfg_sst.closure = lab::ViscousClosureMode::RANS_KW_SST;
        const auto res_sst = lab::solve_viscous_3d_cfd(v, idx, cfg_sst);
        LAB_CHECK(res_sst.valid && res_sst.closure_name == "RANS_kOmega_SST" &&
                  res_sst.requested_closure == "RANS_KW_SST" && res_sst.executed_closure == "RANS_KW_SST" &&
                  res_sst.turbulence_model_label == "Menter_SST_2003_WallFunc" &&
                  res_sst.eddy_viscosity_enabled && res_sst.wall_function_active && res_sst.y_plus_applicable &&
                  res_sst.wall_treatment_label == "Spalding_Wall_Function");

        lab::ViscousCfdConfig cfg_hyd;
        cfg_hyd.closure = lab::ViscousClosureMode::Laminar;
        cfg_hyd.boundary_mode = lab::ViscousBoundaryMode::HydrostaticClosedBox;
        cfg_hyd.disable_immersed_solid = true;
        cfg_hyd.custom_domain_bounds = true;
        cfg_hyd.custom_dom_min_m = {0.0, 0.0, 0.0};
        cfg_hyd.custom_dom_max_m = {1.0, 1.0, 1.0};
        cfg_hyd.nx = 10; cfg_hyd.ny = 10; cfg_hyd.nz = 10; cfg_hyd.max_outer_iters = 16;
        cfg_hyd.body_force_z_n_m3 = -1.225 * 9.81;
        const auto res_hyd = lab::solve_viscous_3d_cfd({}, {}, cfg_hyd);
        LAB_CHECK(res_hyd.valid && res_hyd.turbulence_model_label == "None_Laminar" &&
                  !res_hyd.eddy_viscosity_enabled && !res_hyd.wall_function_active && !res_hyd.y_plus_applicable &&
                  res_hyd.wall_treatment_label == "NoSlip_Quiescent_ClosedBox_Walls");
    }

    const auto cfd_mms = lab::run_cfd_mms_order_verification();
    std::printf("SCALAR_LINEAR_MMS order=%.3f scalar_only=%d passed=%d\n",
                cfd_mms.observed_order_l2, cfd_mms.scalar_linear_solver_only ? 1 : 0, cfd_mms.passed ? 1 : 0);
    LAB_CHECK(cfd_mms.valid && cfd_mms.passed && cfd_mms.scalar_linear_solver_only && cfd_mms.observed_order_l2 >= 1.85);

    const auto fea_mms = lab::run_fea_mms_order_verification();
    std::printf("FEA_MMS order=%.3f passed=%d\n", fea_mms.observed_order_l2, fea_mms.passed ? 1 : 0);
    LAB_CHECK(fea_mms.valid && fea_mms.passed && fea_mms.observed_order_l2 >= 1.90);

    const auto dossier = lab::run_canonical_vv_dossiers();
    std::printf("%s\n", dossier.markdown_summary.c_str());
    std::printf("VV_DOSSIER core=%d direct_cfd=%d all=%d [tmr=%d tm4074=%d(%s) onera=%d(%s) nafems=%d] ns_mms=%.3f sod=%.3f gci_tm4074=%.2f%% onera_cd=%.3f onera_gci=%.2f%% restart_v=%d restart_r=%d neg=%d\n",
                dossier.core_math_and_conservation_passed ? 1 : 0,
                dossier.direct_cfd_checks.all_passed ? 1 : 0,
                dossier.all_passed ? 1 : 0,
                dossier.nasa_tmr_flat_plate.passed ? 1 : 0,
                dossier.nasa_tm4074_naca0012.passed ? 1 : 0,
                dossier.nasa_tm4074_naca0012.convergence_regime.c_str(),
                dossier.onera_m6_wing.passed ? 1 : 0,
                dossier.onera_m6_wing.convergence_regime.c_str(),
                dossier.nafems_le1_membrane.passed ? 1 : 0,
                dossier.direct_cfd_checks.viscous_3d_ns_mms.observed_order_l2,
                dossier.direct_cfd_checks.rans_1d_sod_shock_tube.observed_order_l2,
                dossier.nasa_tm4074_naca0012.gci_fine_pct,
                dossier.onera_m6_wing.qoi_fine,
                dossier.onera_m6_wing.gci_fine_pct,
                dossier.restart_bit_exact_ok ? 1 : 0,
                dossier.rans_restart_bit_exact_ok ? 1 : 0,
                dossier.negative_ckpt_rejected_ok ? 1 : 0);
    LAB_CHECK(dossier.direct_cfd_checks.viscous_uniform_flow.passed);
    LAB_CHECK(dossier.direct_cfd_checks.viscous_couette_flow.passed);
    LAB_CHECK(dossier.direct_cfd_checks.viscous_poiseuille_flow.passed);
    LAB_CHECK(dossier.direct_cfd_checks.viscous_3d_ns_mms.passed);
    LAB_CHECK(dossier.direct_cfd_checks.viscous_3d_ns_mms_upwind.passed);
    LAB_CHECK(dossier.direct_cfd_checks.rans_uniform_flow.passed);
    LAB_CHECK(dossier.direct_cfd_checks.rans_1d_sod_shock_tube.passed);
    LAB_CHECK(dossier.direct_cfd_checks.cutcell_srd_freestream_preservation.passed);
    LAB_CHECK(dossier.direct_cfd_checks.prod_cutcell_momentum_fixture_ok);
    LAB_CHECK(dossier.direct_cfd_checks.prod_pressure_correction_pair_ok);
    LAB_CHECK(dossier.direct_cfd_checks.hydrostatic_closed_box_regular_ok);
    LAB_CHECK(dossier.direct_cfd_checks.hydrostatic_closed_box_stretched_ok);
    LAB_CHECK(dossier.direct_cfd_checks.hydrostatic_closed_box_cutcell_ok);
    LAB_CHECK(dossier.direct_cfd_checks.hydrostatic_multi_direction_ok);
    LAB_CHECK(std::isnan(dossier.direct_cfd_checks.cutcell_srd_freestream_preservation.observed_order_l2));
    LAB_CHECK(verify_phase5_conservative_telescoping_and_gauge());
    LAB_CHECK(dossier.cutcell_operator_checks.all_passed);
    LAB_CHECK(dossier.cutcell_operator_checks.test_a_overlap_fixture_and_matrix_ok);
    LAB_CHECK(dossier.cutcell_operator_checks.test_b_constant_preservation_ok);
    LAB_CHECK(dossier.cutcell_operator_checks.test_c_compatible_uniform_flow_ok);
    LAB_CHECK(dossier.cutcell_operator_checks.test_d_p0_linear_deviation_measured_ok);
    LAB_CHECK(dossier.cutcell_operator_checks.test_e_sphere_stability_conservation_ok);
    LAB_CHECK(dossier.cutcell_operator_checks.test_f_all_failures_rejected_ok);
    LAB_CHECK(dossier.cutcell_operator_checks.rans_flux_pair_and_modes_ok);
    LAB_CHECK(dossier.cutcell_operator_checks.cutcell_immersed_mms_refinement.valid);
    LAB_CHECK(dossier.cutcell_operator_checks.cutcell_steady_no_redist_mms.passed);
    LAB_CHECK(dossier.cutcell_operator_checks.small_cell_regime_matrix_ok);
    LAB_CHECK(dossier.subsonic_wing_controlled_cutcell.iterative_converged &&
              dossier.subsonic_wing_controlled_cutcell.monotone_convergent &&
              dossier.subsonic_wing_controlled_cutcell.solver_gci_valid &&
              (dossier.subsonic_wing_controlled_cutcell.passed ==
               dossier.subsonic_wing_controlled_cutcell.force_balance_consistent));
    LAB_CHECK(dossier.subsonic_wing_controlled_cm.iterative_converged &&
              dossier.subsonic_wing_controlled_cm.force_balance_consistent &&
              !dossier.subsonic_wing_controlled_cm.passed);
    LAB_CHECK(!dossier.subsonic_wing_controlled_cd.passed);
    LAB_CHECK(dossier.sphere_re100_laminar.valid &&
              dossier.sphere_re100_laminar.iterative_converged &&
              dossier.sphere_re100_laminar.conservation_ok &&
              !dossier.sphere_re100_laminar.passed &&
              dossier.sphere_re100_laminar.monotone_convergent &&
              !dossier.sphere_re100_laminar.reference_compatibility_ok &&
              (dossier.sphere_re100_laminar.fine_cv_vs_surface_eps_star_disc < 0.05) &&
              (dossier.sphere_re100_laminar.fine_cv_vs_surface_eps_star_phys < 0.05) &&
              dossier.sphere_re100_laminar.reference_compatibility == "COMPARABLE_3D_STEADY_LAMINAR_SPHERE_JP1999_PROVISIONAL" &&
              std::isfinite(dossier.sphere_re100_laminar.error_vs_reference_pct));
    LAB_CHECK(dossier.sphere_pressure_gauge_invariance_ok && dossier.laminar_metadata_verified_ok);
    LAB_CHECK(dossier.force_integration_checks.cv_uniform_flow_zero_ok &&
              dossier.force_integration_checks.cv_gauge_offset_invariant_ok &&
              dossier.force_integration_checks.cv_hydrostatic_nonuniform_ok &&
              dossier.force_integration_checks.cv_couette_face_tractions_ok &&
              dossier.force_integration_checks.cv_poiseuille_balance_ok &&
              dossier.force_integration_checks.cv_invalid_surfaces_all_rejected_ok);
    LAB_CHECK(dossier.nasa_tmr_naca0012_val.reference_compatibility == "INCOMPATIBLE_REFERENCE_3D_AR3_VS_2D_AIRFOIL");
    LAB_CHECK(!dossier.nasa_tmr_naca0012_val.has_independent_reference);
    LAB_CHECK(std::isnan(dossier.nasa_tmr_naca0012_val.reference_value));
    LAB_CHECK(dossier.geometry_meshing_checks.all_passed);
    LAB_CHECK(dossier.geometry_meshing_checks.invalid_geometries_rejected_count == 7);
    LAB_CHECK(dossier.force_integration_checks.all_passed);
    LAB_CHECK(dossier.core_math_and_conservation_passed);
    LAB_CHECK(dossier.conservation_ok);
    LAB_CHECK(dossier.restart_bit_exact_ok && dossier.rans_restart_bit_exact_ok && dossier.negative_ckpt_rejected_ok);
    LAB_CHECK(dossier.nasa_tmr_flat_plate.benchmark_name == "Analytical_Schultz_Grunow_Flat_Plate_Quadrature");
    LAB_CHECK(dossier.nasa_tmr_flat_plate.has_independent_reference);
    LAB_CHECK(!dossier.nasa_tm4074_naca0012.has_independent_reference && dossier.nasa_tm4074_naca0012.discretization_only);
    LAB_CHECK(!dossier.onera_m6_wing.has_independent_reference && dossier.onera_m6_wing.discretization_only);
    LAB_CHECK(dossier.nafems_le1_membrane.benchmark_name == "Rectangular_Mindlin_CQUAD8_vs_Navier_Plate");
    LAB_CHECK(!dossier.nafems_le1_membrane.mass_imbalance_available &&
              !dossier.nafems_le1_membrane.momentum_imbalance_available &&
              std::isnan(dossier.nafems_le1_membrane.mass_imbalance_pct) &&
              dossier.nafems_le1_membrane.mass_cons_diag_status == lab::DiagnosticState::NotApplicable);
    LAB_CHECK(dossier.nafems_le1_membrane.has_independent_reference && !dossier.nafems_le1_membrane.discretization_only);
    LAB_CHECK(!std::isfinite(dossier.nafems_le1_membrane.gci_fine_pct) && !dossier.nafems_le1_membrane.solver_gci_valid);
    LAB_CHECK(dossier.structural_phase6a.all_passed &&
              dossier.structural_phase6a.negative_tests_passed == dossier.structural_phase6a.negative_tests_total);
    const auto p6 = lab::run_structural_phase6_thermal_verification();
    LAB_CHECK(p6.all_passed);
    const auto p7 = lab::run_phase7_propulsion_flight_control_verification();
    LAB_CHECK(p7.all_passed);
    verify_high_altitude_atmosphere();
    const auto p8 = lab::run_phase8_multiphysics_env_verification();
    LAB_CHECK(p8.all_passed);
    const auto p9 = lab::run_phase9_invention_experimentation_verification();
    LAB_CHECK(p9.all_passed);
    const auto p10 = lab::run_phase10_scientific_evidence_verification();
    LAB_CHECK(p10.all_passed);
    const auto f7 = lab::run_phase7_credibility_uncertainty_verification();
    LAB_CHECK(f7.all_passed);
    const auto f8 = lab::run_phase_f8_verification();
    LAB_CHECK(f8.all_passed);
    return 0;
}
