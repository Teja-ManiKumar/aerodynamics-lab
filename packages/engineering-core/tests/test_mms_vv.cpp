#include "lab/verification_vv.hpp"
#include "lab/viscous_3d_cfd.hpp"
#include "lab/test_assert.hpp"

#include <cmath>
#include <cstdio>
#include <string>

int main(int argc, char **argv) {
    if (argc >= 3 && std::string(argv[1]) == "--dump-wing-json") {
        return lab::export_vv_wing_studies_json(argv[2]) ? 0 : 1;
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
        return (fc.all_passed && cc.all_passed && dc.all_passed) ? 0 : 1;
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
              dossier.subsonic_wing_controlled_cutcell.passed);
    LAB_CHECK(dossier.sphere_re100_laminar.valid &&
              dossier.sphere_re100_laminar.error_vs_reference_pct < 10.0);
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
    LAB_CHECK(dossier.nafems_le1_membrane.has_independent_reference && !dossier.nafems_le1_membrane.discretization_only);
    LAB_CHECK(!std::isfinite(dossier.nafems_le1_membrane.gci_fine_pct) && !dossier.nafems_le1_membrane.solver_gci_valid);
    return 0;
}
