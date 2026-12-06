#include "lab/verification_vv.hpp"
#include "lab/viscous_3d_cfd.hpp"
#include "lab/test_assert.hpp"

#include <cmath>
#include <cstdio>

int main() {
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
    }

    const auto cfd_mms = lab::run_cfd_mms_order_verification();
    std::printf("CFD_MMS order=%.3f passed=%d\n", cfd_mms.observed_order_l2, cfd_mms.passed ? 1 : 0);
    LAB_CHECK(cfd_mms.valid && cfd_mms.passed && cfd_mms.observed_order_l2 >= 1.85);

    const auto fea_mms = lab::run_fea_mms_order_verification();
    std::printf("FEA_MMS order=%.3f passed=%d\n", fea_mms.observed_order_l2, fea_mms.passed ? 1 : 0);
    LAB_CHECK(fea_mms.valid && fea_mms.passed && fea_mms.observed_order_l2 >= 1.90);

    const auto dossier = lab::run_canonical_vv_dossiers();
    std::printf("%s\n", dossier.markdown_summary.c_str());
    std::printf("VV_DOSSIER core=%d all=%d [tmr=%d tm4074=%d(%s) onera=%d(%s) nafems=%d] gci_tm4074=%.2f%% onera_cd=%.3f onera_gci=%.2f%% onera_mass=%.2f%% mass_imb=%.3f%% mom_imb=%.3f%% restart=%d\n",
                dossier.core_math_and_conservation_passed ? 1 : 0,
                dossier.all_passed ? 1 : 0,
                dossier.nasa_tmr_flat_plate.passed ? 1 : 0,
                dossier.nasa_tm4074_naca0012.passed ? 1 : 0,
                dossier.nasa_tm4074_naca0012.convergence_regime.c_str(),
                dossier.onera_m6_wing.passed ? 1 : 0,
                dossier.onera_m6_wing.convergence_regime.c_str(),
                dossier.nafems_le1_membrane.passed ? 1 : 0,
                dossier.nasa_tm4074_naca0012.gci_fine_pct,
                dossier.onera_m6_wing.qoi_fine,
                dossier.onera_m6_wing.gci_fine_pct,
                dossier.onera_m6_wing.mass_imbalance_pct,
                dossier.conservation_mass_error_pct,
                dossier.conservation_momentum_error_pct,
                dossier.restart_bit_exact_ok ? 1 : 0);
    LAB_CHECK(dossier.core_math_and_conservation_passed);
    LAB_CHECK(dossier.conservation_ok);
    LAB_CHECK(dossier.restart_bit_exact_ok);
    LAB_CHECK(dossier.nasa_tmr_flat_plate.benchmark_name == "Analytical_Schultz_Grunow_Flat_Plate_Quadrature");
    LAB_CHECK(dossier.nasa_tmr_flat_plate.has_independent_reference);
    LAB_CHECK(!dossier.nasa_tm4074_naca0012.has_independent_reference && dossier.nasa_tm4074_naca0012.discretization_only);
    LAB_CHECK(!dossier.onera_m6_wing.has_independent_reference && dossier.onera_m6_wing.discretization_only);
    LAB_CHECK(dossier.nafems_le1_membrane.has_independent_reference && !dossier.nafems_le1_membrane.discretization_only);
    return 0;
}
