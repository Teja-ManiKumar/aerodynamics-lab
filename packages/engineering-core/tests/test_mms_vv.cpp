#include "lab/verification_vv.hpp"
#include "lab/viscous_3d_cfd.hpp"

#include <cassert>
#include <cstdio>

#define CHECK(cond) do { if (!(cond)) { std::fprintf(stderr, "CHECK FAILED: %s (line %d)\n", #cond, __LINE__); return 1; } } while (0)

int main() {
    const auto cfd_mms = lab::run_cfd_mms_order_verification();
    std::printf("CFD_MMS order=%.3f passed=%d\n", cfd_mms.observed_order_l2, cfd_mms.passed ? 1 : 0);
    CHECK(cfd_mms.valid && cfd_mms.passed && cfd_mms.observed_order_l2 >= 1.85);

    const auto fea_mms = lab::run_fea_mms_order_verification();
    std::printf("FEA_MMS order=%.3f passed=%d\n", fea_mms.observed_order_l2, fea_mms.passed ? 1 : 0);
    CHECK(fea_mms.valid && fea_mms.passed && fea_mms.observed_order_l2 >= 1.90);

    const auto dossier = lab::run_canonical_vv_dossiers();
    std::printf("%s\n", dossier.markdown_summary.c_str());
    std::printf("VV_DOSSIER core=%d all=%d [tmr=%d tm4074=%d onera=%d nafems=%d] gci_tm4074=%.2f%% onera_cd=%.3f onera_gci=%.2f%% onera_mass=%.2f%% mass_imb=%.3f%% mom_imb=%.3f%% restart=%d\n",
                dossier.core_math_and_conservation_passed ? 1 : 0,
                dossier.all_passed ? 1 : 0,
                dossier.nasa_tmr_flat_plate.passed ? 1 : 0,
                dossier.nasa_tm4074_naca0012.passed ? 1 : 0,
                dossier.onera_m6_wing.passed ? 1 : 0,
                dossier.nafems_le1_membrane.passed ? 1 : 0,
                dossier.nasa_tm4074_naca0012.gci_fine_pct,
                dossier.onera_m6_wing.qoi_fine,
                dossier.onera_m6_wing.gci_fine_pct,
                dossier.onera_m6_wing.mass_imbalance_pct,
                dossier.conservation_mass_error_pct,
                dossier.conservation_momentum_error_pct,
                dossier.restart_bit_exact_ok ? 1 : 0);
    CHECK(dossier.core_math_and_conservation_passed);
    CHECK(dossier.conservation_ok);
    CHECK(dossier.restart_bit_exact_ok);
    CHECK(dossier.nasa_tmr_flat_plate.has_independent_reference);
    CHECK(!dossier.nasa_tm4074_naca0012.has_independent_reference && dossier.nasa_tm4074_naca0012.discretization_only);
    CHECK(!dossier.onera_m6_wing.has_independent_reference && dossier.onera_m6_wing.discretization_only);
    CHECK(dossier.nafems_le1_membrane.has_independent_reference && !dossier.nafems_le1_membrane.discretization_only);
    return 0;
}
