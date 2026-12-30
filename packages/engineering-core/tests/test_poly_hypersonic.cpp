#include "lab/hypersonic_multiphase.hpp"
#include "lab/unstructured_poly_fvm.hpp"
#include "lab/viscous_3d_cfd.hpp"

#include <cmath>
#include <cstdio>
#include <filesystem>
#include <limits>

#define CHECK(cond) do { if (!(cond)) { std::fprintf(stderr, "CHECK FAILED: %s (line %d)\n", #cond, __LINE__); return 1; } } while (0)

int main() {
    // 1. Body-Fitted Arbitrary Unstructured Tet + Dual-Polyhedral FVM + Green-Gauss + .vtu
    lab::UnstructuredFvmConfig pcfg;
    pcfg.nx_div = 10; pcfg.ny_div = 5; pcfg.nz_div = 5;
    pcfg.airspeed_m_s = 32.0; pcfg.max_iters = 40;
    const auto poly = lab::solve_unstructured_poly_fvm(pcfg);
    std::printf("POLY_FVM tets=%d poly=%d faces=%d gg_err=%.2e mass_imb=%.3f%% dp=%.2fPa\n",
                poly.n_tet_cells, poly.n_poly_cells, poly.n_faces,
                poly.green_gauss_linear_error, poly.mass_flux_imbalance_pct, poly.pressure_drop_pa);
    CHECK(poly.valid && poly.converged);
    CHECK(poly.n_tet_cells > 0 && poly.n_poly_cells > 0);
    CHECK(poly.green_gauss_linear_error < 1e-10);
    CHECK(lab::export_unstructured_vtu(poly, "test_poly_mesh.vtu"));
    CHECK(std::filesystem::file_size("test_poly_mesh.vtu") > 1000);
    std::filesystem::remove("test_poly_mesh.vtu");

    // 2. Hypersonic 5-Species Real-Gas Equilibrium + Fay-Riddell + Tauber-Sutton
    lab::HypersonicRealGasParams hp;
    hp.mach = 12.0; hp.altitude_km = 48.0; hp.nose_radius_m = 0.18;
    const auto hr = lab::evaluate_hypersonic_real_gas(hp);
    std::printf("HYPERSONIC M=%.1f gamma_eff=%.3f T0_ideal=%.0fK T0_real=%.0fK rho2/1=%.2f q_tot=%.1fW/cm2 Tw=%.0fK\n",
                hp.mach, hr.gamma_eff, hr.ideal_gas_stagnation_t_k, hr.real_gas_stagnation_t_k,
                hr.normal_shock_density_ratio, hr.total_stagnation_heat_w_cm2, hr.radiation_eq_wall_temp_k);
    CHECK(hr.valid && hr.gamma_eff < 1.38 && hr.real_gas_stagnation_t_k < hr.ideal_gas_stagnation_t_k);
    CHECK(hr.normal_shock_density_ratio > 6.0 && hr.y_o_atom > 0.01 && hr.total_stagnation_heat_w_cm2 > 10.0);

    // 3. Prescribed-surface seaplane planing screen
    lab::VofPlaningParams vp;
    vp.speed_m_s = 14.5; vp.trim_deg = 5.5; vp.deadrise_deg = 18.0;
    const auto vr = lab::solve_vof_seaplane_planing(vp);
    std::printf("PLANING_SCREEN Cv=%.2f lift=%.1fN reference=%.1fN difference=%.1f%% wet=%.2fm crest=%.4fm\n",
                vr.froude_beam, vr.vof_hydro_lift_n, vr.savitsky_lift_n,
                vr.lift_difference_pct_of_reference, vr.spray_root_wetting_m, vr.wave_crest_m);
    CHECK(vr.valid && vr.vof_hydro_lift_n > 20.0 && vr.vof_hydro_drag_n > 1.0 && !vr.free_surface_eta_m.empty());
    CHECK(std::abs(vr.froude_beam - 14.5 / std::sqrt(9.81 * 0.24)) < 1e-12);
    CHECK(std::abs(vr.lift_difference_pct_of_reference -
                   100.0 * std::abs(vr.vof_hydro_lift_n / vr.savitsky_lift_n - 1.0)) < 1e-12);
    vp.trim_deg = 0.0;
    CHECK(!lab::solve_vof_seaplane_planing(vp).valid);
    vp.trim_deg = 5.5;
    vp.speed_m_s = std::numeric_limits<double>::infinity();
    CHECK(!lab::solve_vof_seaplane_planing(vp).valid);
    vp.speed_m_s = 14.5;
    vp.nz = 49;
    CHECK(!lab::solve_vof_seaplane_planing(vp).valid);

    // 4. Composite Hygrothermal Swelling + Norton-Bailey Creep
    lab::HygrothermalCreepParams hcp;
    hcp.temp_c = 135.0; hcp.moisture_pct = 1.1; hcp.exposure_hours = 2000.0;
    const auto hcr = lab::evaluate_hygrothermal_creep(hcp);
    std::printf("HYGRO_CREEP swell=%.0fue mismatch=%.1fMPa wetTgMargin=%.1fC creep=%.1fue FoS=%.2f\n",
                hcr.hygro_swelling_strain_ue, hcr.thermal_mismatch_stress_mpa,
                hcr.wet_tg_margin_c, hcr.norton_creep_strain_ue, hcr.net_safety_factor);
    CHECK(hcr.valid && hcr.hygro_swelling_strain_ue > 5000.0 && hcr.norton_creep_strain_ue > 0.0);

    // 5. Pure C++20 glTF 2.0 (.gltf + .bin) & Wavefront .obj Export
    std::vector<std::array<float, 3>> wv;
    std::vector<std::uint32_t> wi;
    lab::build_verification_wing_mesh(1.5, 0.28, 0.16, 8.0, 0.12, wv, wi);
    std::vector<std::array<float, 3>> wn(wv.size(), {0.0f, 0.0f, 1.0f});
    CHECK(lab::export_surface_gltf2_and_obj(wv, wn, wi, "test_wing_pbr"));
    CHECK(std::filesystem::exists("test_wing_pbr.gltf"));
    CHECK(std::filesystem::exists("test_wing_pbr.bin"));
    CHECK(std::filesystem::exists("test_wing_pbr.obj"));
    std::filesystem::remove("test_wing_pbr.gltf");
    std::filesystem::remove("test_wing_pbr.bin");
    std::filesystem::remove("test_wing_pbr.obj");

    return 0;
}
