#include "lab/cfd_multiphysics_pro.hpp"
#include "lab/conformal_volume_mesher.hpp"
#include "lab/controls_and_systems.hpp"
#include "lab/electrical_systems.hpp"
#include "lab/fea_enterprise_pro.hpp"
#include "lab/flight_rk4.hpp"
#include "lab/hpc_compute_backend.hpp"
#include "lab/live_aero_vlm_cad.hpp"
#include "lab/mass_properties.hpp"
#include "lab/mesh_amr_prism.hpp"
#include "lab/multiphysics_coupled.hpp"
#include "lab/multiphysics_domain_pro.hpp"
#include "lab/nonlinear_fea.hpp"
#include "lab/solver_upgrades_g04_g30.hpp"
#include "lab/solver_identity.hpp"
#include "lab/thermal_physics.hpp"
#include "lab/units_and_sparse.hpp"
#include "lab/unstructured_compressible_rans.hpp"
#include "lab/verification_vv.hpp"
#include "lab/viscous_3d_cfd.hpp"

#include <cassert>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>
#include <limits>
#include <stdexcept>
#include <type_traits>
#include <vector>

#define CHECK(cond) do { if (!(cond)) { std::fprintf(stderr, "CHECK FAILED: %s (line %d)\n", #cond, __LINE__); return 1; } } while (0)

int main() {
    // Keep dimensions and extrema fixed. The identity has to cover every
    // element, not just the counts and extrema of the published field.
    {
        auto changed = [](const auto &data, auto mutate) {
            auto copy = data;
            mutate(copy);
            return lab::solver_digest("probe", data) != lab::solver_digest("probe", copy);
        };
        lab::ConformalFeaMesh mesh;
        mesh.nodes_m = {{{0,0,0}}, {{0.2,0.3,0.4}}, {{1,1,1}}};
        mesh.hex_elements.push_back({0,1,2,3,4,5,6,7});
        CHECK(changed(mesh, [](auto &x) { x.nodes_m[1][2] += 1e-12; }));
        CHECK(changed(mesh, [](auto &x) { std::swap(x.hex_elements[0][1], x.hex_elements[0][2]); }));
        lab::ConformalCfdMesh fluid;
        fluid.cells.resize(2);
        fluid.faces.resize(1);
        fluid.faces[0].owner = 0;
        CHECK(changed(fluid, [](auto &x) { x.faces[0].owner = 1; }));
        CHECK(changed(fluid, [](auto &x) { x.cells[1].centroid_m[0] += 1e-9; }));
        lab::NonlinearFeaResult solid;
        solid.nodal_disp_m = {0, 1e-6, 1e-3};
        solid.elem_stress_avg_pa.resize(3);
        solid.elem_strain_avg.resize(3);
        CHECK(changed(solid, [](auto &x) { x.nodal_disp_m[1] += 1e-15; }));
        CHECK(changed(solid, [](auto &x) { x.elem_stress_avg_pa[1][2] += 1; }));
        CHECK(changed(solid, [](auto &x) { x.elem_strain_avg[1][3] += 1e-13; }));
        lab::ViscousCfdResult flow;
        flow.field_temp_k = {270, 300, 350};
        flow.field_u = {-5, 0, 5};
        CHECK(changed(flow, [](auto &x) { x.field_temp_k[1] += 0.5f; }));
        CHECK(changed(flow, [](auto &x) { x.field_u[1] += 0.001f; }));
        CHECK(changed(flow, [](auto &x) { x.termination_reason = "STOP"; }));
        CHECK(!changed(flow, [](auto &x) { x.elapsed_ms += 100; }));
        lab::NonlinearFeaConfig loads;
        loads.region_materials.resize(2);
        CHECK(changed(loads, [](auto &x) { x.region_materials[1].density_kg_m3 += 1; }));
        CHECK(changed(loads, [](auto &x) { x.fixed_node_indices.push_back(2); }));
        lab::ViscousCfdConfig config;
        CHECK(changed(config, [](auto &x) { x.dt_s *= 0.5; }));
        CHECK(changed(config, [](auto &x) { x.turbulence_intensity += 0.01; }));
        CHECK(!changed(config, [](auto &x) { x.slice_axis = 2; x.slice_norm = 0.1; }));
    }
    // 1. Verify strong dimensional SI arithmetic & fail-closed Reynolds number checks
    using namespace lab::units;
    static_assert(std::is_same_v<decltype(Mass(1.0) * Acceleration(1.0)), Force>, "Force = Mass * Acceleration");
    static_assert(std::is_same_v<decltype(Force(1.0) / Area(1.0)), Pressure>, "Pressure = Force / Area");
    static_assert(std::is_same_v<decltype(Force(1.0) * Length(1.0)), Energy>, "Energy = Force * Length");
    static_assert(std::is_same_v<decltype(Energy(1.0) / Time(1.0)), Power>, "Power = Energy / Time");
    static_assert(std::is_same_v<decltype(Pressure(1.0) * Time(1.0)), DynamicViscosity>, "mu = Pressure * Time");
    static_assert(std::is_same_v<decltype(DynamicViscosity(1.0) / Density(1.0)), KinematicViscosity>, "nu = mu / rho");

    const auto rho = kg_per_m3(1.225);
    const auto v = m_per_s(32.0);
    const auto c = meters(0.30);
    const DynamicViscosity mu(1.81e-5);
    const double re = reynolds_number(rho, v, c, mu);
    const Pressure q = dynamic_pressure(rho, v);
    CHECK(re > 6.0e5 && std::abs(q.si() - 627.2) < 1e-6);
    CHECK(reynolds_number(rho, m_per_s(0.0), c, mu) == 0.0);
    CHECK(std::abs(reynolds_number(kg_per_m3(1.225), m_per_s(10.0), meters(1.0), DynamicViscosity(1e-20)) - 1.225e21) < 1e10);
    CHECK(std::abs(kinematic_viscosity(mu, rho).si() - (1.81e-5 / 1.225)) < 1e-12);

    auto expect_invalid_re = [&](Density r_in, Velocity v_in, Length l_in, DynamicViscosity mu_in, const char *expected_err) {
        double out_re = -1.0;
        std::string err;
        const bool ok = try_reynolds_number(r_in, v_in, l_in, mu_in, out_re, &err);
        bool threw = false;
        try {
            (void)reynolds_number(r_in, v_in, l_in, mu_in);
        } catch (const std::invalid_argument &) {
            threw = true;
        }
        return !ok && err == expected_err && threw;
    };
    CHECK(expect_invalid_re(rho, v, c, DynamicViscosity(0.0), "invalid_viscosity"));
    CHECK(expect_invalid_re(rho, v, c, DynamicViscosity(-1e-5), "invalid_viscosity"));
    CHECK(expect_invalid_re(rho, v, c, DynamicViscosity(std::numeric_limits<double>::quiet_NaN()), "invalid_viscosity"));
    CHECK(expect_invalid_re(Density(0.0), v, c, mu, "invalid_density"));
    CHECK(expect_invalid_re(rho, m_per_s(-1.0), c, mu, "invalid_velocity"));
    CHECK(expect_invalid_re(rho, v, meters(0.0), mu, "invalid_length"));

    // 2. Verify scaled IEEE-safe norms (LAPACK LASSQ scaling invariant, no NaN masking)
    CHECK(lab::vector_norm2({}) == 0.0);
    CHECK(lab::vector_norm2({0.0, 0.0, 0.0}) == 0.0);
    CHECK(std::abs(lab::vector_norm2({3.0, 4.0}) - 5.0) < 1e-14);
    CHECK(std::abs(lab::vector_norm2({3.0e200, 4.0e200}) - 5.0e200) <= 1e186);
    CHECK(std::abs(lab::vector_norm2({3.0e-200, 4.0e-200}) - 5.0e-200) <= 1e-214);
    CHECK(std::abs(lab::vector_norm2({1.0e200, 1.0, 1.0e-200}) - 1.0e200) <= 1e186);
    CHECK(std::isnan(lab::vector_norm2({std::numeric_limits<double>::quiet_NaN()})));
    CHECK(std::isnan(lab::vector_norm2({1.0, std::numeric_limits<double>::quiet_NaN(), 2.0})));
    CHECK(std::isinf(lab::vector_norm2({std::numeric_limits<double>::infinity(), 1.0})));
    CHECK(std::isinf(lab::vector_norm2({-std::numeric_limits<double>::infinity(), 1.0})));
    CHECK(std::isnan(lab::vector_norm_inf({1.0, std::numeric_limits<double>::quiet_NaN()})));

    // 3. Preserve original 64-DOF tridiagonal Poisson AMG-CG check (Fixture G baseline)
    {
        const int n = 64;
        std::vector<int> rows_i, cols_i;
        std::vector<double> v_val, rhs(n, 1.0);
        for (int i = 0; i < n; ++i) {
            rows_i.push_back(i); cols_i.push_back(i); v_val.push_back(2.0);
            if (i > 0) { rows_i.push_back(i); cols_i.push_back(i - 1); v_val.push_back(-1.0); }
            if (i + 1 < n) { rows_i.push_back(i); cols_i.push_back(i + 1); v_val.push_back(-1.0); }
        }
        lab::CsrMatrix mat;
        CHECK(mat.build_from_triplets_checked(n, rows_i, cols_i, v_val));
        std::vector<double> sol(n, 0.0);
        const auto srep = lab::solve_cg_amg(mat, rhs, sol, 400, 1e-10);
        std::printf("CSR_AMG_CG conv=%d iters=%d threads=%d rel=%.2e\n",
                    srep.converged ? 1 : 0, srep.iterations, srep.omp_threads_used, srep.relative_residual);
        CHECK(srep.converged && !srep.nonfinite_detected && srep.relative_residual <= 1e-9);
        CHECK(srep.preconditioner_name == "recursive_spd_pair_aggregation_amg");
    }

    // 4. Phase 4 Sparse Matrix Integrity, Duplicate Summation, Aliasing & Preconditioner SPD Verification
    {
        lab::CsrMatrix dup_m;
        CHECK(dup_m.build_from_triplets_checked(2, {0, 0, 0, 1, 1}, {0, 0, 1, 0, 1}, {2.0, 2.0, 1.0, 1.0, 3.0}));
        const auto d_diag = dup_m.diagonal();
        CHECK(std::abs(d_diag[0] - 4.0) < 1e-15 && std::abs(d_diag[1] - 3.0) < 1e-15);
        std::vector<double> x{1.0, 2.0}, y;
        CHECK(dup_m.matvec_checked(x, y));
        CHECK(std::abs(y[0] - 6.0) < 1e-14 && std::abs(y[1] - 7.0) < 1e-14);
        CHECK(std::abs(lab::matrix_norm_inf(dup_m) - 5.0) < 1e-14);

        // Enforce non-aliasing & dimension contract on matvec
        std::string mv_err;
        CHECK(!dup_m.matvec_checked(x, x, &mv_err) && mv_err == "matvec_aliasing_unsupported");
        bool mv_threw = false;
        try {
            dup_m.matvec(x, x);
        } catch (const std::invalid_argument &) {
            mv_threw = true;
        }
        CHECK(mv_threw);
        CHECK(!dup_m.matvec_checked({1.0}, y, &mv_err) && mv_err == "matvec_dimension_mismatch");

        // Zero entry preservation
        lab::CsrMatrix z_m;
        CHECK(z_m.build_from_triplets_checked(2, {0, 0, 1}, {0, 1, 1}, {2.0, 0.0, 3.0}));
        CHECK(z_m.nnz() == 3);

        // Preconditioner linearity, symmetry, positivity on 64-DOF SPD Poisson
        const int n = 64;
        std::vector<int> r64, c64;
        std::vector<double> v64;
        for (int i = 0; i < n; ++i) {
            r64.push_back(i); c64.push_back(i); v64.push_back(2.0);
            if (i > 0) { r64.push_back(i); c64.push_back(i - 1); v64.push_back(-1.0); }
            if (i + 1 < n) { r64.push_back(i); c64.push_back(i + 1); v64.push_back(-1.0); }
        }
        lab::CsrMatrix m64;
        CHECK(m64.build_from_triplets_checked(n, r64, c64, v64));
        std::vector<double> u(n, 0.0), w(n, 0.0), comb(n, 0.0), mu(n), mw(n), mcomb(n);
        for (int i = 0; i < n; ++i) {
            u[i] = std::sin(0.17 * (i + 1));
            w[i] = std::cos(0.31 * (i + 1));
            comb[i] = 2.5 * u[i] - 1.25 * w[i];
        }
        CHECK(lab::apply_cg_amg_preconditioner(m64, u, mu));
        CHECK(lab::apply_cg_amg_preconditioner(m64, w, mw));
        CHECK(lab::apply_cg_amg_preconditioner(m64, comb, mcomb));
        double lin_err = 0.0, u_mw = 0.0, w_mu = 0.0, u_mu = 0.0;
        for (int i = 0; i < n; ++i) {
            lin_err = std::max(lin_err, std::abs(mcomb[i] - (2.5 * mu[i] - 1.25 * mw[i])));
            u_mw += u[i] * mw[i];
            w_mu += w[i] * mu[i];
            u_mu += u[i] * mu[i];
        }
        CHECK(lin_err <= 1e-12 * lab::vector_norm2(mcomb));
        CHECK(std::abs(u_mw - w_mu) <= 1e-12 * (lab::vector_norm2(u) * lab::vector_norm2(mw) + 1.0));
        CHECK(u_mu > 0.0);
    }

    // 5. Phase 4 Scale-Independent Solver Fixtures A-G
    // Fixture A: Small SPD A = [[4,1],[1,3]], b = [6,7], x_exact = [1,2]
    {
        lab::CsrMatrix A;
        CHECK(A.build_from_triplets_checked(2, {0, 0, 1, 1}, {0, 1, 0, 1}, {4.0, 1.0, 1.0, 3.0}));
        std::vector<double> b{6.0, 7.0}, x(2, 0.0);
        const auto rep = lab::solve_cg_amg(A, b, x, 100, 1e-12);
        CHECK(rep.converged && !rep.nonfinite_detected);
        CHECK(std::abs(x[0] - 1.0) < 1e-11 && std::abs(x[1] - 2.0) < 1e-11);
        CHECK(rep.final_residual <= 1e-12 * lab::vector_norm2(b));
        CHECK(rep.backward_error_inf <= 1e-12);
    }

    // Fixture B: Nonsymmetric A = [[4,1],[2,3]], b = [6,8], x_exact = [1,2]
    {
        lab::CsrMatrix A;
        CHECK(A.build_from_triplets_checked(2, {0, 0, 1, 1}, {0, 1, 0, 1}, {4.0, 1.0, 2.0, 3.0}));
        std::vector<double> b{6.0, 8.0}, x_cg(2, 0.0), x_bi(2, 0.0);
        const auto cg_rej = lab::solve_cg_amg(A, b, x_cg, 100, 1e-12);
        CHECK(!cg_rej.converged && cg_rej.termination_reason == "nonsymmetric_operator_abort");
        const auto bi_ok = lab::solve_bicgstab(A, b, x_bi, 100, 1e-12);
        CHECK(bi_ok.converged && !bi_ok.nonfinite_detected);
        CHECK(std::abs(x_bi[0] - 1.0) < 1e-11 && std::abs(x_bi[1] - 2.0) < 1e-11);
    }

    // Fixture C: Scaled equivalent systems (s A) x = s b across extreme IEEE scales
    for (double s : {1.0e-100, 1.0e-20, 1.0e20, 1.0e100}) {
        lab::CsrMatrix As_spd, As_ns;
        CHECK(As_spd.build_from_triplets_checked(2, {0, 0, 1, 1}, {0, 1, 0, 1}, {4.0 * s, 1.0 * s, 1.0 * s, 3.0 * s}));
        CHECK(As_ns.build_from_triplets_checked(2, {0, 0, 1, 1}, {0, 1, 0, 1}, {4.0 * s, 1.0 * s, 2.0 * s, 3.0 * s}));
        std::vector<double> b_spd{6.0 * s, 7.0 * s}, b_ns{6.0 * s, 8.0 * s}, x_spd(2, 0.0), x_ns(2, 0.0);
        const auto rc = lab::solve_cg_amg(As_spd, b_spd, x_spd, 100, 1e-12);
        const auto rb = lab::solve_bicgstab(As_ns, b_ns, x_ns, 100, 1e-12);
        CHECK(rc.converged && !rc.nonfinite_detected && std::abs(x_spd[0] - 1.0) < 1e-11 && std::abs(x_spd[1] - 2.0) < 1e-11);
        CHECK(rb.converged && !rb.nonfinite_detected && std::abs(x_ns[0] - 1.0) < 1e-11 && std::abs(x_ns[1] - 2.0) < 1e-11);
    }

    // Fixture D: Small nonzero solution 2x = 2e-30 -> x = 1e-30
    {
        lab::CsrMatrix A1;
        CHECK(A1.build_from_triplets_checked(1, {0}, {0}, {2.0}));
        std::vector<double> b1{2.0e-30}, x_cg{0.0}, x_bi{0.0};
        const auto rcg = lab::solve_cg_amg(A1, b1, x_cg, 20, 1e-12);
        const auto rbi = lab::solve_bicgstab(A1, b1, x_bi, 20, 1e-12);
        CHECK(rcg.converged && std::abs(x_cg[0] - 1.0e-30) <= 1.0e-42);
        CHECK(rbi.converged && std::abs(x_bi[0] - 1.0e-30) <= 1.0e-42);
    }

    // Fixture E: Zero right-hand side b = 0 with x0 = 0 and x0 != 0
    {
        lab::CsrMatrix A;
        CHECK(A.build_from_triplets_checked(2, {0, 0, 1, 1}, {0, 1, 0, 1}, {4.0, 1.0, 1.0, 3.0}));
        std::vector<double> b0{0.0, 0.0}, x0{0.0, 0.0};
        const auto r0 = lab::solve_cg_amg(A, b0, x0, 50, 1e-10);
        CHECK(r0.converged && r0.zero_rhs && r0.final_residual == 0.0 && r0.backward_error_inf == 0.0);

        std::vector<double> x_nz_cg{5.0, -3.0}, x_nz_bi{5.0, -3.0};
        const auto r_nz_cg = lab::solve_cg_amg(A, b0, x_nz_cg, 50, 1e-12, 1e-12);
        const auto r_nz_bi = lab::solve_bicgstab(A, b0, x_nz_bi, 50, 1e-12, 1e-12);
        CHECK(r_nz_cg.converged && r_nz_cg.zero_rhs && r_nz_cg.final_residual <= 1e-12);
        CHECK(r_nz_bi.converged && r_nz_bi.zero_rhs && r_nz_bi.final_residual <= 1e-12);
    }

    // Fixture F: Invalid systems, malformed inputs & indefinite rejection
    {
        // 1. Malformed CSR
        lab::CsrMatrix bad_csr;
        bad_csr.n = 2;
        bad_csr.row_ptr = {0, 2, 1}; // decreasing
        bad_csr.col_ind = {0, 1};
        bad_csr.values = {1.0, 1.0};
        std::string verr;
        CHECK(!bad_csr.validate(&verr));
        std::vector<double> x_tmp(2, 0.0);
        CHECK(!lab::solve_cg_amg(bad_csr, {1.0, 1.0}, x_tmp).converged);
        CHECK(!lab::solve_bicgstab(bad_csr, {1.0, 1.0}, x_tmp).converged);

        // 2. Mismatched triplet counts
        lab::CsrMatrix bad_cnt;
        std::string aerr;
        CHECK(!bad_cnt.build_from_triplets_checked(2, {0, 1}, {0, 1}, {1.0}, &aerr) && aerr == "triplet_dimension_mismatch");
        CHECK(!lab::solve_cg_amg(bad_cnt, {1.0, 1.0}, x_tmp).converged);

        // 3. Invalid indices & overflow accumulation
        lab::CsrMatrix bad_idx;
        CHECK(!bad_idx.build_from_triplets_checked(2, {0, 2}, {0, 1}, {1.0, 1.0}, &aerr) && aerr == "invalid_triplet_index");
        lab::CsrMatrix bad_ovf;
        CHECK(!bad_ovf.build_from_triplets_checked(1, {0, 0}, {0, 0}, {1.0e308, 1.0e308}, &aerr) && aerr == "triplet_accumulation_overflow");

        // 4. Nonfinite matrix coefficient
        lab::CsrMatrix bad_val;
        CHECK(!bad_val.build_from_triplets_checked(1, {0}, {0}, {std::numeric_limits<double>::quiet_NaN()}, &aerr));
        lab::CsrMatrix manual_nan;
        manual_nan.set_identity(1);
        manual_nan.values[0] = std::numeric_limits<double>::quiet_NaN();
        std::vector<double> x1{0.0};
        CHECK(!lab::solve_cg_amg(manual_nan, {1.0}, x1).converged);

        // 5-9. Nonfinite RHS, nonfinite x0, invalid tol, invalid budget, incompatible dimensions
        lab::CsrMatrix id2;
        id2.set_identity(2);
        std::vector<double> x2{0.0, 0.0};
        const auto rn_b = lab::solve_cg_amg(id2, {1.0, std::numeric_limits<double>::quiet_NaN()}, x2);
        CHECK(!rn_b.converged && rn_b.nonfinite_detected);
        std::vector<double> x2_nan{0.0, std::numeric_limits<double>::quiet_NaN()};
        const auto rn_x = lab::solve_cg_amg(id2, {1.0, 2.0}, x2_nan);
        CHECK(!rn_x.converged && rn_x.nonfinite_detected && rn_x.termination_reason == "nonfinite_initial_guess");
        CHECK(lab::solve_cg_amg(id2, {1.0, 2.0}, x2, 10, 0.0, 0.0).termination_reason == "invalid_tolerance");
        CHECK(lab::solve_cg_amg(id2, {1.0, 2.0}, x2, 10, -1e-6).termination_reason == "invalid_tolerance");
        CHECK(lab::solve_cg_amg(id2, {1.0, 2.0}, x2, 0, 1e-6).termination_reason == "invalid_budget");
        CHECK(lab::solve_bicgstab(id2, {1.0}, x2, 10, 1e-6).termination_reason == "invalid_input");
        std::vector<double> x3(3, 0.0);
        CHECK(lab::solve_cg_amg(id2, {1.0, 2.0}, x3, 10, 1e-6).termination_reason == "invalid_input");

        // 10. Singular inconsistent system [[1,1],[1,1]] x = [1, 2]
        lab::CsrMatrix sing;
        CHECK(sing.build_from_triplets_checked(2, {0, 0, 1, 1}, {0, 1, 0, 1}, {1.0, 1.0, 1.0, 1.0}));
        std::vector<double> xs_cg{0.0, 0.0}, xs_bi{0.0, 0.0};
        CHECK(!lab::solve_cg_amg(sing, {1.0, 2.0}, xs_cg, 50, 1e-10).converged);
        CHECK(!lab::solve_bicgstab(sing, {1.0, 2.0}, xs_bi, 50, 1e-10).converged);

        // 11. Indefinite matrices submitted to SPD-only solve_cg_amg
        lab::CsrMatrix indef_negdiag, indef_posdiag, indef_20;
        CHECK(indef_negdiag.build_from_triplets_checked(2, {0, 1}, {0, 1}, {-2.0, 3.0}));
        CHECK(indef_posdiag.build_from_triplets_checked(2, {0, 0, 1, 1}, {0, 1, 0, 1}, {2.0, 5.0, 5.0, 2.0}));
        std::vector<int> r20, c20;
        std::vector<double> v20, b20(20, 1.0), x20(20, 0.0);
        for (int i = 0; i < 20; ++i) {
            r20.push_back(i); c20.push_back(i); v20.push_back(2.0);
            if (i > 0) { r20.push_back(i); c20.push_back(i - 1); v20.push_back(-5.0); }
            if (i + 1 < 20) { r20.push_back(i); c20.push_back(i + 1); v20.push_back(-5.0); }
        }
        CHECK(indef_20.build_from_triplets_checked(20, r20, c20, v20));
        std::vector<double> xid{0.0, 0.0};
        CHECK(!lab::solve_cg_amg(indef_negdiag, {1.0, 1.0}, xid, 50, 1e-10).converged);
        CHECK(!lab::solve_cg_amg(indef_posdiag, {1.0, 1.0}, xid, 50, 1e-10).converged);
        CHECK(!lab::solve_cg_amg(indef_20, b20, x20, 50, 1e-10).converged);
    }

    // Fixture G Extended: Analytical Sparse Poisson x_i = i(n + 1 - i)/2 across multiple sizes
    for (int sz : {16, 64, 256}) {
        std::vector<int> rows_i, cols_i;
        std::vector<double> vals_v, rhs(sz, 1.0), sol(sz, 0.0);
        for (int i = 0; i < sz; ++i) {
            rows_i.push_back(i); cols_i.push_back(i); vals_v.push_back(2.0);
            if (i > 0) { rows_i.push_back(i); cols_i.push_back(i - 1); vals_v.push_back(-1.0); }
            if (i + 1 < sz) { rows_i.push_back(i); cols_i.push_back(i + 1); vals_v.push_back(-1.0); }
        }
        lab::CsrMatrix P;
        CHECK(P.build_from_triplets_checked(sz, rows_i, cols_i, vals_v));
        // Use achievable float64 tolerance 1e-11 (at n=256, ||A||*||x||/||b|| * eps_mach ~ 2e-12)
        const auto prep = lab::solve_cg_amg(P, rhs, sol, 1200, 1e-11);
        if (!prep.converged || prep.nonfinite_detected) {
            std::fprintf(stderr, "FIXTURE_G_FAIL n=%d iters=%d rel=%.2e reason=%s\n",
                         sz, prep.iterations, prep.relative_residual, prep.termination_reason.c_str());
        }
        CHECK(prep.converged && !prep.nonfinite_detected);
        double max_rel_x_err = 0.0, peak_x = 0.0;
        for (int i = 0; i < sz; ++i) {
            const double x_ex = 0.5 * static_cast<double>(i + 1) * static_cast<double>(sz - i);
            peak_x = std::max(peak_x, std::abs(x_ex));
            max_rel_x_err = std::max(max_rel_x_err, std::abs(sol[i] - x_ex));
        }
        max_rel_x_err /= peak_x;
        std::vector<double> r_true;
        CHECK(lab::compute_linear_residual(P, sol, rhs, r_true));
        const double true_rel = lab::vector_norm2(r_true) / lab::vector_norm2(rhs);
        std::printf("FIXTURE_G n=%d iters=%d true_rel=%.2e eta=%.2e max_x_rel=%.2e\n",
                    sz, prep.iterations, true_rel, prep.backward_error_inf, max_rel_x_err);
        CHECK(true_rel <= 1e-11 && max_rel_x_err <= 1e-7);
    }

    // 6. Dense Linear, Symmetric Eigenpair Residual & Gauss Quadrature (Section 12) + Backend Failure Propagation (Section 14)
    {
        std::vector<double> xd;
        double drel = 1.0;
        CHECK(lab::solve_dense_linear_checked(2, {4.0, 1.0, 2.0, 3.0}, {6.0, 8.0}, xd, &drel));
        CHECK(std::abs(xd[0] - 1.0) < 1e-12 && std::abs(xd[1] - 2.0) < 1e-12 && drel < 1e-13);
        std::string derr;
        CHECK(!lab::solve_dense_linear_checked(2, {1.0, 1.0, 1.0, 1.0}, {1.0, 2.0}, xd, nullptr, &derr));

        const std::vector<double> A4{
            4.0, 1.0, 0.5, 0.0,
            1.0, 3.0, 0.2, 0.1,
            0.5, 0.2, 5.0, -0.3,
            0.0, 0.1, -0.3, 2.5
        };
        const auto eig = lab::solve_dense_sym_jacobi_checked(4, A4, 60, 1e-13);
        CHECK(eig.converged && eig.max_residual_norm2 <= 1e-12 && eig.max_orthogonality_error <= 1e-12);
        const auto eig_ns = lab::solve_dense_sym_jacobi_checked(2, {1.0, 2.0, 0.0, 1.0});
        CHECK(!eig_ns.converged && eig_ns.termination_reason == "nonsymmetric_matrix");

        // Verify backend propagation on invalid / indefinite matrices
        lab::CsrMatrix indef2;
        CHECK(indef2.build_from_triplets_checked(2, {0, 0, 1, 1}, {0, 1, 0, 1}, {1.0, 1.0, 1.0, 1.0}));
        std::vector<double> bx{0.0, 0.0};
        CHECK(!lab::solve_csr_opencl_gpu(indef2, {1.0, 2.0}, bx, 40, 1e-9).valid);
        CHECK(!lab::solve_mpi_or_schwarz_large_scale(indef2, {1.0, 2.0}, bx, 2, 10, 1e-9).valid);

        // 12x12x12 3D Laplacian benchmark (1728 DOFs)
        const int nx = 12, ny = 12, nz = 12, n3 = nx * ny * nz;
        std::vector<int> br, bc;
        std::vector<double> bv, bb(n3, 1.0), bsol(n3, 0.0);
        for (int i = 0; i < nx; ++i)
            for (int j = 0; j < ny; ++j)
                for (int k = 0; k < nz; ++k) {
                    const int id = (i * ny + j) * nz + k;
                    br.push_back(id); bc.push_back(id); bv.push_back(6.0);
                    if (i > 0) { br.push_back(id); bc.push_back(id - ny * nz); bv.push_back(-1.0); }
                    if (i + 1 < nx) { br.push_back(id); bc.push_back(id + ny * nz); bv.push_back(-1.0); }
                    if (j > 0) { br.push_back(id); bc.push_back(id - nz); bv.push_back(-1.0); }
                    if (j + 1 < ny) { br.push_back(id); bc.push_back(id + nz); bv.push_back(-1.0); }
                    if (k > 0) { br.push_back(id); bc.push_back(id - 1); bv.push_back(-1.0); }
                    if (k + 1 < nz) { br.push_back(id); bc.push_back(id + 1); bv.push_back(-1.0); }
                }
        lab::CsrMatrix bmat;
        CHECK(bmat.build_from_triplets_checked(n3, br, bc, bv));
        const auto bt0 = std::chrono::steady_clock::now();
        const auto brep = lab::solve_cg_amg(bmat, bb, bsol, 600, 1e-10);
        const auto bt1 = std::chrono::steady_clock::now();
        const double bms = std::chrono::duration<double, std::milli>(bt1 - bt0).count();
        std::printf("BENCH_PHASE4_3D_1728 n=%d nnz=%d conv=%d iters=%d rel=%.3e eta=%.3e ms=%.3f threads=%d\n",
                    n3, bmat.nnz(), brep.converged ? 1 : 0, brep.iterations,
                    brep.relative_residual, brep.backward_error_inf, bms, brep.omp_threads_used);
        CHECK(brep.converged && brep.relative_residual <= 1e-10 && brep.omp_threads_used == 1);
    }

    // 7. Verify 2:1 balanced octree + prism layer + quality gate
    std::vector<std::array<float, 3>> verts;
    std::vector<std::uint32_t> indices;
    lab::build_verification_wing_mesh(1.6, 0.28, 0.16, 12.0, 0.12, verts, indices);
    lab::AmrPrismConfig cfg;
    cfg.reynolds = re;
    cfg.ref_chord_m = 0.28;
    cfg.target_y_plus = 1.0;
    const auto mrep = lab::generate_wall_prism_octree_mesh(verts, indices, cfg);
    std::printf("AMR_PRISM leafs=%d wall_ref=%d prisms=%d y+=%.2f qual=%d (jac=%.2f skew=%.2f)\n",
                mrep.octree_leaf_cells, mrep.refined_wall_cells, mrep.prism_cells_generated,
                mrep.expected_y_plus, mrep.quality_gate_passed ? 1 : 0,
                mrep.min_scaled_jacobian, mrep.max_skewness);
    CHECK(mrep.valid && mrep.two_to_one_balanced && mrep.quality_gate_passed);
    CHECK(mrep.expected_y_plus <= 1.2 && mrep.octree_leaf_cells > 64);
    CHECK(mrep.octree_volume_conservation_err_rel < 1e-10);
    CHECK(mrep.prism_cells_generated == static_cast<int>(mrep.prism_wedge_conn.size()));
    CHECK(!mrep.capability_classification.empty());

    // 8. F2 Section A extensions: SI electrical/thermal types, condition number, QR rank/nullspace, generalized eigen, Newton, FD/quadrature
    {
        static_assert(std::is_same_v<decltype(Voltage(1.0) * Current(1.0)), Power>, "V * A = W");
        static_assert(std::is_same_v<decltype(Current(1.0) * Time(1.0)), Charge>, "A * s = C");
        static_assert(std::is_same_v<decltype(Voltage(1.0) / Current(1.0)), ElectricalResistance>, "V / A = Ohm");
        static_assert(!std::is_same_v<Energy, Torque>, "Torque must not be aliased to Energy");
        static_assert(!std::is_same_v<Temperature, TemperatureDelta>, "TemperatureDelta must be distinct from Temperature");

        const auto crep = lab::estimate_dense_condition_inf(2, {1.0, 0.0, 0.0, 100.0});
        CHECK(crep.valid && !crep.singular && std::abs(crep.cond_inf - 100.0) < 1e-9);
        const auto csing = lab::estimate_dense_condition_inf(2, {1.0, 2.0, 2.0, 4.0});
        CHECK(csing.valid && csing.singular && !std::isfinite(csing.cond_inf));

        const auto qr = lab::compute_column_pivoted_qr_rank_nullspace(3, 3, {1.0, 2.0, 3.0, 2.0, 4.0, 6.0, 1.0, 0.0, 1.0}, 1e-10);
        CHECK(qr.valid && qr.rank == 2 && qr.nullspace_basis.size() == 1 && qr.max_nullspace_residual_inf < 1e-12);

        const auto ge = lab::solve_generalized_sym_eigen_checked(
            2, {2.0, -1.0, -1.0, 1.0}, {1.0, 0.0, 0.0, 1.0});
        const double l1 = 0.5 * (3.0 - std::sqrt(5.0));
        const double l2 = 0.5 * (3.0 + std::sqrt(5.0));
        CHECK(ge.converged && ge.eigenvalues.size() == 2 &&
              std::abs(ge.eigenvalues[0] - l1) < 1e-11 &&
              std::abs(ge.eigenvalues[1] - l2) < 1e-11 &&
              ge.max_residual_norm2 < 1e-11 && ge.max_m_orthogonality_error < 1e-11);

        const auto root = lab::solve_scalar_newton_safeguarded(
            [](double x, double &f, double &df) {
                f = x * x * x - 2.0;
                df = 3.0 * x * x;
                return true;
            },
            1.0, 2.0, 1.5, 1e-13, 1e-13, 50);
        CHECK(root.converged && std::abs(root.root - std::cbrt(2.0)) < 1e-12 && std::abs(root.f_val) < 1e-12);

        const auto vroot = lab::solve_vector_newton_checked(
            [](const std::vector<double> &x, std::vector<double> &f, std::vector<double> &J) {
                f = {x[0] * x[0] + x[1] * x[1] - 5.0, x[0] - 2.0 * x[1]};
                J = {2.0 * x[0], 2.0 * x[1], 1.0, -2.0};
                return true;
            },
            {1.5, 0.8}, 1e-12, 1e-12, 30);
        CHECK(vroot.converged && std::abs(vroot.x[0] - 2.0) < 1e-11 && std::abs(vroot.x[1] - 1.0) < 1e-11);

        const auto cd = lab::central_difference_derivative(
            [](double x) { return std::sin(x); }, 1.2, 1.0);
        CHECK(cd.valid && std::abs(cd.derivative - std::cos(1.2)) < 1e-10);

        const auto gl = lab::integrate_gauss_legendre_1d(
            [](double x) { return x * x * x * x * x; }, 0.0, 1.0, 4, 5);
        CHECK(gl.valid && std::abs(gl.integral - (1.0 / 6.0)) < 1e-13);

        const auto simp = lab::integrate_simpson_1d(
            [](double x) { return std::sin(x); }, 0.0, 3.14159265358979323846, 64);
        CHECK(simp.valid && std::abs(simp.integral - 2.0) < 1e-7);
    }

    // 9. F2 Section B/C/D: robust orient3d, union CSG (1.5 m^3 / 8 m^2), hollow cavity (0.875), N04 thin-plate guard, N08 mass
    {
        auto append_box = [](std::vector<std::array<float, 3>> &v, std::vector<std::uint32_t> &idx,
                             float x0, float y0, float z0, float x1, float y1, float z1, bool flip = false) {
            const std::uint32_t b = static_cast<std::uint32_t>(v.size());
            v.push_back({x0, y0, z0}); v.push_back({x1, y0, z0}); v.push_back({x1, y1, z0}); v.push_back({x0, y1, z0});
            v.push_back({x0, y0, z1}); v.push_back({x1, y0, z1}); v.push_back({x1, y1, z1}); v.push_back({x0, y1, z1});
            const std::uint32_t f[12][3] = {
                {0, 2, 1}, {0, 3, 2}, {4, 5, 6}, {4, 6, 7}, {0, 1, 5}, {0, 5, 4},
                {2, 3, 7}, {2, 7, 6}, {0, 4, 7}, {0, 7, 3}, {1, 2, 6}, {1, 6, 5}
            };
            for (const auto &t : f) {
                idx.push_back(b + t[0]);
                idx.push_back(b + t[flip ? 2 : 1]);
                idx.push_back(b + t[flip ? 1 : 2]);
            }
        };

        // Nearly collinear catastrophic cancellation check for orient3d_robust
        const double o_neg = lab::orient3d_robust(
            {0.0, 0.0, 0.0}, {1.0e6, 0.0, 1.0}, {0.0, 1.0e6, 1.0}, {1.0, 1.0, 1.0 - 1.0e-7});
        CHECK(o_neg > 0.0 || o_neg < 0.0);
        const double o_zero = lab::orient3d_robust(
            {0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.5, 0.5, 0.0});
        CHECK(o_zero == 0.0);

        // Union of two overlapping 1 m cubes: [0,1]^3 U [0.5,1.5]x[0,1]^2 => V=1.5 m^3, A=8.0 m^2
        std::vector<std::array<float, 3>> uv; std::vector<std::uint32_t> ui;
        append_box(uv, ui, 0.0f, 0.0f, 0.0f, 1.0f, 1.0f, 1.0f);
        append_box(uv, ui, 0.5f, 0.0f, 0.0f, 1.5f, 1.0f, 1.0f);
        const auto usurf = lab::validate_cad_surface_integrity(uv, ui);
        CHECK(usurf.valid && usurf.closed && usurf.component_count == 2 && usurf.has_overlapping_components);
        CHECK(std::abs(usurf.cad_solid_volume_m3 - 1.5) < 5e-4);
        CHECK(std::abs(usurf.cad_surface_area_m2 - 8.0) < 5e-3);

        // Hollow box cavity [0,1]^3 \ [0.25,0.75]^3 => V = 0.875 m^3
        std::vector<std::array<float, 3>> hv; std::vector<std::uint32_t> hi;
        append_box(hv, hi, 0.0f, 0.0f, 0.0f, 1.0f, 1.0f, 1.0f);
        append_box(hv, hi, 0.25f, 0.25f, 0.25f, 0.75f, 0.75f, 0.75f, true);
        const auto hsurf = lab::validate_cad_surface_integrity(hv, hi);
        CHECK(hsurf.valid && hsurf.closed && hsurf.component_count == 2 && hsurf.nested_cavity_count >= 1);
        CHECK(std::abs(hsurf.cad_solid_volume_m3 - 0.875) < 5e-4);

        // FEA N08/GAP03: exact mass on solid & hollow box, never labeling coarse thin-plate bloat CONSISTENT
        lab::NonlinearFeaConfig fc;
        fc.nx = 4; fc.ny = 4; fc.nz = 4;
        fc.density_kg_m3 = 1.0;
        fc.expected_assembly_mass_kg = 0.875;
        fc.aero_lift_n = 10.0;
        const auto hfea = lab::solve_nonlinear_fea_and_composites(hv, hi, fc);
        CHECK(hfea.valid && std::abs(hfea.equilibrium.structural_mass_kg - 0.875) < 1e-6);
        CHECK(hfea.equilibrium.tight_mesh_mass_verified);

        std::vector<std::array<float, 3>> pv; std::vector<std::uint32_t> pi;
        append_box(pv, pi, 0.0f, 0.0f, 0.0f, 0.30f, 0.30f, 0.004f);
        lab::NonlinearFeaConfig pfc;
        pfc.nx = 4; pfc.ny = 4; pfc.nz = 2;
        pfc.density_kg_m3 = 1550.0;
        pfc.expected_assembly_mass_kg = 0.30 * 0.30 * 0.004 * 1550.0;
        pfc.aero_lift_n = 10.0;
        const auto pfea_aligned = lab::solve_nonlinear_fea_and_composites(pv, pi, pfc);
        CHECK(pfea_aligned.valid && std::abs(pfea_aligned.equilibrium.structural_mass_kg - pfc.expected_assembly_mass_kg) < 1e-4);
        CHECK(pfea_aligned.equilibrium.tight_mesh_mass_verified);

        // Tilted 35-deg thin 4 mm plate on coarse 4x4x4 grid has coarse discretization mass discrepancy
        // -> must never be mislabeled CONSISTENT or accepted as tight_mesh_mass_verified.
        std::vector<std::array<float, 3>> ptilt = pv;
        const float cs = std::cos(0.61f), sn = std::sin(0.61f);
        for (auto &pt : ptilt) {
            const float y = pt[1], z = pt[2];
            pt[1] = cs * y - sn * z;
            pt[2] = sn * y + cs * z;
        }
        pfc.nx = 4; pfc.ny = 4; pfc.nz = 4;
        const auto pfea = lab::solve_nonlinear_fea_and_composites(ptilt, pi, pfc);
        CHECK(pfea.n_elements > 0);
        CHECK(!pfea.equilibrium.tight_mesh_mass_verified && !pfea.authoritative_result_accepted);
        CHECK(pfea.equilibrium.mass_consistency_status == "GROSS_MESH_MASS_MISMATCH_UNQUALIFIED");

        std::vector<std::array<float, 3>> wv_f; std::vector<std::uint32_t> wi_f;
        lab::build_verification_wing_mesh(1.2, 0.25, 0.14, 12.0, 0.12, wv_f, wi_f);
        lab::NonlinearFeaConfig wfc;
        wfc.aero_lift_n = 25.0;
        wfc.expected_assembly_mass_kg = 0.05; // Intentional coarse/mismatch band check
        const auto wfea = lab::solve_nonlinear_fea_and_composites(wv_f, wi_f, wfc);
        CHECK(wfea.valid && !wfea.equilibrium.tight_mesh_mass_verified && !wfea.authoritative_result_accepted);

        // CFD N04/GAP01: external aero with zero triangles refused & coarse thin plate never bypasses volume check
        lab::ViscousCfdConfig ccfg;
        ccfg.boundary_mode = lab::ViscousBoundaryMode::ExternalAeroSlipFarfield;
        ccfg.nx = 12; ccfg.ny = 10; ccfg.nz = 10;
        ccfg.max_outer_iters = 2;
        const auto r_empty = lab::solve_viscous_3d_cfd({}, {}, ccfg);
        CHECK(!r_empty.valid && r_empty.termination_reason == "INVALID_MESH");

        const auto r_plate = lab::solve_viscous_3d_cfd(pv, pi, ccfg);
        CHECK(!r_plate.domain_geometry_resolved);

        // Coarse grid on tilted thin 4 mm plate must NOT pass as valid admissible representation
        ccfg.nx = 8; ccfg.ny = 8; ccfg.nz = 8;
        const auto r_tilt = lab::solve_viscous_3d_cfd(ptilt, pi, ccfg);
        CHECK(!r_tilt.valid || !r_tilt.numerical_admissibility_ok ||
              r_tilt.unresolved_component_count > 0 || !r_tilt.domain_geometry_resolved);
    }

    // 10. F3 Fluid Mechanics & Aerodynamics Foundation Verification
    {
        auto append_box = [](std::vector<std::array<float, 3>> &vv,
                             std::vector<std::uint32_t> &ii,
                             std::vector<int> &sids,
                             double x0, double x1, double y0, double y1, double z0, double z1,
                             int sid, double yaw_rad = 0.0) {
            const std::uint32_t base = static_cast<std::uint32_t>(vv.size());
            const double cx = 0.5 * (x0 + x1), cy = 0.5 * (y0 + y1);
            const double cs = std::cos(yaw_rad), sn = std::sin(yaw_rad);
            auto addp = [&](double x, double y, double z) {
                const double dx = x - cx, dy = y - cy;
                vv.push_back({static_cast<float>(cx + cs * dx - sn * dy),
                              static_cast<float>(cy + sn * dx + cs * dy),
                              static_cast<float>(z)});
            };
            addp(x0, y0, z0); addp(x1, y0, z0); addp(x1, y1, z0); addp(x0, y1, z0);
            addp(x0, y0, z1); addp(x1, y0, z1); addp(x1, y1, z1); addp(x0, y1, z1);
            const std::uint32_t tris[12][3] = {
                {0, 2, 1}, {0, 3, 2}, {4, 5, 6}, {4, 6, 7},
                {0, 1, 5}, {0, 5, 4}, {1, 2, 6}, {1, 6, 5},
                {2, 3, 7}, {2, 7, 6}, {3, 0, 4}, {3, 4, 7}
            };
            for (const auto &t : tris) {
                ii.push_back(base + t[0]);
                ii.push_back(base + t[1]);
                ii.push_back(base + t[2]);
                sids.push_back(sid);
            }
        };

        // (a) Overlapping shifted & rotated solids: quadrature convergence + honest approximation classification + solid IDs
        std::vector<std::array<float, 3>> ov_v;
        std::vector<std::uint32_t> ov_i;
        std::vector<int> ov_sids;
        append_box(ov_v, ov_i, ov_sids, 0.0, 0.4, -0.2, 0.2, -0.1, 0.1, 101, 0.0);
        append_box(ov_v, ov_i, ov_sids, 0.2, 0.6, -0.15, 0.25, -0.1, 0.1, 202, 0.35);
        const auto s_n8 = lab::validate_cad_surface_integrity(ov_v, ov_i, {}, false, 8, ov_sids);
        const auto s_n16 = lab::validate_cad_surface_integrity(ov_v, ov_i, {}, false, 16, ov_sids);
        const auto s_n32 = lab::validate_cad_surface_integrity(ov_v, ov_i, {}, false, 32, ov_sids);
        CHECK(s_n8.valid && s_n8.has_overlapping_components);
        CHECK(s_n8.union_approximation_method == "EXPOSED_SUBTRI_QUADRATURE_APPROXIMATION" && s_n8.union_subdivision_n == 8);
        CHECK(s_n32.union_subdivision_n == 32);
        CHECK(s_n8.component_solid_ids.size() == 2 && s_n8.component_solid_ids[0] == 101 && s_n8.component_solid_ids[1] == 202);
        std::printf("F3_UNION_CONV n8=%.6f n16=%.6f n32=%.6f\n",
                    s_n8.union_solid_volume_m3, s_n16.union_solid_volume_m3, s_n32.union_solid_volume_m3);
        CHECK(std::abs(s_n32.union_solid_volume_m3 - s_n16.union_solid_volume_m3) < 0.002);
        CHECK(std::abs(s_n32.union_surface_area_m2 - s_n16.union_surface_area_m2) < 0.015);

        // (b) Real prism scaled Jacobian (< 1.0 on convex curved sphere) + standalone prism extrusion honesty
        std::vector<std::array<float, 3>> sp_v;
        std::vector<std::uint32_t> sp_i;
        const double R_sp = 0.25;
        const int n_lon_sp = 16, n_lat_sp = 8;
        const double pi_sp = 3.14159265358979323846;
        sp_v.push_back({0.0f, 0.0f, static_cast<float>(R_sp)});
        for (int ii = 1; ii < n_lat_sp; ++ii) {
            const double phi = pi_sp * ii / n_lat_sp;
            const double z = R_sp * std::cos(phi), rp = R_sp * std::sin(phi);
            for (int jj = 0; jj < n_lon_sp; ++jj) {
                const double th = 2.0 * pi_sp * jj / n_lon_sp;
                sp_v.push_back({static_cast<float>(rp * std::cos(th)), static_cast<float>(rp * std::sin(th)), static_cast<float>(z)});
            }
        }
        sp_v.push_back({0.0f, 0.0f, static_cast<float>(-R_sp)});
        const int bot_sp = static_cast<int>(sp_v.size()) - 1;
        for (int jj = 0; jj < n_lon_sp; ++jj) sp_i.insert(sp_i.end(), {0u, static_cast<uint32_t>(1 + jj), static_cast<uint32_t>(1 + (jj + 1) % n_lon_sp)});
        for (int ii = 0; ii < n_lat_sp - 2; ++ii) {
            const int r0 = 1 + ii * n_lon_sp, r1 = 1 + (ii + 1) * n_lon_sp;
            for (int jj = 0; jj < n_lon_sp; ++jj) {
                const int jn = (jj + 1) % n_lon_sp;
                sp_i.insert(sp_i.end(), {uint32_t(r0 + jj), uint32_t(r1 + jj), uint32_t(r1 + jn), uint32_t(r0 + jj), uint32_t(r1 + jn), uint32_t(r0 + jn)});
            }
        }
        const int rl_sp = 1 + (n_lat_sp - 2) * n_lon_sp;
        for (int jj = 0; jj < n_lon_sp; ++jj) sp_i.insert(sp_i.end(), {uint32_t(rl_sp + jj), static_cast<uint32_t>(bot_sp), uint32_t(rl_sp + (jj + 1) % n_lon_sp)});

        lab::AmrPrismConfig pcfg;
        pcfg.reynolds = 2.0e6;
        pcfg.ref_chord_m = 0.50;
        pcfg.prism_layers = 4;
        const auto prep = lab::generate_wall_prism_octree_mesh(sp_v, sp_i, pcfg);
        std::printf("F3_PRISM_SPHERE valid=%d prisms=%d inv=%d pjac=%.4f overlap=%d\n",
                    prep.actual_prisms_valid ? 1 : 0, prep.prism_cells_generated,
                    prep.inverted_prism_cells, prep.prism_min_jacobian,
                    prep.prism_self_overlaps_detected ? 1 : 0);
        CHECK(prep.valid && prep.actual_prisms_valid && prep.prism_cells_generated > 0);
        CHECK(prep.prism_min_jacobian > 0.0 && prep.prism_min_jacobian < 0.9999);
        CHECK(prep.standalone_surface_extrusion_only);
        CHECK(prep.capability_classification == "STANDALONE_SURFACE_PRISM_EXTRUSION_WITH_OCTREE");

        // (c) Cut-cell discretized solid volume vs subcell occupancy & solid ID propagation
        lab::CutCellMeshConfig cut_cfg;
        cut_cfg.nx = 18; cut_cfg.ny = 14; cut_cfg.nz = 14;
        cut_cfg.tri_solid_ids = ov_sids;
        const auto cmesh_ov = lab::build_cutcell_cfd_mesh(ov_v, ov_i, {}, cut_cfg);
        CHECK(cmesh_ov.valid && cmesh_ov.discretized_cutcell_solid_volume_m3 > 0.0);
        CHECK(std::abs(cmesh_ov.discretized_cutcell_solid_volume_m3 - cmesh_ov.represented_solid_volume_m3) < 1e-12);
        CHECK(cmesh_ov.component_solid_ids.size() == 2 && cmesh_ov.component_solid_ids[0] == 101 && cmesh_ov.component_solid_ids[1] == 202);
        CHECK(!cmesh_ov.geometry_accuracy_status.empty() && cmesh_ov.geometry_accuracy_status != "UNINITIALIZED");

        // (d) Stationary zero-airspeed closed box hydrostatic buoyancy (F_z = rho * g * V_solid)
        std::vector<std::array<float, 3>> box_v;
        std::vector<std::uint32_t> box_i;
        std::vector<int> box_sids;
        append_box(box_v, box_i, box_sids, 0.35, 0.65, 0.35, 0.65, 0.35, 0.65, 77, 0.0);
        lab::ViscousCfdConfig hs_cfg;
        hs_cfg.closure = lab::ViscousClosureMode::Laminar;
        hs_cfg.boundary_mode = lab::ViscousBoundaryMode::HydrostaticClosedBox;
        hs_cfg.custom_domain_bounds = true;
        hs_cfg.custom_dom_min_m = {0.0, 0.0, 0.0};
        hs_cfg.custom_dom_max_m = {1.0, 1.0, 1.0};
        hs_cfg.nx = 14; hs_cfg.ny = 14; hs_cfg.nz = 14;
        hs_cfg.max_outer_iters = 60;
        hs_cfg.airspeed_m_s = 0.0;
        hs_cfg.air_density_kg_m3 = 1.2;
        hs_cfg.body_force_z_n_m3 = -1.2 * 9.81;
        hs_cfg.hydrostatic_ref_point_m = {0.5, 0.5, 0.5};
        hs_cfg.hydrostatic_ref_p_pa = 101325.0;
        hs_cfg.tri_solid_ids = box_sids;
        const auto r_hs = lab::solve_viscous_3d_cfd(box_v, box_i, hs_cfg);
        CHECK(r_hs.valid && r_hs.reynolds == 0.0 && !r_hs.coeffs_available);
        CHECK(std::isfinite(r_hs.lift_n) && r_hs.lift_n > 0.0 && r_hs.lift_n < 1.0);
        CHECK(r_hs.source_solid_ids.size() == 1 && r_hs.source_solid_ids[0] == 77);

        // (e) DDES 9-component Frobenius shielding r_d does not collapse in pure shear (du/dy = 100, diag = 0)
        const double rd_shear = lab::compute_ddes_delay_rd(
            1.5e-4, 1.5e-5,
            0.0, 100.0, 0.0,
            0.0, 0.0, 0.0,
            0.0, 0.0, 0.0,
            0.01);
        // Expected: (1.65e-4) / (100 * 0.41^2 * 0.01^2) = 1.65e-4 / 1.681e-3 ~ 0.09815
        CHECK(std::abs(rd_shear - (1.65e-4 / (100.0 * 0.41 * 0.41 * 1e-4))) < 1e-6);

        // (f) Compressible RANS reports true unclamped y+ (> 500 allowed on coarse high-Re grid)
        lab::CutCellMeshConfig coarse_cut;
        coarse_cut.nx = 8; coarse_cut.ny = 6; coarse_cut.nz = 6;
        const auto cmesh_coarse = lab::build_cutcell_cfd_mesh(box_v, box_i, {}, coarse_cut);
        CHECK(cmesh_coarse.valid);
        lab::UnstructuredCompRansConfig r_yp_cfg;
        r_yp_cfg.mach_freestream = 0.65;
        r_yp_cfg.static_pressure_pa = 2.0e6; // high density -> high Re_cell -> y+ > 500
        r_yp_cfg.static_temp_k = 288.15;
        r_yp_cfg.max_iters = 6;
        const auto r_yp = lab::solve_unstructured_compressible_rans(cmesh_coarse, box_v, box_i, r_yp_cfg);
        CHECK(r_yp.wall_y_plus_unclamped && r_yp.wall_y_plus_available && r_yp.wall_y_plus_max > 500.0);

        // (g) Transition correlation scope + VLM / FW-H thermodynamic sound speed sqrt(gamma * R * T)
        const auto tr_f3 = lab::solve_gamma_retheta_transition(3.0e6, 1.0, 80);
        CHECK(tr_f3.valid && tr_f3.coupling_classification == "1D_BOUNDARY_LAYER_CORRELATION_NOT_COUPLED_TO_3D_RANS");

        lab::LiveVlmWingSpec ws_cold, ws_hot;
        ws_cold.airspeed_m_s = 140.0;
        ws_cold.temperature_k = 220.0;
        ws_hot = ws_cold;
        ws_hot.temperature_k = 320.0;
        const auto pol_cold = lab::solve_vlm_live_polar(ws_cold);
        const auto pol_hot = lab::solve_vlm_live_polar(ws_hot);
        CHECK(pol_cold.valid && pol_hot.valid);
        CHECK(std::abs(pol_cold.sound_speed_m_s - std::sqrt(1.4 * 287.052874 * 220.0)) < 1e-6);
        CHECK(std::abs(pol_hot.sound_speed_m_s - std::sqrt(1.4 * 287.052874 * 320.0)) < 1e-6);
        CHECK(pol_cold.cl > pol_hot.cl); // Higher Mach at cold T increases Prandtl-Glauert lift slope
        CHECK(pol_hot.cd_inviscid_trefftz > 0.0 && pol_hot.cd_empirical_profile > 0.0);

        const auto fwh_cold = lab::solve_fwh_acoustic_propagation_3d(box_v, box_i, 4800.0, 2, 18.0, {0.0, 0.0, 15.0}, 220.0);
        const auto fwh_hot = lab::solve_fwh_acoustic_propagation_3d(box_v, box_i, 4800.0, 2, 18.0, {0.0, 0.0, 15.0}, 320.0);
        CHECK(fwh_cold.valid && fwh_hot.valid && std::abs(fwh_cold.oaspl_dba - fwh_hot.oaspl_dba) > 0.01);

        // (h) Arbitrary non-aircraft passive body (tilted plate/slab) yields antisymmetric lift purely from flow physics
        lab::ViscousCfdConfig slab_cfg;
        slab_cfg.closure = lab::ViscousClosureMode::Laminar;
        slab_cfg.boundary_mode = lab::ViscousBoundaryMode::ExternalAeroSlipFarfield;
        slab_cfg.nx = 18; slab_cfg.ny = 12; slab_cfg.nz = 14;
        slab_cfg.max_outer_iters = 45;
        slab_cfg.airspeed_m_s = 12.0;
        slab_cfg.alpha_deg = 8.0;
        slab_cfg.ref_area_m2 = 0.09;
        const auto r_slab_pos = lab::solve_viscous_3d_cfd(box_v, box_i, slab_cfg);
        slab_cfg.alpha_deg = -8.0;
        const auto r_slab_neg = lab::solve_viscous_3d_cfd(box_v, box_i, slab_cfg);
        CHECK(r_slab_pos.valid && r_slab_neg.valid && slab_cfg.rotor_disks.empty()); // zero artificial thrust
        CHECK(r_slab_pos.lift_n > 0.05 && r_slab_neg.lift_n < -0.05 && std::abs(r_slab_pos.lift_n + r_slab_neg.lift_n) < 0.05);
    }

    // 11. F4 Materials, Structural Mechanics & Thermodynamics Verification
    {
        // (a) Derived isotropic moduli & catalog service-temperature enforcement without extrapolation
        double G_out = 0.0, K_out = 0.0;
        std::string reason;
        CHECK(lab::compute_isotropic_moduli(70.0e9, 0.25, G_out, K_out, reason));
        CHECK(std::abs(G_out - 28.0e9) < 1e-3);
        CHECK(std::abs(K_out - (140.0e9 / 3.0)) < 1e-2);
        CHECK(!lab::compute_isotropic_moduli(70.0e9, 0.5, G_out, K_out, reason));
        CHECK(!lab::compute_isotropic_moduli(70.0e9, -1.0, G_out, K_out, reason));
        CHECK(!lab::compute_isotropic_moduli(0.0, 0.3, G_out, K_out, reason));

        lab::StructuralMaterialSpec ti_spec, stl_spec, eval_spec;
        CHECK(lab::lookup_structural_material("ti_6al_4v", ti_spec));
        CHECK(lab::lookup_structural_material("steel_4130", stl_spec));
        CHECK(lab::evaluate_structural_material_at_temp(ti_spec, 20.0, true, eval_spec, reason));
        CHECK(std::abs(eval_spec.reference_temp_c - 25.0) < 1e-9);
        CHECK(!lab::evaluate_structural_material_at_temp(ti_spec, 600.0, true, eval_spec, reason));

        // Helper to append a closed outward-oriented box mesh
        auto append_box = [](float x0, float y0, float z0, float x1, float y1, float z1, int solid_id,
                             std::vector<std::array<float, 3>> &verts,
                             std::vector<std::uint32_t> &indices,
                             std::vector<int> &solid_ids) {
            const std::uint32_t base = static_cast<std::uint32_t>(verts.size());
            verts.push_back({x0, y0, z0}); verts.push_back({x1, y0, z0});
            verts.push_back({x1, y1, z0}); verts.push_back({x0, y1, z0});
            verts.push_back({x0, y0, z1}); verts.push_back({x1, y0, z1});
            verts.push_back({x1, y1, z1}); verts.push_back({x0, y1, z1});
            const std::array<std::array<std::uint32_t, 3>, 12> tris{{
                {0, 2, 1}, {0, 3, 2}, // -Z
                {4, 5, 6}, {4, 6, 7}, // +Z
                {0, 1, 5}, {0, 5, 4}, // -Y
                {3, 7, 6}, {3, 6, 2}, // +Y
                {0, 4, 7}, {0, 7, 3}, // -X
                {1, 2, 6}, {1, 6, 5}, // +X
            }};
            for (const auto &t : tris) {
                indices.push_back(base + t[0]);
                indices.push_back(base + t[1]);
                indices.push_back(base + t[2]);
                solid_ids.push_back(solid_id);
            }
        };

        // (b) Heterogeneous 2-region mass & center of mass via tri_solid_ids + region_materials
        std::vector<std::array<float, 3>> two_v;
        std::vector<std::uint32_t> two_i;
        std::vector<int> two_sid;
        append_box(0.0f, -0.05f, -0.05f, 0.20f, 0.05f, 0.05f, 101, two_v, two_i, two_sid); // V=0.002 m3, xc=0.10
        append_box(0.20f, -0.05f, -0.05f, 0.40f, 0.05f, 0.05f, 202, two_v, two_i, two_sid); // V=0.002 m3, xc=0.30
        lab::NonlinearFeaConfig het_cfg;
        het_cfg.mode = lab::NonlinearFeaMode::TotalLagrangianElastic;
        het_cfg.nx = 8; het_cfg.ny = 2; het_cfg.nz = 2;
        het_cfg.load_steps = 2;
        het_cfg.aero_lift_n = 0.0;
        het_cfg.enable_gravity_inertia = true;
        het_cfg.load_factor_g = 1.0;
        het_cfg.load_source = lab::StructuralLoadSource::ExplicitNodalAndBodyLoads;
        het_cfg.tri_solid_ids = two_sid;
        lab::SolidRegionMaterialSpec reg_a, reg_b;
        reg_a.solid_id = 101; reg_a.material_id = "mat_a"; reg_a.density_kg_m3 = 1000.0; reg_a.youngs_modulus_pa = 68.0e9;
        reg_b.solid_id = 202; reg_b.material_id = "mat_b"; reg_b.density_kg_m3 = 3000.0; reg_b.youngs_modulus_pa = 120.0e9;
        het_cfg.region_materials = {reg_a, reg_b};
        // Right triangular extrusion. Its area, centroid and force under
        // constant acceleration are independent of the background grid.
        {
            const std::vector<std::array<float, 3>> v{
                {0,0,0}, {1,0,0}, {0,0.5f,0}, {0,0,0.125f}, {1,0,0.125f}, {0,0.5f,0.125f}};
            const std::vector<std::uint32_t> tri{
                0,2,1, 3,4,5, 0,1,4, 0,4,3, 1,2,5, 1,5,4, 2,0,3, 2,3,5};
            auto prism = het_cfg;
            prism.tri_solid_ids.assign(8, 101);
            prism.region_materials = {reg_a};
            prism.body_accel_m_s2 = {0,0,-10};
            for (const int count : {3, 6}) {
                prism.nx = prism.ny = count;
                const auto cut = lab::solve_nonlinear_fea_and_composites(v, tri, prism);
                const auto &eq = cut.equilibrium;
                std::printf("PRISM n=%d mass=%.12g x=%.12g Fz=%.12g\n", count,
                    eq.structural_mass_kg, eq.center_of_mass_m[0], eq.applied_force_total_n[2]);
                CHECK(std::abs(eq.structural_mass_kg - 31.25) < 1e-10);
                CHECK(cut.valid && cut.n_elements == count * (count + 1));
                CHECK(std::abs(eq.center_of_mass_m[0] - 1.0/3) < 1e-11);
                CHECK(std::abs(eq.center_of_mass_m[1] - 1.0/6) < 1e-11);
                CHECK(std::abs(eq.center_of_mass_m[2] - 0.0625) < 1e-11);
                CHECK(std::abs(eq.applied_force_total_n[2] + 312.5) < 1e-9);
                CHECK(!cut.structural_fos_available && !cut.authoritative_result_accepted);
                CHECK(!cut.model_within_applicability);
            }

            // Independent small-strain H8 integration over the triangular domain,
            // with the same support and gravity but quadrature on the occupied half-cells.
            struct ElasticReference {
                double youngs, poisson, density;
                int grid;
                double displacement_mm, strain_energy_j;
            };
            for (const auto &ref : std::array{
                    ElasticReference{68.9e9, 0.33, 2700, 3, 8.81117396689e-5, 4.88934478770e-6},
                    ElasticReference{68.9e9, 0.33, 2700, 6, 1.12505669297e-3, 5.98839429537e-5},
                    ElasticReference{68.9e9, 0.33, 2700, 9, 9.08152150833e-4, 3.89260837897e-5},
                    ElasticReference{200e9, 0.29, 7850, 3, 9.04253334310e-5, 1.43744654875e-5},
                    ElasticReference{200e9, 0.29, 7850, 6, 1.15541535849e-3, 1.80513016737e-4},
                    ElasticReference{200e9, 0.29, 7850, 9, 9.30956380966e-4, 1.16984478420e-4}}) {
                lab::NonlinearFeaConfig elastic;
                elastic.mode = lab::NonlinearFeaMode::TotalLagrangianElastic;
                elastic.nx = elastic.ny = ref.grid;
                elastic.nz = 2;
                elastic.load_steps = 2;
                elastic.youngs_modulus_pa = ref.youngs;
                elastic.poisson_ratio = ref.poisson;
                elastic.density_kg_m3 = ref.density;
                elastic.load_factor_g = 1.0;
                elastic.body_accel_m_s2 = {0,0,-10};
                elastic.load_source = lab::StructuralLoadSource::ExplicitNodalAndBodyLoads;
                const auto result = lab::solve_nonlinear_fea_and_composites(v, tri, elastic);
                CHECK(result.valid && result.converged);
                CHECK(std::abs(result.max_disp_mm / ref.displacement_mm - 1.0) < 1e-5);
                CHECK(std::abs(result.equilibrium.strain_energy_element_j / ref.strain_energy_j - 1.0) < 1e-5);
                CHECK(std::abs(result.equilibrium.structural_mass_kg - ref.density / 32.0) < 1e-9);
                CHECK(result.element_type_label == "C3D8_TotalLagrangian_ClippedExtrusion");
                CHECK(result.structural_fos_status == "UNQUALIFIED_CUT_CELL_STIFFNESS");
                CHECK(!result.structural_fos_available && !result.authoritative_result_accepted);
            }
        }
        // A sloping tetrahedron intersects cells at partial heights in all three grid directions.
        {
            const std::vector<std::array<float, 3>> v{
                {0.125f, -0.25f, 0.0625f}, {1.125f, -0.25f, 0.0625f},
                {0.125f, 0.25f, 0.0625f}, {0.125f, -0.25f, 0.1875f}};
            const std::vector<std::uint32_t> tri{0,2,1, 0,1,3, 0,3,2, 1,2,3};
            constexpr double mass = 1000.0 / 96.0;
            constexpr std::array<double, 3> center{0.375, -0.125, 0.09375};
            constexpr std::array<double, 3> accel{1.25, 2.5, -10.0};
            auto tetra = het_cfg;
            tetra.integrate_single_solid_mass = true;
            tetra.tri_solid_ids.assign(4, 101);
            tetra.region_materials = {reg_a};
            tetra.participating_structural_mass_kg = mass;
            tetra.body_accel_m_s2 = accel;
            for (const int count : {4, 7}) {
                tetra.nx = tetra.ny = tetra.nz = count;
                const auto cut = lab::solve_nonlinear_fea_and_composites(v, tri, tetra);
                const auto &eq = cut.equilibrium;
                std::printf("TETRA n=%d mass=%.12g Fz=%.12g status=%s\n", count,
                    eq.structural_mass_kg, eq.applied_force_total_n[2], eq.mass_consistency_status.c_str());
                CHECK(cut.valid && eq.mass_consistency_verified);
                CHECK(std::abs(eq.structural_mass_kg - mass) < 1e-9);
                CHECK(eq.region_masses_kg.size() == 1 && std::abs(eq.region_masses_kg.at("mat_a") - mass) < 1e-9);
                CHECK(eq.mass_consistency_status == "CLIPPED_SOLID_MASS_INTEGRATED");
                for (int axis = 0; axis < 3; ++axis) {
                    const int j = (axis + 1) % 3, k = (axis + 2) % 3;
                    const double moment = mass * (center[j] * accel[k] - center[k] * accel[j]);
                    CHECK(std::abs(eq.center_of_mass_m[axis] - center[axis]) < 1e-10);
                    CHECK(std::abs(eq.applied_force_total_n[axis] - mass * accel[axis]) < 1e-9);
                    CHECK(std::abs(eq.applied_moment_total_nm[axis] - moment) < 1e-9);
                }
                CHECK(!cut.structural_fos_available && !cut.authoritative_result_accepted);
                CHECK(!cut.model_within_applicability);
            }
            tetra.participating_structural_mass_kg = mass * 1.2;
            const auto mismatch = lab::solve_nonlinear_fea_and_composites(v, tri, tetra);
            CHECK(std::abs(mismatch.equilibrium.structural_mass_kg - mass) < 1e-9);
            CHECK(!mismatch.equilibrium.mass_consistency_verified && !mismatch.structural_fos_available);
        }
        het_cfg.nonstructural_lumped_mass_kg = 1.5;
        het_cfg.complete_assembly_mass_kg = 9.5;
        het_cfg.participating_structural_mass_kg = 8.0;
        const auto het_res = lab::solve_nonlinear_fea_and_composites(two_v, two_i, het_cfg);
        CHECK(het_res.valid && het_res.converged);
        CHECK(std::abs(het_res.equilibrium.structural_mass_kg - 8.0) < 1e-6);
        CHECK(std::abs(het_res.equilibrium.participating_structural_mass_kg - 8.0) < 1e-6);
        CHECK(std::abs(het_res.equilibrium.complete_assembly_mass_kg - 9.5) < 1e-6);
        CHECK(std::abs(het_res.equilibrium.lumped_nonstructural_mass_kg - 1.5) < 1e-6);
        CHECK(std::abs(het_res.equilibrium.center_of_mass_m[0] - 0.25) < 1e-5);
        CHECK(het_res.equilibrium.region_masses_kg.count("mat_a") == 1 && std::abs(het_res.equilibrium.region_masses_kg.at("mat_a") - 2.0) < 1e-6);
        CHECK(het_res.equilibrium.region_masses_kg.count("mat_b") == 1 && std::abs(het_res.equilibrium.region_masses_kg.at("mat_b") - 6.0) < 1e-6);

        // The second body is carried separately in the BOM. Its envelope
        // must not contribute stiffness, mass or a second gravity load.
        auto single = het_cfg;
        single.region_materials[1].participate_structural = false;
        single.participating_structural_mass_kg = 2.0;
        single.nonstructural_lumped_mass_kg = 7.5;
        const auto body = lab::solve_nonlinear_fea_and_composites(two_v, two_i, single);
        CHECK(body.valid && body.equilibrium.mass_consistency_verified);
        auto mismatched_cfg = single;
        mismatched_cfg.participating_structural_mass_kg = 4.0;
        const auto mismatch = lab::solve_nonlinear_fea_and_composites(two_v, two_i, mismatched_cfg);
        CHECK(mismatch.valid && !mismatch.equilibrium.mass_consistency_verified);
        CHECK(!mismatch.authoritative_result_accepted);
        CHECK(!mismatch.structural_fos_available && std::isnan(mismatch.structural_fos));
        CHECK(mismatch.structural_fos_status == "UNAVAILABLE_UNVERIFIED_MESH_MASS");
        CHECK(std::abs(body.equilibrium.structural_mass_kg - 2.0) < 1e-6);
        CHECK(std::abs(body.equilibrium.geometry_solid_mass_kg - 2.0) < 1e-6);
        CHECK(std::abs(body.equilibrium.center_of_mass_m[0] - 0.1) < 1e-6);
        CHECK(body.equilibrium.region_masses_kg.count("mat_b") == 0);
        CHECK(body.equilibrium.lumped_nonstructural_mass_kg == 7.5);
        CHECK(!body.authoritative_result_accepted);
        CHECK(!body.structural_fos_available && std::isnan(body.structural_fos));
        CHECK(body.structural_fos_status == "UNAVAILABLE_INCOMPLETE_ASSEMBLY_LOADS");
        CHECK(body.tri_vm_mpa.empty());
        auto ambiguous = single;
        ambiguous.region_materials.erase(ambiguous.region_materials.begin());
        const auto missing = lab::solve_nonlinear_fea_and_composites(two_v, two_i, ambiguous);
        CHECK(!missing.valid && !missing.equilibrium.mass_consistency_verified);
        CHECK(missing.termination_reason == "INCOMPLETE_STRUCTURAL_PARTICIPATION_MAP");
        CHECK(missing.equilibrium.unmapped_solid_ids_count == 1);
        auto indexed = single;
        indexed.fixed_node_indices.push_back(0);
        const auto remap = lab::solve_nonlinear_fea_and_composites(two_v, two_i, indexed);
        CHECK(!remap.valid && remap.termination_reason == "STRUCTURAL_SUBSET_REQUIRES_LOAD_OR_INDEX_REMAP");
        single.region_materials[0].participate_structural = false;
        const auto none = lab::solve_nonlinear_fea_and_composites(two_v, two_i, single);
        CHECK(!none.valid && none.termination_reason == "NO_PARTICIPATING_STRUCTURAL_SOLIDS");

        // Two sheared vertical extrusions with different heights and densities cut the same grid.
        // A carried body has no contribution to the integrated gravity force or moment.
        {
            std::vector<std::array<float, 3>> v;
            std::vector<std::uint32_t> triangles;
            std::vector<int> ids;
            append_box(0, -0.0625f, 0, 0.125f, 0.0625f, 0.03125f, 101, v, triangles, ids);
            append_box(0.125f, -0.03125f, 0, 0.375f, 0.0625f, 0.015625f, 202, v, triangles, ids);
            append_box(0.5f, -0.0625f, 0, 0.75f, 0.0625f, 0.125f, 303, v, triangles, ids);
            for (auto &p : v) p[0] += 0.5f * p[1];
            auto carried = reg_b;
            carried.solid_id = 303;
            carried.participate_structural = false;
            auto cfg = het_cfg;
            cfg.participating_structural_mass_kg = 0.0;
            cfg.tri_solid_ids = ids;
            cfg.region_materials = {reg_a, reg_b, carried};
            cfg.body_accel_m_s2 = {1, 2, -10};
            constexpr double mass_a = 0.125 * 0.125 * 0.03125 * 1000.0;
            constexpr double mass_b = 0.25 * 0.09375 * 0.015625 * 3000.0;
            constexpr double mass = mass_a + mass_b;
            constexpr std::array<double, 3> first_moment{
                0.0625 * mass_a + 0.2578125 * mass_b,
                0.015625 * mass_b,
                0.015625 * mass_a + 0.0078125 * mass_b};
            constexpr std::array<double, 3> moment{
                -10 * first_moment[1] - 2 * first_moment[2],
                first_moment[2] + 10 * first_moment[0],
                2 * first_moment[0] - first_moment[1]};
            for (const int count : {3, 6}) {
                cfg.nx = cfg.ny = cfg.nz = count;
                const auto frame = lab::solve_nonlinear_fea_and_composites(v, triangles, cfg);
                const auto &eq = frame.equilibrium;
                CHECK(frame.valid && !frame.model_within_applicability);
                CHECK(eq.mass_consistency_status == "COMPONENT_MASS_INTEGRATED");
                CHECK(std::abs(eq.structural_mass_kg - mass) < 1e-10);
                CHECK(std::abs(eq.region_masses_kg.at("mat_a") - mass_a) < 1e-10);
                CHECK(std::abs(eq.region_masses_kg.at("mat_b") - mass_b) < 1e-10);
                for (int axis = 0; axis < 3; ++axis) {
                    CHECK(std::abs(eq.center_of_mass_m[axis] * mass - first_moment[axis]) < 1e-10);
                    CHECK(std::abs(eq.applied_force_total_n[axis] - mass * cfg.body_accel_m_s2[axis]) < 1e-10);
                    CHECK(std::abs(eq.applied_moment_total_nm[axis] - moment[axis]) < 1e-10);
                }
                CHECK(!frame.structural_fos_available && !frame.authoritative_result_accepted && frame.tri_vm_mpa.empty());
            }
        }

        // (c) Service-temperature exceedance sets model_within_applicability=false even when enforce_material_temp_limits=false
        lab::NonlinearFeaConfig hot_cfg;
        hot_cfg.mode = lab::NonlinearFeaMode::TotalLagrangianElastic;
        hot_cfg.nx = 4; hot_cfg.ny = 2; hot_cfg.nz = 2;
        hot_cfg.load_steps = 2;
        hot_cfg.material_id = "pla_fdg";
        hot_cfg.reference_temp_c = 25.0;
        hot_cfg.thermal_delta_c = 75.0; // T_op = 100 C > max_service_temp_c = 50 C
        hot_cfg.enforce_material_temp_limits = false;
        hot_cfg.aero_lift_n = 10.0;
        const auto hot_res = lab::solve_nonlinear_fea_and_composites(two_v, two_i, hot_cfg);
        CHECK(!hot_res.model_within_applicability);
        CHECK(!hot_res.authoritative_result_accepted);

        // (d) ProgressiveCompositeCDM honesty: no synthetic spatial damage field, Huffman shear fallback flagged
        lab::NonlinearFeaConfig cdm_cfg;
        cdm_cfg.mode = lab::NonlinearFeaMode::ProgressiveCompositeCDM;
        cdm_cfg.nx = 4; cdm_cfg.ny = 2; cdm_cfg.nz = 2;
        cdm_cfg.load_steps = 2;
        cdm_cfg.material_id = "cfrp_quasi_iso";
        cdm_cfg.aero_lift_n = 200.0;
        const auto cdm_res = lab::solve_nonlinear_fea_and_composites(two_v, two_i, cdm_cfg);
        CHECK(cdm_res.valid && cdm_res.converged);
        CHECK(!cdm_res.spatial_damage_field_available);
        CHECK(cdm_res.tri_damage_fi.empty());
        CHECK(cdm_res.f12_assumed_hoffman);
        CHECK(!cdm_res.ply_local_stress_verified);
        CHECK(cdm_res.global_worst_ply_hashin_fi > 0.0);

        // Rectangular compression fixture reaches the transverse Hashin branch
        // in the global screening report while retaining the local stress gate.
        const std::vector<std::array<float, 3>> compression_vertices{
            {0, 0, 0}, {1, 0, 0}, {1, 0.1f, 0}, {0, 0.1f, 0},
            {0, 0, 0.1f}, {1, 0, 0.1f}, {1, 0.1f, 0.1f}, {0, 0.1f, 0.1f}};
        const std::vector<std::uint32_t> compression_faces{
            0, 2, 1, 0, 3, 2, 4, 5, 6, 4, 6, 7, 0, 1, 5, 0, 5, 4,
            3, 7, 6, 3, 6, 2, 0, 4, 7, 0, 7, 3, 1, 2, 6, 1, 6, 5};
        auto compression_cfg = cdm_cfg;
        compression_cfg.nx = 4;
        compression_cfg.ny = 3;
        compression_cfg.nz = 2;
        compression_cfg.material_id.clear();
        compression_cfg.plies = {{"T700_EPOXY_UD", 90.0, 0.15}};
        compression_cfg.aero_lift_n = 0.0;
        compression_cfg.enable_gravity_inertia = false;
        compression_cfg.load_source = lab::StructuralLoadSource::ExplicitNodalAndBodyLoads;
        constexpr int nodes_per_face = 4 * 3;
        for (int i = 0; i < nodes_per_face; ++i) {
            compression_cfg.fixed_node_indices.push_back(i);
            compression_cfg.nodal_forces_n.push_back({4 * nodes_per_face + i, {-5000.0, 0.0, 0.0}});
        }
        const auto compression_result =
            lab::solve_nonlinear_fea_and_composites(compression_vertices, compression_faces, compression_cfg);
        CHECK(compression_result.valid && compression_result.converged);
        CHECK(compression_result.n_nodes == 60 && compression_result.n_elements == 24);
        CHECK(!compression_result.ply_local_stress_verified && compression_result.ply_report.size() == 1);
        const auto &compression_ply = compression_result.ply_report.front();
        CHECK(compression_ply.sigma1_mpa > 0.0 && compression_ply.sigma2_mpa < 0.0);
        // In this stress state the analytical transverse-compression branch
        // is below zero, so fiber tension controls the reported index.
        const double shear_squared = std::pow(compression_ply.tau12_mpa / 98.0, 2);
        const double fiber_index = std::pow(compression_ply.sigma1_mpa / 2550.0, 2) + shear_squared;
        const double matrix_index = std::pow(compression_ply.sigma2_mpa / 196.0, 2) + shear_squared +
            (std::pow(240.0 / 196.0, 2) - 1.0) * compression_ply.sigma2_mpa / 240.0;
        CHECK(matrix_index < 0.0 && std::abs(compression_ply.hashin_fi - fiber_index) < 1e-12);

        // Helper to build a structured (nx x 1 x 1) conformal H8 mesh
        auto make_bar_mesh = [](int nx_cells, double lx, double ly, double lz) {
            lab::ConformalFeaMesh m;
            m.valid = true;
            const int ny_n = 2, nz_n = 2, nx_n = nx_cells + 1;
            for (int k = 0; k < nz_n; ++k) {
                for (int j = 0; j < ny_n; ++j) {
                    for (int i = 0; i < nx_n; ++i) {
                        m.nodes_m.push_back({
                            static_cast<double>(i) * lx / static_cast<double>(nx_cells),
                            static_cast<double>(j) * ly,
                            static_cast<double>(k) * lz});
                    }
                }
            }
            auto nid = [nx_n, ny_n](int i, int j, int k) { return (k * ny_n + j) * nx_n + i; };
            for (int i = 0; i < nx_cells; ++i) {
                m.hex_elements.push_back({{
                    nid(i, 0, 0), nid(i + 1, 0, 0), nid(i + 1, 1, 0), nid(i, 1, 0),
                    nid(i, 0, 1), nid(i + 1, 0, 1), nid(i + 1, 1, 1), nid(i, 1, 1)}});
            }
            // Face 1 at x=0, Face 2 at x=lx
            std::array<int, 4> f_left{{nid(0, 0, 0), nid(0, 0, 1), nid(0, 1, 1), nid(0, 1, 0)}};
            std::array<int, 4> f_right{{nid(nx_cells, 0, 0), nid(nx_cells, 1, 0), nid(nx_cells, 1, 1), nid(nx_cells, 0, 1)}};
            std::array<int, 4> f_top{{nid(0, 0, 1), nid(nx_cells, 0, 1), nid(nx_cells, 1, 1), nid(0, 1, 1)}};
            m.quad_faces = {f_left, f_right, f_top};
            m.boundary_quad_face_ids = {1, 2, 3};
            m.face_id_to_nodes[1] = {f_left[0], f_left[1], f_left[2], f_left[3]};
            m.face_id_to_nodes[2] = {f_right[0], f_right[1], f_right[2], f_right[3]};
            m.face_id_to_nodes[3] = {f_top[0], f_top[1], f_top[2], f_top[3]};
            m.volume_m3 = lx * ly * lz;
            m.min_jacobian = 1.0;
            return m;
        };

        // (e) Exact analytical 3D axial bar verification (nu=0 eliminates root Poisson clamping)
        const auto bar_mesh = make_bar_mesh(4, 1.0, 0.1, 0.1);
        lab::ConformalFeaLoadConfig bar_cfg;
        bar_cfg.fixed_face_ids = {1};
        bar_cfg.loaded_face_ids = {2};
        bar_cfg.total_force_n = {1000.0, 0.0, 0.0};
        bar_cfg.youngs_modulus_pa = 70.0e9;
        bar_cfg.poisson_ratio = 0.0;
        bar_cfg.density_kg_m3 = 2700.0;
        bar_cfg.load_source = lab::StructuralLoadSource::ExplicitNodalAndBodyLoads;
        const auto bar_res = lab::solve_fea_on_conformal_mesh_ext(bar_mesh, bar_cfg);
        CHECK(bar_res.valid && bar_res.converged);
        const double expected_disp_mm = (1000.0 * 1.0 / (70.0e9 * 0.01)) * 1000.0;
        const double expected_energy_j = 0.5 * 1000.0 * (expected_disp_mm * 1e-3);
        CHECK(std::abs(bar_res.max_disp_mm - expected_disp_mm) < 1e-6);
        CHECK(std::abs(bar_res.peak_von_mises_mpa - 0.1) < 1e-5);
        CHECK(std::abs(bar_res.equilibrium.strain_energy_global_j - expected_energy_j) < 1e-8);
        CHECK(bar_res.equilibrium.free_dof_rel_residual < 1e-8);

        // (f) Generalized modal eigenproblem preserving off-diagonal mass entries + rejecting non-SPD M
        const std::vector<double> K_gen{3.0, 1.0, 1.0, 3.0};
        const std::vector<double> M_gen{2.0, 1.0, 1.0, 2.0};
        const auto mod_res = lab::solve_dense_gen_eig_checked(K_gen, M_gen, 2);
        CHECK(mod_res.valid && mod_res.converged && mod_res.eigenvalues.size() == 2);
        CHECK(std::abs(mod_res.eigenvalues[0] - (4.0 / 3.0)) < 1e-10);
        CHECK(std::abs(mod_res.eigenvalues[1] - 2.0) < 1e-10);
        CHECK(mod_res.max_residual_norm2 < 1e-10);
        CHECK(mod_res.max_m_orthogonality_error < 1e-10);
        const std::vector<double> M_indef{1.0, 2.0, 2.0, 1.0};
        CHECK(!lab::solve_dense_gen_eig_checked(K_gen, M_indef, 2).valid);

        // (g) Heterogeneous 3D steady heat conduction (two slabs in series) & First-Law energy balance
        const auto th_mesh = make_bar_mesh(2, 0.10, 0.10, 0.10); // L1=L2=0.05 m, A=0.01 m2
        lab::Thermal3dConfig th_cfg;
        th_cfg.elem_k_w_mk = {10.0, 20.0};
        th_cfg.fixed_temp_face_ids = {1, 2};
        th_cfg.fixed_temp_face_values_k = {350.0, 300.0};
        const auto th_res = lab::solve_solid_heat_conduction_3d(th_mesh, th_cfg);
        CHECK(th_res.valid && th_res.converged);
        CHECK(std::abs(th_res.q_dirichlet_in_w - (200.0 / 3.0)) < 1e-6);
        CHECK(std::abs(th_res.q_dirichlet_out_w - (200.0 / 3.0)) < 1e-6);
        CHECK(th_res.free_node_residual_l2_w < 1e-8);
        CHECK(std::abs(th_res.energy_balance_error_w) < 1e-8);
        // Middle interface x=0.05 corresponds to node indices 1, 4, 7, 10 (i=1 in nx_n=3)
        CHECK(std::abs(th_res.nodal_temp_k[1] - (350.0 - 100.0 / 3.0)) < 1e-6);

        // Volumetric generation + convection + prescribed heat flux energy balance
        lab::Thermal3dConfig th_mix;
        th_mix.elem_k_w_mk = {15.0, 15.0};
        th_mix.volumetric_heat_w_m3 = 20000.0;
        th_mix.fixed_temp_face_ids = {1};
        th_mix.fixed_temp_face_values_k = {300.0};
        th_mix.convection_face_ids = {2};
        th_mix.convection_h_w_m2k = {25.0};
        th_mix.convection_t_inf_k = {290.0};
        th_mix.prescribed_flux_face_ids = {3};
        th_mix.prescribed_flux_w_m2 = {400.0};
        const auto mix_res = lab::solve_solid_heat_conduction_3d(th_mesh, th_mix);
        CHECK(mix_res.valid && mix_res.converged);
        CHECK(mix_res.free_node_residual_l2_w < 1e-8);
        CHECK(std::abs(mix_res.energy_balance_error_w) < 1e-8);
        CHECK(mix_res.q_volumetric_gen_w > 19.9 && mix_res.q_prescribed_flux_in_w > 3.9);

        // Negative conductivity rejected
        th_cfg.elem_k_w_mk = {-5.0, 20.0};
        CHECK(!lab::solve_solid_heat_conduction_3d(th_mesh, th_cfg).valid);
    }

    // 12. F5 Energy Systems, Electronics, Propulsion, Rigid-Body Dynamics & Control Verification
    {
        // (a) Non-circular heterogeneous mass verification (§15):
        // Closed two-region boxes (from Section 11 test shape) with NO explicit expected mass must use independent
        // closed-CAD divergence volume mass, NOT voxel geom_region_mass_sum; elem_density_kg_m3 without independent ref must stay UNCHECKED.
        std::vector<std::array<float, 3>> two_v;
        std::vector<std::uint32_t> two_i;
        std::vector<int> two_sid;
        auto push_box_f5 = [&](float x0, float y0, float z0, float x1, float y1, float z1, int solid_id) {
            const std::uint32_t base = static_cast<std::uint32_t>(two_v.size());
            two_v.push_back({x0, y0, z0}); two_v.push_back({x1, y0, z0});
            two_v.push_back({x1, y1, z0}); two_v.push_back({x0, y1, z0});
            two_v.push_back({x0, y0, z1}); two_v.push_back({x1, y0, z1});
            two_v.push_back({x1, y1, z1}); two_v.push_back({x0, y1, z1});
            const std::array<std::array<std::uint32_t, 3>, 12> tris{{
                {0, 2, 1}, {0, 3, 2}, {4, 5, 6}, {4, 6, 7},
                {0, 1, 5}, {0, 5, 4}, {3, 7, 6}, {3, 6, 2},
                {0, 4, 7}, {0, 7, 3}, {1, 2, 6}, {1, 6, 5},
            }};
            for (const auto &t : tris) {
                two_i.push_back(base + t[0]);
                two_i.push_back(base + t[1]);
                two_i.push_back(base + t[2]);
                two_sid.push_back(solid_id);
            }
        };
        push_box_f5(0.0f, -0.05f, -0.05f, 0.20f, 0.05f, 0.05f, 101);
        push_box_f5(0.20f, -0.05f, -0.05f, 0.40f, 0.05f, 0.05f, 202);
        {
            lab::NonlinearFeaConfig het_noconf;
            het_noconf.mode = lab::NonlinearFeaMode::TotalLagrangianElastic;
            het_noconf.nx = 8; het_noconf.ny = 2; het_noconf.nz = 2;
            het_noconf.load_steps = 2;
            het_noconf.aero_lift_n = 10.0;
            het_noconf.tri_solid_ids = two_sid;
            lab::SolidRegionMaterialSpec reg_a, reg_b;
            reg_a.solid_id = 101; reg_a.material_id = "mat_a"; reg_a.density_kg_m3 = 1000.0; reg_a.youngs_modulus_pa = 68.0e9;
            reg_b.solid_id = 202; reg_b.material_id = "mat_b"; reg_b.density_kg_m3 = 3000.0; reg_b.youngs_modulus_pa = 120.0e9;
            het_noconf.region_materials = {reg_a, reg_b};
            const auto noconf_res = lab::solve_nonlinear_fea_and_composites(two_v, two_i, het_noconf);
            CHECK(noconf_res.valid);
            CHECK(noconf_res.equilibrium.mass_reference_source == "INDEPENDENT_CLOSED_CAD_SOLID_REGIONS_DIVERGENCE");
            CHECK(std::abs(noconf_res.equilibrium.geometry_solid_mass_kg - 8.0) < 1e-6);

            lab::NonlinearFeaConfig elem_ovr;
            elem_ovr.mode = lab::NonlinearFeaMode::TotalLagrangianElastic;
            elem_ovr.nx = 8; elem_ovr.ny = 2; elem_ovr.nz = 2;
            elem_ovr.load_steps = 2;
            elem_ovr.aero_lift_n = 10.0;
            elem_ovr.elem_density_kg_m3.assign(static_cast<std::size_t>(noconf_res.n_elements), 2200.0);
            const auto ovr_res = lab::solve_nonlinear_fea_and_composites(two_v, two_i, elem_ovr);
            CHECK(ovr_res.valid);
            CHECK(ovr_res.equilibrium.mass_reference_source == "UNAVAILABLE_NO_INDEPENDENT_REFERENCE");
            CHECK(ovr_res.equilibrium.mass_consistency_status == "UNCHECKED_NO_INDEPENDENT_REFERENCE_MASS");
            CHECK(ovr_res.equilibrium.geometry_solid_mass_kg == 0.0);
        }

        // (b) Physical two-object mass fixture (§20): Object A = 1 kg @ x=-0.2 m, Object B = 2 kg @ x=+0.2 m
        {
            const auto obj_a = lab::make_rectangular_solid_mass_object("obj_a", 0.1, 0.1, 0.1, 1000.0, {0.0, 0.0, 0.0}, {-0.2, 0.0, 0.0});
            const auto obj_b = lab::make_rectangular_solid_mass_object("obj_b", 0.1, 0.1, 0.1, 2000.0, {0.0, 0.0, 0.0}, {0.2, 0.0, 0.0});
            const std::array<lab::MassObjectInput, 2> both_ab{obj_a, obj_b};
            const auto mp = lab::combine_mass_objects(both_ab);
            CHECK(mp.valid && std::abs(mp.mass_kg - 3.0) < 1e-12);
            CHECK(std::abs(mp.center_of_mass_m[0] - (0.2 / 3.0)) < 1e-12);
            CHECK(std::abs(mp.center_of_mass_m[1]) < 1e-12 && std::abs(mp.center_of_mass_m[2]) < 1e-12);
            // Visibility independence & physical removal
            auto obj_b_hidden = obj_b; obj_b_hidden.visible = false;
            const std::array<lab::MassObjectInput, 2> both_vis{obj_a, obj_b_hidden};
            CHECK(std::abs(lab::combine_mass_objects(both_vis).mass_kg - 3.0) < 1e-12);
            auto obj_b_sup = obj_b; obj_b_sup.suppressed = true;
            const std::array<lab::MassObjectInput, 2> both_sup{obj_a, obj_b_sup};
            const auto mp_rem = lab::combine_mass_objects(both_sup);
            CHECK(std::abs(mp_rem.mass_kg - 1.0) < 1e-12 && std::abs(mp_rem.center_of_mass_m[0] + 0.2) < 1e-12);
        }

        // (c) Series & parallel electrical circuits (§67-68) + negative checks (§77)
        {
            const auto ser = lab::solve_dc_electrical_network(
                {{"SRC", 12.0}, {"GND", 0.0}},
                {
                    {"R1", "SRC", "MID", 2.0, 1.0, 1.0},
                    {"R2", "MID", "GND", 4.0, 1.0, 1.0},
                },
                {});
            CHECK(ser.valid && ser.compatible);
            CHECK(std::abs(ser.node_voltages_v.at("MID") - 8.0) < 1e-10);
            CHECK(std::abs(ser.branches[0].current_a - 2.0) < 1e-10);
            CHECK(std::abs(ser.branches[0].voltage_drop_v - 4.0) < 1e-10);
            CHECK(std::abs(ser.branches[0].power_loss_w - 8.0) < 1e-10);
            CHECK(std::abs(ser.branches[1].voltage_drop_v - 8.0) < 1e-10);
            CHECK(std::abs(ser.branches[1].power_loss_w - 16.0) < 1e-10);
            CHECK(std::abs(ser.p_sources_w - 24.0) < 1e-10);
            CHECK(ser.max_kcl_residual_a < 1e-11 && ser.power_balance_err_w < 1e-11);

            const auto par = lab::solve_dc_electrical_network(
                {{"SRC", 12.0}, {"GND", 0.0}},
                {
                    {"R1", "SRC", "GND", 6.0, 1.0, 1.0},
                    {"R2", "SRC", "GND", 3.0, 1.0, 1.0},
                },
                {});
            CHECK(par.valid && par.compatible);
            CHECK(std::abs(par.branches[0].current_a - 2.0) < 1e-10);
            CHECK(std::abs(par.branches[1].current_a - 4.0) < 1e-10);
            CHECK(std::abs(par.p_sources_w - 72.0) < 1e-10);
            CHECK(par.power_balance_err_w < 1e-11);

            // Negative tests (§77)
            CHECK(!lab::solve_dc_electrical_network({}, {}, {}).valid); // missing source
            CHECK(!lab::solve_dc_electrical_network({{"S", 12.0}, {"S", 9.0}}, {}, {}).valid); // conflicting source
            CHECK(!lab::solve_dc_electrical_network({{"S", 12.0}}, {{"R1", "S", "S", 1.0, 1.0, 1.0}}, {}).valid); // self loop
            CHECK(!lab::solve_dc_electrical_network({{"S", 12.0}}, {}, {{"L1", "ISO", 1.0}}).valid); // open circuit load
            CHECK(!lab::solve_dc_electrical_network({{"S", 0.0}}, {}, {}).valid); // zero-only source
            CHECK(!lab::solve_dc_electrical_network({{"S", 12.0}}, {{"R1", "S", "A", -1.0, 1.0, 1.0}}, {}).valid); // invalid R
        }

        // (d) RC transient (§69) & lumped thermal handoff (§71)
        {
            const auto rc = lab::solve_rc_series_transient(5.0, 1000.0, 0.001, 1.0, 0.05);
            CHECK(rc.valid && std::abs(rc.tau_s - 1.0) < 1e-12);
            const double vc_expected = 5.0 * (1.0 - std::exp(-1.0));
            CHECK(std::abs(rc.final_vc_v - vc_expected) < 1e-9);
            CHECK(rc.energy_balance_err_j < 1e-11);
            CHECK(!lab::solve_rc_series_transient(5.0, 0.0, 0.001, 1.0, 0.05).valid);

            const auto th = lab::integrate_lumped_thermal_body(100.0, 0.0, 25.0, 25.0, 10.0, 10.0, "ELECTRICAL_JOULE_LOSS");
            CHECK(th.valid && std::abs(th.total_heat_in_j - 100.0) < 1e-10);
            CHECK(std::abs(th.delta_temp_c - 1.0) < 1e-10 && th.energy_balance_err_j < 1e-11);
        }

        // (e) Coupled battery depletion sub-stepping (§32, §70): Q=0.01 Ah, z0=0.5, I=1 A -> exact t=18 s
        {
            lab::CoupledMultirotorConfig bcfg;
            bcfg.mass_kg = 1.0;
            bcfg.cd_a_m2 = 0.0;
            bcfg.enable_gravity = false;
            bcfg.rotors = {
                {{0.2, 0.0, 0.0}, {0.0, 0.0, 1.0}, 1, 0.015, 20.0},
                {{-0.2, 0.0, 0.0}, {0.0, 0.0, 1.0}, -1, 0.015, 20.0},
            };
            bcfg.closed_loop_altitude_hold = false;
            bcfg.rotor_thrust_cmds_n = {0.5, 0.5};
            bcfg.rotor_current_per_n_a = 1.0; // I = 1 A
            bcfg.battery_capacity_ah = 0.01;
            bcfg.initial_soc_fraction = 0.5;
            bcfg.battery_ocv_full_v = 12.6;
            bcfg.battery_ocv_empty_v = 9.6;
            bcfg.min_bus_voltage_v = 8.0;
            bcfg.dt_s = 5.0; // non-aligned step!
            bcfg.duration_s = 30.0;
            const auto bres = lab::run_coupled_multirotor_rk4(bcfg);
            CHECK(bres.aborted && bres.charge_exhausted);
            CHECK(std::abs(bres.final_time_s - 18.0) < 1e-9);
            CHECK(std::abs(bres.final_soc_fraction) < 1e-12);

            // A 1 A load on 36 C reaches zero just after the last sample.
            bcfg.duration_s = bcfg.dt_s = 0.01;
            bcfg.initial_soc_fraction = (bcfg.duration_s + 5e-13) / 36.0;
            const auto residual = lab::run_coupled_multirotor_rk4(bcfg);
            CHECK(residual.ok && !residual.charge_exhausted && residual.final_soc_fraction > 0.0);
            bcfg.initial_soc_fraction = 0.5;
            bcfg.battery_ocv_empty_v = std::numeric_limits<double>::quiet_NaN();
            const auto invalid = lab::run_coupled_multirotor_rk4(bcfg);
            CHECK(invalid.aborted && invalid.step_count == 0 && invalid.times_s.empty());
        }

        // (f) Passive translation (§72), offset force (§73), and full off-diagonal inertia tensor (§74)
        {
            lab::RigidBodyDynamicsConfig tr_cfg;
            const std::array<lab::MassObjectInput, 1> tr_objs{
                lab::make_rectangular_solid_mass_object("p1", 0.2, 0.2, 0.2, 1000.0)
            };
            tr_cfg.mass_props = lab::combine_mass_objects(tr_objs);
            tr_cfg.initial_cog_position_world_m = {1.0, 2.0, 3.0};
            tr_cfg.initial_vel_world_m_s = {2.0, -1.0, 0.5};
            tr_cfg.enable_gravity = false;
            tr_cfg.dt_s = 0.01; tr_cfg.duration_s = 2.0;
            const auto tr_res = lab::integrate_rigid_body_rk4(tr_cfg);
            CHECK(tr_res.ok);
            CHECK(std::abs(tr_res.final_cog_position_world_m[0] - 5.0) < 1e-10);
            CHECK(std::abs(tr_res.final_cog_position_world_m[1] - 0.0) < 1e-10);
            CHECK(std::abs(tr_res.final_cog_position_world_m[2] - 4.0) < 1e-10);

            lab::MassObjectInput off_obj;
            off_obj.id = "offdiag_body";
            off_obj.mass_kg = 2.0;
            off_obj.mass_known = true;
            off_obj.inertia_about_own_cog = {0.40, 0.55, 0.70, 0.08, -0.04, 0.05}; // full SPD with off-diagonals!
            off_obj.inertia_known = true;
            lab::RigidBodyDynamicsConfig off_cfg;
            const std::array<lab::MassObjectInput, 1> off_objs{off_obj};
            off_cfg.mass_props = lab::combine_mass_objects(off_objs);
            off_cfg.enable_gravity = false;
            off_cfg.dt_s = 0.005; off_cfg.duration_s = 0.5;
            lab::AppliedForcePoint afp;
            afp.force_n = {0.0, 10.0, 0.0};
            afp.application_point_m = {0.2, 0.0, 0.0};
            afp.point_is_relative_to_cog = true;
            afp.frame = lab::ForceFrame::Body;
            off_cfg.applied_loads = {afp};
            const auto off_res = lab::integrate_rigid_body_rk4(off_cfg);
            CHECK(off_res.ok);
            CHECK(std::abs(off_res.net_torque_about_cog_body_nm[0]) < 1e-12);
            CHECK(std::abs(off_res.net_torque_about_cog_body_nm[1]) < 1e-12);
            CHECK(std::abs(off_res.net_torque_about_cog_body_nm[2] - 2.0) < 1e-12);
            CHECK(off_res.work_energy_balance_err_j < 1e-6);

            // Torque-free spin with off-diagonal tensor must couple all 3 axes and conserve H & T
            off_cfg.applied_loads.clear();
            off_cfg.initial_omega_body_rad_s = {2.0, 0.0, 0.0};
            const auto tf_res = lab::integrate_rigid_body_rk4(off_cfg);
            CHECK(tf_res.ok);
            CHECK(std::abs(tf_res.final_omega_body_rad_s[1]) > 1e-3); // off-diagonal Ixy couples x->y!
            CHECK(std::abs(tf_res.final_kinetic_energy_j - tf_res.initial_kinetic_energy_j) < 1e-9);
        }

        // (g) Linear stability without masking (§75) & MAVLink #93 codec (§76)
        {
            const auto st_ok = lab::evaluate_linear_2x2_stability(-2.0, 0.0, 0.0, -3.0);
            CHECK(st_ok.valid && st_ok.stable && std::abs(st_ok.max_eig_real + 2.0) < 1e-12);
            const auto st_bad = lab::evaluate_linear_2x2_stability(1.0, 0.0, 0.0, -3.0);
            CHECK(st_bad.valid && !st_bad.stable && std::abs(st_bad.max_eig_real - 1.0) < 1e-12);

            const auto pkt = lab::encode_mavlink_hil_sensor_v2(3, lab::MavlinkHilTelemetry{});
            CHECK(lab::verify_mavlink_v2_crc(pkt));
            auto bad_pkt = pkt;
            bad_pkt.back() ^= 0xFFU;
            CHECK(!lab::verify_mavlink_v2_crc(bad_pkt));
        }
    }

    // 13. F6 Multiphysics, Shared Interfaces, Checkpointing, Conservation & Trajectory Integrity
    {
        // (a) Complete vs incomplete region material mapping (§15-16)
        {
            std::vector<std::array<float, 3>> two_v;
            std::vector<std::uint32_t> two_i;
            std::vector<int> two_sid;
            auto push_box = [&](float x0, float y0, float z0, float x1, float y1, float z1, int solid_id) {
                const std::uint32_t base = static_cast<std::uint32_t>(two_v.size());
                two_v.push_back({x0, y0, z0}); two_v.push_back({x1, y0, z0});
                two_v.push_back({x1, y1, z0}); two_v.push_back({x0, y1, z0});
                two_v.push_back({x0, y0, z1}); two_v.push_back({x1, y0, z1});
                two_v.push_back({x1, y1, z1}); two_v.push_back({x0, y1, z1});
                const std::array<std::array<std::uint32_t, 3>, 12> tris{{
                    {0, 2, 1}, {0, 3, 2}, {4, 5, 6}, {4, 6, 7},
                    {0, 1, 5}, {0, 5, 4}, {3, 7, 6}, {3, 6, 2},
                    {0, 4, 7}, {0, 7, 3}, {1, 2, 6}, {1, 6, 5},
                }};
                for (const auto &t : tris) {
                    two_i.push_back(base + t[0]);
                    two_i.push_back(base + t[1]);
                    two_i.push_back(base + t[2]);
                    two_sid.push_back(solid_id);
                }
            };
            push_box(0.0f, -0.05f, -0.05f, 0.20f, 0.05f, 0.05f, 101);
            push_box(0.20f, -0.05f, -0.05f, 0.40f, 0.05f, 0.05f, 202);
            lab::NonlinearFeaConfig partial_cfg;
            partial_cfg.mode = lab::NonlinearFeaMode::TotalLagrangianElastic;
            partial_cfg.nx = 8; partial_cfg.ny = 2; partial_cfg.nz = 2;
            partial_cfg.load_steps = 2;
            partial_cfg.aero_lift_n = 10.0;
            partial_cfg.tri_solid_ids = two_sid;
            lab::SolidRegionMaterialSpec reg_a;
            reg_a.solid_id = 101; reg_a.material_id = "mat_a"; reg_a.density_kg_m3 = 1000.0; reg_a.youngs_modulus_pa = 68.0e9;
            partial_cfg.region_materials = {reg_a}; // Region 202 omitted!
            const auto part_res = lab::solve_nonlinear_fea_and_composites(two_v, two_i, partial_cfg);
            CHECK(part_res.valid);
            CHECK(!part_res.equilibrium.all_regions_mapped);
            CHECK(part_res.equilibrium.unmapped_solid_ids_count == 1);
            CHECK(part_res.equilibrium.mass_reference_source == "UNAVAILABLE_INCOMPLETE_REGION_MATERIAL_MAPPING");
            CHECK(part_res.equilibrium.mass_consistency_status == "UNCHECKED_INCOMPLETE_REGION_MATERIAL_MAPPING");
            CHECK(!part_res.equilibrium.mass_consistency_verified);
            CHECK(!part_res.authoritative_result_accepted);
            CHECK(!part_res.structural_fos_available && std::isnan(part_res.structural_fos));
        }

        // (b) Coupled multirotor full 6-DoF trajectory history (§71-72) + earliest-event coordination (§37)
        {
            lab::CoupledMultirotorConfig tcfg;
            tcfg.mass_kg = 1.5;
            tcfg.rotors = {
                {{0.25, 0.25, 0.015}, {0, 0, 1}, 1, 0.015, 20.0},
                {{-0.25, 0.25, 0.015}, {0, 0, 1}, -1, 0.015, 20.0},
                {{-0.25, -0.25, 0.015}, {0, 0, 1}, 1, 0.015, 20.0},
                {{0.25, -0.25, 0.015}, {0, 0, 1}, -1, 0.015, 20.0},
            };
            tcfg.wind_world_m_s = {6.0, -4.0, 0.0};
            tcfg.initial_position_m = {0.0, 0.0, 1.5};
            tcfg.initial_omega_body_rad_s = {0.0, 0.0, 0.5};
            tcfg.dt_s = 0.01; tcfg.duration_s = 0.25;
            const auto tres = lab::run_coupled_multirotor_rk4(tcfg);
            CHECK(tres.ok && tres.positions_m.size() == tres.times_s.size() && tres.quaternions_wxyz.size() == tres.times_s.size());
            CHECK(tres.times_s.size() == static_cast<std::size_t>(tres.step_count) + 1);
            CHECK(tres.velocities_m_s.size() == tres.times_s.size() && tres.omegas_body_rad_s.size() == tres.times_s.size());
            CHECK(tres.soc_fractions.size() == tres.times_s.size() && tres.pack_temperatures_c.size() == tres.times_s.size());
            CHECK(tres.cumulative_energy_j.size() == tres.times_s.size());
            CHECK(tres.soc_fractions.front() == tcfg.initial_soc_fraction && tres.soc_fractions.back() == tres.final_soc_fraction);
            CHECK(tres.pack_temperatures_c.back() == tres.final_pack_temp_c && tres.cumulative_energy_j.back() == tres.energy_consumed_j);
            CHECK(tres.cumulative_energy_j.front() == tcfg.initial_energy_consumed_j);
            CHECK(tres.velocities_m_s.back() == tres.final_velocity_m_s && tres.omegas_body_rad_s.back() == tres.final_omega_body_rad_s);
            auto excessive = tcfg;
            excessive.dt_s = 1e-20;
            const auto over = lab::run_coupled_multirotor_rk4(excessive);
            CHECK(!over.ok && over.aborted && over.times_s.empty() && over.error_or_reason.find("50000") != std::string::npos);
            CHECK(std::abs(tres.positions_m.front()[0] - 0.0) < 1e-12 && std::abs(tres.positions_m.front()[1] - 0.0) < 1e-12);
            CHECK(std::abs(tres.positions_m.back()[0] - tres.positions_m.front()[0]) > 1e-4);
            CHECK(std::abs(tres.positions_m.back()[1] - tres.positions_m.front()[1]) > 1e-4);
            CHECK(std::abs(tres.quaternions_wxyz.front()[3] - tres.quaternions_wxyz.back()[3]) > 1e-3);

            // Earliest event wins: thermal limit crossed before depletion under high resistance + low thermal limit
            lab::CoupledMultirotorConfig th_ev;
            th_ev.mass_kg = 1.0; th_ev.cd_a_m2 = 0.0; th_ev.enable_gravity = false;
            th_ev.rotors = {{{0.2, 0.0, 0.0}, {0, 0, 1}, 1, 0.015, 20.0}, {{-0.2, 0.0, 0.0}, {0, 0, 1}, -1, 0.015, 20.0}};
            th_ev.closed_loop_altitude_hold = false; th_ev.rotor_thrust_cmds_n = {0.5, 0.5};
            th_ev.rotor_current_per_n_a = 1.0; th_ev.battery_r0_ohm = 1.0;
            th_ev.battery_capacity_ah = 0.01; th_ev.initial_soc_fraction = 0.5;
            th_ev.battery_ocv_full_v = 12.6; th_ev.battery_ocv_empty_v = 11.0; th_ev.min_bus_voltage_v = 8.0;
            th_ev.ambient_temp_c = 25.0; th_ev.pack_thermal_cap_j_k = 10.0; th_ev.pack_thermal_cond_w_k = 0.0;
            th_ev.max_pack_temp_c = 25.5; // +0.5 K @ 1 W => t_therm = 5.0 s < t_dep = 18.0 s
            th_ev.dt_s = 4.0; th_ev.duration_s = 25.0;
            const auto th_ev_res = lab::run_coupled_multirotor_rk4(th_ev);
            CHECK(th_ev_res.aborted && th_ev_res.thermal_limit_exceeded && !th_ev_res.charge_exhausted);
            CHECK(th_ev_res.earliest_event_kind == "THERMAL_LIMIT");
            CHECK(std::abs(th_ev_res.final_time_s - 5.0) < 1e-9);
            CHECK(th_ev_res.pack_temperatures_c.back() == th_ev_res.final_pack_temp_c);

            // Non-finite thermal conductance is rejected before stepping
            auto bad_cond = th_ev;
            bad_cond.pack_thermal_cond_w_k = std::numeric_limits<double>::quiet_NaN();
            const auto bad_cond_res = lab::run_coupled_multirotor_rk4(bad_cond);
            CHECK(!bad_cond_res.ok && bad_cond_res.aborted);

            // Immediate pre-step voltage cutoff must not leak rejected voltage (10.8 V) into min_bus_voltage_v (init OCV 11.8 V)
            auto vcut_pre = th_ev;
            vcut_pre.min_bus_voltage_v = 11.2;
            const auto vcut_pre_res = lab::run_coupled_multirotor_rk4(vcut_pre);
            CHECK(!vcut_pre_res.ok && vcut_pre_res.voltage_cutoff_triggered);
            CHECK(vcut_pre_res.step_count == 0 && vcut_pre_res.net_force_body_n[2] == 0.0);
            CHECK(std::abs(vcut_pre_res.min_bus_voltage_v - 11.8) < 1e-12);

            // Near-tie lookahead regression: h_vcut = h_therm + 5e-13 must pick THERMAL_LIMIT, not VOLTAGE_CUTOFF
            auto tie_ev = th_ev;
            tie_ev.max_pack_temp_c = 25.0 + 0.004 * 0.1; // h_therm = 0.004 s
            tie_ev.min_bus_voltage_v = 10.8 - (1.6 * (1.0 / 36.0) * (0.004 + 5e-13)); // h_vcut = 0.004 + 5e-13 s
            tie_ev.dt_s = 0.01; tie_ev.duration_s = 0.05;
            const auto tie_res = lab::run_coupled_multirotor_rk4(tie_ev);
            CHECK(tie_res.aborted && tie_res.earliest_event_kind == "THERMAL_LIMIT");
        }

        // (c) Nondimensionalized vector Aitken 4-Way FSI (§34)
        {
            lab::Coupled4WayParams p4;
            const auto r4 = lab::solve_coupled_4way_multiphysics(p4);
            CHECK(r4.valid && r4.converged && r4.aitken_scaled);
            CHECK(r4.unscaled_displacement_residual_m < 1e-7 && r4.unscaled_twist_residual_rad < 1e-7);
        }

        // (d) Two-body thermal analytical + implicit/explicit refinement + rollback (§54, §83, §85, §86)
        {
            lab::TwoBodyThermalConfig tbc;
            tbc.cap_a_j_k = 100.0; tbc.cap_b_j_k = 200.0;
            tbc.initial_temp_a_k = 330.0; tbc.initial_temp_b_k = 300.0;
            tbc.conductance_w_k = 2.0; tbc.duration_s = 10.0;
            tbc.macro_interval_h_s = 0.5; tbc.substeps_per_macro = 4;
            tbc.implicit_coupling = true;
            const auto tb_imp = lab::solve_two_body_thermal_coupling(tbc);
            CHECK(tb_imp.valid && tb_imp.converged);
            CHECK(std::abs(tb_imp.analytical_eq_temp_k - 310.0) < 1e-12);
            CHECK(std::abs(tb_imp.analytical_temp_a_k - 324.816364413684) < 1e-8);
            CHECK(std::abs(tb_imp.analytical_temp_b_k - 302.591817793158) < 1e-8);
            CHECK(tb_imp.max_state_err_k < 1e-4);
            CHECK(tb_imp.total_energy_balance_err_j < 1e-10);
            CHECK(tb_imp.interface_power_bond_residual_j < 1e-9);

            // Rollback leaves final temperatures & energy invariant
            tbc.reject_trial_before_accept_step = 3;
            const auto tb_rb = lab::solve_two_body_thermal_coupling(tbc);
            CHECK(tb_rb.rejected_rollbacks == 1);
            CHECK(std::abs(tb_rb.final_temp_a_k - tb_imp.final_temp_a_k) < 1e-12);
            CHECK(std::abs(tb_rb.final_temp_b_k - tb_imp.final_temp_b_k) < 1e-12);

            // Explicit coupling interval refinement strictly reduces error (§86)
            tbc.reject_trial_before_accept_step = -1;
            tbc.implicit_coupling = false; tbc.substeps_per_macro = 1;
            tbc.macro_interval_h_s = 1.0;  const auto tb_h1 = lab::solve_two_body_thermal_coupling(tbc);
            tbc.macro_interval_h_s = 0.25; const auto tb_h2 = lab::solve_two_body_thermal_coupling(tbc);
            tbc.macro_interval_h_s = 0.05; const auto tb_h3 = lab::solve_two_body_thermal_coupling(tbc);
            CHECK(tb_h2.max_state_err_k < tb_h1.max_state_err_k);
            CHECK(tb_h3.max_state_err_k < tb_h2.max_state_err_k);
        }

        // (e) Electrical-to-thermal fixture (§81), rollback invariance (§83), and early depletion (§84)
        {
            lab::ElectroThermalCouplingConfig etc;
            etc.source_voltage_v = 10.0; etc.resistor_ohm = 5.0;
            etc.thermal_cap_j_k = 200.0; etc.duration_s = 10.0; etc.macro_interval_h_s = 1.0;
            etc.reject_trial_on_interval = 2;
            const auto etr = lab::solve_dc_circuit_to_thermal_coupled(etc);
            CHECK(etr.valid && etr.rollbacks_executed == 1 && etr.accepted_intervals == 10);
            CHECK(std::abs(etr.computed_current_a - 2.0) < 1e-12);
            CHECK(std::abs(etr.computed_resistor_power_w - 20.0) < 1e-12);
            CHECK(std::abs(etr.cumulative_elec_energy_j - 200.0) < 1e-10);
            CHECK(std::abs(etr.delta_temp_k - 1.0) < 1e-10);
            CHECK(etr.power_bond_residual_j < 1e-12);

            // Segmented H=2.0 vs H=1.0 continuity parity (§85)
            etc.reject_trial_on_interval = -1; etc.macro_interval_h_s = 2.0;
            const auto etr2 = lab::solve_dc_circuit_to_thermal_coupled(etc);
            CHECK(std::abs(etr2.final_temp_k - etr.final_temp_k) < 1e-12);

            // Early charge depletion with non-aligned H=5.0 s stops at t=18.0 s (§84)
            lab::ElectroThermalCouplingConfig depc;
            depc.source_voltage_v = 10.0; depc.resistor_ohm = 10.0; // I = 1 A
            depc.thermal_cap_j_k = 100.0; depc.duration_s = 30.0; depc.macro_interval_h_s = 5.0;
            depc.use_finite_battery = true; depc.battery_capacity_ah = 0.01; depc.initial_soc_fraction = 0.5;
            const auto depr = lab::solve_dc_circuit_to_thermal_coupled(depc);
            CHECK(depr.valid && depr.aborted_early && depr.termination_reason == "EXACT_ANALYTICAL_CHARGE_DEPLETION");
            CHECK(std::abs(depr.final_time_s - 18.0) < 1e-9 && std::abs(depr.final_soc_fraction) < 1e-12);
            CHECK(std::abs(depr.cumulative_elec_energy_j - 180.0) < 1e-9);
            CHECK(std::abs(depr.delta_temp_k - 1.8) < 1e-9 && depr.power_bond_residual_j < 1e-12);
        }

        // (f) Conservative interface mapping (§39-43) & broken moment mapping detection
        {
            const std::vector<std::array<double, 3>> src_x{{0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}};
            const std::vector<std::array<double, 3>> dst_x{{0.25, 0.0, 0.0}, {0.75, 0.0, 0.0}};
            const std::vector<double> H_exact{0.75, 0.25, 0.25, 0.75}; // Exact linear interpolation
            const std::vector<std::array<double, 3>> u_src{{0.0, 0.0, 0.01}, {0.0, 0.0, 0.05}};
            const std::vector<std::array<double, 3>> f_dst{{0.0, 0.0, 12.0}, {0.0, 0.0, 8.0}};
            const auto mp_ok = lab::evaluate_interface_mapping(src_x, dst_x, H_exact, u_src, f_dst);
            CHECK(mp_ok.valid && mp_ok.row_sum_consistent && mp_ok.force_conserved && mp_ok.moment_conserved && mp_ok.virtual_work_conserved);

            // Deliberately flawed 50/50 weight mapping conserves total force (20 N) & constant shift but violates moment conservation (§43)
            const std::vector<double> H_wrong{0.5, 0.5, 0.5, 0.5};
            const auto mp_bad = lab::evaluate_interface_mapping(src_x, dst_x, H_wrong, u_src, f_dst);
            CHECK(mp_bad.valid && mp_bad.row_sum_consistent && mp_bad.force_conserved && !mp_bad.moment_conserved);
        }

        // (g) Radiation enclosure isothermal / open-patch honesty (§55-56, §79) & zero-current EM (§79)
        {
            const std::vector<std::array<float, 3>> bv{{0,0,0},{1,0,0},{1,1,0},{0,1,0},{0,0,1},{1,0,1},{1,1,1},{0,1,1}};
            const std::vector<std::uint32_t> bi{0,1,2,0,2,3, 4,6,5,4,7,6, 0,4,5,0,5,1, 1,5,6,1,6,2, 2,6,7,2,7,3, 3,7,4,3,4,0};
            const std::vector<int> bpids{0,0, 1,1, 2,2, 3,3, 4,4, 5,5};
            const auto rad_iso = lab::solve_s2s_radiation_enclosure_3d(bv, bi, bpids, 300.0, 300.0, 0.85, 120);
            CHECK(rad_iso.valid && rad_iso.radiosity_converged && rad_iso.enclosure_status == "CLOSED_ENCLOSURE_RECIPROCAL");
            CHECK(rad_iso.max_heat_flux_w_m2 < 1e-8);

            const std::vector<std::array<float, 3>> ov{{0,0,0},{1,0,0},{1,1,0},{0,1,0}, {0,0,1},{1,0,1},{0,1,1}};
            const std::vector<std::uint32_t> oi{0,1,2, 0,2,3, 0,4,5, 0,5,1};
            const std::vector<int> opids{0, 0, 1, 1};
            const auto rad_open = lab::solve_s2s_radiation_enclosure_3d(ov, oi, opids, 900.0, 300.0, 0.85, 80);
            CHECK(!rad_open.valid && rad_open.enclosure_status == "OPEN_OR_UNRESOLVED_ENCLOSURE" && rad_open.escaped_rays > 0);

            const auto em0 = lab::solve_3d_motor_em_losses(68.0, 0.0, 420.0);
            CHECK(em0.valid && em0.peak_b_tesla == 0.0 && em0.total_em_loss_w == 0.0);
        }
    }

    // 14. F7 Credibility, Failed-Coupling Rollback & GCI Safeguards (§13, §27)
    {
        // Very small but finite intervals must either execute or be rejected before allocation.
        {
            const auto huge = lab::solve_rc_series_transient(5., 1000., .001, 1., 1e-11, 0.);
            CHECK(!huge.valid && huge.times_s.empty());
            const auto short_rc = lab::solve_rc_series_transient(5., 1., 1e-15, 1e-15, 1e-15, 0.);
            CHECK(short_rc.valid && short_rc.final_time_s == 1e-15);
            CHECK(std::abs(short_rc.final_vc_v - 5. * (1. - std::exp(-1.))) < 1e-13);
            const auto fine_rc = lab::solve_rc_series_transient(1., 1., 1., 1e-17, 1e-17, 0.);
            CHECK(fine_rc.valid && std::abs(fine_rc.final_vc_v / 1e-17 - 1.) < 1e-12);
            CHECK(!lab::solve_rc_series_transient(1., 1e200, 1e200, 1., 1., 0.).valid);
            const auto weak = lab::integrate_lumped_thermal_body(200., 1e-22, 25., 25., 20., 10., "weak_sink");
            CHECK(weak.valid && std::abs(weak.delta_temp_c - 1.) < 1e-12);
            CHECK(!lab::integrate_lumped_thermal_body(200., 0., 25., 25., 1e308, 10., "overflow").valid);
            lab::ElectroThermalCouplingConfig c;
            c.macro_interval_h_s = 1e-11;
            const auto huge_et = lab::solve_dc_circuit_to_thermal_coupled(c);
            CHECK(!huge_et.valid && huge_et.accepted_intervals == 0);
            c.duration_s = 1e-13;
            c.macro_interval_h_s = 1e-13;
            const auto tiny = lab::solve_dc_circuit_to_thermal_coupled(c);
            CHECK(tiny.valid && tiny.final_time_s == c.duration_s && tiny.accepted_intervals == 1);
            c.duration_s = 1.0;
            c.macro_interval_h_s = 0.3;
            c.thermal_cond_to_amb_w_k = -1.;
            const auto refused = lab::solve_dc_circuit_to_thermal_coupled(c);
            CHECK(!refused.valid && refused.accepted_intervals == 0);
            c.thermal_cond_to_amb_w_k = 0.;
            c.use_finite_battery = true;
            c.battery_capacity_ah = 1e12;
            c.initial_soc_fraction = 5e-13;
            const auto remaining = lab::solve_dc_circuit_to_thermal_coupled(c);
            CHECK(remaining.valid && !remaining.aborted_early && remaining.final_time_s == 1.);
            CHECK(remaining.final_soc_fraction > 0. && remaining.accepted_intervals == 4);
            c.battery_capacity_ah = .01;
            c.initial_soc_fraction = .5;
            c.duration_s = 12.;
            c.macro_interval_h_s = 2.75;
            const auto full = lab::solve_dc_circuit_to_thermal_coupled(c);
            CHECK(full.valid && full.aborted_early && full.final_time_s == 9.);
            CHECK(std::abs(full.cumulative_heat_received_j - 180.) < 1e-11);
            for (int trial : {0, 2, 3}) {
                c.reject_trial_on_interval = trial;
                const auto retry = lab::solve_dc_circuit_to_thermal_coupled(c);
                CHECK(retry.valid && retry.rollbacks_executed == 1);
                CHECK(retry.accepted_times_s == full.accepted_times_s && retry.accepted_socs == full.accepted_socs);
                CHECK(retry.accepted_temps_k == full.accepted_temps_k);
                CHECK(retry.cumulative_elec_energy_j == full.cumulative_elec_energy_j);
            }
            lab::TwoBodyThermalConfig pair;
            pair.macro_interval_h_s = 1e-11;
            const auto over = lab::solve_two_body_thermal_coupling(pair);
            CHECK(!over.valid && !over.converged && over.accepted_times_s.empty());
            pair.macro_interval_h_s = 0.3;
            pair.duration_s = 1e-13;
            const auto small = lab::solve_two_body_thermal_coupling(pair);
            CHECK(small.valid && small.final_time_s == pair.duration_s && small.accepted_steps == 1);
            pair.duration_s = 1.;
            pair.cap_a_j_k = 1e308;
            CHECK(!lab::solve_two_body_thermal_coupling(pair).valid);
            pair.cap_a_j_k = 1.;
            pair.initial_temp_b_k = -1.;
            CHECK(!lab::solve_two_body_thermal_coupling(pair).valid);
        }

        // Failed implicit coupling interval restores last accepted physical state without advancing time (§13)
        {
            lab::TwoBodyThermalConfig ok_cfg;
            ok_cfg.cap_a_j_k = 100.0; ok_cfg.cap_b_j_k = 200.0;
            ok_cfg.initial_temp_a_k = 330.0; ok_cfg.initial_temp_b_k = 300.0;
            ok_cfg.conductance_w_k = 20.0; ok_cfg.duration_s = 1.0; ok_cfg.macro_interval_h_s = 0.5;
            ok_cfg.substeps_per_macro = 2; ok_cfg.implicit_coupling = true;
            ok_cfg.max_implicit_iters = 1; ok_cfg.tol_temp_k = 1e-12;
            const auto f_res = lab::solve_two_body_thermal_coupling(ok_cfg);
            CHECK(f_res.valid && !f_res.converged && f_res.terminated_early);
            CHECK(f_res.rejected_unconverged_intervals == 1 && f_res.accepted_steps == 0);
            CHECK(std::abs(f_res.final_time_s) < 1e-12);
            CHECK(std::abs(f_res.final_temp_a_k - 330.0) < 1e-12);
            CHECK(std::abs(f_res.final_temp_b_k - 300.0) < 1e-12);
            CHECK(f_res.accepted_times_s.size() == 1);

            // Explicit Jacobi mode completes without claiming iterative convergence
            ok_cfg.implicit_coupling = false;
            const auto e_res = lab::solve_two_body_thermal_coupling(ok_cfg);
            CHECK(e_res.valid && !e_res.converged);
        }
        // Synthetic quadratic GCI fixture (§27): phi(h) = 2 + 3*h^2 -> p=2, phi_ext=2, GCI~2.8625954%
        {
            const auto gf = lab::evaluate_spatial_gci_study("F7_GCI", 2.75, 2.1875, 2.046875, 2.0, 2.0, true, 2.0, 15.0);
            CHECK(gf.valid && gf.monotone_convergent && gf.solver_gci_valid);
            CHECK(std::abs(gf.observed_order_p - 2.0) < 1e-8);
            CHECK(std::abs(gf.extrapolated_value - 2.0) < 1e-8);
            CHECK(std::abs(gf.gci_fine_pct - 2.862595419847328) < 1e-7);

            const auto g_bad = lab::evaluate_spatial_gci_study("F7_Osc", 2.2, 1.9, 2.1, 2.0, 2.0);
            CHECK(!g_bad.solver_gci_valid && !g_bad.passed);
        }
    }

    return 0;
}
