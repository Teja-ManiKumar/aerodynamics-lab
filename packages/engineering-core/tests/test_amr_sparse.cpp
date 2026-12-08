#include "lab/hpc_compute_backend.hpp"
#include "lab/mesh_amr_prism.hpp"
#include "lab/units_and_sparse.hpp"
#include "lab/viscous_3d_cfd.hpp"

#include <cassert>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>
#include <stdexcept>
#include <type_traits>
#include <vector>

#define CHECK(cond) do { if (!(cond)) { std::fprintf(stderr, "CHECK FAILED: %s (line %d)\n", #cond, __LINE__); return 1; } } while (0)

int main() {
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
    return 0;
}
