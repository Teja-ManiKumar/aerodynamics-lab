#include "lab/units_and_sparse.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <numeric>

#ifdef _OPENMP
#include <omp.h>
#endif

namespace lab {
namespace {

double vec_dot(const std::vector<double> &a, const std::vector<double> &b) {
    const int n = static_cast<int>(a.size());
    double s = 0.0;
    // Sequential reduction preserves exact bitwise determinism across Krylov iterations.
    for (int i = 0; i < n; ++i) {
        s += a[i] * b[i];
    }
    return s;
}

double vec_norm2(const std::vector<double> &a) {
    return std::sqrt(std::max(0.0, vec_dot(a, a)));
}

struct CoarseLevel {
    int nc = 0;
    CsrMatrix ac;
    std::vector<double> ac_diag;
};

CoarseLevel build_pair_amg_coarse(const CsrMatrix &a) {
    CoarseLevel lvl;
    const int n = a.n;
    lvl.nc = (n + 1) / 2;
    std::map<std::pair<int, int>, double> accum;
    for (int i = 0; i < n; ++i) {
        const int ci = i / 2;
        for (int idx = a.row_ptr[i]; idx < a.row_ptr[i + 1]; ++idx) {
            const int j = a.col_ind[idx];
            const int cj = j / 2;
            accum[{ci, cj}] += a.values[idx];
        }
    }
    std::vector<int> r, c;
    std::vector<double> v;
    r.reserve(accum.size());
    c.reserve(accum.size());
    v.reserve(accum.size());
    for (const auto &kv : accum) {
        if (std::abs(kv.second) > 0.0) {
            r.push_back(kv.first.first);
            c.push_back(kv.first.second);
            v.push_back(kv.second);
        }
    }
    lvl.ac.build_from_triplets(lvl.nc, r, c, v);
    lvl.ac_diag = lvl.ac.diagonal();
    return lvl;
}

void amg_vcycle(const CsrMatrix &a, const std::vector<double> &inv_d, const CoarseLevel &coarse,
                const std::vector<double> &rhs, std::vector<double> &z) {
    const int n = a.n;
    z.assign(n, 0.0);
    std::vector<double> az(n, 0.0);
    constexpr double omega = 0.67;

    // Pre-smooth (2 symmetric Jacobi sweeps)
    for (int s = 0; s < 2; ++s) {
        a.matvec(z, az);
        for (int i = 0; i < n; ++i) {
            z[i] += omega * inv_d[i] * (rhs[i] - az[i]);
        }
    }

    // Restrict residual to coarse space
    a.matvec(z, az);
    std::vector<double> rc(coarse.nc, 0.0);
    for (int i = 0; i < n; ++i) {
        rc[i / 2] += (rhs[i] - az[i]);
    }

    // Coarse solve via Preconditioned Conjugate Gradient on coarse level (SPD Galerkin operator)
    std::vector<double> xc(coarse.nc, 0.0), r_c = rc, z_c(coarse.nc, 0.0), p_c(coarse.nc, 0.0), ap_c(coarse.nc, 0.0);
    auto inv_dc = [&](int idx) {
        return (std::abs(coarse.ac_diag[idx]) > 1e-18) ? (1.0 / coarse.ac_diag[idx]) : 1.0;
    };
    for (int i = 0; i < coarse.nc; ++i) z_c[i] = inv_dc(i) * r_c[i];
    p_c = z_c;
    double rz_c = vec_dot(r_c, z_c);
    const int coarse_iters = std::min(coarse.nc + 8, 64);
    for (int k = 0; k < coarse_iters && std::abs(rz_c) > 1e-30; ++k) {
        coarse.ac.matvec(p_c, ap_c);
        const double pap_c = vec_dot(p_c, ap_c);
        if (std::abs(pap_c) < 1e-28) break;
        const double a_c = rz_c / pap_c;
        for (int i = 0; i < coarse.nc; ++i) {
            xc[i] += a_c * p_c[i];
            r_c[i] -= a_c * ap_c[i];
            z_c[i] = inv_dc(i) * r_c[i];
        }
        const double rz_next_c = vec_dot(r_c, z_c);
        const double b_c = rz_next_c / rz_c;
        for (int i = 0; i < coarse.nc; ++i) p_c[i] = z_c[i] + b_c * p_c[i];
        rz_c = rz_next_c;
    }

    // Prolongate correction
    for (int i = 0; i < n; ++i) {
        z[i] += xc[i / 2];
    }

    // Post-smooth (2 symmetric Jacobi sweeps)
    for (int s = 0; s < 2; ++s) {
        a.matvec(z, az);
        for (int i = 0; i < n; ++i) {
            z[i] += omega * inv_d[i] * (rhs[i] - az[i]);
        }
    }
}

} // namespace

void CsrMatrix::set_identity(int size) {
    n = std::max(0, size);
    row_ptr.resize(n + 1);
    col_ind.resize(n);
    values.assign(n, 1.0);
    for (int i = 0; i < n; ++i) {
        row_ptr[i] = i;
        col_ind[i] = i;
    }
    row_ptr[n] = n;
}

void CsrMatrix::build_from_triplets(int size, const std::vector<int> &rows, const std::vector<int> &cols,
                                    const std::vector<double> &vals) {
    n = std::max(0, size);
    std::vector<std::map<int, double>> row_maps(n);
    const std::size_t m = std::min({rows.size(), cols.size(), vals.size()});
    for (std::size_t k = 0; k < m; ++k) {
        const int r = rows[k], c = cols[k];
        if (r >= 0 && r < n && c >= 0 && c < n) {
            row_maps[r][c] += vals[k];
        }
    }
    row_ptr.assign(n + 1, 0);
    col_ind.clear();
    values.clear();
    for (int r = 0; r < n; ++r) {
        for (const auto &kv : row_maps[r]) {
            col_ind.push_back(kv.first);
            values.push_back(kv.second);
        }
        row_ptr[r + 1] = static_cast<int>(col_ind.size());
    }
}

void CsrMatrix::matvec(const std::vector<double> &x, std::vector<double> &y) const {
    y.assign(n, 0.0);
#ifdef _OPENMP
#pragma omp parallel for schedule(static) if (n >= 8192)
#endif
    for (int r = 0; r < n; ++r) {
        double sum = 0.0;
        for (int idx = row_ptr[r]; idx < row_ptr[r + 1]; ++idx) {
            sum += values[idx] * x[col_ind[idx]];
        }
        y[r] = sum;
    }
}

std::vector<double> CsrMatrix::diagonal() const {
    std::vector<double> d(n, 0.0);
    for (int r = 0; r < n; ++r) {
        for (int idx = row_ptr[r]; idx < row_ptr[r + 1]; ++idx) {
            if (col_ind[idx] == r) {
                d[r] = values[idx];
                break;
            }
        }
    }
    return d;
}

SparseSolveReport solve_cg_amg(
    const CsrMatrix &a,
    const std::vector<double> &b,
    std::vector<double> &x,
    int max_iters,
    double rel_tol) {
    SparseSolveReport rep;
#ifdef _OPENMP
    rep.omp_threads_used = omp_get_max_threads();
#endif
    const int n = a.n;
    if (n <= 0 || static_cast<int>(b.size()) != n) {
        rep.termination_reason = "invalid_input";
        return rep;
    }
    for (double bi : b) {
        if (!std::isfinite(bi)) {
            rep.nonfinite_detected = true;
            rep.termination_reason = "nonfinite_input";
            return rep;
        }
    }
    for (double av : a.values) {
        if (!std::isfinite(av)) {
            rep.nonfinite_detected = true;
            rep.termination_reason = "nonfinite_matrix";
            return rep;
        }
    }
    if (static_cast<int>(x.size()) != n) {
        x.assign(n, 0.0);
    }

    const std::vector<double> diag = a.diagonal();
    std::vector<double> inv_d(n, 1.0);
    for (int i = 0; i < n; ++i) {
        inv_d[i] = (std::abs(diag[i]) > 1e-18) ? (1.0 / diag[i]) : 1.0;
    }
    const CoarseLevel coarse = build_pair_amg_coarse(a);

    std::vector<double> ax(n, 0.0), r(n, 0.0), z(n, 0.0), p(n, 0.0), ap(n, 0.0);
    a.matvec(x, ax);
    for (int i = 0; i < n; ++i) r[i] = b[i] - ax[i];

    const double b_norm = std::max(1e-18, vec_norm2(b));
    rep.initial_residual = vec_norm2(r);
    rep.final_residual = rep.initial_residual;
    rep.relative_residual = rep.final_residual / b_norm;
    if (!std::isfinite(rep.relative_residual)) {
        rep.nonfinite_detected = true;
        rep.termination_reason = "nonfinite_initial_residual";
        return rep;
    }
    if (rep.relative_residual <= rel_tol) {
        rep.converged = true;
        rep.termination_reason = "converged";
        return rep;
    }

    amg_vcycle(a, inv_d, coarse, r, z);
    p = z;
    double rz = vec_dot(r, z);
    rep.termination_reason = "iteration_limit";

    for (int it = 1; it <= max_iters; ++it) {
        a.matvec(p, ap);
        const double pap = vec_dot(p, ap);
        if (!std::isfinite(pap) || !std::isfinite(rz)) {
            rep.nonfinite_detected = true;
            rep.termination_reason = "nonfinite_abort";
            break;
        }
        if (pap <= 1e-24) {
            rep.termination_reason = (pap < 0.0) ? "indefinite_operator_abort" : "stagnated_breakdown";
            break;
        }
        const double alpha = rz / pap;
        for (int i = 0; i < n; ++i) {
            x[i] += alpha * p[i];
            r[i] -= alpha * ap[i];
        }
        rep.iterations = it;
        rep.final_residual = vec_norm2(r);
        rep.relative_residual = rep.final_residual / b_norm;
        if (!std::isfinite(rep.relative_residual)) {
            rep.nonfinite_detected = true;
            rep.termination_reason = "nonfinite_abort";
            break;
        }
        if (rep.relative_residual <= rel_tol) {
            rep.converged = true;
            rep.termination_reason = "converged";
            break;
        }
        amg_vcycle(a, inv_d, coarse, r, z);
        const double rz_next = vec_dot(r, z);
        if (!std::isfinite(rz_next)) {
            rep.nonfinite_detected = true;
            rep.termination_reason = "nonfinite_abort";
            break;
        }
        if (std::abs(rz) < 1e-28) {
            rep.termination_reason = "stagnated_breakdown";
            break;
        }
        const double beta = rz_next / rz;
        for (int i = 0; i < n; ++i) {
            p[i] = z[i] + beta * p[i];
        }
        rz = rz_next;
    }
    return rep;
}

SparseSolveReport solve_bicgstab(
    const CsrMatrix &a,
    const std::vector<double> &b,
    std::vector<double> &x,
    int max_iters,
    double rel_tol) {
    SparseSolveReport rep;
#ifdef _OPENMP
    rep.omp_threads_used = omp_get_max_threads();
#endif
    const int n = a.n;
    if (n <= 0 || static_cast<int>(b.size()) != n) {
        rep.termination_reason = "invalid_input";
        return rep;
    }
    for (double bi : b) {
        if (!std::isfinite(bi)) {
            rep.nonfinite_detected = true;
            rep.termination_reason = "nonfinite_input";
            return rep;
        }
    }
    for (double av : a.values) {
        if (!std::isfinite(av)) {
            rep.nonfinite_detected = true;
            rep.termination_reason = "nonfinite_matrix";
            return rep;
        }
    }
    if (static_cast<int>(x.size()) != n) {
        x.assign(n, 0.0);
    }

    const std::vector<double> diag = a.diagonal();
    std::vector<double> inv_d(n, 1.0);
    for (int i = 0; i < n; ++i) {
        inv_d[i] = (std::abs(diag[i]) > 1e-18) ? (1.0 / diag[i]) : 1.0;
    }

    std::vector<double> ax(n, 0.0), r(n, 0.0), rhat(n, 0.0);
    a.matvec(x, ax);
    for (int i = 0; i < n; ++i) r[i] = b[i] - ax[i];
    rhat = r;

    const double b_norm = std::max(1e-18, vec_norm2(b));
    rep.initial_residual = vec_norm2(r);
    rep.final_residual = rep.initial_residual;
    rep.relative_residual = rep.final_residual / b_norm;
    if (!std::isfinite(rep.relative_residual)) {
        rep.nonfinite_detected = true;
        rep.termination_reason = "nonfinite_initial_residual";
        return rep;
    }
    if (rep.relative_residual <= rel_tol) {
        rep.converged = true;
        rep.termination_reason = "converged";
        return rep;
    }

    std::vector<double> p(n, 0.0), phat(n, 0.0), v(n, 0.0), s(n, 0.0), shat(n, 0.0), t(n, 0.0);
    double rho = 1.0, alpha = 1.0, omega = 1.0;
    rep.termination_reason = "iteration_limit";

    for (int it = 1; it <= max_iters; ++it) {
        const double rho_next = vec_dot(rhat, r);
        if (!std::isfinite(rho_next)) {
            rep.nonfinite_detected = true;
            rep.termination_reason = "nonfinite_abort";
            break;
        }
        if (std::abs(rho_next) < 1e-28) {
            rep.termination_reason = "stagnated_breakdown";
            break;
        }
        if (it == 1) {
            p = r;
        } else {
            const double beta = (rho_next / rho) * (alpha / std::max(1e-28, std::abs(omega)) * (omega >= 0.0 ? 1.0 : -1.0));
            for (int i = 0; i < n; ++i) {
                p[i] = r[i] + beta * (p[i] - omega * v[i]);
            }
        }
        rho = rho_next;
        for (int i = 0; i < n; ++i) phat[i] = inv_d[i] * p[i];
        a.matvec(phat, v);
        const double rhat_v = vec_dot(rhat, v);
        if (!std::isfinite(rhat_v)) {
            rep.nonfinite_detected = true;
            rep.termination_reason = "nonfinite_abort";
            break;
        }
        if (std::abs(rhat_v) < 1e-28) {
            rep.termination_reason = "stagnated_breakdown";
            break;
        }
        alpha = rho / rhat_v;
        for (int i = 0; i < n; ++i) s[i] = r[i] - alpha * v[i];
        const double s_norm = vec_norm2(s);
        if (!std::isfinite(s_norm)) {
            rep.nonfinite_detected = true;
            rep.termination_reason = "nonfinite_abort";
            break;
        }
        if (s_norm / b_norm <= rel_tol) {
            for (int i = 0; i < n; ++i) x[i] += alpha * phat[i];
            rep.iterations = it;
            rep.final_residual = s_norm;
            rep.relative_residual = rep.final_residual / b_norm;
            rep.converged = true;
            rep.termination_reason = "converged";
            break;
        }
        for (int i = 0; i < n; ++i) shat[i] = inv_d[i] * s[i];
        a.matvec(shat, t);
        const double tt = vec_dot(t, t);
        if (!std::isfinite(tt)) {
            rep.nonfinite_detected = true;
            rep.termination_reason = "nonfinite_abort";
            break;
        }
        if (tt < 1e-28) {
            rep.termination_reason = "stagnated_breakdown";
            break;
        }
        omega = vec_dot(t, s) / tt;
        for (int i = 0; i < n; ++i) {
            x[i] += alpha * phat[i] + omega * shat[i];
            r[i] = s[i] - omega * t[i];
        }
        rep.iterations = it;
        rep.final_residual = vec_norm2(r);
        rep.relative_residual = rep.final_residual / b_norm;
        if (!std::isfinite(rep.relative_residual)) {
            rep.nonfinite_detected = true;
            rep.termination_reason = "nonfinite_abort";
            break;
        }
        if (rep.relative_residual <= rel_tol) {
            rep.converged = true;
            rep.termination_reason = "converged";
            break;
        }
        if (std::abs(omega) < 1e-28) {
            rep.termination_reason = "stagnated_breakdown";
            break;
        }
    }
    return rep;
}

} // namespace lab
