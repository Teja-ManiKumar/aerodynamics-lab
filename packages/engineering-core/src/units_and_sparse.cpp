#include "lab/units_and_sparse.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

#ifdef _OPENMP
#include <omp.h>
#endif

namespace lab {
namespace {

struct ScaledDot {
    bool nonfinite = false;
    double mant = 0.0;
    int exp2 = 0;
};

ScaledDot vec_dot_scaled(const std::vector<double> &a, const std::vector<double> &b) {
    ScaledDot out;
    const std::size_t n = a.size();
    double max_a = 0.0;
    double max_b = 0.0;
    for (std::size_t i = 0; i < n; ++i) {
        if (!std::isfinite(a[i]) || !std::isfinite(b[i])) {
            out.nonfinite = true;
            out.mant = std::numeric_limits<double>::quiet_NaN();
            return out;
        }
        max_a = std::max(max_a, std::abs(a[i]));
        max_b = std::max(max_b, std::abs(b[i]));
    }
    if (max_a == 0.0 || max_b == 0.0) {
        return out;
    }
    int ea = 0, eb = 0;
    std::frexp(max_a, &ea);
    std::frexp(max_b, &eb);
    double sum = 0.0;
    for (std::size_t i = 0; i < n; ++i) {
        const double sa = std::ldexp(a[i], -ea);
        const double sb = std::ldexp(b[i], -eb);
        sum += sa * sb;
    }
    if (!std::isfinite(sum)) {
        out.nonfinite = true;
        out.mant = std::numeric_limits<double>::quiet_NaN();
        return out;
    }
    out.mant = sum;
    out.exp2 = ea + eb;
    return out;
}

bool scaled_ratio(const ScaledDot &num, const ScaledDot &den, double &out_val) {
    if (num.nonfinite || den.nonfinite || den.mant == 0.0) {
        return false;
    }
    if (num.mant == 0.0) {
        out_val = 0.0;
        return true;
    }
    const double q = num.mant / den.mant;
    const int exp_diff = num.exp2 - den.exp2;
    const double val = std::ldexp(q, exp_diff);
    if (!std::isfinite(val)) {
        return false;
    }
    out_val = val;
    return true;
}

double scaled_cosine_magnitude(const std::vector<double> &a, const std::vector<double> &b, const ScaledDot &dot_ab) {
    if (dot_ab.nonfinite) return std::numeric_limits<double>::quiet_NaN();
    if (dot_ab.mant == 0.0) return 0.0;
    const ScaledDot dot_aa = vec_dot_scaled(a, a);
    const ScaledDot dot_bb = vec_dot_scaled(b, b);
    if (dot_aa.nonfinite || dot_bb.nonfinite || dot_aa.mant <= 0.0 || dot_bb.mant <= 0.0) {
        return 0.0;
    }
    // Compare mantissas & integer exponents cleanly to avoid overflow/underflow at any floating-point scale.
    double m_a = dot_aa.mant;
    int e_a = dot_aa.exp2;
    if ((e_a & 1) != 0) {
        m_a *= 2.0;
        e_a -= 1;
    }
    double m_b = dot_bb.mant;
    int e_b = dot_bb.exp2;
    if ((e_b & 1) != 0) {
        m_b *= 2.0;
        e_b -= 1;
    }
    const double den_mant = std::sqrt(m_a) * std::sqrt(m_b);
    const int den_exp = (e_a / 2) + (e_b / 2);
    if (!(den_mant > 0.0) || !std::isfinite(den_mant)) {
        return 0.0;
    }
    const double cos_val = std::ldexp(std::abs(dot_ab.mant) / den_mant, dot_ab.exp2 - den_exp);
    return std::isfinite(cos_val) ? std::min(1.0, cos_val) : 0.0;
}

double lookup_csr_entry(const CsrMatrix &a, int row, int col) {
    for (int idx = a.row_ptr[row]; idx < a.row_ptr[row + 1]; ++idx) {
        if (a.col_ind[idx] == col) {
            return a.values[idx];
        }
    }
    return 0.0;
}

bool check_csr_symmetry_rel(const CsrMatrix &a, double rel_tol, double *out_rel_err) {
    if (!a.validate()) return false;
    const int n = a.n;
    double scale = 0.0;
    for (double v : a.values) {
        scale = std::max(scale, std::abs(v));
    }
    if (scale == 0.0) {
        if (out_rel_err) *out_rel_err = 0.0;
        return true;
    }
    double max_asym = 0.0;
    for (int i = 0; i < n; ++i) {
        for (int idx = a.row_ptr[i]; idx < a.row_ptr[i + 1]; ++idx) {
            const int j = a.col_ind[idx];
            if (i == j) continue;
            const double aij = a.values[idx];
            const double aji = lookup_csr_entry(a, j, i);
            max_asym = std::max(max_asym, std::abs(aij - aji));
        }
    }
    const double rel_err = max_asym / scale;
    if (out_rel_err) *out_rel_err = rel_err;
    return std::isfinite(rel_err) && rel_err <= rel_tol;
}

// Symmetric LDL^T factorization for small coarsest Galerkin matrices (nc <= 32).
bool factor_dense_spd_ldlt(
    int n,
    const std::vector<double> &dense_a,
    std::vector<double> &L_out,
    std::vector<double> &D_out) {
    if (n <= 0 || static_cast<int>(dense_a.size()) != n * n) return false;
    for (int i = 0; i < n; ++i) {
        const double dii = dense_a[static_cast<std::size_t>(i) * n + i];
        if (!std::isfinite(dii) || dii <= 0.0) return false;
    }
    L_out.assign(static_cast<std::size_t>(n) * n, 0.0);
    D_out.assign(n, 0.0);

    for (int i = 0; i < n; ++i) {
        L_out[static_cast<std::size_t>(i) * n + i] = 1.0;
        for (int j = 0; j < i; ++j) {
            double s = dense_a[static_cast<std::size_t>(i) * n + j];
            for (int k = 0; k < j; ++k) {
                s -= L_out[static_cast<std::size_t>(i) * n + k] *
                     L_out[static_cast<std::size_t>(j) * n + k] * D_out[k];
            }
            const double lij = s / D_out[j];
            if (!std::isfinite(lij)) return false;
            L_out[static_cast<std::size_t>(i) * n + j] = lij;
        }
        const double row_diag = dense_a[static_cast<std::size_t>(i) * n + i];
        double d_val = row_diag;
        for (int k = 0; k < i; ++k) {
            const double lik = L_out[static_cast<std::size_t>(i) * n + k];
            d_val -= lik * lik * D_out[k];
        }
        if (!std::isfinite(d_val) || d_val <= 1e-14 * row_diag) {
            return false;
        }
        D_out[i] = d_val;
    }
    return true;
}

bool solve_dense_spd_ldlt(
    int n,
    const std::vector<double> &L,
    const std::vector<double> &D,
    const std::vector<double> &rhs,
    std::vector<double> &x_out) {
    x_out = rhs;
    for (int i = 0; i < n; ++i) {
        double s = x_out[i];
        for (int k = 0; k < i; ++k) {
            s -= L[static_cast<std::size_t>(i) * n + k] * x_out[k];
        }
        x_out[i] = s;
    }
    for (int i = 0; i < n; ++i) {
        x_out[i] /= D[i];
        if (!std::isfinite(x_out[i])) return false;
    }
    for (int i = n - 1; i >= 0; --i) {
        double s = x_out[i];
        for (int k = i + 1; k < n; ++k) {
            s -= L[static_cast<std::size_t>(k) * n + i] * x_out[k];
        }
        x_out[i] = s;
        if (!std::isfinite(x_out[i])) return false;
    }
    return true;
}

struct MgLevel {
    int n = 0;
    CsrMatrix a;
    std::vector<double> inv_d;
    double omega = 0.5;
    bool is_coarsest = false;
    std::vector<double> coarse_L;
    std::vector<double> coarse_D;
};

struct SpdMgHierarchy {
    bool valid = false;
    bool indefinite_detected = false;
    bool jacobi_only = false;
    std::string error_reason;
    std::vector<MgLevel> levels;
};

bool build_pair_amg_coarse(const CsrMatrix &a, CsrMatrix &ac_out, std::string *err_out) {
    const int n = a.n;
    const int nc = (n + 1) / 2;
    std::map<std::pair<int, int>, double> accum;
    for (int i = 0; i < n; ++i) {
        const int ci = i / 2;
        for (int idx = a.row_ptr[i]; idx < a.row_ptr[i + 1]; ++idx) {
            const int j = a.col_ind[idx];
            const int cj = j / 2;
            const double val = accum[{ci, cj}] + a.values[idx];
            if (!std::isfinite(val)) {
                if (err_out) *err_out = "coarse_galerkin_overflow";
                return false;
            }
            accum[{ci, cj}] = val;
        }
    }
    std::vector<int> r, c;
    std::vector<double> v;
    r.reserve(accum.size());
    c.reserve(accum.size());
    v.reserve(accum.size());
    for (const auto &kv : accum) {
        if (kv.second != 0.0 || kv.first.first == kv.first.second) {
            r.push_back(kv.first.first);
            c.push_back(kv.first.second);
            v.push_back(kv.second);
        }
    }
    return ac_out.build_from_triplets_checked(nc, r, c, v, err_out);
}

double compute_safe_jacobi_omega(const CsrMatrix &a, const std::vector<double> &diag) {
    // By Gershgorin's circle theorem, lambda_max(D^-1 A) <= max_i sum_j |A_ij| / D_ii.
    // Any omega with 0 < omega < 2 / max_ratio guarantees 0 < omega D^-1 < 2 A^-1,
    // making S = (I - omega D^-1 A)^2 symmetric and A-contractive (2*omega - omega^2*mu > 0).
    double max_ratio = 1.0;
    for (int i = 0; i < a.n; ++i) {
        double row_abs = 0.0;
        for (int idx = a.row_ptr[i]; idx < a.row_ptr[i + 1]; ++idx) {
            row_abs += std::abs(a.values[idx]);
        }
        const double ratio = row_abs / diag[i];
        if (std::isfinite(ratio)) {
            max_ratio = std::max(max_ratio, ratio);
        }
    }
    return std::min(0.67, 1.85 / std::max(1.0, max_ratio));
}

SpdMgHierarchy build_spd_mg_hierarchy(const CsrMatrix &a) {
    SpdMgHierarchy h;
    const int n0 = a.n;
    if (n0 <= 16) {
        const auto diag = a.diagonal();
        MgLevel lvl;
        lvl.n = n0;
        lvl.inv_d.assign(n0, 1.0);
        for (int i = 0; i < n0; ++i) {
            if (!std::isfinite(diag[i]) || diag[i] <= 0.0 || !std::isfinite(1.0 / diag[i])) {
                h.error_reason = "nonpositive_diagonal_abort";
                return h;
            }
            lvl.inv_d[i] = 1.0 / diag[i];
        }
        // Global Sylvester/LDL^T certification on compact operators ensures positive-diagonal indefinite
        // systems (e.g. [[2,5],[5,2]]) cannot falsely pass even along a positive eigenvector RHS.
        std::vector<double> dense_a(static_cast<std::size_t>(n0) * n0, 0.0), l_chk, d_chk;
        for (int r = 0; r < n0; ++r) {
            for (int idx = a.row_ptr[r]; idx < a.row_ptr[r + 1]; ++idx) {
                dense_a[static_cast<std::size_t>(r) * n0 + a.col_ind[idx]] = a.values[idx];
            }
        }
        if (!factor_dense_spd_ldlt(n0, dense_a, l_chk, d_chk)) {
            h.indefinite_detected = true;
            h.error_reason = "indefinite_operator_abort";
            return h;
        }
        lvl.is_coarsest = true;
        h.levels.push_back(std::move(lvl));
        h.jacobi_only = true;
        h.valid = true;
        return h;
    }

    // Build multilevel pair-aggregation Galerkin hierarchy down to nc <= 32,
    // enforcing at least one coarse level so multi-grid preconditioning is exercised cleanly.
    CsrMatrix cur = a;
    for (int depth = 0; depth < 16; ++depth) {
        const auto diag = cur.diagonal();
        MgLevel lvl;
        lvl.n = cur.n;
        lvl.a = cur;
        lvl.inv_d.assign(cur.n, 1.0);
        for (int i = 0; i < cur.n; ++i) {
            if (!std::isfinite(diag[i]) || diag[i] <= 0.0 || !std::isfinite(1.0 / diag[i])) {
                h.error_reason = (depth == 0) ? "nonpositive_diagonal_abort" : "indefinite_operator_abort";
                h.indefinite_detected = (depth > 0);
                return h;
            }
            lvl.inv_d[i] = 1.0 / diag[i];
        }
        lvl.omega = compute_safe_jacobi_omega(cur, diag);

        const bool stop_coarsen = (depth >= 1 && cur.n <= 32) || cur.n <= 2 || depth == 15;
        if (stop_coarsen) {
            std::vector<double> dense_ac(static_cast<std::size_t>(cur.n) * cur.n, 0.0);
            for (int r = 0; r < cur.n; ++r) {
                for (int idx = cur.row_ptr[r]; idx < cur.row_ptr[r + 1]; ++idx) {
                    dense_ac[static_cast<std::size_t>(r) * cur.n + cur.col_ind[idx]] = cur.values[idx];
                }
            }
            if (!factor_dense_spd_ldlt(cur.n, dense_ac, lvl.coarse_L, lvl.coarse_D)) {
                h.indefinite_detected = true;
                h.error_reason = "indefinite_operator_abort";
                return h;
            }
            lvl.is_coarsest = true;
            h.levels.push_back(std::move(lvl));
            h.valid = true;
            return h;
        }

        h.levels.push_back(std::move(lvl));
        CsrMatrix next_a;
        std::string c_err;
        if (!build_pair_amg_coarse(cur, next_a, &c_err)) {
            h.error_reason = c_err.empty() ? "coarse_assembly_failed" : c_err;
            return h;
        }
        cur = std::move(next_a);
    }
    h.valid = true;
    return h;
}

bool apply_mg_level(const SpdMgHierarchy &h, std::size_t depth, const std::vector<double> &rhs, std::vector<double> &z) {
    const MgLevel &lvl = h.levels[depth];
    const int n = lvl.n;
    if (h.jacobi_only) {
        z.resize(n);
        for (int i = 0; i < n; ++i) z[i] = lvl.inv_d[i] * rhs[i];
        return true;
    }
    if (lvl.is_coarsest) {
        return solve_dense_spd_ldlt(n, lvl.coarse_L, lvl.coarse_D, rhs, z);
    }

    z.assign(n, 0.0);
    std::vector<double> az(n, 0.0);
    // Symmetric pre-smoothing: 2 fixed weighted Jacobi sweeps with Gershgorin-safe omega.
    for (int s = 0; s < 2; ++s) {
        if (s == 0) {
            for (int i = 0; i < n; ++i) z[i] = lvl.omega * lvl.inv_d[i] * rhs[i];
        } else {
            lvl.a.matvec(z, az);
            for (int i = 0; i < n; ++i) {
                z[i] += lvl.omega * lvl.inv_d[i] * (rhs[i] - az[i]);
            }
        }
    }

    // Restrict residual rc = P^T (rhs - A z)
    lvl.a.matvec(z, az);
    const int nc = h.levels[depth + 1].n;
    std::vector<double> rc(nc, 0.0);
    for (int i = 0; i < n; ++i) {
        rc[i / 2] += (rhs[i] - az[i]);
    }

    // Fixed linear SPD coarse solve (recursive V-cycle terminating in exact coarsest LDL^T)
    std::vector<double> xc;
    if (!apply_mg_level(h, depth + 1, rc, xc)) {
        return false;
    }

    // Prolongate z += P xc
    for (int i = 0; i < n; ++i) {
        z[i] += xc[i / 2];
    }

    // Symmetric post-smoothing: 2 identical fixed weighted Jacobi sweeps preserve overall V-cycle symmetry.
    for (int s = 0; s < 2; ++s) {
        lvl.a.matvec(z, az);
        for (int i = 0; i < n; ++i) {
            z[i] += lvl.omega * lvl.inv_d[i] * (rhs[i] - az[i]);
        }
    }
    for (double zi : z) {
        if (!std::isfinite(zi)) return false;
    }
    return true;
}

} // namespace

double vector_norm2(const std::vector<double> &v) {
    if (v.empty()) return 0.0;
    bool has_inf = false;
    double max_abs = 0.0;
    for (double x : v) {
        if (std::isnan(x)) {
            return std::numeric_limits<double>::quiet_NaN();
        }
        if (std::isinf(x)) {
            has_inf = true;
            continue;
        }
        max_abs = std::max(max_abs, std::abs(x));
    }
    if (has_inf) {
        return std::numeric_limits<double>::infinity();
    }
    if (max_abs == 0.0) {
        return 0.0;
    }
    double sumsq = 0.0;
    for (double x : v) {
        const double s = x / max_abs;
        sumsq += s * s;
    }
    return max_abs * std::sqrt(sumsq);
}

double vector_norm_inf(const std::vector<double> &v) {
    if (v.empty()) return 0.0;
    bool has_inf = false;
    double max_abs = 0.0;
    for (double x : v) {
        if (std::isnan(x)) {
            return std::numeric_limits<double>::quiet_NaN();
        }
        if (std::isinf(x)) {
            has_inf = true;
            continue;
        }
        max_abs = std::max(max_abs, std::abs(x));
    }
    return has_inf ? std::numeric_limits<double>::infinity() : max_abs;
}

double matrix_norm_inf(const CsrMatrix &a) {
    if (!a.validate()) return std::numeric_limits<double>::quiet_NaN();
    double max_row = 0.0;
    for (int r = 0; r < a.n; ++r) {
        double row_sum = 0.0;
        for (int idx = a.row_ptr[r]; idx < a.row_ptr[r + 1]; ++idx) {
            row_sum += std::abs(a.values[idx]);
        }
        if (std::isnan(row_sum)) return std::numeric_limits<double>::quiet_NaN();
        max_row = std::max(max_row, row_sum);
    }
    return max_row;
}

bool compute_linear_residual(
    const CsrMatrix &a,
    const std::vector<double> &x,
    const std::vector<double> &b,
    std::vector<double> &r_out,
    std::string *error_out) {
    std::string err;
    if (!a.validate(&err)) {
        if (error_out) *error_out = err;
        return false;
    }
    if (a.n <= 0 || static_cast<int>(x.size()) != a.n || static_cast<int>(b.size()) != a.n) {
        if (error_out) *error_out = "dimension_mismatch";
        return false;
    }
    if (&r_out == &x || &r_out == &b) {
        if (error_out) *error_out = "aliasing_unsupported";
        return false;
    }
    for (int i = 0; i < a.n; ++i) {
        if (!std::isfinite(x[i]) || !std::isfinite(b[i])) {
            if (error_out) *error_out = "nonfinite_vector_entry";
            return false;
        }
    }
    std::vector<double> ax;
    if (!a.matvec_checked(x, ax, &err)) {
        if (error_out) *error_out = err;
        return false;
    }
    r_out.resize(a.n);
    for (int i = 0; i < a.n; ++i) {
        r_out[i] = b[i] - ax[i];
        if (!std::isfinite(r_out[i])) {
            if (error_out) *error_out = "nonfinite_residual";
            return false;
        }
    }
    return true;
}

double normwise_backward_error_inf(
    const CsrMatrix &a,
    const std::vector<double> &x,
    const std::vector<double> &b) {
    std::vector<double> r;
    if (!compute_linear_residual(a, x, b, r)) {
        return std::numeric_limits<double>::quiet_NaN();
    }
    const double r_inf = vector_norm_inf(r);
    const double a_inf = matrix_norm_inf(a);
    const double x_inf = vector_norm_inf(x);
    const double b_inf = vector_norm_inf(b);
    if (!std::isfinite(r_inf) || !std::isfinite(a_inf) || !std::isfinite(x_inf) || !std::isfinite(b_inf)) {
        return std::numeric_limits<double>::quiet_NaN();
    }
    if (a_inf > 0.0 && x_inf > 0.0) {
        int ea = 0, ex = 0;
        std::frexp(a_inf, &ea);
        std::frexp(x_inf, &ex);
        if (ea + ex > 1020) {
            // Compute eta via power-of-2 scaling so A_inf * x_inf never overflows DBL_MAX unnecessarily.
            const double num_s = std::ldexp(r_inf, -ea - ex);
            const double den_s = std::ldexp(a_inf, -ea) * std::ldexp(x_inf, -ex) + std::ldexp(b_inf, -ea - ex);
            if (den_s == 0.0) return (num_s == 0.0) ? 0.0 : std::numeric_limits<double>::infinity();
            return num_s / den_s;
        }
    }
    const double denom = a_inf * x_inf + b_inf;
    if (denom == 0.0) {
        return (r_inf == 0.0) ? 0.0 : std::numeric_limits<double>::infinity();
    }
    return r_inf / denom;
}

bool solve_dense_linear_checked(
    int n,
    std::vector<double> a,
    std::vector<double> b,
    std::vector<double> &x_out,
    double *out_rel_res,
    std::string *error_out) {
    if (n <= 0 || static_cast<int>(a.size()) != n * n || static_cast<int>(b.size()) != n) {
        if (error_out) *error_out = "invalid_dense_dimensions";
        return false;
    }
    for (double av : a) {
        if (!std::isfinite(av)) {
            if (error_out) *error_out = "nonfinite_dense_matrix";
            return false;
        }
    }
    for (double bv : b) {
        if (!std::isfinite(bv)) {
            if (error_out) *error_out = "nonfinite_dense_rhs";
            return false;
        }
    }

    const std::vector<double> a_orig = a;
    const std::vector<double> b_orig = b;
    std::vector<double> row_scale(n, 0.0);
    for (int r = 0; r < n; ++r) {
        double rm = 0.0;
        for (int c = 0; c < n; ++c) rm = std::max(rm, std::abs(a[static_cast<std::size_t>(r) * n + c]));
        if (rm == 0.0) {
            if (error_out) *error_out = "singular_zero_row";
            return false;
        }
        row_scale[r] = rm;
    }

    for (int col = 0; col < n; ++col) {
        int piv = -1;
        double best_ratio = 0.0;
        for (int r = col; r < n; ++r) {
            const double val = std::abs(a[static_cast<std::size_t>(r) * n + col]);
            const double ratio = val / row_scale[r];
            if (ratio > best_ratio) {
                best_ratio = ratio;
                piv = r;
            }
        }
        if (piv < 0 || best_ratio <= 1e-14) {
            if (error_out) *error_out = "singular_or_ill_conditioned_pivot";
            return false;
        }
        if (piv != col) {
            for (int c = col; c < n; ++c) {
                std::swap(a[static_cast<std::size_t>(col) * n + c], a[static_cast<std::size_t>(piv) * n + c]);
            }
            std::swap(b[col], b[piv]);
            std::swap(row_scale[col], row_scale[piv]);
        }
        const double diag = a[static_cast<std::size_t>(col) * n + col];
        for (int r = col + 1; r < n; ++r) {
            const double factor = a[static_cast<std::size_t>(r) * n + col] / diag;
            a[static_cast<std::size_t>(r) * n + col] = 0.0;
            for (int c = col + 1; c < n; ++c) {
                a[static_cast<std::size_t>(r) * n + c] -= factor * a[static_cast<std::size_t>(col) * n + c];
            }
            b[r] -= factor * b[col];
        }
    }

    x_out.assign(n, 0.0);
    for (int r = n - 1; r >= 0; --r) {
        double sum = b[r];
        for (int c = r + 1; c < n; ++c) {
            sum -= a[static_cast<std::size_t>(r) * n + c] * x_out[c];
        }
        x_out[r] = sum / a[static_cast<std::size_t>(r) * n + r];
        if (!std::isfinite(x_out[r])) {
            if (error_out) *error_out = "nonfinite_dense_solution";
            return false;
        }
    }

    std::vector<double> r_vec(n, 0.0);
    for (int r = 0; r < n; ++r) {
        double ax = 0.0;
        for (int c = 0; c < n; ++c) ax += a_orig[static_cast<std::size_t>(r) * n + c] * x_out[c];
        r_vec[r] = b_orig[r] - ax;
    }
    const double rn = vector_norm2(r_vec);
    const double bn = vector_norm2(b_orig);
    if (!std::isfinite(rn)) {
        if (error_out) *error_out = "nonfinite_dense_residual";
        return false;
    }
    if (out_rel_res) {
        *out_rel_res = (bn > 0.0) ? (rn / bn) : rn;
    }
    return true;
}

SymEigenReport solve_dense_sym_jacobi_checked(
    int n,
    const std::vector<double> &a_sym,
    int max_sweeps,
    double rel_tol) {
    SymEigenReport rep;
    rep.n = n;
    if (n <= 0 || static_cast<int>(a_sym.size()) != n * n || max_sweeps <= 0 ||
        !std::isfinite(rel_tol) || rel_tol <= 0.0) {
        rep.termination_reason = "invalid_eigen_input";
        return rep;
    }
    double a_max = 0.0;
    for (double v : a_sym) {
        if (!std::isfinite(v)) {
            rep.termination_reason = "nonfinite_matrix";
            return rep;
        }
        a_max = std::max(a_max, std::abs(v));
    }
    for (int i = 0; i < n; ++i) {
        for (int j = i + 1; j < n; ++j) {
            const double diff = std::abs(a_sym[static_cast<std::size_t>(i) * n + j] -
                                         a_sym[static_cast<std::size_t>(j) * n + i]);
            if (a_max > 0.0 && diff > 1e-10 * a_max) {
                rep.termination_reason = "nonsymmetric_matrix";
                return rep;
            }
        }
    }

    std::vector<double> A = a_sym;
    for (int i = 0; i < n; ++i) {
        for (int j = i + 1; j < n; ++j) {
            const double avg = 0.5 * (A[static_cast<std::size_t>(i) * n + j] +
                                      A[static_cast<std::size_t>(j) * n + i]);
            A[static_cast<std::size_t>(i) * n + j] = avg;
            A[static_cast<std::size_t>(j) * n + i] = avg;
        }
    }
    std::vector<double> V(static_cast<std::size_t>(n) * n, 0.0);
    for (int i = 0; i < n; ++i) V[static_cast<std::size_t>(i) * n + i] = 1.0;

    const double off_thresh = (a_max > 0.0) ? (rel_tol * a_max * 1e-2) : 0.0;
    bool sweeps_done = (a_max == 0.0);
    for (int sweep = 0; sweep < max_sweeps && !sweeps_done; ++sweep) {
        double max_off = 0.0;
        for (int p = 0; p < n; ++p) {
            for (int q = p + 1; q < n; ++q) {
                max_off = std::max(max_off, std::abs(A[static_cast<std::size_t>(p) * n + q]));
            }
        }
        if (max_off <= off_thresh) {
            sweeps_done = true;
            break;
        }
        for (int p = 0; p < n; ++p) {
            for (int q = p + 1; q < n; ++q) {
                const double apq = A[static_cast<std::size_t>(p) * n + q];
                if (std::abs(apq) <= off_thresh) continue;
                const double tau = (A[static_cast<std::size_t>(q) * n + q] -
                                    A[static_cast<std::size_t>(p) * n + p]) / (2.0 * apq);
                const double t = (tau >= 0.0 ? 1.0 : -1.0) / (std::abs(tau) + std::sqrt(1.0 + tau * tau));
                const double c = 1.0 / std::sqrt(1.0 + t * t);
                const double s = t * c;
                const double app = A[static_cast<std::size_t>(p) * n + p];
                const double aqq = A[static_cast<std::size_t>(q) * n + q];
                A[static_cast<std::size_t>(p) * n + p] = app - t * apq;
                A[static_cast<std::size_t>(q) * n + q] = aqq + t * apq;
                A[static_cast<std::size_t>(p) * n + q] = 0.0;
                A[static_cast<std::size_t>(q) * n + p] = 0.0;
                for (int r = 0; r < n; ++r) {
                    if (r == p || r == q) continue;
                    const double arp = A[static_cast<std::size_t>(r) * n + p];
                    const double arq = A[static_cast<std::size_t>(r) * n + q];
                    A[static_cast<std::size_t>(r) * n + p] = A[static_cast<std::size_t>(p) * n + r] = c * arp - s * arq;
                    A[static_cast<std::size_t>(r) * n + q] = A[static_cast<std::size_t>(q) * n + r] = s * arp + c * arq;
                }
                for (int r = 0; r < n; ++r) {
                    const double vrp = V[static_cast<std::size_t>(r) * n + p];
                    const double vrq = V[static_cast<std::size_t>(r) * n + q];
                    V[static_cast<std::size_t>(r) * n + p] = c * vrp - s * vrq;
                    V[static_cast<std::size_t>(r) * n + q] = s * vrp + c * vrq;
                }
            }
        }
    }

    std::vector<int> order(n);
    for (int i = 0; i < n; ++i) order[i] = i;
    std::sort(order.begin(), order.end(), [&](int i, int j) {
        return A[static_cast<std::size_t>(i) * n + i] < A[static_cast<std::size_t>(j) * n + j];
    });

    rep.eigenvalues.resize(n);
    rep.eigenvectors.assign(n, std::vector<double>(n, 0.0));
    double max_res = 0.0;
    for (int k = 0; k < n; ++k) {
        const int col = order[k];
        const double lam = A[static_cast<std::size_t>(col) * n + col];
        rep.eigenvalues[k] = lam;
        for (int r = 0; r < n; ++r) {
            rep.eigenvectors[k][r] = V[static_cast<std::size_t>(r) * n + col];
        }
        std::vector<double> eig_res(n, 0.0);
        for (int r = 0; r < n; ++r) {
            double av = 0.0;
            for (int c = 0; c < n; ++c) {
                av += a_sym[static_cast<std::size_t>(r) * n + c] * rep.eigenvectors[k][c];
            }
            eig_res[r] = av - lam * rep.eigenvectors[k][r];
        }
        const double rn = vector_norm2(eig_res);
        if (!std::isfinite(rn)) {
            rep.termination_reason = "nonfinite_eigenpair";
            return rep;
        }
        max_res = std::max(max_res, rn);
    }

    double max_ortho = 0.0;
    for (int i = 0; i < n; ++i) {
        for (int j = 0; j < n; ++j) {
            double dot_v = 0.0;
            for (int r = 0; r < n; ++r) dot_v += rep.eigenvectors[i][r] * rep.eigenvectors[j][r];
            max_ortho = std::max(max_ortho, std::abs(dot_v - ((i == j) ? 1.0 : 0.0)));
        }
    }
    rep.max_residual_norm2 = max_res;
    rep.max_orthogonality_error = max_ortho;
    const double eig_scale = std::max(1.0, a_max);
    rep.converged = sweeps_done && (max_res <= rel_tol * eig_scale * 10.0) && (max_ortho <= 1e-10);
    rep.termination_reason = rep.converged ? "converged" : "sweep_limit_or_residual";
    return rep;
}

void CsrMatrix::set_identity(int size) {
    if (size < 0) {
        n = 0;
        row_ptr.clear();
        col_ind.clear();
        values.clear();
        valid_assembly = false;
        assembly_error = "negative_matrix_dimension";
        return;
    }
    n = size;
    row_ptr.resize(static_cast<std::size_t>(n) + 1);
    col_ind.resize(n);
    values.assign(n, 1.0);
    for (int i = 0; i < n; ++i) {
        row_ptr[i] = i;
        col_ind[i] = i;
    }
    row_ptr[n] = n;
    valid_assembly = true;
    assembly_error.clear();
}

bool CsrMatrix::build_from_triplets_checked(
    int size,
    const std::vector<int> &rows,
    const std::vector<int> &cols,
    const std::vector<double> &vals,
    std::string *error_out) {
    auto fail = [&](const std::string &reason) -> bool {
        n = 0;
        row_ptr.clear();
        col_ind.clear();
        values.clear();
        valid_assembly = false;
        assembly_error = reason;
        if (error_out) *error_out = reason;
        return false;
    };

    if (size < 0) {
        return fail("negative_matrix_dimension");
    }
    if (rows.size() != cols.size() || rows.size() != vals.size()) {
        return fail("triplet_dimension_mismatch");
    }
    std::vector<std::map<int, double>> row_maps(size);
    for (std::size_t k = 0; k < vals.size(); ++k) {
        const int r = rows[k];
        const int c = cols[k];
        const double v = vals[k];
        if (r < 0 || r >= size || c < 0 || c >= size) {
            return fail("invalid_triplet_index");
        }
        if (!std::isfinite(v)) {
            return fail("nonfinite_triplet_value");
        }
        double &acc = row_maps[r][c];
        acc += v;
        if (!std::isfinite(acc)) {
            return fail("triplet_accumulation_overflow");
        }
    }

    std::size_t total_nnz = 0;
    for (int r = 0; r < size; ++r) {
        total_nnz += row_maps[r].size();
    }
    if (total_nnz > static_cast<std::size_t>(std::numeric_limits<int>::max())) {
        return fail("nnz_int_overflow");
    }

    n = size;
    row_ptr.assign(static_cast<std::size_t>(n) + 1, 0);
    col_ind.clear();
    values.clear();
    col_ind.reserve(total_nnz);
    values.reserve(total_nnz);
    for (int r = 0; r < n; ++r) {
        for (const auto &kv : row_maps[r]) {
            col_ind.push_back(kv.first);
            values.push_back(kv.second);
        }
        row_ptr[static_cast<std::size_t>(r) + 1] = static_cast<int>(col_ind.size());
    }
    valid_assembly = true;
    assembly_error.clear();
    if (error_out) error_out->clear();
    return true;
}

void CsrMatrix::build_from_triplets(
    int size,
    const std::vector<int> &rows,
    const std::vector<int> &cols,
    const std::vector<double> &vals) {
    std::string err;
    (void)build_from_triplets_checked(size, rows, cols, vals, &err);
}

bool CsrMatrix::validate(std::string *error_out) const {
    auto fail = [&](const std::string &reason) -> bool {
        if (error_out) *error_out = reason;
        return false;
    };
    if (!valid_assembly) {
        return fail(assembly_error.empty() ? "invalid_csr_assembly" : assembly_error);
    }
    if (n < 0) {
        return fail("negative_matrix_dimension");
    }
    if (row_ptr.size() != static_cast<std::size_t>(n) + 1) {
        return fail("invalid_row_ptr_size");
    }
    if (col_ind.size() != values.size()) {
        return fail("csr_col_value_size_mismatch");
    }
    if (row_ptr[0] != 0) {
        return fail("invalid_row_ptr_origin");
    }
    for (int r = 0; r < n; ++r) {
        if (row_ptr[r + 1] < row_ptr[r]) {
            return fail("decreasing_row_ptr");
        }
    }
    if (row_ptr[n] < 0 || static_cast<std::size_t>(row_ptr[n]) != col_ind.size()) {
        return fail("invalid_row_ptr_end");
    }
    for (std::size_t k = 0; k < col_ind.size(); ++k) {
        if (col_ind[k] < 0 || col_ind[k] >= n) {
            return fail("invalid_col_index");
        }
        if (!std::isfinite(values[k])) {
            return fail("nonfinite_matrix_value");
        }
    }
    if (error_out) error_out->clear();
    return true;
}

bool CsrMatrix::matvec_checked(const std::vector<double> &x, std::vector<double> &y, std::string *error_out) const {
    std::string err;
    if (!validate(&err)) {
        if (error_out) *error_out = err;
        return false;
    }
    if (&x == &y) {
        if (error_out) *error_out = "matvec_aliasing_unsupported";
        return false;
    }
    if (static_cast<int>(x.size()) != n) {
        if (error_out) *error_out = "matvec_dimension_mismatch";
        return false;
    }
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
    return true;
}

void CsrMatrix::matvec(const std::vector<double> &x, std::vector<double> &y) const {
    std::string err;
    if (!matvec_checked(x, y, &err)) {
        throw std::invalid_argument("CsrMatrix::matvec failed: " + err);
    }
}

std::vector<double> CsrMatrix::diagonal() const {
    if (!validate()) return {};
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

bool apply_cg_amg_preconditioner(
    const CsrMatrix &a,
    const std::vector<double> &r,
    std::vector<double> &z_out,
    std::string *error_out) {
    std::string err;
    if (!a.validate(&err)) {
        if (error_out) *error_out = err;
        return false;
    }
    if (a.n <= 0 || static_cast<int>(r.size()) != a.n) {
        if (error_out) *error_out = "invalid_preconditioner_input";
        return false;
    }
    for (double ri : r) {
        if (!std::isfinite(ri)) {
            if (error_out) *error_out = "nonfinite_preconditioner_input";
            return false;
        }
    }
    double sym_err = 0.0;
    if (!check_csr_symmetry_rel(a, 1e-9, &sym_err)) {
        if (error_out) *error_out = "nonsymmetric_operator";
        return false;
    }
    const SpdMgHierarchy mg = build_spd_mg_hierarchy(a);
    if (!mg.valid) {
        if (error_out) *error_out = mg.error_reason;
        return false;
    }
    if (!apply_mg_level(mg, 0, r, z_out)) {
        if (error_out) *error_out = "preconditioner_apply_failed";
        return false;
    }
    return true;
}

SparseSolveReport solve_cg_amg(
    const CsrMatrix &a,
    const std::vector<double> &b,
    std::vector<double> &x,
    int max_iters,
    double rel_tol,
    double abs_tol) {
    SparseSolveReport rep;
    std::string csr_err;
    if (!a.validate(&csr_err)) {
        rep.termination_reason = csr_err.empty() ? "invalid_matrix" : ("invalid_matrix:" + csr_err);
        return rep;
    }
    const int n = a.n;
#ifdef _OPENMP
    rep.omp_threads_used = (n >= 8192) ? omp_get_max_threads() : 1;
#endif
    if (n <= 0 || static_cast<int>(b.size()) != n || (!x.empty() && static_cast<int>(x.size()) != n)) {
        rep.termination_reason = "invalid_input";
        return rep;
    }
    if (!std::isfinite(rel_tol) || rel_tol < 0.0 || !std::isfinite(abs_tol) || abs_tol < 0.0 ||
        (rel_tol == 0.0 && abs_tol == 0.0)) {
        rep.termination_reason = "invalid_tolerance";
        return rep;
    }
    if (max_iters <= 0) {
        rep.termination_reason = "invalid_budget";
        return rep;
    }
    for (double bi : b) {
        if (!std::isfinite(bi)) {
            rep.nonfinite_detected = true;
            rep.termination_reason = "nonfinite_input";
            return rep;
        }
    }
    if (x.empty()) {
        x.assign(n, 0.0);
    } else {
        for (double xi : x) {
            if (!std::isfinite(xi)) {
                rep.nonfinite_detected = true;
                rep.termination_reason = "nonfinite_initial_guess";
                return rep;
            }
        }
    }

    if (!check_csr_symmetry_rel(a, 1e-9, &rep.preconditioner_symmetry_error)) {
        rep.termination_reason = "nonsymmetric_operator_abort";
        return rep;
    }

    const SpdMgHierarchy mg = build_spd_mg_hierarchy(a);
    rep.preconditioner_name = mg.jacobi_only ? "diagonal_jacobi_spd" : "recursive_spd_pair_aggregation_amg";
    if (!mg.valid) {
        rep.termination_reason = mg.error_reason.empty() ? "invalid_preconditioner" : mg.error_reason;
        return rep;
    }

    std::vector<double> r;
    if (!compute_linear_residual(a, x, b, r)) {
        rep.nonfinite_detected = true;
        rep.termination_reason = "nonfinite_initial_residual";
        return rep;
    }

    const double b_norm = vector_norm2(b);
    const double r0_norm = vector_norm2(r);
    if (!std::isfinite(b_norm) || !std::isfinite(r0_norm)) {
        rep.nonfinite_detected = true;
        rep.termination_reason = "nonfinite_initial_residual";
        return rep;
    }
    rep.initial_residual = r0_norm;
    rep.final_residual = r0_norm;
    rep.zero_rhs = (b_norm == 0.0);

    double stop_thresh = 0.0;
    if (rep.zero_rhs) {
        if (r0_norm == 0.0) {
            rep.stopping_criterion = "exact_zero_residual";
            rep.relative_residual = 0.0;
            rep.backward_error_inf = 0.0;
            rep.converged = true;
            rep.termination_reason = "converged_zero_rhs";
            return rep;
        }
        if (abs_tol > 0.0) {
            stop_thresh = abs_tol;
            rep.stopping_criterion = "zero_rhs_abs_tol";
        } else {
            stop_thresh = rel_tol * r0_norm;
            rep.stopping_criterion = "zero_rhs_initial_residual_reduction";
        }
        rep.relative_residual = 1.0;
    } else {
        stop_thresh = std::max(abs_tol, rel_tol * b_norm);
        rep.stopping_criterion = (abs_tol > 0.0) ? "mixed_atol_rtol_b_norm" : "rtol_b_norm";
        rep.relative_residual = r0_norm / b_norm;
        if (!std::isfinite(rep.relative_residual)) {
            rep.nonfinite_detected = true;
            rep.termination_reason = "nonfinite_initial_residual";
            return rep;
        }
    }
    rep.backward_error_inf = normwise_backward_error_inf(a, x, b);

    if (r0_norm <= stop_thresh) {
        rep.converged = true;
        rep.termination_reason = rep.zero_rhs ? "converged_zero_rhs" : "converged";
        return rep;
    }

    std::vector<double> z(n, 0.0), p(n, 0.0), ap(n, 0.0);
    if (!apply_mg_level(mg, 0, r, z)) {
        rep.termination_reason = "indefinite_operator_abort";
        return rep;
    }
    p = z;
    ScaledDot rz = vec_dot_scaled(r, z);
    if (rz.nonfinite) {
        rep.nonfinite_detected = true;
        rep.termination_reason = "nonfinite_abort";
        return rep;
    }
    if (rz.mant < 0.0) {
        rep.termination_reason = "nonpositive_preconditioner_abort";
        return rep;
    }

    rep.termination_reason = "iteration_limit";
    int residual_resets = 0;

    for (int it = 1; it <= max_iters; ++it) {
        if (rz.mant == 0.0) {
            rep.termination_reason = "stagnated_breakdown";
            break;
        }
        a.matvec(p, ap);
        const ScaledDot pap = vec_dot_scaled(p, ap);
        if (pap.nonfinite) {
            rep.nonfinite_detected = true;
            rep.termination_reason = "nonfinite_abort";
            break;
        }
        if (pap.mant < 0.0) {
            rep.termination_reason = "indefinite_operator_abort";
            break;
        }
        if (pap.mant == 0.0) {
            rep.termination_reason = "stagnated_breakdown";
            break;
        }
        double alpha = 0.0;
        if (!scaled_ratio(rz, pap, alpha)) {
            rep.nonfinite_detected = true;
            rep.termination_reason = "nonfinite_abort";
            break;
        }
        for (int i = 0; i < n; ++i) {
            x[i] += alpha * p[i];
            r[i] -= alpha * ap[i];
            if (!std::isfinite(x[i]) || !std::isfinite(r[i])) {
                rep.nonfinite_detected = true;
                rep.termination_reason = "nonfinite_abort";
                break;
            }
        }
        if (rep.nonfinite_detected) break;
        rep.iterations = it;

        const double rec_norm = vector_norm2(r);
        if (!std::isfinite(rec_norm)) {
            rep.nonfinite_detected = true;
            rep.termination_reason = "nonfinite_abort";
            break;
        }
        if (rec_norm <= stop_thresh) {
            // Independently recompute true residual r_true = b - A*x before declaring convergence.
            std::vector<double> r_true;
            if (!compute_linear_residual(a, x, b, r_true)) {
                rep.nonfinite_detected = true;
                rep.termination_reason = "nonfinite_abort";
                break;
            }
            const double true_norm = vector_norm2(r_true);
            if (!std::isfinite(true_norm)) {
                rep.nonfinite_detected = true;
                rep.termination_reason = "nonfinite_abort";
                break;
            }
            if (true_norm <= stop_thresh) {
                rep.final_residual = true_norm;
                rep.relative_residual = rep.zero_rhs ? ((true_norm == 0.0) ? 0.0 : (true_norm / r0_norm)) : (true_norm / b_norm);
                rep.backward_error_inf = normwise_backward_error_inf(a, x, b);
                rep.converged = true;
                rep.termination_reason = rep.zero_rhs ? "converged_zero_rhs" : "converged";
                return rep;
            }
            const double eta_now = normwise_backward_error_inf(a, x, b);
            if (!rep.zero_rhs && residual_resets >= 1 && std::isfinite(eta_now) && eta_now <= 1e-14) {
                rep.final_residual = true_norm;
                rep.relative_residual = true_norm / b_norm;
                rep.backward_error_inf = eta_now;
                rep.termination_reason = "backward_error_machine_limit";
                break;
            }
            if (residual_resets < 3 && it < max_iters) {
                ++residual_resets;
                r = std::move(r_true);
            }
        }

        if (!apply_mg_level(mg, 0, r, z)) {
            rep.termination_reason = "preconditioner_breakdown";
            break;
        }
        const ScaledDot rz_next = vec_dot_scaled(r, z);
        if (rz_next.nonfinite) {
            rep.nonfinite_detected = true;
            rep.termination_reason = "nonfinite_abort";
            break;
        }
        if (rz_next.mant < 0.0) {
            rep.termination_reason = "nonpositive_preconditioner_abort";
            break;
        }
        double beta = 0.0;
        if (!scaled_ratio(rz_next, rz, beta)) {
            rep.termination_reason = "stagnated_breakdown";
            break;
        }
        for (int i = 0; i < n; ++i) {
            p[i] = z[i] + beta * p[i];
            if (!std::isfinite(p[i])) {
                rep.nonfinite_detected = true;
                rep.termination_reason = "nonfinite_abort";
                break;
            }
        }
        if (rep.nonfinite_detected) break;
        rz = rz_next;
    }

    // Final-state independent residual verification on all non-converged/limit exits.
    if (!rep.nonfinite_detected) {
        std::vector<double> r_true;
        if (compute_linear_residual(a, x, b, r_true)) {
            const double true_norm = vector_norm2(r_true);
            if (std::isfinite(true_norm)) {
                rep.final_residual = true_norm;
                rep.relative_residual = rep.zero_rhs ? ((true_norm == 0.0) ? 0.0 : (true_norm / r0_norm)) : (true_norm / b_norm);
                rep.backward_error_inf = normwise_backward_error_inf(a, x, b);
                if (true_norm <= stop_thresh &&
                    rep.termination_reason == "iteration_limit") {
                    rep.converged = true;
                    rep.termination_reason = rep.zero_rhs ? "converged_zero_rhs" : "converged";
                }
            } else {
                rep.nonfinite_detected = true;
                rep.termination_reason = "nonfinite_abort";
            }
        } else {
            rep.nonfinite_detected = true;
            rep.termination_reason = "nonfinite_abort";
        }
    }
    return rep;
}

SparseSolveReport solve_bicgstab(
    const CsrMatrix &a,
    const std::vector<double> &b,
    std::vector<double> &x,
    int max_iters,
    double rel_tol,
    double abs_tol) {
    SparseSolveReport rep;
    rep.preconditioner_name = "right_jacobi";
    std::string csr_err;
    if (!a.validate(&csr_err)) {
        rep.termination_reason = csr_err.empty() ? "invalid_matrix" : ("invalid_matrix:" + csr_err);
        return rep;
    }
    const int n = a.n;
#ifdef _OPENMP
    rep.omp_threads_used = (n >= 8192) ? omp_get_max_threads() : 1;
#endif
    if (n <= 0 || static_cast<int>(b.size()) != n || (!x.empty() && static_cast<int>(x.size()) != n)) {
        rep.termination_reason = "invalid_input";
        return rep;
    }
    if (!std::isfinite(rel_tol) || rel_tol < 0.0 || !std::isfinite(abs_tol) || abs_tol < 0.0 ||
        (rel_tol == 0.0 && abs_tol == 0.0)) {
        rep.termination_reason = "invalid_tolerance";
        return rep;
    }
    if (max_iters <= 0) {
        rep.termination_reason = "invalid_budget";
        return rep;
    }
    for (double bi : b) {
        if (!std::isfinite(bi)) {
            rep.nonfinite_detected = true;
            rep.termination_reason = "nonfinite_input";
            return rep;
        }
    }
    if (x.empty()) {
        x.assign(n, 0.0);
    } else {
        for (double xi : x) {
            if (!std::isfinite(xi)) {
                rep.nonfinite_detected = true;
                rep.termination_reason = "nonfinite_initial_guess";
                return rep;
            }
        }
    }

    const std::vector<double> diag = a.diagonal();
    std::vector<double> inv_d(n, 1.0);
    for (int i = 0; i < n; ++i) {
        if (diag[i] != 0.0 && std::isfinite(1.0 / diag[i])) {
            inv_d[i] = 1.0 / diag[i];
        } else {
            inv_d[i] = 1.0;
        }
    }

    std::vector<double> r;
    if (!compute_linear_residual(a, x, b, r)) {
        rep.nonfinite_detected = true;
        rep.termination_reason = "nonfinite_initial_residual";
        return rep;
    }
    std::vector<double> rhat = r;

    const double b_norm = vector_norm2(b);
    const double r0_norm = vector_norm2(r);
    if (!std::isfinite(b_norm) || !std::isfinite(r0_norm)) {
        rep.nonfinite_detected = true;
        rep.termination_reason = "nonfinite_initial_residual";
        return rep;
    }
    rep.initial_residual = r0_norm;
    rep.final_residual = r0_norm;
    rep.zero_rhs = (b_norm == 0.0);

    double stop_thresh = 0.0;
    if (rep.zero_rhs) {
        if (r0_norm == 0.0) {
            rep.stopping_criterion = "exact_zero_residual";
            rep.relative_residual = 0.0;
            rep.backward_error_inf = 0.0;
            rep.converged = true;
            rep.termination_reason = "converged_zero_rhs";
            return rep;
        }
        if (abs_tol > 0.0) {
            stop_thresh = abs_tol;
            rep.stopping_criterion = "zero_rhs_abs_tol";
        } else {
            stop_thresh = rel_tol * r0_norm;
            rep.stopping_criterion = "zero_rhs_initial_residual_reduction";
        }
        rep.relative_residual = 1.0;
    } else {
        stop_thresh = std::max(abs_tol, rel_tol * b_norm);
        rep.stopping_criterion = (abs_tol > 0.0) ? "mixed_atol_rtol_b_norm" : "rtol_b_norm";
        rep.relative_residual = r0_norm / b_norm;
        if (!std::isfinite(rep.relative_residual)) {
            rep.nonfinite_detected = true;
            rep.termination_reason = "nonfinite_initial_residual";
            return rep;
        }
    }
    rep.backward_error_inf = normwise_backward_error_inf(a, x, b);

    if (r0_norm <= stop_thresh) {
        rep.converged = true;
        rep.termination_reason = rep.zero_rhs ? "converged_zero_rhs" : "converged";
        return rep;
    }

    std::vector<double> p(n, 0.0), phat(n, 0.0), v(n, 0.0), s(n, 0.0), shat(n, 0.0), t(n, 0.0);
    ScaledDot rho{};
    rho.mant = 1.0;
    double alpha = 1.0, omega = 1.0;
    rep.termination_reason = "iteration_limit";

    for (int it = 1; it <= max_iters; ++it) {
        const ScaledDot rho_next = vec_dot_scaled(rhat, r);
        if (rho_next.nonfinite) {
            rep.nonfinite_detected = true;
            rep.termination_reason = "nonfinite_abort";
            break;
        }
        if (rho_next.mant == 0.0 || scaled_cosine_magnitude(rhat, r, rho_next) <= 1e-30) {
            rep.termination_reason = "bicgstab_rho_breakdown";
            break;
        }
        if (it == 1) {
            p = r;
        } else {
            double rho_ratio = 0.0;
            if (!scaled_ratio(rho_next, rho, rho_ratio) || omega == 0.0 || !std::isfinite(alpha / omega)) {
                rep.termination_reason = "bicgstab_beta_breakdown";
                break;
            }
            const double beta = rho_ratio * (alpha / omega);
            if (!std::isfinite(beta)) {
                rep.nonfinite_detected = true;
                rep.termination_reason = "nonfinite_abort";
                break;
            }
            for (int i = 0; i < n; ++i) {
                p[i] = r[i] + beta * (p[i] - omega * v[i]);
                if (!std::isfinite(p[i])) {
                    rep.nonfinite_detected = true;
                    rep.termination_reason = "nonfinite_abort";
                    break;
                }
            }
            if (rep.nonfinite_detected) break;
        }
        rho = rho_next;
        for (int i = 0; i < n; ++i) phat[i] = inv_d[i] * p[i];
        a.matvec(phat, v);
        const ScaledDot rhat_v = vec_dot_scaled(rhat, v);
        if (rhat_v.nonfinite) {
            rep.nonfinite_detected = true;
            rep.termination_reason = "nonfinite_abort";
            break;
        }
        if (rhat_v.mant == 0.0 || scaled_cosine_magnitude(rhat, v, rhat_v) <= 1e-30) {
            rep.termination_reason = "bicgstab_rhat_v_breakdown";
            break;
        }
        if (!scaled_ratio(rho, rhat_v, alpha)) {
            rep.nonfinite_detected = true;
            rep.termination_reason = "nonfinite_abort";
            break;
        }
        for (int i = 0; i < n; ++i) {
            s[i] = r[i] - alpha * v[i];
            if (!std::isfinite(s[i])) {
                rep.nonfinite_detected = true;
                rep.termination_reason = "nonfinite_abort";
                break;
            }
        }
        if (rep.nonfinite_detected) break;

        const double s_norm = vector_norm2(s);
        if (!std::isfinite(s_norm)) {
            rep.nonfinite_detected = true;
            rep.termination_reason = "nonfinite_abort";
            break;
        }
        if (s_norm <= stop_thresh) {
            std::vector<double> x_cand(n);
            for (int i = 0; i < n; ++i) x_cand[i] = x[i] + alpha * phat[i];
            std::vector<double> r_true;
            if (!compute_linear_residual(a, x_cand, b, r_true)) {
                rep.nonfinite_detected = true;
                rep.termination_reason = "nonfinite_abort";
                break;
            }
            const double true_norm = vector_norm2(r_true);
            if (!std::isfinite(true_norm)) {
                rep.nonfinite_detected = true;
                rep.termination_reason = "nonfinite_abort";
                break;
            }
            if (true_norm <= stop_thresh) {
                x = std::move(x_cand);
                rep.iterations = it;
                rep.final_residual = true_norm;
                rep.relative_residual = rep.zero_rhs ? ((true_norm == 0.0) ? 0.0 : (true_norm / r0_norm)) : (true_norm / b_norm);
                rep.backward_error_inf = normwise_backward_error_inf(a, x, b);
                rep.converged = true;
                rep.termination_reason = rep.zero_rhs ? "converged_zero_rhs" : "converged";
                return rep;
            }
        }

        for (int i = 0; i < n; ++i) shat[i] = inv_d[i] * s[i];
        a.matvec(shat, t);
        const ScaledDot tt = vec_dot_scaled(t, t);
        const ScaledDot ts = vec_dot_scaled(t, s);
        if (tt.nonfinite || ts.nonfinite) {
            rep.nonfinite_detected = true;
            rep.termination_reason = "nonfinite_abort";
            break;
        }
        if (tt.mant <= 0.0) {
            rep.termination_reason = "bicgstab_t_zero_breakdown";
            break;
        }
        if (!scaled_ratio(ts, tt, omega)) {
            rep.nonfinite_detected = true;
            rep.termination_reason = "nonfinite_abort";
            break;
        }

        for (int i = 0; i < n; ++i) {
            x[i] += alpha * phat[i] + omega * shat[i];
            r[i] = s[i] - omega * t[i];
            if (!std::isfinite(x[i]) || !std::isfinite(r[i])) {
                rep.nonfinite_detected = true;
                rep.termination_reason = "nonfinite_abort";
                break;
            }
        }
        if (rep.nonfinite_detected) break;
        rep.iterations = it;

        const double rec_norm = vector_norm2(r);
        if (!std::isfinite(rec_norm)) {
            rep.nonfinite_detected = true;
            rep.termination_reason = "nonfinite_abort";
            break;
        }
        if (rec_norm <= stop_thresh) {
            std::vector<double> r_true;
            if (!compute_linear_residual(a, x, b, r_true)) {
                rep.nonfinite_detected = true;
                rep.termination_reason = "nonfinite_abort";
                break;
            }
            const double true_norm = vector_norm2(r_true);
            if (!std::isfinite(true_norm)) {
                rep.nonfinite_detected = true;
                rep.termination_reason = "nonfinite_abort";
                break;
            }
            if (true_norm <= stop_thresh) {
                rep.final_residual = true_norm;
                rep.relative_residual = rep.zero_rhs ? ((true_norm == 0.0) ? 0.0 : (true_norm / r0_norm)) : (true_norm / b_norm);
                rep.backward_error_inf = normwise_backward_error_inf(a, x, b);
                rep.converged = true;
                rep.termination_reason = rep.zero_rhs ? "converged_zero_rhs" : "converged";
                return rep;
            }
            r = std::move(r_true);
        }

        if (omega == 0.0 || scaled_cosine_magnitude(t, s, ts) <= 1e-30) {
            rep.termination_reason = "bicgstab_omega_breakdown";
            break;
        }
    }

    if (!rep.nonfinite_detected) {
        std::vector<double> r_true;
        if (compute_linear_residual(a, x, b, r_true)) {
            const double true_norm = vector_norm2(r_true);
            if (std::isfinite(true_norm)) {
                rep.final_residual = true_norm;
                rep.relative_residual = rep.zero_rhs ? ((true_norm == 0.0) ? 0.0 : (true_norm / r0_norm)) : (true_norm / b_norm);
                rep.backward_error_inf = normwise_backward_error_inf(a, x, b);
                if (true_norm <= stop_thresh && rep.termination_reason == "iteration_limit") {
                    rep.converged = true;
                    rep.termination_reason = rep.zero_rhs ? "converged_zero_rhs" : "converged";
                }
            } else {
                rep.nonfinite_detected = true;
                rep.termination_reason = "nonfinite_abort";
            }
        } else {
            rep.nonfinite_detected = true;
            rep.termination_reason = "nonfinite_abort";
        }
    }
    return rep;
}

} // namespace lab
