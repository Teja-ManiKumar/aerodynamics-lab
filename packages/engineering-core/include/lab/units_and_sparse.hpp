#pragma once

#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

namespace lab {
namespace units {

// Compile-time SI dimensional quantity: [kg^M * m^L * s^T * K^K].
template <int M, int L, int T, int K = 0>
struct Quantity {
    double value = 0.0;

    constexpr Quantity() = default;
    constexpr explicit Quantity(double si_val) : value(si_val) {}

    constexpr Quantity operator+(Quantity rhs) const { return Quantity(value + rhs.value); }
    constexpr Quantity operator-(Quantity rhs) const { return Quantity(value - rhs.value); }
    constexpr Quantity operator-() const { return Quantity(-value); }
    constexpr Quantity operator*(double s) const { return Quantity(value * s); }
    constexpr Quantity operator/(double s) const { return Quantity(value / s); }

    template <int M2, int L2, int T2, int K2>
    constexpr Quantity<M + M2, L + L2, T + T2, K + K2> operator*(Quantity<M2, L2, T2, K2> rhs) const {
        return Quantity<M + M2, L + L2, T + T2, K + K2>(value * rhs.value);
    }

    template <int M2, int L2, int T2, int K2>
    constexpr Quantity<M - M2, L - L2, T - T2, K - K2> operator/(Quantity<M2, L2, T2, K2> rhs) const {
        return Quantity<M - M2, L - L2, T - T2, K - K2>(value / rhs.value);
    }

    constexpr bool operator<(Quantity rhs) const { return value < rhs.value; }
    constexpr bool operator>(Quantity rhs) const { return value > rhs.value; }
    constexpr bool operator<=(Quantity rhs) const { return value <= rhs.value; }
    constexpr bool operator>=(Quantity rhs) const { return value >= rhs.value; }
    double si() const noexcept { return value; }
};

template <int M, int L, int T, int K>
constexpr Quantity<M, L, T, K> operator*(double s, Quantity<M, L, T, K> q) {
    return Quantity<M, L, T, K>(s * q.value);
}

using Dimensionless = Quantity<0, 0, 0, 0>;
using Mass = Quantity<1, 0, 0, 0>;
using Length = Quantity<0, 1, 0, 0>;
using Time = Quantity<0, 0, 1, 0>;
using Temperature = Quantity<0, 0, 0, 1>;
using Area = Quantity<0, 2, 0, 0>;
using Volume = Quantity<0, 3, 0, 0>;
using Velocity = Quantity<0, 1, -1, 0>;
using Acceleration = Quantity<0, 1, -2, 0>;
using Force = Quantity<1, 1, -2, 0>;
using Pressure = Quantity<1, -1, -2, 0>;
using Density = Quantity<1, -3, 0, 0>;
using DynamicViscosity = Quantity<1, -1, -1, 0>;
using KinematicViscosity = Quantity<0, 2, -1, 0>;
using Energy = Quantity<1, 2, -2, 0>;
using HeatFlux = Quantity<1, 0, -3, 0>;
using Power = Quantity<1, 2, -3, 0>;

inline constexpr Length meters(double v) { return Length(v); }
inline constexpr Length millimeters(double mm) { return Length(mm * 1e-3); }
inline constexpr Mass kilograms(double kg) { return Mass(kg); }
inline constexpr Time seconds(double s) { return Time(s); }
inline constexpr Temperature kelvin(double k) { return Temperature(k); }
inline constexpr Velocity m_per_s(double v) { return Velocity(v); }
inline constexpr Force newtons(double n) { return Force(n); }
inline constexpr Pressure pascals(double pa) { return Pressure(pa); }
inline constexpr Pressure megapascals(double mpa) { return Pressure(mpa * 1e6); }
inline constexpr Density kg_per_m3(double rho) { return Density(rho); }
inline constexpr Energy joules(double j) { return Energy(j); }
inline constexpr KinematicViscosity m2_per_s(double nu) { return KinematicViscosity(nu); }

inline bool try_kinematic_viscosity(
    DynamicViscosity mu,
    Density rho,
    KinematicViscosity &out_nu,
    std::string *error_out = nullptr) noexcept {
    if (!std::isfinite(mu.si()) || mu.si() <= 0.0) {
        if (error_out) *error_out = "invalid_viscosity";
        return false;
    }
    if (!std::isfinite(rho.si()) || rho.si() <= 0.0) {
        if (error_out) *error_out = "invalid_density";
        return false;
    }
    const KinematicViscosity nu = mu / rho;
    if (!std::isfinite(nu.si())) {
        if (error_out) *error_out = "overflow_kinematic_viscosity";
        return false;
    }
    out_nu = nu;
    return true;
}

inline KinematicViscosity kinematic_viscosity(DynamicViscosity mu, Density rho) {
    KinematicViscosity out;
    std::string err;
    if (!try_kinematic_viscosity(mu, rho, out, &err)) {
        throw std::invalid_argument("kinematic_viscosity failed (" + err + "): mu and rho must be finite and > 0 SI");
    }
    return out;
}

inline bool try_reynolds_number(
    Density rho,
    Velocity v,
    Length l_ref,
    DynamicViscosity mu,
    double &out_re,
    std::string *error_out = nullptr) noexcept {
    if (!std::isfinite(rho.si()) || rho.si() <= 0.0) {
        if (error_out) *error_out = "invalid_density";
        return false;
    }
    if (!std::isfinite(v.si()) || v.si() < 0.0) {
        if (error_out) *error_out = "invalid_velocity";
        return false;
    }
    if (!std::isfinite(l_ref.si()) || l_ref.si() <= 0.0) {
        if (error_out) *error_out = "invalid_length";
        return false;
    }
    if (!std::isfinite(mu.si()) || mu.si() <= 0.0) {
        if (error_out) *error_out = "invalid_viscosity";
        return false;
    }
    if (v.si() == 0.0) {
        out_re = 0.0;
        return true;
    }
    // Compile-time check: (Density * Velocity * Length) / DynamicViscosity is dimensionless.
    const Dimensionless re_dim = (rho * v * l_ref) / mu;
    double re = re_dim.si();
    if (!std::isfinite(re)) {
        // Reorder divisions/multiplications to avoid avoidable intermediate overflow when |rho*v*l_ref| > DBL_MAX.
        re = (rho.si() / mu.si()) * v.si() * l_ref.si();
        if (!std::isfinite(re)) {
            re = rho.si() * (v.si() / mu.si()) * l_ref.si();
        }
        if (!std::isfinite(re)) {
            if (error_out) *error_out = "overflow_reynolds";
            return false;
        }
    }
    out_re = re;
    return true;
}

inline double reynolds_number(Density rho, Velocity v, Length l_ref, DynamicViscosity mu) {
    double re = 0.0;
    std::string err;
    if (!try_reynolds_number(rho, v, l_ref, mu, re, &err)) {
        throw std::invalid_argument("reynolds_number failed (" + err + "): requires finite rho>0, v>=0, l_ref>0, mu>0 SI");
    }
    return re;
}

inline bool try_dynamic_pressure(
    Density rho,
    Velocity v,
    Pressure &out_q,
    std::string *error_out = nullptr) noexcept {
    if (!std::isfinite(rho.si()) || rho.si() < 0.0) {
        if (error_out) *error_out = "invalid_density";
        return false;
    }
    if (!std::isfinite(v.si())) {
        if (error_out) *error_out = "invalid_velocity";
        return false;
    }
    const Pressure q = 0.5 * rho * v * v;
    if (!std::isfinite(q.si())) {
        if (error_out) *error_out = "overflow_dynamic_pressure";
        return false;
    }
    out_q = q;
    return true;
}

inline Pressure dynamic_pressure(Density rho, Velocity v) {
    Pressure q;
    std::string err;
    if (!try_dynamic_pressure(rho, v, q, &err)) {
        throw std::invalid_argument("dynamic_pressure failed (" + err + "): requires finite rho>=0 and finite v SI");
    }
    return q;
}

inline bool assert_finite_positive(double x, const char *label) {
    if (!std::isfinite(x) || x <= 0.0) {
        throw std::invalid_argument(std::string(label) + " must be finite and > 0 SI");
    }
    return true;
}

} // namespace units

// Compressed Sparse Row (CSR) double-precision linear system with strict structural & numerical validation.
// Note on matvec(): aliasing input x and output y (&x == &y) is unsupported and throws std::invalid_argument.
struct CsrMatrix {
    int n = 0;
    std::vector<int> row_ptr;
    std::vector<int> col_ind;
    std::vector<double> values;
    bool valid_assembly = true;
    std::string assembly_error;

    void set_identity(int size);
    bool build_from_triplets_checked(int size, const std::vector<int> &rows, const std::vector<int> &cols,
                                     const std::vector<double> &vals, std::string *error_out = nullptr);
    void build_from_triplets(int size, const std::vector<int> &rows, const std::vector<int> &cols,
                             const std::vector<double> &vals);
    bool validate(std::string *error_out = nullptr) const;
    bool matvec_checked(const std::vector<double> &x, std::vector<double> &y, std::string *error_out = nullptr) const;
    void matvec(const std::vector<double> &x, std::vector<double> &y) const;
    std::vector<double> diagonal() const;
    int nnz() const noexcept { return static_cast<int>(values.size()); }
};

struct SparseSolveReport {
    bool converged = false;
    bool nonfinite_detected = false;
    bool zero_rhs = false;
    int iterations = 0;
    double initial_residual = 0.0;
    double final_residual = 0.0;
    double relative_residual = 1.0;
    double backward_error_inf = 1.0;
    double preconditioner_symmetry_error = 0.0;
    int omp_threads_used = 1;
    std::string termination_reason = "not_run";
    std::string preconditioner_name = "none";
    std::string stopping_criterion = "not_evaluated";
};

// Floating-point safe scaled vector/matrix norms and true residual diagnostics (never mask NaN/Inf).
double vector_norm2(const std::vector<double> &v);
double vector_norm_inf(const std::vector<double> &v);
double matrix_norm_inf(const CsrMatrix &a);
bool compute_linear_residual(
    const CsrMatrix &a,
    const std::vector<double> &x,
    const std::vector<double> &b,
    std::vector<double> &r_out,
    std::string *error_out = nullptr);
double normwise_backward_error_inf(
    const CsrMatrix &a,
    const std::vector<double> &x,
    const std::vector<double> &b);

// Shared dense linear & symmetric Jacobi eigenpair diagnostics (with true residual checks).
bool solve_dense_linear_checked(
    int n,
    std::vector<double> a,
    std::vector<double> b,
    std::vector<double> &x_out,
    double *out_rel_res = nullptr,
    std::string *error_out = nullptr);

struct SymEigenReport {
    bool converged = false;
    int n = 0;
    std::vector<double> eigenvalues;
    std::vector<std::vector<double>> eigenvectors;
    double max_residual_norm2 = 0.0;
    double max_orthogonality_error = 0.0;
    std::string termination_reason = "not_run";
};

SymEigenReport solve_dense_sym_jacobi_checked(
    int n,
    const std::vector<double> &a_sym,
    int max_sweeps = 60,
    double rel_tol = 1e-12);

// Directly apply the fixed linear SPD multilevel preconditioner used by solve_cg_amg (for symmetry/positivity tests).
bool apply_cg_amg_preconditioner(
    const CsrMatrix &a,
    const std::vector<double> &r,
    std::vector<double> &z_out,
    std::string *error_out = nullptr);

// Preconditioned Conjugate Gradient for symmetric positive-definite matrices
// (fixed linear SPD recursive pair-aggregation AMG + exact coarsest LDL^T for n > 16; diagonal SPD Jacobi for n <= 16).
SparseSolveReport solve_cg_amg(
    const CsrMatrix &a,
    const std::vector<double> &b,
    std::vector<double> &x,
    int max_iters = 600,
    double rel_tol = 1e-9,
    double abs_tol = 0.0);

// Right-preconditioned Jacobi BiCGSTAB for general non-symmetric matrices.
SparseSolveReport solve_bicgstab(
    const CsrMatrix &a,
    const std::vector<double> &b,
    std::vector<double> &x,
    int max_iters = 600,
    double rel_tol = 1e-9,
    double abs_tol = 0.0);

} // namespace lab
