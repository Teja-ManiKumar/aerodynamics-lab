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

inline double reynolds_number(Density rho, Velocity v, Length l_ref, DynamicViscosity mu) {
    const double den = std::max(1e-18, mu.si());
    return (rho * v * l_ref).si() / den;
}

inline Pressure dynamic_pressure(Density rho, Velocity v) {
    return 0.5 * rho * v * v;
}

inline bool assert_finite_positive(double x, const char *label) {
    if (!std::isfinite(x) || x <= 0.0) {
        throw std::invalid_argument(std::string(label) + " must be finite and > 0 SI");
    }
    return true;
}

} // namespace units

// Compressed Sparse Row (CSR) double-precision linear system with OpenMP SpMV & AMG/Jacobi preconditioning.
struct CsrMatrix {
    int n = 0;
    std::vector<int> row_ptr;
    std::vector<int> col_ind;
    std::vector<double> values;

    void set_identity(int size);
    void build_from_triplets(int size, const std::vector<int> &rows, const std::vector<int> &cols,
                             const std::vector<double> &vals);
    void matvec(const std::vector<double> &x, std::vector<double> &y) const;
    std::vector<double> diagonal() const;
    int nnz() const noexcept { return static_cast<int>(values.size()); }
};

struct SparseSolveReport {
    bool converged = false;
    bool nonfinite_detected = false;
    int iterations = 0;
    double initial_residual = 0.0;
    double final_residual = 0.0;
    double relative_residual = 1.0;
    int omp_threads_used = 1;
    std::string termination_reason = "not_run";
};

// Preconditioned Conjugate Gradient for symmetric positive-definite matrices (Galerkin 2-level aggregation AMG + Jacobi).
SparseSolveReport solve_cg_amg(
    const CsrMatrix &a,
    const std::vector<double> &b,
    std::vector<double> &x,
    int max_iters = 600,
    double rel_tol = 1e-9);

// Jacobi-preconditioned BiCGSTAB for general non-symmetric FVM/advection-diffusion matrices.
SparseSolveReport solve_bicgstab(
    const CsrMatrix &a,
    const std::vector<double> &b,
    std::vector<double> &x,
    int max_iters = 600,
    double rel_tol = 1e-9);

} // namespace lab
