#include "lab/viscous_3d_cfd.hpp"
#include "lab/solver_identity.hpp"
#include "lab/mesh_amr_prism.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstring>
#include "lab/engineering_document.hpp"
#include <fstream>
#include <iomanip>
#include <locale>
#include <sstream>
#include <limits>
#include <numbers>
#include <numeric>
#include <queue>

#ifdef _OPENMP
#include <omp.h>
#endif

namespace lab {
namespace {

constexpr double kPi = std::numbers::pi_v<double>;
constexpr double kGamma = 1.4;
constexpr double kRair = 287.058;
constexpr double kCpAir = 1004.5;
constexpr double kPr = 0.71;
constexpr double kPrTurb = 0.90;

struct Vec3d {
    double x = 0.0, y = 0.0, z = 0.0;
};

inline Vec3d operator+(const Vec3d &a, const Vec3d &b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline Vec3d operator-(const Vec3d &a, const Vec3d &b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline Vec3d operator*(double s, const Vec3d &a) { return {s * a.x, s * a.y, s * a.z}; }
inline double dot3(const Vec3d &a, const Vec3d &b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline Vec3d cross3(const Vec3d &a, const Vec3d &b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
inline double norm3(const Vec3d &a) { return std::sqrt(dot3(a, a)); }

double sutherland_mu(double t_k) {
    const double t = std::clamp(t_k, 120.0, 2500.0);
    return 1.716e-5 * std::pow(t / 273.15, 1.5) * (273.15 + 110.4) / (t + 110.4);
}

// Point-to-triangle distance squared in 3D (Ericson closest-point algorithm).
double point_tri_dist2(const Vec3d &p, const Vec3d &a, const Vec3d &b, const Vec3d &c, Vec3d &closest_out) {
    const Vec3d ab = b - a;
    const Vec3d ac = c - a;
    const Vec3d ap = p - a;
    const double d1 = dot3(ab, ap);
    const double d2 = dot3(ac, ap);
    if (d1 <= 0.0 && d2 <= 0.0) {
        closest_out = a;
        return dot3(p - a, p - a);
    }
    const Vec3d bp = p - b;
    const double d3 = dot3(ab, bp);
    const double d4 = dot3(ac, bp);
    if (d3 >= 0.0 && d4 <= d3) {
        closest_out = b;
        return dot3(p - b, p - b);
    }
    const double vc = d1 * d4 - d3 * d2;
    if (vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0) {
        const double v = d1 / std::max(1e-18, d1 - d3);
        closest_out = a + v * ab;
        return dot3(p - closest_out, p - closest_out);
    }
    const Vec3d cp = p - c;
    const double d5 = dot3(ab, cp);
    const double d6 = dot3(ac, cp);
    if (d6 >= 0.0 && d5 <= d6) {
        closest_out = c;
        return dot3(p - c, p - c);
    }
    const double vb = d5 * d2 - d1 * d6;
    if (vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0) {
        const double w = d2 / std::max(1e-18, d2 - d6);
        closest_out = a + w * ac;
        return dot3(p - closest_out, p - closest_out);
    }
    const double va = d3 * d6 - d5 * d4;
    if (va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0) {
        const double w = (d4 - d3) / std::max(1e-18, (d4 - d3) + (d5 - d6));
        closest_out = b + w * (c - b);
        return dot3(p - closest_out, p - closest_out);
    }
    const double denom = 1.0 / std::max(1e-18, va + vb + vc);
    const double v = vb * denom;
    const double w = vc * denom;
    closest_out = a + v * ab + w * ac;
    return dot3(p - closest_out, p - closest_out);
}

// Exact closed-triangle winding number using Van Oosterom & Strackee solid angle formula.
double closed_mesh_winding_number(
    const Vec3d &p,
    const std::vector<Vec3d> &tv0,
    const std::vector<Vec3d> &tv1,
    const std::vector<Vec3d> &tv2) {
    double omega_sum = 0.0;
    const std::size_t n = tv0.size();
    for (std::size_t t = 0; t < n; ++t) {
        const Vec3d a = tv0[t] - p;
        const Vec3d b = tv1[t] - p;
        const Vec3d c = tv2[t] - p;
        const double la = norm3(a), lb = norm3(b), lc = norm3(c);
        if (la < 1e-12 || lb < 1e-12 || lc < 1e-12) return 1.0;
        const double det = dot3(a, cross3(b, c));
        const double denom = la * lb * lc + dot3(a, b) * lc + dot3(b, c) * la + dot3(c, a) * lb;
        omega_sum += 2.0 * std::atan2(det, denom);
    }
    return omega_sum / (4.0 * kPi);
}

std::uint64_t fnv1a_bytes(const void *data, std::size_t bytes, std::uint64_t seed = 14695981039346656037ULL) {
    const auto *ptr = static_cast<const std::uint8_t *>(data);
    std::uint64_t h = seed;
    for (std::size_t i = 0; i < bytes; ++i) {
        h ^= static_cast<std::uint64_t>(ptr[i]);
        h *= 1099511628211ULL;
    }
    return h;
}

struct CutCellMomentumAssembly {
    double ext_residual_n = 0.0;      // Extensive force balance R = F_other + F_press + rho*V_fluid*b [N]
    double accel_residual_m_s2 = 0.0; // Physical acceleration residual r = R / (rho * V_fluid) [m/s^2]
    double precond_update_m_s = 0.0;  // Unrelaxed increment delta_u = (R/rho) / (V_stab/dt_pseudo + diag_ext) [m/s]
    double d_p_coeff = 0.0;           // SIMPLE pressure-correction coeff d_p = urf_u * V_fluid / (rho * (V_stab/dt_pseudo + diag_ext)) [m^3 s / kg]
};

/// Shared production assembly separating physical extensive balance on V_fluid from preconditioner stabilization V_stab.
CutCellMomentumAssembly assemble_cutcell_momentum_step(
    double v_full,
    double v_fluid,
    double rho,
    double f_other_ext_n,
    double f_press_ext_n,
    double b_m_s2,
    double diag_ext_m3_s,
    double dt_pseudo_s,
    double urf_u,
    double small_cell_floor_frac,
    bool use_consistent_volume_precond) {
    CutCellMomentumAssembly out;
    const double vf = std::max(1e-18, v_fluid);
    const double r = std::max(1e-12, rho);
    const double c_vol = std::clamp(small_cell_floor_frac, 0.0, 1.0);
    const double v_stab = std::max(c_vol * std::max(1e-18, v_full), vf);
    const double dt_s = std::max(1e-12, dt_pseudo_s);
    if (use_consistent_volume_precond) {
        out.ext_residual_n = f_other_ext_n + f_press_ext_n + r * vf * b_m_s2;
        out.accel_residual_m_s2 = out.ext_residual_n / (r * vf);
        const double denom_ext = v_stab / dt_s + std::max(0.0, diag_ext_m3_s);
        out.precond_update_m_s = (out.ext_residual_n / r) / denom_ext;
        out.d_p_coeff = urf_u * vf / (r * denom_ext);
    } else {
        // Legacy reproduction path exhibiting inconsistent 0.25 vs 0.20 vs 1.0 volume divisors
        const double v_m = std::max(0.25 * std::max(1e-18, v_full), vf);
        const double v_p = std::max(0.20 * std::max(1e-18, v_full), vf);
        const double r_mod = (f_other_ext_n / (r * v_m)) + (f_press_ext_n / (r * v_p)) + b_m_s2;
        out.ext_residual_n = r * v_m * r_mod;
        out.accel_residual_m_s2 = r_mod;
        const double denom_mod = 1.0 + (std::max(0.0, diag_ext_m3_s) / v_m) * dt_s;
        out.precond_update_m_s = dt_s * r_mod / denom_mod;
        out.d_p_coeff = urf_u * dt_s / (r * denom_mod);
    }
    return out;
}

Vec3d solve_weighted_lsq_grad(
    const std::vector<std::pair<Vec3d, double>> &samples,
    const Vec3d &fallback) {
    if (samples.size() < 3) return fallback;
    double a[3][3]{};
    double rhs[3]{};
    for (const auto &[d, dv] : samples) {
        const double d2 = dot3(d, d);
        if (d2 <= 1e-22) continue;
        const double w = 1.0 / d2;
        a[0][0] += w * d.x * d.x; a[0][1] += w * d.x * d.y; a[0][2] += w * d.x * d.z;
        a[1][0] += w * d.y * d.x; a[1][1] += w * d.y * d.y; a[1][2] += w * d.y * d.z;
        a[2][0] += w * d.z * d.x; a[2][1] += w * d.z * d.y; a[2][2] += w * d.z * d.z;
        rhs[0] += w * d.x * dv;
        rhs[1] += w * d.y * dv;
        rhs[2] += w * d.z * dv;
    }
    const double det =
        a[0][0] * (a[1][1] * a[2][2] - a[1][2] * a[2][1]) -
        a[0][1] * (a[1][0] * a[2][2] - a[1][2] * a[2][0]) +
        a[0][2] * (a[1][0] * a[2][1] - a[1][1] * a[2][0]);
    const double tr = a[0][0] + a[1][1] + a[2][2];
    if (!std::isfinite(det) || tr <= 1e-20 || std::abs(det) <= 1e-4 * (tr * tr * tr) / 27.0) {
        return fallback;
    }
    const double inv_det = 1.0 / det;
    const double gx = inv_det * (
        rhs[0] * (a[1][1] * a[2][2] - a[1][2] * a[2][1]) -
        a[0][1] * (rhs[1] * a[2][2] - a[1][2] * rhs[2]) +
        a[0][2] * (rhs[1] * a[2][1] - a[1][1] * rhs[2]));
    const double gy = inv_det * (
        a[0][0] * (rhs[1] * a[2][2] - a[1][2] * rhs[2]) -
        rhs[0] * (a[1][0] * a[2][2] - a[1][2] * a[2][0]) +
        a[0][2] * (a[1][0] * rhs[2] - rhs[1] * a[2][0]));
    const double gz = inv_det * (
        a[0][0] * (a[1][1] * rhs[2] - rhs[1] * a[2][1]) -
        a[0][1] * (a[1][0] * rhs[2] - rhs[1] * a[2][0]) +
        rhs[0] * (a[1][0] * a[2][1] - a[1][1] * a[2][0]));
    if (!std::isfinite(gx) || !std::isfinite(gy) || !std::isfinite(gz)) return fallback;
    return {gx, gy, gz};
}

} // namespace

CutCellForceBalanceCheck evaluate_production_cutcell_momentum_fixture(
    double v_full_m3,
    double v_fluid_m3,
    double rho_kg_m3,
    double f_other_n,
    double f_press_n,
    double b_m_s2,
    double diag_ext_m3_s,
    bool use_consistent_volume_precond,
    double dt_pseudo_s,
    double small_cell_floor_frac) {
    const auto ev = assemble_cutcell_momentum_step(
        v_full_m3, v_fluid_m3, rho_kg_m3, f_other_n, f_press_n, b_m_s2,
        diag_ext_m3_s, dt_pseudo_s, 0.65, small_cell_floor_frac, use_consistent_volume_precond);
    CutCellForceBalanceCheck out;
    out.v_full_m3 = v_full_m3;
    out.v_fluid_m3 = v_fluid_m3;
    out.extensive_residual_n = ev.ext_residual_n;
    out.accel_residual_m_s2 = ev.accel_residual_m_s2;
    out.precond_update_m_s = ev.precond_update_m_s;
    out.d_p_coeff = ev.d_p_coeff;
    const double scale = std::max(1.0, std::abs(f_other_n) + std::abs(f_press_n) + std::abs(rho_kg_m3 * v_fluid_m3 * b_m_s2));
    out.fixed_point_preserved = (std::abs(ev.ext_residual_n - (f_other_n + f_press_n + rho_kg_m3 * v_fluid_m3 * b_m_s2)) <= 1e-12 * scale) &&
                                ((std::abs(ev.precond_update_m_s) <= 1e-14 * scale) == (std::abs(ev.ext_residual_n) <= 1e-14 * scale));
    return out;
}

PressureCorrectionPairCheck evaluate_production_pressure_correction_pair(
    double phi_star_m3_s,
    double d_f_m3_pa_s) {
    PressureCorrectionPairCheck out;
    out.phi_star_m3_s = phi_star_m3_s;
    out.d_f_m3_pa_s = d_f_m3_pa_s;
    if (d_f_m3_pa_s > 0.0 && std::isfinite(d_f_m3_pa_s)) {
        out.dp_prime_pa = phi_star_m3_s / d_f_m3_pa_s;
        out.phi_prime_m3_s = -d_f_m3_pa_s * out.dp_prime_pa;
        out.phi_corrected_m3_s = phi_star_m3_s + out.phi_prime_m3_s;
    }
    return out;
}

ViscousCfdResult solve_viscous_3d_cfd(
    const std::vector<std::array<float, 3>> &verts,
    const std::vector<std::uint32_t> &indices,
    const ViscousCfdConfig &cfg) {
    const auto t_solve_start = std::chrono::steady_clock::now();
    ViscousCfdResult res;
    // Axis alignment reads triangle vertices before surface classification.
    if ((!cfg.disable_immersed_solid && (verts.empty() || indices.size() < 6)) ||
        indices.size() % 3 != 0 ||
        std::any_of(indices.begin(), indices.end(), [&](auto index) { return index >= verts.size(); })) {
        res.mesh_status = MeshStatus::INVALID_SURFACE;
        res.termination_reason = "INVALID_MESH";
        return res;
    }
    if (!std::isfinite(cfg.airspeed_m_s) || !std::isfinite(cfg.air_density_kg_m3) ||
        !std::isfinite(cfg.temperature_k) || !std::isfinite(cfg.alpha_deg) ||
        !std::isfinite(cfg.beta_deg) || !std::isfinite(cfg.chord_ref_m) ||
        !std::isfinite(cfg.ref_area_m2) || cfg.airspeed_m_s < 0.0 ||
        cfg.air_density_kg_m3 <= 0.0 || cfg.temperature_k <= 0.0) {
        res.nonfinite_detected = !std::isfinite(cfg.airspeed_m_s) || !std::isfinite(cfg.air_density_kg_m3) ||
                                 !std::isfinite(cfg.temperature_k);
        res.termination_reason = "INVALID_INPUT";
        return res;
    }
    for (const auto &v : verts) {
        if (!std::isfinite(v[0]) || !std::isfinite(v[1]) || !std::isfinite(v[2])) {
            res.nonfinite_detected = true;
            res.termination_reason = "NONFINITE_MESH";
            return res;
        }
    }

    auto count_clamp = [&res](double raw, double clamped) {
        if (std::abs(raw - clamped) > 1e-12) ++res.clamp_activations;
        return clamped;
    };

    const bool use_custom_axes = cfg.use_custom_axis_coords &&
                                 cfg.custom_x_coords_m.size() >= 7 &&
                                 cfg.custom_y_coords_m.size() >= 7 &&
                                 cfg.custom_z_coords_m.size() >= 7;
    const int raw_nx = use_custom_axes ? static_cast<int>(cfg.custom_x_coords_m.size()) - 1 : cfg.nx;
    const int raw_ny = use_custom_axes ? static_cast<int>(cfg.custom_y_coords_m.size()) - 1 : cfg.ny;
    const int raw_nz = use_custom_axes ? static_cast<int>(cfg.custom_z_coords_m.size()) - 1 : cfg.nz;
    const int nx = static_cast<int>(count_clamp(static_cast<double>(raw_nx), static_cast<double>(std::clamp(raw_nx, 6, 192))));
    const int ny = static_cast<int>(count_clamp(static_cast<double>(raw_ny), static_cast<double>(std::clamp(raw_ny, 6, 128))));
    const int nz = static_cast<int>(count_clamp(static_cast<double>(raw_nz), static_cast<double>(std::clamp(raw_nz, 6, 128))));
    res.nx = nx;
    res.ny = ny;
    res.nz = nz;
    const int n_cells = nx * ny * nz;
    res.total_cells = n_cells;

    switch (cfg.closure) {
    case ViscousClosureMode::Laminar:
        res.closure_name = "Laminar_NS";
        res.requested_closure = "Laminar";
        res.executed_closure = "Laminar";
        res.turbulence_model_label = "None_Laminar";
        res.turbulence_equation_status = "NotSolved_Laminar";
        res.eddy_viscosity_enabled = false;
        res.wall_treatment_label = (cfg.boundary_mode == ViscousBoundaryMode::HydrostaticClosedBox)
                                       ? "NoSlip_Quiescent_ClosedBox_Walls"
                                       : "NoSlip_Viscous_Wall_Direct";
        res.wall_function_active = false;
        res.y_plus_applicable = false;
        break;
    case ViscousClosureMode::RANS_KW_SST:
        res.closure_name = "RANS_kOmega_SST";
        res.requested_closure = "RANS_KW_SST";
        res.executed_closure = "RANS_KW_SST";
        res.turbulence_model_label = "Menter_SST_2003_WallFunc";
        res.turbulence_equation_status = "Solved_Menter_SST_2003";
        res.turbulence_caveat = "Screening_SST2003_With_SpaldingWallFunc_SubjectToGridResolution";
        res.eddy_viscosity_enabled = true;
        res.wall_treatment_label = "Spalding_Wall_Function";
        res.wall_function_active = true;
        res.y_plus_applicable = true;
        break;
    case ViscousClosureMode::DDES_SST:
        res.closure_name = "DDES_Hybrid_RANS_LES";
        res.requested_closure = "DDES_SST";
        res.executed_closure = "DDES_SST";
        res.turbulence_model_label = "Menter_SST_2003_DDES";
        res.turbulence_equation_status = "Solved_DDES_SST_2003";
        res.turbulence_caveat = "Unqualified_Screening_Hybrid_DDES_DependsOnSpanwiseAndWakeGrid";
        res.eddy_viscosity_enabled = true;
        res.wall_treatment_label = "Spalding_Wall_Function_DDES";
        res.wall_function_active = true;
        res.y_plus_applicable = true;
        break;
    case ViscousClosureMode::LES_Smagorinsky:
        res.closure_name = "LES_Smagorinsky";
        res.requested_closure = "LES_Smagorinsky";
        res.executed_closure = "LES_Smagorinsky";
        res.turbulence_model_label = "Smagorinsky_SGS_VanDriest";
        res.turbulence_equation_status = "Algebraic_Smagorinsky_SGS";
        res.turbulence_caveat = "Unqualified_Algebraic_Smagorinsky_NotWallResolvedLES";
        res.eddy_viscosity_enabled = true;
        res.wall_treatment_label = "VanDriest_Damped_Direct";
        res.wall_function_active = true;
        res.y_plus_applicable = true;
        break;
    }
    switch (cfg.boundary_mode) {
    case ViscousBoundaryMode::ExternalAeroSlipFarfield: res.boundary_condition_label = "ExternalAeroSlipFarfield"; break;
    case ViscousBoundaryMode::BoxDirichletFarfield: res.boundary_condition_label = "BoxDirichletFarfield"; break;
    case ViscousBoundaryMode::ChannelCouette: res.boundary_condition_label = "ChannelCouette"; break;
    case ViscousBoundaryMode::ChannelPoiseuille: res.boundary_condition_label = "ChannelPoiseuille"; break;
    case ViscousBoundaryMode::HydrostaticClosedBox: res.boundary_condition_label = "HydrostaticClosedBox"; break;
    }

    auto cid = [ny, nz](int i, int j, int k) -> int { return (i * ny + j) * nz + k; };

    // 1. Geometry integrity & domain grid construction (stretched tensor-product when requested)
    Vec3d bmin{1e9, 1e9, 1e9}, bmax{-1e9, -1e9, -1e9};
    if (verts.empty() && cfg.custom_domain_bounds) {
        if (cfg.stretch_farfield_grid) {
            for (int d_ax = 0; d_ax < 3; ++d_ax) {
                const double lo = cfg.custom_dom_min_m[d_ax], hi = cfg.custom_dom_max_m[d_ax];
                const double span = hi - lo;
                if (d_ax == 0) { bmin.x = lo + 0.35 * span; bmax.x = lo + 0.65 * span; }
                if (d_ax == 1) { bmin.y = lo + 0.35 * span; bmax.y = lo + 0.65 * span; }
                if (d_ax == 2) { bmin.z = lo + 0.35 * span; bmax.z = lo + 0.65 * span; }
            }
        } else {
            bmin = {cfg.custom_dom_min_m[0], cfg.custom_dom_min_m[1], cfg.custom_dom_min_m[2]};
            bmax = {cfg.custom_dom_max_m[0], cfg.custom_dom_max_m[1], cfg.custom_dom_max_m[2]};
        }
    } else {
        for (const auto &v : verts) {
            bmin.x = std::min(bmin.x, static_cast<double>(v[0]));
            bmin.y = std::min(bmin.y, static_cast<double>(v[1]));
            bmin.z = std::min(bmin.z, static_cast<double>(v[2]));
            bmax.x = std::max(bmax.x, static_cast<double>(v[0]));
            bmax.y = std::max(bmax.y, static_cast<double>(v[1]));
            bmax.z = std::max(bmax.z, static_cast<double>(v[2]));
        }
    }
    const double lx_b = std::max(0.08, bmax.x - bmin.x);
    const double ly_b = std::max(0.08, bmax.y - bmin.y);
    const double lz_b = std::max(0.06, bmax.z - bmin.z);

    const double pad_up_x = std::max(0.1, cfg.dom_pad_upstream_x_mult) * lx_b;
    const double pad_dn_x = std::max(0.1, cfg.dom_pad_downstream_x_mult) * lx_b;
    const double pad_y = std::max(0.1, cfg.dom_pad_y_mult) * ly_b;
    const double pad_z = std::max(cfg.stretch_farfield_grid ? (0.5 * cfg.dom_pad_z_mult * lx_b) : (1.25 * lz_b),
                                  cfg.dom_pad_z_mult * lx_b);
    Vec3d dom_min{bmin.x - pad_dn_x, bmin.y - pad_y, bmin.z - pad_z};
    Vec3d dom_max{bmax.x + pad_up_x, bmax.y + pad_y, bmax.z + pad_z};
    if (cfg.custom_domain_bounds) {
        dom_min = {cfg.custom_dom_min_m[0], cfg.custom_dom_min_m[1], cfg.custom_dom_min_m[2]};
        dom_max = {cfg.custom_dom_max_m[0], cfg.custom_dom_max_m[1], cfg.custom_dom_max_m[2]};
    }

    const bool have_exact_custom_axes = use_custom_axes &&
                                        (static_cast<int>(cfg.custom_x_coords_m.size()) == nx + 1) &&
                                        (static_cast<int>(cfg.custom_y_coords_m.size()) == ny + 1) &&
                                        (static_cast<int>(cfg.custom_z_coords_m.size()) == nz + 1);
    std::vector<double> xs = have_exact_custom_axes
                                 ? cfg.custom_x_coords_m
                                 : build_stretched_axis(dom_min.x, bmin.x, bmax.x, dom_max.x, nx, cfg.stretch_farfield_grid);
    std::vector<double> ys = have_exact_custom_axes
                                 ? cfg.custom_y_coords_m
                                 : build_stretched_axis(dom_min.y, bmin.y, bmax.y, dom_max.y, ny, cfg.stretch_farfield_grid);
    std::vector<double> zs = have_exact_custom_axes
                                 ? cfg.custom_z_coords_m
                                 : build_stretched_axis(dom_min.z, bmin.z, bmax.z, dom_max.z, nz, cfg.stretch_farfield_grid);
    if (!have_exact_custom_axes && cfg.align_axes_to_thin_features && !verts.empty()) {
        std::array<std::vector<std::array<double, 2>>, 3> comp_spans;
        const bool have_sids = (cfg.tri_solid_ids.size() == (indices.size() / 3));
        std::map<int, std::array<Vec3d, 2>> cboxes;
        for (std::size_t ti = 0; ti + 2 < indices.size(); ti += 3) {
            const int sid = have_sids ? cfg.tri_solid_ids[ti / 3] : 0;
            auto it = cboxes.find(sid);
            if (it == cboxes.end()) {
                it = cboxes.emplace(sid, std::array<Vec3d, 2>{
                    Vec3d{1e30, 1e30, 1e30}, Vec3d{-1e30, -1e30, -1e30}}).first;
            }
            for (int k = 0; k < 3; ++k) {
                const auto &vp = verts[indices[ti + k]];
                it->second[0].x = std::min<double>(it->second[0].x, vp[0]);
                it->second[0].y = std::min<double>(it->second[0].y, vp[1]);
                it->second[0].z = std::min<double>(it->second[0].z, vp[2]);
                it->second[1].x = std::max<double>(it->second[1].x, vp[0]);
                it->second[1].y = std::max<double>(it->second[1].y, vp[1]);
                it->second[1].z = std::max<double>(it->second[1].z, vp[2]);
            }
        }
        for (const auto &kv : cboxes) {
            comp_spans[0].push_back({kv.second[0].x, kv.second[1].x});
            comp_spans[1].push_back({kv.second[0].y, kv.second[1].y});
            comp_spans[2].push_back({kv.second[0].z, kv.second[1].z});
        }
        comp_spans[0].push_back({bmin.x, bmax.x});
        comp_spans[1].push_back({bmin.y, bmax.y});
        comp_spans[2].push_back({bmin.z, bmax.z});
        align_axis_coords_to_thin_spans(xs, comp_spans[0]);
        align_axis_coords_to_thin_spans(ys, comp_spans[1]);
        align_axis_coords_to_thin_spans(zs, comp_spans[2]);
    }
    if (have_exact_custom_axes) {
        dom_min = {xs.front(), ys.front(), zs.front()};
        dom_max = {xs.back(), ys.back(), zs.back()};
    }

    std::vector<double> dxc(nx), dyc(ny), dzc(nz), xmid(nx), ymid(ny), zmid(nz);
    for (int i = 0; i < nx; ++i) { dxc[i] = xs[i + 1] - xs[i]; xmid[i] = 0.5 * (xs[i] + xs[i + 1]); }
    for (int j = 0; j < ny; ++j) { dyc[j] = ys[j + 1] - ys[j]; ymid[j] = 0.5 * (ys[j] + ys[j + 1]); }
    for (int k = 0; k < nz; ++k) { dzc[k] = zs[k + 1] - zs[k]; zmid[k] = 0.5 * (zs[k] + zs[k + 1]); }

    const double dx = *std::min_element(dxc.begin(), dxc.end());
    const double dy = *std::min_element(dyc.begin(), dyc.end());
    const double dz = *std::min_element(dzc.begin(), dzc.end());
    res.dx_m = (dom_max.x - dom_min.x) / static_cast<double>(nx);
    res.dy_m = (dom_max.y - dom_min.y) / static_cast<double>(ny);
    res.dz_m = (dom_max.z - dom_min.z) / static_cast<double>(nz);
    res.x_coords_m = xs;
    res.y_coords_m = ys;
    res.z_coords_m = zs;
    res.domain_min_m = {static_cast<float>(xs.front()), static_cast<float>(ys.front()), static_cast<float>(zs.front())};
    res.domain_max_m = {static_cast<float>(xs.back()), static_cast<float>(ys.back()), static_cast<float>(zs.back())};
    const AxisBoundsCheck ax_chk = validate_axis_and_bounds(
        xs, ys, zs, {xs.front(), ys.front(), zs.front()}, {xs.back(), ys.back(), zs.back()});
    res.axis_bounds_valid = ax_chk.valid;
    res.min_dx_m = ax_chk.min_dx; res.max_dx_m = ax_chk.max_dx; res.avg_dx_m = ax_chk.avg_dx;
    res.min_dy_m = ax_chk.min_dy; res.max_dy_m = ax_chk.max_dy; res.avg_dy_m = ax_chk.avg_dy;
    res.min_dz_m = ax_chk.min_dz; res.max_dz_m = ax_chk.max_dz; res.avg_dz_m = ax_chk.avg_dz;
    res.bg_total_vol_m3 = ax_chk.sum_dx * ax_chk.sum_dy * ax_chk.sum_dz;
    res.solid_contained_in_domain = !verts.empty() &&
        (bmin.x > xs.front() && bmax.x < xs.back() &&
         bmin.y > ys.front() && bmax.y < ys.back() &&
         bmin.z > zs.front() && bmax.z < zs.back());
    if (!ax_chk.valid) {
        res.valid = false;
        res.mesh_status = MeshStatus::GEOMETRY_UNRESOLVED;
        res.mesh_mapping_error = ax_chk.error;
        res.termination_reason = "AXIS_BOUNDS_INVALID";
        return res;
    }
    const double h_min = std::min({dx, dy, dz});
    const double cell_vol = res.dx_m * res.dy_m * res.dz_m;
    const double delta_les = std::cbrt(cell_vol);

    // 2. Geometry surface integrity & Path B Cut-Cell vs explicit Staircase discretization
    std::vector<uint8_t> solid(n_cells, 0);
    std::vector<double> alpha_cell(n_cells, 1.0);
    std::vector<double> cell_vfull(n_cells, 0.0), cell_vfluid(n_cells, 0.0);
    std::vector<double> beta_xp(n_cells, 1.0), beta_xm(n_cells, 1.0);
    std::vector<double> beta_yp(n_cells, 1.0), beta_ym(n_cells, 1.0);
    std::vector<double> beta_zp(n_cells, 1.0), beta_zm(n_cells, 1.0);
    std::vector<Vec3d> cell_ctr(n_cells), wall_ctr(n_cells), gp_c(n_cells, Vec3d{0.0, 0.0, 0.0});
    std::vector<Vec3d> fctr_xp(n_cells), fctr_xm(n_cells), fctr_yp(n_cells), fctr_ym(n_cells), fctr_zp(n_cells), fctr_zm(n_cells);
    std::vector<double> farea_xp(n_cells, 0.0), farea_xm(n_cells, 0.0), farea_yp(n_cells, 0.0),
                        farea_ym(n_cells, 0.0), farea_zp(n_cells, 0.0), farea_zm(n_cells, 0.0);
    std::vector<double> wall_farea(n_cells, 0.0);
    std::vector<Vec3d> wall_svec(n_cells, Vec3d{0.0, 0.0, 0.0});
    std::vector<Vec3d> wall_mx(n_cells, Vec3d{0.0, 0.0, 0.0}),
                       wall_my(n_cells, Vec3d{0.0, 0.0, 0.0}),
                       wall_mz(n_cells, Vec3d{0.0, 0.0, 0.0});
    std::vector<Vec3d> wall_normal(n_cells, Vec3d{0.0, 0.0, 1.0});
    std::vector<double> wall_dist(n_cells, 10.0 * lx_b);
    struct CellWallPatch {
        Vec3d fc{};
        Vec3d n_fl{};
        double area_m2 = 0.0;
        double y_norm_m = 1e-6;
        bool use_gp_extrap = true;
    };
    std::vector<std::vector<CellWallPatch>> cell_walls(n_cells);

    for (int i = 0; i < nx; ++i) {
        for (int j = 0; j < ny; ++j) {
            for (int k = 0; k < nz; ++k) {
                const int id = cid(i, j, k);
                cell_vfull[id] = dxc[i] * dyc[j] * dzc[k];
                cell_vfluid[id] = cell_vfull[id];
                cell_ctr[id] = {xmid[i], ymid[j], zmid[k]};
                wall_ctr[id] = cell_ctr[id];
                fctr_xp[id] = {xs[i + 1], ymid[j], zmid[k]};
                fctr_xm[id] = {xs[i],     ymid[j], zmid[k]};
                fctr_yp[id] = {xmid[i], ys[j + 1], zmid[k]};
                fctr_ym[id] = {xmid[i], ys[j],     zmid[k]};
                fctr_zp[id] = {xmid[i], ymid[j], zs[k + 1]};
                fctr_zm[id] = {xmid[i], ymid[j], zs[k]};
            }
        }
    }

    const std::size_t n_tris = indices.size() / 3;
    std::vector<Vec3d> tri_ctrs(n_tris), tri_nrms(n_tris), tv0(n_tris), tv1(n_tris), tv2(n_tris);
    for (std::size_t t = 0; t < n_tris; ++t) {
        const std::uint32_t i0 = indices[3 * t];
        const std::uint32_t i1 = indices[3 * t + 1];
        const std::uint32_t i2 = indices[3 * t + 2];
        if (i0 >= verts.size() || i1 >= verts.size() || i2 >= verts.size()) continue;
        tv0[t] = {verts[i0][0], verts[i0][1], verts[i0][2]};
        tv1[t] = {verts[i1][0], verts[i1][1], verts[i1][2]};
        tv2[t] = {verts[i2][0], verts[i2][1], verts[i2][2]};
        tri_ctrs[t] = (1.0 / 3.0) * (tv0[t] + tv1[t] + tv2[t]);
        const Vec3d cr = cross3(tv1[t] - tv0[t], tv2[t] - tv0[t]);
        const double nl = norm3(cr);
        tri_nrms[t] = (nl > 1e-12) ? ((1.0 / nl) * cr) : Vec3d{0.0, 0.0, 1.0};
    }

    const bool active_cut_cells = (!cfg.disable_immersed_solid && n_tris > 0 &&
                                   cfg.use_cut_cells && !cfg.use_staircase_legacy);
    ConformalCfdMesh cut_cmesh;
    int solid_cnt = 0;

    if (!cfg.disable_immersed_solid && n_tris == 0 &&
        cfg.boundary_mode == ViscousBoundaryMode::ExternalAeroSlipFarfield) {
        res.valid = false;
        res.numerical_admissibility_ok = false;
        res.mesh_status = MeshStatus::INVALID_SURFACE;
        res.mesh_mapping_error = "MISSING_IMMERSED_SOLID_GEOMETRY";
        res.termination_reason = "MISSING_IMMERSED_SOLID_GEOMETRY";
        res.elapsed_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t_solve_start).count();
        return res;
    }

    if (cfg.disable_immersed_solid || n_tris == 0) {
        res.mesh_status = MeshStatus::OK;
        res.mesh_type_label = "Structured_Tensor_FVM_DomainOnly";
        res.mesh_mapping_verified = true;
        res.represented_solid_volume_m3 = 0.0;
        res.represented_fluid_volume_m3 = res.bg_total_vol_m3;
        res.mapped_fluid_vol_m3 = res.bg_total_vol_m3;
        res.volume_partition_residual_rel = 0.0;
    } else if (active_cut_cells) {
        res.mesh_type_label = "Conservative_CutCell";
        CutCellMeshConfig ccfg;
        ccfg.nx = nx;
        ccfg.ny = ny;
        ccfg.nz = nz;
        ccfg.use_cut_cells = true;
        ccfg.allow_overlapping_multi_part = cfg.allow_overlapping_multi_part;
        ccfg.cluster_to_body = cfg.stretch_farfield_grid;
        ccfg.use_custom_bounds = true;
        ccfg.dom_min_m = {dom_min.x, dom_min.y, dom_min.z};
        ccfg.dom_max_m = {dom_max.x, dom_max.y, dom_max.z};
        if (have_exact_custom_axes || cfg.align_axes_to_thin_features) {
            ccfg.use_custom_axis_coords = true;
            ccfg.custom_x_coords_m = xs;
            ccfg.custom_y_coords_m = ys;
            ccfg.custom_z_coords_m = zs;
        }
        ccfg.align_axes_to_thin_features = cfg.align_axes_to_thin_features;
        ccfg.farfield_riemann_all_sides = (cfg.boundary_mode == ViscousBoundaryMode::BoxDirichletFarfield ||
                                           cfg.boundary_mode == ViscousBoundaryMode::HydrostaticClosedBox);
        ccfg.flow_from_pos_x = true;
        ccfg.tri_solid_ids = cfg.tri_solid_ids;
        cut_cmesh = build_cutcell_cfd_mesh(verts, indices, {}, ccfg);
        res.mesh_status = cut_cmesh.mesh_status;
        res.surface_diag = cut_cmesh.surface_diag;
        // Retain domain diagnostics on rejection without claiming that a flow field exists.
        res.cut_cells = cut_cmesh.cut_cells;
        res.actual_bl_prism_cells = cut_cmesh.prism_bl_cells;
        res.represented_solid_volume_m3 = cut_cmesh.represented_solid_volume_m3;
        res.represented_fluid_volume_m3 = cut_cmesh.represented_fluid_volume_m3;
        res.represented_wall_area_m2 = cut_cmesh.represented_wall_area_m2;
        res.discretized_cutcell_solid_volume_m3 = cut_cmesh.discretized_cutcell_solid_volume_m3;
        res.subcell_solid_volume_m3 = cut_cmesh.subcell_solid_volume_m3;
        res.total_component_count = cut_cmesh.total_component_count;
        res.unresolved_component_count = cut_cmesh.unresolved_component_count;
        res.fluid_region_count = cut_cmesh.fluid_region_count;
        res.source_solid_ids = cut_cmesh.component_solid_ids;
        for (const int component : cut_cmesh.unresolved_component_ids) {
            const int solid_id = cut_cmesh.component_solid_ids[component];
            if (solid_id > 0) res.unresolved_solid_ids.push_back(solid_id);
        }
        auto &unresolved = res.unresolved_solid_ids;
        std::sort(unresolved.begin(), unresolved.end());
        unresolved.erase(std::unique(unresolved.begin(), unresolved.end()), unresolved.end());
        res.split_cell_fragments_detected = cut_cmesh.split_cell_fragments_detected;
        res.split_grid_bricks_sample = cut_cmesh.split_grid_bricks_sample;
        res.geometry_accuracy_status = cut_cmesh.geometry_accuracy_status;
        res.volume_error_rel = cut_cmesh.volume_error_rel;
        res.area_error_rel = cut_cmesh.area_error_rel;
        res.max_closure_error = cut_cmesh.max_closure_error;

        if (!cut_cmesh.valid || cut_cmesh.mesh_status != MeshStatus::OK) {
            res.valid = false;
            res.mesh_mapping_error = cut_cmesh.status_detail;
            res.termination_reason = std::string(mesh_status_name(cut_cmesh.mesh_status)) +
                                     (cut_cmesh.status_detail.empty() ? "" : (":" + cut_cmesh.status_detail));
            res.elapsed_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t_solve_start).count();
            return res;
        }

        std::fill(solid.begin(), solid.end(), 1);
        std::fill(alpha_cell.begin(), alpha_cell.end(), 0.0);
        std::fill(cell_vfluid.begin(), cell_vfluid.end(), 0.0);
        std::fill(beta_xp.begin(), beta_xp.end(), 0.0);
        std::fill(beta_xm.begin(), beta_xm.end(), 0.0);
        std::fill(beta_yp.begin(), beta_yp.end(), 0.0);
        std::fill(beta_ym.begin(), beta_ym.end(), 0.0);
        std::fill(beta_zp.begin(), beta_zp.end(), 0.0);
        std::fill(beta_zm.begin(), beta_zm.end(), 0.0);

        auto find_idx = [](const std::vector<double> &ax, double val) {
            auto it = std::upper_bound(ax.begin(), ax.end(), val);
            int idx = static_cast<int>(it - ax.begin()) - 1;
            return std::clamp(idx, 0, static_cast<int>(ax.size()) - 2);
        };
        std::vector<std::array<int, 3>> cmesh_ijk(cut_cmesh.cells.size());
        std::vector<std::uint8_t> mapped_seen(n_cells, 0);
        int mapped_cnt = 0;
        double mapped_vol_sum = 0.0;
        const bool have_exact_ijk = (cut_cmesh.cell_grid_ijk.size() == cut_cmesh.cells.size());
        for (std::size_t ci = 0; ci < cut_cmesh.cells.size(); ++ci) {
            const auto &oc = cut_cmesh.cells[ci];
            const int i = have_exact_ijk ? cut_cmesh.cell_grid_ijk[ci][0] : find_idx(xs, oc.centroid_m[0]);
            const int j = have_exact_ijk ? cut_cmesh.cell_grid_ijk[ci][1] : find_idx(ys, oc.centroid_m[1]);
            const int k = have_exact_ijk ? cut_cmesh.cell_grid_ijk[ci][2] : find_idx(zs, oc.centroid_m[2]);
            if (i < 0 || i >= nx || j < 0 || j >= ny || k < 0 || k >= nz) {
                res.valid = false;
                res.mesh_mapping_verified = false;
                res.mesh_mapping_error = "CUTCELL_IJK_OUT_OF_RANGE";
                res.mesh_status = MeshStatus::GEOMETRY_UNRESOLVED;
                res.termination_reason = res.mesh_mapping_error;
                return res;
            }
            cmesh_ijk[ci] = {i, j, k};
            const int gid = cid(i, j, k);
            if (mapped_seen[gid]) {
                res.valid = false;
                res.mesh_mapping_verified = false;
                res.mesh_mapping_error = "DUPLICATE_CUTCELL_TO_BG_MAPPING";
                res.mesh_status = MeshStatus::UNSUPPORTED_GEOMETRY;
                res.termination_reason = res.mesh_mapping_error;
                return res;
            }
            mapped_seen[gid] = 1;
            ++mapped_cnt;
            solid[gid] = 0;
            alpha_cell[gid] = (ci < cut_cmesh.cell_vol_frac.size()) ? cut_cmesh.cell_vol_frac[ci] : 1.0;
            cell_vfluid[gid] = std::max(1e-16, oc.volume_m3);
            cell_ctr[gid] = {oc.centroid_m[0], oc.centroid_m[1], oc.centroid_m[2]};
            if (alpha_cell[gid] < 0.25) ++res.small_cut_cells_alpha_lt_025;
            res.min_cut_alpha = std::min(res.min_cut_alpha, alpha_cell[gid]);
            mapped_vol_sum += oc.volume_m3;
            if (ci < cut_cmesh.cell_wall_dist_m.size()) {
                wall_dist[gid] = std::max(1e-7, cut_cmesh.cell_wall_dist_m[ci]);
            }
            if (ci < cut_cmesh.cell_wall_normal.size()) {
                wall_normal[gid] = {cut_cmesh.cell_wall_normal[ci][0], cut_cmesh.cell_wall_normal[ci][1], cut_cmesh.cell_wall_normal[ci][2]};
            }
            if (ci < cut_cmesh.cell_wall_centroid_m.size()) {
                wall_ctr[gid] = {cut_cmesh.cell_wall_centroid_m[ci][0], cut_cmesh.cell_wall_centroid_m[ci][1], cut_cmesh.cell_wall_centroid_m[ci][2]};
            }
        }
        auto add_fc = [](Vec3d &sum_fc, double &sum_a, double &beta_dst, double area_m2, double full_area, const std::array<double, 3> &fc_m) {
            if (area_m2 <= 0.0) return;
            const double new_a = sum_a + area_m2;
            sum_fc = (1.0 / new_a) * (sum_a * sum_fc + area_m2 * Vec3d{fc_m[0], fc_m[1], fc_m[2]});
            sum_a = new_a;
            beta_dst += area_m2 / full_area;
        };
        // Accumulate physical open-face areas & centroids without silent clamping; verify 0 <= beta <= 1
        for (const auto &f : cut_cmesh.faces) {
            if (f.owner < 0 || f.owner >= static_cast<int>(cut_cmesh.cells.size())) continue;
            const auto [i0, j0, k0] = cmesh_ijk[f.owner];
            const int g0 = cid(i0, j0, k0);
            if (f.neighbor >= 0 && f.neighbor < static_cast<int>(cut_cmesh.cells.size())) {
                const auto [i1, j1, k1] = cmesh_ijk[f.neighbor];
                const int g1 = cid(i1, j1, k1);
                if (i1 == i0 + 1 && j1 == j0 && k1 == k0) {
                    const double fa = dyc[j0] * dzc[k0];
                    add_fc(fctr_xp[g0], farea_xp[g0], beta_xp[g0], f.area_m2, fa, f.centroid_m);
                    add_fc(fctr_xm[g1], farea_xm[g1], beta_xm[g1], f.area_m2, fa, f.centroid_m);
                } else if (i0 == i1 + 1 && j1 == j0 && k1 == k0) {
                    const double fa = dyc[j0] * dzc[k0];
                    add_fc(fctr_xm[g0], farea_xm[g0], beta_xm[g0], f.area_m2, fa, f.centroid_m);
                    add_fc(fctr_xp[g1], farea_xp[g1], beta_xp[g1], f.area_m2, fa, f.centroid_m);
                } else if (i1 == i0 && j1 == j0 + 1 && k1 == k0) {
                    const double fa = dxc[i0] * dzc[k0];
                    add_fc(fctr_yp[g0], farea_yp[g0], beta_yp[g0], f.area_m2, fa, f.centroid_m);
                    add_fc(fctr_ym[g1], farea_ym[g1], beta_ym[g1], f.area_m2, fa, f.centroid_m);
                } else if (i1 == i0 && j0 == j1 + 1 && k1 == k0) {
                    const double fa = dxc[i0] * dzc[k0];
                    add_fc(fctr_ym[g0], farea_ym[g0], beta_ym[g0], f.area_m2, fa, f.centroid_m);
                    add_fc(fctr_yp[g1], farea_yp[g1], beta_yp[g1], f.area_m2, fa, f.centroid_m);
                } else if (i1 == i0 && j1 == j0 && k1 == k0 + 1) {
                    const double fa = dxc[i0] * dyc[j0];
                    add_fc(fctr_zp[g0], farea_zp[g0], beta_zp[g0], f.area_m2, fa, f.centroid_m);
                    add_fc(fctr_zm[g1], farea_zm[g1], beta_zm[g1], f.area_m2, fa, f.centroid_m);
                } else if (i1 == i0 && j1 == j0 && k0 == k1 + 1) {
                    const double fa = dxc[i0] * dyc[j0];
                    add_fc(fctr_zm[g0], farea_zm[g0], beta_zm[g0], f.area_m2, fa, f.centroid_m);
                    add_fc(fctr_zp[g1], farea_zp[g1], beta_zp[g1], f.area_m2, fa, f.centroid_m);
                } else {
                    res.valid = false;
                    res.mesh_mapping_verified = false;
                    res.mesh_mapping_error = "NON_ADJACENT_FACE_CELL_PAIR";
                    res.mesh_status = MeshStatus::GEOMETRY_UNRESOLVED;
                    res.termination_reason = res.mesh_mapping_error;
                    return res;
                }
            } else if (f.patch == PolyPatchType::Wall) {
                wall_farea[g0] += f.area_m2;
                wall_svec[g0] = wall_svec[g0] + Vec3d{f.normal_area_m2[0], f.normal_area_m2[1], f.normal_area_m2[2]};
                const Vec3d fc_rel{f.centroid_m[0] - cell_ctr[g0].x,
                                   f.centroid_m[1] - cell_ctr[g0].y,
                                   f.centroid_m[2] - cell_ctr[g0].z};
                wall_mx[g0] = wall_mx[g0] + f.normal_area_m2[0] * fc_rel;
                wall_my[g0] = wall_my[g0] + f.normal_area_m2[1] * fc_rel;
                wall_mz[g0] = wall_mz[g0] + f.normal_area_m2[2] * fc_rel;
                if (f.area_m2 > 1e-16) {
                    const auto &oc_w = cut_cmesh.cells[f.owner];
                    const Vec3d n_fl{-f.normal_area_m2[0] / f.area_m2,
                                     -f.normal_area_m2[1] / f.area_m2,
                                     -f.normal_area_m2[2] / f.area_m2};
                    const Vec3d fc_w{f.centroid_m[0], f.centroid_m[1], f.centroid_m[2]};
                    const double y_norm = std::max(
                        1e-6, std::max(dot3(Vec3d{oc_w.centroid_m[0], oc_w.centroid_m[1], oc_w.centroid_m[2]} - fc_w, n_fl),
                                       wall_dist[g0]));
                    cell_walls[g0].push_back({fc_w, n_fl, f.area_m2, y_norm, true});
                }
            } else {
                const double ax = std::abs(f.normal_area_m2[0]);
                const double ay = std::abs(f.normal_area_m2[1]);
                const double az = std::abs(f.normal_area_m2[2]);
                if (ax >= ay && ax >= az) {
                    const double fa = dyc[j0] * dzc[k0];
                    if (f.normal_area_m2[0] < 0.0) add_fc(fctr_xm[g0], farea_xm[g0], beta_xm[g0], f.area_m2, fa, f.centroid_m);
                    else add_fc(fctr_xp[g0], farea_xp[g0], beta_xp[g0], f.area_m2, fa, f.centroid_m);
                } else if (ay >= ax && ay >= az) {
                    const double fa = dxc[i0] * dzc[k0];
                    if (f.normal_area_m2[1] < 0.0) add_fc(fctr_ym[g0], farea_ym[g0], beta_ym[g0], f.area_m2, fa, f.centroid_m);
                    else add_fc(fctr_yp[g0], farea_yp[g0], beta_yp[g0], f.area_m2, fa, f.centroid_m);
                } else {
                    const double fa = dxc[i0] * dyc[j0];
                    if (f.normal_area_m2[2] < 0.0) add_fc(fctr_zm[g0], farea_zm[g0], beta_zm[g0], f.area_m2, fa, f.centroid_m);
                    else add_fc(fctr_zp[g0], farea_zp[g0], beta_zp[g0], f.area_m2, fa, f.centroid_m);
                }
            }
        }
        for (int id = 0; id < n_cells; ++id) {
            if (solid[id]) {
                ++solid_cnt;
                continue;
            }
            const double bs[6]{beta_xp[id], beta_xm[id], beta_yp[id], beta_ym[id], beta_zp[id], beta_zm[id]};
            for (double bv : bs) {
                if (!std::isfinite(bv) || bv < -1e-6 || bv > 1.0 + 1e-4) {
                    res.valid = false;
                    res.mesh_mapping_verified = false;
                    res.mesh_mapping_error = "APERTURE_OUT_OF_RANGE";
                    res.mesh_status = MeshStatus::GEOMETRY_UNRESOLVED;
                    res.termination_reason = res.mesh_mapping_error;
                    return res;
                }
            }
            beta_xp[id] = std::min(1.0, std::max(0.0, beta_xp[id]));
            beta_xm[id] = std::min(1.0, std::max(0.0, beta_xm[id]));
            beta_yp[id] = std::min(1.0, std::max(0.0, beta_yp[id]));
            beta_ym[id] = std::min(1.0, std::max(0.0, beta_ym[id]));
            beta_zp[id] = std::min(1.0, std::max(0.0, beta_zp[id]));
            beta_zm[id] = std::min(1.0, std::max(0.0, beta_zm[id]));
        }
        res.mapped_fluid_vol_m3 = mapped_vol_sum;
        res.volume_partition_residual_rel =
            std::abs(res.bg_total_vol_m3 - (mapped_vol_sum + res.represented_solid_volume_m3)) /
            std::max(1e-18, res.bg_total_vol_m3);
        const bool counts_ok = (mapped_cnt == static_cast<int>(cut_cmesh.cells.size()));
        const bool vol_ok = std::abs(mapped_vol_sum - cut_cmesh.represented_fluid_volume_m3) <=
                            1e-6 * std::max(1.0, res.bg_total_vol_m3);
        if (!counts_ok || !vol_ok) {
            res.valid = false;
            res.mesh_mapping_verified = false;
            res.mesh_mapping_error = counts_ok ? "MAPPED_FLUID_VOLUME_MISMATCH" : "MAPPED_CELL_COUNT_MISMATCH";
            res.mesh_status = MeshStatus::GEOMETRY_UNRESOLVED;
            res.termination_reason = res.mesh_mapping_error;
            return res;
        }
        res.mesh_mapping_verified = true;
    } else {
        // Explicit approximate staircase mode (validated surface + fail-closed if zero solid cells detected)
        res.mesh_type_label = "Staircase_Cartesian_Approximate";
        res.surface_diag = validate_cad_surface_integrity(verts, indices, {}, true);
        if (!res.surface_diag.valid) {
            res.valid = false;
            res.mesh_status = MeshStatus::INVALID_SURFACE;
            res.termination_reason = "INVALID_SURFACE";
            res.elapsed_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t_solve_start).count();
            return res;
        }
        const double eps_bb = 0.25 * h_min;
#ifdef _OPENMP
#pragma omp parallel for reduction(+ : solid_cnt) schedule(dynamic, 4)
#endif
        for (int i = 1; i < nx - 1; ++i) {
            const double px = xmid[i];
            if (px < bmin.x - eps_bb || px > bmax.x + eps_bb) continue;
            for (int j = 1; j < ny - 1; ++j) {
                const double py = ymid[j];
                if (py < bmin.y - eps_bb || py > bmax.y + eps_bb) continue;
                for (int k = 1; k < nz - 1; ++k) {
                    const double pz = zmid[k];
                    if (pz < bmin.z - eps_bb || pz > bmax.z + eps_bb) continue;
                    const double wnum = closed_mesh_winding_number({px, py, pz}, tv0, tv1, tv2);
                    if (std::abs(wnum) >= 0.5) {
                        const int id = cid(i, j, k);
                        solid[id] = 1;
                        alpha_cell[id] = 0.0;
                        cell_vfluid[id] = 0.0;
                        ++solid_cnt;
                    }
                }
            }
        }
        if (solid_cnt == 0) {
            res.valid = false;
            res.mesh_status = MeshStatus::INSUFFICIENT_MESH_RESOLUTION;
            res.termination_reason = "INSUFFICIENT_MESH_RESOLUTION";
            res.warnings.push_back("No solid cells resolved at requested grid resolution; increase mesh resolution.");
            res.elapsed_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t_solve_start).count();
            return res;
        }
        // BFS wall distance for staircase mode
        std::queue<int> q;
        for (int id = 0; id < n_cells; ++id) {
            if (solid[id]) {
                wall_dist[id] = 0.0;
                q.push(id);
            }
        }
        while (!q.empty()) {
            const int cur = q.front();
            q.pop();
            const int i = cur / (ny * nz);
            const int rem = cur % (ny * nz);
            const int j = rem / nz;
            const int k = rem % nz;
            const double d0 = wall_dist[cur];
            const int dirs[6][3] = {{1,0,0},{-1,0,0},{0,1,0},{0,-1,0},{0,0,1},{0,0,-1}};
            const double steps[6] = {dxc[i], dxc[i], dyc[j], dyc[j], dzc[k], dzc[k]};
            for (int m = 0; m < 6; ++m) {
                const int ni = i + dirs[m][0], nj = j + dirs[m][1], nk = k + dirs[m][2];
                if (ni >= 0 && ni < nx && nj >= 0 && nj < ny && nk >= 0 && nk < nz) {
                    const int nid = cid(ni, nj, nk);
                    const double nd = d0 + steps[m];
                    if (nd < wall_dist[nid]) {
                        wall_dist[nid] = nd;
                        q.push(nid);
                    }
                }
            }
        }
        for (double &wd : wall_dist) wd = std::max(0.5 * h_min, wd);
        for (int i = 1; i < nx - 1; ++i) {
            for (int j = 1; j < ny - 1; ++j) {
                for (int k = 1; k < nz - 1; ++k) {
                    const int id = cid(i, j, k);
                    if (solid[id]) continue;
                    const int nbrs[6] = {cid(i+1,j,k), cid(i-1,j,k), cid(i,j+1,k), cid(i,j-1,k), cid(i,j,k+1), cid(i,j,k-1)};
                    const Vec3d out_nrms[6] = {{-1,0,0},{1,0,0},{0,-1,0},{0,1,0},{0,0,-1},{0,0,1}};
                    const double face_a[6] = {dyc[j]*dzc[k], dyc[j]*dzc[k], dxc[i]*dzc[k], dxc[i]*dzc[k], dxc[i]*dyc[j], dxc[i]*dyc[j]};
                    const Vec3d fc_offs[6] = {{0.5*dxc[i],0,0},{-0.5*dxc[i],0,0},{0,0.5*dyc[j],0},{0,-0.5*dyc[j],0},{0,0,0.5*dzc[k]},{0,0,-0.5*dzc[k]}};
                    const double y_dist[6] = {0.5*dxc[i], 0.5*dxc[i], 0.5*dyc[j], 0.5*dyc[j], 0.5*dzc[k], 0.5*dzc[k]};
                    const Vec3d cc{xmid[i], ymid[j], zmid[k]};
                    for (int m = 0; m < 6; ++m) {
                        if (!solid[nbrs[m]]) continue;
                        cell_walls[id].push_back({cc + fc_offs[m], out_nrms[m], face_a[m], y_dist[m], false});
                    }
                }
            }
        }
        res.mesh_status = MeshStatus::OK;
        double s_vol = 0.0, f_vol = 0.0;
        for (int id = 0; id < n_cells; ++id) {
            if (solid[id]) s_vol += cell_vfull[id];
            else f_vol += cell_vfull[id];
        }
        res.represented_solid_volume_m3 = s_vol;
        res.represented_fluid_volume_m3 = f_vol;
        res.mapped_fluid_vol_m3 = f_vol;
        res.mesh_mapping_verified = true;
        res.volume_partition_residual_rel =
            std::abs(res.bg_total_vol_m3 - (f_vol + s_vol)) / std::max(1e-18, res.bg_total_vol_m3);
        if (res.surface_diag.cad_solid_volume_m3 > 1e-12) {
            res.volume_error_rel = std::abs(s_vol - res.surface_diag.cad_solid_volume_m3) / res.surface_diag.cad_solid_volume_m3;
        }
    }
    res.solid_cells = solid_cnt;
    res.fluid_cells = n_cells - solid_cnt;
    {
        ScientificDigest mesh("viscous.cartesian.i_j_k");
        mesh.field("x_m", xs);
        mesh.field("y_m", ys);
        mesh.field("z_m", zs);
        mesh.field("solid", solid);
        if (cut_cmesh.is_cut_cell_mesh) mesh.field("cut_cells", cut_cmesh);
        res.computational_mesh_sha256 = mesh.finish();
    }

    // 3. Flow state & boundary initialization (+X -> -X freestream)
    const double V_inf = cfg.airspeed_m_s;
    const double V_ref = std::max({V_inf, std::abs(cfg.couette_top_u_m_s), 1.0});
    const double alpha_rad = cfg.alpha_deg * kPi / 180.0;
    const double beta_rad = cfg.beta_deg * kPi / 180.0;
    const double u_inf = -V_inf * std::cos(alpha_rad) * std::cos(beta_rad);
    const double v_inf = -V_inf * std::sin(beta_rad);
    const double w_inf = V_inf * std::sin(alpha_rad);

    const double rho0 = std::max(0.02, cfg.air_density_kg_m3);
    const double t_inf = std::max(150.0, cfg.temperature_k);
    const double mu0 = (cfg.dynamic_viscosity_override_pa_s > 0.0) ? cfg.dynamic_viscosity_override_pa_s : sutherland_mu(t_inf);
    const double a_inf = std::sqrt(kGamma * kRair * t_inf);
    const double mach_inf = V_inf / std::max(50.0, a_inf);
    const double q_dyn = 0.5 * rho0 * V_inf * V_inf;
    const double l_ref = (cfg.chord_ref_m > 0.0) ? cfg.chord_ref_m : 1.0;
    const double s_ref = cfg.ref_area_m2;
    res.reynolds = (rho0 * V_inf * l_ref) / mu0;
    res.mach_inf = mach_inf;
    res.molecular_viscosity_pa_s = mu0;
    if (cfg.closure == ViscousClosureMode::Laminar) {
        res.effective_viscosity_model = (cfg.dynamic_viscosity_override_pa_s > 0.0)
                                            ? "MolecularOnly_Constant"
                                            : (cfg.enable_cht_thermal ? "MolecularOnly_Sutherland" : "MolecularOnly_UniformTref");
    } else if (cfg.closure == ViscousClosureMode::LES_Smagorinsky) {
        res.effective_viscosity_model = "Molecular_Plus_Smagorinsky_SGS";
    } else {
        res.effective_viscosity_model = "Molecular_Plus_SST2003_EddyViscosity";
    }
    const bool apply_pg_meta = (mach_inf > 0.30) || cfg.apply_subsonic_prandtl_glauert;
    if (apply_pg_meta) {
        res.compressibility_treatment_label = "Incompressible_With_PrandtlGlauert_EmpiricalWaveDrag";
    } else if (mach_inf > 0.25 && cfg.mms_source_cb == nullptr && cfg.boundary_mode == ViscousBoundaryMode::ExternalAeroSlipFarfield) {
        res.compressibility_treatment_label = "Incompressible_LowMach_DensityUpdate";
    } else {
        res.compressibility_treatment_label = "Incompressible_ConstantDensity";
    }

    const double tu = std::clamp(cfg.turbulence_intensity, 0.001, 0.25);
    const double k_inf = 1.5 * (tu * V_inf) * (tu * V_inf);
    const double mut_inf = mu0 * 0.09;
    const double omega_inf = std::max(1.0, rho0 * k_inf / std::max(1e-10, mut_inf));

    std::vector<double> u(n_cells, u_inf), v(n_cells, v_inf), w(n_cells, w_inf);
    if (cfg.boundary_mode == ViscousBoundaryMode::ChannelCouette ||
        cfg.boundary_mode == ViscousBoundaryMode::ChannelPoiseuille ||
        cfg.boundary_mode == ViscousBoundaryMode::HydrostaticClosedBox) {
        std::fill(u.begin(), u.end(), 0.0);
        std::fill(v.begin(), v.end(), 0.0);
        std::fill(w.begin(), w.end(), 0.0);
    }
    const double p_out_gauge = cfg.outlet_gauge_pressure_pa;
    const bool enable_low_mach_density =
        (mach_inf > 0.25 && cfg.mms_source_cb == nullptr &&
         cfg.boundary_mode == ViscousBoundaryMode::ExternalAeroSlipFarfield);
    const double p_solve_offset =
        (cfg.boundary_mode != ViscousBoundaryMode::HydrostaticClosedBox && !enable_low_mach_density)
            ? p_out_gauge
            : 0.0;
    const double p_bc_gauge = p_out_gauge - p_solve_offset;
    const double p_init_val = (cfg.boundary_mode == ViscousBoundaryMode::HydrostaticClosedBox)
                                  ? cfg.hydrostatic_ref_p_pa
                                  : p_bc_gauge;
    std::vector<double> p(n_cells, p_init_val), pp(n_cells, 0.0), div_u(n_cells, 0.0);
    std::vector<double> rho_f(n_cells, rho0), temp_f(n_cells, t_inf);
    std::vector<double> k_t(n_cells, k_inf), om_t(n_cells, omega_inf), mut(n_cells, (cfg.closure == ViscousClosureMode::Laminar ? 0.0 : mut_inf));
    std::vector<double> fx_disk(n_cells, cfg.body_force_x_n_m3);
    std::vector<double> fy_disk(n_cells, cfg.body_force_y_n_m3);
    std::vector<double> fz_disk(n_cells, cfg.body_force_z_n_m3);
    std::vector<double> mms_mass_src(n_cells, 0.0);
    if (cfg.body_accel_cb) {
        for (int id = 0; id < n_cells; ++id) {
            double bx = 0.0, by = 0.0, bz = 0.0;
            cfg.body_accel_cb(cell_ctr[id].x, cell_ctr[id].y, cell_ctr[id].z, bx, by, bz);
            fx_disk[id] += rho0 * bx;
            fy_disk[id] += rho0 * by;
            fz_disk[id] += rho0 * bz;
        }
    }
    if (cfg.mms_source_cb) {
        for (int id = 0; id < n_cells; ++id) {
            double fx_s = 0.0, fy_s = 0.0, fz_s = 0.0, sm = 0.0;
            cfg.mms_source_cb(cell_ctr[id].x, cell_ctr[id].y, cell_ctr[id].z, fx_s, fy_s, fz_s, sm);
            fx_disk[id] += fx_s;
            fy_disk[id] += fy_s;
            fz_disk[id] += fz_s;
            mms_mass_src[id] += sm;
        }
    }

    // Precompute rotor actuator-disk body force density [N/m^3]
    for (const auto &rd : cfg.rotor_disks) {
        const double r_d = std::max(0.02, rd.radius_m);
        const double ax_n = std::sqrt(rd.axis[0]*rd.axis[0] + rd.axis[1]*rd.axis[1] + rd.axis[2]*rd.axis[2]);
        const Vec3d ax = ax_n > 1e-8 ? Vec3d{rd.axis[0]/ax_n, rd.axis[1]/ax_n, rd.axis[2]/ax_n} : Vec3d{0.0, 0.0, 1.0};
        const double disk_vol = kPi * r_d * r_d * std::max(h_min, 0.14 * r_d);
        const double f_mag = rd.thrust_n / disk_vol;
        for (int i = 0; i < nx; ++i) {
            const double px = dom_min.x + (i + 0.5) * dx;
            for (int j = 0; j < ny; ++j) {
                const double py = dom_min.y + (j + 0.5) * dy;
                for (int k = 0; k < nz; ++k) {
                    const double pz = dom_min.z + (k + 0.5) * dz;
                    const Vec3d rel{px - rd.center_m[0], py - rd.center_m[1], pz - rd.center_m[2]};
                    const double h_ax = dot3(rel, ax);
                    const Vec3d rad_v = rel - h_ax * ax;
                    if (std::abs(h_ax) <= 0.75 * h_min && norm3(rad_v) <= r_d) {
                        const int id = cid(i, j, k);
                        if (!solid[id]) {
                            fx_disk[id] += f_mag * ax.x;
                            fy_disk[id] += f_mag * ax.y;
                            fz_disk[id] += f_mag * ax.z;
                        }
                    }
                }
            }
        }
    }

    for (int id = 0; id < n_cells; ++id) {
        if (solid[id]) {
            u[id] = v[id] = w[id] = 0.0;
            k_t[id] = 1e-10;
            mut[id] = 0.0;
        }
    }

    struct CkptHeader {
        char magic[8];
        int nx, ny, nz;
        int closure_mode;
        int total_iters;
        double dx, dy, dz;
        double V_inf, alpha_deg, rho0;
        double cont_init, mom_init;
        std::uint64_t payload_fnv;
    };
    int loaded_iters = 0;
    double loaded_cont_init = -1.0, loaded_mom_init = -1.0;

    if (!cfg.load_checkpoint_path.empty()) {
        std::ifstream fin(cfg.load_checkpoint_path, std::ios::binary);
        CkptHeader hdr{};
        if (!fin.is_open() || !fin.read(reinterpret_cast<char *>(&hdr), sizeof(hdr))) {
            res.corrupted_checkpoint = true;
            res.termination_reason = "CORRUPTED_CHECKPOINT";
            return res;
        }
        if (std::strncmp(hdr.magic, "AEROCFD2", 8) != 0) {
            res.corrupted_checkpoint = true;
            res.termination_reason = "CORRUPTED_CHECKPOINT";
            return res;
        }
        if (hdr.nx != nx || hdr.ny != ny || hdr.nz != nz ||
            hdr.closure_mode != static_cast<int>(cfg.closure) ||
            std::abs(hdr.dx - dx) > 1e-9 || std::abs(hdr.dy - dy) > 1e-9 || std::abs(hdr.dz - dz) > 1e-9 ||
            std::abs(hdr.V_inf - V_inf) > 1e-9 || std::abs(hdr.alpha_deg - cfg.alpha_deg) > 1e-9 ||
            std::abs(hdr.rho0 - rho0) > 1e-9) {
            res.incompatible_checkpoint = true;
            res.termination_reason = "INCOMPATIBLE_CHECKPOINT";
            return res;
        }
        auto read_vec = [&](std::vector<double> &dst) -> bool {
            return static_cast<bool>(fin.read(reinterpret_cast<char *>(dst.data()), static_cast<std::streamsize>(dst.size() * sizeof(double))));
        };
        if (!read_vec(u) || !read_vec(v) || !read_vec(w) || !read_vec(p) || !read_vec(pp) ||
            !read_vec(rho_f) || !read_vec(temp_f) || !read_vec(k_t) || !read_vec(om_t) || !read_vec(mut)) {
            res.corrupted_checkpoint = true;
            res.termination_reason = "CORRUPTED_CHECKPOINT";
            return res;
        }
        std::uint64_t h = 14695981039346656037ULL;
        for (const auto *vp : {&u, &v, &w, &p, &pp, &rho_f, &temp_f, &k_t, &om_t, &mut}) {
            h = fnv1a_bytes(vp->data(), vp->size() * sizeof(double), h);
        }
        if (h != hdr.payload_fnv) {
            res.corrupted_checkpoint = true;
            res.termination_reason = "CORRUPTED_CHECKPOINT";
            return res;
        }
        std::int32_t hist_n = 0;
        if (fin.read(reinterpret_cast<char *>(&hist_n), sizeof(hist_n)) && hist_n >= 0 && hist_n <= 100000) {
            res.residual_history.resize(static_cast<std::size_t>(hist_n));
            if (hist_n > 0) {
                if (!fin.read(reinterpret_cast<char *>(res.residual_history.data()),
                              static_cast<std::streamsize>(hist_n * sizeof(ViscousIterDiag)))) {
                    res.corrupted_checkpoint = true;
                    res.termination_reason = "CORRUPTED_CHECKPOINT";
                    return res;
                }
            }
        }
        loaded_iters = hdr.total_iters;
        loaded_cont_init = hdr.cont_init;
        loaded_mom_init = hdr.mom_init;
        res.checkpoint_loaded = true;
        if (p_solve_offset != 0.0) {
            for (double &pv : p) pv -= p_solve_offset;
        }
    }

#ifdef _OPENMP
    res.omp_threads_used = omp_get_max_threads();
#endif

    // Exact Menter SST-2003 coefficients (NASA TMR: https://tmbwg.github.io/turbmodels/sst.html)
    constexpr double kSstSigK1 = 0.85, kSstSigK2 = 1.0;
    constexpr double kSstSigW1 = 0.50, kSstSigW2 = 0.856;
    constexpr double kSstBeta1 = 0.075, kSstBeta2 = 0.0828, kSstBetaStar = 0.09;
    constexpr double kSstKappa = 0.41, kSstA1 = 0.31;
    constexpr double kSstGamma1 = 5.0 / 9.0;
    constexpr double kSstGamma2 = 0.44;

    const bool is_transient = (cfg.closure == ViscousClosureMode::DDES_SST ||
                               cfg.closure == ViscousClosureMode::LES_Smagorinsky);
    const bool effective_redist = is_transient
                                      ? (cfg.enable_transient_cut_cell_redistribution || cfg.enable_cut_cell_redistribution)
                                      : cfg.enable_cut_cell_redistribution;
    res.effective_volume_consistent = cfg.use_consistent_volume_preconditioning;
    res.volume_treatment_label = cfg.use_consistent_volume_preconditioning
                                     ? "ConsistentFluidVol_PrecondOnly"
                                     : "LegacyMixedFloor_020_025_Diagnostic";
    res.advection_form_label = cfg.use_central_advection
                                   ? "Conservative_CentralFluxDiv"
                                   : "Conservative_UpwindFluxDiv";

    // Build explicit neighborhoods M_k and call production apply_overlap_weighted_redistribution on velocity increments
    std::vector<std::vector<int>> redist_nhoods;
    std::vector<std::uint8_t> redist_fluid_mask(n_cells, 0);
    std::vector<int> small_cut_ids;
    if (active_cut_cells && effective_redist) {
        std::vector<std::uint8_t> covered(n_cells, 0);
        for (int i = 0; i < nx; ++i) {
            for (int j = 0; j < ny; ++j) {
                for (int k = 0; k < nz; ++k) {
                    const int id = cid(i, j, k);
                    if (solid[id]) continue;
                    if (i == 0 || i == nx - 1 || j == 0 || j == ny - 1 || k == 0 || k == nz - 1) continue;
                    if (alpha_cell[id] >= 0.5) continue;
                    std::vector<int> nbs{id};
                    const int cand[6]{cid(i+1,j,k), cid(i-1,j,k), cid(i,j+1,k), cid(i,j-1,k), cid(i,j,k+1), cid(i,j,k-1)};
                    const double bcap[6]{beta_xp[id], beta_xm[id], beta_yp[id], beta_ym[id], beta_zp[id], beta_zm[id]};
                    for (int m = 0; m < 6; ++m) {
                        if (bcap[m] > 1e-9 && !solid[cand[m]]) {
                            nbs.push_back(cand[m]);
                        }
                    }
                    if (nbs.size() <= 1) {
                        res.valid = false;
                        res.mesh_status = MeshStatus::UNSUPPORTED_GEOMETRY;
                        res.mesh_mapping_error = "ISOLATED_SMALL_CUT_CELL_NO_USABLE_NEIGHBOR";
                        res.termination_reason = res.mesh_mapping_error;
                        return res;
                    }
                    small_cut_ids.push_back(id);
                    for (int m : nbs) covered[m] = 1;
                    redist_nhoods.push_back(std::move(nbs));
                }
            }
        }
        if (!small_cut_ids.empty()) {
            redist_fluid_mask = std::move(covered);
            res.redistribution_method_label = "FirstOrder_OverlapWeighted_VelIncrement_Redistribution";
            res.stabilization_policy_label = cfg.redistribute_before_pressure_correction
                                                 ? "PrePP_OverlapWeightedRedist"
                                                 : (is_transient ? "TransientPostPP_OverlapWeightedRedist"
                                                                 : "PostPP_OverlapWeightedRedist");
        }
    } else if (active_cut_cells) {
        res.redistribution_method_label = "None";
        res.stabilization_policy_label = cfg.use_consistent_volume_preconditioning
                                             ? "SteadyImplicitVolumePrecond"
                                             : "UnredistributedLegacyFloor";
    }

    std::vector<double> u_prev(n_cells, 0.0), v_prev(n_cells, 0.0), w_prev(n_cells, 0.0);
    std::vector<double> srd_du(n_cells, 0.0), srd_dv(n_cells, 0.0), srd_dw(n_cells, 0.0);
    auto apply_srd_velocity = [&](std::vector<double> &ua, std::vector<double> &va, std::vector<double> &wa) {
        if (small_cut_ids.empty() || redist_nhoods.empty()) return;
        for (int id = 0; id < n_cells; ++id) {
            if (!redist_fluid_mask[id]) { srd_du[id] = srd_dv[id] = srd_dw[id] = 0.0; continue; }
            srd_du[id] = ua[id] - u_prev[id];
            srd_dv[id] = va[id] - v_prev[id];
            srd_dw[id] = wa[id] - w_prev[id];
        }
        const auto du_diag = apply_overlap_weighted_redistribution(cell_vfluid, srd_du, redist_nhoods, &redist_fluid_mask);
        const auto dv_diag = apply_overlap_weighted_redistribution(cell_vfluid, srd_dv, redist_nhoods, &redist_fluid_mask);
        const auto dw_diag = apply_overlap_weighted_redistribution(cell_vfluid, srd_dw, redist_nhoods, &redist_fluid_mask);
        if (!du_diag.valid || !dv_diag.valid || !dw_diag.valid) {
            res.redistribution_conservation_ok = false;
            res.nonfinite_detected = true;
            return;
        }
        const double max_e = std::max({du_diag.abs_error, dv_diag.abs_error, dw_diag.abs_error});
        res.redistribution_last_abs_err = max_e;
        res.redistribution_max_abs_err = std::max(res.redistribution_max_abs_err, max_e);
        for (int id = 0; id < n_cells; ++id) {
            if (!redist_fluid_mask[id]) continue;
            const double unew = u_prev[id] + srd_du[id];
            const double vnew = v_prev[id] + srd_dv[id];
            const double wnew = w_prev[id] + srd_dw[id];
            res.corr_delta_srd_vel_sum_m4_s += cell_vfluid[id] *
                (std::abs(unew - ua[id]) + std::abs(vnew - va[id]) + std::abs(wnew - wa[id]));
            ua[id] = unew; va[id] = vnew; wa[id] = wnew;
        }
    };

    // 4. Multi-step 3D SIMPLE / PISO Pressure-Velocity (Rhie-Chow) + Patankar Positivity-Preserving SST-2003 + CHT
    const int n_steps = (cfg.closure == ViscousClosureMode::DDES_SST || cfg.closure == ViscousClosureMode::LES_Smagorinsky)
                            ? std::max(2, cfg.transient_steps)
                            : 1;
    const int iters_per_step = std::max(8, cfg.max_outer_iters / n_steps);
    const double char_b_max = std::max({std::abs(cfg.body_force_x_n_m3), std::abs(cfg.body_force_y_n_m3),
                                        std::abs(cfg.body_force_z_n_m3)}) / rho0;
    double body_force_max = char_b_max;
    for (int id = 0; id < n_cells; ++id) {
        if (solid[id]) continue;
        body_force_max = std::max(body_force_max, std::sqrt(fx_disk[id]*fx_disk[id] + fy_disk[id]*fy_disk[id] + fz_disk[id]*fz_disk[id]) / rho0);
    }
    const double dom_span_max = std::max({xs.back() - xs.front(), ys.back() - ys.front(), zs.back() - zs.front()});
    const double V_char = std::max({V_inf, std::abs(cfg.couette_top_u_m_s), std::sqrt(body_force_max * l_ref), 1.0});
    const double V_ref_diag = (V_inf > 1e-12 || std::abs(cfg.couette_top_u_m_s) > 1e-12) ? V_ref : V_char;
    const double dt_adv = 0.55 * delta_les / std::max(0.1, V_ref_diag);
    const double dt_pseudo = (n_steps > 1) ? std::max(1e-4, cfg.dt_s) : dt_adv;
    const double urf_u = 0.65;
    const double urf_p = 0.35;
    const double inv_dx = 1.0 / dx, inv_dy = 1.0 / dy, inv_dz = 1.0 / dz;
    const double d_p_base = urf_u * dt_pseudo / (rho0 * (1.0 + 2.0 * (mu0 / rho0) * (inv_dx * inv_dx + inv_dy * inv_dy + inv_dz * inv_dz) * dt_pseudo));

    const bool closed_box = (cfg.boundary_mode == ViscousBoundaryMode::HydrostaticClosedBox);
    const bool channel_mode = (cfg.boundary_mode == ViscousBoundaryMode::ChannelCouette ||
                               cfg.boundary_mode == ViscousBoundaryMode::ChannelPoiseuille);
    auto is_closed_outer = [&](int i, int j, int k, int dir) -> bool {
        // dir: 0=+x, 1=-x, 2=+y, 3=-y, 4=+z, 5=-z
        if (closed_box) {
            if (dir == 0 && i == nx - 2) return true;
            if (dir == 1 && i == 1) return true;
            if (dir == 2 && j == ny - 2) return true;
            if (dir == 3 && j == 1) return true;
            if (dir == 4 && k == nz - 2) return true;
            if (dir == 5 && k == 1) return true;
        } else if (channel_mode) {
            if (dir == 4 && k == nz - 2) return true;
            if (dir == 5 && k == 1) return true;
        }
        return false;
    };

    std::vector<double> u_star(n_cells), v_star(n_cells), w_star(n_cells);
    std::vector<double> d_p(n_cells, d_p_base);
    std::vector<double> dpdx_c(n_cells, 0.0), dpdy_c(n_cells, 0.0), dpdz_c(n_cells, 0.0);
    std::vector<double> fp_ext_x(n_cells, 0.0), fp_ext_y(n_cells, 0.0), fp_ext_z(n_cells, 0.0);
    std::vector<double> p_dxp(n_cells, 0.0), p_dxm(n_cells, 0.0), p_dyp(n_cells, 0.0),
                        p_dym(n_cells, 0.0), p_dzp(n_cells, 0.0), p_dzm(n_cells, 0.0), p_diag(n_cells, 0.0);
    std::vector<double> phi_xp(n_cells, 0.0), phi_xm(n_cells, 0.0), phi_yp(n_cells, 0.0),
                        phi_ym(n_cells, 0.0), phi_zp(n_cells, 0.0), phi_zm(n_cells, 0.0);
    std::vector<std::uint8_t> needs_lsq_gp(n_cells, 0);
    if (active_cut_cells) {
        for (int i = 1; i < nx - 1; ++i) {
            for (int j = 1; j < ny - 1; ++j) {
                for (int k = 1; k < nz - 1; ++k) {
                    const int id = cid(i, j, k);
                    if (solid[id] || alpha_cell[id] >= 0.9999) continue;
                    needs_lsq_gp[id] = 1;
                    needs_lsq_gp[cid(i+1,j,k)] = 1; needs_lsq_gp[cid(i-1,j,k)] = 1;
                    needs_lsq_gp[cid(i,j+1,k)] = 1; needs_lsq_gp[cid(i,j-1,k)] = 1;
                    needs_lsq_gp[cid(i,j,k+1)] = 1; needs_lsq_gp[cid(i,j,k-1)] = 1;
                }
            }
        }
    }

    auto compute_pressure_gradients = [&](const std::vector<double> &pa) {
        for (int i = 1; i < nx - 1; ++i) {
            const double dx_p = xmid[i + 1] - xmid[i], dx_m = xmid[i] - xmid[i - 1];
            for (int j = 1; j < ny - 1; ++j) {
                const double dy_p = ymid[j + 1] - ymid[j], dy_m = ymid[j] - ymid[j - 1];
                for (int k = 1; k < nz - 1; ++k) {
                    const double dz_p = zmid[k + 1] - zmid[k], dz_m = zmid[k] - zmid[k - 1];
                    const int id = cid(i, j, k);
                    if (solid[id]) { gp_c[id] = {0.0, 0.0, 0.0}; dpdx_c[id] = dpdy_c[id] = dpdz_c[id] = 0.0; continue; }
                    const int ip = cid(i + 1, j, k), im = cid(i - 1, j, k);
                    const int jp = cid(i, j + 1, k), jm = cid(i, j - 1, k);
                    const int kp = cid(i, j, k + 1), km = cid(i, j, k - 1);
                    auto one_sided_comp = [&](int pos_id, int neg_id, int comp) -> double {
                        const double p_c = pa[id];
                        const bool has_p = !solid[pos_id];
                        const bool has_m = !solid[neg_id];
                        auto coord = [&](int c) {
                            return (comp == 0) ? cell_ctr[c].x : ((comp == 1) ? cell_ctr[c].y : cell_ctr[c].z);
                        };
                        if (has_p && has_m) {
                            const double d = coord(pos_id) - coord(neg_id);
                            if (std::abs(d) > 1e-12) return (pa[pos_id] - pa[neg_id]) / d;
                        } else if (has_p) {
                            const double d = coord(pos_id) - coord(id);
                            if (std::abs(d) > 1e-12) return (pa[pos_id] - p_c) / d;
                        } else if (has_m) {
                            const double d = coord(id) - coord(neg_id);
                            if (std::abs(d) > 1e-12) return (p_c - pa[neg_id]) / d;
                        }
                        return 0.0;
                    };
                    const Vec3d gg_fb{
                        one_sided_comp(ip, im, 0),
                        one_sided_comp(jp, jm, 1),
                        one_sided_comp(kp, km, 2)};
                    if (active_cut_cells && needs_lsq_gp[id]) {
                        std::vector<std::pair<Vec3d, double>> samples;
                        samples.reserve(26);
                        for (int di = -1; di <= 1; ++di) {
                            for (int dj = -1; dj <= 1; ++dj) {
                                for (int dk = -1; dk <= 1; ++dk) {
                                    if (di == 0 && dj == 0 && dk == 0) continue;
                                    const int nb = cid(i + di, j + dj, k + dk);
                                    if (!solid[nb]) {
                                        samples.push_back({cell_ctr[nb] - cell_ctr[id], pa[nb] - pa[id]});
                                    }
                                }
                            }
                        }
                        gp_c[id] = solve_weighted_lsq_grad(samples, gg_fb);
                    } else {
                        gp_c[id] = gg_fb;
                    }
                }
            }
        }
        for (int i = 0; i < nx; ++i) {
            for (int j = 0; j < ny; ++j) {
                for (int k = 0; k < nz; ++k) {
                    if (i > 0 && i < nx - 1 && j > 0 && j < ny - 1 && k > 0 && k < nz - 1) continue;
                    const int id = cid(i, j, k);
                    if (solid[id]) { gp_c[id] = {0.0, 0.0, 0.0}; dpdx_c[id] = dpdy_c[id] = dpdz_c[id] = 0.0; continue; }
                    dpdx_c[id] = (i == 0) ? ((pa[cid(1, j, k)] - pa[id]) / (xmid[1] - xmid[0]))
                                          : ((i == nx - 1) ? ((pa[id] - pa[cid(nx - 2, j, k)]) / (xmid[nx - 1] - xmid[nx - 2]))
                                                           : ((pa[cid(i + 1, j, k)] - pa[cid(i - 1, j, k)]) / (xmid[i + 1] - xmid[i - 1])));
                    dpdy_c[id] = (j == 0) ? ((pa[cid(i, 1, k)] - pa[id]) / (ymid[1] - ymid[0]))
                                          : ((j == ny - 1) ? ((pa[id] - pa[cid(i, ny - 2, k)]) / (ymid[ny - 1] - ymid[ny - 2]))
                                                           : ((pa[cid(i, j + 1, k)] - pa[cid(i, j - 1, k)]) / (ymid[j + 1] - ymid[j - 1])));
                    dpdz_c[id] = (k == 0) ? ((pa[cid(i, j, 1)] - pa[id]) / (zmid[1] - zmid[0]))
                                          : ((k == nz - 1) ? ((pa[id] - pa[cid(i, j, nz - 2)]) / (zmid[nz - 1] - zmid[nz - 2]))
                                                           : ((pa[cid(i, j, k + 1)] - pa[cid(i, j, k - 1)]) / (zmid[k + 1] - zmid[k - 1])));
                    gp_c[id] = {dpdx_c[id], dpdy_c[id], dpdz_c[id]};
                }
            }
        }
        // Set cell-centered dpdx_c = -F_press / V (without 0.20 floor when use_consistent_volume_preconditioning=true)
        for (int i = 1; i < nx - 1; ++i) {
            const double dx_p = xmid[i + 1] - xmid[i], dx_m = xmid[i] - xmid[i - 1];
            for (int j = 1; j < ny - 1; ++j) {
                const double dy_p = ymid[j + 1] - ymid[j], dy_m = ymid[j] - ymid[j - 1];
                for (int k = 1; k < nz - 1; ++k) {
                    const double dz_p = zmid[k + 1] - zmid[k], dz_m = zmid[k] - zmid[k - 1];
                    const int id = cid(i, j, k);
                    if (solid[id]) continue;
                    const int ip = cid(i + 1, j, k), im = cid(i - 1, j, k);
                    const int jp = cid(i, j + 1, k), jm = cid(i, j - 1, k);
                    const int kp = cid(i, j, k + 1), km = cid(i, j, k - 1);
                    if (active_cut_cells && (alpha_cell[id] < 0.999999 || wall_farea[id] > 1e-16 || (cfg.use_consistent_volume_preconditioning && needs_lsq_gp[id]))) {
                        const double ax_f = dyc[j] * dzc[k], ay_f = dxc[i] * dzc[k], az_f = dxc[i] * dyc[j];
                        auto face_p_diff = [&](int nb, double b_f, const Vec3d &fc) -> double {
                            if (solid[nb] || b_f <= 0.0) return 0.0;
                            const double p_face = 0.5 * ((pa[id] + dot3(gp_c[id], fc - cell_ctr[id])) +
                                                         (pa[nb] + dot3(gp_c[nb], fc - cell_ctr[nb])));
                            return p_face - pa[id];
                        };
                        const double pw_fx = (wall_farea[id] > 1e-16) ? dot3(gp_c[id], wall_mx[id]) : 0.0;
                        const double pw_fy = (wall_farea[id] > 1e-16) ? dot3(gp_c[id], wall_my[id]) : 0.0;
                        const double pw_fz = (wall_farea[id] > 1e-16) ? dot3(gp_c[id], wall_mz[id]) : 0.0;
                        const double fx_net = face_p_diff(ip, beta_xp[id], fctr_xp[id]) * beta_xp[id] * ax_f -
                                              face_p_diff(im, beta_xm[id], fctr_xm[id]) * beta_xm[id] * ax_f +
                                              pw_fx;
                        const double fy_net = face_p_diff(jp, beta_yp[id], fctr_yp[id]) * beta_yp[id] * ay_f -
                                              face_p_diff(jm, beta_ym[id], fctr_ym[id]) * beta_ym[id] * ay_f +
                                              pw_fy;
                        const double fz_net = face_p_diff(kp, beta_zp[id], fctr_zp[id]) * beta_zp[id] * az_f -
                                              face_p_diff(km, beta_zm[id], fctr_zm[id]) * beta_zm[id] * az_f +
                                              pw_fz;
                        if (cfg.use_consistent_volume_preconditioning) {
                            fp_ext_x[id] = -fx_net;
                            fp_ext_y[id] = -fy_net;
                            fp_ext_z[id] = -fz_net;
                            dpdx_c[id] = gp_c[id].x;
                            dpdy_c[id] = gp_c[id].y;
                            dpdz_c[id] = gp_c[id].z;
                        } else {
                            const double v_p = std::max(0.20 * cell_vfull[id], cell_vfluid[id]);
                            dpdx_c[id] = fx_net / v_p;
                            dpdy_c[id] = fy_net / v_p;
                            dpdz_c[id] = fz_net / v_p;
                            fp_ext_x[id] = -dpdx_c[id] * v_p;
                            fp_ext_y[id] = -dpdy_c[id] * v_p;
                            fp_ext_z[id] = -dpdz_c[id] * v_p;
                        }
                    } else {
                        auto face_p_reg = [&](int nb, double b_f, double h_id, double h_nb) -> double {
                            if (solid[nb] || b_f <= 0.0) return pa[id];
                            return (h_nb * pa[id] + h_id * pa[nb]) / std::max(1e-18, h_id + h_nb);
                        };
                        dpdx_c[id] = (face_p_reg(ip, beta_xp[id], dxc[i], dxc[i + 1]) -
                                      face_p_reg(im, beta_xm[id], dxc[i], dxc[i - 1])) / dxc[i];
                        dpdy_c[id] = (face_p_reg(jp, beta_yp[id], dyc[j], dyc[j + 1]) -
                                      face_p_reg(jm, beta_ym[id], dyc[j], dyc[j - 1])) / dyc[j];
                        dpdz_c[id] = (face_p_reg(kp, beta_zp[id], dzc[k], dzc[k + 1]) -
                                      face_p_reg(km, beta_zm[id], dzc[k], dzc[k - 1])) / dzc[k];
                        fp_ext_x[id] = -dpdx_c[id] * cell_vfluid[id];
                        fp_ext_y[id] = -dpdy_c[id] * cell_vfluid[id];
                        fp_ext_z[id] = -dpdz_c[id] * cell_vfluid[id];
                    }
                }
            }
        }
    };

    auto face_grad_p_n = [&](int id, int nb, int dir_axis, double d_pn_cart) -> double {
        const Vec3d d = cell_ctr[nb] - cell_ctr[id];
        if (dir_axis == 0) {
            const double dx_pn = (std::abs(d.x) > 0.1 * d_pn_cart) ? d.x : ((d_pn_cart >= 0.0) ? d_pn_cart : -d_pn_cart);
            const double gy_f = 0.5 * (dpdy_c[id] + dpdy_c[nb]), gz_f = 0.5 * (dpdz_c[id] + dpdz_c[nb]);
            return ((p[nb] - p[id]) - gy_f * d.y - gz_f * d.z) / dx_pn;
        }
        if (dir_axis == 1) {
            const double dy_pn = (std::abs(d.y) > 0.1 * d_pn_cart) ? d.y : ((d_pn_cart >= 0.0) ? d_pn_cart : -d_pn_cart);
            const double gx_f = 0.5 * (dpdx_c[id] + dpdx_c[nb]), gz_f = 0.5 * (dpdz_c[id] + dpdz_c[nb]);
            return ((p[nb] - p[id]) - gx_f * d.x - gz_f * d.z) / dy_pn;
        }
        const double dz_pn = (std::abs(d.z) > 0.1 * d_pn_cart) ? d.z : ((d_pn_cart >= 0.0) ? d_pn_cart : -d_pn_cart);
        const double gx_f = 0.5 * (dpdx_c[id] + dpdx_c[nb]), gy_f = 0.5 * (dpdy_c[id] + dpdy_c[nb]);
        return ((p[nb] - p[id]) - gx_f * d.x - gy_f * d.y) / dz_pn;
    };

    auto measure_cont_stage = [&](const std::vector<double> &ua, const std::vector<double> &va, const std::vector<double> &wa,
                                  bool include_rc) -> ContinuityStageNorm {
        double v_sum = 0.0, l1_acc = 0.0, l2_acc = 0.0, linf = 0.0;
        for (int i = 1; i < nx - 1; ++i) {
            const double dx_i = dxc[i], dx_p = xmid[i + 1] - xmid[i], dx_m = xmid[i] - xmid[i - 1];
            for (int j = 1; j < ny - 1; ++j) {
                const double dy_j = dyc[j], dy_p = ymid[j + 1] - ymid[j], dy_m = ymid[j] - ymid[j - 1];
                for (int k = 1; k < nz - 1; ++k) {
                    const double dz_k = dzc[k], dz_p = zmid[k + 1] - zmid[k], dz_m = zmid[k] - zmid[k - 1];
                    const int id = cid(i, j, k);
                    if (solid[id]) continue;
                    const int ip = cid(i + 1, j, k), im = cid(i - 1, j, k);
                    const int jp = cid(i, j + 1, k), jm = cid(i, j - 1, k);
                    const int kp = cid(i, j, k + 1), km = cid(i, j, k - 1);
                    auto face_vel_interp = [&](const std::vector<double> &fld, int nb, double b_f, bool closed_f, double h_id, double h_nb) -> double {
                        if (solid[nb] || b_f <= 0.0 || closed_f) return 0.0;
                        return (h_nb * fld[id] + h_id * fld[nb]) / std::max(1e-18, h_id + h_nb);
                    };
                    double u_fp = face_vel_interp(ua, ip, beta_xp[id], is_closed_outer(i, j, k, 0), dx_i, dxc[i + 1]);
                    double u_fm = face_vel_interp(ua, im, beta_xm[id], is_closed_outer(i, j, k, 1), dx_i, dxc[i - 1]);
                    double v_fp = face_vel_interp(va, jp, beta_yp[id], is_closed_outer(i, j, k, 2), dy_j, dyc[j + 1]);
                    double v_fm = face_vel_interp(va, jm, beta_ym[id], is_closed_outer(i, j, k, 3), dy_j, dyc[j - 1]);
                    double w_fp = face_vel_interp(wa, kp, beta_zp[id], is_closed_outer(i, j, k, 4), dz_k, dzc[k + 1]);
                    double w_fm = face_vel_interp(wa, km, beta_zm[id], is_closed_outer(i, j, k, 5), dz_k, dzc[k - 1]);
                    if (include_rc && cfg.use_rhie_chow) {
                        if (!solid[ip] && beta_xp[id] > 0.0 && !is_closed_outer(i, j, k, 0)) u_fp -= 0.5 * (d_p[id] + d_p[ip]) * (face_grad_p_n(id, ip, 0, dx_p) - 0.5 * (dpdx_c[id] + dpdx_c[ip]));
                        if (!solid[im] && beta_xm[id] > 0.0 && !is_closed_outer(i, j, k, 1)) u_fm -= 0.5 * (d_p[id] + d_p[im]) * (face_grad_p_n(im, id, 0, dx_m) - 0.5 * (dpdx_c[im] + dpdx_c[id]));
                        if (!solid[jp] && beta_yp[id] > 0.0 && !is_closed_outer(i, j, k, 2)) v_fp -= 0.5 * (d_p[id] + d_p[jp]) * (face_grad_p_n(id, jp, 1, dy_p) - 0.5 * (dpdy_c[id] + dpdy_c[jp]));
                        if (!solid[jm] && beta_ym[id] > 0.0 && !is_closed_outer(i, j, k, 3)) v_fm -= 0.5 * (d_p[id] + d_p[jm]) * (face_grad_p_n(jm, id, 1, dy_m) - 0.5 * (dpdy_c[jm] + dpdy_c[id]));
                        if (!solid[kp] && beta_zp[id] > 0.0 && !is_closed_outer(i, j, k, 4)) w_fp -= 0.5 * (d_p[id] + d_p[kp]) * (face_grad_p_n(id, kp, 2, dz_p) - 0.5 * (dpdz_c[id] + dpdz_c[kp]));
                        if (!solid[km] && beta_zm[id] > 0.0 && !is_closed_outer(i, j, k, 5)) w_fm -= 0.5 * (d_p[id] + d_p[km]) * (face_grad_p_n(km, id, 2, dz_m) - 0.5 * (dpdz_c[km] + dpdz_c[id]));
                    }
                    const double net_vf = (u_fp * beta_xp[id] - u_fm * beta_xm[id]) * (dy_j * dz_k) +
                                          (v_fp * beta_yp[id] - v_fm * beta_ym[id]) * (dx_i * dz_k) +
                                          (w_fp * beta_zp[id] - w_fm * beta_zm[id]) * (dx_i * dy_j) -
                                          mms_mass_src[id] * cell_vfluid[id];
                    const double vf = std::max(1e-18, cell_vfluid[id]);
                    const double di = net_vf / vf;
                    v_sum += vf;
                    l1_acc += vf * std::abs(di);
                    l2_acc += vf * di * di;
                    linf = std::max(linf, std::abs(di));
                }
            }
        }
        ContinuityStageNorm s;
        if (v_sum > 0.0) {
            s.l1_1_s = l1_acc / v_sum;
            s.l2_1_s = std::sqrt(l2_acc / v_sum);
            s.linf_1_s = linf;
            const double scale = l_ref / V_ref_diag;
            s.l1_norm = s.l1_1_s * scale;
            s.l2_norm = s.l2_1_s * scale;
            s.linf_norm = s.linf_1_s * scale;
        }
        return s;
    };
    double last_cont_res = 1.0, last_mom_res = 1.0, last_dom_cont_res = 1.0;
    int total_iters = loaded_iters;
    if (loaded_cont_init >= 0.0) res.continuity_residual_initial = loaded_cont_init;
    if (loaded_mom_init >= 0.0) res.momentum_residual_initial = loaded_mom_init;
    std::vector<double> transient_cl_hist;

    auto apply_box_bcs = [&](std::vector<double> &ua, std::vector<double> &va, std::vector<double> &wa,
                             std::vector<double> &pa, bool apply_p_bc) {
        if (closed_box) {
            auto set_ghost = [&](int ig, int ii) {
                ua[ig] = -ua[ii]; va[ig] = -va[ii]; wa[ig] = -wa[ii];
                if (apply_p_bc) {
                    const Vec3d d = cell_ctr[ig] - cell_ctr[ii];
                    const Vec3d b_int{fx_disk[ii] / rho_f[ii], fy_disk[ii] / rho_f[ii], fz_disk[ii] / rho_f[ii]};
                    pa[ig] = pa[ii] + rho_f[ii] * dot3(b_int, d);
                }
            };
            for (int j = 0; j < ny; ++j) {
                for (int k = 0; k < nz; ++k) {
                    set_ghost(cid(0, j, k), cid(1, j, k));
                    set_ghost(cid(nx - 1, j, k), cid(nx - 2, j, k));
                }
            }
            for (int i = 1; i < nx - 1; ++i) {
                for (int k = 0; k < nz; ++k) {
                    set_ghost(cid(i, 0, k), cid(i, 1, k));
                    set_ghost(cid(i, ny - 1, k), cid(i, ny - 2, k));
                }
                for (int j = 1; j < ny - 1; ++j) {
                    set_ghost(cid(i, j, 0), cid(i, j, 1));
                    set_ghost(cid(i, j, nz - 1), cid(i, j, nz - 2));
                }
            }
            return;
        }
        if (cfg.boundary_mode == ViscousBoundaryMode::ChannelCouette ||
            cfg.boundary_mode == ViscousBoundaryMode::ChannelPoiseuille) {
            for (int j = 1; j < ny - 1; ++j) {
                for (int k = 1; k < nz - 1; ++k) {
                    const int i0 = cid(0, j, k), i1 = cid(1, j, k), inm1 = cid(nx - 1, j, k), inm2 = cid(nx - 2, j, k);
                    ua[i0] = ua[inm2]; va[i0] = va[inm2]; wa[i0] = wa[inm2];
                    ua[inm1] = ua[i1]; va[inm1] = va[i1]; wa[inm1] = wa[i1];
                    if (apply_p_bc) { pa[i0] = pa[inm2]; pa[inm1] = pa[i1]; }
                }
            }
            for (int i = 0; i < nx; ++i) {
                for (int k = 1; k < nz - 1; ++k) {
                    const int j0 = cid(i, 0, k), j1 = cid(i, 1, k), jnm1 = cid(i, ny - 1, k), jnm2 = cid(i, ny - 2, k);
                    ua[j0] = ua[jnm2]; va[j0] = va[jnm2]; wa[j0] = wa[jnm2];
                    ua[jnm1] = ua[j1]; va[jnm1] = va[j1]; wa[jnm1] = wa[j1];
                    if (apply_p_bc) { pa[j0] = pa[jnm2]; pa[jnm1] = pa[j1]; }
                }
            }
            const double u_top = (cfg.boundary_mode == ViscousBoundaryMode::ChannelCouette) ? cfg.couette_top_u_m_s : 0.0;
            for (int i = 0; i < nx; ++i) {
                for (int j = 0; j < ny; ++j) {
                    const int k0 = cid(i, j, 0), k1 = cid(i, j, 1);
                    const int knm1 = cid(i, j, nz - 1), knm2 = cid(i, j, nz - 2);
                    ua[k0] = -ua[k1]; va[k0] = -va[k1]; wa[k0] = -wa[k1];
                    ua[knm1] = 2.0 * u_top - ua[knm2]; va[knm1] = -va[knm2]; wa[knm1] = -wa[knm2];
                    if (apply_p_bc) { pa[k0] = pa[k1]; pa[knm1] = pa[knm2]; }
                }
            }
            return;
        }
        if (cfg.mms_dirichlet_cb) {
            for (int i = 0; i < nx; ++i) {
                for (int j = 0; j < ny; ++j) {
                    for (int k = 0; k < nz; ++k) {
                        if (i > 0 && i < nx - 1 && j > 0 && j < ny - 1 && k > 0 && k < nz - 1) continue;
                        const int id = cid(i, j, k);
                        double ux = 0.0, vx = 0.0, wx = 0.0, px_ex = 0.0;
                        cfg.mms_dirichlet_cb(cell_ctr[id].x, cell_ctr[id].y, cell_ctr[id].z, ux, vx, wx, px_ex);
                        ua[id] = ux; va[id] = vx; wa[id] = wx;
                        if (apply_p_bc) pa[id] = px_ex;
                    }
                }
            }
            return;
        }
        // Standard external/box flow BCs (+X inlet, -X outlet)
        for (int j = 0; j < ny; ++j) {
            for (int k = 0; k < nz; ++k) {
                const int in0 = cid(nx - 1, j, k), out0 = cid(0, j, k), out1 = cid(1, j, k);
                ua[in0] = u_inf; va[in0] = v_inf; wa[in0] = w_inf;
                ua[out0] = ua[out1]; va[out0] = va[out1]; wa[out0] = wa[out1];
                if (apply_p_bc) {
                    pa[in0] = pa[cid(nx - 2, j, k)];
                    pa[out0] = p_bc_gauge;
                }
            }
        }
        const bool farfield_char = (cfg.boundary_mode == ViscousBoundaryMode::ExternalAeroSlipFarfield);
        for (int i = 1; i < nx - 1; ++i) {
            for (int k = 0; k < nz; ++k) {
                for (auto [jb, ji, sgn_y] : std::array<std::tuple<int, int, double>, 2>{{{0, 1, -1.0}, {ny - 1, ny - 2, 1.0}}}) {
                    const int idb = cid(i, jb, k), idi = cid(i, ji, k);
                    if (farfield_char) {
                        if (v_inf * sgn_y < -1e-6) {
                            ua[idb] = u_inf; va[idb] = v_inf; wa[idb] = w_inf;
                            if (apply_p_bc) pa[idb] = pa[idi];
                        } else {
                            ua[idb] = ua[idi]; va[idb] = (std::abs(v_inf) < 1e-6) ? 0.0 : va[idi]; wa[idb] = wa[idi];
                            if (apply_p_bc) pa[idb] = pa[idi];
                        }
                    } else {
                        ua[idb] = u_inf; va[idb] = v_inf; wa[idb] = w_inf;
                        if (apply_p_bc) pa[idb] = p_bc_gauge;
                    }
                }
            }
            for (int j = 0; j < ny; ++j) {
                for (auto [kb, ki, sgn_z] : std::array<std::tuple<int, int, double>, 2>{{{0, 1, -1.0}, {nz - 1, nz - 2, 1.0}}}) {
                    const int idb = cid(i, j, kb), idi = cid(i, j, ki);
                    if (farfield_char) {
                        if (w_inf * sgn_z < -1e-6) {
                            ua[idb] = u_inf; va[idb] = v_inf; wa[idb] = w_inf;
                            if (apply_p_bc) pa[idb] = pa[idi];
                        } else {
                            ua[idb] = ua[idi]; va[idb] = va[idi]; wa[idb] = (std::abs(w_inf) < 1e-6) ? 0.0 : wa[idi];
                            if (apply_p_bc) pa[idb] = (std::abs(w_inf) < 1e-6) ? pa[idi] : p_bc_gauge;
                        }
                    } else {
                        ua[idb] = u_inf; va[idb] = v_inf; wa[idb] = w_inf;
                        if (apply_p_bc) pa[idb] = p_bc_gauge;
                    }
                }
            }
        }
    };
    if (!res.checkpoint_loaded && (cfg.mms_dirichlet_cb || closed_box)) {
        apply_box_bcs(u, v, w, p, true);
    }

    // Shared per-cell wall traction helper (fluid force ON wall = f_pres + f_visc; fluid reaction = -(f_pres + f_visc))
    auto eval_cell_wall_force = [&](int gid,
                                    double uc, double vc, double wc, double pc,
                                    const Vec3d &gpc, double mut_c, double temp_c, double rho_c,
                                    Vec3d &f_pres_wall_out, Vec3d &f_visc_wall_out,
                                    double &diag_wall_ext_out) {
        f_pres_wall_out = {0.0, 0.0, 0.0};
        f_visc_wall_out = {0.0, 0.0, 0.0};
        diag_wall_ext_out = 0.0;
        const auto &wlist = cell_walls[gid];
        if (wlist.empty()) return;
        const double mu_w = (cfg.dynamic_viscosity_override_pa_s > 0.0) ? cfg.dynamic_viscosity_override_pa_s : sutherland_mu(temp_c);
        const Vec3d vel{uc, vc, wc};
        const double ks_m = std::max(0.0, cfg.wall_roughness_m);
        for (const auto &wp : wlist) {
            const double p_w = (wp.use_gp_extrap || closed_box)
                                   ? (pc + dot3(gpc, wp.fc - cell_ctr[gid]))
                                   : pc;
            f_pres_wall_out = f_pres_wall_out + (-p_w * wp.area_m2) * wp.n_fl;
            const Vec3d v_tan = vel - dot3(vel, wp.n_fl) * wp.n_fl;
            const double vt_mag = norm3(v_tan);
            const double y1 = std::max(1e-7, wp.y_norm_m);
            double u_tau = 0.0;
            if (vt_mag > 1e-12) {
                if (cfg.closure == ViscousClosureMode::Laminar) {
                    const double tau_w_lam = (mu_w / rho_c) * rho_c * vt_mag / y1;
                    const Vec3d t_hat = (1.0 / vt_mag) * v_tan;
                    f_visc_wall_out = f_visc_wall_out + (tau_w_lam * wp.area_m2) * t_hat;
                    diag_wall_ext_out += (mu_w / rho_c) * wp.area_m2 / y1;
                    (void)mut_c;
                    continue;
                }
                u_tau = std::sqrt((mu_w / rho_c) * vt_mag / y1);
                for (int wi = 0; wi < 4; ++wi) {
                    const double yp = rho_c * u_tau * y1 / mu_w;
                    const double ks_plus = rho_c * u_tau * ks_m / mu_w;
                    const double delta_b = (ks_plus > 2.25) ? ((1.0 / kSstKappa) * std::log(1.0 + 0.3 * ks_plus)) : 0.0;
                    if (yp > 11.25) {
                        const double u_plus = std::max(1.2, (1.0 / kSstKappa) * std::log(9.793 * yp) - delta_b);
                        u_tau = vt_mag / u_plus;
                    }
                }
                const double tau_w = rho_c * u_tau * u_tau;
                if (tau_w > 0.0) {
                    const Vec3d t_hat = (1.0 / vt_mag) * v_tan;
                    f_visc_wall_out = f_visc_wall_out + (tau_w * wp.area_m2) * t_hat;
                    diag_wall_ext_out += (tau_w * wp.area_m2) / (rho_c * vt_mag);
                }
            } else {
                const double mu_eff_loc = mu_w + ((cfg.closure == ViscousClosureMode::Laminar) ? 0.0 : mut_c);
                diag_wall_ext_out += (mu_eff_loc / rho_c) * wp.area_m2 / y1;
            }
        }
    };

    auto grad_axis_fluid = [&](const std::vector<double> &fld, int ci, int cj, int ck, int axis) -> double {
        if (axis == 0) {
            const int il = (ci > 0 && !solid[cid(ci - 1, cj, ck)]) ? (ci - 1) : ci;
            const int ir = (ci + 1 < nx && !solid[cid(ci + 1, cj, ck)]) ? (ci + 1) : ci;
            return (ir > il) ? ((fld[cid(ir, cj, ck)] - fld[cid(il, cj, ck)]) / (xmid[ir] - xmid[il])) : 0.0;
        }
        if (axis == 1) {
            const int jl = (cj > 0 && !solid[cid(ci, cj - 1, ck)]) ? (cj - 1) : cj;
            const int jr = (cj + 1 < ny && !solid[cid(ci, cj + 1, ck)]) ? (cj + 1) : cj;
            return (jr > jl) ? ((fld[cid(ci, jr, ck)] - fld[cid(ci, jl, ck)]) / (ymid[jr] - ymid[jl])) : 0.0;
        }
        const int kl = (ck > 0 && !solid[cid(ci, cj, ck - 1)]) ? (ck - 1) : ck;
        const int kr = (ck + 1 < nz && !solid[cid(ci, cj, ck + 1)]) ? (ck + 1) : ck;
        return (kr > kl) ? ((fld[cid(ci, cj, kr)] - fld[cid(ci, cj, kl)]) / (zmid[kr] - zmid[kl])) : 0.0;
    };

    // Unified conservative momentum evaluator used across predictor step (a), final residual, and CV balance check
    auto eval_cell_mom = [&](int i, int j, int k, double dt_loc, bool use_projected_phi,
                             const std::vector<double> *dp_rc_ptr, bool dp_only,
                             double &r_cons_u, double &r_cons_v, double &r_cons_w,
                             double &ext_x, double &ext_y, double &ext_z,
                             double &cons_ext_x, double &cons_ext_y, double &cons_ext_z,
                             double &du_out, double &dv_out, double &dw_out, double &dp_out) {
        const int id = cid(i, j, k);
        const int ip = cid(i + 1, j, k), im = cid(i - 1, j, k);
        const int jp = cid(i, j + 1, k), jm = cid(i, j - 1, k);
        const int kp = cid(i, j, k + 1), km = cid(i, j, k - 1);
        const double dx_i = dxc[i], dx_p = xmid[i + 1] - xmid[i], dx_m = xmid[i] - xmid[i - 1];
        const double dy_j = dyc[j], dy_p = ymid[j + 1] - ymid[j], dy_m = ymid[j] - ymid[j - 1];
        const double dz_k = dzc[k], dz_p = zmid[k + 1] - zmid[k], dz_m = zmid[k] - zmid[k - 1];
        const double mu_mol_c = (cfg.dynamic_viscosity_override_pa_s > 0.0) ? cfg.dynamic_viscosity_override_pa_s : sutherland_mu(temp_f[id]);
        const double mu_eff_c = mu_mol_c + ((cfg.closure == ViscousClosureMode::Laminar) ? 0.0 : mut[id]);
        const double rho_c = rho_f[id];
        const double uc = u[id], vc = v[id], wc = w[id];
        const double vf = cell_vfluid[id];
        const bool is_cut_id = active_cut_cells && (alpha_cell[id] < 0.999999 || wall_farea[id] > 1e-16);

        const double ax_f = dy_j * dz_k, ay_f = dx_i * dz_k, az_f = dx_i * dy_j;
        double f_conv_x = 0.0, f_conv_y = 0.0, f_conv_z = 0.0;
        double f_press_x = 0.0, f_press_y = 0.0, f_press_z = 0.0;
        double f_visc_x = 0.0, f_visc_y = 0.0, f_visc_z = 0.0;
        double div_mdot = 0.0;
        double diag_ext = 0.0;

        auto accum_face = [&](int nb, int nbi, int nbj, int nbk,
                              int axis, double sgn,
                              double b_f, double area_full,
                              double h_id, double h_nb, double d_coord,
                              double phi_saved, const Vec3d &fctr_f, bool is_closed) {
            if (b_f <= 0.0 || solid[nb]) return;
            const double a_open = b_f * area_full;
            const double w_id = h_nb / std::max(1e-18, h_id + h_nb);
            const double w_nb = 1.0 - w_id;
            const double rho_face = w_id * rho_c + w_nb * rho_f[nb];
            const double mu_mol_nb = (cfg.dynamic_viscosity_override_pa_s > 0.0) ? cfg.dynamic_viscosity_override_pa_s : sutherland_mu(temp_f[nb]);
            const double mu_eff_nb = mu_mol_nb + ((cfg.closure == ViscousClosureMode::Laminar) ? 0.0 : mut[nb]);
            const double mu_face = w_id * mu_eff_c + w_nb * mu_eff_nb;

            double phi_out = 0.0;
            if (!is_closed) {
                if (use_projected_phi) {
                    phi_out = sgn * phi_saved;
                } else {
                    double un_avg = (axis == 0) ? (w_id * uc + w_nb * u[nb])
                                                : ((axis == 1) ? (w_id * vc + w_nb * v[nb]) : (w_id * wc + w_nb * w[nb]));
                    if (cfg.use_rhie_chow && dp_rc_ptr != nullptr) {
                        const double df_rc = 0.5 * ((*dp_rc_ptr)[id] + (*dp_rc_ptr)[nb]);
                        const int lo_id = (sgn > 0.0) ? id : nb;
                        const int hi_id = (sgn > 0.0) ? nb : id;
                        const double gc_avg =
                            (axis == 0) ? (0.5 * (dpdx_c[id] + dpdx_c[nb]))
                                        : ((axis == 1) ? (0.5 * (dpdy_c[id] + dpdy_c[nb]))
                                                       : (0.5 * (dpdz_c[id] + dpdz_c[nb])));
                        un_avg -= df_rc * (face_grad_p_n(lo_id, hi_id, axis, d_coord) - gc_avg);
                    }
                    phi_out = sgn * un_avg * a_open;
                }
            }
            const double visc_diag = (mu_face / rho_c) * a_open / std::max(1e-18, d_coord);
            diag_ext += visc_diag + (cfg.use_central_advection ? 0.5 * std::abs(phi_out) : std::max(0.0, phi_out));
            if (dp_only) return;
            const double mf_out = rho_face * phi_out;
            const double uf = is_closed ? 0.0 : (cfg.use_central_advection ? (w_id * uc + w_nb * u[nb]) : ((mf_out >= 0.0) ? uc : u[nb]));
            const double vf_tr = is_closed ? 0.0 : (cfg.use_central_advection ? (w_id * vc + w_nb * v[nb]) : ((mf_out >= 0.0) ? vc : v[nb]));
            const double wf = is_closed ? 0.0 : (cfg.use_central_advection ? (w_id * wc + w_nb * w[nb]) : ((mf_out >= 0.0) ? wc : w[nb]));
            f_conv_x -= mf_out * uf;
            f_conv_y -= mf_out * vf_tr;
            f_conv_z -= mf_out * wf;
            div_mdot += mf_out;

            const bool cut_adj = is_cut_id || (active_cut_cells && (alpha_cell[nb] < 0.999999 || wall_farea[nb] > 1e-16));
            const double pf = cut_adj
                                  ? 0.5 * ((p[id] + dot3(gp_c[id], fctr_f - cell_ctr[id])) +
                                           (p[nb] + dot3(gp_c[nb], fctr_f - cell_ctr[nb])))
                                  : (w_id * p[id] + w_nb * p[nb]);
            const double s_x = (axis == 0) ? (sgn * a_open) : 0.0;
            const double s_y = (axis == 1) ? (sgn * a_open) : 0.0;
            const double s_z = (axis == 2) ? (sgn * a_open) : 0.0;
            f_press_x -= pf * s_x;
            f_press_y -= pf * s_y;
            f_press_z -= pf * s_z;

            double gu[3][3]{};
            for (int a = 0; a < 3; ++a) {
                if (a == axis) {
                    const double inv_d = sgn / std::max(1e-18, d_coord);
                    gu[0][a] = (u[nb] - uc) * inv_d;
                    gu[1][a] = (v[nb] - vc) * inv_d;
                    gu[2][a] = (w[nb] - wc) * inv_d;
                } else {
                    gu[0][a] = w_id * grad_axis_fluid(u, i, j, k, a) + w_nb * grad_axis_fluid(u, nbi, nbj, nbk, a);
                    gu[1][a] = w_id * grad_axis_fluid(v, i, j, k, a) + w_nb * grad_axis_fluid(v, nbi, nbj, nbk, a);
                    gu[2][a] = w_id * grad_axis_fluid(w, i, j, k, a) + w_nb * grad_axis_fluid(w, nbi, nbj, nbk, a);
                }
            }
            f_visc_x += mu_face * ((gu[0][0] + gu[0][0]) * s_x + (gu[0][1] + gu[1][0]) * s_y + (gu[0][2] + gu[2][0]) * s_z);
            f_visc_y += mu_face * ((gu[1][0] + gu[0][1]) * s_x + (gu[1][1] + gu[1][1]) * s_y + (gu[1][2] + gu[2][1]) * s_z);
            f_visc_z += mu_face * ((gu[2][0] + gu[0][2]) * s_x + (gu[2][1] + gu[1][2]) * s_y + (gu[2][2] + gu[2][2]) * s_z);
        };

        accum_face(ip, i + 1, j, k, 0, +1.0, beta_xp[id], ax_f, 0.5 * dx_i, 0.5 * dxc[i + 1], dx_p, phi_xp[id], fctr_xp[id], is_closed_outer(i, j, k, 0));
        accum_face(im, i - 1, j, k, 0, -1.0, beta_xm[id], ax_f, 0.5 * dx_i, 0.5 * dxc[i - 1], dx_m, phi_xm[id], fctr_xm[id], is_closed_outer(i, j, k, 1));
        accum_face(jp, i, j + 1, k, 1, +1.0, beta_yp[id], ay_f, 0.5 * dy_j, 0.5 * dyc[j + 1], dy_p, phi_yp[id], fctr_yp[id], is_closed_outer(i, j, k, 2));
        accum_face(jm, i, j - 1, k, 1, -1.0, beta_ym[id], ay_f, 0.5 * dy_j, 0.5 * dyc[j - 1], dy_m, phi_ym[id], fctr_ym[id], is_closed_outer(i, j, k, 3));
        accum_face(kp, i, j, k + 1, 2, +1.0, beta_zp[id], az_f, 0.5 * dz_k, 0.5 * dzc[k + 1], dz_p, phi_zp[id], fctr_zp[id], is_closed_outer(i, j, k, 4));
        accum_face(km, i, j, k - 1, 2, -1.0, beta_zm[id], az_f, 0.5 * dz_k, 0.5 * dzc[k - 1], dz_m, phi_zm[id], fctr_zm[id], is_closed_outer(i, j, k, 5));

        Vec3d f_pres_wall{}, f_visc_wall{};
        double diag_wall_ext = 0.0;
        eval_cell_wall_force(id, uc, vc, wc, p[id], gp_c[id], mut[id], temp_f[id], rho_c,
                             f_pres_wall, f_visc_wall, diag_wall_ext);
        f_press_x -= f_pres_wall.x;
        f_press_y -= f_pres_wall.y;
        f_press_z -= f_pres_wall.z;
        f_visc_x -= f_visc_wall.x;
        f_visc_y -= f_visc_wall.y;
        f_visc_z -= f_visc_wall.z;
        diag_ext += diag_wall_ext;
        const double v_stab_frac = is_cut_id ? cfg.small_cell_precond_floor_frac : 0.0;
        if (dp_only) {
            dp_out = assemble_cutcell_momentum_step(
                         cell_vfull[id], vf, rho_c, 0.0, 0.0, 0.0,
                         diag_ext, dt_loc, urf_u, v_stab_frac, cfg.use_consistent_volume_preconditioning)
                         .d_p_coeff;
            return;
        }

        cons_ext_x = f_conv_x + f_press_x + f_visc_x + vf * fx_disk[id];
        cons_ext_y = f_conv_y + f_press_y + f_visc_y + vf * fy_disk[id];
        cons_ext_z = f_conv_z + f_press_z + f_visc_z + vf * fz_disk[id];

        const double net_mdot = div_mdot - rho_c * mms_mass_src[id] * vf;
        const double pred_other_x = f_conv_x + f_visc_x + uc * net_mdot;
        const double pred_other_y = f_conv_y + f_visc_y + vc * net_mdot;
        const double pred_other_z = f_conv_z + f_visc_z + wc * net_mdot;

        const auto evx = assemble_cutcell_momentum_step(
            cell_vfull[id], vf, rho_c, pred_other_x, f_press_x, fx_disk[id] / rho_c,
            diag_ext, dt_loc, urf_u, v_stab_frac, cfg.use_consistent_volume_preconditioning);
        const auto evy = assemble_cutcell_momentum_step(
            cell_vfull[id], vf, rho_c, pred_other_y, f_press_y, fy_disk[id] / rho_c,
            diag_ext, dt_loc, urf_u, v_stab_frac, cfg.use_consistent_volume_preconditioning);
        const auto evz = assemble_cutcell_momentum_step(
            cell_vfull[id], vf, rho_c, pred_other_z, f_press_z, fz_disk[id] / rho_c,
            diag_ext, dt_loc, urf_u, v_stab_frac, cfg.use_consistent_volume_preconditioning);

        ext_x = evx.ext_residual_n;
        ext_y = evy.ext_residual_n;
        ext_z = evz.ext_residual_n;
        const double mass_c = std::max(1e-18, rho_c * vf);
        r_cons_u = cons_ext_x / mass_c;
        r_cons_v = cons_ext_y / mass_c;
        r_cons_w = cons_ext_z / mass_c;
        du_out = evx.precond_update_m_s;
        dv_out = evy.precond_update_m_s;
        dw_out = evz.precond_update_m_s;
        dp_out = evx.d_p_coeff;
    };

    for (int step = 0; step < n_steps; ++step) {
        for (int it = 0; it < iters_per_step; ++it) {
            ++total_iters;
            double mom_l2 = 0.0, mom_vsum = 0.0;
            int fluid_cnt = 0;

            apply_box_bcs(u, v, w, p, true);
            u_prev = u;
            v_prev = v;
            w_prev = w;

            // Cell-centered pressure gradients & cut-cell surface integrals
            compute_pressure_gradients(p);
            std::vector<double> d_p_rc(n_cells, 0.0);
            if (cfg.use_rhie_chow) {
                for (int dp_pass = 0; dp_pass < 2; ++dp_pass) {
                    const std::vector<double> *prev_rc = (dp_pass == 0) ? nullptr : &d_p_rc;
                    std::fill(d_p.begin(), d_p.end(), 0.0);
#ifdef _OPENMP
#pragma omp parallel for schedule(static)
#endif
                    for (int i = 1; i < nx - 1; ++i) {
                        for (int j = 1; j < ny - 1; ++j) {
                            for (int k = 1; k < nz - 1; ++k) {
                                const int id = cid(i, j, k);
                                if (solid[id]) continue;
                                const double dt_loc = (n_steps > 1 || !cfg.stretch_farfield_grid)
                                                          ? dt_pseudo
                                                          : (0.55 * std::cbrt(cell_vfull[id]) / std::max(0.1, V_ref_diag));
                                double ru = 0.0, rv = 0.0, rw = 0.0, ex = 0.0, ey = 0.0, ez = 0.0;
                                double cx = 0.0, cy = 0.0, cz = 0.0, du = 0.0, dv = 0.0, dw = 0.0, dpc = 0.0;
                                eval_cell_mom(i, j, k, dt_loc, false, prev_rc, true,
                                              ru, rv, rw, ex, ey, ez, cx, cy, cz, du, dv, dw, dpc);
                                d_p[id] = dpc;
                            }
                        }
                    }
                    d_p_rc = d_p;
                }
            }

            // (a) Momentum Predictor (consistent extensive balance + preconditioned update)
#ifdef _OPENMP
#pragma omp parallel for reduction(+ : mom_l2, mom_vsum, fluid_cnt) schedule(static)
#endif
            for (int i = 1; i < nx - 1; ++i) {
                for (int j = 1; j < ny - 1; ++j) {
                    for (int k = 1; k < nz - 1; ++k) {
                        const int id = cid(i, j, k);
                        if (solid[id]) {
                            u_star[id] = v_star[id] = w_star[id] = 0.0;
                            continue;
                        }
                        ++fluid_cnt;
                        const double dt_loc = (n_steps > 1 || !cfg.stretch_farfield_grid)
                                                  ? dt_pseudo
                                                  : (0.55 * std::cbrt(cell_vfull[id]) / std::max(0.1, V_ref_diag));
                        double ru = 0.0, rv = 0.0, rw = 0.0, ex = 0.0, ey = 0.0, ez = 0.0;
                        double cx = 0.0, cy = 0.0, cz = 0.0, du = 0.0, dv = 0.0, dw = 0.0, dpc = 0.0;
                        eval_cell_mom(i, j, k, dt_loc, false, &d_p_rc, false,
                                      ru, rv, rw, ex, ey, ez, cx, cy, cz, du, dv, dw, dpc);
                        d_p[id] = dpc;

                        const double raw_ustar = u[id] + urf_u * du;
                        const double raw_vstar = v[id] + urf_u * dv;
                        const double raw_wstar = w[id] + urf_u * dw;
                        const double vlim = std::max(10.0, 5.0 * V_ref_diag);
                        const double cu = std::clamp(raw_ustar, -vlim, vlim);
                        const double cv = std::clamp(raw_vstar, -vlim, vlim);
                        const double cw = std::clamp(raw_wstar, -vlim, vlim);
                        if (std::abs(raw_ustar - cu) > 1e-12) { ++res.clamp_activations; ++res.clamp_counts.velocity; res.corr_delta_vel_sum_m3_s += cell_vfluid[id] * std::abs(cu - raw_ustar); }
                        if (std::abs(raw_vstar - cv) > 1e-12) { ++res.clamp_activations; ++res.clamp_counts.velocity; res.corr_delta_vel_sum_m3_s += cell_vfluid[id] * std::abs(cv - raw_vstar); }
                        if (std::abs(raw_wstar - cw) > 1e-12) { ++res.clamp_activations; ++res.clamp_counts.velocity; res.corr_delta_vel_sum_m3_s += cell_vfluid[id] * std::abs(cw - raw_wstar); }
                        u_star[id] = cu;
                        v_star[id] = cv;
                        w_star[id] = cw;
                        const double vf_m = std::max(1e-18, cell_vfluid[id]);
                        const double mass_m = std::max(1e-18, rho_f[id] * vf_m);
                        const double ax_m = ex / mass_m, ay_m = ey / mass_m, az_m = ez / mass_m;
                        mom_vsum += vf_m;
                        mom_l2 += vf_m * (ax_m * ax_m + ay_m * ay_m + az_m * az_m);
                    }
                }
            }

            const bool sample_stages = (step == n_steps - 1) &&
                                       (it == iters_per_step - 1 ||
                                        (n_steps == 1 && total_iters >= 63 &&
                                         last_cont_res <= 2.0 * cfg.convergence_cont_tol &&
                                         last_mom_res <= 2.0 * cfg.convergence_mom_tol));
            apply_box_bcs(u_star, v_star, w_star, p, false);
            if (effective_redist && cfg.redistribute_before_pressure_correction) {
                apply_srd_velocity(u_star, v_star, w_star);
                apply_box_bcs(u_star, v_star, w_star, p, false);
            }
            if (sample_stages) res.cont_before_pp = measure_cont_stage(u_star, v_star, w_star, true);

            // (b) Cut-Cell Rhie-Chow Face-Flux Divergence & Aperture-Consistent 3D Poisson Pressure Correction
            std::fill(pp.begin(), pp.end(), 0.0);
            double div_l2 = 0.0, compat_sum = 0.0;
            for (int i = 1; i < nx - 1; ++i) {
                const double dx_i = dxc[i], dx_p = xmid[i + 1] - xmid[i], dx_m = xmid[i] - xmid[i - 1];
                for (int j = 1; j < ny - 1; ++j) {
                    const double dy_j = dyc[j], dy_p = ymid[j + 1] - ymid[j], dy_m = ymid[j] - ymid[j - 1];
                    for (int k = 1; k < nz - 1; ++k) {
                        const double dz_k = dzc[k], dz_p = zmid[k + 1] - zmid[k], dz_m = zmid[k] - zmid[k - 1];
                        const int id = cid(i, j, k);
                        if (solid[id]) { div_u[id] = 0.0; continue; }
                        const int ip = cid(i + 1, j, k), im = cid(i - 1, j, k);
                        const int jp = cid(i, j + 1, k), jm = cid(i, j - 1, k);
                        const int kp = cid(i, j, k + 1), km = cid(i, j, k - 1);
                        const double bx_p = beta_xp[id], bx_m = beta_xm[id];
                        const double by_p = beta_yp[id], by_m = beta_ym[id];
                        const double bz_p = beta_zp[id], bz_m = beta_zm[id];

                        auto face_ustar = [&](const std::vector<double> &fld, int nb, double b_f, bool closed_f, double h_id, double h_nb) -> double {
                            if (solid[nb] || b_f <= 0.0 || closed_f) return 0.0;
                            return (h_nb * fld[id] + h_id * fld[nb]) / std::max(1e-18, h_id + h_nb);
                        };
                        double u_fp = face_ustar(u_star, ip, bx_p, is_closed_outer(i, j, k, 0), dx_i, dxc[i + 1]);
                        double u_fm = face_ustar(u_star, im, bx_m, is_closed_outer(i, j, k, 1), dx_i, dxc[i - 1]);
                        double v_fp = face_ustar(v_star, jp, by_p, is_closed_outer(i, j, k, 2), dy_j, dyc[j + 1]);
                        double v_fm = face_ustar(v_star, jm, by_m, is_closed_outer(i, j, k, 3), dy_j, dyc[j - 1]);
                        double w_fp = face_ustar(w_star, kp, bz_p, is_closed_outer(i, j, k, 4), dz_k, dzc[k + 1]);
                        double w_fm = face_ustar(w_star, km, bz_m, is_closed_outer(i, j, k, 5), dz_k, dzc[k - 1]);
                        if (cfg.use_rhie_chow) {
                            if (!solid[ip] && bx_p > 0.0 && !is_closed_outer(i, j, k, 0)) u_fp -= 0.5 * (d_p[id] + d_p[ip]) * (face_grad_p_n(id, ip, 0, dx_p) - 0.5 * (dpdx_c[id] + dpdx_c[ip]));
                            if (!solid[im] && bx_m > 0.0 && !is_closed_outer(i, j, k, 1)) u_fm -= 0.5 * (d_p[id] + d_p[im]) * (face_grad_p_n(im, id, 0, dx_m) - 0.5 * (dpdx_c[im] + dpdx_c[id]));
                            if (!solid[jp] && by_p > 0.0 && !is_closed_outer(i, j, k, 2)) v_fp -= 0.5 * (d_p[id] + d_p[jp]) * (face_grad_p_n(id, jp, 1, dy_p) - 0.5 * (dpdy_c[id] + dpdy_c[jp]));
                            if (!solid[jm] && by_m > 0.0 && !is_closed_outer(i, j, k, 3)) v_fm -= 0.5 * (d_p[id] + d_p[jm]) * (face_grad_p_n(jm, id, 1, dy_m) - 0.5 * (dpdy_c[jm] + dpdy_c[id]));
                            if (!solid[kp] && bz_p > 0.0 && !is_closed_outer(i, j, k, 4)) w_fp -= 0.5 * (d_p[id] + d_p[kp]) * (face_grad_p_n(id, kp, 2, dz_p) - 0.5 * (dpdz_c[id] + dpdz_c[kp]));
                            if (!solid[km] && bz_m > 0.0 && !is_closed_outer(i, j, k, 5)) w_fm -= 0.5 * (d_p[id] + d_p[km]) * (face_grad_p_n(km, id, 2, dz_m) - 0.5 * (dpdz_c[km] + dpdz_c[id]));
                        }
                        phi_xp[id] = u_fp * bx_p * (dy_j * dz_k);
                        phi_xm[id] = u_fm * bx_m * (dy_j * dz_k);
                        phi_yp[id] = v_fp * by_p * (dx_i * dz_k);
                        phi_ym[id] = v_fm * by_m * (dx_i * dz_k);
                        phi_zp[id] = w_fp * bz_p * (dx_i * dy_j);
                        phi_zm[id] = w_fm * bz_m * (dx_i * dy_j);
                        const double net_vflux = (phi_xp[id] - phi_xm[id]) + (phi_yp[id] - phi_ym[id]) +
                                                 (phi_zp[id] - phi_zm[id]) - mms_mass_src[id] * cell_vfluid[id];
                        div_u[id] = net_vflux;
                        compat_sum += net_vflux;
                        const double vf_d = std::max(1e-18, cell_vfluid[id]);
                        const double dv_norm = net_vflux / vf_d;
                        div_l2 += vf_d * dv_norm * dv_norm;
                    }
                }
            }
            const bool pure_neumann_pp = closed_box;
            if (pure_neumann_pp) {
                res.neumann_pressure_nullspace_handled = cfg.pin_neumann_pressure_reference;
                res.neumann_div_compatibility_sum_m3_s = compat_sum;
            }

            const double sor_w = 1.50;
            const int max_sor = (cfg.mms_source_cb || cfg.boundary_mode != ViscousBoundaryMode::ExternalAeroSlipFarfield) ? 128 : 64;
            const double p_body_scale = body_force_max * dom_span_max * rho0;
            const double pp_lim = std::max({500.0, 20.0 * q_dyn, 4.0 * p_body_scale});
            const double p_lim = std::max({2000.0, 6.0 * q_dyn, 4.0 * p_body_scale});
            const double dpp_tol = (cfg.mms_dirichlet_cb || cfg.boundary_mode != ViscousBoundaryMode::ExternalAeroSlipFarfield)
                                     ? (1e-9 * std::max({1.0, q_dyn, p_body_scale}))
                                     : (1e-5 * std::max({1.0, q_dyn, p_body_scale}));
            // Precompute invariant Poisson stencil coefficients once per outer iteration
            for (int i = 1; i < nx - 1; ++i) {
                const double dx_i = dxc[i], dx_p = xmid[i + 1] - xmid[i], dx_m = xmid[i] - xmid[i - 1];
                for (int j = 1; j < ny - 1; ++j) {
                    const double dy_j = dyc[j], dy_p = ymid[j + 1] - ymid[j], dy_m = ymid[j] - ymid[j - 1];
                    for (int k = 1; k < nz - 1; ++k) {
                        const double dz_k = dzc[k], dz_p = zmid[k + 1] - zmid[k], dz_m = zmid[k] - zmid[k - 1];
                        const int id = cid(i, j, k);
                        if (solid[id]) { p_diag[id] = 0.0; continue; }
                        const int ip = cid(i + 1, j, k), im = cid(i - 1, j, k);
                        const int jp = cid(i, j + 1, k), jm = cid(i, j - 1, k);
                        const int kp = cid(i, j, k + 1), km = cid(i, j, k - 1);
                        const double ax_f = dy_j * dz_k, ay_f = dx_i * dz_k, az_f = dx_i * dy_j;
                        const double dxp = (solid[ip] || beta_xp[id] <= 0.0 || is_closed_outer(i, j, k, 0)) ? 0.0 : (0.5 * (d_p[id] + d_p[ip]) * beta_xp[id] * ax_f / dx_p);
                        const double dxm = (solid[im] || beta_xm[id] <= 0.0 || is_closed_outer(i, j, k, 1)) ? 0.0 : (0.5 * (d_p[id] + d_p[im]) * beta_xm[id] * ax_f / dx_m);
                        const double dyp = (solid[jp] || beta_yp[id] <= 0.0 || is_closed_outer(i, j, k, 2)) ? 0.0 : (0.5 * (d_p[id] + d_p[jp]) * beta_yp[id] * ay_f / dy_p);
                        const double dym = (solid[jm] || beta_ym[id] <= 0.0 || is_closed_outer(i, j, k, 3)) ? 0.0 : (0.5 * (d_p[id] + d_p[jm]) * beta_ym[id] * ay_f / dy_m);
                        const double dzp = (solid[kp] || beta_zp[id] <= 0.0 || is_closed_outer(i, j, k, 4)) ? 0.0 : (0.5 * (d_p[id] + d_p[kp]) * beta_zp[id] * az_f / dz_p);
                        const double dzm = (solid[km] || beta_zm[id] <= 0.0 || is_closed_outer(i, j, k, 5)) ? 0.0 : (0.5 * (d_p[id] + d_p[km]) * beta_zm[id] * az_f / dz_m);
                        p_dxp[id] = dxp; p_dxm[id] = dxm;
                        p_dyp[id] = dyp; p_dym[id] = dym;
                        p_dzp[id] = dzp; p_dzm[id] = dzm;
                        p_diag[id] = dxp + dxm + dyp + dym + dzp + dzm;
                    }
                }
            }
            for (int gs = 0; gs < max_sor; ++gs) {
                double max_dpp = 0.0;
                for (int color = 0; color < 2; ++color) {
                    for (int i = 1; i < nx - 1; ++i) {
                        for (int j = 1; j < ny - 1; ++j) {
                            const int k_start = 1 + (((i + j + 1) & 1) != color ? 1 : 0);
                            for (int k = k_start; k < nz - 1; k += 2) {
                                const int id = cid(i, j, k);
                                const double diag = p_diag[id];
                                if (diag <= 1e-22) continue;
                                const int ip = cid(i + 1, j, k), im = cid(i - 1, j, k);
                                const int jp = cid(i, j + 1, k), jm = cid(i, j - 1, k);
                                const int kp = cid(i, j, k + 1), km = cid(i, j, k - 1);
                                const double rhs = (p_dxp[id] * pp[ip] + p_dxm[id] * pp[im] +
                                                    p_dyp[id] * pp[jp] + p_dym[id] * pp[jm] +
                                                    p_dzp[id] * pp[kp] + p_dzm[id] * pp[km]) - div_u[id];
                                const double raw_pp = rhs / diag;
                                const double pp_new = std::clamp(raw_pp, -pp_lim, pp_lim);
                                if (std::abs(raw_pp - pp_new) > 1e-12) { ++res.clamp_activations; ++res.clamp_counts.pressure; res.corr_delta_p_sum_pa_m3 += cell_vfluid[id] * std::abs(pp_new - raw_pp); }
                                const double next_pp = (1.0 - sor_w) * pp[id] + sor_w * pp_new;
                                max_dpp = std::max(max_dpp, std::abs(next_pp - pp[id]));
                                pp[id] = next_pp;
                            }
                        }
                    }
                }
                if (pure_neumann_pp && cfg.pin_neumann_pressure_reference && ((gs & 7) == 7 || gs == max_sor - 1)) {
                    double vsum = 0.0, psum = 0.0;
                    for (int i = 1; i < nx - 1; ++i)
                        for (int j = 1; j < ny - 1; ++j)
                            for (int k = 1; k < nz - 1; ++k) {
                                const int id = cid(i, j, k);
                                if (solid[id]) continue;
                                vsum += cell_vfluid[id];
                                psum += cell_vfluid[id] * pp[id];
                            }
                    const double pp_mean = (vsum > 0.0) ? (psum / vsum) : 0.0;
                    res.neumann_pp_mean_pa = pp_mean;
                    if (std::abs(pp_mean) > 0.0) {
                        for (int i = 1; i < nx - 1; ++i)
                            for (int j = 1; j < ny - 1; ++j)
                                for (int k = 1; k < nz - 1; ++k)
                                    if (!solid[cid(i, j, k)]) pp[cid(i, j, k)] -= pp_mean;
                    }
                }
                if (gs > 8 && max_dpp < dpp_tol) break;
            }
            // Project authoritative Rhie-Chow face volume fluxes in-place for continuity audit & CV force balance
            for (int i = 1; i < nx - 1; ++i) {
                for (int j = 1; j < ny - 1; ++j) {
                    for (int k = 1; k < nz - 1; ++k) {
                        const int id = cid(i, j, k);
                        if (solid[id]) continue;
                        const int ip = cid(i + 1, j, k), im = cid(i - 1, j, k);
                        const int jp = cid(i, j + 1, k), jm = cid(i, j - 1, k);
                        const int kp = cid(i, j, k + 1), km = cid(i, j, k - 1);
                        phi_xp[id] -= p_dxp[id] * (pp[ip] - pp[id]);
                        phi_xm[id] -= p_dxm[id] * (pp[id] - pp[im]);
                        phi_yp[id] -= p_dyp[id] * (pp[jp] - pp[id]);
                        phi_ym[id] -= p_dym[id] * (pp[id] - pp[jm]);
                        phi_zp[id] -= p_dzp[id] * (pp[kp] - pp[id]);
                        phi_zm[id] -= p_dzm[id] * (pp[id] - pp[km]);
                    }
                }
            }
            if (sample_stages) {
                // Measure authoritative Poisson-projected face-flux divergence: sum_f (phi_f_proj) / V_fluid
                double v_sum = 0.0, l1_acc = 0.0, l2_acc = 0.0, linf = 0.0, max_pp_loc = 0.0;
                for (int i = 1; i < nx - 1; ++i) {
                    for (int j = 1; j < ny - 1; ++j) {
                        for (int k = 1; k < nz - 1; ++k) {
                            const int id = cid(i, j, k);
                            if (solid[id]) continue;
                            max_pp_loc = std::max(max_pp_loc, std::abs(pp[id]));
                            const double net_c = (phi_xp[id] - phi_xm[id]) + (phi_yp[id] - phi_ym[id]) +
                                                 (phi_zp[id] - phi_zm[id]) - mms_mass_src[id] * cell_vfluid[id];
                            const double vf = std::max(1e-18, cell_vfluid[id]);
                            const double di = net_c / vf;
                            v_sum += vf;
                            l1_acc += vf * std::abs(di);
                            l2_acc += vf * di * di;
                            linf = std::max(linf, std::abs(di));
                        }
                    }
                }
                res.last_max_pp_pa = max_pp_loc;
                ContinuityStageNorm fp;
                if (v_sum > 0.0) {
                    fp.l1_1_s = l1_acc / v_sum;
                    fp.l2_1_s = std::sqrt(l2_acc / v_sum);
                    fp.linf_1_s = linf;
                    const double scale = l_ref / V_ref_diag;
                    fp.l1_norm = fp.l1_1_s * scale;
                    fp.l2_norm = fp.l2_1_s * scale;
                    fp.linf_norm = fp.linf_1_s * scale;
                }
                res.cont_flux_projected = fp;
            }

            // (c) Velocity & Pressure Correction + Optional State Redistribution
            for (int i = 1; i < nx - 1; ++i) {
                const double dx_p = xmid[i + 1] - xmid[i], dx_m = xmid[i] - xmid[i - 1];
                for (int j = 1; j < ny - 1; ++j) {
                    const double dy_p = ymid[j + 1] - ymid[j], dy_m = ymid[j] - ymid[j - 1];
                    for (int k = 1; k < nz - 1; ++k) {
                        const double dz_p = zmid[k + 1] - zmid[k], dz_m = zmid[k] - zmid[k - 1];
                        const int id = cid(i, j, k);
                        if (solid[id]) continue;
                        const int ip = cid(i + 1, j, k), im = cid(i - 1, j, k);
                        const int jp = cid(i, j + 1, k), jm = cid(i, j - 1, k);
                        const int kp = cid(i, j, k + 1), km = cid(i, j, k - 1);
                        auto face_pp_reg = [&](int nb, double b_f, bool closed_f, double h_id, double h_nb) -> double {
                            if (solid[nb] || b_f <= 0.0 || closed_f) return pp[id];
                            return (h_nb * pp[id] + h_id * pp[nb]) / std::max(1e-18, h_id + h_nb);
                        };
                        double dppx = (face_pp_reg(ip, beta_xp[id], is_closed_outer(i, j, k, 0), dxc[i], dxc[i + 1]) -
                                       face_pp_reg(im, beta_xm[id], is_closed_outer(i, j, k, 1), dxc[i], dxc[i - 1])) / dxc[i];
                        double dppy = (face_pp_reg(jp, beta_yp[id], is_closed_outer(i, j, k, 2), dyc[j], dyc[j + 1]) -
                                       face_pp_reg(jm, beta_ym[id], is_closed_outer(i, j, k, 3), dyc[j], dyc[j - 1])) / dyc[j];
                        double dppz = (face_pp_reg(kp, beta_zp[id], is_closed_outer(i, j, k, 4), dzc[k], dzc[k + 1]) -
                                       face_pp_reg(km, beta_zm[id], is_closed_outer(i, j, k, 5), dzc[k], dzc[k - 1])) / dzc[k];
                        if (active_cut_cells && cfg.use_consistent_volume_preconditioning && needs_lsq_gp[id]) {
                            std::vector<std::pair<Vec3d, double>> pps;
                            pps.reserve(26);
                            for (int di = -1; di <= 1; ++di)
                                for (int dj = -1; dj <= 1; ++dj)
                                    for (int dk = -1; dk <= 1; ++dk) {
                                        if (di == 0 && dj == 0 && dk == 0) continue;
                                        const int nb = cid(i + di, j + dj, k + dk);
                                        if (!solid[nb]) pps.push_back({cell_ctr[nb] - cell_ctr[id], pp[nb] - pp[id]});
                                    }
                            const Vec3d gpp = solve_weighted_lsq_grad(pps, {dppx, dppy, dppz});
                            dppx = gpp.x; dppy = gpp.y; dppz = gpp.z;
                        }
                        u[id] = u_star[id] - d_p[id] * dppx;
                        v[id] = v_star[id] - d_p[id] * dppy;
                        w[id] = w_star[id] - d_p[id] * dppz;
                        const double p_raw = p[id] + urf_p * pp[id];
                        const double p_cl = std::clamp(p_raw, p_bc_gauge - p_lim, p_bc_gauge + p_lim);
                        if (std::abs(p_raw - p_cl) > 1e-12) { ++res.clamp_activations; ++res.clamp_counts.pressure; res.corr_delta_p_sum_pa_m3 += cell_vfluid[id] * std::abs(p_cl - p_raw); }
                        p[id] = p_cl;
                        if (mach_inf > 0.25 && cfg.mms_source_cb == nullptr &&
                            cfg.boundary_mode == ViscousBoundaryMode::ExternalAeroSlipFarfield) {
                            const double p_abs = std::max(1e3, 101325.0 * (rho0 / 1.225) + p[id]);
                            const double r_raw = p_abs / (kRair * temp_f[id]);
                            const double r_cl = std::clamp(r_raw, 0.1 * rho0, 3.0 * rho0);
                            if (std::abs(r_raw - r_cl) > 1e-12) { ++res.clamp_activations; ++res.clamp_counts.density; res.corr_delta_rho_sum_kg += cell_vfluid[id] * std::abs(r_cl - r_raw); }
                            rho_f[id] = r_cl;
                        }
                    }
                }
            }
            if (sample_stages) res.cont_after_pp_pre_redist = measure_cont_stage(u, v, w, true);
            if (effective_redist && !cfg.redistribute_before_pressure_correction) {
                apply_srd_velocity(u, v, w);
            }
            if (sample_stages) res.cont_after_redist = measure_cont_stage(u, v, w, true);
            apply_box_bcs(u, v, w, p, true);
            if (sample_stages) res.cont_after_bc = measure_cont_stage(u, v, w, true);
            u_prev = u;
            v_prev = v;
            w_prev = w;

            // Evaluate raw mass flux & optional outlet scaling (disabled by default!)
            double m_in_tot = 0.0, m_out_tot = 0.0;
            for (int j = 0; j < ny; ++j) {
                for (int k = 0; k < nz; ++k) {
                    const double area = dyc[j] * dzc[k];
                    m_in_tot += rho_f[cid(nx - 1, j, k)] * (-u[cid(nx - 1, j, k)]) * area;
                    m_out_tot += rho_f[cid(1, j, k)] * (-u[cid(1, j, k)]) * area;
                }
            }
            double m_scale = 1.0;
            if (cfg.enable_outlet_flux_correction &&
                cfg.boundary_mode == ViscousBoundaryMode::ExternalAeroSlipFarfield &&
                std::abs(m_out_tot) > 1e-9) {
                const double raw_m_scale = m_in_tot / m_out_tot;
                m_scale = std::clamp(raw_m_scale, 0.85, 1.15);
                if (std::abs(raw_m_scale - m_scale) > 1e-12) { ++res.clamp_activations; ++res.clamp_counts.outlet_scale; }
                res.last_outlet_m_scale = m_scale;
                if (std::abs(m_scale - 1.0) > 1e-6) res.outlet_flux_correction_applied = true;
                for (int j = 0; j < ny; ++j)
                    for (int k = 0; k < nz; ++k)
                        u[cid(0, j, k)] = u[cid(1, j, k)] * m_scale;
            } else {
                res.last_outlet_m_scale = 1.0;
            }

            // Evaluate post-correction discrete continuity divergence using actual fluid volume V_fluid
            double dom_div_l2 = 0.0;
            for (int i = 1; i < nx - 1; ++i) {
                const double dx_i = dxc[i];
                for (int j = 1; j < ny - 1; ++j) {
                    const double dy_j = dyc[j];
                    for (int k = 1; k < nz - 1; ++k) {
                        const double dz_k = dzc[k];
                        const int id = cid(i, j, k);
                        if (solid[id]) continue;
                        const int ip = cid(i + 1, j, k), im = cid(i - 1, j, k);
                        const int jp = cid(i, j + 1, k), jm = cid(i, j - 1, k);
                        const int kp = cid(i, j, k + 1), km = cid(i, j, k - 1);
                        auto face_u_dom = [&](const std::vector<double> &fld, int nb, double b_f, bool closed_f, double h_id, double h_nb) -> double {
                            if (solid[nb] || b_f <= 0.0 || closed_f) return 0.0;
                            return (h_nb * fld[id] + h_id * fld[nb]) / std::max(1e-18, h_id + h_nb);
                        };
                        const double u_fp = face_u_dom(u, ip, beta_xp[id], is_closed_outer(i,j,k,0), dx_i, dxc[i + 1]);
                        const double u_fm = face_u_dom(u, im, beta_xm[id], is_closed_outer(i,j,k,1), dx_i, dxc[i - 1]);
                        const double v_fp = face_u_dom(v, jp, beta_yp[id], is_closed_outer(i,j,k,2), dy_j, dyc[j + 1]);
                        const double v_fm = face_u_dom(v, jm, beta_ym[id], is_closed_outer(i,j,k,3), dy_j, dyc[j - 1]);
                        const double w_fp = face_u_dom(w, kp, beta_zp[id], is_closed_outer(i,j,k,4), dz_k, dzc[k + 1]);
                        const double w_fm = face_u_dom(w, km, beta_zm[id], is_closed_outer(i,j,k,5), dz_k, dzc[k - 1]);
                        const double nv = (u_fp * beta_xp[id] - u_fm * beta_xm[id]) * (dy_j * dz_k) +
                                          (v_fp * beta_yp[id] - v_fm * beta_ym[id]) * (dx_i * dz_k) +
                                          (w_fp * beta_zp[id] - w_fm * beta_zm[id]) * (dx_i * dy_j) -
                                          mms_mass_src[id] * cell_vfluid[id];
                        const double vf_d = std::max(1e-18, cell_vfluid[id]);
                        const double dv_c = nv / vf_d;
                        dom_div_l2 += vf_d * dv_c * dv_c;
                    }
                }
            }

            // (d) Full Menter SST-2003 Closure (3D cross-diffusion + advection + F1/F2) + Explicit Thermal BCs
            for (int i = 1; i < nx - 1; ++i) {
                const double dx_i = dxc[i], dx_p = xmid[i + 1] - xmid[i], dx_m = xmid[i] - xmid[i - 1];
                const double ax2 = 1.0 / (dx_i * dx_p), ax2m = 1.0 / (dx_i * dx_m);
                for (int j = 1; j < ny - 1; ++j) {
                    const double dy_j = dyc[j], dy_p = ymid[j + 1] - ymid[j], dy_m = ymid[j] - ymid[j - 1];
                    const double ay2 = 1.0 / (dy_j * dy_p), ay2m = 1.0 / (dy_j * dy_m);
                    for (int k = 1; k < nz - 1; ++k) {
                        const double dz_k = dzc[k], dz_p = zmid[k + 1] - zmid[k], dz_m = zmid[k] - zmid[k - 1];
                        const double az2 = 1.0 / (dz_k * dz_p), az2m = 1.0 / (dz_k * dz_m);
                        const int id = cid(i, j, k);
                        if (solid[id]) continue;
                        const int ip = cid(i + 1, j, k), im = cid(i - 1, j, k);
                        const int jp = cid(i, j + 1, k), jm = cid(i, j - 1, k);
                        const int kp = cid(i, j, k + 1), km = cid(i, j, k - 1);

                        const double up_x = solid[ip] ? 0.0 : u[ip], um_x = solid[im] ? 0.0 : u[im];
                        const double vp_y = solid[jp] ? 0.0 : v[jp], vm_y = solid[jm] ? 0.0 : v[jm];
                        const double wp_z = solid[kp] ? 0.0 : w[kp], wm_z = solid[km] ? 0.0 : w[km];
                        const double dudx = (up_x - um_x) / (dx_p + dx_m), dudy = ((solid[jp] ? 0.0 : u[jp]) - (solid[jm] ? 0.0 : u[jm])) / (dy_p + dy_m), dudz = ((solid[kp] ? 0.0 : u[kp]) - (solid[km] ? 0.0 : u[km])) / (dz_p + dz_m);
                        const double dvdx = ((solid[ip] ? 0.0 : v[ip]) - (solid[im] ? 0.0 : v[im])) / (dx_p + dx_m), dvdy = (vp_y - vm_y) / (dy_p + dy_m), dvdz = ((solid[kp] ? 0.0 : v[kp]) - (solid[km] ? 0.0 : v[km])) / (dz_p + dz_m);
                        const double dwdx = ((solid[ip] ? 0.0 : w[ip]) - (solid[im] ? 0.0 : w[im])) / (dx_p + dx_m), dwdy = ((solid[jp] ? 0.0 : w[jp]) - (solid[jm] ? 0.0 : w[jm])) / (dy_p + dy_m), dwdz = (wp_z - wm_z) / (dz_p + dz_m);

                        const double sxx = dudx, syy = dvdy, szz = dwdz;
                        const double sxy = 0.5 * (dudy + dvdx), sxz = 0.5 * (dudz + dwdx), syz = 0.5 * (dvdz + dwdy);
                        const double s_mag = std::sqrt(2.0 * (sxx*sxx + syy*syy + szz*szz + 2.0 * (sxy*sxy + sxz*sxz + syz*syz)));
                        const double mu_mol = (cfg.dynamic_viscosity_override_pa_s > 0.0) ? cfg.dynamic_viscosity_override_pa_s : sutherland_mu(temp_f[id]);

                        if (cfg.closure == ViscousClosureMode::Laminar) {
                            mut[id] = 0.0;
                        } else if (cfg.closure == ViscousClosureMode::LES_Smagorinsky) {
                            const double cs = 0.16;
                            const double y_p = wall_dist[id] * std::sqrt(rho_f[id] * std::max(0.01, s_mag) / mu_mol);
                            const double damp = 1.0 - std::exp(-y_p / 25.0);
                            mut[id] = rho_f[id] * std::pow(cs * damp * delta_les, 2.0) * s_mag;
                        } else {
                            // Full Menter SST-2003 (NASA TMR): 3D grad(k).grad(omega), cross-diffusion, upwind advection, F1/F2
                            const double yw = std::max(1e-7, wall_dist[id]);
                            const double nu = mu_mol / rho_f[id];
                            const double kc = std::max(1e-8, k_t[id]);
                            const double oc = std::max(1e-2, om_t[id]);

                            const double dkdx = ((solid[ip] ? kc : k_t[ip]) - (solid[im] ? kc : k_t[im])) / (dx_p + dx_m);
                            const double dkdy = ((solid[jp] ? kc : k_t[jp]) - (solid[jm] ? kc : k_t[jm])) / (dy_p + dy_m);
                            const double dkdz = ((solid[kp] ? kc : k_t[kp]) - (solid[km] ? kc : k_t[km])) / (dz_p + dz_m);
                            const double dwdx_w = ((solid[ip] ? oc : om_t[ip]) - (solid[im] ? oc : om_t[im])) / (dx_p + dx_m);
                            const double dwdy_w = ((solid[jp] ? oc : om_t[jp]) - (solid[jm] ? oc : om_t[jm])) / (dy_p + dy_m);
                            const double dwdz_w = ((solid[kp] ? oc : om_t[kp]) - (solid[km] ? oc : om_t[km])) / (dz_p + dz_m);
                            const double gkgw = dkdx * dwdx_w + dkdy * dwdy_w + dkdz * dwdz_w;

                            const double arg2 = std::max(2.0 * std::sqrt(kc) / (kSstBetaStar * oc * yw), 500.0 * nu / (yw * yw * oc));
                            const double f2 = std::tanh(arg2 * arg2);
                            const double cd_kw = std::max(1e-10, 2.0 * rho_f[id] * kSstSigW2 / oc * gkgw);
                            const double arg1 = std::min(arg2, 4.0 * rho_f[id] * kSstSigW2 * kc / (cd_kw * yw * yw));
                            const double f1 = std::tanh(std::pow(arg1, 4.0));

                            const double beta = f1 * kSstBeta1 + (1.0 - f1) * kSstBeta2;
                            const double gamma_sst = f1 * kSstGamma1 + (1.0 - f1) * kSstGamma2;
                            const double sigma_k = f1 * kSstSigK1 + (1.0 - f1) * kSstSigK2;
                            const double sigma_w = f1 * kSstSigW1 + (1.0 - f1) * kSstSigW2;

                            double l_turb = std::sqrt(kc) / (kSstBetaStar * oc);
                            if (cfg.closure == ViscousClosureMode::DDES_SST) {
                                const double rd = compute_ddes_delay_rd(
                                    mut[id] / rho_f[id], nu,
                                    dudx, dudy, dudz,
                                    dvdx, dvdy, dvdz,
                                    dwdx, dwdy, dwdz,
                                    yw, kSstKappa);
                                const double fd = 1.0 - std::tanh(std::pow(8.0 * rd, 3.0));
                                l_turb = l_turb - fd * std::max(0.0, l_turb - 0.65 * delta_les);
                            }
                            const double eps_eff = std::max(1e-6, std::pow(kc, 1.5) / std::max(1e-6, l_turb));
                            const double pk = std::min(mut[id] * s_mag * s_mag, 10.0 * rho_f[id] * eps_eff);

                            const double adv_k_c = (std::max(u[id], 0.0) / dx_m + std::max(-u[id], 0.0) / dx_p) +
                                                   (std::max(v[id], 0.0) / dy_m + std::max(-v[id], 0.0) / dy_p) +
                                                   (std::max(w[id], 0.0) / dz_m + std::max(-w[id], 0.0) / dz_p);
                            const double adv_k_nbr = ((u[id] >= 0.0 ? u[id] * k_t[im] / dx_m : -u[id] * k_t[ip] / dx_p) +
                                                      (v[id] >= 0.0 ? v[id] * k_t[jm] / dy_m : -v[id] * k_t[jp] / dy_p) +
                                                      (w[id] >= 0.0 ? w[id] * k_t[km] / dz_m : -w[id] * k_t[kp] / dz_p));
                            const double diff_k = mu_mol + sigma_k * mut[id];
                            const double nbr_k = (k_t[ip] * ax2 + k_t[im] * ax2m + k_t[jp] * ay2 + k_t[jm] * ay2m + k_t[kp] * az2 + k_t[km] * az2m);
                            const double sum_d2 = ax2 + ax2m + ay2 + ay2m + az2 + az2m;
                            const double k_num = kc + dt_pseudo * (adv_k_nbr + (pk + diff_k * nbr_k) / rho_f[id]);
                            const double k_den = 1.0 + dt_pseudo * (adv_k_c + (rho_f[id] * eps_eff / kc + diff_k * sum_d2) / rho_f[id]);
                            const double k_raw = k_num / std::max(1e-12, k_den);
                            const double k_cl = std::clamp(k_raw, 1e-10, 0.45 * V_ref * V_ref);
                            if (std::abs(k_raw - k_cl) > 1e-12) { ++res.clamp_activations; ++res.clamp_counts.turbulence_k; res.corr_delta_k_sum_m5_s2 += cell_vfluid[id] * std::abs(k_cl - k_raw); }
                            k_t[id] = k_cl;

                            const double pw = gamma_sst * (rho_f[id] / std::max(1e-8, mut[id] + mu_mol)) * pk;
                            const double cross_diff = 2.0 * (1.0 - f1) * rho_f[id] * kSstSigW2 * gkgw / oc;
                            const double cross_pos = std::max(0.0, cross_diff);
                            const double cross_neg = std::max(0.0, -cross_diff);
                            const double adv_w_nbr = ((u[id] >= 0.0 ? u[id] * om_t[im] / dx_m : -u[id] * om_t[ip] / dx_p) +
                                                      (v[id] >= 0.0 ? v[id] * om_t[jm] / dy_m : -v[id] * om_t[jp] / dy_p) +
                                                      (w[id] >= 0.0 ? w[id] * om_t[km] / dz_m : -w[id] * om_t[kp] / dz_p));
                            const double diff_w = mu_mol + sigma_w * mut[id];
                            const double nbr_w = (om_t[ip] * ax2 + om_t[im] * ax2m + om_t[jp] * ay2 + om_t[jm] * ay2m + om_t[kp] * az2 + om_t[km] * az2m);
                            const double om_num = oc + dt_pseudo * (adv_w_nbr + (pw + cross_pos + diff_w * nbr_w) / rho_f[id]);
                            const double om_den = 1.0 + dt_pseudo * (adv_k_c + (beta * rho_f[id] * oc + cross_neg / oc + diff_w * sum_d2) / rho_f[id]);
                            const double om_raw = om_num / std::max(1e-12, om_den);
                            const double om_cl = std::clamp(om_raw, 0.05, 1e6);
                            if (std::abs(om_raw - om_cl) > 1e-12) { ++res.clamp_activations; ++res.clamp_counts.turbulence_omega; res.corr_delta_omega_sum_m3_s += cell_vfluid[id] * std::abs(om_cl - om_raw); }
                            om_t[id] = om_cl;

                            const double mut_raw = rho_f[id] * kSstA1 * k_t[id] / std::max(kSstA1 * om_t[id], s_mag * f2);
                            const double mut_cap = 50000.0 * mu_mol;
                            const double mut_cl = std::clamp(mut_raw, 0.0, mut_cap);
                            if (std::abs(mut_raw - mut_cl) > 1e-12) { ++res.clamp_activations; ++res.clamp_counts.eddy_viscosity; ++res.mut_cap_activations; }
                            mut[id] = mut_cl;
                        }

                        if (cfg.enable_cht_thermal) {
                            const double v_loc2 = u[id]*u[id] + v[id]*v[id] + w[id]*w[id];
                            const double t_eq = t_inf + 0.89 * (V_ref * V_ref - v_loc2) / (2.0 * kCpAir);
                            const double alpha_th = ((mu_mol / kPr) + (mut[id] / kPrTurb)) / rho_f[id];
                            const double lap_t = (temp_f[ip] - temp_f[id]) * ax2 - (temp_f[id] - temp_f[im]) * ax2m +
                                                 (temp_f[jp] - temp_f[id]) * ay2 - (temp_f[id] - temp_f[jm]) * ay2m +
                                                 (temp_f[kp] - temp_f[id]) * az2 - (temp_f[id] - temp_f[km]) * az2m;
                            double wall_src = 0.0;
                            const bool adj_wall = (wall_farea[id] > 0.0) || solid[ip] || solid[im] || solid[jp] || solid[jm] || solid[kp] || solid[km];
                            if (adj_wall) {
                                const double y_th = std::max(1e-5, wall_dist[id]);
                                if (cfg.thermal_bc == ViscousThermalBc::Isothermal) {
                                    const double k_th = rho_f[id] * kCpAir * alpha_th;
                                    const double q_iso = k_th * (cfg.wall_temperature_k - temp_f[id]) / y_th;
                                    wall_src = q_iso / (rho_f[id] * kCpAir * y_th);
                                } else if (cfg.thermal_bc == ViscousThermalBc::PrescribedHeatFlux) {
                                    // q_wall > 0 = heat entering fluid from wall (q_wall = -q_cond . n_b)
                                    wall_src = cfg.wall_heat_flux_w_m2 / (rho_f[id] * kCpAir * y_th);
                                }
                            }
                            const double dtemp = dt_pseudo * (alpha_th * lap_t + wall_src) + 0.15 * (t_eq - temp_f[id]);
                            const double t_raw = temp_f[id] + 0.45 * dtemp;
                            const double t_cl = std::clamp(t_raw, 150.0, 2400.0);
                            if (std::abs(t_raw - t_cl) > 1e-12) { ++res.clamp_activations; ++res.clamp_counts.temperature; }
                            temp_f[id] = t_cl;
                        }
                    }
                }
            }

            const double denom_v = std::max(1e-18, mom_vsum);
            last_cont_res = std::sqrt(div_l2 / denom_v) * (l_ref / V_ref_diag);
            last_dom_cont_res = std::sqrt(dom_div_l2 / denom_v) * (l_ref / V_ref_diag);
            last_mom_res = std::sqrt(mom_l2 / denom_v) * (l_ref / (V_ref_diag * V_ref_diag));
            if (total_iters == 1 && !res.checkpoint_loaded) {
                res.continuity_residual_initial = last_cont_res;
                res.momentum_residual_initial = last_mom_res;
            }
            if (!std::isfinite(last_cont_res) || !std::isfinite(last_mom_res) || !std::isfinite(last_dom_cont_res)) {
                res.nonfinite_detected = true;
                res.termination_reason = "NONFINITE_ABORT";
                res.converged = false;
                res.valid = false;
                return res;
            }
            {
                // Monitor raw/corrected mass imbalance and total (pressure + viscous) lift/drag estimate without negative clipping
                const double kNaNMon = std::numeric_limits<double>::quiet_NaN();
                const Vec3d v_inf_mon = (V_inf > 1e-12) ? Vec3d{u_inf / V_inf, v_inf / V_inf, w_inf / V_inf} : Vec3d{-1.0, 0.0, 0.0};
                const Vec3d e_L_mon{std::sin(alpha_rad), 0.0, std::cos(alpha_rad)};
                double fx_tot_i = 0.0, fy_tot_i = 0.0, fz_tot_i = 0.0;
                for (int id = 0; id < n_cells; ++id) {
                    if (solid[id] || wall_farea[id] <= 0.0) continue;
                    const double ws_m = norm3(wall_svec[id]);
                    fx_tot_i += p[id] * wall_svec[id].x;
                    fy_tot_i += p[id] * wall_svec[id].y;
                    fz_tot_i += p[id] * wall_svec[id].z;
                    if (ws_m > 1e-16) {
                        const Vec3d n_fl = (-1.0 / ws_m) * wall_svec[id];
                        const Vec3d vel_c{u[id], v[id], w[id]};
                        const Vec3d v_t = vel_c - dot3(vel_c, n_fl) * n_fl;
                        const double mu_mc = (cfg.dynamic_viscosity_override_pa_s > 0.0) ? cfg.dynamic_viscosity_override_pa_s : sutherland_mu(temp_f[id]);
                        const double mu_ec = mu_mc + ((cfg.closure == ViscousClosureMode::Laminar) ? 0.0 : mut[id]);
                        const double y_w = std::max(1e-6, wall_dist[id]);
                        const double wc_f = mu_ec * wall_farea[id] / y_w;
                        fx_tot_i += wc_f * v_t.x;
                        fy_tot_i += wc_f * v_t.y;
                        fz_tot_i += wc_f * v_t.z;
                    }
                }
                const bool mon_coeffs = (q_dyn > 1e-12 && s_ref > 0.0);
                const Vec3d f_mon{fx_tot_i, fy_tot_i, fz_tot_i};
                const double cl_i = mon_coeffs ? (dot3(f_mon, e_L_mon) / (q_dyn * s_ref)) : kNaNMon;
                const double cd_i = mon_coeffs ? (dot3(f_mon, v_inf_mon) / (q_dyn * s_ref)) : kNaNMon;
                double raw_m_err = (std::abs(m_in_tot) > 1e-9) ? 100.0 * std::abs(m_in_tot - m_out_tot) / std::abs(m_in_tot) : 0.0;
                double corr_m_err = (std::abs(m_in_tot) > 1e-9) ? 100.0 * std::abs(m_in_tot - m_out_tot * m_scale) / std::abs(m_in_tot) : 0.0;
                const ViscousIterDiag iter_diag{total_iters, last_cont_res, last_mom_res, raw_m_err, corr_m_err, m_scale, cl_i, cd_i};
                res.residual_history.push_back(iter_diag);
                if (cfg.progress_cb && !cfg.progress_cb(iter_diag)) {
                    res.canceled_by_user = true;
                    res.termination_reason = "CANCELLED";
                    res.iterations_run = total_iters;
                    res.continuity_residual = last_cont_res;
                    res.domain_continuity_residual = last_dom_cont_res;
                    res.momentum_residual = last_mom_res;
                    res.recomputed_final_cont_residual = std::numeric_limits<double>::quiet_NaN();
                    res.recomputed_final_momentum_residual = std::numeric_limits<double>::quiet_NaN();
                    res.converged = false;
                    res.valid = false;
                    return res;
                }
                if (n_steps == 1 && total_iters >= 64 &&
                    last_cont_res <= cfg.convergence_cont_tol &&
                    last_mom_res <= cfg.convergence_mom_tol) {
                    bool qoi_ready = !mon_coeffs;
                    if (!qoi_ready && res.residual_history.size() >= 6) {
                        const std::size_t nh = res.residual_history.size();
                        double mn_cl = res.residual_history[nh - 6].cl_est, mx_cl = mn_cl;
                        double mn_cd = res.residual_history[nh - 6].cd_est, mx_cd = mn_cd;
                        bool all_fin = std::isfinite(mn_cl) && std::isfinite(mn_cd);
                        for (std::size_t hi = nh - 5; hi < nh; ++hi) {
                            const double vc_l = res.residual_history[hi].cl_est;
                            const double vc_d = res.residual_history[hi].cd_est;
                            if (!std::isfinite(vc_l) || !std::isfinite(vc_d)) { all_fin = false; break; }
                            mn_cl = std::min(mn_cl, vc_l); mx_cl = std::max(mx_cl, vc_l);
                            mn_cd = std::min(mn_cd, vc_d); mx_cd = std::max(mx_cd, vc_d);
                        }
                        qoi_ready = all_fin && (mx_cl - mn_cl) <= cfg.convergence_qoi_tol && (mx_cd - mn_cd) <= cfg.convergence_qoi_tol;
                    }
                    if (qoi_ready) {
                        compute_pressure_gradients(p);
                        const auto cont_check = measure_cont_stage(u, v, w, true);
                        double chk_vol = 0.0, chk_acc2 = 0.0;
                        for (int ci = 1; ci < nx - 1; ++ci) {
                            for (int cj = 1; cj < ny - 1; ++cj) {
                                for (int ck = 1; ck < nz - 1; ++ck) {
                                    const int cid_chk = cid(ci, cj, ck);
                                    if (solid[cid_chk]) continue;
                                    const double dt_loc = !cfg.stretch_farfield_grid
                                                              ? dt_pseudo
                                                              : (0.55 * std::cbrt(cell_vfull[cid_chk]) / std::max(0.1, V_ref_diag));
                                    double ru_c = 0.0, rv_c = 0.0, rw_c = 0.0, ex = 0.0, ey = 0.0, ez = 0.0;
                                    double cx = 0.0, cy = 0.0, cz = 0.0, du_d = 0.0, dv_d = 0.0, dw_d = 0.0, dp_d = 0.0;
                                    eval_cell_mom(ci, cj, ck, dt_loc, true, nullptr, false, ru_c, rv_c, rw_c, ex, ey, ez, cx, cy, cz, du_d, dv_d, dw_d, dp_d);
                                    const double vf = std::max(1e-18, cell_vfluid[cid_chk]);
                                    chk_vol += vf;
                                    chk_acc2 += vf * (ru_c * ru_c + rv_c * rv_c + rw_c * rw_c);
                                }
                            }
                        }
                        const double chk_mom_norm = (chk_vol > 0.0)
                                                        ? (std::sqrt(chk_acc2 / chk_vol) * (l_ref / (V_ref_diag * V_ref_diag)))
                                                        : 1e9;
                        if (cont_check.l2_norm <= cfg.convergence_cont_tol && chk_mom_norm <= cfg.convergence_mom_tol) {
                            break;
                        }
                    }
                }
            }
        }

        if (n_steps > 1) {
            // Track instantaneous vertical force fluctuation during transient DDES/LES
            double fz_inst = 0.0;
            for (int i = 1; i < nx - 1; ++i) {
                for (int j = 1; j < ny - 1; ++j) {
                    for (int k = 1; k < nz - 1; ++k) {
                        const int id = cid(i, j, k);
                        if (solid[id]) continue;
                        if (solid[cid(i, j, k - 1)]) fz_inst += p[id] * dx * dy;
                        if (solid[cid(i, j, k + 1)]) fz_inst -= p[id] * dx * dy;
                    }
                }
            }
            transient_cl_hist.push_back(fz_inst / std::max(1e-6, q_dyn * s_ref));
        }
    }

    res.iterations_run = total_iters;
    res.continuity_residual = last_cont_res;
    res.domain_continuity_residual = last_dom_cont_res;
    res.momentum_residual = last_mom_res;
    compute_pressure_gradients(p);
    res.cont_final = measure_cont_stage(u, v, w, true);
    res.recomputed_final_cont_residual = res.cont_final.l2_norm;
    {
        // Evaluate independent final-state physical momentum residual via shared assembly (whole/near-wall/cut/regular + conservative)
        double fin_mom_l2 = 0.0;
        int fin_fcnt = 0;
        double vol_tot = 0.0, acc2_tot = 0.0, ext2_tot = 0.0, cons_ext2_tot = 0.0;
        double acc_linf = 0.0, ext_linf = 0.0;
        double nw_vol = 0.0, nw_acc2 = 0.0;
        double cut_vol = 0.0, cut_acc2 = 0.0, cut_max_n = 0.0, cut_max_a = 0.0;
        double reg_vol = 0.0, reg_acc2 = 0.0;
        for (int i = 1; i < nx - 1; ++i) {
            for (int j = 1; j < ny - 1; ++j) {
                for (int k = 1; k < nz - 1; ++k) {
                    const int id = cid(i, j, k);
                    if (solid[id]) continue;
                    ++fin_fcnt;
                    const double dt_loc = (n_steps > 1 || !cfg.stretch_farfield_grid)
                                              ? dt_pseudo
                                              : (0.55 * std::cbrt(cell_vfull[id]) / std::max(0.1, V_ref_diag));
                    double ru_f = 0.0, rv_f = 0.0, rw_f = 0.0;
                    double ex = 0.0, ey = 0.0, ez = 0.0;
                    double cx = 0.0, cy = 0.0, cz = 0.0;
                    double du_d = 0.0, dv_d = 0.0, dw_d = 0.0, dp_d = 0.0;
                    eval_cell_mom(i, j, k, dt_loc, true, nullptr, false, ru_f, rv_f, rw_f, ex, ey, ez, cx, cy, cz, du_d, dv_d, dw_d, dp_d);
                    const double r2 = ru_f * ru_f + rv_f * rv_f + rw_f * rw_f;
                    const double e2 = ex * ex + ey * ey + ez * ez;
                    const double c2 = cx * cx + cy * cy + cz * cz;
                    const double r_mag = std::sqrt(r2), e_mag = std::sqrt(e2);
                    const double vf = std::max(1e-18, cell_vfluid[id]);
                    fin_mom_l2 += r2;
                    vol_tot += vf;
                    acc2_tot += vf * r2;
                    ext2_tot += e2;
                    cons_ext2_tot += c2;
                    acc_linf = std::max(acc_linf, r_mag);
                    ext_linf = std::max(ext_linf, e_mag);
                    const bool is_cut = active_cut_cells && (alpha_cell[id] < 0.9999);
                    const bool is_nw = is_cut || (wall_farea[id] > 0.0) ||
                                       solid[cid(i+1,j,k)] || solid[cid(i-1,j,k)] ||
                                       solid[cid(i,j+1,k)] || solid[cid(i,j-1,k)] ||
                                       solid[cid(i,j,k+1)] || solid[cid(i,j,k-1)];
                    if (is_nw) { nw_vol += vf; nw_acc2 += vf * r2; }
                    if (is_cut) {
                        cut_vol += vf; cut_acc2 += vf * r2;
                        cut_max_n = std::max(cut_max_n, e_mag);
                        cut_max_a = std::max(cut_max_a, r_mag);
                    } else {
                        reg_vol += vf; reg_acc2 += vf * r2;
                    }
                }
            }
        }
        const double mom_norm_scale = l_ref / (V_ref_diag * V_ref_diag);
        if (vol_tot > 0.0) {
            res.phys_mom_accel_l2_m_s2 = std::sqrt(acc2_tot / vol_tot);
            res.momentum_residual_raw_m_s2 = res.phys_mom_accel_l2_m_s2;
            res.phys_mom_norm_l2 = res.phys_mom_accel_l2_m_s2 * mom_norm_scale;
            res.recomputed_final_momentum_residual = res.phys_mom_norm_l2;
            res.phys_mom_accel_linf_m_s2 = acc_linf;
            res.phys_mom_ext_l2_n = std::sqrt(ext2_tot / std::max(1, fin_fcnt));
            res.phys_mom_ext_linf_n = ext_linf;
            res.phys_mom_cons_ext_l2_n = std::sqrt(cons_ext2_tot / std::max(1, fin_fcnt));
            if (nw_vol > 0.0) res.phys_mom_near_wall_l2 = std::sqrt(nw_acc2 / nw_vol) * mom_norm_scale;
            if (cut_vol > 0.0) {
                res.phys_mom_cut_cell_l2 = std::sqrt(cut_acc2 / cut_vol) * mom_norm_scale;
                res.phys_mom_cut_cell_max_n = cut_max_n;
                res.phys_mom_cut_cell_max_m_s2 = cut_max_a;
            }
            if (reg_vol > 0.0) res.phys_mom_regular_cell_l2 = std::sqrt(reg_acc2 / reg_vol) * mom_norm_scale;
        } else {
            const double fin_raw = std::sqrt(fin_mom_l2 / std::max(1, fin_fcnt));
            res.momentum_residual_raw_m_s2 = fin_raw;
            res.recomputed_final_momentum_residual = fin_raw * mom_norm_scale;
        }
    }
    if (p_solve_offset != 0.0) {
        for (double &pv : p) pv += p_solve_offset;
        compute_pressure_gradients(p);
    }
    res.continuity_reduction_ratio = (std::isfinite(res.continuity_residual_initial) && res.continuity_residual_initial > 1e-12)
                                         ? (last_cont_res / res.continuity_residual_initial) : 1.0;
    res.momentum_reduction_ratio = (std::isfinite(res.momentum_residual_initial) && res.momentum_residual_initial > 1e-12)
                                       ? (last_mom_res / res.momentum_residual_initial) : 1.0;
    const bool has_aero_coeffs_mon = (q_dyn > 1e-12 && s_ref > 0.0);
    if (res.residual_history.size() >= 6 && has_aero_coeffs_mon) {
        const std::size_t n_h = res.residual_history.size();
        double min_cl = res.residual_history[n_h - 6].cl_est, max_cl = min_cl;
        double min_cd = res.residual_history[n_h - 6].cd_est, max_cd = min_cd;
        bool fin_tail = std::isfinite(min_cl) && std::isfinite(min_cd);
        for (std::size_t hi = n_h - 5; hi < n_h; ++hi) {
            const double vc_l = res.residual_history[hi].cl_est;
            const double vc_d = res.residual_history[hi].cd_est;
            if (!std::isfinite(vc_l) || !std::isfinite(vc_d)) { fin_tail = false; break; }
            min_cl = std::min(min_cl, vc_l); max_cl = std::max(max_cl, vc_l);
            min_cd = std::min(min_cd, vc_d); max_cd = std::max(max_cd, vc_d);
        }
        if (fin_tail) {
            res.cl_tail_delta = max_cl - min_cl;
            res.cd_tail_delta = max_cd - min_cd;
        }
    }
    const bool steady_qoi_ok = (n_steps > 1) || !has_aero_coeffs_mon ||
                               (std::isfinite(res.cl_tail_delta) && std::isfinite(res.cd_tail_delta) &&
                                (res.cl_tail_delta <= cfg.convergence_qoi_tol) &&
                                (res.cd_tail_delta <= cfg.convergence_qoi_tol));
    res.converged = !res.nonfinite_detected && !res.canceled_by_user &&
                    std::isfinite(res.recomputed_final_cont_residual) &&
                    std::isfinite(res.recomputed_final_momentum_residual) &&
                    std::isfinite(res.phys_mom_norm_l2) &&
                    (res.recomputed_final_cont_residual <= cfg.convergence_cont_tol) &&
                    (res.recomputed_final_momentum_residual <= cfg.convergence_mom_tol) &&
                    (res.phys_mom_norm_l2 <= cfg.convergence_mom_tol) &&
                    steady_qoi_ok;
    res.termination_reason = res.converged ? "CONVERGED" : "ITERATION_LIMIT";
    if (res.outlet_flux_correction_applied) {
        res.warnings.push_back("Outlet velocity scaling applied; inspect raw_mass_imbalance_pct for uncorrected interior continuity error.");
        res.fallback_occurred = true;
        res.fallback_reason = "OutletVelocityFluxScalingApplied";
    }
    if (mach_inf > 0.30) {
        res.warnings.push_back("Incompressible SIMPLE solver extrapolated above M=0.30 via Prandtl-Glauert/empirical wave drag.");
        res.fallback_occurred = true;
        if (!res.fallback_reason.empty()) res.fallback_reason += ";";
        res.fallback_reason += "PrandtlGlauert_EmpiricalWaveDrag_AboveM030";
    }

    // 5. Wall Surface Pressure, Skin Friction Cf, Actual y+ Distribution & Integrated Forces/Moments
    double fx_p = 0.0, fy_p = 0.0, fz_p = 0.0;
    double fx_v = 0.0, fy_v = 0.0, fz_v = 0.0;
    double mx_tot = 0.0, my_tot = 0.0, mz_tot = 0.0;
    double sum_cf_a = 0.0, sum_yp_a = 0.0, area_wall_tot = 0.0;
    double min_dw = std::numeric_limits<double>::max();
    double min_yp = std::numeric_limits<double>::max(), max_yp = 0.0, max_tw = t_inf;
    int wall_face_cnt = 0, sep_face_cnt = 0;
    std::vector<double> wall_yp_vals;
    const Vec3d v_inf_hat = (V_inf > 1e-12) ? Vec3d{u_inf / V_inf, v_inf / V_inf, w_inf / V_inf} : Vec3d{-1.0, 0.0, 0.0};
    const Vec3d r_ref{cfg.moment_ref_m[0], cfg.moment_ref_m[1], cfg.moment_ref_m[2]};

    auto accumulate_cell_walls_surface = [&](int gid) {
        const auto &wlist = cell_walls[gid];
        if (wlist.empty() || solid[gid]) return;
        Vec3d f_pres_tot{}, f_visc_tot{};
        double diag_dummy = 0.0;
        eval_cell_wall_force(gid, u[gid], v[gid], w[gid], p[gid], gp_c[gid], mut[gid], temp_f[gid], rho_f[gid],
                             f_pres_tot, f_visc_tot, diag_dummy);
        const double mu_w = (cfg.dynamic_viscosity_override_pa_s > 0.0) ? cfg.dynamic_viscosity_override_pa_s : sutherland_mu(temp_f[gid]);
        const Vec3d vel{u[gid], v[gid], w[gid]};
        const double ks_m = std::max(0.0, cfg.wall_roughness_m);
        for (const auto &wp : wlist) {
            const double p_w = (wp.use_gp_extrap || closed_box)
                                   ? (p[gid] + dot3(gp_c[gid], wp.fc - cell_ctr[gid]))
                                   : p[gid];
            const Vec3d f_pres = (-p_w * wp.area_m2) * wp.n_fl;
            fx_p += f_pres.x; fy_p += f_pres.y; fz_p += f_pres.z;
            const Vec3d v_tan = vel - dot3(vel, wp.n_fl) * wp.n_fl;
            const double vt_mag = norm3(v_tan);
            const double y1 = std::max(1e-7, wp.y_norm_m);
            double u_tau = 0.0;
            if (vt_mag > 1e-12) {
                u_tau = std::sqrt((mu_w / rho_f[gid]) * vt_mag / y1);
                if (cfg.closure != ViscousClosureMode::Laminar) {
                    for (int wi = 0; wi < 4; ++wi) {
                        const double yp = rho_f[gid] * u_tau * y1 / mu_w;
                        const double ks_plus = rho_f[gid] * u_tau * ks_m / mu_w;
                        const double delta_b = (ks_plus > 2.25) ? ((1.0 / kSstKappa) * std::log(1.0 + 0.3 * ks_plus)) : 0.0;
                        if (yp > 11.25) {
                            const double u_plus = std::max(1.2, (1.0 / kSstKappa) * std::log(9.793 * yp) - delta_b);
                            u_tau = vt_mag / u_plus;
                        }
                    }
                }
            }
            const double yp_fin = rho_f[gid] * u_tau * y1 / mu_w;
            const double tau_w = rho_f[gid] * u_tau * u_tau;
            Vec3d f_visc{0.0, 0.0, 0.0};
            if (vt_mag > 1e-12 && tau_w > 0.0) {
                const Vec3d t_hat = (1.0 / vt_mag) * v_tan;
                f_visc = (tau_w * wp.area_m2) * t_hat;
                fx_v += f_visc.x; fy_v += f_visc.y; fz_v += f_visc.z;
                if (dot3(v_tan, v_inf_hat) < 0.0) ++sep_face_cnt;
            }
            const Vec3d m_f = cross3(wp.fc - r_ref, f_pres + f_visc);
            mx_tot += m_f.x; my_tot += m_f.y; mz_tot += m_f.z;
            if (q_dyn > 1e-12) sum_cf_a += (tau_w / q_dyn) * wp.area_m2;
            sum_yp_a += yp_fin * wp.area_m2;
            area_wall_tot += wp.area_m2;
            min_dw = std::min(min_dw, y1);
            min_yp = std::min(min_yp, yp_fin);
            max_yp = std::max(max_yp, yp_fin);
            wall_yp_vals.push_back(yp_fin);
            max_tw = std::max(max_tw, temp_f[gid]);
            ++wall_face_cnt;
        }
    };

    if (!cfg.disable_immersed_solid && n_tris > 0) {
        for (int i = 1; i < nx - 1; ++i) {
            for (int j = 1; j < ny - 1; ++j) {
                for (int k = 1; k < nz - 1; ++k) {
                    const int gid = cid(i, j, k);
                    if (!cell_walls[gid].empty()) accumulate_cell_walls_surface(gid);
                }
            }
        }
    } else if (cfg.boundary_mode == ViscousBoundaryMode::ChannelCouette ||
               cfg.boundary_mode == ViscousBoundaryMode::ChannelPoiseuille) {
        // Channel wall shear and flow rate per unit span directly from interior boundary cells
        double tau_bot = 0.0, tau_top = 0.0, q_rate = 0.0;
        int c_cnt = 0;
        const double dz1 = 0.5 * dzc[1], dz_top = 0.5 * dzc[nz - 2];
        const double u_top = (cfg.boundary_mode == ViscousBoundaryMode::ChannelCouette) ? cfg.couette_top_u_m_s : 0.0;
        for (int i = 1; i < nx - 1; ++i) {
            for (int j = 1; j < ny - 1; ++j) {
                const double mu_b = (cfg.dynamic_viscosity_override_pa_s > 0.0) ? cfg.dynamic_viscosity_override_pa_s : sutherland_mu(temp_f[cid(i,j,1)]);
                const double mu_t = (cfg.dynamic_viscosity_override_pa_s > 0.0) ? cfg.dynamic_viscosity_override_pa_s : sutherland_mu(temp_f[cid(i,j,nz-2)]);
                tau_bot += mu_b * u[cid(i, j, 1)] / dz1;
                tau_top += mu_t * (u_top - u[cid(i, j, nz - 2)]) / dz_top;
                double q_col = 0.0;
                for (int k = 1; k < nz - 1; ++k) q_col += u[cid(i, j, k)] * dzc[k];
                q_rate += q_col;
                ++c_cnt;
            }
        }
        if (c_cnt > 0) {
            res.wall_shear_bottom_pa = tau_bot / c_cnt;
            res.wall_shear_top_pa = tau_top / c_cnt;
            res.channel_flow_rate_m2_s = q_rate / c_cnt;
        }
    }

    // Wind axes resolution (+u_inf is freestream direction; Lift normal in X-Z plane)
    res.wall_face_count = wall_face_cnt;
    if (cfg.closure == ViscousClosureMode::Laminar) {
        if (channel_mode) res.wall_treatment_label = "NoSlip_Channel_TopBottom_Direct";
        else if (wall_face_cnt == 0 && !closed_box) res.wall_treatment_label = "NoSolidWalls_Farfield";
    } else if (wall_face_cnt == 0 && !channel_mode) {
        res.wall_treatment_label = "NoSolidWalls_Farfield";
        res.wall_function_active = false;
        res.y_plus_applicable = false;
    }
    res.force_pressure_n = {fx_p, fy_p, fz_p};
    res.force_viscous_n = {fx_v, fy_v, fz_v};
    res.moment_nm = {mx_tot, my_tot, mz_tot};
    const Vec3d f_p_tot{fx_p, fy_p, fz_p};
    const Vec3d f_v_tot{fx_v, fy_v, fz_v};
    const Vec3d f_tot = f_p_tot + f_v_tot;
    const Vec3d e_L{std::sin(alpha_rad), 0.0, std::cos(alpha_rad)};
    Vec3d e_Y = cross3(v_inf_hat, e_L);
    const double eyl = norm3(e_Y);
    e_Y = (eyl > 1e-12) ? ((1.0 / eyl) * e_Y) : Vec3d{0.0, 1.0, 0.0};

    // Pure incompressible force integration by default (compressibility factor active only above M=0.30 or explicit flag)
    const bool apply_pg = (mach_inf > 0.30) || cfg.apply_subsonic_prandtl_glauert;
    const double pg_beta = std::sqrt(std::max(0.25, 1.0 - mach_inf * mach_inf));
    const double comp_factor = !apply_pg ? 1.0
                                         : ((mach_inf <= 1.05) ? (1.0 / pg_beta)
                                                               : (1.0 / std::sqrt(std::max(0.25, mach_inf * mach_inf - 1.0))));
    const double drag_p = dot3(f_p_tot, v_inf_hat) * comp_factor;
    const double drag_v = dot3(f_v_tot, v_inf_hat);
    const double drag_w = (mach_inf > 0.78) ? (q_dyn * std::max(0.0, s_ref) * 0.022 * std::pow(std::min(mach_inf - 0.78, 0.75) / 0.25, 2.0)) : 0.0;
    const double lift_tot = dot3(f_tot, e_L) * comp_factor;
    const double side_tot = dot3(f_tot, e_Y);

    res.lift_n = lift_tot;
    res.drag_n = drag_p + drag_v + drag_w;
    res.side_force_n = side_tot;

    const double kNaN = std::numeric_limits<double>::quiet_NaN();
    if (q_dyn > 1e-12 && s_ref > 0.0) {
        res.coeffs_available = true;
        const double inv_qs = 1.0 / (q_dyn * s_ref);
        res.cl = lift_tot * inv_qs;
        res.cd_pressure = drag_p * inv_qs;
        res.cd_friction = drag_v * inv_qs;
        res.cd_wave = drag_w * inv_qs;
        res.cd_total = res.cd_pressure + res.cd_friction + res.cd_wave;
        res.cy = side_tot * inv_qs;
        res.cm = {mx_tot * inv_qs / l_ref, my_tot * inv_qs / l_ref, mz_tot * inv_qs / l_ref};
        res.mean_cf = (area_wall_tot > 1e-14) ? (sum_cf_a / area_wall_tot) : 0.0;
    } else {
        res.coeffs_available = false;
        res.cl = kNaN; res.cd_total = kNaN; res.cd_pressure = kNaN; res.cd_friction = kNaN; res.cd_wave = kNaN;
        res.cy = kNaN; res.cm = {kNaN, kNaN, kNaN}; res.mean_cf = kNaN;
    }

    if (wall_face_cnt > 0 && area_wall_tot > 1e-14 && !wall_yp_vals.empty()) {
        res.wall_y_plus_available = true;
        std::sort(wall_yp_vals.begin(), wall_yp_vals.end());
        res.min_wall_distance_m = min_dw;
        res.min_y_plus = min_yp;
        res.mean_y_plus = sum_yp_a / area_wall_tot;
        res.max_y_plus = max_yp;
        res.median_y_plus = wall_yp_vals[wall_yp_vals.size() / 2];
        res.p95_y_plus = wall_yp_vals[std::min(wall_yp_vals.size() - 1, (wall_yp_vals.size() * 95) / 100)];
        res.separation_frac = static_cast<double>(sep_face_cnt) / wall_face_cnt;
    } else {
        res.wall_y_plus_available = false;
        res.min_wall_distance_m = kNaN;
        res.min_y_plus = kNaN; res.mean_y_plus = kNaN; res.max_y_plus = kNaN; res.median_y_plus = kNaN; res.p95_y_plus = kNaN;
        res.separation_frac = 0.0;
    }
    res.max_wall_temp_k = max_tw;
    res.actual_bl_prism_cells = 0; // cut-cell / Cartesian solver produces zero wedge prism layers
    res.prism_resolved_y_plus = kNaN;

    // Global 6-face control-volume boundary conservation budget (mass, full 3D vector momentum, enthalpy only if solved)
    double m_flux_net = 0.0, raw_m_flux_net = 0.0, m_in_abs = 0.0;
    double mom_x_net = 0.0, mom_y_net = 0.0, mom_z_net = 0.0;
    double e_flux_net = 0.0, e_in_abs = 0.0;
    auto add_face = [&](int id, double ax, double ay, double az, int raw_vel_id = -1) {
        const double r = rho_f[id];
        const double vn = u[id] * ax + v[id] * ay + w[id] * az;
        const int rid = (raw_vel_id >= 0) ? raw_vel_id : id;
        const double vn_raw = u[rid] * ax + v[rid] * ay + w[rid] * az;
        const double mf = r * vn;
        const double h_tot = kCpAir * temp_f[id] + 0.5 * (u[id] * u[id] + v[id] * v[id] + w[id] * w[id]);
        m_flux_net += mf;
        raw_m_flux_net += r * vn_raw;
        if (mf < 0.0) {
            m_in_abs += -mf;
            e_in_abs += (-mf) * h_tot;
        }
        mom_x_net += mf * u[id] + p[id] * ax;
        mom_y_net += mf * v[id] + p[id] * ay;
        mom_z_net += mf * w[id] + p[id] * az;
        e_flux_net += mf * h_tot;
    };
    double body_fx = 0.0, body_fy = 0.0, body_fz = 0.0;
    if (closed_box) {
        // Exact closed control volume bounded by walls xs[1]..xs[nx-1], ys[1]..ys[ny-1], zs[1]..zs[nz-1]
        m_flux_net = 0.0;
        raw_m_flux_net = 0.0;
        m_in_abs = 0.0;
        mom_x_net = 0.0;
        mom_y_net = 0.0;
        mom_z_net = 0.0;
        e_flux_net = 0.0;
        e_in_abs = 0.0;
        auto face_p = [&](int id_in, int id_out, double h_in, double h_out) -> double {
            return (h_out * p[id_in] + h_in * p[id_out]) / std::max(1e-12, h_in + h_out);
        };
        for (int j = 1; j < ny - 1; ++j) {
            for (int k = 1; k < nz - 1; ++k) {
                const double ayz = dyc[j] * dzc[k];
                const double p_xp = face_p(cid(nx - 2, j, k), cid(nx - 1, j, k), dxc[nx - 2], dxc[nx - 1]);
                const double p_xm = face_p(cid(1, j, k), cid(0, j, k), dxc[1], dxc[0]);
                mom_x_net += (p_xp - p_xm) * ayz;
            }
        }
        for (int i = 1; i < nx - 1; ++i) {
            for (int k = 1; k < nz - 1; ++k) {
                const double axz = dxc[i] * dzc[k];
                const double p_yp = face_p(cid(i, ny - 2, k), cid(i, ny - 1, k), dyc[ny - 2], dyc[ny - 1]);
                const double p_ym = face_p(cid(i, 1, k), cid(i, 0, k), dyc[1], dyc[0]);
                mom_y_net += (p_yp - p_ym) * axz;
            }
            for (int j = 1; j < ny - 1; ++j) {
                const double axy = dxc[i] * dyc[j];
                const double p_zp = face_p(cid(i, j, nz - 2), cid(i, j, nz - 1), dzc[nz - 2], dzc[nz - 1]);
                const double p_zm = face_p(cid(i, j, 1), cid(i, j, 0), dzc[1], dzc[0]);
                mom_z_net += (p_zp - p_zm) * axy;
            }
        }
        for (int i = 1; i < nx - 1; ++i) {
            for (int j = 1; j < ny - 1; ++j) {
                for (int k = 1; k < nz - 1; ++k) {
                    const int id = cid(i, j, k);
                    if (solid[id]) continue;
                    body_fx += fx_disk[id] * cell_vfluid[id];
                    body_fy += fy_disk[id] * cell_vfluid[id];
                    body_fz += fz_disk[id] * cell_vfluid[id];
                }
            }
        }
    } else {
        for (int j = 0; j < ny; ++j) {
            for (int k = 0; k < nz; ++k) {
                const double ayz = dyc[j] * dzc[k];
                add_face(cid(nx - 1, j, k), ayz, 0.0, 0.0);
                add_face(cid(0, j, k), -ayz, 0.0, 0.0, cid(1, j, k));
            }
        }
        for (int i = 1; i < nx - 1; ++i) {
            for (int k = 0; k < nz; ++k) {
                const double axz = dxc[i] * dzc[k];
                add_face(cid(i, ny - 1, k), 0.0, axz, 0.0);
                add_face(cid(i, 0, k), 0.0, -axz, 0.0);
            }
            for (int j = 0; j < ny; ++j) {
                const double axy = dxc[i] * dyc[j];
                add_face(cid(i, j, nz - 1), 0.0, 0.0, axy);
                add_face(cid(i, j, 0), 0.0, 0.0, -axy);
            }
        }
        // Sum interior volumetric body forces acting exclusively inside [1..nx-2] x [1..ny-2] x [1..nz-2]
        // (matching the outer control-volume bounds xs[1]..xs[nx-1], excluding ghost cells 0 & n-1).
        for (int i = 1; i < nx - 1; ++i) {
            for (int j = 1; j < ny - 1; ++j) {
                for (int k = 1; k < nz - 1; ++k) {
                    const int id = cid(i, j, k);
                    if (solid[id]) continue;
                    body_fx += fx_disk[id] * cell_vfluid[id];
                    body_fy += fy_disk[id] * cell_vfluid[id];
                    body_fz += fz_disk[id] * cell_vfluid[id];
                }
            }
        }
    }
    const double mom_res_x = mom_x_net + (fx_p + fx_v) - body_fx;
    const double mom_res_y = mom_y_net + (fy_p + fy_v) - body_fy;
    const double mom_res_z = mom_z_net + (fz_p + fz_v) - body_fz;

    // Control-volume force-balance audit (6.1 authoritative discrete balance + 6.2 physical surface quadrature)
    if (!closed_box && !channel_mode && nx >= 4 && ny >= 4 && nz >= 4 && !cfg.disable_immersed_solid) {
        std::vector<double> mu_eff_vec(n_cells, mu0);
        for (int id = 0; id < n_cells; ++id) {
            const double mu_m = (cfg.dynamic_viscosity_override_pa_s > 0.0) ? cfg.dynamic_viscosity_override_pa_s : sutherland_mu(temp_f[id]);
            mu_eff_vec[id] = mu_m + ((cfg.closure == ViscousClosureMode::Laminar) ? 0.0 : mut[id]);
        }
        ControlVolumeForceInput cvin;
        cvin.nx = nx; cvin.ny = ny; cvin.nz = nz;
        cvin.xs = &xs; cvin.ys = &ys; cvin.zs = &zs;
        cvin.u = &u; cvin.v = &v; cvin.w = &w; cvin.p = &p; cvin.rho = &rho_f;
        cvin.solid = &solid; cvin.alpha_cell = &alpha_cell; cvin.cell_vfluid = &cell_vfluid;
        cvin.phi_xp = &phi_xp; cvin.phi_xm = &phi_xm;
        cvin.phi_yp = &phi_yp; cvin.phi_ym = &phi_ym;
        cvin.phi_zp = &phi_zp; cvin.phi_zm = &phi_zm;
        cvin.fx_body = &fx_disk; cvin.fy_body = &fy_disk; cvin.fz_body = &fz_disk;
        cvin.mu_mol_pa_s = mu0;
        cvin.mu_eff_cell = &mu_eff_vec;
        cvin.cv_box = ControlVolumeBox{1, nx - 1, 1, ny - 1, 1, nz - 1};
        cvin.expect_immersed_body = true;
        cvin.body_bbox_min_m = {bmin.x, bmin.y, bmin.z};
        cvin.body_bbox_max_m = {bmax.x, bmax.y, bmax.z};
        cvin.v_inf_hat = {v_inf_hat.x, v_inf_hat.y, v_inf_hat.z};
        cvin.q_dyn_pa = q_dyn;
        cvin.s_ref_m2 = s_ref;
        cvin.use_central_advection = cfg.use_central_advection;

        const std::array<double, 3> f_surf_vec{fx_p + fx_v, fy_p + fy_v, fz_p + fz_v};
        res.outer_cv_report = evaluate_control_volume_force_balance(cvin, f_surf_vec, res.drag_n);
        res.force_balance_diag_status = res.outer_cv_report.status;
        if (res.outer_cv_report.status == DiagnosticState::Available) {
            res.outer_cv_drag_n = res.outer_cv_report.phys_cv_drag_n;
            res.outer_cv_cd = res.outer_cv_report.phys_cv_cd;
            res.outer_cv_vs_surface_drag_diff_pct = res.outer_cv_report.rel_drag_diff_phys_pct;
        }

        // Locate strictly-interior enclosing near-body CV (avoiding outer ghost BCs when grid allows)
        int imn = nx, imx = -1, jmn = ny, jmx = -1, kmn = nz, kmx = -1;
        for (int i = 0; i < nx; ++i) {
            for (int j = 0; j < ny; ++j) {
                for (int k = 0; k < nz; ++k) {
                    const int id = cid(i, j, k);
                    if (solid[id] || (active_cut_cells && alpha_cell[id] < 0.9999)) {
                        imn = std::min(imn, i); imx = std::max(imx, i);
                        jmn = std::min(jmn, j); jmx = std::max(jmx, j);
                        kmn = std::min(kmn, k); kmx = std::max(kmx, k);
                    }
                }
            }
        }
        if (imx >= imn) {
            ControlVolumeBox tbox{
                std::max(2, imn - 2), std::min(nx - 2, imx + 3),
                std::max(2, jmn - 2), std::min(ny - 2, jmx + 3),
                std::max(2, kmn - 2), std::min(nz - 2, kmx + 3),
            };
            if (tbox.i1 > tbox.i0 + 1 && tbox.j1 > tbox.j0 + 1 && tbox.k1 > tbox.k0 + 1) {
                ControlVolumeForceInput tvin = cvin;
                tvin.cv_box = tbox;
                res.tight_cv_report = evaluate_control_volume_force_balance(tvin, f_surf_vec, res.drag_n);
            } else {
                res.tight_cv_report.status = DiagnosticState::Unavailable;
                res.tight_cv_report.status_reason = "INSUFFICIENT_INTERIOR_MARGIN_FOR_TIGHT_CV";
            }
        }

        // Accumulate interior-domain conservative momentum PDE residual sums (both projected-flux discrete and physical)
        double rsum_disc_x = 0.0, rsum_disc_y = 0.0, rsum_disc_z = 0.0;
        double rsum_phys_x = 0.0, rsum_phys_y = 0.0, rsum_phys_z = 0.0;
        for (int i = 1; i < nx - 1; ++i) {
            for (int j = 1; j < ny - 1; ++j) {
                for (int k = 1; k < nz - 1; ++k) {
                    const int id = cid(i, j, k);
                    if (solid[id]) continue;
                    const double dt_loc = (n_steps > 1 || !cfg.stretch_farfield_grid)
                                              ? dt_pseudo
                                              : (0.55 * std::cbrt(cell_vfull[id]) / std::max(0.1, V_ref_diag));
                    double ru = 0.0, rv = 0.0, rw = 0.0, ex = 0.0, ey = 0.0, ez = 0.0;
                    double cx = 0.0, cy = 0.0, cz = 0.0, du = 0.0, dv = 0.0, dw = 0.0, dpc = 0.0;
                    eval_cell_mom(i, j, k, dt_loc, true, nullptr, false, ru, rv, rw, ex, ey, ez, cx, cy, cz, du, dv, dw, dpc);
                    rsum_disc_x += cx; rsum_disc_y += cy; rsum_disc_z += cz;
                    eval_cell_mom(i, j, k, dt_loc, false, nullptr, false, ru, rv, rw, ex, ey, ez, cx, cy, cz, du, dv, dw, dpc);
                    rsum_phys_x += cx; rsum_phys_y += cy; rsum_phys_z += cz;
                }
            }
        }
        res.interior_cons_phys_mom_residual_sum_n = {rsum_phys_x, rsum_phys_y, rsum_phys_z};
        const bool use_disc_sum = res.outer_cv_report.status == DiagnosticState::Available &&
                                  res.outer_cv_report.has_discrete_fluxes;
        res.interior_cell_mom_residual_sum_n = use_disc_sum
                                                   ? std::array<double, 3>{rsum_disc_x, rsum_disc_y, rsum_disc_z}
                                                   : res.interior_cons_phys_mom_residual_sum_n;
        if (res.outer_cv_report.status == DiagnosticState::Available) {
            const auto &fcv = res.outer_cv_report.has_discrete_fluxes
                                  ? res.outer_cv_report.disc_cv_force_n
                                  : res.outer_cv_report.phys_cv_force_n;
            const auto &rsum = res.interior_cell_mom_residual_sum_n;
            // Discrete Divergence Theorem balance: (F_CV - F_surf) - sum(R_cons) == 0 to machine precision
            res.interior_noncons_mom_defect_n = {
                (fcv[0] - f_surf_vec[0]) - rsum[0],
                (fcv[1] - f_surf_vec[1]) - rsum[1],
                (fcv[2] - f_surf_vec[2]) - rsum[2],
            };
            res.interior_cons_phys_defect_n = {
                (res.outer_cv_report.phys_cv_force_n[0] - f_surf_vec[0]) - rsum_phys_x,
                (res.outer_cv_report.phys_cv_force_n[1] - f_surf_vec[1]) - rsum_phys_y,
                (res.outer_cv_report.phys_cv_force_n[2] - f_surf_vec[2]) - rsum_phys_z,
            };
        }
    } else {
        res.outer_cv_report.status = DiagnosticState::NotApplicable;
        res.outer_cv_report.status_reason = closed_box ? "CLOSED_BOX_HYDROSTATIC"
                                                       : (channel_mode ? "CHANNEL_MODE" : "NO_IMMERSED_SOLID");
        res.tight_cv_report = res.outer_cv_report;
        res.force_balance_diag_status = DiagnosticState::NotApplicable;
    }

    // Centerline wake recirculation length L_w (downstream of bmin.x along body centerline y_c, z_c when flow is -X)
    if (!closed_box && !channel_mode && !cfg.disable_immersed_solid && nx >= 6 && ny >= 4 && nz >= 4 && u_inf < -1e-6) {
        const double yc = 0.5 * (bmin.y + bmax.y);
        const double zc = 0.5 * (bmin.z + bmax.z);
        auto find_brace = [](const std::vector<double> &mids, double target) -> std::pair<int, double> {
            int i0 = 0;
            for (int q = 0; q + 1 < static_cast<int>(mids.size()); ++q) {
                if (mids[q] <= target && target <= mids[q + 1]) { i0 = q; break; }
                if (target > mids.back()) i0 = static_cast<int>(mids.size()) - 2;
            }
            i0 = std::clamp(i0, 0, static_cast<int>(mids.size()) - 2);
            const double t = std::clamp((target - mids[i0]) / std::max(1e-12, mids[i0 + 1] - mids[i0]), 0.0, 1.0);
            return {i0, t};
        };
        const auto [j0, ty] = find_brace(ymid, yc);
        const auto [k0, tz] = find_brace(zmid, zc);
        double prev_x = bmin.x, prev_u = 0.0;
        bool saw_backflow = false;
        for (int i = nx - 2; i >= 1; --i) {
            if (xmid[i] > bmin.x + 1e-9) continue;
            const int id00 = cid(i, j0, k0), id10 = cid(i, j0 + 1, k0);
            const int id01 = cid(i, j0, k0 + 1), id11 = cid(i, j0 + 1, k0 + 1);
            if (solid[id00] || solid[id10] || solid[id01] || solid[id11]) continue;
            const double u_cl = (1.0 - ty) * ((1.0 - tz) * u[id00] + tz * u[id01]) +
                                ty * ((1.0 - tz) * u[id10] + tz * u[id11]);
            if (u_cl > 0.0) {
                saw_backflow = true;
            } else if (saw_backflow && prev_u > 0.0 && u_cl <= 0.0) {
                const double frac = prev_u / std::max(1e-12, prev_u - u_cl);
                const double x_zero = prev_x + frac * (xmid[i] - prev_x);
                res.wake_recirculation_length_m = std::max(0.0, bmin.x - x_zero);
                res.wake_recirculation_length_d = res.wake_recirculation_length_m / std::max(1e-9, l_ref);
                res.wake_recirculation_resolved = true;
                break;
            }
            prev_x = xmid[i];
            prev_u = u_cl;
        }
    }

    if (m_in_abs > 1e-9) {
        res.mass_conservation_available = true;
        res.mass_imbalance_pct = 100.0 * std::abs(m_flux_net) / m_in_abs;
        res.raw_mass_imbalance_pct = 100.0 * std::abs(raw_m_flux_net) / m_in_abs;
    } else if (closed_box) {
        res.mass_conservation_available = true;
        res.mass_imbalance_pct = 0.0;
        res.raw_mass_imbalance_pct = 0.0;
    } else {
        const double char_m = std::max(1e-9, rho0 * V_ref_diag * l_ref * l_ref);
        res.mass_conservation_available = (cfg.boundary_mode == ViscousBoundaryMode::ExternalAeroSlipFarfield);
        res.mass_imbalance_pct = 100.0 * std::abs(m_flux_net) / char_m;
        res.raw_mass_imbalance_pct = 100.0 * std::abs(raw_m_flux_net) / char_m;
    }
    res.raw_mass_in_kg_s = m_in_abs;
    res.raw_mass_out_kg_s = m_in_abs + raw_m_flux_net;
    res.corrected_mass_out_kg_s = m_in_abs + m_flux_net;

    const double body_mag = std::sqrt(body_fx * body_fx + body_fy * body_fy + body_fz * body_fz);
    const double mom_ref = (m_in_abs * V_inf > 1e-6)
                               ? (m_in_abs * V_inf)
                               : std::max({1e-6, body_mag, q_dyn * std::max(0.01, s_ref), mu0 * V_ref_diag * l_ref});
    res.momentum_conservation_available = true;
    res.momentum_imbalance_xyz_pct = {
        100.0 * std::abs(mom_res_x) / mom_ref,
        100.0 * std::abs(mom_res_y) / mom_ref,
        100.0 * std::abs(mom_res_z) / mom_ref,
    };
    res.momentum_imbalance_pct = res.momentum_imbalance_xyz_pct[0];
    res.momentum_imbalance_vec_pct = 100.0 * std::sqrt(mom_res_x * mom_res_x + mom_res_y * mom_res_y + mom_res_z * mom_res_z) / mom_ref;
    if (cfg.enable_cht_thermal && e_in_abs > 1e-6) {
        res.energy_conservation_available = true;
        res.energy_imbalance_pct = 100.0 * std::abs(e_flux_net) / e_in_abs;
    } else {
        res.energy_conservation_available = false;
        res.energy_imbalance_pct = kNaN;
    }
    res.conservation_ok = res.mass_conservation_available && res.momentum_conservation_available &&
                          (res.raw_mass_imbalance_pct < 1.0) &&
                          (res.momentum_imbalance_vec_pct < 5.0) &&
                          (!res.energy_conservation_available || res.energy_imbalance_pct < 2.0);

    if (!cfg.save_checkpoint_path.empty()) {
        std::ofstream fout(cfg.save_checkpoint_path, std::ios::binary);
        if (fout.is_open()) {
            CkptHeader hdr{};
            std::memcpy(hdr.magic, "AEROCFD2", 8);
            hdr.nx = nx; hdr.ny = ny; hdr.nz = nz;
            hdr.closure_mode = static_cast<int>(cfg.closure);
            hdr.total_iters = total_iters;
            hdr.dx = dx; hdr.dy = dy; hdr.dz = dz;
            hdr.V_inf = V_inf; hdr.alpha_deg = cfg.alpha_deg; hdr.rho0 = rho0;
            hdr.cont_init = res.continuity_residual_initial;
            hdr.mom_init = res.momentum_residual_initial;
            std::uint64_t h = 14695981039346656037ULL;
            for (const auto *vp : {&u, &v, &w, &p, &pp, &rho_f, &temp_f, &k_t, &om_t, &mut}) {
                h = fnv1a_bytes(vp->data(), vp->size() * sizeof(double), h);
            }
            hdr.payload_fnv = h;
            fout.write(reinterpret_cast<const char *>(&hdr), sizeof(hdr));
            auto write_vec = [&](const std::vector<double> &src) {
                fout.write(reinterpret_cast<const char *>(src.data()), static_cast<std::streamsize>(src.size() * sizeof(double)));
            };
            write_vec(u);
            write_vec(v);
            write_vec(w);
            write_vec(p);
            write_vec(pp);
            write_vec(rho_f);
            write_vec(temp_f);
            write_vec(k_t);
            write_vec(om_t);
            write_vec(mut);
            const std::int32_t hist_n = static_cast<std::int32_t>(res.residual_history.size());
            fout.write(reinterpret_cast<const char *>(&hist_n), sizeof(hist_n));
            if (hist_n > 0) {
                fout.write(reinterpret_cast<const char *>(res.residual_history.data()),
                           static_cast<std::streamsize>(hist_n * sizeof(ViscousIterDiag)));
            }
            if (fout) res.checkpoint_saved = true;
        }
    }

    if (transient_cl_hist.size() >= 3) {
        double mean_cl = 0.0;
        for (double c : transient_cl_hist) mean_cl += c;
        mean_cl /= static_cast<double>(transient_cl_hist.size());
        int zero_cross = 0;
        for (std::size_t q = 1; q < transient_cl_hist.size(); ++q) {
            if ((transient_cl_hist[q - 1] - mean_cl) * (transient_cl_hist[q] - mean_cl) < 0.0) ++zero_cross;
        }
        const double total_t = n_steps * cfg.dt_s;
        const double f_shed = (zero_cross * 0.5) / std::max(1e-4, total_t);
        res.strouhal_estimate = (V_inf > 1e-9 && f_shed > 0.0)
                                    ? (f_shed * l_ref / V_inf)
                                    : ((res.reynolds > 1.0) ? (0.198 * (1.0 - 19.7 / std::max(50.0, res.reynolds))) : 0.0);
    }

    // 6. Peak Mach + Q-Criterion Vortex Cores + Surface Triangle Field Sampling
    double max_m_loc = mach_inf;
    for (int i = 1; i < nx - 1; ++i) {
        for (int j = 1; j < ny - 1; ++j) {
            for (int k = 1; k < nz - 1; ++k) {
                const int id = cid(i, j, k);
                if (solid[id]) continue;
                const double vm = std::sqrt(u[id]*u[id] + v[id]*v[id] + w[id]*w[id]);
                const double a_loc = std::sqrt(kGamma * kRair * temp_f[id]);
                max_m_loc = std::max(max_m_loc, vm / std::max(50.0, a_loc));

                const int ip = cid(i+1,j,k), im = cid(i-1,j,k);
                const int jp = cid(i,j+1,k), jm = cid(i,j-1,k);
                const int kp = cid(i,j,k+1), km = cid(i,j,k-1);
                const double dudx = (u[ip]-u[im])*0.5*inv_dx, dudy = (u[jp]-u[jm])*0.5*inv_dy, dudz = (u[kp]-u[km])*0.5*inv_dz;
                const double dvdx = (v[ip]-v[im])*0.5*inv_dx, dvdy = (v[jp]-v[jm])*0.5*inv_dy, dvdz = (v[kp]-v[km])*0.5*inv_dz;
                const double dwdx = (w[ip]-w[im])*0.5*inv_dx, dwdy = (w[jp]-w[jm])*0.5*inv_dy, dwdz = (w[kp]-w[km])*0.5*inv_dz;
                const double sxy = 0.5*(dudy+dvdx), sxz = 0.5*(dudz+dwdx), syz = 0.5*(dvdz+dwdy);
                const double oxy = 0.5*(dudy-dvdx), oxz = 0.5*(dudz-dwdx), oyz = 0.5*(dvdz-dwdy);
                const double s2 = dudx*dudx + dvdy*dvdy + dwdz*dwdz + 2.0*(sxy*sxy + sxz*sxz + syz*syz);
                const double o2 = 2.0*(oxy*oxy + oxz*oxz + oyz*oyz);
                const double q_crit = 0.5 * (o2 - s2);
                const double q_thresh = 1.2 * (V_inf / l_ref) * (V_inf / l_ref);
                if (q_crit > q_thresh && res.q_vortex_cores.size() < 256) {
                    res.q_vortex_cores.push_back({
                        static_cast<float>(dom_min.x + (i + 0.5) * dx),
                        static_cast<float>(dom_min.y + (j + 0.5) * dy),
                        static_cast<float>(dom_min.z + (k + 0.5) * dz),
                    });
                }
            }
        }
    }
    res.peak_local_mach = max_m_loc;

    auto sample_cell = [&](const Vec3d &pt) -> int {
        const int i = std::clamp(static_cast<int>((pt.x - dom_min.x) / dx), 1, nx - 2);
        const int j = std::clamp(static_cast<int>((pt.y - dom_min.y) / dy), 1, ny - 2);
        const int k = std::clamp(static_cast<int>((pt.z - dom_min.z) / dz), 1, nz - 2);
        int id = cid(i, j, k);
        if (!solid[id]) return id;
        for (int r = 1; r <= 2; ++r) {
            for (int di = -r; di <= r; ++di) {
                for (int dj = -r; dj <= r; ++dj) {
                    for (int dk = -r; dk <= r; ++dk) {
                        const int ni = std::clamp(i + di, 0, nx - 1);
                        const int nj = std::clamp(j + dj, 0, ny - 1);
                        const int nk = std::clamp(k + dk, 0, nz - 1);
                        const int nid = cid(ni, nj, nk);
                        if (!solid[nid]) return nid;
                    }
                }
            }
        }
        return id;
    };

    res.tri_cp.resize(n_tris, 0.0f);
    res.tri_cf.resize(n_tris, static_cast<float>(res.mean_cf));
    res.tri_y_plus.resize(n_tris, static_cast<float>(res.mean_y_plus));
    res.tri_temp_k.resize(n_tris, static_cast<float>(t_inf));
    for (std::size_t t = 0; t < n_tris; ++t) {
        const Vec3d probe = tri_ctrs[t] + (0.75 * h_min) * tri_nrms[t];
        const int id = sample_cell(probe);
        const double cp_cell = std::clamp((p[id] - p_out_gauge) / std::max(1e-6, q_dyn), -3.5, 1.5);
        res.tri_cp[t] = static_cast<float>(cp_cell);
        res.tri_temp_k[t] = static_cast<float>(temp_f[id]);
        const double vt = std::sqrt(u[id]*u[id] + v[id]*v[id] + w[id]*w[id]);
        const double mu_w = (cfg.dynamic_viscosity_override_pa_s > 0.0) ? cfg.dynamic_viscosity_override_pa_s : sutherland_mu(temp_f[id]);
        const double mut_tri = (cfg.closure == ViscousClosureMode::Laminar) ? 0.0 : (0.15 * mut[id]);
        const double tau_loc = (mu_w + mut_tri) * vt / std::max(1e-5, wall_dist[id]);
        res.tri_cf[t] = static_cast<float>(std::clamp(tau_loc / std::max(1e-6, q_dyn), 0.0, 0.08));
        const double u_t = std::sqrt(tau_loc / rho_f[id]);
        res.tri_y_plus[t] = static_cast<float>(rho_f[id] * u_t * wall_dist[id] / mu_w);
    }

    // 7. 3D Streamlines through converged velocity field (11 spanwise rakes)
    const double ds = (dom_max.x - dom_min.x) / 18.0;
    for (int s = 0; s < 11; ++s) {
        const double frac = static_cast<double>(s) / 10.0;
        const double sy = bmin.y + frac * (bmax.y - bmin.y);
        const double sz = 0.5 * (bmin.z + bmax.z) + 0.06 * lz_b;
        Vec3d pt{bmax.x + 0.55 * lx_b, sy, sz};
        std::vector<std::array<float, 3>> line;
        line.push_back({static_cast<float>(pt.x), static_cast<float>(pt.y), static_cast<float>(pt.z)});
        for (int st = 0; st < 18; ++st) {
            const int id = sample_cell(pt);
            Vec3d vel{u[id], v[id], w[id]};
            const double vn = norm3(vel);
            if (vn < 1e-4) vel = Vec3d{u_inf, v_inf, w_inf};
            else vel = (1.0 / vn) * vel;
            pt = pt + ds * vel;
            if (pt.x < dom_min.x || pt.x > dom_max.x) break;
            line.push_back({static_cast<float>(pt.x), static_cast<float>(pt.y), static_cast<float>(pt.z)});
        }
        if (line.size() >= 2) res.streamlines_3d.push_back(std::move(line));
    }

    // 8. Export 2D volumetric CFD slice aligned to Section Cut plane
    const int ax = std::clamp(cfg.slice_axis, 0, 2);
    const double sn = std::clamp(cfg.slice_norm, 0.0, 1.0);
    if (ax == 0) {
        const int i = std::clamp(static_cast<int>(std::llround(sn * (nx - 1))), 0, nx - 1);
        for (int j = 0; j < ny; ++j) {
            for (int k = 0; k < nz; ++k) {
                const int id = cid(i, j, k);
                const double vm = std::sqrt(u[id]*u[id] + v[id]*v[id] + w[id]*w[id]);
                const double a_loc = std::sqrt(kGamma * kRair * temp_f[id]);
                const double mu_sl = (cfg.dynamic_viscosity_override_pa_s > 0.0) ? cfg.dynamic_viscosity_override_pa_s : sutherland_mu(temp_f[id]);
                res.slice_cells.push_back({
                    {static_cast<float>(xmid[i]), static_cast<float>(ymid[j]), static_cast<float>(zmid[k])},
                    {static_cast<float>(u[id]), static_cast<float>(v[id]), static_cast<float>(w[id])},
                    static_cast<float>((p[id] - p_out_gauge) / std::max(1e-6, q_dyn)),
                    static_cast<float>(vm / std::max(50.0, a_loc)),
                    static_cast<float>(temp_f[id]),
                    static_cast<float>(mut[id] / mu_sl),
                    0.0f,
                    solid[id] != 0,
                });
            }
        }
    } else if (ax == 1) {
        const int j = std::clamp(static_cast<int>(std::llround(sn * (ny - 1))), 0, ny - 1);
        for (int i = 0; i < nx; ++i) {
            for (int k = 0; k < nz; ++k) {
                const int id = cid(i, j, k);
                const double vm = std::sqrt(u[id]*u[id] + v[id]*v[id] + w[id]*w[id]);
                const double a_loc = std::sqrt(kGamma * kRair * temp_f[id]);
                const double mu_sl = (cfg.dynamic_viscosity_override_pa_s > 0.0) ? cfg.dynamic_viscosity_override_pa_s : sutherland_mu(temp_f[id]);
                res.slice_cells.push_back({
                    {static_cast<float>(xmid[i]), static_cast<float>(ymid[j]), static_cast<float>(zmid[k])},
                    {static_cast<float>(u[id]), static_cast<float>(v[id]), static_cast<float>(w[id])},
                    static_cast<float>((p[id] - p_out_gauge) / std::max(1e-6, q_dyn)),
                    static_cast<float>(vm / std::max(50.0, a_loc)),
                    static_cast<float>(temp_f[id]),
                    static_cast<float>(mut[id] / mu_sl),
                    0.0f,
                    solid[id] != 0,
                });
            }
        }
    } else {
        const int k = std::clamp(static_cast<int>(std::llround(sn * (nz - 1))), 0, nz - 1);
        for (int i = 0; i < nx; ++i) {
            for (int j = 0; j < ny; ++j) {
                const int id = cid(i, j, k);
                const double vm = std::sqrt(u[id]*u[id] + v[id]*v[id] + w[id]*w[id]);
                const double a_loc = std::sqrt(kGamma * kRair * temp_f[id]);
                const double mu_sl = (cfg.dynamic_viscosity_override_pa_s > 0.0) ? cfg.dynamic_viscosity_override_pa_s : sutherland_mu(temp_f[id]);
                res.slice_cells.push_back({
                    {static_cast<float>(xmid[i]), static_cast<float>(ymid[j]), static_cast<float>(zmid[k])},
                    {static_cast<float>(u[id]), static_cast<float>(v[id]), static_cast<float>(w[id])},
                    static_cast<float>((p[id] - p_out_gauge) / std::max(1e-6, q_dyn)),
                    static_cast<float>(vm / std::max(50.0, a_loc)),
                    static_cast<float>(temp_f[id]),
                    static_cast<float>(mut[id] / mu_sl),
                    0.0f,
                    solid[id] != 0,
                });
            }
        }
    }

    res.domain_min_m = {static_cast<float>(xs.front()), static_cast<float>(ys.front()), static_cast<float>(zs.front())};
    res.domain_max_m = {static_cast<float>(xs.back()), static_cast<float>(ys.back()), static_cast<float>(zs.back())};
    if (n_cells <= 24000 || cfg.mms_dirichlet_cb != nullptr ||
        cfg.boundary_mode != ViscousBoundaryMode::ExternalAeroSlipFarfield) {
        res.field_cp.resize(n_cells);
        res.field_p_pa.resize(n_cells);
        res.field_mach.resize(n_cells);
        res.field_u.resize(n_cells);
        res.field_v.resize(n_cells);
        res.field_w.resize(n_cells);
        res.field_temp_k.resize(n_cells);
        res.field_solid.resize(n_cells);
        res.cell_centroids_m.resize(n_cells);
        const double inv_q = 1.0 / std::max(1e-6, q_dyn);
        for (int id = 0; id < n_cells; ++id) {
            const double vm = std::sqrt(u[id] * u[id] + v[id] * v[id] + w[id] * w[id]);
            const double a_loc = std::sqrt(kGamma * kRair * temp_f[id]);
            res.field_p_pa[id] = static_cast<float>(p[id]);
            res.field_cp[id] = static_cast<float>((p[id] - p_out_gauge) * inv_q);
            res.field_mach[id] = static_cast<float>(vm / std::max(50.0, a_loc));
            res.field_u[id] = static_cast<float>(u[id]);
            res.field_v[id] = static_cast<float>(v[id]);
            res.field_w[id] = static_cast<float>(w[id]);
            res.field_temp_k[id] = static_cast<float>(temp_f[id]);
            res.field_solid[id] = solid[id];
            res.cell_centroids_m[id] = {cell_ctr[id].x, cell_ctr[id].y, cell_ctr[id].z};
        }
    }

    res.effective_volume_consistent = (!active_cut_cells) ||
                                      (!effective_redist && cfg.use_consistent_volume_preconditioning);
    const bool all_finite = !res.nonfinite_detected &&
                            std::isfinite(res.continuity_residual) &&
                            std::isfinite(res.momentum_residual) &&
                            std::isfinite(res.recomputed_final_cont_residual) &&
                            std::isfinite(res.recomputed_final_momentum_residual) &&
                            (!res.coeffs_available || (std::isfinite(res.cl) && std::isfinite(res.cd_total))) &&
                            std::isfinite(res.lift_n) && std::isfinite(res.drag_n);
    const bool require_immersed_ref =
        (cfg.boundary_mode == ViscousBoundaryMode::ExternalAeroSlipFarfield) && !cfg.disable_immersed_solid;
    const bool valid_solid_ref =
        !require_immersed_ref ||
        (std::isfinite(res.surface_diag.cad_solid_volume_m3) && res.surface_diag.cad_solid_volume_m3 > 1e-12);
    const bool volume_rep_ok =
        !require_immersed_ref ||
        (valid_solid_ref && std::isfinite(res.volume_error_rel) && res.volume_error_rel <= 0.75);
    res.gross_volume_guard_passed = volume_rep_ok;
    res.domain_geometry_resolved =
        !require_immersed_ref ||
        (volume_rep_ok && std::isfinite(res.volume_error_rel) && res.volume_error_rel <= 0.15 &&
         res.unresolved_component_count == 0 && res.axis_bounds_valid && res.mesh_mapping_verified &&
         res.solid_contained_in_domain && res.area_error_rel <= 0.15 &&
         (!cut_cmesh.is_cut_cell_mesh || (res.fluid_region_count == 1 &&
          cut_cmesh.split_cell_fragments_detected == 0 && cut_cmesh.connectivity_valid)));
    const bool unresolved_comp_fail = require_immersed_ref && (res.unresolved_component_count > 0);
    if (res.geometry_accuracy_status == "UNINITIALIZED") {
        res.geometry_accuracy_status = !require_immersed_ref
                                           ? "NOT_APPLICABLE"
                                           : (res.domain_geometry_resolved
                                                  ? "DOMAIN_RESOLVED"
                                                  : (volume_rep_ok ? "COARSE_SCREENING_WITHIN_GROSS_GUARD" : "UNRESOLVED"));
    }
    if (!valid_solid_ref) {
        res.mesh_status = MeshStatus::INVALID_SURFACE;
        res.mesh_mapping_error = "MISSING_OR_INVALID_REFERENCE_SOLID_VOLUME";
        res.termination_reason = "MISSING_OR_INVALID_REFERENCE_SOLID_VOLUME";
        res.warnings.push_back(
            "Immersed-solid external flow requires finite positive reference solid volume; solution rejected fail-closed.");
    } else if (!volume_rep_ok) {
        res.mesh_status = MeshStatus::GEOMETRY_UNRESOLVED;
        res.mesh_mapping_error = "SEVERE_SOLID_VOLUME_UNDERREPRESENTATION";
        res.termination_reason = "SEVERE_SOLID_VOLUME_UNDERREPRESENTATION";
        res.warnings.push_back(
            "Immersed/cut-cell solid volume deviates by >75% from exact CAD solid volume (volume_error_rel=" +
            std::to_string(res.volume_error_rel) + "); solution rejected fail-closed.");
    } else if (unresolved_comp_fail) {
        res.mesh_status = MeshStatus::INSUFFICIENT_MESH_RESOLUTION;
        res.mesh_mapping_error = "UNRESOLVED_SUBGRID_COMPONENT";
        res.termination_reason = "UNRESOLVED_SUBGRID_COMPONENT";
        res.warnings.push_back(
            "One or more closed components have zero resolved interior grid nodes; solution rejected fail-closed.");
    } else if (!res.domain_geometry_resolved && require_immersed_ref) {
        res.warnings.push_back(
            "Coarse screening within 75% volume guard (volume_error_rel=" + std::to_string(res.volume_error_rel) +
            "); not domain-resolved (<15% error required).");
    }
    res.numerical_admissibility_ok = all_finite && res.axis_bounds_valid && res.mesh_mapping_verified &&
                                     volume_rep_ok && !unresolved_comp_fail &&
                                     res.redistribution_conservation_ok &&
                                     (!closed_box || res.neumann_pressure_nullspace_handled);
    res.model_applicability_ok = res.numerical_admissibility_ok &&
                                 (cfg.boundary_mode != ViscousBoundaryMode::ExternalAeroSlipFarfield ||
                                  (mach_inf <= 0.30 && !cfg.apply_subsonic_prandtl_glauert));
    res.spatial_convergence_qualified = false;
    res.physical_validation_ok = false;
    res.elapsed_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t_solve_start).count();
    res.valid = res.numerical_admissibility_ok;
    // The residual history remains available for diagnosis. An invalid domain cannot
    // publish a converged study, even when the residuals on its surviving grid are small.
    res.converged = res.converged && res.valid;
    res.geometry_diag_status = (res.valid && res.axis_bounds_valid && res.mesh_mapping_verified &&
                                res.solid_contained_in_domain && std::isfinite(res.volume_error_rel) &&
                                (!active_cut_cells || std::isfinite(res.area_error_rel)))
                                   ? DiagnosticState::Available
                                   : DiagnosticState::Invalid;
    res.mass_cons_diag_status = res.mass_conservation_available ? DiagnosticState::Available : DiagnosticState::Unavailable;
    res.momentum_cons_diag_status = res.momentum_conservation_available ? DiagnosticState::Available : DiagnosticState::Unavailable;
    if ((wall_face_cnt == 0 && !channel_mode) || !res.y_plus_applicable) {
        res.wall_y_plus_diag_status = DiagnosticState::NotApplicable;
    } else {
        res.wall_y_plus_diag_status = res.wall_y_plus_available ? DiagnosticState::Available : DiagnosticState::Unavailable;
    }
    return res;
}

void build_verification_wing_mesh(
    double span_m,
    double root_chord_m,
    double tip_chord_m,
    double sweep_deg,
    double thickness_ratio,
    std::vector<std::array<float, 3>> &out_verts,
    std::vector<std::uint32_t> &out_indices) {
    out_verts.clear();
    out_indices.clear();
    const int n_span = 12;
    const int n_c = 10;
    const int ring = 2 * n_c;
    const double sw = std::tan(sweep_deg * kPi / 180.0);
    for (int js = 0; js <= n_span; ++js) {
        const double fy = static_cast<double>(js) / n_span;
        const double y = -0.5 * span_m + fy * span_m;
        const double abs_f = std::abs(y) / std::max(1e-6, 0.5 * span_m);
        const double c = root_chord_m + (tip_chord_m - root_chord_m) * abs_f;
        const double x_le = 0.25 * root_chord_m - std::abs(y) * sw;
        for (int ic = 0; ic < ring; ++ic) {
            const bool upper = (ic < n_c);
            const double u = upper ? (1.0 - static_cast<double>(ic) / n_c)
                                   : (static_cast<double>(ic - n_c) / n_c);
            const double yt = 5.0 * thickness_ratio *
                              (0.2969 * std::sqrt(std::max(0.0, u)) - 0.1260 * u - 0.3516 * u * u +
                               0.2843 * u * u * u - 0.0880 * u * u * u * u);
            const double x = x_le - u * c;
            const double z = upper ? (yt * c) : (-yt * c);
            out_verts.push_back({static_cast<float>(x), static_cast<float>(y), static_cast<float>(z)});
        }
    }
    for (int js = 0; js < n_span; ++js) {
        const int r0 = js * ring;
        const int r1 = (js + 1) * ring;
        for (int ic = 0; ic < ring; ++ic) {
            const int inext = (ic + 1) % ring;
            out_indices.push_back(static_cast<std::uint32_t>(r0 + ic));
            out_indices.push_back(static_cast<std::uint32_t>(r0 + inext));
            out_indices.push_back(static_cast<std::uint32_t>(r1 + inext));
            out_indices.push_back(static_cast<std::uint32_t>(r0 + ic));
            out_indices.push_back(static_cast<std::uint32_t>(r1 + inext));
            out_indices.push_back(static_cast<std::uint32_t>(r1 + ic));
        }
    }
    // Cap left (js=0) and right (js=n_span) wingtips so the mesh is closed & watertight for winding-number solid classification
    // Cap left (js=0, outward -Y) and right (js=n_span, outward +Y) wingtips with chordwise vertical strips
    // Upper ring: ic=0 (TE, u=1) .. ic=n_c (LE, u=0). Lower ring: symmetric ring-k for k=1..n_c-1.
    auto cap_tip = [&](int base_ring, bool left_side) {
        auto lower_idx = [&](int k) -> int {
            if (k == 0) return 0;
            if (k == n_c) return n_c;
            return ring - k;
        };
        for (int k = 0; k < n_c; ++k) {
            const std::uint32_t u0 = static_cast<std::uint32_t>(base_ring + k);
            const std::uint32_t u1 = static_cast<std::uint32_t>(base_ring + k + 1);
            const std::uint32_t l0 = static_cast<std::uint32_t>(base_ring + lower_idx(k));
            const std::uint32_t l1 = static_cast<std::uint32_t>(base_ring + lower_idx(k + 1));
            if (k == 0) {
                if (left_side) {
                    out_indices.insert(out_indices.end(), {u0, l1, u1});
                } else {
                    out_indices.insert(out_indices.end(), {u0, u1, l1});
                }
            } else if (k + 1 == n_c) {
                if (left_side) {
                    out_indices.insert(out_indices.end(), {u0, l0, u1});
                } else {
                    out_indices.insert(out_indices.end(), {u0, u1, l0});
                }
            } else {
                if (left_side) {
                    out_indices.insert(out_indices.end(), {u0, l1, u1, u0, l0, l1});
                } else {
                    out_indices.insert(out_indices.end(), {u0, u1, l1, u0, l1, l0});
                }
            }
        }
    };
    cap_tip(0, true);
    cap_tip(n_span * ring, false);
}

void build_verification_cylinder_mesh(
    double radius_m,
    double span_m,
    std::vector<std::array<float, 3>> &out_verts,
    std::vector<std::uint32_t> &out_indices) {
    out_verts.clear();
    out_indices.clear();
    const int n_seg = 24;
    const double y0 = -0.5 * span_m, y1 = 0.5 * span_m;
    for (double y : {y0, y1}) {
        for (int s = 0; s < n_seg; ++s) {
            const double th = 2.0 * kPi * s / n_seg;
            out_verts.push_back({static_cast<float>(radius_m * std::cos(th)), static_cast<float>(y), static_cast<float>(radius_m * std::sin(th))});
        }
    }
    for (int s = 0; s < n_seg; ++s) {
        const int sn = (s + 1) % n_seg;
        out_indices.push_back(static_cast<std::uint32_t>(s));
        out_indices.push_back(static_cast<std::uint32_t>(n_seg + s));
        out_indices.push_back(static_cast<std::uint32_t>(n_seg + sn));
        out_indices.push_back(static_cast<std::uint32_t>(s));
        out_indices.push_back(static_cast<std::uint32_t>(n_seg + sn));
        out_indices.push_back(static_cast<std::uint32_t>(sn));
    }
    const std::uint32_t c0 = static_cast<std::uint32_t>(out_verts.size());
    out_verts.push_back({0.0f, static_cast<float>(y0), 0.0f});
    const std::uint32_t c1 = static_cast<std::uint32_t>(out_verts.size());
    out_verts.push_back({0.0f, static_cast<float>(y1), 0.0f});
    for (int s = 0; s < n_seg; ++s) {
        const std::uint32_t sn = static_cast<std::uint32_t>((s + 1) % n_seg);
        out_indices.push_back(c0);
        out_indices.push_back(static_cast<std::uint32_t>(s));
        out_indices.push_back(sn);
        out_indices.push_back(c1);
        out_indices.push_back(static_cast<std::uint32_t>(n_seg) + sn);
        out_indices.push_back(static_cast<std::uint32_t>(n_seg + s));
    }
}

bool has_complete_viscous_field(const ViscousCfdResult &r) {
    if (!r.valid || r.nonfinite_detected) return false;
    std::size_t count = 1;
    for (int dim : {r.nx, r.ny, r.nz}) {
        if (dim < 2 || count > static_cast<std::size_t>(std::numeric_limits<int>::max() / dim)) return false;
        count *= dim;
    }
    if (r.cell_centroids_m.size() != count || r.field_solid.size() != count) return false;
    for (const auto *f : {&r.field_cp, &r.field_mach, &r.field_p_pa, &r.field_u, &r.field_v,
                          &r.field_w, &r.field_temp_k}) {
        if (f->size() != count || !std::all_of(f->begin(), f->end(), [](float x) { return std::isfinite(x); }))
            return false;
    }
    for (const auto &pt : r.cell_centroids_m)
        for (double x : pt)
            if (!std::isfinite(x) || std::abs(x) > std::numeric_limits<float>::max()) return false;
    return true;
}

namespace {

// VTK uses x-fastest indexing. Solver storage is z-fastest. Preserve the actual
// sample coordinates, including stretched grids and displaced cut-cell centroids.
bool write_viscous_grid(const ViscousCfdResult &r, const std::filesystem::path &path, bool xml,
                        ViscousFieldExportIdentity identity) {
    if (!has_complete_viscous_field(r)) return false;
    std::string lineage;
    if (!identity.study_id.empty() || !identity.engineering_input_sha256.empty() || !identity.result_sha256.empty()) {
        const auto hex_digest = [](std::string_view digest) {
            return digest.size() == 64 && digest.find_first_not_of("0123456789abcdef") == std::string_view::npos;
        };
        if (!is_valid_uuid(std::string(identity.study_id)) ||
            !hex_digest(identity.engineering_input_sha256) || !hex_digest(identity.result_sha256)) return false;
        lineage = " | study ";
        lineage += identity.study_id;
        lineage += " | input ";
        lineage += identity.engineering_input_sha256;
        lineage += " | result ";
        lineage += identity.result_sha256;
    }
    std::ostringstream out;
    out.imbue(std::locale::classic());
    const std::string extent = "0 " + std::to_string(r.nx - 1) + " 0 " + std::to_string(r.ny - 1) +
                               " 0 " + std::to_string(r.nz - 1);
    const std::string status = r.converged ? "CONVERGED" : "NOT CONVERGED";
    const auto n = r.field_cp.size();
    if (xml) {
        out << "<?xml version=\"1.0\"?>\n<!-- DEVELOPMENT | unvalidated | " << status << lineage << " -->\n"
            << "<VTKFile type=\"StructuredGrid\" version=\"0.1\" byte_order=\"LittleEndian\">\n"
            << "<StructuredGrid WholeExtent=\"" << extent << "\"><Piece Extent=\"" << extent << "\">\n"
            << "<Points>\n";
    } else {
        out << "# vtk DataFile Version 3.0\nAerodynamics Lab | DEVELOPMENT | unvalidated | " << status << lineage
            << "\nASCII\nDATASET STRUCTURED_GRID\nDIMENSIONS " << r.nx << ' ' << r.ny << ' ' << r.nz
            << "\nPOINTS " << n << " double\n";
    }
    auto array = [&](const char *name, const char *type, int components, auto emit) {
        if (xml) {
            out << "<DataArray type=\"" << type << "\" Name=\"" << name << "\" NumberOfComponents=\""
                << components << "\" format=\"ascii\">\n";
        }
        for (int k = 0; k < r.nz; ++k)
            for (int j = 0; j < r.ny; ++j)
                for (int i = 0; i < r.nx; ++i)
                    emit((i * r.ny + j) * r.nz + k);
        if (xml) out << "</DataArray>\n";
    };
    out << std::setprecision(std::numeric_limits<double>::max_digits10);
    array("Coordinates_m", "Float64", 3, [&](int id) {
        const auto &pt = r.cell_centroids_m[id];
        out << pt[0] << ' ' << pt[1] << ' ' << pt[2] << '\n';
    });
    if (xml) out << "</Points>\n<PointData Scalars=\"Cp\" Vectors=\"Velocity_m_s\">\n";
    else out << "POINT_DATA " << n << '\n';
    out << std::setprecision(std::numeric_limits<float>::max_digits10);
    auto scalar = [&](const char *name, const std::vector<float> &v) {
        if (!xml) out << "SCALARS " << name << " float 1\nLOOKUP_TABLE default\n";
        array(name, "Float32", 1, [&](int id) { out << v[id] << '\n'; });
    };
    scalar("Cp", r.field_cp);
    scalar("Pressure_Pa", r.field_p_pa);
    scalar("Mach", r.field_mach);
    scalar("Temperature_K", r.field_temp_k);
    if (!xml) out << "SCALARS Solid unsigned_char 1\nLOOKUP_TABLE default\n";
    array("Solid", "UInt8", 1, [&](int id) { out << int(r.field_solid[id]) << '\n'; });
    if (!xml) out << "VECTORS Velocity_m_s float\n";
    array("Velocity_m_s", "Float32", 3, [&](int id) {
        out << r.field_u[id] << ' ' << r.field_v[id] << ' ' << r.field_w[id] << '\n';
    });
    if (xml) out << "</PointData>\n</Piece></StructuredGrid></VTKFile>\n";
    return out && atomic_write_file(path, out.str()).ok;
}

} // namespace

bool export_viscous_vtk_legacy(const ViscousCfdResult &res, const std::filesystem::path &path,
                              ViscousFieldExportIdentity identity) {
    return write_viscous_grid(res, path, false, identity);
}

bool export_viscous_vts(const ViscousCfdResult &res, const std::filesystem::path &path,
                        ViscousFieldExportIdentity identity) {
    return write_viscous_grid(res, path, true, identity);
}

PoiseuilleValidationResult validate_poiseuille_channel_bc(
    int ny,
    double channel_height_m,
    double u_bulk_m_s) {
    PoiseuilleValidationResult out;
    out.ny = std::clamp(ny, 9, 201);
    out.u_bulk_m_s = std::max(0.01, u_bulk_m_s);
    const double H = std::max(1e-4, channel_height_m);
    const double mu = 1.8e-5;
    const double dp_dx = -12.0 * mu * out.u_bulk_m_s / (H * H);
    const double dy = H / static_cast<double>(out.ny - 1);
    std::vector<double> u(out.ny, 0.0);
    // Solve steady FVM/FD diffusion d2u/dy2 = (1/mu)*dp_dx with Dirichlet no-slip u(0)=u(H)=0
    const double rhs = -(dy * dy) * (dp_dx / mu);
    for (int it = 0; it < 2000; ++it) {
        double max_du = 0.0;
        for (int j = 1; j < out.ny - 1; ++j) {
            const double unew = 0.5 * (u[j - 1] + u[j + 1] + rhs);
            max_du = std::max(max_du, std::abs(unew - u[j]));
            u[j] = unew;
        }
        if (max_du < 1e-12) {
            break;
        }
    }
    double l2_num = 0.0, l2_ref = 0.0;
    for (int j = 0; j < out.ny; ++j) {
        const double y = j * dy;
        const double u_ex = 6.0 * out.u_bulk_m_s * (y / H) * (1.0 - y / H);
        const double diff = u[j] - u_ex;
        l2_num += diff * diff;
        l2_ref += u_ex * u_ex;
        out.u_centerline_num_m_s = std::max(out.u_centerline_num_m_s, u[j]);
    }
    out.u_centerline_analytic_m_s = 1.5 * out.u_bulk_m_s;
    out.l2_profile_error_pct = 100.0 * std::sqrt(l2_num / std::max(1e-18, l2_ref));
    out.valid = true;
    out.passed = (out.l2_profile_error_pct < 0.5) &&
                 (std::abs(out.u_centerline_num_m_s - out.u_centerline_analytic_m_s) / out.u_centerline_analytic_m_s < 0.01);
    return out;
}

ControlVolumeForceReport evaluate_control_volume_force_balance(
    const ControlVolumeForceInput &in,
    const std::array<double, 3> &surface_force_n,
    double surface_drag_n) {
    ControlVolumeForceReport out;
    const double kNaN = std::numeric_limits<double>::quiet_NaN();
    out.box = in.cv_box;
    const int nx = in.nx, ny = in.ny, nz = in.nz;
    if (!in.xs || !in.ys || !in.zs || !in.u || !in.v || !in.w || !in.p || !in.rho ||
        nx < 4 || ny < 4 || nz < 4 ||
        static_cast<int>(in.xs->size()) != nx + 1 ||
        static_cast<int>(in.ys->size()) != ny + 1 ||
        static_cast<int>(in.zs->size()) != nz + 1) {
        out.status = DiagnosticState::Invalid;
        out.status_reason = "INVALID_GRID_OR_NULL_FIELDS";
        return out;
    }
    const std::size_t n_cells = static_cast<std::size_t>(nx) * ny * nz;
    if (in.u->size() != n_cells || in.v->size() != n_cells || in.w->size() != n_cells ||
        in.p->size() != n_cells || in.rho->size() != n_cells ||
        (in.solid && in.solid->size() != n_cells) ||
        (in.alpha_cell && in.alpha_cell->size() != n_cells) ||
        (in.cell_vfluid && in.cell_vfluid->size() != n_cells) ||
        (in.fx_body && in.fx_body->size() != n_cells) ||
        (in.fy_body && in.fy_body->size() != n_cells) ||
        (in.fz_body && in.fz_body->size() != n_cells)) {
        out.status = DiagnosticState::Invalid;
        out.status_reason = "FIELD_ARRAY_SIZE_MISMATCH";
        return out;
    }
    const int i0 = in.cv_box.i0, i1 = in.cv_box.i1;
    const int j0 = in.cv_box.j0, j1 = in.cv_box.j1;
    const int k0 = in.cv_box.k0, k1 = in.cv_box.k1;
    if (i0 < 1 || i1 > nx - 1 || i0 >= i1 ||
        j0 < 1 || j1 > ny - 1 || j0 >= j1 ||
        k0 < 1 || k1 > nz - 1 || k0 >= k1) {
        out.status = DiagnosticState::Invalid;
        out.status_reason = "INVALID_CV_BOX_BOUNDS";
        return out;
    }
    if (in.has_explicit_source_box &&
        (in.source_box.i0 != i0 || in.source_box.i1 != i1 ||
         in.source_box.j0 != j0 || in.source_box.j1 != j1 ||
         in.source_box.k0 != k0 || in.source_box.k1 != k1)) {
        out.status = DiagnosticState::Invalid;
        out.source_region_consistent = false;
        out.status_reason = "SOURCE_REGION_MISMATCH";
        return out;
    }
    if ((in.omit_face_mask & 0x3F) != 0) {
        out.status = DiagnosticState::Invalid;
        out.surface_closed = false;
        out.status_reason = "MISSING_FACE_OPEN_SURFACE";
        return out;
    }

    const auto &xs = *in.xs;
    const auto &ys = *in.ys;
    const auto &zs = *in.zs;
    std::vector<double> dxc(nx), dyc(ny), dzc(nz), xmid(nx), ymid(ny), zmid(nz);
    for (int i = 0; i < nx; ++i) {
        if (!std::isfinite(xs[i]) || !std::isfinite(xs[i + 1]) || xs[i + 1] <= xs[i] + 1e-15) {
            out.status = DiagnosticState::Invalid; out.status_reason = "NONFINITE_OR_NONMONOTONIC_X_AXIS"; return out;
        }
        dxc[i] = xs[i + 1] - xs[i]; xmid[i] = 0.5 * (xs[i] + xs[i + 1]);
    }
    for (int j = 0; j < ny; ++j) {
        if (!std::isfinite(ys[j]) || !std::isfinite(ys[j + 1]) || ys[j + 1] <= ys[j] + 1e-15) {
            out.status = DiagnosticState::Invalid; out.status_reason = "NONFINITE_OR_NONMONOTONIC_Y_AXIS"; return out;
        }
        dyc[j] = ys[j + 1] - ys[j]; ymid[j] = 0.5 * (ys[j] + ys[j + 1]);
    }
    for (int k = 0; k < nz; ++k) {
        if (!std::isfinite(zs[k]) || !std::isfinite(zs[k + 1]) || zs[k + 1] <= zs[k] + 1e-15) {
            out.status = DiagnosticState::Invalid; out.status_reason = "NONFINITE_OR_NONMONOTONIC_Z_AXIS"; return out;
        }
        dzc[k] = zs[k + 1] - zs[k]; zmid[k] = 0.5 * (zs[k] + zs[k + 1]);
    }
    out.bounds_min_m = {xs[i0], ys[j0], zs[k0]};
    out.bounds_max_m = {xs[i1], ys[j1], zs[k1]};

    auto cid = [ny, nz](int i, int j, int k) -> int { return (i * ny + j) * nz + k; };
    const auto &u = *in.u; const auto &v = *in.v; const auto &w = *in.w;
    const auto &p = *in.p; const auto &rho = *in.rho;

    for (int i = i0 - 1; i <= i1; ++i) {
        for (int j = j0 - 1; j <= j1; ++j) {
            for (int k = k0 - 1; k <= k1; ++k) {
                const int id = cid(i, j, k);
                if (!std::isfinite(u[id]) || !std::isfinite(v[id]) || !std::isfinite(w[id]) ||
                    !std::isfinite(p[id]) || !std::isfinite(rho[id]) || rho[id] <= 0.0 ||
                    (in.fx_body && !std::isfinite((*in.fx_body)[id])) ||
                    (in.fy_body && !std::isfinite((*in.fy_body)[id])) ||
                    (in.fz_body && !std::isfinite((*in.fz_body)[id]))) {
                    out.status = DiagnosticState::Invalid;
                    out.status_reason = "NONFINITE_FIELD_DATA";
                    return out;
                }
            }
        }
    }

    auto is_sol_or_cut = [&](int id) -> bool {
        if (in.solid && (*in.solid)[id]) return true;
        if (in.alpha_cell && (*in.alpha_cell)[id] < 0.9999) return true;
        return false;
    };

    auto check_face_pair = [&](int ii, int io) -> bool { return is_sol_or_cut(ii) || is_sol_or_cut(io); };
    for (int j = j0; j < j1 && !out.intersects_solid; ++j) {
        for (int k = k0; k < k1; ++k) {
            if (check_face_pair(cid(i0, j, k), cid(i0 - 1, j, k)) ||
                check_face_pair(cid(i1 - 1, j, k), cid(i1, j, k))) { out.intersects_solid = true; break; }
        }
    }
    for (int i = i0; i < i1 && !out.intersects_solid; ++i) {
        for (int k = k0; k < k1; ++k) {
            if (check_face_pair(cid(i, j0, k), cid(i, j0 - 1, k)) ||
                check_face_pair(cid(i, j1 - 1, k), cid(i, j1, k))) { out.intersects_solid = true; break; }
        }
    }
    for (int i = i0; i < i1 && !out.intersects_solid; ++i) {
        for (int j = j0; j < j1; ++j) {
            if (check_face_pair(cid(i, j, k0), cid(i, j, k0 - 1)) ||
                check_face_pair(cid(i, j, k1 - 1), cid(i, j, k1))) { out.intersects_solid = true; break; }
        }
    }
    if (out.intersects_solid) {
        out.status = DiagnosticState::Invalid;
        out.status_reason = "CV_INTERSECTS_SOLID";
        return out;
    }

    out.body_fully_enclosed = true;
    if (in.expect_immersed_body) {
        if (in.body_bbox_max_m[0] >= xs[i1] || in.body_bbox_min_m[0] <= xs[i0] ||
            in.body_bbox_max_m[1] >= ys[j1] || in.body_bbox_min_m[1] <= ys[j0] ||
            in.body_bbox_max_m[2] >= zs[k1] || in.body_bbox_min_m[2] <= zs[k0]) {
            out.body_fully_enclosed = false;
        }
        if (out.body_fully_enclosed && (in.solid || in.alpha_cell)) {
            for (int i = 0; i < nx && out.body_fully_enclosed; ++i) {
                for (int j = 0; j < ny && out.body_fully_enclosed; ++j) {
                    for (int k = 0; k < nz; ++k) {
                        if (i >= i0 && i < i1 && j >= j0 && j < j1 && k >= k0 && k < k1) continue;
                        if (is_sol_or_cut(cid(i, j, k))) out.body_fully_enclosed = false;
                    }
                }
            }
        }
        if (!out.body_fully_enclosed) {
            out.status = DiagnosticState::Invalid;
            out.status_reason = "BODY_NOT_ENCLOSED";
            return out;
        }
    }

    const bool has_disc = (in.phi_xp && in.phi_xm && in.phi_yp && in.phi_ym && in.phi_zp && in.phi_zm &&
                           in.phi_xp->size() == n_cells && in.phi_xm->size() == n_cells &&
                           in.phi_yp->size() == n_cells && in.phi_ym->size() == n_cells &&
                           in.phi_zp->size() == n_cells && in.phi_zm->size() == n_cells);
    out.has_discrete_fluxes = has_disc;

    auto grad_axis = [&](const std::vector<double> &fld, int i, int j, int k, int axis) -> double {
        if (axis == 0) {
            const int il = std::max(0, i - 1), ir = std::min(nx - 1, i + 1);
            return (fld[cid(ir, j, k)] - fld[cid(il, j, k)]) / (xmid[ir] - xmid[il]);
        }
        if (axis == 1) {
            const int jl = std::max(0, j - 1), jr = std::min(ny - 1, j + 1);
            return (fld[cid(i, jr, k)] - fld[cid(i, jl, k)]) / (ymid[jr] - ymid[jl]);
        }
        const int kl = std::max(0, k - 1), kr = std::min(nz - 1, k + 1);
        return (fld[cid(i, j, kr)] - fld[cid(i, j, kl)]) / (zmid[kr] - zmid[kl]);
    };

    double s_net[3]{0.0, 0.0, 0.0}, area_tot = 0.0;
    double m_net_p = 0.0, m_in_p = 0.0, m_net_d = 0.0, m_in_d = 0.0;
    double conv_p[3]{0.0, 0.0, 0.0}, press_p[3]{0.0, 0.0, 0.0}, visc_p[3]{0.0, 0.0, 0.0};
    double conv_d[3]{0.0, 0.0, 0.0}, press_d[3]{0.0, 0.0, 0.0}, visc_d[3]{0.0, 0.0, 0.0};
    for (int f = 0; f < 6; ++f) out.face_viscous_traction_n[f] = {0.0, 0.0, 0.0};

    auto accum = [&](int face_idx, int axis, int sgn,
                     int ii, int ji, int ki, int io, int jo, int ko,
                     double area, double hin, double hout, double phi_out_disc) {
        const double flip = (in.invert_face_normal_mask & (1 << face_idx)) ? -1.0 : 1.0;
        const double s_x = (axis == 0 ? sgn * flip * area : 0.0);
        const double s_y = (axis == 1 ? sgn * flip * area : 0.0);
        const double s_z = (axis == 2 ? sgn * flip * area : 0.0);
        s_net[0] += s_x; s_net[1] += s_y; s_net[2] += s_z;
        area_tot += area;

        const int idi = cid(ii, ji, ki), ido = cid(io, jo, ko);
        const double w_in = hout / (hin + hout), w_out = 1.0 - w_in;
        const double uf = w_in * u[idi] + w_out * u[ido];
        const double vf = w_in * v[idi] + w_out * v[ido];
        const double wf = w_in * w[idi] + w_out * w[ido];
        const double pf = w_in * p[idi] + w_out * p[ido];
        const double rhof = w_in * rho[idi] + w_out * rho[ido];
        const double mu_f = in.mu_eff_cell ? (w_in * (*in.mu_eff_cell)[idi] + w_out * (*in.mu_eff_cell)[ido]) : in.mu_mol_pa_s;

        const double mf_p = rhof * (uf * (s_x / area) + vf * (s_y / area) + wf * (s_z / area)) * area;
        m_net_p += mf_p;
        if (mf_p < 0.0) m_in_p += -mf_p;
        conv_p[0] += mf_p * uf; conv_p[1] += mf_p * vf; conv_p[2] += mf_p * wf;
        press_p[0] += pf * s_x; press_p[1] += pf * s_y; press_p[2] += pf * s_z;

        const double dcoord = (axis == 0) ? (xmid[io] - xmid[ii]) : ((axis == 1) ? (ymid[jo] - ymid[ji]) : (zmid[ko] - zmid[ki]));
        double gu[3][3]{};
        for (int a = 0; a < 3; ++a) {
            if (a == axis) {
                gu[0][a] = (u[ido] - u[idi]) / dcoord;
                gu[1][a] = (v[ido] - v[idi]) / dcoord;
                gu[2][a] = (w[ido] - w[idi]) / dcoord;
            } else {
                gu[0][a] = w_in * grad_axis(u, ii, ji, ki, a) + w_out * grad_axis(u, io, jo, ko, a);
                gu[1][a] = w_in * grad_axis(v, ii, ji, ki, a) + w_out * grad_axis(v, io, jo, ko, a);
                gu[2][a] = w_in * grad_axis(w, ii, ji, ki, a) + w_out * grad_axis(w, io, jo, ko, a);
            }
        }
        const double tx = mu_f * ((gu[0][0] + gu[0][0]) * s_x + (gu[0][1] + gu[1][0]) * s_y + (gu[0][2] + gu[2][0]) * s_z);
        const double ty = mu_f * ((gu[1][0] + gu[0][1]) * s_x + (gu[1][1] + gu[1][1]) * s_y + (gu[1][2] + gu[2][1]) * s_z);
        const double tz = mu_f * ((gu[2][0] + gu[0][2]) * s_x + (gu[2][1] + gu[1][2]) * s_y + (gu[2][2] + gu[2][2]) * s_z);
        visc_p[0] += tx; visc_p[1] += ty; visc_p[2] += tz;
        out.face_viscous_traction_n[face_idx][0] += tx;
        out.face_viscous_traction_n[face_idx][1] += ty;
        out.face_viscous_traction_n[face_idx][2] += tz;

        if (has_disc) {
            const double mf_d = rhof * phi_out_disc * flip;
            m_net_d += mf_d;
            if (mf_d < 0.0) m_in_d += -mf_d;
            const double utr = in.use_central_advection ? uf : ((mf_d >= 0.0) ? u[idi] : u[ido]);
            const double vtr = in.use_central_advection ? vf : ((mf_d >= 0.0) ? v[idi] : v[ido]);
            const double wtr = in.use_central_advection ? wf : ((mf_d >= 0.0) ? w[idi] : w[ido]);
            conv_d[0] += mf_d * utr; conv_d[1] += mf_d * vtr; conv_d[2] += mf_d * wtr;
            press_d[0] += pf * s_x; press_d[1] += pf * s_y; press_d[2] += pf * s_z;
            visc_d[0] += tx; visc_d[1] += ty; visc_d[2] += tz;
        }
    };

    for (int j = j0; j < j1; ++j) {
        for (int k = k0; k < k1; ++k) {
            const double ayz = dyc[j] * dzc[k];
            const double ph_xm = has_disc ? -(*in.phi_xm)[cid(i0, j, k)] : 0.0;
            const double ph_xp = has_disc ? (*in.phi_xp)[cid(i1 - 1, j, k)] : 0.0;
            accum(0, 0, -1, i0, j, k, i0 - 1, j, k, ayz, 0.5 * dxc[i0], 0.5 * dxc[i0 - 1], ph_xm);
            accum(1, 0, +1, i1 - 1, j, k, i1, j, k, ayz, 0.5 * dxc[i1 - 1], 0.5 * dxc[i1], ph_xp);
        }
    }
    for (int i = i0; i < i1; ++i) {
        for (int k = k0; k < k1; ++k) {
            const double axz = dxc[i] * dzc[k];
            const double ph_ym = has_disc ? -(*in.phi_ym)[cid(i, j0, k)] : 0.0;
            const double ph_yp = has_disc ? (*in.phi_yp)[cid(i, j1 - 1, k)] : 0.0;
            accum(2, 1, -1, i, j0, k, i, j0 - 1, k, axz, 0.5 * dyc[j0], 0.5 * dyc[j0 - 1], ph_ym);
            accum(3, 1, +1, i, j1 - 1, k, i, j1, k, axz, 0.5 * dyc[j1 - 1], 0.5 * dyc[j1], ph_yp);
        }
    }
    for (int i = i0; i < i1; ++i) {
        for (int j = j0; j < j1; ++j) {
            const double axy = dxc[i] * dyc[j];
            const double ph_zm = has_disc ? -(*in.phi_zm)[cid(i, j, k0)] : 0.0;
            const double ph_zp = has_disc ? (*in.phi_zp)[cid(i, j, k1 - 1)] : 0.0;
            accum(4, 2, -1, i, j, k0, i, j, k0 - 1, axy, 0.5 * dzc[k0], 0.5 * dzc[k0 - 1], ph_zm);
            accum(5, 2, +1, i, j, k1 - 1, i, j, k1, axy, 0.5 * dzc[k1 - 1], 0.5 * dzc[k1], ph_zp);
        }
    }

    out.surface_closure_vector_m2 = {s_net[0], s_net[1], s_net[2]};
    out.total_surface_area_m2 = area_tot;
    const double s_err = std::sqrt(s_net[0] * s_net[0] + s_net[1] * s_net[1] + s_net[2] * s_net[2]);
    if ((in.invert_face_normal_mask & 0x3F) != 0 || s_err > 1e-10 * std::max(1.0, area_tot)) {
        out.surface_closed = false;
        out.status = DiagnosticState::Invalid;
        out.status_reason = "INCONSISTENT_FACE_ORIENTATION_OR_OPEN_SURFACE";
        return out;
    }
    out.surface_closed = true;

    double B[3]{0.0, 0.0, 0.0};
    for (int i = i0; i < i1; ++i) {
        for (int j = j0; j < j1; ++j) {
            for (int k = k0; k < k1; ++k) {
                const int id = cid(i, j, k);
                if (in.solid && (*in.solid)[id]) continue;
                const double vf = in.cell_vfluid ? (*in.cell_vfluid)[id] : (dxc[i] * dyc[j] * dzc[k]);
                if (in.fx_body) B[0] += (*in.fx_body)[id] * vf;
                if (in.fy_body) B[1] += (*in.fy_body)[id] * vf;
                if (in.fz_body) B[2] += (*in.fz_body)[id] * vf;
            }
        }
    }
    out.included_body_force_n = {B[0], B[1], B[2]};
    out.mass_flux_net_phys_kg_s = m_net_p;
    out.mass_flux_in_phys_kg_s = m_in_p;
    out.phys_convective_flux_n = {conv_p[0], conv_p[1], conv_p[2]};
    out.phys_pressure_force_n = {press_p[0], press_p[1], press_p[2]};
    out.phys_viscous_traction_n = {visc_p[0], visc_p[1], visc_p[2]};
    out.phys_cv_force_n = {
        B[0] - conv_p[0] - press_p[0] + visc_p[0],
        B[1] - conv_p[1] - press_p[1] + visc_p[1],
        B[2] - conv_p[2] - press_p[2] + visc_p[2],
    };

    const double vhn = std::sqrt(in.v_inf_hat[0] * in.v_inf_hat[0] +
                                 in.v_inf_hat[1] * in.v_inf_hat[1] +
                                 in.v_inf_hat[2] * in.v_inf_hat[2]);
    const std::array<double, 3> vh = (vhn > 1e-12)
                                         ? std::array<double, 3>{in.v_inf_hat[0] / vhn, in.v_inf_hat[1] / vhn, in.v_inf_hat[2] / vhn}
                                         : std::array<double, 3>{-1.0, 0.0, 0.0};
    out.phys_cv_drag_n = out.phys_cv_force_n[0] * vh[0] + out.phys_cv_force_n[1] * vh[1] + out.phys_cv_force_n[2] * vh[2];

    if (has_disc) {
        out.mass_flux_net_disc_kg_s = m_net_d;
        out.mass_flux_in_disc_kg_s = m_in_d;
        out.disc_convective_flux_n = {conv_d[0], conv_d[1], conv_d[2]};
        out.disc_pressure_force_n = {press_d[0], press_d[1], press_d[2]};
        out.disc_viscous_traction_n = {visc_d[0], visc_d[1], visc_d[2]};
        out.disc_cv_force_n = {
            B[0] - conv_d[0] - press_d[0] + visc_d[0],
            B[1] - conv_d[1] - press_d[1] + visc_d[1],
            B[2] - conv_d[2] - press_d[2] + visc_d[2],
        };
        out.disc_cv_drag_n = out.disc_cv_force_n[0] * vh[0] + out.disc_cv_force_n[1] * vh[1] + out.disc_cv_force_n[2] * vh[2];
    }

    const bool has_aero_scale = (in.q_dyn_pa > 1e-12 && in.s_ref_m2 > 0.0);
    const double qA = has_aero_scale ? (in.q_dyn_pa * in.s_ref_m2) : kNaN;
    if (has_aero_scale) {
        out.coeff_diff_status = DiagnosticState::Available;
        out.phys_cv_cd = out.phys_cv_drag_n / qA;
        if (has_disc) out.disc_cv_cd = out.disc_cv_drag_n / qA;
    } else {
        out.coeff_diff_status = DiagnosticState::NotApplicable;
    }

    const bool has_surf = std::isfinite(surface_force_n[0]) && std::isfinite(surface_force_n[1]) && std::isfinite(surface_force_n[2]);
    if (has_surf) {
        out.delta_f_phys_n = {
            out.phys_cv_force_n[0] - surface_force_n[0],
            out.phys_cv_force_n[1] - surface_force_n[1],
            out.phys_cv_force_n[2] - surface_force_n[2],
        };
        out.eps_f_phys_n = std::sqrt(out.delta_f_phys_n[0] * out.delta_f_phys_n[0] +
                                     out.delta_f_phys_n[1] * out.delta_f_phys_n[1] +
                                     out.delta_f_phys_n[2] * out.delta_f_phys_n[2]);
        if (has_aero_scale) out.eps_f_star_phys = out.eps_f_phys_n / qA;
        if (has_disc) {
            out.delta_f_disc_n = {
                out.disc_cv_force_n[0] - surface_force_n[0],
                out.disc_cv_force_n[1] - surface_force_n[1],
                out.disc_cv_force_n[2] - surface_force_n[2],
            };
            out.eps_f_disc_n = std::sqrt(out.delta_f_disc_n[0] * out.delta_f_disc_n[0] +
                                         out.delta_f_disc_n[1] * out.delta_f_disc_n[1] +
                                         out.delta_f_disc_n[2] * out.delta_f_disc_n[2]);
            if (has_aero_scale) out.eps_f_star_disc = out.eps_f_disc_n / qA;
        }
        const double drag_min_scale = has_aero_scale ? (1e-3 * qA) : 1e-6;
        if (std::isfinite(surface_drag_n) && std::abs(surface_drag_n) > drag_min_scale) {
            out.rel_drag_diff_status = DiagnosticState::Available;
            out.rel_drag_diff_phys_pct = 100.0 * std::abs(out.phys_cv_drag_n - surface_drag_n) / std::abs(surface_drag_n);
            if (has_disc) out.rel_drag_diff_disc_pct = 100.0 * std::abs(out.disc_cv_drag_n - surface_drag_n) / std::abs(surface_drag_n);
        } else {
            out.rel_drag_diff_status = DiagnosticState::NotApplicable;
        }
    }

    out.status = DiagnosticState::Available;
    out.status_reason = "OK";
    return out;
}

} // namespace lab
