#include "lab/thermal_physics.hpp"
#include "lab/units_and_sparse.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numbers>
#include <set>

namespace lab {
namespace {

constexpr double kPi = std::numbers::pi_v<double>;
constexpr double kSigmaSb = 5.670374419e-8;
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

struct CltPlyProps {
    double E1, E2, nu12, G12;
    double Xt, Xc, Yt, Yc, S12;
    double alpha1, alpha2;
};

bool lookup_clt_ply(const std::string &name, CltPlyProps &out) {
    if (name == "T700_EPOXY_UD") {
        out = {135.0e9, 10.0e9, 0.30, 5.2e9, 2450.0e6, 1500.0e6, 62.0e6, 195.0e6, 85.0e6, -0.4e-6, 28.0e-6};
        return true;
    }
    if (name == "T300_3K_TWILL") {
        out = {62.0e9, 62.0e9, 0.05, 4.6e9, 680.0e6, 560.0e6, 680.0e6, 560.0e6, 78.0e6, 2.1e-6, 2.1e-6};
        return true;
    }
    if (name == "EGLASS_EPOXY_UD") {
        out = {41.0e9, 10.4e9, 0.28, 4.3e9, 1140.0e6, 620.0e6, 39.0e6, 128.0e6, 65.0e6, 6.0e-6, 25.0e-6};
        return true;
    }
    if (name == "NOMEX_HRH10_CORE") {
        out = {0.55e9, 0.55e9, 0.25, 0.095e9, 18.0e6, 14.0e6, 18.0e6, 14.0e6, 3.2e6, 30.0e-6, 30.0e-6};
        return true;
    }
    return false;
}

bool valid_bc1d(const ThermalBoundary1d &bc, std::string &err) {
    switch (bc.type) {
    case ThermalBcType1d::DirichletTemp:
        if (!std::isfinite(bc.temp_k) || bc.temp_k <= 0.0) {
            err = "INVALID_TEMPERATURE_KELVIN";
            return false;
        }
        return true;
    case ThermalBcType1d::NeumannHeatFlux:
        if (!std::isfinite(bc.flux_in_w_m2)) {
            err = "NONFINITE_HEAT_FLUX";
            return false;
        }
        return true;
    case ThermalBcType1d::RobinConvection:
        if (!std::isfinite(bc.h_w_m2k) || bc.h_w_m2k < 0.0 || !std::isfinite(bc.temp_k) || bc.temp_k <= 0.0) {
            err = "INVALID_CONVECTION_BC";
            return false;
        }
        return true;
    case ThermalBcType1d::Radiation:
        if (!std::isfinite(bc.emissivity) || bc.emissivity < 0.0 || bc.emissivity > 1.0 ||
            !std::isfinite(bc.temp_k) || bc.temp_k <= 0.0) {
            err = "INVALID_RADIATION_BC";
            return false;
        }
        return true;
    }
    err = "UNKNOWN_THERMAL_BC_TYPE";
    return false;
}

double eval_bc_flux_in(const ThermalBoundary1d &bc, double wall_temp_k) {
    switch (bc.type) {
    case ThermalBcType1d::NeumannHeatFlux:
        return bc.flux_in_w_m2;
    case ThermalBcType1d::RobinConvection:
        return bc.h_w_m2k * (bc.temp_k - wall_temp_k);
    case ThermalBcType1d::Radiation: {
        const double ts4 = std::pow(bc.temp_k, 4.0);
        const double tw4 = std::pow(wall_temp_k, 4.0);
        return bc.emissivity * kSigmaSb * (ts4 - tw4);
    }
    case ThermalBcType1d::DirichletTemp:
        return 0.0;
    }
    return 0.0;
}

double eval_bc_dflux_dT(const ThermalBoundary1d &bc, double wall_temp_k) {
    switch (bc.type) {
    case ThermalBcType1d::RobinConvection:
        return -bc.h_w_m2k;
    case ThermalBcType1d::Radiation:
        return -4.0 * bc.emissivity * kSigmaSb * std::pow(wall_temp_k, 3.0);
    default:
        return 0.0;
    }
}

void hex_thermal_bmat(
    const double coords[8][3],
    double xi,
    double eta,
    double zeta,
    double dNdx[8][3],
    double &detJ_out) {
    const double sn[8][3]{
        {-1, -1, -1}, {1, -1, -1}, {1, 1, -1}, {-1, 1, -1},
        {-1, -1,  1}, {1, -1,  1}, {1, 1,  1}, {-1, 1,  1},
    };
    double dNdxi[8][3]{};
    for (int a = 0; a < 8; ++a) {
        const double sx = sn[a][0], sy = sn[a][1], sz = sn[a][2];
        dNdxi[a][0] = 0.125 * sx * (1.0 + sy * eta) * (1.0 + sz * zeta);
        dNdxi[a][1] = 0.125 * sy * (1.0 + sx * xi) * (1.0 + sz * zeta);
        dNdxi[a][2] = 0.125 * sz * (1.0 + sx * xi) * (1.0 + sy * eta);
    }
    double J[3][3]{};
    for (int a = 0; a < 8; ++a)
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j)
                J[i][j] += coords[a][i] * dNdxi[a][j];

    const double detJ = J[0][0] * (J[1][1] * J[2][2] - J[1][2] * J[2][1]) -
                        J[0][1] * (J[1][0] * J[2][2] - J[1][2] * J[2][0]) +
                        J[0][2] * (J[1][0] * J[2][1] - J[1][1] * J[2][0]);
    detJ_out = detJ;
    if (!std::isfinite(detJ) || detJ <= 1e-18) return;

    const double inv_j = 1.0 / detJ;
    double Jinv[3][3]{};
    Jinv[0][0] = (J[1][1] * J[2][2] - J[1][2] * J[2][1]) * inv_j;
    Jinv[0][1] = (J[0][2] * J[2][1] - J[0][1] * J[2][2]) * inv_j;
    Jinv[0][2] = (J[0][1] * J[1][2] - J[0][2] * J[1][1]) * inv_j;
    Jinv[1][0] = (J[1][2] * J[2][0] - J[1][0] * J[2][2]) * inv_j;
    Jinv[1][1] = (J[0][0] * J[2][2] - J[0][2] * J[2][0]) * inv_j;
    Jinv[1][2] = (J[0][2] * J[1][0] - J[0][0] * J[1][2]) * inv_j;
    Jinv[2][0] = (J[1][0] * J[2][1] - J[1][1] * J[2][0]) * inv_j;
    Jinv[2][1] = (J[0][1] * J[2][0] - J[0][0] * J[2][1]) * inv_j;
    Jinv[2][2] = (J[0][0] * J[1][1] - J[0][1] * J[1][0]) * inv_j;

    for (int a = 0; a < 8; ++a)
        for (int i = 0; i < 3; ++i)
            dNdx[a][i] = dNdxi[a][0] * Jinv[0][i] + dNdxi[a][1] * Jinv[1][i] + dNdxi[a][2] * Jinv[2][i];
}

} // namespace

bool lookup_structural_material(const std::string &material_id, StructuralMaterialSpec &out_spec) {
    if (material_id == "alu_6061_t6" || material_id == "AL_6061_T6" || material_id == "Aluminum 6061-T6") {
        out_spec = {
            "alu_6061_t6", "Aluminum 6061-T6", "metal", "1.0",
            "ASM Metals Handbook / MatWeb 6061-T6", "UNVERIFIED_ESTIMATE",
            2700.0, 68.9e9, 0.33, 276.0e6, 310.0e6,
            23.6e-6, 167.0, 896.0, -60.0, 150.0
        };
        return true;
    }
    if (material_id == "cfrp_quasi_iso" || material_id == "CFRP" || material_id == "Carbon Fiber CFRP") {
        out_spec = {
            "cfrp_quasi_iso", "Quasi-isotropic CFRP laminate (epoxy)", "composite", "1.0",
            "CMH-17 typical [0/45/-45/90]s carbon/epoxy laminate", "UNVERIFIED_ESTIMATE",
            1550.0, 45.0e9, 0.30, 500.0e6, 550.0e6,
            2.5e-6, 6.0, 900.0, -40.0, 85.0
        };
        return true;
    }
    if (material_id == "pa12_nylon") {
        out_spec = {
            "pa12_nylon", "Nylon PA12 (SLS / MJF print)", "polymer", "1.0",
            "Typical PA12 PBF datasheets", "UNVERIFIED_ESTIMATE",
            1010.0, 1.65e9, 0.39, 45.0e6, 48.0e6,
            109.0e-6, 0.23, 1200.0, -20.0, 80.0
        };
        return true;
    }
    if (material_id == "pla_fdg") {
        out_spec = {
            "pla_fdg", "PLA (FDM print)", "polymer", "1.0",
            "Typical neat PLA datasheets", "UNVERIFIED_ESTIMATE",
            1240.0, 3.5e9, 0.36, 60.0e6, 60.0e6,
            68.0e-6, 0.13, 1800.0, -10.0, 45.0
        };
        return true;
    }
    if (material_id == "ti_6al_4v") {
        out_spec = {
            "ti_6al_4v", "Titanium Ti-6Al-4V (Grade 5)", "metal", "1.0",
            "MIL-HDBK-5 / MMPDS typical Ti-6Al-4V annealed", "UNVERIFIED_ESTIMATE",
            4430.0, 113.8e9, 0.342, 880.0e6, 950.0e6,
            8.6e-6, 6.7, 526.0, -100.0, 400.0
        };
        return true;
    }
    if (material_id == "steel_4130") {
        out_spec = {
            "steel_4130", "Chromoly Steel 4130 Normalized", "metal", "1.0",
            "MIL-HDBK-5 / MMPDS 4130 tube normalized", "UNVERIFIED_ESTIMATE",
            7850.0, 205.0e9, 0.29, 460.0e6, 670.0e6,
            11.2e-6, 42.7, 477.0, -60.0, 350.0
        };
        return true;
    }
    return false;
}

bool validate_structural_material(
    const StructuralMaterialSpec &spec,
    double operating_temp_c,
    bool require_thermal_props,
    std::string &out_reason) {
    if (spec.id.empty() || spec.source.empty()) {
        out_reason = "MISSING_MATERIAL_IDENTITY_OR_SOURCE";
        return false;
    }
    if (!std::isfinite(spec.density_kg_m3) || spec.density_kg_m3 <= 0.0 ||
        !std::isfinite(spec.youngs_modulus_pa) || spec.youngs_modulus_pa <= 0.0 ||
        !std::isfinite(spec.poisson_ratio) || spec.poisson_ratio <= -1.0 || spec.poisson_ratio >= 0.5 ||
        !std::isfinite(spec.yield_strength_pa) || spec.yield_strength_pa <= 0.0 ||
        !std::isfinite(spec.ultimate_strength_pa) || spec.ultimate_strength_pa <= 0.0) {
        out_reason = "INVALID_MECHANICAL_MATERIAL_PROPERTIES";
        return false;
    }
    if (require_thermal_props) {
        if (!std::isfinite(spec.thermal_expansion_per_k) ||
            !std::isfinite(spec.thermal_conductivity_w_mk) || spec.thermal_conductivity_w_mk <= 0.0 ||
            !std::isfinite(spec.specific_heat_j_kgk) || spec.specific_heat_j_kgk <= 0.0) {
            out_reason = "MISSING_OR_INVALID_THERMAL_PROPERTIES";
            return false;
        }
    }
    if (!std::isfinite(operating_temp_c) || (operating_temp_c + 273.15) <= 0.0) {
        out_reason = "NONPHYSICAL_TEMPERATURE";
        return false;
    }
    if (std::isfinite(spec.min_service_temp_c) && operating_temp_c < spec.min_service_temp_c) {
        out_reason = "TEMPERATURE_BELOW_MATERIAL_SERVICE_LIMIT";
        return false;
    }
    if (std::isfinite(spec.max_service_temp_c) && operating_temp_c > spec.max_service_temp_c) {
        out_reason = "TEMPERATURE_ABOVE_MATERIAL_SERVICE_LIMIT";
        return false;
    }
    out_reason = "OK";
    return true;
}

bool compute_isotropic_moduli(
    double youngs_modulus_pa,
    double poisson_ratio,
    double &out_shear_modulus_pa,
    double &out_bulk_modulus_pa,
    std::string &out_reason) {
    if (!std::isfinite(youngs_modulus_pa) || youngs_modulus_pa <= 0.0 ||
        !std::isfinite(poisson_ratio) || poisson_ratio <= -1.0 || poisson_ratio >= 0.5) {
        out_shear_modulus_pa = std::numeric_limits<double>::quiet_NaN();
        out_bulk_modulus_pa = std::numeric_limits<double>::quiet_NaN();
        out_reason = "INVALID_ISOTROPIC_ELASTIC_CONSTANTS";
        return false;
    }
    out_shear_modulus_pa = youngs_modulus_pa / (2.0 * (1.0 + poisson_ratio));
    out_bulk_modulus_pa = youngs_modulus_pa / (3.0 * (1.0 - 2.0 * poisson_ratio));
    out_reason = "OK";
    return true;
}

bool evaluate_structural_material_at_temp(
    const StructuralMaterialSpec &spec,
    double operating_temp_c,
    bool require_thermal_props,
    StructuralMaterialSpec &out_spec,
    std::string &out_reason) {
    if (!validate_structural_material(spec, operating_temp_c, require_thermal_props, out_reason)) {
        return false;
    }
    out_spec = spec;
    return true;
}

SteadyConduction1dResult solve_steady_heat_conduction_1d(const SteadyConduction1dConfig &cfg) {
    SteadyConduction1dResult res;
    if (!std::isfinite(cfg.length_m) || cfg.length_m <= 0.0 ||
        !std::isfinite(cfg.k0_w_mk) || cfg.k0_w_mk <= 0.0 ||
        !std::isfinite(cfg.k_temp_coeff_per_k) || !std::isfinite(cfg.t_ref_k) || cfg.t_ref_k <= 0.0 ||
        !std::isfinite(cfg.volumetric_heat_w_m3) || cfg.n_elements < 2 || cfg.n_elements > 2000) {
        res.termination_reason = "INVALID_THERMAL_INPUT";
        return res;
    }
    std::string err;
    if (!valid_bc1d(cfg.left_bc, err) || !valid_bc1d(cfg.right_bc, err)) {
        res.termination_reason = err;
        return res;
    }

    const int ne = cfg.n_elements;
    const int nn = ne + 1;
    const double dx = cfg.length_m / static_cast<double>(ne);
    res.x_m.resize(nn);
    for (int i = 0; i < nn; ++i) res.x_m[i] = i * dx;

    // Initialize temperature estimate cleanly inside valid physical range (> 0 K)
    double t_init = 300.0;
    if (cfg.left_bc.type != ThermalBcType1d::NeumannHeatFlux && cfg.right_bc.type != ThermalBcType1d::NeumannHeatFlux) {
        t_init = 0.5 * (cfg.left_bc.temp_k + cfg.right_bc.temp_k);
    } else if (cfg.left_bc.type != ThermalBcType1d::NeumannHeatFlux) {
        t_init = cfg.left_bc.temp_k;
    } else if (cfg.right_bc.type != ThermalBcType1d::NeumannHeatFlux) {
        t_init = cfg.right_bc.temp_k;
    }
    std::vector<double> T(nn, std::max(10.0, t_init));
    if (cfg.left_bc.type == ThermalBcType1d::DirichletTemp) T[0] = cfg.left_bc.temp_k;
    if (cfg.right_bc.type == ThermalBcType1d::DirichletTemp) T[nn - 1] = cfg.right_bc.temp_k;

    auto eval_k = [&](double tk) { return cfg.k0_w_mk * (1.0 + cfg.k_temp_coeff_per_k * (tk - cfg.t_ref_k)); };

    const int max_it = std::clamp(cfg.max_iters, 5, 200);
    for (int it = 0; it < max_it; ++it) {
        res.iterations = it + 1;
        std::vector<double> J(nn * nn, 0.0), R(nn, 0.0);

        for (int e = 0; e < ne; ++e) {
            const double tm = 0.5 * (T[e] + T[e + 1]);
            const double ke = eval_k(tm);
            if (!std::isfinite(ke) || ke <= 0.0) {
                res.termination_reason = "NONPOSITIVE_CONDUCTIVITY";
                return res;
            }
            const double dk_dTm = cfg.k0_w_mk * cfg.k_temp_coeff_per_k;
            const double dT_dx = (T[e + 1] - T[e]) / dx;
            const double ke_el = ke / dx;
            const double q_src_half = 0.5 * cfg.volumetric_heat_w_m3 * dx;

            // Internal residual contribution to energy balance (K(T)*T - f = 0)
            const double fe_int = ke * dT_dx;
            R[e]     += -fe_int - q_src_half;
            R[e + 1] +=  fe_int - q_src_half;

            // Exact tangent dR/dT_e = -ke/dx - 0.5*dk_dTm*dT_dx, etc.
            const double dfe_dTe   = -ke_el + 0.5 * dk_dTm * dT_dx;
            const double dfe_dTe1  =  ke_el + 0.5 * dk_dTm * dT_dx;
            J[e * nn + e]         += -dfe_dTe;
            J[e * nn + (e + 1)]   += -dfe_dTe1;
            J[(e + 1) * nn + e]   +=  dfe_dTe;
            J[(e + 1) * nn + (e + 1)] += dfe_dTe1;
        }

        // Apply non-Dirichlet boundary fluxes (entering solid reduces residual R = K*T - f)
        if (cfg.left_bc.type != ThermalBcType1d::DirichletTemp) {
            R[0] -= eval_bc_flux_in(cfg.left_bc, T[0]);
            J[0 * nn + 0] -= eval_bc_dflux_dT(cfg.left_bc, T[0]);
        }
        if (cfg.right_bc.type != ThermalBcType1d::DirichletTemp) {
            R[nn - 1] -= eval_bc_flux_in(cfg.right_bc, T[nn - 1]);
            J[(nn - 1) * nn + (nn - 1)] -= eval_bc_dflux_dT(cfg.right_bc, T[nn - 1]);
        }

        if (cfg.left_bc.type == ThermalBcType1d::DirichletTemp) {
            for (int c = 0; c < nn; ++c) J[0 * nn + c] = 0.0;
            J[0 * nn + 0] = 1.0;
            R[0] = T[0] - cfg.left_bc.temp_k;
        }
        if (cfg.right_bc.type == ThermalBcType1d::DirichletTemp) {
            for (int c = 0; c < nn; ++c) J[(nn - 1) * nn + c] = 0.0;
            J[(nn - 1) * nn + (nn - 1)] = 1.0;
            R[nn - 1] = T[nn - 1] - cfg.right_bc.temp_k;
        }

        const double r_inf = vector_norm_inf(R);
        if (!std::isfinite(r_inf)) {
            res.termination_reason = "NONFINITE_THERMAL_RESIDUAL";
            return res;
        }
        if (r_inf <= cfg.tol * std::max(1.0, cfg.k0_w_mk * 100.0 / cfg.length_m) && it > 0) {
            res.converged = true;
            break;
        }

        std::vector<double> rhs_neg(nn), dT;
        for (int i = 0; i < nn; ++i) rhs_neg[i] = -R[i];
        std::string lin_err;
        if (!solve_dense_linear_checked(nn, std::move(J), std::move(rhs_neg), dT, nullptr, &lin_err)) {
            res.termination_reason = "SINGULAR_THERMAL_SYSTEM";
            return res;
        }
        double alpha = 1.0;
        for (int i = 0; i < nn; ++i) {
            if (T[i] + alpha * dT[i] <= 1.0) alpha = std::min(alpha, 0.5 * (T[i] - 1.0) / std::max(1e-12, -dT[i]));
        }
        double max_d = 0.0;
        for (int i = 0; i < nn; ++i) {
            T[i] += alpha * dT[i];
            if (!std::isfinite(T[i]) || T[i] <= 0.0) {
                res.termination_reason = "NONPHYSICAL_TEMP_ITERATE";
                return res;
            }
            max_d = std::max(max_d, std::abs(alpha * dT[i]));
        }
        if (max_d <= cfg.tol && r_inf <= std::max(cfg.tol, 1e-9)) {
            res.converged = true;
            break;
        }
    }

    if (!res.converged) {
        res.termination_reason = "THERMAL_NEWTON_LIMIT";
        return res;
    }

    res.temp_k = T;
    res.min_temp_k = *std::min_element(T.begin(), T.end());
    res.max_temp_k = *std::max_element(T.begin(), T.end());

    // Exact boundary heat flux entering at x=0 (-k*dT/dx) and x=L (+k*dT/dx) from FE reaction
    const double k_left = eval_k(0.5 * (T[0] + T[1]));
    const double k_right = eval_k(0.5 * (T[nn - 2] + T[nn - 1]));
    if (cfg.left_bc.type == ThermalBcType1d::DirichletTemp) {
        res.left_flux_in_w_m2 = -k_left * (T[1] - T[0]) / dx - 0.5 * cfg.volumetric_heat_w_m3 * dx;
    } else {
        res.left_flux_in_w_m2 = eval_bc_flux_in(cfg.left_bc, T[0]);
    }
    if (cfg.right_bc.type == ThermalBcType1d::DirichletTemp) {
        res.right_flux_in_w_m2 = k_right * (T[nn - 1] - T[nn - 2]) / dx - 0.5 * cfg.volumetric_heat_w_m3 * dx;
    } else {
        res.right_flux_in_w_m2 = eval_bc_flux_in(cfg.right_bc, T[nn - 1]);
    }
    res.total_source_w_m2 = cfg.volumetric_heat_w_m3 * cfg.length_m;
    res.energy_balance_err_w_m2 = std::abs(res.left_flux_in_w_m2 + res.right_flux_in_w_m2 + res.total_source_w_m2);
    res.valid = true;
    res.termination_reason = "CONVERGED";
    return res;
}

TransientThermal1dResult solve_transient_heat_conduction_1d(const TransientThermal1dConfig &cfg) {
    TransientThermal1dResult res;
    if (!std::isfinite(cfg.length_m) || cfg.length_m <= 0.0 ||
        !std::isfinite(cfg.rho_kg_m3) || cfg.rho_kg_m3 <= 0.0 ||
        !std::isfinite(cfg.cp_j_kgk) || cfg.cp_j_kgk <= 0.0 ||
        !std::isfinite(cfg.k0_w_mk) || cfg.k0_w_mk <= 0.0 ||
        !std::isfinite(cfg.initial_temp_k) || cfg.initial_temp_k <= 0.0 ||
        !std::isfinite(cfg.volumetric_heat_w_m3) || !std::isfinite(cfg.dt_s) || cfg.dt_s <= 0.0 ||
        cfg.n_elements < 2 || cfg.n_elements > 500 || cfg.n_steps < 1 ||
        cfg.theta_scheme < 0.0 || cfg.theta_scheme > 1.0) {
        res.termination_reason = "INVALID_TRANSIENT_THERMAL_INPUT";
        return res;
    }
    std::string err;
    if (!valid_bc1d(cfg.left_bc, err) || !valid_bc1d(cfg.right_bc, err)) {
        res.termination_reason = err;
        return res;
    }

    const int ne = cfg.n_elements;
    const int nn = ne + 1;
    const double dx = cfg.length_m / static_cast<double>(ne);
    const double theta = std::clamp(cfg.theta_scheme, 0.5, 1.0);
    const double C_vol = cfg.rho_kg_m3 * cfg.cp_j_kgk;
    // Lumped capacity weights match exact trapezoidal thermal energy U = sum w_i * C_vol * T_i
    std::vector<double> w_node(nn, dx);
    w_node[0] = 0.5 * dx;
    w_node[nn - 1] = 0.5 * dx;

    res.x_m.resize(nn);
    for (int i = 0; i < nn; ++i) res.x_m[i] = i * dx;

    std::vector<double> T(nn, cfg.initial_temp_k);
    if (cfg.left_bc.type == ThermalBcType1d::DirichletTemp) T[0] = cfg.left_bc.temp_k;
    if (cfg.right_bc.type == ThermalBcType1d::DirichletTemp) T[nn - 1] = cfg.right_bc.temp_k;

    auto eval_k = [&](double tk) { return cfg.k0_w_mk * (1.0 + cfg.k_temp_coeff_per_k * (tk - cfg.t_ref_k)); };
    double q_net_energy = 0.0;

    for (int step = 0; step < cfg.n_steps; ++step) {
        std::vector<double> T_old = T;
        bool step_ok = false;
        for (int nr = 0; nr < 30; ++nr) {
            std::vector<double> J(nn * nn, 0.0), R(nn, 0.0);
            for (int i = 0; i < nn; ++i) {
                const double cap = C_vol * w_node[i] / cfg.dt_s;
                R[i] += cap * (T[i] - T_old[i]) - cfg.volumetric_heat_w_m3 * w_node[i];
                J[i * nn + i] += cap;
            }
            for (int e = 0; e < ne; ++e) {
                const double k_new = eval_k(0.5 * (T[e] + T[e + 1]));
                const double k_old = eval_k(0.5 * (T_old[e] + T_old[e + 1]));
                if (!std::isfinite(k_new) || k_new <= 0.0) {
                    res.termination_reason = "NONPOSITIVE_CONDUCTIVITY";
                    return res;
                }
                const double f_new = k_new * (T[e + 1] - T[e]) / dx;
                const double f_old = k_old * (T_old[e + 1] - T_old[e]) / dx;
                const double f_th = theta * f_new + (1.0 - theta) * f_old;
                R[e]     += -f_th;
                R[e + 1] +=  f_th;

                const double ke_el = theta * k_new / dx;
                const double dk_term = 0.5 * theta * cfg.k0_w_mk * cfg.k_temp_coeff_per_k * (T[e + 1] - T[e]) / dx;
                const double d_Te  = -ke_el + dk_term;
                const double d_Te1 =  ke_el + dk_term;
                J[e * nn + e]             += -d_Te;
                J[e * nn + (e + 1)]       += -d_Te1;
                J[(e + 1) * nn + e]       +=  d_Te;
                J[(e + 1) * nn + (e + 1)] +=  d_Te1;
            }
            if (cfg.left_bc.type != ThermalBcType1d::DirichletTemp) {
                const double q_th = theta * eval_bc_flux_in(cfg.left_bc, T[0]) +
                                    (1.0 - theta) * eval_bc_flux_in(cfg.left_bc, T_old[0]);
                R[0] -= q_th;
                J[0] -= theta * eval_bc_dflux_dT(cfg.left_bc, T[0]);
            } else {
                for (int c = 0; c < nn; ++c) J[c] = 0.0;
                J[0] = 1.0;
                R[0] = T[0] - cfg.left_bc.temp_k;
            }
            if (cfg.right_bc.type != ThermalBcType1d::DirichletTemp) {
                const double q_th = theta * eval_bc_flux_in(cfg.right_bc, T[nn - 1]) +
                                    (1.0 - theta) * eval_bc_flux_in(cfg.right_bc, T_old[nn - 1]);
                R[nn - 1] -= q_th;
                J[(nn - 1) * nn + (nn - 1)] -= theta * eval_bc_dflux_dT(cfg.right_bc, T[nn - 1]);
            } else {
                for (int c = 0; c < nn; ++c) J[(nn - 1) * nn + c] = 0.0;
                J[(nn - 1) * nn + (nn - 1)] = 1.0;
                R[nn - 1] = T[nn - 1] - cfg.right_bc.temp_k;
            }

            const double r_inf = vector_norm_inf(R);
            if (!std::isfinite(r_inf)) {
                res.termination_reason = "NONFINITE_TRANSIENT_RESIDUAL";
                return res;
            }
            if (r_inf <= 1e-9 && nr > 0) {
                step_ok = true;
                break;
            }
            std::vector<double> rhs_neg(nn), dT;
            for (int i = 0; i < nn; ++i) rhs_neg[i] = -R[i];
            if (!solve_dense_linear_checked(nn, std::move(J), std::move(rhs_neg), dT)) {
                res.termination_reason = "SINGULAR_TRANSIENT_SYSTEM";
                return res;
            }
            double max_d = 0.0;
            for (int i = 0; i < nn; ++i) {
                T[i] += dT[i];
                if (!std::isfinite(T[i]) || T[i] <= 0.0) {
                    res.termination_reason = "NONPHYSICAL_TRANSIENT_TEMP";
                    return res;
                }
                max_d = std::max(max_d, std::abs(dT[i]));
            }
            if (max_d <= 1e-11 && r_inf <= 1e-7) {
                step_ok = true;
                break;
            }
        }
        if (!step_ok) {
            res.termination_reason = "TRANSIENT_NEWTON_LIMIT";
            return res;
        }
        // Accumulate exact trapezoidal heat input/output over [step*dt, (step+1)*dt]
        const double q_l = (cfg.left_bc.type != ThermalBcType1d::DirichletTemp)
                               ? (theta * eval_bc_flux_in(cfg.left_bc, T[0]) + (1.0 - theta) * eval_bc_flux_in(cfg.left_bc, T_old[0]))
                               : (-(theta * eval_k(0.5 * (T[0] + T[1])) * (T[1] - T[0]) / dx +
                                    (1.0 - theta) * eval_k(0.5 * (T_old[0] + T_old[1])) * (T_old[1] - T_old[0]) / dx) +
                                  C_vol * w_node[0] * (T[0] - T_old[0]) / cfg.dt_s - cfg.volumetric_heat_w_m3 * w_node[0]);
        const double q_r = (cfg.right_bc.type != ThermalBcType1d::DirichletTemp)
                               ? (theta * eval_bc_flux_in(cfg.right_bc, T[nn - 1]) + (1.0 - theta) * eval_bc_flux_in(cfg.right_bc, T_old[nn - 1]))
                               : ((theta * eval_k(0.5 * (T[nn - 2] + T[nn - 1])) * (T[nn - 1] - T[nn - 2]) / dx +
                                   (1.0 - theta) * eval_k(0.5 * (T_old[nn - 2] + T_old[nn - 1])) * (T_old[nn - 1] - T_old[nn - 2]) / dx) +
                                  C_vol * w_node[nn - 1] * (T[nn - 1] - T_old[nn - 1]) / cfg.dt_s - cfg.volumetric_heat_w_m3 * w_node[nn - 1]);
        q_net_energy += (q_l + q_r + cfg.volumetric_heat_w_m3 * cfg.length_m) * cfg.dt_s;
    }

    double t_sum = 0.0, dU = 0.0;
    for (int i = 0; i < nn; ++i) {
        t_sum += w_node[i] * T[i];
        dU += w_node[i] * C_vol * (T[i] - cfg.initial_temp_k);
    }
    res.final_time_s = cfg.n_steps * cfg.dt_s;
    res.final_temp_k = T;
    res.mean_temp_k = t_sum / cfg.length_m;
    res.stored_energy_change_j_m2 = dU;
    res.net_boundary_and_source_energy_j_m2 = q_net_energy;
    res.energy_conservation_err_j_m2 = std::abs(q_net_energy - dU);
    res.min_temp_k = *std::min_element(T.begin(), T.end());
    res.max_temp_k = *std::max_element(T.begin(), T.end());
    res.converged = true;
    res.valid = true;
    res.termination_reason = "CONVERGED";
    return res;
}

Thermal3dResult solve_solid_heat_conduction_3d(const ConformalFeaMesh &mesh, const Thermal3dConfig &cfg) {
    Thermal3dResult res;
    if (!mesh.valid || mesh.hex_elements.empty() || mesh.nodes_m.empty() || mesh.inverted_or_degenerate_elements > 0) {
        res.termination_reason = "INVALID_MESH";
        return res;
    }
    if (!std::isfinite(cfg.k_w_mk) || cfg.k_w_mk <= 0.0 || !std::isfinite(cfg.volumetric_heat_w_m3)) {
        res.termination_reason = "INVALID_THERMAL_CONDUCTIVITY_OR_SOURCE";
        return res;
    }
    if (cfg.fixed_temp_face_ids.size() != cfg.fixed_temp_face_values_k.size()) {
        res.termination_reason = "MISMATCHED_THERMAL_DIRICHLET_FACE_DATA";
        return res;
    }
    if (cfg.convection_face_ids.size() != cfg.convection_h_w_m2k.size() ||
        cfg.convection_face_ids.size() != cfg.convection_t_inf_k.size()) {
        res.termination_reason = "MISMATCHED_THERMAL_CONVECTION_FACE_DATA";
        return res;
    }
    if (cfg.prescribed_flux_face_ids.size() != cfg.prescribed_flux_w_m2.size()) {
        res.termination_reason = "MISMATCHED_THERMAL_FLUX_FACE_DATA";
        return res;
    }

    const int nn = static_cast<int>(mesh.nodes_m.size());
    const int ne = static_cast<int>(mesh.hex_elements.size());
    if (!cfg.elem_k_w_mk.empty() && static_cast<int>(cfg.elem_k_w_mk.size()) != ne) {
        res.termination_reason = "MISMATCHED_ELEMENT_CONDUCTIVITY_SIZE";
        return res;
    }
    for (double kei : cfg.elem_k_w_mk) {
        if (!std::isfinite(kei) || kei <= 0.0) {
            res.termination_reason = "INVALID_ELEMENT_CONDUCTIVITY";
            return res;
        }
    }
    res.thermal_conductivity_model = cfg.elem_k_w_mk.empty()
                                         ? "HOMOGENEOUS_ISOTROPIC_3D_STEADY"
                                         : "PIECEWISE_HETEROGENEOUS_3D_STEADY";
    res.n_nodes = nn;
    res.n_elements = ne;

    std::vector<uint8_t> is_fixed(nn, 0);
    std::vector<double> t_fixed(nn, 0.0);
    for (std::size_t fi = 0; fi < cfg.fixed_temp_face_ids.size(); ++fi) {
        const int fid = cfg.fixed_temp_face_ids[fi];
        const double tk = cfg.fixed_temp_face_values_k[fi];
        if (!std::isfinite(tk) || tk <= 0.0) {
            res.termination_reason = "INVALID_TEMPERATURE_KELVIN";
            return res;
        }
        auto it = mesh.face_id_to_nodes.find(fid);
        if (it == mesh.face_id_to_nodes.end()) {
            res.termination_reason = "UNKNOWN_THERMAL_FACE_ID";
            return res;
        }
        for (int ni : it->second) {
            if (is_fixed[ni] && std::abs(t_fixed[ni] - tk) > 1e-10) {
                res.termination_reason = "CONFLICTING_THERMAL_DIRICHLET_BCS";
                return res;
            }
            is_fixed[ni] = 1;
            t_fixed[ni] = tk;
        }
    }

    // Check at least 1 Dirichlet or positive h convection exists
    double max_h = 0.0;
    for (std::size_t ci = 0; ci < cfg.convection_face_ids.size(); ++ci) {
        if (!std::isfinite(cfg.convection_h_w_m2k[ci]) || cfg.convection_h_w_m2k[ci] < 0.0 ||
            !std::isfinite(cfg.convection_t_inf_k[ci]) || cfg.convection_t_inf_k[ci] <= 0.0) {
            res.termination_reason = "INVALID_CONVECTION_BC";
            return res;
        }
        max_h = std::max(max_h, cfg.convection_h_w_m2k[ci]);
    }
    int n_dir = 0;
    for (uint8_t f : is_fixed) if (f) ++n_dir;
    if (n_dir == 0 && max_h <= 0.0) {
        res.termination_reason = "SINGULAR_PURE_NEUMANN_THERMAL_SYSTEM";
        return res;
    }

    const double gp2[2]{-1.0 / std::sqrt(3.0), 1.0 / std::sqrt(3.0)};
    const double sn[8][3]{
        {-1, -1, -1}, {1, -1, -1}, {1, 1, -1}, {-1, 1, -1},
        {-1, -1,  1}, {1, -1,  1}, {1, 1,  1}, {-1, 1,  1},
    };
    std::vector<int> k_rows, k_cols;
    std::vector<double> k_vals, f_full(nn, 0.0), f_vol_node(nn, 0.0), f_flux_node(nn, 0.0);
    std::vector<std::array<double, 64>> ke_list(ne);
    double q_vol_gen_total = 0.0;

    for (int ei = 0; ei < ne; ++ei) {
        const auto &el = mesh.hex_elements[ei];
        const double k_el = cfg.elem_k_w_mk.empty() ? cfg.k_w_mk : cfg.elem_k_w_mk[ei];
        double coords[8][3]{};
        for (int a = 0; a < 8; ++a)
            for (int c = 0; c < 3; ++c) coords[a][c] = mesh.nodes_m[el[a]][c];

        double ke[8][8]{};
        for (int gx = 0; gx < 2; ++gx) {
            for (int gy = 0; gy < 2; ++gy) {
                for (int gz = 0; gz < 2; ++gz) {
                    double dNdx[8][3]{}, detJ = 0.0;
                    hex_thermal_bmat(coords, gp2[gx], gp2[gy], gp2[gz], dNdx, detJ);
                    if (!std::isfinite(detJ) || detJ <= 1e-18) {
                        res.termination_reason = "INVERTED_OR_DEGENERATE_ELEMENT";
                        return res;
                    }
                    q_vol_gen_total += cfg.volumetric_heat_w_m3 * detJ;
                    for (int a = 0; a < 8; ++a) {
                        const double Na = 0.125 * (1.0 + sn[a][0] * gp2[gx]) *
                                          (1.0 + sn[a][1] * gp2[gy]) * (1.0 + sn[a][2] * gp2[gz]);
                        const double qv_a = Na * cfg.volumetric_heat_w_m3 * detJ;
                        f_full[el[a]] += qv_a;
                        f_vol_node[el[a]] += qv_a;
                        for (int b = 0; b < 8; ++b) {
                            const double dot = dNdx[a][0] * dNdx[b][0] + dNdx[a][1] * dNdx[b][1] + dNdx[a][2] * dNdx[b][2];
                            ke[a][b] += k_el * dot * detJ;
                        }
                    }
                }
            }
        }
        for (int a = 0; a < 8; ++a) {
            for (int b = 0; b < 8; ++b) ke_list[ei][a * 8 + b] = ke[a][b];
        }
    }

    auto quad_area = [](const std::array<double, 3> &p0, const std::array<double, 3> &p1,
                        const std::array<double, 3> &p2, const std::array<double, 3> &p3) -> double {
        auto tri_a = [](const std::array<double, 3> &a, const std::array<double, 3> &b, const std::array<double, 3> &c) {
            const double ux = b[0] - a[0], uy = b[1] - a[1], uz = b[2] - a[2];
            const double vx = c[0] - a[0], vy = c[1] - a[1], vz = c[2] - a[2];
            const double cx = uy * vz - uz * vy, cy = uz * vx - ux * vz, cz = ux * vy - uy * vx;
            return 0.5 * std::sqrt(cx * cx + cy * cy + cz * cz);
        };
        return tri_a(p0, p1, p2) + tri_a(p0, p2, p3);
    };

    // Apply prescribed surface heat-flux loads (q_in > 0 enters solid)
    double q_flux_in_total = 0.0;
    if (!cfg.prescribed_flux_face_ids.empty() && mesh.quad_faces.size() == mesh.boundary_quad_face_ids.size()) {
        for (std::size_t q = 0; q < mesh.quad_faces.size(); ++q) {
            const int qfid = mesh.boundary_quad_face_ids[q];
            for (std::size_t fi = 0; fi < cfg.prescribed_flux_face_ids.size(); ++fi) {
                if (cfg.prescribed_flux_face_ids[fi] != qfid) continue;
                const double qin = cfg.prescribed_flux_w_m2[fi];
                if (!std::isfinite(qin)) {
                    res.termination_reason = "NONFINITE_PRESCRIBED_HEAT_FLUX";
                    return res;
                }
                const auto &qf = mesh.quad_faces[q];
                const double area = quad_area(mesh.nodes_m[qf[0]], mesh.nodes_m[qf[1]],
                                              mesh.nodes_m[qf[2]], mesh.nodes_m[qf[3]]);
                const double qf_tot = qin * area;
                q_flux_in_total += qf_tot;
                for (int a = 0; a < 4; ++a) {
                    f_full[qf[a]] += 0.25 * qf_tot;
                    f_flux_node[qf[a]] += 0.25 * qf_tot;
                }
            }
        }
    }

    // Apply convective face loads where face_id maps to boundary quad_faces
    if (!cfg.convection_face_ids.empty() && mesh.quad_faces.size() == mesh.boundary_quad_face_ids.size()) {
        for (std::size_t q = 0; q < mesh.quad_faces.size(); ++q) {
            const int qfid = mesh.boundary_quad_face_ids[q];
            for (std::size_t ci = 0; ci < cfg.convection_face_ids.size(); ++ci) {
                if (cfg.convection_face_ids[ci] != qfid || cfg.convection_h_w_m2k[ci] <= 0.0) continue;
                const auto &qf = mesh.quad_faces[q];
                const double area = quad_area(mesh.nodes_m[qf[0]], mesh.nodes_m[qf[1]],
                                              mesh.nodes_m[qf[2]], mesh.nodes_m[qf[3]]);
                const double hc = cfg.convection_h_w_m2k[ci] * area * 0.25;
                for (int a = 0; a < 4; ++a) {
                    f_full[qf[a]] += hc * cfg.convection_t_inf_k[ci];
                    k_rows.push_back(qf[a]);
                    k_cols.push_back(qf[a]);
                    k_vals.push_back(hc);
                }
            }
        }
    }

    std::vector<int> free_map(nn, -1), free_to_full;
    for (int i = 0; i < nn; ++i) {
        if (!is_fixed[i]) {
            free_map[i] = static_cast<int>(free_to_full.size());
            free_to_full.push_back(i);
        }
    }
    const int n_free = static_cast<int>(free_to_full.size());
    std::vector<double> T_full(nn, 0.0);
    for (int i = 0; i < nn; ++i) if (is_fixed[i]) T_full[i] = t_fixed[i];

    if (n_free > 0) {
        std::vector<int> fr, fc;
        std::vector<double> fv, rhs_f(n_free, 0.0);
        for (int fi = 0; fi < n_free; ++fi) rhs_f[fi] = f_full[free_to_full[fi]];
        for (int ei = 0; ei < ne; ++ei) {
            const auto &el = mesh.hex_elements[ei];
            for (int a = 0; a < 8; ++a) {
                const int rf = free_map[el[a]];
                if (rf < 0) continue;
                for (int b = 0; b < 8; ++b) {
                    const double kval = ke_list[ei][a * 8 + b];
                    if (kval == 0.0) continue;
                    const int cf = free_map[el[b]];
                    if (cf >= 0) {
                        fr.push_back(rf);
                        fc.push_back(cf);
                        fv.push_back(kval);
                    } else {
                        rhs_f[rf] -= kval * t_fixed[el[b]];
                    }
                }
            }
        }
        for (std::size_t idx = 0; idx < k_rows.size(); ++idx) {
            const int rf = free_map[k_rows[idx]], cf = free_map[k_cols[idx]];
            if (rf >= 0 && cf >= 0) {
                fr.push_back(rf);
                fc.push_back(cf);
                fv.push_back(k_vals[idx]);
            }
        }
        CsrMatrix Kff;
        Kff.build_from_triplets(n_free, fr, fc, fv);
        std::vector<double> t_free;
        double rel_res = 0.0;
        std::string lin_err;
        if (!solve_spd_skyline_ldlt_csr(Kff, rhs_f, t_free, 1e-10, rel_res, lin_err)) {
            res.termination_reason = "THERMAL_LINEAR_SOLVE_FAILED";
            return res;
        }
        res.linear_rel_residual = rel_res;
        for (int fi = 0; fi < n_free; ++fi) T_full[free_to_full[fi]] = t_free[fi];
    } else {
        res.linear_rel_residual = 0.0;
    }

    for (double tk : T_full) {
        if (!std::isfinite(tk) || tk <= 0.0) {
            res.termination_reason = "NONPHYSICAL_TEMPERATURE_SOLUTION";
            return res;
        }
    }

    res.nodal_temp_k = T_full;
    res.min_temp_k = *std::min_element(T_full.begin(), T_full.end());
    res.max_temp_k = *std::max_element(T_full.begin(), T_full.end());
    res.elem_temp_k.resize(ne, 0.0);

    double max_flux = 0.0;
    std::vector<double> KT(nn, 0.0);
    for (int ei = 0; ei < ne; ++ei) {
        const auto &el = mesh.hex_elements[ei];
        const double k_el = cfg.elem_k_w_mk.empty() ? cfg.k_w_mk : cfg.elem_k_w_mk[ei];
        double coords[8][3]{}, te_avg = 0.0;
        for (int a = 0; a < 8; ++a) {
            te_avg += 0.125 * T_full[el[a]];
            for (int c = 0; c < 3; ++c) coords[a][c] = mesh.nodes_m[el[a]][c];
            for (int b = 0; b < 8; ++b) KT[el[a]] += ke_list[ei][a * 8 + b] * T_full[el[b]];
        }
        res.elem_temp_k[ei] = te_avg;
        double dNdx[8][3]{}, detJ = 0.0;
        hex_thermal_bmat(coords, 0.0, 0.0, 0.0, dNdx, detJ);
        double gx = 0.0, gy = 0.0, gz = 0.0;
        for (int a = 0; a < 8; ++a) {
            gx += dNdx[a][0] * T_full[el[a]];
            gy += dNdx[a][1] * T_full[el[a]];
            gz += dNdx[a][2] * T_full[el[a]];
        }
        max_flux = std::max(max_flux, k_el * std::sqrt(gx * gx + gy * gy + gz * gz));
    }

    // Separately evaluate surface convection heat transfer and Dirichlet fixed-T boundary reactions
    double q_conv_out_total = 0.0;
    std::vector<double> conv_out_node(nn, 0.0);
    if (!cfg.convection_face_ids.empty() && mesh.quad_faces.size() == mesh.boundary_quad_face_ids.size()) {
        for (std::size_t q = 0; q < mesh.quad_faces.size(); ++q) {
            const int qfid = mesh.boundary_quad_face_ids[q];
            for (std::size_t ci = 0; ci < cfg.convection_face_ids.size(); ++ci) {
                if (cfg.convection_face_ids[ci] != qfid || cfg.convection_h_w_m2k[ci] <= 0.0) continue;
                const auto &qf = mesh.quad_faces[q];
                const double area = quad_area(mesh.nodes_m[qf[0]], mesh.nodes_m[qf[1]],
                                              mesh.nodes_m[qf[2]], mesh.nodes_m[qf[3]]);
                const double hc = cfg.convection_h_w_m2k[ci] * area * 0.25;
                for (int a = 0; a < 4; ++a) {
                    const double qn = hc * (T_full[qf[a]] - cfg.convection_t_inf_k[ci]);
                    conv_out_node[qf[a]] += qn;
                    q_conv_out_total += qn;
                }
            }
        }
    }

    double q_dir_in = 0.0, q_dir_out = 0.0, q_dir_net = 0.0, free_res2 = 0.0;
    for (int i = 0; i < nn; ++i) {
        const double node_react = KT[i] + conv_out_node[i] - f_vol_node[i] - f_flux_node[i];
        if (is_fixed[i]) {
            q_dir_net += node_react;
            if (node_react >= 0.0) q_dir_in += node_react;
            else q_dir_out += -node_react;
        } else {
            free_res2 += node_react * node_react;
        }
    }
    res.max_heat_flux_w_m2 = max_flux;
    res.q_volumetric_gen_w = q_vol_gen_total;
    res.q_prescribed_flux_in_w = q_flux_in_total;
    res.q_convection_out_w = q_conv_out_total;
    res.q_dirichlet_in_w = q_dir_in;
    res.q_dirichlet_out_w = q_dir_out;
    res.q_dirichlet_reaction_w = q_dir_net;
    res.free_node_residual_l2_w = std::sqrt(free_res2);
    // Steady First-Law global conservation: Q_gen + Q_flux_in + Q_dirichlet_net - Q_conv_out = 0
    res.energy_balance_error_w = q_vol_gen_total + q_flux_in_total + q_dir_net - q_conv_out_total;
    res.net_boundary_plus_gen_w = res.energy_balance_error_w;
    res.converged = true;
    res.valid = true;
    res.termination_reason = "CONVERGED";
    return res;
}

CltLaminateResult evaluate_clt_laminate(
    const std::vector<CompositePlySpec> &plies,
    const std::array<double, 3> &midplane_strain,
    const std::array<double, 3> &curvature_1_m,
    double delta_temp_c) {
    CltLaminateResult res;
    if (plies.empty() || !std::isfinite(delta_temp_c)) {
        res.termination_reason = "INVALID_CLT_INPUT";
        return res;
    }
    for (int i = 0; i < 3; ++i) {
        if (!std::isfinite(midplane_strain[i]) || !std::isfinite(curvature_1_m[i])) {
            res.termination_reason = "NONFINITE_CLT_KINEMATICS";
            return res;
        }
    }

    double tot_h = 0.0;
    std::vector<CltPlyProps> mats(plies.size());
    std::vector<double> thick(plies.size(), 0.0);
    for (std::size_t p = 0; p < plies.size(); ++p) {
        if (!lookup_clt_ply(plies[p].material, mats[p])) {
            res.termination_reason = "UNKNOWN_COMPOSITE_PLY_MATERIAL";
            return res;
        }
        if (!std::isfinite(plies[p].thickness_mm) || plies[p].thickness_mm <= 0.0 || !std::isfinite(plies[p].angle_deg)) {
            res.termination_reason = "INVALID_PLY_THICKNESS_OR_ANGLE";
            return res;
        }
        thick[p] = plies[p].thickness_mm * 1e-3;
        tot_h += thick[p];
    }
    res.total_thickness_m = tot_h;

    auto ply_qbar_and_alpha = [](const CltPlyProps &m, double angle_deg, double qb[3][3], double alpha_xy[3]) {
        const double denom = 1.0 - m.nu12 * m.nu12 * (m.E2 / m.E1);
        const double q11 = m.E1 / denom, q22 = m.E2 / denom, q12 = m.nu12 * m.E2 / denom, q66 = m.G12;
        const double th = angle_deg * kPi / 180.0;
        const double c = std::cos(th), s = std::sin(th);
        const double c2 = c * c, s2 = s * s, c4 = c2 * c2, s4 = s2 * s2, cs2 = c2 * s2;
        qb[0][0] = q11 * c4 + 2.0 * (q12 + 2.0 * q66) * cs2 + q22 * s4;
        qb[1][1] = q11 * s4 + 2.0 * (q12 + 2.0 * q66) * cs2 + q22 * c4;
        qb[0][1] = qb[1][0] = (q11 + q22 - 4.0 * q66) * cs2 + q12 * (c4 + s4);
        qb[0][2] = qb[2][0] = (q11 - q12 - 2.0 * q66) * c2 * c * s + (q12 - q22 + 2.0 * q66) * c * s * s2;
        qb[1][2] = qb[2][1] = (q11 - q12 - 2.0 * q66) * c * s * s2 + (q12 - q22 + 2.0 * q66) * c2 * c * s;
        qb[2][2] = (q11 + q22 - 2.0 * q12 - 2.0 * q66) * cs2 + q66 * (c4 + s4);

        alpha_xy[0] = m.alpha1 * c2 + m.alpha2 * s2;
        alpha_xy[1] = m.alpha1 * s2 + m.alpha2 * c2;
        alpha_xy[2] = 2.0 * (m.alpha1 - m.alpha2) * c * s;
    };

    double z_cur = -0.5 * tot_h;
    for (std::size_t p = 0; p < plies.size(); ++p) {
        const double z0 = z_cur;
        const double z1 = z_cur + thick[p];
        const double z_mid = 0.5 * (z0 + z1);
        z_cur = z1;

        double qb[3][3]{}, alpha_xy[3]{};
        ply_qbar_and_alpha(mats[p], plies[p].angle_deg, qb, alpha_xy);

        const double dz1 = z1 - z0;
        const double dz2 = 0.5 * (z1 * z1 - z0 * z0);
        const double dz3 = (z1 * z1 * z1 - z0 * z0 * z0) / 3.0;
        double eps_th[3]{alpha_xy[0] * delta_temp_c, alpha_xy[1] * delta_temp_c, alpha_xy[2] * delta_temp_c};

        for (int i = 0; i < 3; ++i) {
            double q_eth = 0.0;
            for (int j = 0; j < 3; ++j) {
                res.A[i][j] += qb[i][j] * dz1;
                res.B[i][j] += qb[i][j] * dz2;
                res.D[i][j] += qb[i][j] * dz3;
                q_eth += qb[i][j] * eps_th[j];
            }
            res.N_th_n_m[i] += q_eth * dz1;
            res.M_th_n[i] += q_eth * dz2;
        }

        // Mid-ply stress and exact Hashin / Tsai-Wu criteria
        double eps_tot[3]{
            midplane_strain[0] + z_mid * curvature_1_m[0] - eps_th[0],
            midplane_strain[1] + z_mid * curvature_1_m[1] - eps_th[1],
            midplane_strain[2] + z_mid * curvature_1_m[2] - eps_th[2],
        };
        const double sxx = qb[0][0] * eps_tot[0] + qb[0][1] * eps_tot[1] + qb[0][2] * eps_tot[2];
        const double syy = qb[1][0] * eps_tot[0] + qb[1][1] * eps_tot[1] + qb[1][2] * eps_tot[2];
        const double txy = qb[2][0] * eps_tot[0] + qb[2][1] * eps_tot[1] + qb[2][2] * eps_tot[2];

        const double th = plies[p].angle_deg * kPi / 180.0;
        const double c = std::cos(th), s = std::sin(th);
        const double s1 = c * c * sxx + s * s * syy + 2.0 * c * s * txy;
        const double s2 = s * s * sxx + c * c * syy - 2.0 * c * s * txy;
        const double t12 = -c * s * sxx + c * s * syy + (c * c - s * s) * txy;

        const auto &m = mats[p];
        const double f1 = (1.0 / m.Xt) - (1.0 / m.Xc);
        const double f2 = (1.0 / m.Yt) - (1.0 / m.Yc);
        const double f11 = 1.0 / (m.Xt * m.Xc);
        const double f22 = 1.0 / (m.Yt * m.Yc);
        const double f66 = 1.0 / (m.S12 * m.S12);
        const double f12 = -0.5 * std::sqrt(f11 * f22);
        const double tw = std::max(0.0, f1 * s1 + f2 * s2 + f11 * s1 * s1 + f22 * s2 * s2 + f66 * t12 * t12 + 2.0 * f12 * s1 * s2);

        const double hf = (s1 >= 0.0) ? ((s1 / m.Xt) * (s1 / m.Xt) + (t12 / m.S12) * (t12 / m.S12))
                                       : ((std::abs(s1) / m.Xc) * (std::abs(s1) / m.Xc));
        const double shear_ratio = t12 / m.S12;
        const double transverse_compression_ratio = m.Yc / (2.0 * m.S12);
        const double transverse_stress_ratio = s2 / (2.0 * m.S12);
        const double hm = s2 >= 0.0
            ? (s2 / m.Yt) * (s2 / m.Yt) + shear_ratio * shear_ratio
            : transverse_stress_ratio * transverse_stress_ratio + shear_ratio * shear_ratio +
                (transverse_compression_ratio * transverse_compression_ratio - 1.0) * (s2 / m.Yc);

        PlyFailureSummary ps;
        ps.ply_index = static_cast<int>(p + 1);
        ps.material = plies[p].material;
        ps.angle_deg = plies[p].angle_deg;
        ps.sigma1_mpa = s1 * 1e-6;
        ps.sigma2_mpa = s2 * 1e-6;
        ps.tau12_mpa = t12 * 1e-6;
        ps.tsai_wu_fi = tw;
        ps.hashin_fi = std::max({0.0, hf, hm});
        ps.controlling_mode = (hf >= hm) ? (s1 >= 0.0 ? "Fiber Tension" : "Fiber Compression")
                                         : (s2 >= 0.0 ? "Matrix Tension" : "Matrix Compression");
        res.ply_checks.push_back(std::move(ps));
    }

    double b_norm2 = 0.0, a_norm2 = 0.0;
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) {
            b_norm2 += res.B[i][j] * res.B[i][j];
            a_norm2 += res.A[i][j] * res.A[i][j];
        }
    res.b_coupling_frobenius_norm = std::sqrt(b_norm2);
    // Relative coupling threshold accounts for SI scale (~1e6..1e8 N/m vs N)
    res.is_symmetric_layup = (res.b_coupling_frobenius_norm <= 1e-12 * std::max(1.0, std::sqrt(a_norm2) * tot_h));
    // Unit membrane resultants with zero applied moments. Scaling curvature
    // by thickness gives all blocks the same units and keeps thin plies
    // well scaled. Include both shear and extension/bending coupling.
    std::vector<double> stiffness(36);
    for (int row = 0; row < 3; ++row) {
        for (int col = 0; col < 3; ++col) {
            stiffness[row * 6 + col] = res.A[row][col];
            stiffness[row * 6 + col + 3] = res.B[row][col] / tot_h;
            stiffness[(row + 3) * 6 + col] = res.B[row][col] / tot_h;
            stiffness[(row + 3) * 6 + col + 3] = res.D[row][col] / tot_h / tot_h;
        }
    }
    const std::array<double *, 3> moduli{&res.ex_eff_pa, &res.ey_eff_pa, &res.gxy_eff_pa};
    for (int axis = 0; axis < 3; ++axis) {
        std::vector<double> force(6, 0.0), response;
        force[axis] = 1.0;
        if (!solve_dense_linear_checked(6, stiffness, force, response) || response[axis] <= 0.0) {
            res.termination_reason = "INVALID_CLT_EXTENSIONAL_COMPLIANCE";
            return res;
        }
        *moduli[axis] = 1.0 / (tot_h * response[axis]);
    }
    res.valid = true;
    res.termination_reason = "OK";
    return res;
}

SdofDynamicResult solve_sdof_newmark_dynamics(const SdofDynamicConfig &cfg) {
    SdofDynamicResult res;
    if (!std::isfinite(cfg.mass_kg) || cfg.mass_kg <= 0.0 ||
        !std::isfinite(cfg.stiffness_n_m) || cfg.stiffness_n_m <= 0.0 ||
        !std::isfinite(cfg.damping_ns_m) || cfg.damping_ns_m < 0.0 ||
        !std::isfinite(cfg.u0_m) || !std::isfinite(cfg.v0_m_s) ||
        !std::isfinite(cfg.constant_force_n) || !std::isfinite(cfg.dt_s) || cfg.dt_s <= 0.0 ||
        cfg.n_steps < 1 || cfg.n_steps > 2000000) {
        res.termination_reason = "INVALID_SDOF_DYNAMICS_INPUT";
        return res;
    }

    const double m = cfg.mass_kg, k = cfg.stiffness_n_m, c = cfg.damping_ns_m, dt = cfg.dt_s;
    const double omega_n = std::sqrt(k / m);
    res.natural_freq_hz = omega_n / (2.0 * kPi);
    res.damping_ratio = c / (2.0 * std::sqrt(k * m));
    res.damped_freq_hz = (res.damping_ratio < 1.0)
                             ? (omega_n * std::sqrt(1.0 - res.damping_ratio * res.damping_ratio) / (2.0 * kPi))
                             : 0.0;

    // Constant average acceleration Newmark-beta (gamma = 0.5, beta = 0.25)
    constexpr double gamma = 0.5, beta = 0.25;
    const double a0 = 1.0 / (beta * dt * dt);
    const double a1 = gamma / (beta * dt);
    const double a2 = 1.0 / (beta * dt);
    const double a3 = 1.0 / (2.0 * beta) - 1.0;
    const double a4 = gamma / beta - 1.0;
    const double a5 = 0.5 * dt * (gamma / beta - 2.0);
    const double k_eff = k + a0 * m + a1 * c;

    double u = cfg.u0_m, v = cfg.v0_m_s;
    double a = (cfg.constant_force_n - c * v - k * u) / m;
    res.initial_mechanical_energy_j = 0.5 * m * v * v + 0.5 * k * u * u;
    res.max_abs_u_m = std::abs(u);

    for (int st = 0; st < cfg.n_steps; ++st) {
        const double rhs = cfg.constant_force_n + m * (a0 * u + a2 * v + a3 * a) + c * (a1 * u + a4 * v + a5 * a);
        const double u_next = rhs / k_eff;
        const double a_next = a0 * (u_next - u) - a2 * v - a3 * a;
        const double v_next = v + dt * ((1.0 - gamma) * a + gamma * a_next);
        u = u_next;
        v = v_next;
        a = a_next;
        if (!std::isfinite(u) || !std::isfinite(v) || !std::isfinite(a)) {
            res.termination_reason = "NONFINITE_DYNAMIC_STATE";
            return res;
        }
        res.max_abs_u_m = std::max(res.max_abs_u_m, std::abs(u));
    }

    res.final_u_m = u;
    res.final_v_m_s = v;
    res.final_mechanical_energy_j = 0.5 * m * v * v + 0.5 * k * u * u;
    if (c == 0.0 && cfg.constant_force_n == 0.0 && res.initial_mechanical_energy_j > 0.0) {
        res.energy_conservation_rel_err = std::abs(res.final_mechanical_energy_j - res.initial_mechanical_energy_j) /
                                          res.initial_mechanical_energy_j;
    } else {
        res.energy_conservation_rel_err = 0.0;
    }
    res.valid = true;
    res.termination_reason = "CONVERGED";
    return res;
}

} // namespace lab
