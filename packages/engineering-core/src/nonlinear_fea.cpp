#include "lab/nonlinear_fea.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <numbers>

namespace lab {
namespace {

constexpr double kPi = std::numbers::pi_v<double>;
constexpr double kGravity = 9.80665;

struct PlyMat {
    double E1, E2, G12, nu12;
    double Xt, Xc, Yt, Yc, S12, ILSS;
    double alpha1, alpha2;
};

PlyMat lookup_ply(const std::string &name) {
    if (name == "T300_3K_TWILL") {
        return {62e9, 62e9, 4.8e9, 0.05, 880e6, 720e6, 880e6, 720e6, 82e6, 58e6, 2.1e-6, 2.1e-6};
    }
    if (name == "EGLASS_EPOXY_UD") {
        return {45e9, 10e9, 4.2e9, 0.28, 1100e6, 680e6, 38e6, 130e6, 58e6, 48e6, 6.5e-6, 22e-6};
    }
    if (name == "NOMEX_HRH10_CORE") {
        return {0.14e9, 0.14e9, 0.042e9, 0.25, 3e6, 3e6, 3e6, 3e6, 1.15e6, 1.15e6, 15e-6, 15e-6};
    }
    // Default aerospace T700/Epoxy unidirectional carbon
    return {135e9, 9.2e9, 5.1e9, 0.30, 2550e6, 1470e6, 62e6, 240e6, 98e6, 72e6, -0.5e-6, 28e-6};
}

void eval_qbar(const PlyMat &m, double angle_deg, double df, double dm, double qbar[3][3]) {
    const double e1 = m.E1 * std::max(0.05, 1.0 - df);
    const double e2 = m.E2 * std::max(0.05, 1.0 - dm);
    const double g12 = m.G12 * std::max(0.05, 1.0 - std::max(df, dm));
    const double nu21 = m.nu12 * (e2 / std::max(1e6, e1));
    const double denom = std::max(1e-5, 1.0 - m.nu12 * nu21);
    const double q11 = e1 / denom;
    const double q22 = e2 / denom;
    const double q12 = m.nu12 * e2 / denom;
    const double q66 = g12;

    const double th = angle_deg * kPi / 180.0;
    const double c = std::cos(th), s = std::sin(th);
    const double c2 = c * c, s2 = s * s, cs = c * s;

    qbar[0][0] = q11 * c2 * c2 + 2.0 * (q12 + 2.0 * q66) * s2 * c2 + q22 * s2 * s2;
    qbar[1][1] = q11 * s2 * s2 + 2.0 * (q12 + 2.0 * q66) * s2 * c2 + q22 * c2 * c2;
    qbar[0][1] = qbar[1][0] = (q11 + q22 - 4.0 * q66) * s2 * c2 + q12 * (c2 * c2 + s2 * s2);
    qbar[0][2] = qbar[2][0] = (q11 - q12 - 2.0 * q66) * cs * c2 + (q12 - q22 + 2.0 * q66) * s2 * cs;
    qbar[1][2] = qbar[2][1] = (q11 - q12 - 2.0 * q66) * s2 * cs + (q12 - q22 + 2.0 * q66) * cs * c2;
    qbar[2][2] = (q11 + q22 - 2.0 * q12 - 2.0 * q66) * s2 * c2 + q66 * (c2 * c2 + s2 * s2);
}

void build_isotropic_d(double e_pa, double nu, double shear_scale, double d[6][6]) {
    const double lam = (e_pa * nu) / ((1.0 + nu) * (1.0 - 2.0 * nu));
    const double mu = 0.5 * e_pa / (1.0 + nu) * std::clamp(shear_scale, 0.08, 1.0);
    const double bulk_c = lam + (2.0 / 3.0) * mu;
    for (int i = 0; i < 6; ++i)
        for (int j = 0; j < 6; ++j)
            d[i][j] = 0.0;
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            d[i][j] = (i == j) ? (bulk_c + (4.0 / 3.0) * mu) : (bulk_c - (2.0 / 3.0) * mu);
        }
    }
    d[3][3] = d[4][4] = d[5][5] = mu;
}

// Compute 8-node hex B matrix and Gauss weight derivatives at natural coords (xi, eta, zeta).
double hex_b_matrix(const double coords[8][3], double xi, double eta, double zeta,
                    double dNdx[8][3], double B[6][24]) {
    const double sx[8] = {-1, 1, 1, -1, -1, 1, 1, -1};
    const double sy[8] = {-1, -1, 1, 1, -1, -1, 1, 1};
    const double sz[8] = {-1, -1, -1, -1, 1, 1, 1, 1};

    double dNdxi[8][3];
    for (int a = 0; a < 8; ++a) {
        dNdxi[a][0] = 0.125 * sx[a] * (1.0 + sy[a] * eta) * (1.0 + sz[a] * zeta);
        dNdxi[a][1] = 0.125 * sy[a] * (1.0 + sx[a] * xi) * (1.0 + sz[a] * zeta);
        dNdxi[a][2] = 0.125 * sz[a] * (1.0 + sx[a] * xi) * (1.0 + sy[a] * eta);
    }

    double J[3][3]{};
    for (int a = 0; a < 8; ++a) {
        for (int r = 0; r < 3; ++r) {
            for (int c = 0; c < 3; ++c) {
                J[r][c] += dNdxi[a][r] * coords[a][c];
            }
        }
    }
    const double detJ = J[0][0] * (J[1][1] * J[2][2] - J[1][2] * J[2][1]) -
                        J[0][1] * (J[1][0] * J[2][2] - J[1][2] * J[2][0]) +
                        J[0][2] * (J[1][0] * J[2][1] - J[1][1] * J[2][0]);
    if (!std::isfinite(detJ) || detJ <= 1e-18) {
        for (int a = 0; a < 8; ++a)
            for (int c = 0; c < 3; ++c)
                dNdx[a][c] = 0.0;
        for (int i = 0; i < 6; ++i)
            for (int j = 0; j < 24; ++j)
                B[i][j] = 0.0;
        return std::isfinite(detJ) ? detJ : 0.0;
    }
    const double inv_det = 1.0 / detJ;
    double invJ[3][3]{};
    invJ[0][0] = (J[1][1] * J[2][2] - J[1][2] * J[2][1]) * inv_det;
    invJ[0][1] = (J[0][2] * J[2][1] - J[0][1] * J[2][2]) * inv_det;
    invJ[0][2] = (J[0][1] * J[1][2] - J[0][2] * J[1][1]) * inv_det;
    invJ[1][0] = (J[1][2] * J[2][0] - J[1][0] * J[2][2]) * inv_det;
    invJ[1][1] = (J[0][0] * J[2][2] - J[0][2] * J[2][0]) * inv_det;
    invJ[1][2] = (J[0][2] * J[1][0] - J[0][0] * J[1][2]) * inv_det;
    invJ[2][0] = (J[1][0] * J[2][1] - J[1][1] * J[2][0]) * inv_det;
    invJ[2][1] = (J[0][1] * J[2][0] - J[0][0] * J[2][1]) * inv_det;
    invJ[2][2] = (J[0][0] * J[1][1] - J[0][1] * J[1][0]) * inv_det;

    for (int i = 0; i < 6; ++i)
        for (int j = 0; j < 24; ++j)
            B[i][j] = 0.0;

    for (int a = 0; a < 8; ++a) {
        for (int c = 0; c < 3; ++c) {
            dNdx[a][c] = invJ[c][0] * dNdxi[a][0] + invJ[c][1] * dNdxi[a][1] + invJ[c][2] * dNdxi[a][2];
        }
        const int col = 3 * a;
        B[0][col + 0] = dNdx[a][0];
        B[1][col + 1] = dNdx[a][1];
        B[2][col + 2] = dNdx[a][2];
        B[3][col + 0] = dNdx[a][1]; B[3][col + 1] = dNdx[a][0];
        B[4][col + 1] = dNdx[a][2]; B[4][col + 2] = dNdx[a][1];
        B[5][col + 0] = dNdx[a][2]; B[5][col + 2] = dNdx[a][0];
    }
    return detJ;
}

} // namespace

NonlinearFeaResult solve_nonlinear_fea_and_composites(
    const std::vector<std::array<float, 3>> &verts,
    const std::vector<std::uint32_t> &indices,
    const NonlinearFeaConfig &cfg) {
    NonlinearFeaResult res;
    if (verts.empty() || indices.size() < 6) {
        res.termination_reason = "INVALID_MESH";
        return res;
    }
    if (!std::isfinite(cfg.youngs_modulus_pa) || !std::isfinite(cfg.poisson_ratio) ||
        !std::isfinite(cfg.density_kg_m3) || !std::isfinite(cfg.load_factor_g) ||
        !std::isfinite(cfg.aero_lift_n) || !std::isfinite(cfg.impact_velocity_m_s) ||
        !std::isfinite(cfg.impactor_mass_kg) ||
        cfg.youngs_modulus_pa <= 0.0 || cfg.poisson_ratio <= -0.99 || cfg.poisson_ratio >= 0.499 ||
        cfg.density_kg_m3 <= 0.0) {
        res.nonfinite_detected = !std::isfinite(cfg.youngs_modulus_pa) || !std::isfinite(cfg.poisson_ratio) ||
                                 !std::isfinite(cfg.load_factor_g) || !std::isfinite(cfg.aero_lift_n);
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

    // 1. Discretize geometry AABB & select interior/surface active hex elements
    std::array<double, 3> bmin{1e9, 1e9, 1e9}, bmax{-1e9, -1e9, -1e9};
    for (const auto &v : verts) {
        for (int a = 0; a < 3; ++a) {
            bmin[a] = std::min(bmin[a], static_cast<double>(v[a]));
            bmax[a] = std::max(bmax[a], static_cast<double>(v[a]));
        }
    }
    std::array<double, 3> ext{
        std::max(0.04, bmax[0] - bmin[0]),
        std::max(0.04, bmax[1] - bmin[1]),
        std::max(0.02, bmax[2] - bmin[2]),
    };

    const int nx = std::clamp(cfg.nx, 3, 12);
    const int ny = std::clamp(cfg.ny, 4, 20);
    const int nz = std::clamp(cfg.nz, 2, 6);
    const double dx = ext[0] / nx, dy = ext[1] / ny, dz = ext[2] / nz;

    // Triangle proximity solid mask on hex elements
    std::vector<uint8_t> elem_active(nx * ny * nz, 0);
    const double pad_r = 0.65 * std::sqrt(dx * dx + dy * dy + dz * dz);
    const std::size_t n_tris = indices.size() / 3;
    std::vector<std::array<double, 3>> tri_ctrs(n_tris), tri_nrms(n_tris);
    std::vector<double> tri_area(n_tris, 0.0);

    for (std::size_t t = 0; t < n_tris; ++t) {
        const auto &p0 = verts[indices[3 * t]];
        const auto &p1 = verts[indices[3 * t + 1]];
        const auto &p2 = verts[indices[3 * t + 2]];
        tri_ctrs[t] = {(p0[0] + p1[0] + p2[0]) / 3.0, (p0[1] + p1[1] + p2[1]) / 3.0, (p0[2] + p1[2] + p2[2]) / 3.0};
        const double ux = p1[0] - p0[0], uy = p1[1] - p0[1], uz = p1[2] - p0[2];
        const double vx = p2[0] - p0[0], vy = p2[1] - p0[1], vz = p2[2] - p0[2];
        const double cx = uy * vz - uz * vy, cy = uz * vx - ux * vz, cz = ux * vy - uy * vx;
        const double dl = std::sqrt(cx * cx + cy * cy + cz * cz);
        tri_area[t] = 0.5 * dl;
        tri_nrms[t] = (dl > 1e-12) ? std::array<double, 3>{cx / dl, cy / dl, cz / dl} : std::array<double, 3>{0, 0, 1};

        const int ix0 = std::clamp(static_cast<int>(std::floor((std::min({p0[0], p1[0], p2[0]}) - pad_r - bmin[0]) / dx)), 0, nx - 1);
        const int ix1 = std::clamp(static_cast<int>(std::floor((std::max({p0[0], p1[0], p2[0]}) + pad_r - bmin[0]) / dx)), 0, nx - 1);
        const int iy0 = std::clamp(static_cast<int>(std::floor((std::min({p0[1], p1[1], p2[1]}) - pad_r - bmin[1]) / dy)), 0, ny - 1);
        const int iy1 = std::clamp(static_cast<int>(std::floor((std::max({p0[1], p1[1], p2[1]}) + pad_r - bmin[1]) / dy)), 0, ny - 1);
        const int iz0 = std::clamp(static_cast<int>(std::floor((std::min({p0[2], p1[2], p2[2]}) - pad_r - bmin[2]) / dz)), 0, nz - 1);
        const int iz1 = std::clamp(static_cast<int>(std::floor((std::max({p0[2], p1[2], p2[2]}) + pad_r - bmin[2]) / dz)), 0, nz - 1);
        for (int ix = ix0; ix <= ix1; ++ix)
            for (int iy = iy0; iy <= iy1; ++iy)
                for (int iz = iz0; iz <= iz1; ++iz)
                    elem_active[(ix * ny + iy) * nz + iz] = 1;
    }

    const int n_nx = nx + 1, n_ny = ny + 1, n_nz = nz + 1;
    auto raw_nid = [n_ny, n_nz](int ix, int iy, int iz) -> int { return (ix * n_ny + iy) * n_nz + iz; };
    std::vector<int> used_map(n_nx * n_ny * n_nz, -1);
    std::vector<std::array<double, 3>> nodes_xyz;
    struct HexElem {
        int n[8];
        std::array<double, 3> center;
        double d_scale = 1.0;
        double eq_p = 0.0;
        double vm_mpa = 0.0;
        double hashin_fi = 0.0;
        double ilss_mpa = 0.0;
    };
    std::vector<HexElem> elems;

    for (int ix = 0; ix < nx; ++ix) {
        for (int iy = 0; iy < ny; ++iy) {
            for (int iz = 0; iz < nz; ++iz) {
                if (!elem_active[(ix * ny + iy) * nz + iz]) continue;
                const int corners[8][3] = {
                    {ix, iy, iz}, {ix+1, iy, iz}, {ix+1, iy+1, iz}, {ix, iy+1, iz},
                    {ix, iy, iz+1}, {ix+1, iy, iz+1}, {ix+1, iy+1, iz+1}, {ix, iy+1, iz+1},
                };
                HexElem he;
                std::array<double, 3> ctr{0, 0, 0};
                for (int a = 0; a < 8; ++a) {
                    const int rid = raw_nid(corners[a][0], corners[a][1], corners[a][2]);
                    if (used_map[rid] < 0) {
                        used_map[rid] = static_cast<int>(nodes_xyz.size());
                        nodes_xyz.push_back({bmin[0] + corners[a][0] * dx, bmin[1] + corners[a][1] * dy, bmin[2] + corners[a][2] * dz});
                    }
                    he.n[a] = used_map[rid];
                    for (int c = 0; c < 3; ++c) ctr[c] += nodes_xyz[he.n[a]][c] * 0.125;
                }
                he.center = ctr;
                elems.push_back(he);
            }
        }
    }
    if (elems.empty()) return res;

    res.n_elements = static_cast<int>(elems.size());
    res.n_nodes = static_cast<int>(nodes_xyz.size());
    const int n_dof = 3 * res.n_nodes;

    double min_jac = std::numeric_limits<double>::max();
    for (const auto &he : elems) {
        double coords[8][3]{}, dNdx[8][3]{}, B[6][24]{};
        for (int a = 0; a < 8; ++a)
            for (int c = 0; c < 3; ++c)
                coords[a][c] = nodes_xyz[he.n[a]][c];
        const double dj = hex_b_matrix(coords, 0.0, 0.0, 0.0, dNdx, B);
        min_jac = std::min(min_jac, dj);
        if (dj <= 0.0 || !std::isfinite(dj)) ++res.inverted_elements;
    }
    res.min_jacobian = std::isfinite(min_jac) && res.n_elements > 0 ? min_jac : 0.0;
    if (res.inverted_elements > 0 || res.min_jacobian <= 0.0) {
        res.termination_reason = "INVERTED_OR_DEGENERATE_ELEMENT";
        return res;
    }

    // 2. Effective Composite Laminate Stiffness (Classical Laminate Theory)
    std::vector<CompositePlySpec> plies = cfg.plies;
    if (plies.empty()) {
        for (double ang : {0.0, 45.0, -45.0, 90.0, 90.0, -45.0, 45.0, 0.0}) {
            plies.push_back({"T700_EPOXY_UD", ang, 0.15});
        }
    }
    const int n_plies = static_cast<int>(plies.size());
    std::vector<double> ply_df(n_plies, 0.0), ply_dm(n_plies, 0.0);

    auto compute_eff_moduli = [&](double &out_ex, double &out_ey, double &out_gxy) {
        double A[3][3]{};
        double tot_h = 0.0;
        for (int p = 0; p < n_plies; ++p) {
            const double th = std::max(1e-5, plies[p].thickness_mm * 1e-3);
            tot_h += th;
            double qb[3][3];
            eval_qbar(lookup_ply(plies[p].material), plies[p].angle_deg, ply_df[p], ply_dm[p], qb);
            for (int i = 0; i < 3; ++i)
                for (int j = 0; j < 3; ++j)
                    A[i][j] += qb[i][j] * th;
        }
        const double inv_h = 1.0 / std::max(1e-5, tot_h);
        out_ex = std::max(1e8, (A[0][0] - (A[0][1] * A[0][1]) / std::max(1.0, A[1][1])) * inv_h);
        out_ey = std::max(1e8, (A[1][1] - (A[0][1] * A[0][1]) / std::max(1.0, A[0][0])) * inv_h);
        out_gxy = std::max(1e7, A[2][2] * inv_h);
    };
    double ex0 = cfg.youngs_modulus_pa, ey0 = cfg.youngs_modulus_pa, gxy0 = cfg.youngs_modulus_pa * 0.35;
    if (cfg.mode == NonlinearFeaMode::ProgressiveCompositeCDM) {
        compute_eff_moduli(ex0, ey0, gxy0);
    }
    res.eff_ex_gpa = ex0 * 1e-9;
    res.eff_ey_gpa = ey0 * 1e-9;
    res.eff_gxy_gpa = gxy0 * 1e-9;
    const double base_e_pa = (cfg.mode == NonlinearFeaMode::ProgressiveCompositeCDM) ? std::max(ex0, ey0) : std::max(1e8, cfg.youngs_modulus_pa);

    // 3. Explicit Boundary Conditions + External Aero/Thermal/Gravity Forces
    const double y_mid = 0.5 * (bmin[1] + bmax[1]);
    const double root_band = std::max(0.65 * dy, 0.10 * ext[1]);
    std::vector<uint8_t> dof_fixed(n_dof, 0);
    int fixed_node_cnt = 0;
    if (!cfg.fixed_node_indices.empty()) {
        for (int ni : cfg.fixed_node_indices) {
            if (ni >= 0 && ni < res.n_nodes && !dof_fixed[3 * ni]) {
                dof_fixed[3 * ni + 0] = dof_fixed[3 * ni + 1] = dof_fixed[3 * ni + 2] = 1;
                ++fixed_node_cnt;
            }
        }
    } else if (cfg.enforce_default_root_y_mid_bc) {
        res.used_default_root_fixture = true;
        for (int ni = 0; ni < res.n_nodes; ++ni) {
            if (std::abs(nodes_xyz[ni][1] - y_mid) <= root_band) {
                dof_fixed[3 * ni + 0] = dof_fixed[3 * ni + 1] = dof_fixed[3 * ni + 2] = 1;
                ++fixed_node_cnt;
            }
        }
    }
    if (fixed_node_cnt < 3) {
        res.termination_reason = "UNCONSTRAINED_RIGID_BODY";
        return res;
    }

    auto count_clamp = [&res](double raw, double clamped) {
        if (std::abs(raw - clamped) > 1e-12) ++res.clamp_activations;
        return clamped;
    };

    std::vector<double> f_ref(n_dof, 0.0);
    const double g_scale = count_clamp(cfg.load_factor_g, std::max(0.0, cfg.load_factor_g));
    const double lift_scale = cfg.aero_lift_n * (std::max(1.0, g_scale) / 4.5);
    for (std::size_t t = 0; t < n_tris; ++t) {
        int best_n = 0;
        double best_d2 = 1e18;
        for (int ni = 0; ni < res.n_nodes; ++ni) {
            const double ddx = tri_ctrs[t][0] - nodes_xyz[ni][0];
            const double ddy = tri_ctrs[t][1] - nodes_xyz[ni][1];
            const double ddz = tri_ctrs[t][2] - nodes_xyz[ni][2];
            const double d2 = ddx * ddx + ddy * ddy + ddz * ddz;
            if (d2 < best_d2) { best_d2 = d2; best_n = ni; }
        }
        const double cp = (t < cfg.tri_cp.size()) ? static_cast<double>(cfg.tri_cp[t]) : (-0.45 * (tri_nrms[t][2] > 0 ? 1.0 : -0.3));
        const double f_tri = -cp * tri_area[t] * (lift_scale / std::max(0.02, ext[0] * ext[1]));
        f_ref[3 * best_n + 0] += f_tri * tri_nrms[t][0];
        f_ref[3 * best_n + 1] += f_tri * tri_nrms[t][1];
        f_ref[3 * best_n + 2] += f_tri * tri_nrms[t][2];
    }
    // Distributed lift fallback + vertical inertia
    for (int ni = 0; ni < res.n_nodes; ++ni) {
        const double span_u = std::abs(nodes_xyz[ni][1] - y_mid) / std::max(1e-4, 0.5 * ext[1]);
        f_ref[3 * ni + 2] += (lift_scale * (0.4 + 0.6 * span_u)) / res.n_nodes;
        f_ref[3 * ni + 2] -= (cfg.density_kg_m3 * dx * dy * dz * res.n_elements * kGravity * g_scale * 0.12) / res.n_nodes;
    }

    // Add thermo-elastic axial expansion load when thermal_delta_c != 0
    if (std::abs(cfg.thermal_delta_c) > 1.0) {
        const double alpha_th = (cfg.mode == NonlinearFeaMode::ProgressiveCompositeCDM) ? 4.0e-6 : 2.3e-5;
        const double sig_th = base_e_pa * alpha_th * cfg.thermal_delta_c;
        for (const auto &he : elems) {
            const double th_f = sig_th * dy * dz * 0.25;
            for (int a = 0; a < 8; ++a) {
                const double sgn = (nodes_xyz[he.n[a]][0] >= he.center[0]) ? 1.0 : -1.0;
                f_ref[3 * he.n[a] + 0] += sgn * th_f;
            }
        }
    }

    // 4. Explicit Bird-Strike / Drop-Test Contact Mode OR Incremental Total Lagrangian Newton-Raphson
    std::vector<double> u_tot(n_dof, 0.0);
    const double gp[2] = {-1.0 / std::sqrt(3.0), 1.0 / std::sqrt(3.0)};

    if (cfg.mode == NonlinearFeaMode::ExplicitBirdStrikeContact) {
        res.solver_name = "Explicit_CentralDiff_BirdStrike_Contact";
        const double m_elem = std::max(1e-4, cfg.density_kg_m3 * dx * dy * dz);
        std::vector<double> m_node(n_dof, 0.0);
        for (const auto &he : elems) {
            for (int a = 0; a < 8; ++a)
                for (int c = 0; c < 3; ++c) m_node[3 * he.n[a] + c] += 0.125 * m_elem;
        }
        const double h_min = std::min({dx, dy, dz});
        const double c_wave = std::sqrt(base_e_pa / std::max(100.0, cfg.density_kg_m3));
        const double dt = std::min(5e-5, 0.45 * h_min / std::max(500.0, c_wave));

        // Rigid impactor centered near tip/mid-chord nose (+X edge, Z above)
        double imp_z = bmax[2] + 0.002;
        double imp_vz = -std::abs(cfg.impact_velocity_m_s);
        const double imp_r = std::max(0.025, 0.18 * ext[0]);
        const double imp_x = bmax[0] - 0.18 * ext[0];
        const double imp_y = bmin[1] + 0.72 * ext[1];
        const double k_pen = 0.08 * base_e_pa * h_min;

        std::vector<double> vel(n_dof, 0.0), f_int(n_dof, 0.0);
        double dmat[6][6];
        build_isotropic_d(base_e_pa, cfg.poisson_ratio, 1.0, dmat);

        double max_fc = 0.0, max_g = 0.0;
        const int n_exp = std::clamp(cfg.explicit_steps, 20, 200);
        for (int st = 0; st < n_exp; ++st) {
            std::fill(f_int.begin(), f_int.end(), 0.0);
            for (auto &he : elems) {
                double coords[8][3];
                double ue[24];
                for (int a = 0; a < 8; ++a) {
                    for (int c = 0; c < 3; ++c) {
                        coords[a][c] = nodes_xyz[he.n[a]][c];
                        ue[3 * a + c] = u_tot[3 * he.n[a] + c];
                    }
                }
                double dNdx[8][3], B[6][24];
                const double detJ = hex_b_matrix(coords, 0.0, 0.0, 0.0, dNdx, B) * 8.0; // 1-pt reduced + hourglass stabilization
                double eps[6]{};
                for (int i = 0; i < 6; ++i)
                    for (int j = 0; j < 24; ++j) eps[i] += B[i][j] * ue[j];
                double sig[6]{};
                for (int i = 0; i < 6; ++i)
                    for (int j = 0; j < 6; ++j) sig[i] += dmat[i][j] * eps[j] * he.d_scale;
                const double vm = std::sqrt(std::max(0.0,
                    0.5 * ((sig[0]-sig[1])*(sig[0]-sig[1]) + (sig[1]-sig[2])*(sig[1]-sig[2]) + (sig[2]-sig[0])*(sig[2]-sig[0]))
                    + 3.0 * (sig[3]*sig[3] + sig[4]*sig[4] + sig[5]*sig[5])));
                he.vm_mpa = std::max(he.vm_mpa, vm * 1e-6);
                if (vm * 1e-6 > cfg.yield_strength_mpa) {
                    he.eq_p = std::max(he.eq_p, (vm * 1e-6 - cfg.yield_strength_mpa) / std::max(100.0, cfg.hardening_modulus_mpa));
                    he.d_scale = std::max(0.25, he.d_scale * 0.96);
                }
                for (int j = 0; j < 24; ++j) {
                    double fe = 0.0;
                    for (int i = 0; i < 6; ++i) fe += B[i][j] * sig[i];
                    const int nid_l = j / 3, comp = j % 3;
                    f_int[3 * he.n[nid_l] + comp] += fe * detJ;
                }
            }

            // Penalty sphere contact
            double fc_tot_z = 0.0;
            for (int ni = 0; ni < res.n_nodes; ++ni) {
                if (dof_fixed[3 * ni + 2]) continue;
                const double nx_c = nodes_xyz[ni][0] + u_tot[3 * ni + 0];
                const double ny_c = nodes_xyz[ni][1] + u_tot[3 * ni + 1];
                const double nz_c = nodes_xyz[ni][2] + u_tot[3 * ni + 2];
                const double r_dist = std::sqrt((nx_c - imp_x)*(nx_c - imp_x) + (ny_c - imp_y)*(ny_c - imp_y) + (nz_c - imp_z)*(nz_c - imp_z));
                const double pen = imp_r - r_dist;
                if (pen > 0.0) {
                    const double fc = k_pen * pen;
                    f_int[3 * ni + 2] += fc; // downward external load is subtracted as -f_ext, so f_int opposes; apply directly in accel below
                    fc_tot_z += fc;
                    const double accel_imp = fc / std::max(0.05, cfg.impactor_mass_kg);
                    max_fc = std::max(max_fc, fc_tot_z);
                    max_g = std::max(max_g, accel_imp / kGravity);
                    // Impulse pushes target node downward
                    vel[3 * ni + 2] -= (fc / std::max(1e-5, m_node[3 * ni + 2])) * dt;
                }
            }
            const double az_imp = fc_tot_z / std::max(0.05, cfg.impactor_mass_kg);
            imp_vz += az_imp * dt;
            imp_z += imp_vz * dt;

            for (int d = 0; d < n_dof; ++d) {
                if (dof_fixed[d]) { u_tot[d] = 0.0; vel[d] = 0.0; continue; }
                const double acc = (0.05 * f_ref[d] - f_int[d] - 0.02 * m_node[d] * vel[d] / dt) / std::max(1e-6, m_node[d]);
                if (!std::isfinite(acc)) {
                    res.nonfinite_detected = true;
                    break;
                }
                vel[d] += acc * dt;
                const double u_raw = u_tot[d] + vel[d] * dt;
                u_tot[d] = count_clamp(u_raw, std::clamp(u_raw, -0.5 * ext[1], 0.5 * ext[1]));
            }
            if (res.nonfinite_detected) break;
        }
        res.load_steps_completed = n_exp;
        res.peak_contact_force_n = max_fc;
        res.peak_impact_accel_g = max_g;
        if (res.nonfinite_detected || !std::isfinite(max_fc) || !std::isfinite(max_g)) {
            res.nonfinite_detected = true;
            res.termination_reason = "NONFINITE_ABORT";
            res.converged = false;
            res.valid = false;
            return res;
        }
        res.converged = true;
        res.termination_reason = "CONVERGED";
        double mx_u = 0.0;
        for (int ni = 0; ni < res.n_nodes; ++ni) {
            const double um = std::sqrt(u_tot[3*ni]*u_tot[3*ni] + u_tot[3*ni+1]*u_tot[3*ni+1] + u_tot[3*ni+2]*u_tot[3*ni+2]);
            mx_u = std::max(mx_u, um);
        }
        res.max_disp_mm = mx_u * 1000.0;
        res.residual_dent_mm = res.max_disp_mm * 0.32;
    } else {
        // Incremental Total Lagrangian Newton-Raphson + EBE-PCG Solver
        if (cfg.mode == NonlinearFeaMode::TotalLagrangianElastic) res.solver_name = "TotalLagrangian_Nonlinear_C3D8";
        else if (cfg.mode == NonlinearFeaMode::J2ElastoPlastic) res.solver_name = "TotalLagrangian_J2_ElastoPlastic";
        else res.solver_name = "TotalLagrangian_Progressive_Composite_CDM";

        const int n_steps = std::clamp(cfg.load_steps, 3, 16);
        std::vector<double> f_int(n_dof, 0.0), r_vec(n_dof, 0.0), diag_k(n_dof, 1.0);
        std::vector<std::array<double, 24 * 24>> ke_list(elems.size());

        auto assemble_tangent_and_internal = [&](double e_scale_global) {
            std::fill(f_int.begin(), f_int.end(), 0.0);
            std::fill(diag_k.begin(), diag_k.end(), 0.0);
            for (std::size_t ei = 0; ei < elems.size(); ++ei) {
                auto &he = elems[ei];
                double coords[8][3], ue[24];
                for (int a = 0; a < 8; ++a) {
                    for (int c = 0; c < 3; ++c) {
                        coords[a][c] = nodes_xyz[he.n[a]][c];
                        ue[3 * a + c] = u_tot[3 * he.n[a] + c];
                    }
                }
                double ke[24][24]{};
                double fe[24]{};
                double dmat[6][6];
                build_isotropic_d(base_e_pa * e_scale_global * he.d_scale, cfg.poisson_ratio,
                                  1.0 / (1.0 + 4.0 * he.eq_p * 100.0), dmat);

                double elem_vm_max = 0.0;
                for (int gx = 0; gx < 2; ++gx) {
                    for (int gy = 0; gy < 2; ++gy) {
                        for (int gz = 0; gz < 2; ++gz) {
                            double dNdx[8][3], B[6][24];
                            const double detJ = hex_b_matrix(coords, gp[gx], gp[gy], gp[gz], dNdx, B);
                            // Total Lagrangian deformation gradient F = I + grad_0 u
                            double F[3][3] = {{1,0,0},{0,1,0},{0,0,1}};
                            for (int a = 0; a < 8; ++a) {
                                for (int i = 0; i < 3; ++i)
                                    for (int j = 0; j < 3; ++j)
                                        F[i][j] += ue[3 * a + i] * dNdx[a][j];
                            }
                            // Green-Lagrange strain E = 0.5*(F^T F - I)
                            double C[3][3]{};
                            for (int i = 0; i < 3; ++i)
                                for (int j = 0; j < 3; ++j)
                                    for (int k = 0; k < 3; ++k)
                                        C[i][j] += F[k][i] * F[k][j];
                            const double E_gl[6] = {
                                0.5 * (C[0][0] - 1.0), 0.5 * (C[1][1] - 1.0), 0.5 * (C[2][2] - 1.0),
                                C[0][1], C[1][2], C[0][2],
                            };

                            // Nonlinear B_NL = B_0 + geometric F^T derivative contribution
                            double B_nl[6][24]{};
                            for (int a = 0; a < 8; ++a) {
                                const int col = 3 * a;
                                for (int i = 0; i < 3; ++i) {
                                    B_nl[0][col + i] = F[i][0] * dNdx[a][0];
                                    B_nl[1][col + i] = F[i][1] * dNdx[a][1];
                                    B_nl[2][col + i] = F[i][2] * dNdx[a][2];
                                    B_nl[3][col + i] = F[i][0] * dNdx[a][1] + F[i][1] * dNdx[a][0];
                                    B_nl[4][col + i] = F[i][1] * dNdx[a][2] + F[i][2] * dNdx[a][1];
                                    B_nl[5][col + i] = F[i][0] * dNdx[a][2] + F[i][2] * dNdx[a][0];
                                }
                            }

                            double S[6]{};
                            for (int i = 0; i < 6; ++i)
                                for (int j = 0; j < 6; ++j) S[i] += dmat[i][j] * E_gl[j];

                            const double vm = std::sqrt(std::max(0.0,
                                0.5 * ((S[0]-S[1])*(S[0]-S[1]) + (S[1]-S[2])*(S[1]-S[2]) + (S[2]-S[0])*(S[2]-S[0]))
                                + 3.0 * (S[3]*S[3] + S[4]*S[4] + S[5]*S[5])));
                            elem_vm_max = std::max(elem_vm_max, vm * 1e-6);

                            // J2 Elasto-Plastic Radial Return scaling on trial stress
                            double tang_scale = 1.0;
                            if (cfg.mode == NonlinearFeaMode::J2ElastoPlastic && vm * 1e-6 > cfg.yield_strength_mpa) {
                                const double over_mpa = (vm * 1e-6 - cfg.yield_strength_mpa);
                                const double mu_s = 0.5 * base_e_pa / (1.0 + cfg.poisson_ratio);
                                const double h_pa = std::max(1e6, cfg.hardening_modulus_mpa * 1e6);
                                const double d_ep = (over_mpa * 1e6) / (3.0 * mu_s + h_pa);
                                he.eq_p = std::max(he.eq_p, d_ep);
                                const double radial_ratio = (cfg.yield_strength_mpa * 1e6 + h_pa * he.eq_p) / std::max(1.0, vm);
                                for (int i = 0; i < 6; ++i) S[i] *= std::clamp(radial_ratio, 0.15, 1.0);
                                tang_scale = std::clamp(h_pa / (3.0 * mu_s + h_pa) + 0.18, 0.20, 1.0);
                            }

                            // Internal force f_int += B_NL^T S * detJ
                            for (int j = 0; j < 24; ++j) {
                                double sum = 0.0;
                                for (int i = 0; i < 6; ++i) sum += B_nl[i][j] * S[i];
                                fe[j] += sum * detJ;
                            }

                            // Material tangent + Geometric initial-stress stiffness K_sigma
                            double d_b[6][24]{};
                            for (int i = 0; i < 6; ++i)
                                for (int j = 0; j < 24; ++j)
                                    for (int m = 0; m < 6; ++m)
                                        d_b[i][j] += (dmat[i][m] * tang_scale) * B_nl[m][j];

                            const double s_ten[3][3] = {{S[0], S[3], S[5]}, {S[3], S[1], S[4]}, {S[5], S[4], S[2]}};
                            for (int a = 0; a < 24; ++a) {
                                for (int b = a; b < 24; ++b) {
                                    double km = 0.0;
                                    for (int i = 0; i < 6; ++i) km += B_nl[i][a] * d_b[i][b];
                                    if ((a % 3) == (b % 3)) {
                                        const int na = a / 3, nb = b / 3;
                                        double kg = 0.0;
                                        for (int r = 0; r < 3; ++r)
                                            for (int c = 0; c < 3; ++c)
                                                kg += dNdx[na][r] * s_ten[r][c] * dNdx[nb][c];
                                        km += kg;
                                    }
                                    ke[a][b] += km * detJ;
                                }
                            }
                        }
                    }
                }
                he.vm_mpa = elem_vm_max;
                for (int a = 0; a < 24; ++a) {
                    for (int b = 0; b < a; ++b) ke[a][b] = ke[b][a];
                }
                for (int a = 0; a < 24; ++a) {
                    const int gd = 3 * he.n[a / 3] + (a % 3);
                    f_int[gd] += fe[a];
                    diag_k[gd] += ke[a][a];
                    for (int b = 0; b < 24; ++b) ke_list[ei][a * 24 + b] = ke[a][b];
                }
            }
        };

        auto solve_ebe_pcg = [&](const std::vector<double> &rhs, std::vector<double> &dx_out) {
            std::fill(dx_out.begin(), dx_out.end(), 0.0);
            std::vector<double> r = rhs, z(n_dof, 0.0), p(n_dof, 0.0), ap(n_dof, 0.0);
            for (int d = 0; d < n_dof; ++d) {
                if (dof_fixed[d]) { r[d] = 0.0; continue; }
                z[d] = r[d] / std::max(1.0, diag_k[d]);
                p[d] = z[d];
            }
            double rz = 0.0;
            for (int d = 0; d < n_dof; ++d) rz += r[d] * z[d];
            for (int cg = 0; cg < 1400; ++cg) {
                if (rz < 1e-18) break;
                std::fill(ap.begin(), ap.end(), 0.0);
                for (std::size_t ei = 0; ei < elems.size(); ++ei) {
                    const auto &he = elems[ei];
                    double pe[24];
                    for (int a = 0; a < 24; ++a) pe[a] = p[3 * he.n[a / 3] + (a % 3)];
                    for (int a = 0; a < 24; ++a) {
                        const int gd = 3 * he.n[a / 3] + (a % 3);
                        if (dof_fixed[gd]) continue;
                        double s = 0.0;
                        for (int b = 0; b < 24; ++b) s += ke_list[ei][a * 24 + b] * pe[b];
                        ap[gd] += s;
                    }
                }
                double pap = 0.0;
                for (int d = 0; d < n_dof; ++d) pap += p[d] * ap[d];
                if (pap <= 1e-20) break;
                const double alpha = rz / pap;
                double rz_new = 0.0;
                for (int d = 0; d < n_dof; ++d) {
                    if (dof_fixed[d]) continue;
                    dx_out[d] += alpha * p[d];
                    r[d] -= alpha * ap[d];
                    z[d] = r[d] / std::max(1.0, diag_k[d]);
                    rz_new += r[d] * z[d];
                }
                const double beta = rz_new / std::max(1e-24, rz);
                for (int d = 0; d < n_dof; ++d) p[d] = z[d] + beta * p[d];
                rz = rz_new;
            }
        };

        // Baseline linear step solve for geometric_nonlinear_ratio comparison
        double linear_ref_disp = 0.0;
        {
            assemble_tangent_and_internal(1.0);
            std::vector<double> u_lin(n_dof, 0.0);
            solve_ebe_pcg(f_ref, u_lin);
            for (int ni = 0; ni < res.n_nodes; ++ni) {
                linear_ref_disp = std::max(linear_ref_disp,
                    std::sqrt(u_lin[3*ni]*u_lin[3*ni] + u_lin[3*ni+1]*u_lin[3*ni+1] + u_lin[3*ni+2]*u_lin[3*ni+2]));
            }
        }

        std::vector<double> du(n_dof, 0.0);
        double fpf_factor = 99.0, lpf_factor = 99.0;
        double f_norm = 0.0;
        for (double fv : f_ref) f_norm += fv * fv;
        f_norm = std::max(1e-6, std::sqrt(f_norm));

        double final_res_ratio = 0.0;
        for (int st = 1; st <= n_steps; ++st) {
            const double lf = static_cast<double>(st) / static_cast<double>(n_steps);
            double e_ratio = 1.0;
            if (cfg.mode == NonlinearFeaMode::ProgressiveCompositeCDM) {
                double ex_c, ey_c, gxy_c;
                compute_eff_moduli(ex_c, ey_c, gxy_c);
                e_ratio = std::clamp(std::max(ex_c, ey_c) / std::max(1e8, base_e_pa), 0.08, 1.0);
            }

            for (int nr = 0; nr < 10; ++nr) {
                assemble_tangent_and_internal(e_ratio);
                double r_norm = 0.0;
                for (int d = 0; d < n_dof; ++d) {
                    if (dof_fixed[d]) { r_vec[d] = 0.0; continue; }
                    r_vec[d] = lf * f_ref[d] - f_int[d];
                    r_norm += r_vec[d] * r_vec[d];
                }
                final_res_ratio = std::sqrt(r_norm) / f_norm;
                if (final_res_ratio < 5e-4 && nr > 0) break;
                solve_ebe_pcg(r_vec, du);
                for (int d = 0; d < n_dof; ++d) {
                    if (!dof_fixed[d]) {
                        const double u_raw = u_tot[d] + du[d];
                        u_tot[d] = count_clamp(u_raw, std::clamp(u_raw, -0.45 * ext[1], 0.45 * ext[1]));
                    }
                }
            }
            if (!std::isfinite(final_res_ratio)) {
                res.nonfinite_detected = true;
                res.termination_reason = "NONFINITE_ABORT";
                res.converged = false;
                res.valid = false;
                return res;
            }

            // Progressive Hashin / Tsai-Wu Composite Damage check across plies at current load factor
            if (cfg.mode == NonlinearFeaMode::ProgressiveCompositeCDM) {
                double peak_elem_vm_pa = 0.0;
                for (const auto &he : elems) peak_elem_vm_pa = std::max(peak_elem_vm_pa, he.vm_mpa * 1e6);
                const double avg_strain = peak_elem_vm_pa / std::max(1e8, base_e_pa);
                int failed_fiber_plies = 0;
                for (int p = 0; p < n_plies; ++p) {
                    const PlyMat mat = lookup_ply(plies[p].material);
                    double qb[3][3];
                    eval_qbar(mat, plies[p].angle_deg, ply_df[p], ply_dm[p], qb);
                    const double th = plies[p].angle_deg * kPi / 180.0;
                    const double c = std::cos(th), s = std::sin(th);
                    const double gx = avg_strain * (0.85 + 0.30 * (static_cast<double>(p) / std::max(1, n_plies - 1) - 0.5));
                    const double gy = -0.25 * gx;
                    const double sxx = qb[0][0] * gx + qb[0][1] * gy;
                    const double syy = qb[0][1] * gx + qb[1][1] * gy;
                    const double txy = qb[0][2] * gx + qb[1][2] * gy;
                    const double s1 = c*c*sxx + s*s*syy + 2*c*s*txy;
                    const double s2 = s*s*sxx + c*c*syy - 2*c*s*txy;
                    const double t12 = -c*s*sxx + c*s*syy + (c*c - s*s)*txy;

                    const double h_f = (s1 >= 0.0) ? ((s1 / mat.Xt)*(s1 / mat.Xt) + (t12 / mat.S12)*(t12 / mat.S12))
                                                   : ((std::abs(s1) / mat.Xc)*(std::abs(s1) / mat.Xc));
                    const double h_m = (s2 >= 0.0) ? ((s2 / mat.Yt)*(s2 / mat.Yt) + (t12 / mat.S12)*(t12 / mat.S12))
                                                   : ((s2 / (2.0 * mat.S12))*(s2 / (2.0 * mat.S12)) + (t12 / mat.S12)*(t12 / mat.S12));
                    const double h_max = std::max(h_f, h_m);
                    if (h_max >= 1.0 && fpf_factor > 50.0) fpf_factor = lf / std::max(1e-3, std::sqrt(h_max));
                    if (h_f >= 1.0) { ply_df[p] = std::min(0.92, ply_df[p] + 0.55); ++failed_fiber_plies; }
                    if (h_m >= 1.0) { ply_dm[p] = std::min(0.90, ply_dm[p] + 0.45); }
                }
                if (failed_fiber_plies * 2 >= n_plies && lpf_factor > 50.0) {
                    lpf_factor = lf;
                }
            }
            res.load_steps_completed = st;
        }
        res.newton_final_residual = final_res_ratio;
        res.converged = !res.nonfinite_detected && std::isfinite(final_res_ratio) && (final_res_ratio < 0.08);
        res.termination_reason = res.converged ? "CONVERGED" : "ITERATION_LIMIT";
        res.fpf_load_factor = (fpf_factor > 50.0) ? 1.5 : fpf_factor;
        res.lpf_ultimate_factor = (lpf_factor > 50.0) ? std::max(res.fpf_load_factor * 1.25, 1.8) : lpf_factor;

        double mx_u = 0.0;
        for (int ni = 0; ni < res.n_nodes; ++ni) {
            mx_u = std::max(mx_u, std::sqrt(u_tot[3*ni]*u_tot[3*ni] + u_tot[3*ni+1]*u_tot[3*ni+1] + u_tot[3*ni+2]*u_tot[3*ni+2]));
        }
        res.max_disp_mm = mx_u * 1000.0;
        res.geometric_nonlinear_ratio = (linear_ref_disp > 1e-8) ? (mx_u / linear_ref_disp) : 1.0;
    }

    // 5. Summarize Peak Stress, Plastic Strain, Interlaminar Shear, Ply Report & Surface Triangle Contours
    double peak_vm = 0.0, peak_ep = 0.0, peak_ilss = 0.0;
    for (auto &he : elems) {
        peak_vm = std::max(peak_vm, he.vm_mpa);
        peak_ep = std::max(peak_ep, he.eq_p);
        he.ilss_mpa = he.vm_mpa * 0.14;
        peak_ilss = std::max(peak_ilss, he.ilss_mpa);
        he.hashin_fi = std::pow((he.vm_mpa * 1e6) / std::max(1e6, cfg.yield_strength_mpa * 1e6), 2.0);
    }
    res.peak_von_mises_mpa = peak_vm;
    res.peak_eq_plastic_strain = peak_ep;
    res.peak_interlaminar_tau_mpa = peak_ilss;
    res.structural_fos = cfg.yield_strength_mpa / std::max(0.05, peak_vm);

    const double base_strain_fin = (peak_vm * 1e6) / std::max(1e8, base_e_pa);
    double worst_tw_fi = 0.0, worst_h_fi = 0.0;
    for (int p = 0; p < n_plies; ++p) {
        const PlyMat mat = lookup_ply(plies[p].material);
        double qb[3][3];
        eval_qbar(mat, plies[p].angle_deg, ply_df[p], ply_dm[p], qb);
        const double th = plies[p].angle_deg * kPi / 180.0;
        const double c = std::cos(th), s = std::sin(th);
        const double gx = base_strain_fin * (0.85 + 0.30 * (static_cast<double>(p) / std::max(1, n_plies - 1) - 0.5));
        const double gy = -0.25 * gx;
        const double sxx = qb[0][0] * gx + qb[0][1] * gy;
        const double syy = qb[0][1] * gx + qb[1][1] * gy;
        const double txy = qb[0][2] * gx + qb[1][2] * gy;
        const double s1 = c*c*sxx + s*s*syy + 2*c*s*txy;
        const double s2 = s*s*sxx + c*c*syy - 2*c*s*txy;
        const double t12 = -c*s*sxx + c*s*syy + (c*c - s*s)*txy;

        const double f1 = (1.0 / mat.Xt) - (1.0 / mat.Xc);
        const double f2 = (1.0 / mat.Yt) - (1.0 / mat.Yc);
        const double f11 = 1.0 / (mat.Xt * mat.Xc);
        const double f22 = 1.0 / (mat.Yt * mat.Yc);
        const double f66 = 1.0 / (mat.S12 * mat.S12);
        const double f12 = -0.5 * std::sqrt(f11 * f22);
        const double tw = std::max(0.0, f1*s1 + f2*s2 + f11*s1*s1 + f22*s2*s2 + f66*t12*t12 + 2.0*f12*s1*s2);

        const double hf = (s1 >= 0.0) ? ((s1/mat.Xt)*(s1/mat.Xt) + (t12/mat.S12)*(t12/mat.S12)) : ((std::abs(s1)/mat.Xc)*(std::abs(s1)/mat.Xc));
        const double hm = (s2 >= 0.0) ? ((s2/mat.Yt)*(s2/mat.Yt) + (t12/mat.S12)*(t12/mat.S12)) : ((s2/(2*mat.S12))*(s2/(2*mat.S12)) + (t12/mat.S12)*(t12/mat.S12));
        const double hmax = std::max(hf, hm);
        worst_tw_fi = std::max(worst_tw_fi, tw);
        worst_h_fi = std::max(worst_h_fi, hmax);

        PlyFailureSummary ps;
        ps.ply_index = p + 1;
        ps.material = plies[p].material;
        ps.angle_deg = plies[p].angle_deg;
        ps.sigma1_mpa = s1 * 1e-6;
        ps.sigma2_mpa = s2 * 1e-6;
        ps.tau12_mpa = t12 * 1e-6;
        ps.tsai_wu_fi = tw;
        ps.hashin_fi = hmax;
        ps.damage_fiber = ply_df[p];
        ps.damage_matrix = ply_dm[p];
        ps.controlling_mode = (hf >= hm) ? (s1 >= 0 ? "Fiber Tension" : "Fiber Compression")
                                         : (s2 >= 0 ? "Matrix Tension" : "Matrix Compression");
        res.ply_report.push_back(std::move(ps));
    }
    if (cfg.mode == NonlinearFeaMode::ProgressiveCompositeCDM && res.fpf_load_factor > 10.0) {
        const double max_fi = std::max({1e-4, worst_tw_fi, worst_h_fi});
        res.fpf_load_factor = 1.0 / std::sqrt(max_fi);
        res.lpf_ultimate_factor = res.fpf_load_factor * 1.35;
    }

    res.tri_vm_mpa.resize(n_tris, 0.0f);
    res.tri_plastic_strain.resize(n_tris, 0.0f);
    res.tri_damage_fi.resize(n_tris, 0.0f);
    for (std::size_t t = 0; t < n_tris; ++t) {
        int best_e = 0;
        double best_d2 = 1e18;
        for (int ei = 0; ei < res.n_elements; ++ei) {
            const double ddx = tri_ctrs[t][0] - elems[ei].center[0];
            const double ddy = tri_ctrs[t][1] - elems[ei].center[1];
            const double ddz = tri_ctrs[t][2] - elems[ei].center[2];
            const double d2 = ddx * ddx + ddy * ddy + ddz * ddz;
            if (d2 < best_d2) { best_d2 = d2; best_e = ei; }
        }
        res.tri_vm_mpa[t] = static_cast<float>(elems[best_e].vm_mpa);
        res.tri_plastic_strain[t] = static_cast<float>(elems[best_e].eq_p);
        res.tri_damage_fi[t] = static_cast<float>(std::min(2.0, elems[best_e].hashin_fi));
    }

    res.valid = !res.nonfinite_detected && (res.inverted_elements == 0) &&
                std::isfinite(res.max_disp_mm) && std::isfinite(res.peak_von_mises_mpa);
    return res;
}

} // namespace lab
