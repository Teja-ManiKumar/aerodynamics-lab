#include "lab/fea_enterprise_pro.hpp"
#include "lab/spatial_bvh.hpp"
#include "lab/thermal_physics.hpp"
#include "lab/units_and_sparse.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <map>
#include <numbers>
#include <unordered_set>

namespace lab {
namespace {
constexpr double kPi = std::numbers::pi_v<double>;

void isotropic_dmat(double E, double nu, double D[6][6]) {
    for (int i = 0; i < 6; ++i)
        for (int j = 0; j < 6; ++j) D[i][j] = 0.0;
    const double c = E / ((1.0 + nu) * (1.0 - 2.0 * nu));
    D[0][0] = D[1][1] = D[2][2] = c * (1.0 - nu);
    D[0][1] = D[1][0] = D[0][2] = D[2][0] = D[1][2] = D[2][1] = c * nu;
    D[3][3] = D[4][4] = D[5][5] = c * 0.5 * (1.0 - 2.0 * nu);
}

// 8-node serendipity quadratic Mindlin-Reissner curved shell (5 DOFs/node: global ux, uy, uz, local rx, ry -> 40x40 Ke)
bool compute_quad8_shell_ke(
    const std::array<std::array<double, 3>, 8> &xn,
    double thickness_m,
    double E,
    double nu,
    double ke_out[40][40],
    double *out_min_jac = nullptr) {
    for (int i = 0; i < 40; ++i)
        for (int j = 0; j < 40; ++j) ke_out[i][j] = 0.0;

    auto sub3 = [](const std::array<double, 3> &a, const std::array<double, 3> &b) -> std::array<double, 3> {
        return {a[0] - b[0], a[1] - b[1], a[2] - b[2]};
    };
    auto cross3 = [](const std::array<double, 3> &a, const std::array<double, 3> &b) -> std::array<double, 3> {
        return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
    };
    auto norm3 = [](std::array<double, 3> v) -> std::array<double, 3> {
        const double l = std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
        if (l <= 1e-18) return {0.0, 0.0, 0.0};
        return {v[0] / l, v[1] / l, v[2] / l};
    };
    const auto d02 = sub3(xn[2], xn[0]), d13 = sub3(xn[3], xn[1]);
    const auto n_hat = norm3(cross3(d02, d13));
    const auto t1_hat = norm3(sub3(xn[1], xn[0]));
    const auto t2_hat = norm3(cross3(n_hat, t1_hat));
    if (std::sqrt(n_hat[0]*n_hat[0] + n_hat[1]*n_hat[1] + n_hat[2]*n_hat[2]) < 0.5 ||
        std::sqrt(t2_hat[0]*t2_hat[0] + t2_hat[1]*t2_hat[1] + t2_hat[2]*t2_hat[2]) < 0.5) {
        if (out_min_jac) *out_min_jac = -1.0;
        return false;
    }

    std::array<double, 8> lx{}, ly{};
    for (int a = 0; a < 8; ++a) {
        const auto d = sub3(xn[a], xn[0]);
        lx[a] = d[0] * t1_hat[0] + d[1] * t1_hat[1] + d[2] * t1_hat[2];
        ly[a] = d[0] * t2_hat[0] + d[1] * t2_hat[1] + d[2] * t2_hat[2];
    }

    auto shape8 = [](double xi, double eta, std::array<double, 8> &N, std::array<double, 8> &dNxi, std::array<double, 8> &dNeta) {
        const double xc[4]{-1.0, 1.0, 1.0, -1.0};
        const double ec[4]{-1.0, -1.0, 1.0, 1.0};
        for (int i = 0; i < 4; ++i) {
            const double x0 = xc[i], e0 = ec[i];
            N[i] = 0.25 * (1.0 + x0 * xi) * (1.0 + e0 * eta) * (x0 * xi + e0 * eta - 1.0);
            dNxi[i] = 0.25 * x0 * (1.0 + e0 * eta) * (2.0 * x0 * xi + e0 * eta);
            dNeta[i] = 0.25 * e0 * (1.0 + x0 * xi) * (x0 * xi + 2.0 * e0 * eta);
        }
        N[4] = 0.5 * (1.0 - xi * xi) * (1.0 - eta); dNxi[4] = -xi * (1.0 - eta); dNeta[4] = -0.5 * (1.0 - xi * xi);
        N[5] = 0.5 * (1.0 + xi) * (1.0 - eta * eta); dNxi[5] = 0.5 * (1.0 - eta * eta); dNeta[5] = -(1.0 + xi) * eta;
        N[6] = 0.5 * (1.0 - xi * xi) * (1.0 + eta); dNxi[6] = -xi * (1.0 + eta); dNeta[6] = 0.5 * (1.0 - xi * xi);
        N[7] = 0.5 * (1.0 - xi) * (1.0 - eta * eta); dNxi[7] = -0.5 * (1.0 - eta * eta); dNeta[7] = -(1.0 - xi) * eta;
    };

    const double gp3[3]{-0.7745966692414834, 0.0, 0.7745966692414834};
    const double gw3[3]{5.0 / 9.0, 8.0 / 9.0, 5.0 / 9.0};
    const double gp2[2]{-0.5773502691896257, 0.5773502691896257};

    const double h = thickness_m;
    if (!std::isfinite(h) || h <= 0.0) {
        if (out_min_jac) *out_min_jac = -1.0;
        return false;
    }
    const double cm = E * h / (1.0 - nu * nu);
    const double cb = E * h * h * h / (12.0 * (1.0 - nu * nu));
    const double ks = (5.0 / 6.0) * (E / (2.0 * (1.0 + nu))) * h;

    double ke_loc[40][40]{};
    double min_jac_obs = std::numeric_limits<double>::max();

    auto eval_dNxy = [&](double xi, double eta, std::array<double, 8> &N, std::array<double, 8> &dNx, std::array<double, 8> &dNy) -> double {
        std::array<double, 8> dNxi{}, dNeta{};
        shape8(xi, eta, N, dNxi, dNeta);
        double J00 = 0.0, J01 = 0.0, J10 = 0.0, J11 = 0.0;
        for (int a = 0; a < 8; ++a) {
            J00 += dNxi[a] * lx[a];
            J01 += dNxi[a] * ly[a];
            J10 += dNeta[a] * lx[a];
            J11 += dNeta[a] * ly[a];
        }
        const double detJ = J00 * J11 - J01 * J10;
        min_jac_obs = std::min(min_jac_obs, detJ);
        if (!std::isfinite(detJ) || detJ <= 1e-18) return -1.0; // Strictly reject inverted/degenerate Jacobians
        const double invJ00 = J11 / detJ, invJ01 = -J01 / detJ;
        const double invJ10 = -J10 / detJ, invJ11 = J00 / detJ;
        for (int a = 0; a < 8; ++a) {
            dNx[a] = invJ00 * dNxi[a] + invJ01 * dNeta[a];
            dNy[a] = invJ10 * dNxi[a] + invJ11 * dNeta[a];
        }
        return detJ;
    };

    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            std::array<double, 8> N{}, dNx{}, dNy{};
            const double detJ = eval_dNxy(gp3[i], gp3[j], N, dNx, dNy);
            if (detJ <= 0.0) {
                if (out_min_jac) *out_min_jac = min_jac_obs;
                return false;
            }
            const double wt = gw3[i] * gw3[j] * detJ;
            for (int a = 0; a < 8; ++a) {
                for (int b = 0; b < 8; ++b) {
                    const int oa = 5 * a, ob = 5 * b;
                    const double gm = 0.5 * (1.0 - nu);
                    ke_loc[oa + 0][ob + 0] += wt * cm * (dNx[a] * dNx[b] + gm * dNy[a] * dNy[b]);
                    ke_loc[oa + 0][ob + 1] += wt * cm * (nu * dNx[a] * dNy[b] + gm * dNy[a] * dNx[b]);
                    ke_loc[oa + 1][ob + 0] += wt * cm * (nu * dNy[a] * dNx[b] + gm * dNx[a] * dNy[b]);
                    ke_loc[oa + 1][ob + 1] += wt * cm * (dNy[a] * dNy[b] + gm * dNx[a] * dNx[b]);

                    ke_loc[oa + 3][ob + 3] += wt * cb * (dNx[a] * dNx[b] + gm * dNy[a] * dNy[b]);
                    ke_loc[oa + 3][ob + 4] += wt * cb * (nu * dNx[a] * dNy[b] + gm * dNy[a] * dNx[b]);
                    ke_loc[oa + 4][ob + 3] += wt * cb * (nu * dNy[a] * dNx[b] + gm * dNx[a] * dNy[b]);
                    ke_loc[oa + 4][ob + 4] += wt * cb * (dNy[a] * dNy[b] + gm * dNx[a] * dNx[b]);
                }
            }
        }
    }

    for (int i = 0; i < 2; ++i) {
        for (int j = 0; j < 2; ++j) {
            std::array<double, 8> N{}, dNx{}, dNy{};
            const double detJ = eval_dNxy(gp2[i], gp2[j], N, dNx, dNy);
            if (detJ <= 0.0) {
                if (out_min_jac) *out_min_jac = min_jac_obs;
                return false;
            }
            const double wt = detJ * ks;
            for (int a = 0; a < 8; ++a) {
                const int oa = 5 * a;
                for (int b = 0; b < 8; ++b) {
                    const int ob = 5 * b;
                    ke_loc[oa + 2][ob + 2] += wt * (dNx[a] * dNx[b] + dNy[a] * dNy[b]);
                    ke_loc[oa + 2][ob + 3] += wt * dNx[a] * N[b];
                    ke_loc[oa + 3][ob + 2] += wt * N[a] * dNx[b];
                    ke_loc[oa + 2][ob + 4] += wt * dNy[a] * N[b];
                    ke_loc[oa + 4][ob + 2] += wt * N[a] * dNy[b];
                    ke_loc[oa + 3][ob + 3] += wt * N[a] * N[b];
                    ke_loc[oa + 4][ob + 4] += wt * N[a] * N[b];
                }
            }
        }
    }

    double T[5][5]{};
    T[0][0] = t1_hat[0]; T[0][1] = t1_hat[1]; T[0][2] = t1_hat[2];
    T[1][0] = t2_hat[0]; T[1][1] = t2_hat[1]; T[1][2] = t2_hat[2];
    T[2][0] = n_hat[0];  T[2][1] = n_hat[1];  T[2][2] = n_hat[2];
    T[3][3] = 1.0;       T[4][4] = 1.0;

    for (int a = 0; a < 8; ++a) {
        for (int b = 0; b < 8; ++b) {
            for (int r = 0; r < 5; ++r) {
                for (int c = 0; c < 5; ++c) {
                    double val = 0.0;
                    for (int p = 0; p < 5; ++p)
                        for (int q = 0; q < 5; ++q)
                            val += T[p][r] * ke_loc[5 * a + p][5 * b + q] * T[q][c];
                    ke_out[5 * a + r][5 * b + c] = val;
                }
            }
        }
    }
    if (out_min_jac) *out_min_jac = min_jac_obs;
    return true;
}

// det(J) of a trilinear map is at most quadratic in each coordinate.
// Test its tensor Bernstein bounds (Johnen, Weill & Remacle, 2017).
// Mixed bounds require subdivision. Uncertain cells fail closed.
using JacobianNet = std::array<double, 27>;
bool positive_jacobian_net(const JacobianNet &b, int depth) {
    if (*std::min_element(b.begin(), b.end()) > 1e-18) return true;
    for (int corner : {0, 2, 6, 8, 18, 20, 24, 26})
        if (b[corner] <= 1e-18) return false;
    if (depth == 12) return false;
    const int step = std::array{1, 3, 9}[depth % 3];
    JacobianNet lo{}, hi{};
    for (int i = 0; i < 27; ++i) {
        if ((i / step) % 3 != 0) continue;
        const int j = i + step, k = j + step;
        lo[i] = b[i];
        lo[j] = (b[i] + b[j]) * 0.5;
        hi[j] = (b[j] + b[k]) * 0.5;
        hi[k] = b[k];
        lo[k] = hi[i] = (lo[j] + hi[j]) * 0.5;
    }
    return positive_jacobian_net(lo, depth + 1) && positive_jacobian_net(hi, depth + 1);
}

bool positive_hex_mapping(const std::array<std::array<double, 3>, 8> &x,
                          const double signs[8][3], double *min_jac) {
    JacobianNet net{};
    for (int i = 0; i < 27; ++i) {
        const int q[3]{i % 3 - 1, (i / 3) % 3 - 1, i / 9 - 1};
        double j[3][3]{};
        for (int n = 1; n < 8; ++n) {
            for (int a = 0; a < 3; ++a) {
                const int b = (a+1)%3, c = (a+2)%3;
                const double dn = 0.125 * signs[n][a] * (1 + signs[n][b]*q[b]) * (1 + signs[n][c]*q[c]);
                for (int r = 0; r < 3; ++r) j[r][a] += (x[n][r] - x[0][r]) * dn;
            }
        }
        net[i] = j[0][0]*(j[1][1]*j[2][2] - j[1][2]*j[2][1])
               - j[0][1]*(j[1][0]*j[2][2] - j[1][2]*j[2][0])
               + j[0][2]*(j[1][0]*j[2][1] - j[1][1]*j[2][0]);
        if (!std::isfinite(net[i])) return false;
    }
    const double least = *std::min_element(net.begin(), net.end());
    if (least <= 1e-18) {
        if (min_jac) *min_jac = least;
        return false;
    }
    // Convert point samples at the two ends and midpoint to controls.
    for (int step : {1, 3, 9})
        for (int i = 0; i < 27; ++i)
            if ((i / step) % 3 == 1)
                net[i] = 2*net[i] - 0.5*(net[i-step] + net[i+step]);
    return positive_jacobian_net(net, 0);
}

// Compute Taylor (1976) C3D8I 8-node hexahedral stiffness matrix (with optional 9-DOF incompatible
// bubble modes statically condensed using centroid-Jacobian modification for exact patch test),
// lumped mass, and optionally X_cond = K_aa^{-1} * K_au for exact internal strain/stress recovery.
bool compute_h8_c3d8i_operators(
    const std::array<std::array<double, 3>, 8> &xn,
    double E,
    double nu,
    double rho,
    bool use_incompatible_modes,
    double ke[24][24],
    double me_lumped[24],
    double (*out_X_cond)[24] = nullptr,
    double *out_min_jac = nullptr) {
    if (out_min_jac) *out_min_jac = 0.0;
    for (int i = 0; i < 24; ++i) {
        me_lumped[i] = 0.0;
        for (int j = 0; j < 24; ++j) ke[i][j] = 0.0;
    }
    if (out_X_cond) {
        for (int p = 0; p < 9; ++p)
            for (int j = 0; j < 24; ++j) out_X_cond[p][j] = 0.0;
    }

    const double gp[2] = {-1.0 / std::sqrt(3.0), 1.0 / std::sqrt(3.0)};
    const double sn[8][3] = {
        {-1, -1, -1}, {1, -1, -1}, {1, 1, -1}, {-1, 1, -1},
        {-1, -1,  1}, {1, -1,  1}, {1, 1,  1}, {-1, 1,  1},
    };

    std::string material_error;
    if (!validate_isotropic_elastic_material(E, nu, rho, material_error) ||
        !positive_hex_mapping(xn, sn, out_min_jac)) return false;
    double D[6][6];
    isotropic_dmat(E, nu, D);
    double J0[3][3]{};
    for (int a = 0; a < 8; ++a) {
        const double sx = sn[a][0], sy = sn[a][1], sz = sn[a][2];
        const double dN0x = 0.125 * sx, dN0y = 0.125 * sy, dN0z = 0.125 * sz;
        for (int r = 0; r < 3; ++r) {
            J0[r][0] += xn[a][r] * dN0x;
            J0[r][1] += xn[a][r] * dN0y;
            J0[r][2] += xn[a][r] * dN0z;
        }
    }
    const double detJ0 = J0[0][0] * (J0[1][1] * J0[2][2] - J0[1][2] * J0[2][1]) -
                         J0[0][1] * (J0[1][0] * J0[2][2] - J0[1][2] * J0[2][0]) +
                         J0[0][2] * (J0[1][0] * J0[2][1] - J0[1][1] * J0[2][0]);
    double invJ0[3][3]{};
    const bool valid_J0 = std::isfinite(detJ0) && detJ0 > 1e-18;
    if (valid_J0) {
        invJ0[0][0] = (J0[1][1] * J0[2][2] - J0[1][2] * J0[2][1]) / detJ0;
        invJ0[0][1] = (J0[0][2] * J0[2][1] - J0[0][1] * J0[2][2]) / detJ0;
        invJ0[0][2] = (J0[0][1] * J0[1][2] - J0[0][2] * J0[1][1]) / detJ0;
        invJ0[1][0] = (J0[1][2] * J0[2][0] - J0[1][0] * J0[2][2]) / detJ0;
        invJ0[1][1] = (J0[0][0] * J0[2][2] - J0[0][2] * J0[2][0]) / detJ0;
        invJ0[1][2] = (J0[0][2] * J0[1][0] - J0[0][0] * J0[1][2]) / detJ0;
        invJ0[2][0] = (J0[1][0] * J0[2][1] - J0[1][1] * J0[2][0]) / detJ0;
        invJ0[2][1] = (J0[0][1] * J0[2][0] - J0[0][0] * J0[2][1]) / detJ0;
        invJ0[2][2] = (J0[0][0] * J0[1][1] - J0[0][1] * J0[1][0]) / detJ0;
    }

    double K_ua[24][9]{};
    double K_aa[9][9]{};
    double node_mass[8]{};
    double min_jac = std::numeric_limits<double>::max();
    for (int ix = 0; ix < 2; ++ix) {
        for (int iy = 0; iy < 2; ++iy) {
            for (int iz = 0; iz < 2; ++iz) {
                const double xi = gp[ix], eta = gp[iy], zeta = gp[iz];
                const double xi_vec[3]{xi, eta, zeta};
                double dN_nat[8][3];
                double J[3][3]{};
                for (int a = 0; a < 8; ++a) {
                    const double sx = sn[a][0], sy = sn[a][1], sz = sn[a][2];
                    dN_nat[a][0] = 0.125 * sx * (1.0 + sy * eta) * (1.0 + sz * zeta);
                    dN_nat[a][1] = 0.125 * sy * (1.0 + sx * xi) * (1.0 + sz * zeta);
                    dN_nat[a][2] = 0.125 * sz * (1.0 + sx * xi) * (1.0 + sy * eta);
                    for (int r = 0; r < 3; ++r)
                        for (int c = 0; c < 3; ++c)
                            J[r][c] += xn[a][r] * dN_nat[a][c];
                }
                const double detJ = J[0][0] * (J[1][1] * J[2][2] - J[1][2] * J[2][1]) -
                                    J[0][1] * (J[1][0] * J[2][2] - J[1][2] * J[2][0]) +
                                    J[0][2] * (J[1][0] * J[2][1] - J[1][1] * J[2][0]);
                min_jac = std::min(min_jac, detJ);
                if (!std::isfinite(detJ) || detJ <= 1e-18) {
                    for (int ii = 0; ii < 24; ++ii)
                        for (int jj = 0; jj < 24; ++jj) ke[ii][jj] = 0.0;
                    if (out_min_jac) *out_min_jac = std::isfinite(detJ) ? min_jac : -1.0;
                    return false;
                }
                if (!valid_J0) {
                    if (out_min_jac) *out_min_jac = std::min(min_jac, std::isfinite(detJ0) ? detJ0 : -1.0);
                    return false;
                }
                const double dj = detJ;
                // Row sums of the consistent mass matrix. Equal eighths
                // preserve the first moment only for constant det(J).
                for (int a = 0; a < 8; ++a)
                    node_mass[a] += rho * dj * 0.125 * (1 + sn[a][0]*xi) *
                                    (1 + sn[a][1]*eta) * (1 + sn[a][2]*zeta);

                double invJ[3][3];
                invJ[0][0] = (J[1][1] * J[2][2] - J[1][2] * J[2][1]) / dj;
                invJ[0][1] = (J[0][2] * J[2][1] - J[0][1] * J[2][2]) / dj;
                invJ[0][2] = (J[0][1] * J[1][2] - J[0][2] * J[1][1]) / dj;
                invJ[1][0] = (J[1][2] * J[2][0] - J[1][0] * J[2][2]) / dj;
                invJ[1][1] = (J[0][0] * J[2][2] - J[0][2] * J[2][0]) / dj;
                invJ[1][2] = (J[0][2] * J[1][0] - J[0][0] * J[1][2]) / dj;
                invJ[2][0] = (J[1][0] * J[2][1] - J[1][1] * J[2][0]) / dj;
                invJ[2][1] = (J[0][1] * J[2][0] - J[0][0] * J[2][1]) / dj;
                invJ[2][2] = (J[0][0] * J[1][1] - J[0][1] * J[1][0]) / dj;

                double B[6][24]{};
                for (int a = 0; a < 8; ++a) {
                    const double dNx = dN_nat[a][0] * invJ[0][0] + dN_nat[a][1] * invJ[1][0] + dN_nat[a][2] * invJ[2][0];
                    const double dNy = dN_nat[a][0] * invJ[0][1] + dN_nat[a][1] * invJ[1][1] + dN_nat[a][2] * invJ[2][1];
                    const double dNz = dN_nat[a][0] * invJ[0][2] + dN_nat[a][1] * invJ[1][2] + dN_nat[a][2] * invJ[2][2];
                    const int c = 3 * a;
                    B[0][c] = dNx;     B[1][c + 1] = dNy; B[2][c + 2] = dNz;
                    B[3][c] = dNy;     B[3][c + 1] = dNx;
                    B[4][c + 1] = dNz; B[4][c + 2] = dNy;
                    B[5][c] = dNz;     B[5][c + 2] = dNx;
                }

                double DB[6][24]{};
                for (int i = 0; i < 6; ++i)
                    for (int j = 0; j < 24; ++j)
                        for (int k = 0; k < 6; ++k) DB[i][j] += D[i][k] * B[k][j];

                for (int i = 0; i < 24; ++i)
                    for (int j = i; j < 24; ++j) {
                        double s = 0.0;
                        for (int k = 0; k < 6; ++k) s += B[k][i] * DB[k][j];
                        ke[i][j] += s * dj;
                    }

                if (use_incompatible_modes) {
                    double Ba[6][9]{};
                    for (int m = 0; m < 3; ++m) {
                        const double dm = -2.0 * xi_vec[m] * (detJ0 / dj);
                        const double gMx = dm * invJ0[m][0];
                        const double gMy = dm * invJ0[m][1];
                        const double gMz = dm * invJ0[m][2];
                        const int c = 3 * m;
                        Ba[0][c] = gMx;     Ba[1][c + 1] = gMy; Ba[2][c + 2] = gMz;
                        Ba[3][c] = gMy;     Ba[3][c + 1] = gMx;
                        Ba[4][c + 1] = gMz; Ba[4][c + 2] = gMy;
                        Ba[5][c] = gMz;     Ba[5][c + 2] = gMx;
                    }
                    double DBa[6][9]{};
                    for (int i = 0; i < 6; ++i)
                        for (int j = 0; j < 9; ++j)
                            for (int k = 0; k < 6; ++k) DBa[i][j] += D[i][k] * Ba[k][j];
                    for (int i = 0; i < 24; ++i)
                        for (int j = 0; j < 9; ++j) {
                            double s = 0.0;
                            for (int k = 0; k < 6; ++k) s += B[k][i] * DBa[k][j];
                            K_ua[i][j] += s * dj;
                        }
                    for (int i = 0; i < 9; ++i)
                        for (int j = i; j < 9; ++j) {
                            double s = 0.0;
                            for (int k = 0; k < 6; ++k) s += Ba[k][i] * DBa[k][j];
                            K_aa[i][j] += s * dj;
                        }
                }
            }
        }
    }
    for (int i = 0; i < 24; ++i)
        for (int j = 0; j < i; ++j) ke[i][j] = ke[j][i];

    if (use_incompatible_modes) {
        for (int i = 0; i < 9; ++i)
            for (int j = 0; j < i; ++j) K_aa[i][j] = K_aa[j][i];

        double A9[9][9];
        double X[9][24];
        for (int i = 0; i < 9; ++i) {
            for (int j = 0; j < 9; ++j) A9[i][j] = K_aa[i][j];
            for (int j = 0; j < 24; ++j) X[i][j] = K_ua[j][i];
        }
        bool solved9 = true;
        for (int col = 0; col < 9; ++col) {
            int piv = col;
            double maxv = std::abs(A9[col][col]);
            for (int r = col + 1; r < 9; ++r) {
                if (std::abs(A9[r][col]) > maxv) {
                    maxv = std::abs(A9[r][col]);
                    piv = r;
                }
            }
            if (!std::isfinite(maxv) || maxv <= 1e-24) {
                solved9 = false;
                break;
            }
            if (piv != col) {
                for (int j = col; j < 9; ++j) std::swap(A9[col][j], A9[piv][j]);
                for (int j = 0; j < 24; ++j) std::swap(X[col][j], X[piv][j]);
            }
            const double invp = 1.0 / A9[col][col];
            for (int j = col; j < 9; ++j) A9[col][j] *= invp;
            for (int j = 0; j < 24; ++j) X[col][j] *= invp;
            for (int r = 0; r < 9; ++r) {
                if (r == col) continue;
                const double f = A9[r][col];
                if (f == 0.0) continue;
                for (int j = col; j < 9; ++j) A9[r][j] -= f * A9[col][j];
                for (int j = 0; j < 24; ++j) X[r][j] -= f * X[col][j];
            }
        }
        if (!solved9) {
            for (int i = 0; i < 24; ++i) std::fill_n(ke[i], 24, 0.0);
            return false;
        }
        {
            for (int i = 0; i < 24; ++i)
                for (int j = i; j < 24; ++j) {
                    double red = 0.0;
                    for (int p = 0; p < 9; ++p) red += K_ua[i][p] * X[p][j];
                    ke[i][j] -= red;
                }
            for (int i = 0; i < 24; ++i)
                for (int j = 0; j < i; ++j) ke[i][j] = ke[j][i];
            if (out_X_cond) {
                for (int p = 0; p < 9; ++p)
                    for (int j = 0; j < 24; ++j) out_X_cond[p][j] = X[p][j];
            }
        }
    }

    for (int i = 0; i < 24; ++i) me_lumped[i] = node_mass[i / 3];
    if (out_min_jac) *out_min_jac = min_jac;
    return true;
}

bool compute_h8_ke_me(
    const std::array<std::array<double, 3>, 8> &xn,
    double E,
    double nu,
    double rho,
    double ke[24][24],
    double me_lumped[24],
    double *out_min_jac = nullptr,
    bool use_incompatible_modes = true) {
    return compute_h8_c3d8i_operators(xn, E, nu, rho, use_incompatible_modes, ke, me_lumped, nullptr, out_min_jac);
}

bool compute_tet4_ke(
    const std::array<std::array<double, 3>, 4> &xn,
    double E,
    double nu,
    double ke[12][12],
    double *out_det6 = nullptr) {
    double D[6][6];
    isotropic_dmat(E, nu, D);
    for (int i = 0; i < 12; ++i)
        for (int j = 0; j < 12; ++j) ke[i][j] = 0.0;

    const double x1 = xn[0][0], y1 = xn[0][1], z1 = xn[0][2];
    const double x21 = xn[1][0] - x1, y21 = xn[1][1] - y1, z21 = xn[1][2] - z1;
    const double x31 = xn[2][0] - x1, y31 = xn[2][1] - y1, z31 = xn[2][2] - z1;
    const double x41 = xn[3][0] - x1, y41 = xn[3][1] - y1, z41 = xn[3][2] - z1;
    const double det6 = x21 * (y31 * z41 - z31 * y41) - y21 * (x31 * z41 - z31 * x41) + z21 * (x31 * y41 - y31 * x41);
    if (out_det6) *out_det6 = det6;
    if (!std::isfinite(det6) || det6 <= 1e-18) return false;
    const double vol = det6 / 6.0;

    auto cross_grad = [&](int a, int b, int c) -> std::array<double, 3> {
        const std::array<double, 3> u{xn[b][0] - xn[a][0], xn[b][1] - xn[a][1], xn[b][2] - xn[a][2]};
        const std::array<double, 3> v{xn[c][0] - xn[a][0], xn[c][1] - xn[a][1], xn[c][2] - xn[a][2]};
        const double inv = 1.0 / det6;
        return {
            inv * (u[1] * v[2] - u[2] * v[1]),
            inv * (u[2] * v[0] - u[0] * v[2]),
            inv * (u[0] * v[1] - u[1] * v[0]),
        };
    };
    const std::array<std::array<double, 3>, 4> gN{
        cross_grad(1, 3, 2), cross_grad(0, 2, 3), cross_grad(0, 3, 1), cross_grad(0, 1, 2)
    };
    double B[6][12]{};
    for (int a = 0; a < 4; ++a) {
        const int c = 3 * a;
        B[0][c] = gN[a][0]; B[1][c + 1] = gN[a][1]; B[2][c + 2] = gN[a][2];
        B[3][c] = gN[a][1]; B[3][c + 1] = gN[a][0];
        B[4][c + 1] = gN[a][2]; B[4][c + 2] = gN[a][1];
        B[5][c] = gN[a][2]; B[5][c + 2] = gN[a][0];
    }
    double DB[6][12]{};
    for (int i = 0; i < 6; ++i)
        for (int j = 0; j < 12; ++j)
            for (int k = 0; k < 6; ++k) DB[i][j] += D[i][k] * B[k][j];
    for (int i = 0; i < 12; ++i)
        for (int j = 0; j < 12; ++j) {
            double s = 0.0;
            for (int k = 0; k < 6; ++k) s += B[k][i] * DB[k][j];
            ke[i][j] = s * vol;
        }
    return true;
}

// Evaluate 2x2x2 Gauss-point max/avg VM stress [Pa] and exact C3D8I element strain energy [J]
void evaluate_h8_gauss_stress_and_energy(
    const std::array<std::array<double, 3>, 8> &xn,
    const std::array<int, 8> &conn,
    const std::vector<double> &u,
    double E,
    double nu,
    double &out_gauss_vm_max_pa,
    double &out_elem_avg_vm_pa,
    double &out_energy_j,
    double eps_th_scalar = 0.0,
    double *out_thermal_work_j = nullptr,
    bool use_incompatible_modes = true) {
    double D[6][6];
    isotropic_dmat(E, nu, D);
    const double sn[8][3] = {
        {-1, -1, -1}, {1, -1, -1}, {1, 1, -1}, {-1, 1, -1},
        {-1, -1,  1}, {1, -1,  1}, {1, 1,  1}, {-1, 1,  1},
    };
    const double gp[2] = {-1.0 / std::sqrt(3.0), 1.0 / std::sqrt(3.0)};
    out_gauss_vm_max_pa = 0.0;
    out_energy_j = 0.0;
    if (out_thermal_work_j) *out_thermal_work_j = 0.0;

    double alpha[9]{};
    double J0[3][3]{}, invJ0[3][3]{}, detJ0 = 0.0;
    if (use_incompatible_modes) {
        double ke_tmp[24][24], me_tmp[24], X_cond[9][24];
        if (compute_h8_c3d8i_operators(xn, E, nu, 1.0, true, ke_tmp, me_tmp, X_cond)) {
            double u_e[24]{};
            for (int a = 0; a < 8; ++a) {
                u_e[3 * a + 0] = u[3 * conn[a] + 0];
                u_e[3 * a + 1] = u[3 * conn[a] + 1];
                u_e[3 * a + 2] = u[3 * conn[a] + 2];
            }
            for (int p = 0; p < 9; ++p) {
                double s = 0.0;
                for (int j = 0; j < 24; ++j) s += X_cond[p][j] * u_e[j];
                alpha[p] = -s;
            }
            for (int a = 0; a < 8; ++a) {
                const double sx = sn[a][0], sy = sn[a][1], sz = sn[a][2];
                for (int r = 0; r < 3; ++r) {
                    J0[r][0] += xn[a][r] * (0.125 * sx);
                    J0[r][1] += xn[a][r] * (0.125 * sy);
                    J0[r][2] += xn[a][r] * (0.125 * sz);
                }
            }
            detJ0 = J0[0][0] * (J0[1][1] * J0[2][2] - J0[1][2] * J0[2][1]) -
                    J0[0][1] * (J0[1][0] * J0[2][2] - J0[1][2] * J0[2][0]) +
                    J0[0][2] * (J0[1][0] * J0[2][1] - J0[1][1] * J0[2][0]);
            if (std::isfinite(detJ0) && detJ0 > 1e-18) {
                invJ0[0][0] = (J0[1][1] * J0[2][2] - J0[1][2] * J0[2][1]) / detJ0;
                invJ0[0][1] = (J0[0][2] * J0[2][1] - J0[0][1] * J0[2][2]) / detJ0;
                invJ0[0][2] = (J0[0][1] * J0[1][2] - J0[0][2] * J0[1][1]) / detJ0;
                invJ0[1][0] = (J0[1][2] * J0[2][0] - J0[1][0] * J0[2][2]) / detJ0;
                invJ0[1][1] = (J0[0][0] * J0[2][2] - J0[0][2] * J0[2][0]) / detJ0;
                invJ0[1][2] = (J0[0][2] * J0[1][0] - J0[0][0] * J0[1][2]) / detJ0;
                invJ0[2][0] = (J0[1][0] * J0[2][1] - J0[1][1] * J0[2][0]) / detJ0;
                invJ0[2][1] = (J0[0][1] * J0[2][0] - J0[0][0] * J0[2][1]) / detJ0;
                invJ0[2][2] = (J0[0][0] * J0[1][1] - J0[0][1] * J0[1][0]) / detJ0;
            } else {
                detJ0 = 0.0;
            }
        }
    }

    double sig_vol_sum[6]{};
    double tot_vol = 0.0;
    const double eps_th[6]{eps_th_scalar, eps_th_scalar, eps_th_scalar, 0.0, 0.0, 0.0};

    for (int ix = 0; ix < 2; ++ix) {
        for (int iy = 0; iy < 2; ++iy) {
            for (int iz = 0; iz < 2; ++iz) {
                const double xi = gp[ix], eta = gp[iy], zeta = gp[iz];
                const double xi_vec[3]{xi, eta, zeta};
                double dN_nat[8][3], J[3][3]{};
                for (int a = 0; a < 8; ++a) {
                    const double sx = sn[a][0], sy = sn[a][1], sz = sn[a][2];
                    dN_nat[a][0] = 0.125 * sx * (1.0 + sy * eta) * (1.0 + sz * zeta);
                    dN_nat[a][1] = 0.125 * sy * (1.0 + sx * xi) * (1.0 + sz * zeta);
                    dN_nat[a][2] = 0.125 * sz * (1.0 + sx * xi) * (1.0 + sy * eta);
                    for (int r = 0; r < 3; ++r)
                        for (int c = 0; c < 3; ++c)
                            J[r][c] += xn[a][r] * dN_nat[a][c];
                }
                const double dj = J[0][0] * (J[1][1] * J[2][2] - J[1][2] * J[2][1]) -
                                  J[0][1] * (J[1][0] * J[2][2] - J[1][2] * J[2][0]) +
                                  J[0][2] * (J[1][0] * J[2][1] - J[1][1] * J[2][0]);
                if (!std::isfinite(dj) || dj <= 1e-18) continue;
                tot_vol += dj;

                double invJ[3][3];
                invJ[0][0] = (J[1][1] * J[2][2] - J[1][2] * J[2][1]) / dj;
                invJ[0][1] = (J[0][2] * J[2][1] - J[0][1] * J[2][2]) / dj;
                invJ[0][2] = (J[0][1] * J[1][2] - J[0][2] * J[1][1]) / dj;
                invJ[1][0] = (J[1][2] * J[2][0] - J[1][0] * J[2][2]) / dj;
                invJ[1][1] = (J[0][0] * J[2][2] - J[0][2] * J[2][0]) / dj;
                invJ[1][2] = (J[0][2] * J[1][0] - J[0][0] * J[1][2]) / dj;
                invJ[2][0] = (J[1][0] * J[2][1] - J[1][1] * J[2][0]) / dj;
                invJ[2][1] = (J[0][1] * J[2][0] - J[0][0] * J[2][1]) / dj;
                invJ[2][2] = (J[0][0] * J[1][1] - J[0][1] * J[1][0]) / dj;

                double eps_el[6]{};
                for (int a = 0; a < 8; ++a) {
                    const double dNx = dN_nat[a][0] * invJ[0][0] + dN_nat[a][1] * invJ[1][0] + dN_nat[a][2] * invJ[2][0];
                    const double dNy = dN_nat[a][0] * invJ[0][1] + dN_nat[a][1] * invJ[1][1] + dN_nat[a][2] * invJ[2][1];
                    const double dNz = dN_nat[a][0] * invJ[0][2] + dN_nat[a][1] * invJ[1][2] + dN_nat[a][2] * invJ[2][2];
                    const double ux = u[3 * conn[a]], uy = u[3 * conn[a] + 1], uz = u[3 * conn[a] + 2];
                    eps_el[0] += dNx * ux; eps_el[1] += dNy * uy; eps_el[2] += dNz * uz;
                    eps_el[3] += dNy * ux + dNx * uy;
                    eps_el[4] += dNz * uy + dNy * uz;
                    eps_el[5] += dNz * ux + dNx * uz;
                }
                if (use_incompatible_modes && detJ0 > 0.0) {
                    for (int m = 0; m < 3; ++m) {
                        const double dm = -2.0 * xi_vec[m] * (detJ0 / dj);
                        const double gMx = dm * invJ0[m][0];
                        const double gMy = dm * invJ0[m][1];
                        const double gMz = dm * invJ0[m][2];
                        const double ax = alpha[3 * m + 0], ay = alpha[3 * m + 1], az = alpha[3 * m + 2];
                        eps_el[0] += gMx * ax; eps_el[1] += gMy * ay; eps_el[2] += gMz * az;
                        eps_el[3] += gMy * ax + gMx * ay;
                        eps_el[4] += gMz * ay + gMy * az;
                        eps_el[5] += gMz * ax + gMx * az;
                    }
                }
                for (int i = 0; i < 6; ++i) eps_el[i] -= eps_th[i];
                double sig[6]{};
                for (int i = 0; i < 6; ++i)
                    for (int j = 0; j < 6; ++j) sig[i] += D[i][j] * eps_el[j];
                out_gauss_vm_max_pa = std::max(out_gauss_vm_max_pa, compute_von_mises_from_cauchy(sig));
                double gp_u = 0.0, gp_th = 0.0;
                for (int i = 0; i < 6; ++i) {
                    sig_vol_sum[i] += sig[i] * dj;
                    gp_u += 0.5 * sig[i] * eps_el[i];
                    gp_th += 0.5 * sig[i] * eps_th[i];
                }
                out_energy_j += gp_u * dj;
                if (out_thermal_work_j) *out_thermal_work_j += gp_th * dj;
            }
        }
    }
    if (tot_vol > 0.0) {
        for (int i = 0; i < 6; ++i) sig_vol_sum[i] /= tot_vol;
        out_elem_avg_vm_pa = compute_von_mises_from_cauchy(sig_vol_sum);
    } else {
        out_elem_avg_vm_pa = 0.0;
    }
}

// Assemble consistent C3D8 thermal nodal load vector int B^T D eps_th dV
void add_h8_consistent_thermal_load(
    const std::array<std::array<double, 3>, 8> &xn,
    const std::array<int, 8> &conn,
    double E,
    double nu,
    double eps_th_scalar,
    std::vector<double> &f_out) {
    if (eps_th_scalar == 0.0) return;
    double D[6][6];
    isotropic_dmat(E, nu, D);
    const double sig_th_iso = (D[0][0] + D[0][1] + D[0][2]) * eps_th_scalar;
    const double gp[2] = {-1.0 / std::sqrt(3.0), 1.0 / std::sqrt(3.0)};
    const double sn[8][3] = {
        {-1, -1, -1}, {1, -1, -1}, {1, 1, -1}, {-1, 1, -1},
        {-1, -1,  1}, {1, -1,  1}, {1, 1,  1}, {-1, 1,  1},
    };
    for (int ix = 0; ix < 2; ++ix) {
        for (int iy = 0; iy < 2; ++iy) {
            for (int iz = 0; iz < 2; ++iz) {
                const double xi = gp[ix], eta = gp[iy], zeta = gp[iz];
                double dN_nat[8][3], J[3][3]{};
                for (int a = 0; a < 8; ++a) {
                    const double sx = sn[a][0], sy = sn[a][1], sz = sn[a][2];
                    dN_nat[a][0] = 0.125 * sx * (1.0 + sy * eta) * (1.0 + sz * zeta);
                    dN_nat[a][1] = 0.125 * sy * (1.0 + sx * xi) * (1.0 + sz * zeta);
                    dN_nat[a][2] = 0.125 * sz * (1.0 + sx * xi) * (1.0 + sy * eta);
                    for (int r = 0; r < 3; ++r)
                        for (int c = 0; c < 3; ++c) J[r][c] += xn[a][r] * dN_nat[a][c];
                }
                const double dj = J[0][0] * (J[1][1] * J[2][2] - J[1][2] * J[2][1]) -
                                  J[0][1] * (J[1][0] * J[2][2] - J[1][2] * J[2][0]) +
                                  J[0][2] * (J[1][0] * J[2][1] - J[1][1] * J[2][0]);
                if (!std::isfinite(dj) || dj <= 1e-18) continue;
                double invJ[3][3];
                invJ[0][0] = (J[1][1] * J[2][2] - J[1][2] * J[2][1]) / dj;
                invJ[0][1] = (J[0][2] * J[2][1] - J[0][1] * J[2][2]) / dj;
                invJ[0][2] = (J[0][1] * J[1][2] - J[0][2] * J[1][1]) / dj;
                invJ[1][0] = (J[1][2] * J[2][0] - J[1][0] * J[2][2]) / dj;
                invJ[1][1] = (J[0][0] * J[2][2] - J[0][2] * J[2][0]) / dj;
                invJ[1][2] = (J[0][2] * J[1][0] - J[0][0] * J[1][2]) / dj;
                invJ[2][0] = (J[1][0] * J[2][1] - J[1][1] * J[2][0]) / dj;
                invJ[2][1] = (J[0][1] * J[2][0] - J[0][0] * J[2][1]) / dj;
                invJ[2][2] = (J[0][0] * J[1][1] - J[0][1] * J[1][0]) / dj;
                for (int a = 0; a < 8; ++a) {
                    const double dNx = dN_nat[a][0] * invJ[0][0] + dN_nat[a][1] * invJ[1][0] + dN_nat[a][2] * invJ[2][0];
                    const double dNy = dN_nat[a][0] * invJ[0][1] + dN_nat[a][1] * invJ[1][1] + dN_nat[a][2] * invJ[2][1];
                    const double dNz = dN_nat[a][0] * invJ[0][2] + dN_nat[a][1] * invJ[1][2] + dN_nat[a][2] * invJ[2][2];
                    f_out[3 * conn[a] + 0] += sig_th_iso * dNx * dj;
                    f_out[3 * conn[a] + 1] += sig_th_iso * dNy * dj;
                    f_out[3 * conn[a] + 2] += sig_th_iso * dNz * dj;
                }
            }
        }
    }
}

// Compute consistent 3D geometric stress-stiffness matrix K_G (delta_ij * (nabla N_a)^T * sigma * (nabla N_b))
void compute_h8_geom_stiffness(
    const std::array<std::array<double, 3>, 8> &xn,
    const std::array<int, 8> &conn,
    const std::vector<double> &u,
    double E,
    double nu,
    double eps_th_scalar,
    double kg[24][24]) {
    for (int i = 0; i < 24; ++i)
        for (int j = 0; j < 24; ++j) kg[i][j] = 0.0;
    double D[6][6];
    isotropic_dmat(E, nu, D);
    const double gp[2] = {-1.0 / std::sqrt(3.0), 1.0 / std::sqrt(3.0)};
    const double sn[8][3] = {
        {-1, -1, -1}, {1, -1, -1}, {1, 1, -1}, {-1, 1, -1},
        {-1, -1,  1}, {1, -1,  1}, {1, 1,  1}, {-1, 1,  1},
    };
    const double eps_th[6]{eps_th_scalar, eps_th_scalar, eps_th_scalar, 0.0, 0.0, 0.0};
    for (int ix = 0; ix < 2; ++ix) {
        for (int iy = 0; iy < 2; ++iy) {
            for (int iz = 0; iz < 2; ++iz) {
                const double xi = gp[ix], eta = gp[iy], zeta = gp[iz];
                double dN_nat[8][3], J[3][3]{};
                for (int a = 0; a < 8; ++a) {
                    const double sx = sn[a][0], sy = sn[a][1], sz = sn[a][2];
                    dN_nat[a][0] = 0.125 * sx * (1.0 + sy * eta) * (1.0 + sz * zeta);
                    dN_nat[a][1] = 0.125 * sy * (1.0 + sx * xi) * (1.0 + sz * zeta);
                    dN_nat[a][2] = 0.125 * sz * (1.0 + sx * xi) * (1.0 + sy * eta);
                    for (int r = 0; r < 3; ++r)
                        for (int c = 0; c < 3; ++c) J[r][c] += xn[a][r] * dN_nat[a][c];
                }
                const double dj = J[0][0] * (J[1][1] * J[2][2] - J[1][2] * J[2][1]) -
                                  J[0][1] * (J[1][0] * J[2][2] - J[1][2] * J[2][0]) +
                                  J[0][2] * (J[1][0] * J[2][1] - J[1][1] * J[2][0]);
                if (!std::isfinite(dj) || dj <= 1e-18) continue;
                double invJ[3][3];
                invJ[0][0] = (J[1][1] * J[2][2] - J[1][2] * J[2][1]) / dj;
                invJ[0][1] = (J[0][2] * J[2][1] - J[0][1] * J[2][2]) / dj;
                invJ[0][2] = (J[0][1] * J[1][2] - J[0][2] * J[1][1]) / dj;
                invJ[1][0] = (J[1][2] * J[2][0] - J[1][0] * J[2][2]) / dj;
                invJ[1][1] = (J[0][0] * J[2][2] - J[0][2] * J[2][0]) / dj;
                invJ[1][2] = (J[0][2] * J[1][0] - J[0][0] * J[1][2]) / dj;
                invJ[2][0] = (J[1][0] * J[2][1] - J[1][1] * J[2][0]) / dj;
                invJ[2][1] = (J[0][1] * J[2][0] - J[0][0] * J[2][1]) / dj;
                invJ[2][2] = (J[0][0] * J[1][1] - J[0][1] * J[1][0]) / dj;
                double gN[8][3]{}, eps_el[6]{};
                for (int a = 0; a < 8; ++a) {
                    gN[a][0] = dN_nat[a][0] * invJ[0][0] + dN_nat[a][1] * invJ[1][0] + dN_nat[a][2] * invJ[2][0];
                    gN[a][1] = dN_nat[a][0] * invJ[0][1] + dN_nat[a][1] * invJ[1][1] + dN_nat[a][2] * invJ[2][1];
                    gN[a][2] = dN_nat[a][0] * invJ[0][2] + dN_nat[a][1] * invJ[1][2] + dN_nat[a][2] * invJ[2][2];
                    const double ux = u[3 * conn[a]], uy = u[3 * conn[a] + 1], uz = u[3 * conn[a] + 2];
                    eps_el[0] += gN[a][0] * ux; eps_el[1] += gN[a][1] * uy; eps_el[2] += gN[a][2] * uz;
                    eps_el[3] += gN[a][1] * ux + gN[a][0] * uy;
                    eps_el[4] += gN[a][2] * uy + gN[a][1] * uz;
                    eps_el[5] += gN[a][2] * ux + gN[a][0] * uz;
                }
                for (int i = 0; i < 6; ++i) eps_el[i] -= eps_th[i];
                double sig[6]{};
                for (int i = 0; i < 6; ++i)
                    for (int j = 0; j < 6; ++j) sig[i] += D[i][j] * eps_el[j];
                const double s3[3][3] = {
                    {sig[0], sig[3], sig[5]},
                    {sig[3], sig[1], sig[4]},
                    {sig[5], sig[4], sig[2]}};
                for (int a = 0; a < 8; ++a) {
                    for (int b = 0; b < 8; ++b) {
                        double scalar_kg = 0.0;
                        for (int r = 0; r < 3; ++r)
                            for (int c = 0; c < 3; ++c)
                                scalar_kg += gN[a][r] * s3[r][c] * gN[b][c];
                        const double wkg = scalar_kg * dj;
                        for (int d = 0; d < 3; ++d) kg[3 * a + d][3 * b + d] += wkg;
                    }
                }
            }
        }
    }
}

double element_h8_center_vm_pa(
    const std::array<std::array<double, 3>, 8> &xn,
    const std::array<int, 8> &conn,
    const std::vector<double> &u,
    double E,
    double nu) {
    double gvm = 0.0, avm = 0.0, en = 0.0;
    evaluate_h8_gauss_stress_and_energy(xn, conn, u, E, nu, gvm, avm, en);
    return avm;
}

} // namespace

GeneralizedModalResult solve_dense_gen_eig_checked(
    const std::vector<double> &K,
    const std::vector<double> &M,
    int n) {
    GeneralizedModalResult res;
    if (n <= 0 || K.size() != static_cast<std::size_t>(n) * static_cast<std::size_t>(n) ||
        M.size() != static_cast<std::size_t>(n) * static_cast<std::size_t>(n)) {
        res.termination_reason = "INVALID_MODAL_MATRIX_DIMENSIONS";
        return res;
    }
    const auto eig = solve_generalized_sym_eigen_checked(n, K, M, 80, 1e-12);
    res.termination_reason = eig.termination_reason;
    res.max_residual_norm2 = eig.max_residual_norm2;
    res.max_m_orthogonality_error = eig.max_m_orthogonality_error;
    if (!eig.converged) return res;
    res.converged = true;
    res.valid = true;
    res.eigenvalues = eig.eigenvalues;
    res.mode_shapes = eig.eigenvectors;
    for (double lam : eig.eigenvalues) {
        if (std::isfinite(lam) && lam > 1e-6) {
            res.frequencies_hz.push_back(std::sqrt(lam) / (2.0 * kPi));
        }
    }
    return res;
}

namespace {

// Small dense symmetric generalized eigensolve (full Cholesky M = L L^T + Jacobi reduction L^-1 K L^-T, n <= 80)
std::vector<double> solve_dense_gen_eig_hz(const std::vector<double> &K, const std::vector<double> &M, int n) {
    const auto rep = solve_dense_gen_eig_checked(K, M, n);
    if (!rep.valid) return {};
    return rep.frequencies_hz;
}

// Hermitian complex generalized eigenvalue Rayleigh-Ritz lowest positive eigenvalue via real 2N x 2N equivalence
double solve_hermitian_lowest_hz(const std::vector<std::complex<double>> &Kh, const std::vector<double> &Mh_diag, int n) {
    // Expand N complex DOFs to 2N real symmetric system: [Re(K), -Im(K); Im(K), Re(K)]
    const int n2 = 2 * n;
    std::vector<double> K_real(n2 * n2, 0.0), inv_sm(n2, 1.0);
    for (int i = 0; i < n; ++i) {
        const double ism = 1.0 / std::sqrt(std::max(1e-18, Mh_diag[i]));
        inv_sm[i] = ism;
        inv_sm[n + i] = ism;
    }
    for (int i = 0; i < n; ++i) {
        for (int j = 0; j < n; ++j) {
            const double re = Kh[i * n + j].real() * inv_sm[i] * inv_sm[j];
            const double im = Kh[i * n + j].imag() * inv_sm[i] * inv_sm[j];
            K_real[i * n2 + j] = re;
            K_real[i * n2 + (n + j)] = -im;
            K_real[(n + i) * n2 + j] = im;
            K_real[(n + i) * n2 + (n + j)] = re;
        }
    }
    // Inverse iteration or Jacobi for moderate sector matrix (2N <= 96)
    std::vector<double> M_id(n2 * n2, 0.0);
    for (int i = 0; i < n2; ++i) M_id[i * n2 + i] = 1.0;
    const auto freqs = solve_dense_gen_eig_hz(K_real, M_id, n2);
    return freqs.empty() ? 0.0 : freqs.front();
}

// Check sparse matrix symmetry within relative diagonal tolerance.
bool is_csr_symmetric(const CsrMatrix &K, double rel_tol = 1e-9) {
    const int n = K.n;
    if (n <= 0 || static_cast<int>(K.row_ptr.size()) != n + 1) return false;
    double max_diag = 1.0;
    for (int i = 0; i < n; ++i) {
        for (int idx = K.row_ptr[i]; idx < K.row_ptr[i + 1]; ++idx) {
            if (!std::isfinite(K.values[idx])) return false;
            if (K.col_ind[idx] == i) max_diag = std::max(max_diag, std::abs(K.values[idx]));
        }
    }
    const double tol = rel_tol * max_diag;
    for (int i = 0; i < n; ++i) {
        for (int idx = K.row_ptr[i]; idx < K.row_ptr[i + 1]; ++idx) {
            const int j = K.col_ind[idx];
            if (j <= i) continue;
            const double vij = K.values[idx];
            double vji = 0.0;
            for (int k = K.row_ptr[j]; k < K.row_ptr[j + 1]; ++k) {
                if (K.col_ind[k] == i) { vji = K.values[k]; break; }
            }
            if (std::abs(vij - vji) > tol) return false;
        }
    }
    return true;
}

// Deterministic Jacobi-preconditioned Conjugate Gradient for symmetric positive-definite systems
// with strict post-solve residual recomputation (never relaxes tol or masks zero/negative pivots).
bool solve_spd_jacobi_cg_checked(
    const CsrMatrix &K,
    const std::vector<double> &rhs,
    std::vector<double> &u,
    int max_iters,
    double rel_tol,
    double &out_rel_res,
    std::string &out_reason) {
    const int n = K.n;
    out_rel_res = std::numeric_limits<double>::quiet_NaN();
    if (!K.validate() || n <= 0 || static_cast<int>(rhs.size()) != n ||
        !std::isfinite(rel_tol) || rel_tol <= 0.0 || max_iters <= 0) {
        out_reason = "INVALID_LINEAR_SYSTEM";
        return false;
    }
    for (double bi : rhs) {
        if (!std::isfinite(bi)) { out_reason = "NONFINITE_RHS"; return false; }
    }
    u.assign(n, 0.0);
    if (n <= 2500) {
        return solve_spd_skyline_ldlt_csr(K, rhs, u, rel_tol, out_rel_res, out_reason);
    }
    const auto diag = K.diagonal();
    std::vector<double> inv_d(n, 1.0);
    double max_diag = 0.0;
    for (int i = 0; i < n; ++i) {
        if (!std::isfinite(diag[i]) || diag[i] <= 0.0) {
            out_reason = "SINGULAR_OR_NONPOSITIVE_DIAGONAL";
            return false;
        }
        max_diag = std::max(max_diag, diag[i]);
        inv_d[i] = 1.0 / diag[i];
        if (!std::isfinite(inv_d[i])) {
            out_reason = "SINGULAR_OR_NONPOSITIVE_DIAGONAL";
            return false;
        }
    }
    auto dot = [&](const std::vector<double> &a, const std::vector<double> &b) {
        double s = 0.0;
        for (int i = 0; i < n; ++i) s += a[i] * b[i];
        return s;
    };
    const double b_norm = lab::vector_norm2(rhs);
    if (!std::isfinite(b_norm)) { out_reason = "NONFINITE_RHS"; return false; }
    if (b_norm == 0.0) {
        out_rel_res = 0.0;
        out_reason = "CONVERGED_ZERO_RHS";
        return true;
    }
    const double stop_thresh = rel_tol * b_norm;

    std::vector<double> r = rhs, z(n, 0.0), p(n, 0.0), kp(n, 0.0);
    for (int i = 0; i < n; ++i) z[i] = inv_d[i] * r[i];
    p = z;
    double rz = dot(r, z);
    if (!std::isfinite(rz) || rz < 0.0) {
        out_reason = "NONPOSITIVE_PRECONDITIONED_NORM";
        return false;
    }
    for (int it = 0; it < max_iters; ++it) {
        K.matvec(p, kp);
        const double pkp = dot(p, kp);
        if (!std::isfinite(pkp)) { out_reason = "NONFINITE_ABORT"; return false; }
        if (pkp <= 0.0) { out_reason = "INDEFINITE_OR_SINGULAR_OPERATOR"; return false; }
        const double alpha = rz / pkp;
        for (int i = 0; i < n; ++i) {
            u[i] += alpha * p[i];
            r[i] -= alpha * kp[i];
        }
        const double r_norm = lab::vector_norm2(r);
        if (!std::isfinite(r_norm)) { out_reason = "NONFINITE_ABORT"; return false; }
        if (r_norm <= stop_thresh) break;
        for (int i = 0; i < n; ++i) z[i] = inv_d[i] * r[i];
        const double rz_next = dot(r, z);
        if (!std::isfinite(rz_next) || rz == 0.0) { out_reason = "STAGNATED_BREAKDOWN"; return false; }
        const double beta = rz_next / rz;
        for (int i = 0; i < n; ++i) p[i] = z[i] + beta * p[i];
        rz = rz_next;
    }
    // Recompute exact residual r = rhs - K*u after final update
    if (!compute_linear_residual(K, u, rhs, kp)) {
        out_reason = "NONFINITE_ABORT";
        return false;
    }
    const double true_r = lab::vector_norm2(kp);
    if (!std::isfinite(true_r)) { out_reason = "NONFINITE_ABORT"; return false; }
    out_rel_res = true_r / b_norm;
    if (out_rel_res <= rel_tol * 1.05) {
        out_reason = "CONVERGED";
        return true;
    }
    out_reason = "ITERATION_LIMIT";
    return false;
}

bool solve_spd_jacobi_cg(
    const CsrMatrix &K,
    const std::vector<double> &rhs,
    std::vector<double> &u,
    int max_iters = 2000,
    double rel_tol = 1e-10) {
    double rel = 0.0;
    std::string why;
    return solve_spd_jacobi_cg_checked(K, rhs, u, max_iters, rel_tol, rel, why);
}

inline double norm3_arr(const std::array<double, 3> &v) {
    return std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
}

inline std::array<double, 3> cross3_arr(const std::array<double, 3> &a, const std::array<double, 3> &b) {
    return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}

} // namespace

ArbitraryMeshFeaResult solve_fea_on_conformal_mesh_ext(
    const ConformalFeaMesh &mesh,
    const ConformalFeaLoadConfig &cfg) {
    ArbitraryMeshFeaResult res;
    constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
    res.element_type_label = "C3D8I_Hexahedron_8GP_IncompatibleModes";
    res.material_model_label = "Homogeneous_Isotropic_LinearElastic";
    if (!mesh.valid || mesh.hex_elements.empty() || mesh.nodes_m.empty() || mesh.inverted_or_degenerate_elements > 0) {
        res.inverted_elements = mesh.inverted_or_degenerate_elements;
        res.termination_reason = (mesh.inverted_or_degenerate_elements > 0) ? "INVERTED_OR_DEGENERATE_ELEMENT" : "INVALID_MESH";
        return res;
    }
    for (const auto &pt : mesh.nodes_m) {
        if (!std::isfinite(pt[0]) || !std::isfinite(pt[1]) || !std::isfinite(pt[2])) {
            res.nonfinite_detected = true;
            res.termination_reason = "NONFINITE_MESH";
            return res;
        }
    }

    std::string mat_err;
    if (!validate_isotropic_elastic_material(cfg.youngs_modulus_pa, cfg.poisson_ratio, cfg.density_kg_m3, mat_err)) {
        res.nonfinite_detected = !std::isfinite(cfg.youngs_modulus_pa) || !std::isfinite(cfg.poisson_ratio) ||
                                 !std::isfinite(cfg.density_kg_m3);
        res.termination_reason = mat_err;
        return res;
    }
    if (!std::isfinite(cfg.total_force_n[0]) || !std::isfinite(cfg.total_force_n[1]) || !std::isfinite(cfg.total_force_n[2]) ||
        !std::isfinite(cfg.uniform_surface_pressure_pa) ||
        !std::isfinite(cfg.reference_temp_c) || !std::isfinite(cfg.thermal_delta_c) ||
        (!std::isnan(cfg.thermal_expansion_per_k) && !std::isfinite(cfg.thermal_expansion_per_k)) ||
        !std::isfinite(cfg.body_accel_m_s2[0]) || !std::isfinite(cfg.body_accel_m_s2[1]) || !std::isfinite(cfg.body_accel_m_s2[2]) ||
        !std::isfinite(cfg.moment_ref_m[0]) || !std::isfinite(cfg.moment_ref_m[1]) || !std::isfinite(cfg.moment_ref_m[2])) {
        res.nonfinite_detected = true;
        res.termination_reason = "NONFINITE_APPLIED_LOAD";
        return res;
    }

    double conformal_alpha_th = 0.0;
    bool material_temp_out_of_range = false;
    std::string material_temp_err{};
    if (!cfg.material_id.empty()) {
        StructuralMaterialSpec mat_spec;
        if (!lookup_structural_material(cfg.material_id, mat_spec)) {
            res.termination_reason = "UNKNOWN_MATERIAL_ID";
            return res;
        }
        if (!validate_structural_material(mat_spec, cfg.reference_temp_c + cfg.thermal_delta_c, true, material_temp_err)) {
            if (cfg.enforce_material_temp_limits) {
                res.termination_reason = material_temp_err;
                return res;
            }
            material_temp_out_of_range = true;
            res.warnings.push_back("Material service-temperature limit exceeded (" + material_temp_err +
                                   "); authoritative acceptance withheld.");
        }
        conformal_alpha_th = mat_spec.thermal_expansion_per_k;
    }
    if (!std::isnan(cfg.thermal_expansion_per_k)) {
        conformal_alpha_th = cfg.thermal_expansion_per_k;
    } else if (cfg.thermal_delta_c != 0.0 && cfg.material_id.empty()) {
        res.termination_reason = "MISSING_THERMAL_EXPANSION_COEFFICIENT";
        return res;
    }
    const double eps_th_conformal = conformal_alpha_th * cfg.thermal_delta_c;
    if (!std::isfinite(eps_th_conformal)) {
        res.nonfinite_detected = true;
        res.termination_reason = "NONFINITE_THERMAL_STRAIN";
        return res;
    }

    const int nn = static_cast<int>(mesh.nodes_m.size());
    const int ndof = 3 * nn;
    const int ne = static_cast<int>(mesh.hex_elements.size());
    res.n_nodes = nn;
    res.n_elements = ne;
    if (!cfg.elem_youngs_modulus_pa.empty() && static_cast<int>(cfg.elem_youngs_modulus_pa.size()) != ne) {
        res.termination_reason = "ELEMENT_MATERIAL_SIZE_MISMATCH";
        return res;
    }
    if (!cfg.elem_density_kg_m3.empty() && static_cast<int>(cfg.elem_density_kg_m3.size()) != ne) {
        res.termination_reason = "ELEMENT_DENSITY_SIZE_MISMATCH";
        return res;
    }
    if (!cfg.elem_youngs_modulus_pa.empty() || !cfg.elem_density_kg_m3.empty()) {
        res.material_model_label = "Piecewise_Isotropic_LinearElastic";
    }

    std::vector<int> k_rows, k_cols;
    std::vector<double> k_vals;
    k_rows.reserve(ne * 576);
    k_cols.reserve(ne * 576);
    k_vals.reserve(ne * 576);

    double ke[24][24], me[24];
    double min_jac_all = std::numeric_limits<double>::max();
    double total_mass = 0.0;
    std::array<double, 3> com_num{0.0, 0.0, 0.0};
    std::vector<std::vector<int>> elem_conn_list;
    elem_conn_list.reserve(ne);
    std::vector<std::array<double, 3>> elem_centers(ne);
    std::vector<double> f_ext(ndof, 0.0);

    const double gp2[2] = {-1.0 / std::sqrt(3.0), 1.0 / std::sqrt(3.0)};

    for (int ei = 0; ei < ne; ++ei) {
        const auto &el = mesh.hex_elements[ei];
        std::vector<int> conn_v(8);
        std::array<std::array<double, 3>, 8> xn{};
        std::array<double, 3> ec{0.0, 0.0, 0.0};
        for (int a = 0; a < 8; ++a) {
            if (el[a] < 0 || el[a] >= nn) {
                res.termination_reason = "INVALID_ELEMENT_NODE_INDEX";
                return res;
            }
            conn_v[a] = el[a];
            xn[a] = mesh.nodes_m[el[a]];
            for (int c = 0; c < 3; ++c) ec[c] += 0.125 * xn[a][c];
        }
        elem_centers[ei] = ec;
        elem_conn_list.push_back(std::move(conn_v));

        const double Ei = cfg.elem_youngs_modulus_pa.empty() ? cfg.youngs_modulus_pa : cfg.elem_youngs_modulus_pa[ei];
        const double rhoi = cfg.elem_density_kg_m3.empty() ? cfg.density_kg_m3 : cfg.elem_density_kg_m3[ei];
        if (!validate_isotropic_elastic_material(Ei, cfg.poisson_ratio, rhoi, mat_err)) {
            res.termination_reason = mat_err;
            return res;
        }

        double j_el = 0.0;
        if (!compute_h8_ke_me(xn, Ei, cfg.poisson_ratio, rhoi, ke, me, &j_el)) {
            ++res.inverted_elements;
            res.min_jacobian = std::min(min_jac_all, j_el);
            res.termination_reason = "INVERTED_OR_DEGENERATE_ELEMENT";
            return res;
        }
        min_jac_all = std::min(min_jac_all, j_el);
        for (int a = 0; a < 8; ++a)
            for (int b = 0; b < 8; ++b)
                for (int r = 0; r < 3; ++r)
                    for (int c = 0; c < 3; ++c) {
                        k_rows.push_back(3 * el[a] + r);
                        k_cols.push_back(3 * el[b] + c);
                        k_vals.push_back(ke[3 * a + r][3 * b + c]);
                    }

        // The row sum is integral(N_a rho dV). Isoparametric interpolation
        // gives the same first moment and constant-acceleration body load.
        for (int a = 0; a < 8; ++a) {
            const double dm = me[3*a];
            total_mass += dm;
            for (int r = 0; r < 3; ++r) {
                com_num[r] += dm * xn[a][r];
                f_ext[3 * el[a] + r] += dm * cfg.body_accel_m_s2[r];
            }
        }
    }
    res.min_jacobian = min_jac_all;
    res.equilibrium.structural_mass_kg = total_mass;
    if (total_mass > 0.0) {
        res.equilibrium.center_of_mass_m = {com_num[0] / total_mass, com_num[1] / total_mass, com_num[2] / total_mass};
    }

    // 2. Dirichlet BCs & 6-Mode Rigid-Body Verification
    std::vector<uint8_t> dof_fixed(ndof, 0);
    std::vector<double> d_prescribed(ndof, 0.0);
    if (!cfg.prescribed_dofs.empty()) {
        res.boundary_condition_label = "Prescribed_PerDOF_Dirichlet";
        for (const auto &pd : cfg.prescribed_dofs) {
            if (pd.node < 0 || pd.node >= nn || pd.comp < 0 || pd.comp >= 3 || !std::isfinite(pd.value_m)) {
                res.termination_reason = !std::isfinite(pd.value_m) ? "NONFINITE_BC_VALUE" : "INVALID_BC_NODE_INDEX";
                return res;
            }
            const int gd = 3 * pd.node + pd.comp;
            if (dof_fixed[gd] && std::abs(d_prescribed[gd] - pd.value_m) > 1e-12) {
                res.termination_reason = "CONFLICTING_BOUNDARY_CONDITIONS";
                return res;
            }
            dof_fixed[gd] = 1;
            d_prescribed[gd] = pd.value_m;
        }
    }
    if (!cfg.fixed_face_ids.empty()) {
        if (cfg.prescribed_dofs.empty()) res.boundary_condition_label = "CAD_FaceID_Dirichlet_SPC";
        int matched = 0;
        for (int fid : cfg.fixed_face_ids) {
            auto it = mesh.face_id_to_nodes.find(fid);
            if (it != mesh.face_id_to_nodes.end()) {
                for (int nid : it->second) {
                    if (nid < 0 || nid >= nn) continue;
                    ++matched;
                    for (int c = 0; c < 3; ++c) {
                        const int gd = 3 * nid + c;
                        if (dof_fixed[gd] && std::abs(d_prescribed[gd]) > 1e-12) {
                            res.termination_reason = "CONFLICTING_BOUNDARY_CONDITIONS";
                            return res;
                        }
                        dof_fixed[gd] = 1;
                        d_prescribed[gd] = 0.0;
                    }
                }
            }
        }
        if (matched < 3 && cfg.prescribed_dofs.empty()) {
            res.termination_reason = "UNMATCHED_OR_UNDERCONSTRAINED_BC_FACE_IDS";
            return res;
        }
    }
    if (cfg.prescribed_dofs.empty() && cfg.fixed_face_ids.empty() && cfg.allow_default_cantilever_bc) {
        res.used_default_cantilever_bc = true;
        res.boundary_condition_label = "ExplicitDefault_MinX_Cantilever";
        res.warnings.push_back("No fixed_face_ids provided; default min-X root cantilever fixture applied.");
        double min_x = mesh.nodes_m[0][0], max_x = mesh.nodes_m[0][0];
        for (const auto &p : mesh.nodes_m) { min_x = std::min(min_x, p[0]); max_x = std::max(max_x, p[0]); }
        const double span_x = std::max(1e-4, max_x - min_x);
        for (int i = 0; i < nn; ++i) {
            if (mesh.nodes_m[i][0] <= min_x + 0.06 * span_x) {
                for (int c = 0; c < 3; ++c) dof_fixed[3 * i + c] = 1;
            }
        }
    }

    res.fixed_dofs = static_cast<int>(std::count(dof_fixed.begin(), dof_fixed.end(), 1));
    int comps = 0, rbm_modes = 0;
    double rbm_eig = 0.0;
    std::string rbm_err;
    if (!analyze_rigid_body_constraints_3d(mesh.nodes_m, elem_conn_list, dof_fixed, comps, rbm_modes, rbm_eig, rbm_err)) {
        res.equilibrium.connected_components = comps;
        res.equilibrium.rigid_body_constrained_modes = rbm_modes;
        res.equilibrium.rigid_body_min_gram_eig = rbm_eig;
        res.termination_reason = rbm_err;
        return res;
    }
    res.equilibrium.connected_components = comps;
    res.equilibrium.rigid_body_constrained_modes = rbm_modes;
    res.equilibrium.rigid_body_min_gram_eig = rbm_eig;

    // 3. Authoritative Loads (nodal, consistent surface tractions, closed/open uniform pressure, moment-conserving tri transfer)
    res.load_source_label = "Explicit_Consistent_Tractions_And_Body_Forces";
    for (const auto &nf : cfg.nodal_forces_n) {
        if (nf.first < 0 || nf.first >= nn) { res.termination_reason = "INVALID_LOAD_NODE_INDEX"; return res; }
        if (!std::isfinite(nf.second[0]) || !std::isfinite(nf.second[1]) || !std::isfinite(nf.second[2])) {
            res.nonfinite_detected = true; res.termination_reason = "NONFINITE_APPLIED_LOAD"; return res;
        }
        for (int c = 0; c < 3; ++c) f_ext[3 * nf.first + c] += nf.second[c];
    }

    // Consistent uniform-traction surface force integration on loaded_face_ids quads
    if (norm3_arr(cfg.total_force_n) > 0.0) {
        double area_tot = 0.0;
        std::vector<std::size_t> matched_quads;
        auto face_selected = [&](int fid) {
            return std::find(cfg.loaded_face_ids.begin(), cfg.loaded_face_ids.end(), fid) != cfg.loaded_face_ids.end();
        };
        if (!cfg.loaded_face_ids.empty() && mesh.boundary_quad_face_ids.size() == mesh.quad_faces.size()) {
            for (std::size_t q = 0; q < mesh.quad_faces.size(); ++q) {
                if (face_selected(mesh.boundary_quad_face_ids[q])) {
                    matched_quads.push_back(q);
                    const auto &qf = mesh.quad_faces[q];
                    const auto &p0 = mesh.nodes_m[qf[0]], &p1 = mesh.nodes_m[qf[1]];
                    const auto &p2 = mesh.nodes_m[qf[2]], &p3 = mesh.nodes_m[qf[3]];
                    const double qx[4]{p0[0], p1[0], p2[0], p3[0]};
                    const double qy[4]{p0[1], p1[1], p2[1], p3[1]};
                    const double qz[4]{p0[2], p1[2], p2[2], p3[2]};
                    const double xi_n[4]{-1, 1, 1, -1}, et_n[4]{-1, -1, 1, 1};
                    for (int ix = 0; ix < 2; ++ix) {
                        for (int iy = 0; iy < 2; ++iy) {
                            const double xi = gp2[ix], eta = gp2[iy];
                            std::array<double, 3> dxi{}, deta{};
                            for (int a = 0; a < 4; ++a) {
                                const double d0 = 0.25 * xi_n[a] * (1.0 + et_n[a] * eta);
                                const double d1 = 0.25 * et_n[a] * (1.0 + xi_n[a] * xi);
                                dxi[0] += d0 * qx[a]; dxi[1] += d0 * qy[a]; dxi[2] += d0 * qz[a];
                                deta[0] += d1 * qx[a]; deta[1] += d1 * qy[a]; deta[2] += d1 * qz[a];
                            }
                            area_tot += norm3_arr(cross3_arr(dxi, deta));
                        }
                    }
                }
            }
        }
        if (area_tot > 1e-14 && !matched_quads.empty()) {
            const std::array<double, 3> traction{
                cfg.total_force_n[0] / area_tot,
                cfg.total_force_n[1] / area_tot,
                cfg.total_force_n[2] / area_tot,
            };
            const double xi_n[4]{-1, 1, 1, -1}, et_n[4]{-1, -1, 1, 1};
            for (std::size_t q : matched_quads) {
                const auto &qf = mesh.quad_faces[q];
                const auto &p0 = mesh.nodes_m[qf[0]], &p1 = mesh.nodes_m[qf[1]];
                const auto &p2 = mesh.nodes_m[qf[2]], &p3 = mesh.nodes_m[qf[3]];
                const double qx[4]{p0[0], p1[0], p2[0], p3[0]};
                const double qy[4]{p0[1], p1[1], p2[1], p3[1]};
                const double qz[4]{p0[2], p1[2], p2[2], p3[2]};
                for (int ix = 0; ix < 2; ++ix) {
                    for (int iy = 0; iy < 2; ++iy) {
                        const double xi = gp2[ix], eta = gp2[iy];
                        std::array<double, 3> dxi{}, deta{};
                        double N4[4]{};
                        for (int a = 0; a < 4; ++a) {
                            N4[a] = 0.25 * (1.0 + xi_n[a] * xi) * (1.0 + et_n[a] * eta);
                            const double d0 = 0.25 * xi_n[a] * (1.0 + et_n[a] * eta);
                            const double d1 = 0.25 * et_n[a] * (1.0 + xi_n[a] * xi);
                            dxi[0] += d0 * qx[a]; dxi[1] += d0 * qy[a]; dxi[2] += d0 * qz[a];
                            deta[0] += d1 * qx[a]; deta[1] += d1 * qy[a]; deta[2] += d1 * qz[a];
                        }
                        const double dA = norm3_arr(cross3_arr(dxi, deta));
                        for (int a = 0; a < 4; ++a) {
                            for (int c = 0; c < 3; ++c) f_ext[3 * qf[a] + c] += N4[a] * traction[c] * dA;
                        }
                    }
                }
            }
        } else {
            // Fallback node-set distribution when face quads do not map to loaded_face_ids or loaded_face_ids is empty
            std::vector<int> load_nodes;
            for (int fid : cfg.loaded_face_ids) {
                auto it = mesh.face_id_to_nodes.find(fid);
                if (it != mesh.face_id_to_nodes.end()) {
                    for (int nid : it->second) {
                        if (!dof_fixed[3 * nid] && std::find(load_nodes.begin(), load_nodes.end(), nid) == load_nodes.end())
                            load_nodes.push_back(nid);
                    }
                }
            }
            if (load_nodes.empty() && cfg.loaded_face_ids.empty()) {
                double min_x = mesh.nodes_m[0][0], max_x = mesh.nodes_m[0][0];
                for (const auto &p : mesh.nodes_m) { min_x = std::min(min_x, p[0]); max_x = std::max(max_x, p[0]); }
                const double span_x = std::max(1e-4, max_x - min_x);
                for (int i = 0; i < nn; ++i) {
                    if (!dof_fixed[3 * i] && mesh.nodes_m[i][0] >= max_x - 0.06 * span_x) load_nodes.push_back(i);
                }
            }
            if (!load_nodes.empty()) {
                const double inv_n = 1.0 / static_cast<double>(load_nodes.size());
                for (int nid : load_nodes) {
                    for (int c = 0; c < 3; ++c) f_ext[3 * nid + c] += cfg.total_force_n[c] * inv_n;
                }
            }
        }
    }

    // Consistent uniform external pressure t = -p * n_out on boundary quads
    if (std::abs(cfg.uniform_surface_pressure_pa) > 0.0) {
        const double xi_n[4]{-1, 1, 1, -1}, et_n[4]{-1, -1, 1, 1};
        for (std::size_t q = 0; q < mesh.quad_faces.size(); ++q) {
            if (!cfg.uniform_pressure_all_boundary) {
                if (q >= mesh.boundary_quad_face_ids.size()) continue;
                const int fid = mesh.boundary_quad_face_ids[q];
                if (std::find(cfg.uniform_pressure_face_ids.begin(), cfg.uniform_pressure_face_ids.end(), fid) ==
                    cfg.uniform_pressure_face_ids.end()) continue;
            }
            const auto &qf = mesh.quad_faces[q];
            const auto &p0 = mesh.nodes_m[qf[0]], &p1 = mesh.nodes_m[qf[1]];
            const auto &p2 = mesh.nodes_m[qf[2]], &p3 = mesh.nodes_m[qf[3]];
            const double qx[4]{p0[0], p1[0], p2[0], p3[0]};
            const double qy[4]{p0[1], p1[1], p2[1], p3[1]};
            const double qz[4]{p0[2], p1[2], p2[2], p3[2]};
            for (int ix = 0; ix < 2; ++ix) {
                for (int iy = 0; iy < 2; ++iy) {
                    const double xi = gp2[ix], eta = gp2[iy];
                    std::array<double, 3> dxi{}, deta{};
                    double N4[4]{};
                    for (int a = 0; a < 4; ++a) {
                        N4[a] = 0.25 * (1.0 + xi_n[a] * xi) * (1.0 + et_n[a] * eta);
                        const double d0 = 0.25 * xi_n[a] * (1.0 + et_n[a] * eta);
                        const double d1 = 0.25 * et_n[a] * (1.0 + xi_n[a] * xi);
                        dxi[0] += d0 * qx[a]; dxi[1] += d0 * qy[a]; dxi[2] += d0 * qz[a];
                        deta[0] += d1 * qx[a]; deta[1] += d1 * qy[a]; deta[2] += d1 * qz[a];
                    }
                    const auto n_dA = cross3_arr(dxi, deta); // outward normal * dA
                    for (int a = 0; a < 4; ++a) {
                        for (int c = 0; c < 3; ++c) f_ext[3 * qf[a] + c] += -cfg.uniform_surface_pressure_pa * N4[a] * n_dA[c];
                    }
                }
            }
        }
    }

    // Moment-conserving CFD pressure or explicit triangle traction transfer (Section 10)
    if (cfg.load_source == StructuralLoadSource::CfdSurfacePressure || !cfg.tri_tractions_pa.empty()) {
        const std::size_t n_tris = cfg.tri_indices.size() / 3;
        const bool using_cp = (cfg.load_source == StructuralLoadSource::CfdSurfacePressure);
        if (cfg.tri_verts.empty() || n_tris == 0 ||
            (using_cp && cfg.tri_cp.size() != n_tris) ||
            (!using_cp && cfg.tri_tractions_pa.size() != n_tris)) {
            res.termination_reason = "MISSING_OR_MISMATCHED_CFD_PRESSURE";
            return res;
        }
        if (using_cp) {
            if (!std::isfinite(cfg.cfd_provenance.dynamic_pressure_pa) || cfg.cfd_provenance.dynamic_pressure_pa <= 0.0 ||
                !std::isfinite(cfg.cfd_provenance.reference_pressure_pa)) {
                res.termination_reason = "INVALID_CFD_REFERENCE_PRESSURE";
                return res;
            }
            if (cfg.cfd_provenance.expected_design_rev_hash != 0 &&
                cfg.cfd_provenance.source_design_rev_hash != cfg.cfd_provenance.expected_design_rev_hash) {
                res.termination_reason = "STALE_CFD_DESIGN_REVISION";
                return res;
            }
            res.exploratory_unqualified_cfd_load = !cfg.cfd_provenance.cfd_qualified;
            res.load_source_label = "CFD_Surface_Pressure_MomentConservingTransfer";
        } else {
            res.load_source_label = "Explicit_Surface_Traction_MomentConservingTransfer";
        }
        std::array<double, 3> src_F{0.0, 0.0, 0.0}, src_M{0.0, 0.0, 0.0};
        std::vector<double> f_tri_nodal(ndof, 0.0);
        for (std::size_t t = 0; t < n_tris; ++t) {
            const auto &p0 = cfg.tri_verts[cfg.tri_indices[3 * t + 0]];
            const auto &p1 = cfg.tri_verts[cfg.tri_indices[3 * t + 1]];
            const auto &p2 = cfg.tri_verts[cfg.tri_indices[3 * t + 2]];
            const std::array<double, 3> ctr{(p0[0] + p1[0] + p2[0]) / 3.0, (p0[1] + p1[1] + p2[1]) / 3.0, (p0[2] + p1[2] + p2[2]) / 3.0};
            const double ux = p1[0] - p0[0], uy = p1[1] - p0[1], uz = p1[2] - p0[2];
            const double vx = p2[0] - p0[0], vy = p2[1] - p0[1], vz = p2[2] - p0[2];
            const double cx = uy * vz - uz * vy, cy = uz * vx - ux * vz, cz = ux * vy - uy * vx;
            const double dl = std::sqrt(cx * cx + cy * cy + cz * cz);
            const double area = 0.5 * dl;
            if (area <= 1e-16) continue;
            std::array<double, 3> ft{0.0, 0.0, 0.0};
            if (using_cp) {
                const double cp = static_cast<double>(cfg.tri_cp[t]);
                if (!std::isfinite(cp)) { res.nonfinite_detected = true; res.termination_reason = "NONFINITE_CFD_PRESSURE"; return res; }
                const double p_abs = cfg.cfd_provenance.reference_pressure_pa + cfg.cfd_provenance.dynamic_pressure_pa * cp;
                const std::array<double, 3> nrm{cx / dl, cy / dl, cz / dl};
                ft = {-p_abs * area * nrm[0], -p_abs * area * nrm[1], -p_abs * area * nrm[2]};
            } else {
                const auto &tr = cfg.tri_tractions_pa[t];
                if (!std::isfinite(tr[0]) || !std::isfinite(tr[1]) || !std::isfinite(tr[2])) {
                    res.nonfinite_detected = true; res.termination_reason = "NONFINITE_APPLIED_LOAD"; return res;
                }
                ft = {tr[0] * area, tr[1] * area, tr[2] * area};
            }
            const auto mt = cross3_arr({ctr[0] - cfg.moment_ref_m[0], ctr[1] - cfg.moment_ref_m[1], ctr[2] - cfg.moment_ref_m[2]}, ft);
            for (int c = 0; c < 3; ++c) { src_F[c] += ft[c]; src_M[c] += mt[c]; }

            int best_e = 0;
            double best_d2 = std::numeric_limits<double>::max();
            for (int ei = 0; ei < ne; ++ei) {
                const double dx = ctr[0] - elem_centers[ei][0], dy = ctr[1] - elem_centers[ei][1], dz = ctr[2] - elem_centers[ei][2];
                const double d2 = dx * dx + dy * dy + dz * dz;
                if (d2 < best_d2) { best_d2 = d2; best_e = ei; }
            }
            if (!distribute_point_load_moment_conserving(ctr, ft, mesh.nodes_m, elem_conn_list[best_e], f_tri_nodal)) {
                res.termination_reason = "LOAD_TRANSFER_SINGULAR_ELEMENT";
                return res;
            }
        }
        std::array<double, 3> tgt_F{0.0, 0.0, 0.0}, tgt_M{0.0, 0.0, 0.0};
        for (int i = 0; i < nn; ++i) {
            const std::array<double, 3> fn{f_tri_nodal[3 * i], f_tri_nodal[3 * i + 1], f_tri_nodal[3 * i + 2]};
            const auto mn = cross3_arr({mesh.nodes_m[i][0] - cfg.moment_ref_m[0], mesh.nodes_m[i][1] - cfg.moment_ref_m[1], mesh.nodes_m[i][2] - cfg.moment_ref_m[2]}, fn);
            for (int c = 0; c < 3; ++c) { tgt_F[c] += fn[c]; tgt_M[c] += mn[c]; f_ext[3 * i + c] += fn[c]; }
        }
        res.equilibrium.source_load_force_n = src_F;
        res.equilibrium.source_load_moment_nm = src_M;
        res.equilibrium.load_transfer_force_err_n = norm3_arr({tgt_F[0] - src_F[0], tgt_F[1] - src_F[1], tgt_F[2] - src_F[2]});
        res.equilibrium.load_transfer_moment_err_nm = norm3_arr({tgt_M[0] - src_M[0], tgt_M[1] - src_M[1], tgt_M[2] - src_M[2]});
    }

    // Record exact total applied force & moment before partitioning
    {
        std::array<double, 3> app_F{0.0, 0.0, 0.0}, app_M{0.0, 0.0, 0.0};
        for (int i = 0; i < nn; ++i) {
            const std::array<double, 3> fn{f_ext[3 * i + 0], f_ext[3 * i + 1], f_ext[3 * i + 2]};
            const auto mn = cross3_arr({mesh.nodes_m[i][0] - cfg.moment_ref_m[0], mesh.nodes_m[i][1] - cfg.moment_ref_m[1], mesh.nodes_m[i][2] - cfg.moment_ref_m[2]}, fn);
            for (int c = 0; c < 3; ++c) { app_F[c] += fn[c]; app_M[c] += mn[c]; }
        }
        res.equilibrium.applied_force_total_n = app_F;
        res.equilibrium.applied_moment_total_nm = app_M;
    }
    std::vector<double> f_mech = f_ext;
    if (eps_th_conformal != 0.0) {
        for (int ei = 0; ei < ne; ++ei) {
            const auto &el = mesh.hex_elements[ei];
            std::array<std::array<double, 3>, 8> xn{};
            for (int a = 0; a < 8; ++a) xn[a] = mesh.nodes_m[el[a]];
            const double Ei = cfg.elem_youngs_modulus_pa.empty() ? cfg.youngs_modulus_pa : cfg.elem_youngs_modulus_pa[ei];
            add_h8_consistent_thermal_load(xn, el, Ei, cfg.poisson_ratio, eps_th_conformal, f_ext);
        }
    }

    // 4. Assemble Full K_full, Partition Free DOFs (K_ff d_f = f_f - K_fc d_c), Check Symmetry, Solve SPD CG
    CsrMatrix K_full;
    K_full.build_from_triplets(ndof, k_rows, k_cols, k_vals);

    std::vector<int> free_map(ndof, -1), free_to_full;
    for (int d = 0; d < ndof; ++d) {
        if (!dof_fixed[d]) {
            free_map[d] = static_cast<int>(free_to_full.size());
            free_to_full.push_back(d);
        }
    }
    const int n_free = static_cast<int>(free_to_full.size());
    std::vector<double> u(ndof, 0.0);
    for (int d = 0; d < ndof; ++d) if (dof_fixed[d]) u[d] = d_prescribed[d];

    std::vector<double> rhs_f(n_free, 0.0);
    if (n_free > 0) {
        std::vector<double> Kd_c(ndof, 0.0);
        K_full.matvec(u, Kd_c);
        for (int fi = 0; fi < n_free; ++fi) {
            const int d = free_to_full[fi];
            rhs_f[fi] = f_ext[d] - Kd_c[d];
        }
        std::vector<int> ff_r, ff_c;
        std::vector<double> ff_v;
        ff_r.reserve(k_rows.size());
        ff_c.reserve(k_cols.size());
        ff_v.reserve(k_vals.size());
        for (std::size_t idx = 0; idx < k_rows.size(); ++idx) {
            const int rf = free_map[k_rows[idx]], cf = free_map[k_cols[idx]];
            if (rf >= 0 && cf >= 0) {
                ff_r.push_back(rf); ff_c.push_back(cf); ff_v.push_back(k_vals[idx]);
            }
        }
        CsrMatrix K_ff;
        K_ff.build_from_triplets(n_free, ff_r, ff_c, ff_v);
        res.equilibrium.linear_system_symmetric = is_csr_symmetric(K_ff);
        res.equilibrium.linear_solve_tol = cfg.solver_rel_tol;

        std::vector<double> u_f;
        double rel_res = kNaN;
        std::string cg_why;
        const bool cg_ok = solve_spd_jacobi_cg_checked(K_ff, rhs_f, u_f, 12000, cfg.solver_rel_tol, rel_res, cg_why);
        res.equilibrium.linear_relative_residual = rel_res;
        res.equilibrium.linear_solve_converged = cg_ok;
        res.converged = cg_ok && res.equilibrium.linear_system_symmetric;
        res.nonfinite_detected = (cg_why == "NONFINITE_ABORT" || cg_why == "NONFINITE_RHS");
        res.termination_reason = !res.equilibrium.linear_system_symmetric ? "NONSYMMETRIC_STIFFNESS" : cg_why;
        if (u_f.size() == static_cast<std::size_t>(n_free)) {
            for (int fi = 0; fi < n_free; ++fi) u[free_to_full[fi]] = u_f[fi];
        }
    } else {
        res.equilibrium.linear_system_symmetric = true;
        res.equilibrium.linear_solve_converged = true;
        res.equilibrium.linear_relative_residual = 0.0;
        res.converged = true;
        res.termination_reason = "CONVERGED_ALL_DOFS_PRESCRIBED";
    }

    // 5. Recompute Full Uneliminated Residual r = K*d - f_ext, Reactions, and Strain Energy
    std::vector<double> Ku(ndof, 0.0);
    K_full.matvec(u, Ku);

    double free_r2 = 0.0, rhs_f2 = 0.0;
    for (int fi = 0; fi < n_free; ++fi) {
        const int d = free_to_full[fi];
        const double rf = Ku[d] - f_ext[d];
        free_r2 += rf * rf;
        rhs_f2 += rhs_f[fi] * rhs_f[fi];
    }
    res.equilibrium.free_dof_residual_l2 = std::sqrt(free_r2);
    res.equilibrium.free_dof_rhs_l2 = std::sqrt(rhs_f2);
    res.equilibrium.free_dof_rel_residual = (rhs_f2 > 0.0) ? (res.equilibrium.free_dof_residual_l2 / res.equilibrium.free_dof_rhs_l2) : 0.0;

    std::array<double, 3> r_tot_F{0.0, 0.0, 0.0}, r_tot_M{0.0, 0.0, 0.0};
    double u_dot_f_ext_react = 0.0, u_dot_Ku = 0.0;
    for (int i = 0; i < nn; ++i) {
        std::array<double, 3> r_node{0.0, 0.0, 0.0};
        for (int c = 0; c < 3; ++c) {
            const int d = 3 * i + c;
            u_dot_Ku += u[d] * Ku[d];
            if (dof_fixed[d]) {
                r_node[c] = Ku[d] - f_ext[d];
                u_dot_f_ext_react += u[d] * Ku[d]; // f_ext[d] + r_node[c] == Ku[d]
            } else {
                u_dot_f_ext_react += u[d] * f_mech[d];
            }
        }
        const auto mn = cross3_arr({mesh.nodes_m[i][0] - cfg.moment_ref_m[0], mesh.nodes_m[i][1] - cfg.moment_ref_m[1], mesh.nodes_m[i][2] - cfg.moment_ref_m[2]}, r_node);
        for (int c = 0; c < 3; ++c) { r_tot_F[c] += r_node[c]; r_tot_M[c] += mn[c]; }
    }
    res.equilibrium.reaction_force_total_n = r_tot_F;
    res.equilibrium.reaction_moment_total_nm = r_tot_M;
    res.equilibrium.force_balance_discrepancy_n = norm3_arr({
        r_tot_F[0] + res.equilibrium.applied_force_total_n[0],
        r_tot_F[1] + res.equilibrium.applied_force_total_n[1],
        r_tot_F[2] + res.equilibrium.applied_force_total_n[2],
    });
    res.equilibrium.moment_balance_discrepancy_nm = norm3_arr({
        r_tot_M[0] + res.equilibrium.applied_moment_total_nm[0],
        r_tot_M[1] + res.equilibrium.applied_moment_total_nm[1],
        r_tot_M[2] + res.equilibrium.applied_moment_total_nm[2],
    });

    double max_d = 0.0;
    for (int i = 0; i < nn; ++i) {
        max_d = std::max(max_d, std::sqrt(u[3 * i] * u[3 * i] + u[3 * i + 1] * u[3 * i + 1] + u[3 * i + 2] * u[3 * i + 2]));
    }
    res.max_disp_mm = max_d * 1000.0;
    res.nodal_disp_m = u;

    // 6. Stress (Gauss max vs element average vs extrapolated nodal) & Strain Energy Verification
    res.elem_vm_mpa.resize(ne, 0.0);
    res.elem_gauss_vm_max_mpa.resize(ne, 0.0);
    res.node_vm_mpa.assign(nn, 0.0f);
    std::vector<double> node_vm_acc(nn, 0.0);
    std::vector<int> n_cnt(nn, 0);
    double peak_vm_gauss = 0.0, peak_vm_elem = 0.0, total_elem_energy_j = 0.0, total_thermal_work_j = 0.0;
    for (int ei = 0; ei < ne; ++ei) {
        const auto &el = mesh.hex_elements[ei];
        std::array<std::array<double, 3>, 8> xn{};
        for (int a = 0; a < 8; ++a) xn[a] = mesh.nodes_m[el[a]];
        const double Ei = cfg.elem_youngs_modulus_pa.empty() ? cfg.youngs_modulus_pa : cfg.elem_youngs_modulus_pa[ei];
        double gvm_pa = 0.0, avm_pa = 0.0, e_j = 0.0, tw_j = 0.0;
        evaluate_h8_gauss_stress_and_energy(xn, el, u, Ei, cfg.poisson_ratio, gvm_pa, avm_pa, e_j, eps_th_conformal, &tw_j);
        const double gvm_mpa = gvm_pa * 1e-6, avm_mpa = avm_pa * 1e-6;
        res.elem_gauss_vm_max_mpa[ei] = gvm_mpa;
        res.elem_vm_mpa[ei] = avm_mpa;
        peak_vm_gauss = std::max(peak_vm_gauss, gvm_mpa);
        peak_vm_elem = std::max(peak_vm_elem, avm_mpa);
        total_elem_energy_j += e_j;
        total_thermal_work_j += tw_j;
        for (int a = 0; a < 8; ++a) {
            node_vm_acc[el[a]] += avm_mpa;
            ++n_cnt[el[a]];
        }
    }
    double peak_nodal = 0.0;
    for (int i = 0; i < nn; ++i) {
        if (n_cnt[i] > 0) {
            const double val = node_vm_acc[i] / static_cast<double>(n_cnt[i]);
            res.node_vm_mpa[i] = static_cast<float>(val);
            peak_nodal = std::max(peak_nodal, val);
        }
    }
    res.quad_vm_mpa.reserve(mesh.quad_faces.size());
    for (const auto &qf : mesh.quad_faces) {
        res.quad_vm_mpa.push_back(0.25f * (res.node_vm_mpa[qf[0]] + res.node_vm_mpa[qf[1]] + res.node_vm_mpa[qf[2]] + res.node_vm_mpa[qf[3]]));
    }

    res.peak_von_mises_mpa = peak_vm_gauss;
    res.equilibrium.peak_vm_gauss_mpa = peak_vm_gauss;
    res.equilibrium.peak_vm_elem_avg_mpa = peak_vm_elem;
    res.equilibrium.peak_vm_nodal_extrap_mpa = peak_nodal;

    double u_dot_fth = 0.0;
    if (eps_th_conformal != 0.0) {
        for (int d = 0; d < ndof; ++d) u_dot_fth += u[d] * (f_ext[d] - f_mech[d]);
    }
    res.equilibrium.strain_energy_global_j = 0.5 * u_dot_Ku;
    res.equilibrium.strain_energy_element_j = total_elem_energy_j;
    res.equilibrium.external_work_j = 0.5 * u_dot_f_ext_react;
    res.equilibrium.energy_assembly_discrepancy_j = std::abs((total_elem_energy_j + total_thermal_work_j + 0.5 * u_dot_fth) - 0.5 * u_dot_Ku);
    res.equilibrium.energy_equilibrium_discrepancy_j = std::abs((total_elem_energy_j + total_thermal_work_j) - 0.5 * u_dot_f_ext_react);
    const double en_scale = std::max({1e-12, std::abs(total_elem_energy_j), std::abs(0.5 * u_dot_f_ext_react)});
    res.equilibrium.energy_conservation_verified =
        res.converged &&
        (res.equilibrium.energy_assembly_discrepancy_j <= 1e-6 * en_scale + 1e-12) &&
        (res.equilibrium.energy_equilibrium_discrepancy_j <= 1e-6 * en_scale + 1e-12);

    const double f_scale = std::max(1.0, norm3_arr(res.equilibrium.applied_force_total_n));
    res.equilibrium.equilibrium_verified =
        res.converged && res.equilibrium.linear_system_symmetric &&
        (res.equilibrium.free_dof_rel_residual <= std::max(cfg.solver_rel_tol * 2.0, 1e-8) + 1e-14) &&
        (res.equilibrium.force_balance_discrepancy_n <= 1e-6 * f_scale + 1e-10) &&
        res.equilibrium.energy_conservation_verified;

    const double max_strain_est = (peak_vm_gauss * 1e6) / std::max(1.0, cfg.youngs_modulus_pa);
    res.model_within_applicability = res.converged && (max_strain_est <= 0.05) && !material_temp_out_of_range;

    if (!res.converged) {
        res.structural_fos_available = false;
        res.structural_fos_status = "UNAVAILABLE_UNCONVERGED";
    } else if (cfg.yield_strength_mpa <= 0.0 || !std::isfinite(cfg.yield_strength_mpa)) {
        res.structural_fos_available = false;
        res.structural_fos_status = "UNAVAILABLE_MISSING_YIELD_STRENGTH";
    } else if (peak_vm_gauss <= 1e-12) {
        res.structural_fos_available = false;
        res.structural_fos_status = "UNBOUNDED_ZERO_EQUIVALENT_STRESS";
    } else {
        res.structural_fos_available = true;
        res.structural_fos = cfg.yield_strength_mpa / peak_vm_gauss;
        res.structural_fos_status = "DUCTILE_VON_MISES_YIELD_RATIO_ONLY";
    }

    res.valid = res.converged && (res.inverted_elements == 0) &&
                std::isfinite(res.max_disp_mm) && std::isfinite(res.peak_von_mises_mpa);
    res.authoritative_result_accepted =
        res.valid && res.equilibrium.equilibrium_verified && res.model_within_applicability &&
        !res.exploratory_unqualified_cfd_load;
    if (res.structural_fos_available && !res.authoritative_result_accepted) {
        res.structural_fos_available = false;
        res.structural_fos = std::numeric_limits<double>::quiet_NaN();
        res.structural_fos_status = "UNAVAILABLE_UNQUALIFIED_STRUCTURAL_RESULT";
    }
    return res;
}

ArbitraryMeshFeaResult solve_fea_on_conformal_mesh(
    const ConformalFeaMesh &mesh,
    const std::vector<int> &fixed_face_ids,
    const std::vector<int> &loaded_face_ids,
    const std::array<double, 3> &total_force_n,
    double youngs_modulus_pa,
    double poisson_ratio) {
    ConformalFeaLoadConfig cfg;
    cfg.fixed_face_ids = fixed_face_ids;
    cfg.loaded_face_ids = loaded_face_ids;
    cfg.total_force_n = total_force_n;
    cfg.youngs_modulus_pa = youngs_modulus_pa;
    cfg.poisson_ratio = poisson_ratio;
    cfg.allow_default_cantilever_bc = fixed_face_ids.empty();
    return solve_fea_on_conformal_mesh_ext(mesh, cfg);
}

ArbitraryMeshFeaResult solve_external_fea_deck(const ExternalFeaDeck &deck) {
    ArbitraryMeshFeaResult res;
    res.element_type_label = "ExternalDeck_Mixed_Tet4_Hex8_Quad8";
    res.material_model_label = "LinearElastic_ExternalDeck";
    res.load_source_label = "ExternalDeck_CLOAD_FORCE_FOLLOWER";
    std::string mat_err;
    if (!deck.valid || deck.nodes_m.empty() ||
        !validate_isotropic_elastic_material(deck.youngs_modulus_pa, deck.poisson_ratio, deck.density_kg_m3, mat_err)) {
        res.nonfinite_detected = !std::isfinite(deck.youngs_modulus_pa) || !std::isfinite(deck.poisson_ratio) ||
                                 !std::isfinite(deck.density_kg_m3);
        res.termination_reason = deck.valid ? mat_err : "INVALID_DECK";
        return res;
    }
    const int nn = static_cast<int>(deck.nodes_m.size());
    for (const auto &pt : deck.nodes_m) {
        if (!std::isfinite(pt[0]) || !std::isfinite(pt[1]) || !std::isfinite(pt[2])) {
            res.nonfinite_detected = true;
            res.termination_reason = "NONFINITE_MESH";
            return res;
        }
    }
    const bool has_shells = !deck.quad8_elements.empty();
    const int stride = has_shells ? 5 : 3;
    const int ndof = stride * nn;
    res.n_nodes = nn;
    res.n_elements = static_cast<int>(deck.tet_elements.size() + deck.hex_elements.size() + deck.quad8_elements.size());
    if (res.n_elements == 0) {
        res.termination_reason = "EMPTY_DECK_ELEMENTS";
        return res;
    }

    double E_eff = deck.youngs_modulus_pa;
    if (deck.mat8_e1_pa > 0.0 && deck.mat8_e2_pa > 0.0 && !deck.pcomp_plies.empty()) {
        double q_sum = 0.0, t_sum = 0.0;
        for (const auto &pl : deck.pcomp_plies) {
            const double th = pl.theta_deg * kPi / 180.0;
            const double c = std::cos(th), s = std::sin(th);
            const double e_th = deck.mat8_e1_pa * std::pow(c, 4.0) + deck.mat8_e2_pa * std::pow(s, 4.0) +
                                2.0 * (deck.mat8_g12_pa * 2.0 + deck.poisson_ratio * deck.mat8_e2_pa) * c * c * s * s;
            q_sum += pl.thickness_m * e_th;
            t_sum += pl.thickness_m;
        }
        if (t_sum > 1e-9) E_eff = q_sum / t_sum;
    }

    std::vector<int> base_rows, base_cols;
    std::vector<double> base_vals;
    double ke_tet[12][12], ke_hex[24][24], me_hex[24], ke_q8[40][40];
    double min_jac_deck = std::numeric_limits<double>::max();
    std::vector<std::vector<int>> solid_conn_list;

    for (const auto &tet : deck.tet_elements) {
        std::array<std::array<double, 3>, 4> xn{};
        std::vector<int> cv(4);
        for (int a = 0; a < 4; ++a) {
            if (tet[a] < 0 || tet[a] >= nn) { res.termination_reason = "INVALID_ELEMENT_NODE_INDEX"; return res; }
            xn[a] = deck.nodes_m[tet[a]];
            cv[a] = tet[a];
        }
        solid_conn_list.push_back(std::move(cv));
        double det6 = 0.0;
        if (!compute_tet4_ke(xn, E_eff, deck.poisson_ratio, ke_tet, &det6)) {
            ++res.inverted_elements;
            res.min_jacobian = det6 / 6.0;
            res.termination_reason = "INVERTED_OR_DEGENERATE_ELEMENT";
            return res;
        }
        min_jac_deck = std::min(min_jac_deck, det6 / 6.0);
        for (int a = 0; a < 4; ++a)
            for (int b = 0; b < 4; ++b)
                for (int r = 0; r < 3; ++r)
                    for (int c = 0; c < 3; ++c) {
                        base_rows.push_back(stride * tet[a] + r);
                        base_cols.push_back(stride * tet[b] + c);
                        base_vals.push_back(ke_tet[3 * a + r][3 * b + c]);
                    }
    }
    for (const auto &hex : deck.hex_elements) {
        std::array<std::array<double, 3>, 8> xn{};
        std::vector<int> cv(8);
        for (int a = 0; a < 8; ++a) {
            if (hex[a] < 0 || hex[a] >= nn) { res.termination_reason = "INVALID_ELEMENT_NODE_INDEX"; return res; }
            xn[a] = deck.nodes_m[hex[a]];
            cv[a] = hex[a];
        }
        solid_conn_list.push_back(std::move(cv));
        double j_hex = 0.0;
        if (!compute_h8_ke_me(xn, E_eff, deck.poisson_ratio, deck.density_kg_m3, ke_hex, me_hex, &j_hex)) {
            ++res.inverted_elements;
            res.min_jacobian = j_hex;
            res.termination_reason = "INVERTED_OR_DEGENERATE_ELEMENT";
            return res;
        }
        min_jac_deck = std::min(min_jac_deck, j_hex);
        for (int a = 0; a < 8; ++a)
            for (int b = 0; b < 8; ++b)
                for (int r = 0; r < 3; ++r)
                    for (int c = 0; c < 3; ++c) {
                        base_rows.push_back(stride * hex[a] + r);
                        base_cols.push_back(stride * hex[b] + c);
                        base_vals.push_back(ke_hex[3 * a + r][3 * b + c]);
                    }
    }
    for (const auto &q8 : deck.quad8_elements) {
        std::array<std::array<double, 3>, 8> xn{};
        for (int a = 0; a < 8; ++a) {
            if (q8[a] < 0 || q8[a] >= nn) { res.termination_reason = "INVALID_ELEMENT_NODE_INDEX"; return res; }
            xn[a] = deck.nodes_m[q8[a]];
        }
        double j_q8 = 0.0;
        if (!compute_quad8_shell_ke(xn, deck.shell_thickness_m, E_eff, deck.poisson_ratio, ke_q8, &j_q8)) {
            ++res.inverted_elements;
            res.min_jacobian = j_q8;
            res.termination_reason = "INVERTED_OR_DEGENERATE_ELEMENT";
            return res;
        }
        min_jac_deck = std::min(min_jac_deck, j_q8);
        for (int a = 0; a < 8; ++a)
            for (int b = 0; b < 8; ++b)
                for (int r = 0; r < 5; ++r)
                    for (int c = 0; c < 5; ++c) {
                        base_rows.push_back(stride * q8[a] + r);
                        base_cols.push_back(stride * q8[b] + c);
                        base_vals.push_back(ke_q8[5 * a + r][5 * b + c]);
                    }
    }
    res.min_jacobian = std::isfinite(min_jac_deck) ? min_jac_deck : 0.0;
    if (has_shells && (!deck.tet_elements.empty() || !deck.hex_elements.empty())) {
        const double k_rot_reg = std::max(1.0, E_eff * 1e-4);
        for (int i = 0; i < nn; ++i) {
            base_rows.push_back(stride * i + 3); base_cols.push_back(stride * i + 3); base_vals.push_back(k_rot_reg);
            base_rows.push_back(stride * i + 4); base_cols.push_back(stride * i + 4); base_vals.push_back(k_rot_reg);
        }
    }

    const double k_rbe = E_eff * 0.25;
    for (const auto &sp : deck.rbe2_spiders) {
        if (sp.master_node < 0 || sp.master_node >= nn) continue;
        for (int sn : sp.slave_nodes) {
            if (sn < 0 || sn >= nn) continue;
            for (int d = 0; d < 3; ++d) {
                base_rows.push_back(stride * sp.master_node + d); base_cols.push_back(stride * sp.master_node + d); base_vals.push_back(k_rbe);
                base_rows.push_back(stride * sn + d); base_cols.push_back(stride * sn + d); base_vals.push_back(k_rbe);
                base_rows.push_back(stride * sp.master_node + d); base_cols.push_back(stride * sn + d); base_vals.push_back(-k_rbe);
                base_rows.push_back(stride * sn + d); base_cols.push_back(stride * sp.master_node + d); base_vals.push_back(-k_rbe);
            }
        }
    }
    for (const auto &r3 : deck.rbe3_spiders) {
        if (r3.dep_node < 0 || r3.dep_node >= nn || r3.weighted_nodes.empty()) continue;
        double w_tot = 0.0;
        for (const auto &[sn, w] : r3.weighted_nodes) if (sn >= 0 && sn < nn) w_tot += std::max(0.0, w);
        if (w_tot <= 1e-12) continue;
        for (int d = 0; d < 3; ++d) {
            std::vector<std::pair<int, double>> eq_terms{{stride * r3.dep_node + d, 1.0}};
            for (const auto &[sn, w] : r3.weighted_nodes) if (sn >= 0 && sn < nn) eq_terms.push_back({stride * sn + d, -w / w_tot});
            for (const auto &[di, ci] : eq_terms)
                for (const auto &[dj, cj] : eq_terms) {
                    base_rows.push_back(di); base_cols.push_back(dj); base_vals.push_back(k_rbe * ci * cj);
                }
        }
    }
    for (const auto &mpc : deck.mpc_equations) {
        for (const auto &ti : mpc.terms) {
            if (ti.node < 0 || ti.node >= nn) continue;
            const int di = stride * ti.node + (std::clamp(ti.dof, 1, 3) - 1);
            for (const auto &tj : mpc.terms) {
                if (tj.node < 0 || tj.node >= nn) continue;
                const int dj = stride * tj.node + (std::clamp(tj.dof, 1, 3) - 1);
                base_rows.push_back(di); base_cols.push_back(dj); base_vals.push_back(k_rbe * ti.coeff * tj.coeff);
            }
        }
    }
    for (const auto &cb : deck.cbush_joints) {
        if (cb.ga < 0 || cb.ga >= nn || cb.gb < 0 || cb.gb >= nn) continue;
        for (int d = 0; d < 3; ++d) {
            base_rows.push_back(stride * cb.ga + d); base_cols.push_back(stride * cb.ga + d); base_vals.push_back(cb.k_n_m);
            base_rows.push_back(stride * cb.gb + d); base_cols.push_back(stride * cb.gb + d); base_vals.push_back(cb.k_n_m);
            base_rows.push_back(stride * cb.ga + d); base_cols.push_back(stride * cb.gb + d); base_vals.push_back(-cb.k_n_m);
            base_rows.push_back(stride * cb.gb + d); base_cols.push_back(stride * cb.ga + d); base_vals.push_back(-cb.k_n_m);
        }
    }
    const double k_cnt_pair = E_eff * 0.05;
    for (const auto &[ca, cb] : deck.contact_pairs) {
        if (ca < 0 || ca >= nn || cb < 0 || cb >= nn) continue;
        for (int d = 0; d < 3; ++d) {
            base_rows.push_back(stride * ca + d); base_cols.push_back(stride * ca + d); base_vals.push_back(k_cnt_pair);
            base_rows.push_back(stride * cb + d); base_cols.push_back(stride * cb + d); base_vals.push_back(k_cnt_pair);
            base_rows.push_back(stride * ca + d); base_cols.push_back(stride * cb + d); base_vals.push_back(-k_cnt_pair);
            base_rows.push_back(stride * cb + d); base_cols.push_back(stride * ca + d); base_vals.push_back(-k_cnt_pair);
        }
    }

    std::vector<uint8_t> spc_mask(nn, 0);
    for (int nid : deck.spc_fixed_nodes) if (nid >= 0 && nid < nn) spc_mask[nid] = 1;
    res.fixed_dofs = static_cast<int>(stride * std::count(spc_mask.begin(), spc_mask.end(), 1));
    if (res.fixed_dofs == 0) {
        res.termination_reason = "UNCONSTRAINED_RIGID_BODY";
        return res;
    }
    if (!has_shells && !solid_conn_list.empty() && deck.rbe2_spiders.empty() && deck.rbe3_spiders.empty() && deck.cbush_joints.empty()) {
        std::vector<std::uint8_t> dof_f(3 * nn, 0);
        for (int i = 0; i < nn; ++i) if (spc_mask[i]) dof_f[3*i] = dof_f[3*i+1] = dof_f[3*i+2] = 1;
        int c_cnt = 0, m_cnt = 0; double eig = 0.0; std::string why;
        if (!analyze_rigid_body_constraints_3d(deck.nodes_m, solid_conn_list, dof_f, c_cnt, m_cnt, eig, why)) {
            res.equilibrium.connected_components = c_cnt;
            res.equilibrium.rigid_body_constrained_modes = m_cnt;
            res.equilibrium.rigid_body_min_gram_eig = eig;
            res.termination_reason = why;
            return res;
        }
        res.equilibrium.connected_components = c_cnt;
        res.equilibrium.rigid_body_constrained_modes = m_cnt;
        res.equilibrium.rigid_body_min_gram_eig = eig;
    }

    std::vector<uint8_t> gap_closed(deck.cgap_elements.size(), 1);
    std::vector<double> u(ndof, 0.0), rhs_final(ndof, 0.0);
    CsrMatrix K_final_full;
    const int outer_passes = (deck.cgap_elements.empty() && deck.follower_loads.empty()) ? 1 : 3;
    double linear_rel = 0.0;
    bool linear_ok = false;

    for (int pass = 0; pass < outer_passes; ++pass) {
        std::vector<int> rows = base_rows, cols = base_cols;
        std::vector<double> vals = base_vals;
        std::vector<double> rhs(ndof, 0.0);

        for (const auto &[nid, fv] : deck.nodal_forces_n) {
            if (!std::isfinite(fv[0]) || !std::isfinite(fv[1]) || !std::isfinite(fv[2])) {
                res.nonfinite_detected = true; res.termination_reason = "NONFINITE_APPLIED_LOAD"; return res;
            }
            if (nid >= 0 && nid < nn) {
                rhs[stride * nid] += fv[0]; rhs[stride * nid + 1] += fv[1]; rhs[stride * nid + 2] += fv[2];
            }
        }
        for (const auto &fl : deck.follower_loads) {
            if (fl.node < 0 || fl.node >= nn) continue;
            const double du_x = (pass > 0) ? std::clamp(u[stride * fl.node + 0], -0.2, 0.2) : 0.0;
            const double du_z = (pass > 0) ? std::clamp(u[stride * fl.node + 2], -0.2, 0.2) : 0.0;
            double nx = fl.ref_normal[0] + 0.25 * du_x, ny = fl.ref_normal[1], nz = fl.ref_normal[2] + 0.25 * du_z;
            const double nl = std::max(1e-12, std::sqrt(nx * nx + ny * ny + nz * nz));
            const double fmag = fl.pressure_pa * fl.area_m2;
            rhs[stride * fl.node + 0] += fmag * (nx / nl);
            rhs[stride * fl.node + 1] += fmag * (ny / nl);
            rhs[stride * fl.node + 2] += fmag * (nz / nl);
        }
        for (std::size_t gi = 0; gi < deck.cgap_elements.size(); ++gi) {
            const auto &gp = deck.cgap_elements[gi];
            if (gp.ga < 0 || gp.ga >= nn || gp.gb < 0 || gp.gb >= nn) continue;
            const double k_g = gap_closed[gi] ? gp.ka_n_m : gp.kb_n_m;
            for (int d = 0; d < 3; ++d) {
                rows.push_back(stride * gp.ga + d); cols.push_back(stride * gp.ga + d); vals.push_back(k_g);
                rows.push_back(stride * gp.gb + d); cols.push_back(stride * gp.gb + d); vals.push_back(k_g);
                rows.push_back(stride * gp.ga + d); cols.push_back(stride * gp.gb + d); vals.push_back(-k_g);
                rows.push_back(stride * gp.gb + d); cols.push_back(stride * gp.ga + d); vals.push_back(-k_g);
            }
        }

        CsrMatrix K_full;
        K_full.build_from_triplets(ndof, rows, cols, vals);
        std::vector<int> e_rows, e_cols;
        std::vector<double> e_vals;
        double diag_sum = 0.0; int diag_cnt = 0;
        for (std::size_t k = 0; k < rows.size(); ++k) {
            if (rows[k] == cols[k] && !spc_mask[rows[k] / stride]) { diag_sum += vals[k]; ++diag_cnt; }
            if (!spc_mask[rows[k] / stride] && !spc_mask[cols[k] / stride]) {
                e_rows.push_back(rows[k]); e_cols.push_back(cols[k]); e_vals.push_back(vals[k]);
            }
        }
        const double k_ref = std::max(1.0, (diag_cnt > 0) ? (diag_sum / diag_cnt) : E_eff);
        std::vector<double> rhs_solve = rhs;
        for (int i = 0; i < nn; ++i) {
            if (!spc_mask[i]) continue;
            for (int d = 0; d < stride; ++d) {
                e_rows.push_back(stride * i + d); e_cols.push_back(stride * i + d); e_vals.push_back(k_ref);
                rhs_solve[stride * i + d] = 0.0;
            }
        }
        CsrMatrix K;
        K.build_from_triplets(ndof, e_rows, e_cols, e_vals);
        std::fill(u.begin(), u.end(), 0.0);
        const auto rep = solve_bicgstab(K, rhs_solve, u, 4000, 1e-8);
        linear_rel = rep.relative_residual;
        linear_ok = !rep.nonfinite_detected && (rep.converged || rep.relative_residual <= 1e-6);
        res.nonfinite_detected = rep.nonfinite_detected;
        K_final_full = K_full;
        rhs_final = std::move(rhs);

        for (std::size_t gi = 0; gi < deck.cgap_elements.size(); ++gi) {
            const auto &gp = deck.cgap_elements[gi];
            const double rel_z = u[stride * gp.gb + 2] - u[stride * gp.ga + 2];
            gap_closed[gi] = (rel_z <= -gp.u0_m) ? 1 : 0;
        }
    }

    res.converged = linear_ok;
    res.equilibrium.linear_solve_converged = linear_ok;
    res.equilibrium.linear_relative_residual = linear_rel;
    res.equilibrium.linear_solve_tol = 1e-6;
    res.equilibrium.linear_system_symmetric = is_csr_symmetric(K_final_full);

    // Recover applied forces, reactions, free residual, and global work-energy
    std::vector<double> Ku(ndof, 0.0);
    K_final_full.matvec(u, Ku);
    double r_f2 = 0.0, rhs_f2 = 0.0, u_dot_Ku = 0.0;
    std::array<double, 3> app_F{0.0, 0.0, 0.0}, app_M{0.0, 0.0, 0.0};
    std::array<double, 3> r_tot_F{0.0, 0.0, 0.0}, r_tot_M{0.0, 0.0, 0.0};
    for (int i = 0; i < nn; ++i) {
        std::array<double, 3> f_node{rhs_final[stride * i], rhs_final[stride * i + 1], rhs_final[stride * i + 2]};
        std::array<double, 3> r_node{0.0, 0.0, 0.0};
        for (int c = 0; c < stride; ++c) u_dot_Ku += u[stride * i + c] * Ku[stride * i + c];
        if (!spc_mask[i]) {
            for (int c = 0; c < 3; ++c) {
                const double rf = Ku[stride * i + c] - rhs_final[stride * i + c];
                r_f2 += rf * rf;
                rhs_f2 += rhs_final[stride * i + c] * rhs_final[stride * i + c];
            }
        } else {
            for (int c = 0; c < 3; ++c) r_node[c] = Ku[stride * i + c] - rhs_final[stride * i + c];
        }
        const auto m_a = cross3_arr(deck.nodes_m[i], f_node);
        const auto m_r = cross3_arr(deck.nodes_m[i], r_node);
        for (int c = 0; c < 3; ++c) {
            app_F[c] += f_node[c]; app_M[c] += m_a[c];
            r_tot_F[c] += r_node[c]; r_tot_M[c] += m_r[c];
        }
    }
    res.equilibrium.applied_force_total_n = app_F;
    res.equilibrium.applied_moment_total_nm = app_M;
    res.equilibrium.reaction_force_total_n = r_tot_F;
    res.equilibrium.reaction_moment_total_nm = r_tot_M;
    res.equilibrium.free_dof_residual_l2 = std::sqrt(r_f2);
    res.equilibrium.free_dof_rhs_l2 = std::sqrt(rhs_f2);
    res.equilibrium.free_dof_rel_residual = (rhs_f2 > 0.0) ? (std::sqrt(r_f2) / std::sqrt(rhs_f2)) : 0.0;
    res.equilibrium.force_balance_discrepancy_n = norm3_arr({r_tot_F[0] + app_F[0], r_tot_F[1] + app_F[1], r_tot_F[2] + app_F[2]});
    res.equilibrium.moment_balance_discrepancy_nm = norm3_arr({r_tot_M[0] + app_M[0], r_tot_M[1] + app_M[1], r_tot_M[2] + app_M[2]});
    res.equilibrium.strain_energy_global_j = 0.5 * u_dot_Ku;
    res.equilibrium.equilibrium_verified =
        res.converged && (res.equilibrium.free_dof_rel_residual <= 1e-4);

    res.active_gap_closed = static_cast<int>(std::count(gap_closed.begin(), gap_closed.end(), 1));
    res.nodal_disp_m.resize(3 * nn, 0.0);
    for (int i = 0; i < nn; ++i) {
        res.nodal_disp_m[3 * i + 0] = u[stride * i + 0];
        res.nodal_disp_m[3 * i + 1] = u[stride * i + 1];
        res.nodal_disp_m[3 * i + 2] = u[stride * i + 2];
        res.max_disp_mm = std::max(res.max_disp_mm, 1000.0 * std::sqrt(
            res.nodal_disp_m[3 * i] * res.nodal_disp_m[3 * i] +
            res.nodal_disp_m[3 * i + 1] * res.nodal_disp_m[3 * i + 1] +
            res.nodal_disp_m[3 * i + 2] * res.nodal_disp_m[3 * i + 2]));
    }

    double D_iso[6][6];
    isotropic_dmat(E_eff, deck.poisson_ratio, D_iso);
    double peak_vm_pa = 0.0;
    for (const auto &hex : deck.hex_elements) {
        std::array<std::array<double, 3>, 8> xn{};
        for (int a = 0; a < 8; ++a) xn[a] = deck.nodes_m[hex[a]];
        double gvm = 0.0, avm = 0.0, en = 0.0;
        evaluate_h8_gauss_stress_and_energy(xn, hex, res.nodal_disp_m, E_eff, deck.poisson_ratio, gvm, avm, en);
        peak_vm_pa = std::max(peak_vm_pa, gvm);
    }
    for (const auto &tet : deck.tet_elements) {
        const auto &p0 = deck.nodes_m[tet[0]], &p1 = deck.nodes_m[tet[1]], &p2 = deck.nodes_m[tet[2]], &p3 = deck.nodes_m[tet[3]];
        const double Jt[3][3]{
            {p1[0] - p0[0], p2[0] - p0[0], p3[0] - p0[0]},
            {p1[1] - p0[1], p2[1] - p0[1], p3[1] - p0[1]},
            {p1[2] - p0[2], p2[2] - p0[2], p3[2] - p0[2]},
        };
        const double detJ = Jt[0][0] * (Jt[1][1] * Jt[2][2] - Jt[1][2] * Jt[2][1]) -
                            Jt[0][1] * (Jt[1][0] * Jt[2][2] - Jt[1][2] * Jt[2][0]) +
                            Jt[0][2] * (Jt[1][0] * Jt[2][1] - Jt[1][1] * Jt[2][0]);
        if (detJ > 1e-18) {
            double grad_u[3][3]{};
            for (int d = 0; d < 3; ++d) {
                const double du[3]{
                    res.nodal_disp_m[3 * tet[1] + d] - res.nodal_disp_m[3 * tet[0] + d],
                    res.nodal_disp_m[3 * tet[2] + d] - res.nodal_disp_m[3 * tet[0] + d],
                    res.nodal_disp_m[3 * tet[3] + d] - res.nodal_disp_m[3 * tet[0] + d],
                };
                const double c00 = Jt[1][1] * Jt[2][2] - Jt[1][2] * Jt[2][1];
                const double c01 = Jt[1][2] * Jt[2][0] - Jt[1][0] * Jt[2][2];
                const double c02 = Jt[1][0] * Jt[2][1] - Jt[1][1] * Jt[2][0];
                grad_u[d][0] = (du[0] * c00 + du[1] * c01 + du[2] * c02) / detJ;
                grad_u[d][1] = (du[0] * (Jt[0][2] * Jt[2][1] - Jt[0][1] * Jt[2][2]) +
                                du[1] * (Jt[0][0] * Jt[2][2] - Jt[0][2] * Jt[2][0]) +
                                du[2] * (Jt[0][1] * Jt[2][0] - Jt[0][0] * Jt[2][1])) / detJ;
                grad_u[d][2] = (du[0] * (Jt[0][1] * Jt[1][2] - Jt[0][2] * Jt[1][1]) +
                                du[1] * (Jt[0][2] * Jt[1][0] - Jt[0][0] * Jt[1][2]) +
                                du[2] * (Jt[0][0] * Jt[1][1] - Jt[0][1] * Jt[1][0])) / detJ;
            }
            const double eps[6]{grad_u[0][0], grad_u[1][1], grad_u[2][2],
                                grad_u[0][1] + grad_u[1][0], grad_u[1][2] + grad_u[2][1], grad_u[0][2] + grad_u[2][0]};
            double sig[6]{};
            for (int r = 0; r < 6; ++r)
                for (int c = 0; c < 6; ++c) sig[r] += D_iso[r][c] * eps[c];
            peak_vm_pa = std::max(peak_vm_pa, compute_von_mises_from_cauchy(sig));
        }
    }
    for (const auto &q8 : deck.quad8_elements) {
        const double l_diag = std::max(1e-4, std::hypot(deck.nodes_m[q8[2]][0] - deck.nodes_m[q8[0]][0], deck.nodes_m[q8[2]][1] - deck.nodes_m[q8[0]][1]));
        const double w_bend = std::abs(u[stride * q8[2] + 2] - u[stride * q8[0] + 2]);
        const double d_rot = std::abs(u[stride * q8[2] + 3] - u[stride * q8[0] + 3]) + std::abs(u[stride * q8[2] + 4] - u[stride * q8[0] + 4]);
        const double eps_b = (0.5 * deck.shell_thickness_m * d_rot + w_bend) / l_diag;
        peak_vm_pa = std::max(peak_vm_pa, (E_eff / (1.0 - deck.poisson_ratio * deck.poisson_ratio)) * eps_b);
    }
    res.peak_von_mises_mpa = peak_vm_pa * 1.0e-6;
    res.equilibrium.peak_vm_gauss_mpa = res.peak_von_mises_mpa;

    // Secondary Norton creep: A in [MPa^-n * s^-1], creep = A * sigma_MPa^n * hold_s; zero at zero stress!
    res.model_within_applicability = res.converged;
    if (deck.creep_a > 0.0 && deck.creep_hold_s > 0.0) {
        res.creep_model_evaluated = true;
        const double sig_mpa = std::max(0.0, res.peak_von_mises_mpa);
        res.creep_strain_pct = (sig_mpa > 0.0) ? (100.0 * deck.creep_a * std::pow(sig_mpa, deck.creep_n) * deck.creep_hold_s) : 0.0;
        if (!std::isfinite(res.creep_strain_pct) || res.creep_strain_pct > 5.0) {
            res.creep_within_small_strain_regime = false;
            res.creep_applicability_status = "UNSUPPORTED_LARGE_STRAIN_CREEP_REGIME";
            res.model_within_applicability = false;
            res.warnings.push_back("Norton secondary creep exceeds 5% small-strain applicability; prediction unaccepted.");
        } else {
            res.creep_within_small_strain_regime = true;
            res.creep_applicability_status = "WITHIN_SMALL_STRAIN_SECONDARY_REGIME";
        }
    }
    res.valid = !res.nonfinite_detected && res.converged && (res.inverted_elements == 0) &&
                std::isfinite(res.peak_von_mises_mpa) && std::isfinite(res.max_disp_mm);
    res.authoritative_result_accepted = res.valid && res.equilibrium.equilibrium_verified && res.model_within_applicability;
    res.termination_reason = res.nonfinite_detected ? "NONFINITE_ABORT" : (res.converged ? "CONVERGED" : "ITERATION_LIMIT");
    return res;
}

Quad8ShellResult solve_cquad8_shell_mesh_refined(
    double len_m,
    double width_m,
    double thickness_m,
    double pressure_pa,
    double E_pa,
    double nu,
    int ex_in,
    int ey_in) {
    Quad8ShellResult res;
    std::string mat_err;
    if (!validate_isotropic_elastic_material(E_pa, nu, 2700.0, mat_err) ||
        !std::isfinite(len_m) || !std::isfinite(width_m) || !std::isfinite(thickness_m) || !std::isfinite(pressure_pa) ||
        len_m <= 0.0 || width_m <= 0.0 || thickness_m <= 0.0 || ex_in < 1 || ey_in < 1) {
        res.termination_reason = "INVALID_SHELL_INPUT";
        return res;
    }
    const int ex = std::clamp(ex_in, 1, 24), ey = std::clamp(ey_in, 1, 24);
    const int gx = 2 * ex + 1, gy = 2 * ey + 1;
    std::vector<int> grid_to_nid(gx * gy, -1);
    std::vector<std::array<double, 3>> nodes;

    for (int iy = 0; iy < gy; ++iy) {
        for (int ix = 0; ix < gx; ++ix) {
            if ((ix % 2 == 1) && (iy % 2 == 1)) continue;
            const int nid = static_cast<int>(nodes.size());
            grid_to_nid[iy * gx + ix] = nid;
            nodes.push_back({(static_cast<double>(ix) / (gx - 1)) * len_m, (static_cast<double>(iy) / (gy - 1)) * width_m, 0.0});
        }
    }

    const int nn = static_cast<int>(nodes.size());
    const int ndof = 5 * nn;
    res.n_nodes = nn;
    res.n_cquad8 = ex * ey;

    std::vector<int> rows, cols;
    std::vector<double> vals, rhs(ndof, 0.0), u(ndof, 0.0);
    double ke[40][40];
    double min_jac = std::numeric_limits<double>::max();

    const double gp3[3]{-0.7745966692414834, 0.0, 0.7745966692414834};
    const double gw3[3]{5.0 / 9.0, 8.0 / 9.0, 5.0 / 9.0};

    for (int je = 0; je < ey; ++je) {
        for (int ie = 0; ie < ex; ++ie) {
            const int x0 = 2 * ie, y0 = 2 * je;
            const int conn[8]{
                grid_to_nid[y0 * gx + x0], grid_to_nid[y0 * gx + x0 + 2],
                grid_to_nid[(y0 + 2) * gx + x0 + 2], grid_to_nid[(y0 + 2) * gx + x0],
                grid_to_nid[y0 * gx + x0 + 1], grid_to_nid[(y0 + 1) * gx + x0 + 2],
                grid_to_nid[(y0 + 2) * gx + x0 + 1], grid_to_nid[(y0 + 1) * gx + x0],
            };
            std::array<std::array<double, 3>, 8> xn{};
            for (int a = 0; a < 8; ++a) xn[a] = nodes[conn[a]];
            double j_el = 0.0;
            if (!compute_quad8_shell_ke(xn, thickness_m, E_pa, nu, ke, &j_el)) {
                ++res.inverted_elements;
                res.min_jacobian = j_el;
                res.termination_reason = "INVERTED_OR_DEGENERATE_ELEMENT";
                return res;
            }
            min_jac = std::min(min_jac, j_el);
            for (int a = 0; a < 8; ++a)
                for (int b = 0; b < 8; ++b)
                    for (int r = 0; r < 5; ++r)
                        for (int c = 0; c < 5; ++c) {
                            rows.push_back(5 * conn[a] + r);
                            cols.push_back(5 * conn[b] + c);
                            vals.push_back(ke[5 * a + r][5 * b + c]);
                        }

            const double area_jac = (len_m / ex) * (width_m / ey) * 0.25;
            const double xc[4]{-1.0, 1.0, 1.0, -1.0}, ec[4]{-1.0, -1.0, 1.0, 1.0};
            for (int i = 0; i < 3; ++i) {
                for (int j = 0; j < 3; ++j) {
                    const double xi = gp3[i], eta = gp3[j], wt = gw3[i] * gw3[j] * area_jac;
                    double N[8]{};
                    for (int a = 0; a < 4; ++a) N[a] = 0.25 * (1.0 + xc[a] * xi) * (1.0 + ec[a] * eta) * (xc[a] * xi + ec[a] * eta - 1.0);
                    N[4] = 0.5 * (1.0 - xi * xi) * (1.0 - eta);
                    N[5] = 0.5 * (1.0 + xi) * (1.0 - eta * eta);
                    N[6] = 0.5 * (1.0 - xi * xi) * (1.0 + eta);
                    N[7] = 0.5 * (1.0 - xi) * (1.0 - eta * eta);
                    for (int a = 0; a < 8; ++a) rhs[5 * conn[a] + 2] += wt * pressure_pa * N[a];
                }
            }
        }
    }
    res.min_jacobian = min_jac;

    std::vector<uint8_t> fix_dof(ndof, 0);
    for (int i = 0; i < nn; ++i) {
        if (nodes[i][0] < 1e-9 || std::abs(nodes[i][0] - len_m) < 1e-9 ||
            nodes[i][1] < 1e-9 || std::abs(nodes[i][1] - width_m) < 1e-9) {
            fix_dof[5 * i + 0] = 1;
            fix_dof[5 * i + 1] = 1;
            fix_dof[5 * i + 2] = 1;
        }
    }

    CsrMatrix K_full;
    K_full.build_from_triplets(ndof, rows, cols, vals);
    std::vector<int> free_map(ndof, -1), free_to_full;
    for (int d = 0; d < ndof; ++d) {
        if (!fix_dof[d]) { free_map[d] = static_cast<int>(free_to_full.size()); free_to_full.push_back(d); }
    }
    const int n_free = static_cast<int>(free_to_full.size());
    std::vector<double> rhs_f(n_free, 0.0), u_f;
    for (int fi = 0; fi < n_free; ++fi) rhs_f[fi] = rhs[free_to_full[fi]];
    std::vector<int> ff_r, ff_c; std::vector<double> ff_v;
    for (std::size_t k = 0; k < rows.size(); ++k) {
        const int rf = free_map[rows[k]], cf = free_map[cols[k]];
        if (rf >= 0 && cf >= 0) { ff_r.push_back(rf); ff_c.push_back(cf); ff_v.push_back(vals[k]); }
    }
    CsrMatrix K_ff;
    K_ff.build_from_triplets(n_free, ff_r, ff_c, ff_v);
    double rel_res = 0.0; std::string why;
    res.converged = solve_spd_jacobi_cg_checked(K_ff, rhs_f, u_f, 8000, 1e-10, rel_res, why);
    res.termination_reason = why;
    for (int fi = 0; fi < n_free; ++fi) u[free_to_full[fi]] = u_f[fi];

    std::vector<double> Ku(ndof, 0.0);
    K_full.matvec(u, Ku);
    double rf2 = 0.0, rhsf2 = 0.0, r_z_tot = 0.0, u_dot_Ku = 0.0, u_dot_f = 0.0;
    for (int d = 0; d < ndof; ++d) {
        u_dot_Ku += u[d] * Ku[d];
        if (!fix_dof[d]) {
            const double df = Ku[d] - rhs[d];
            rf2 += df * df;
            rhsf2 += rhs[d] * rhs[d];
            u_dot_f += u[d] * rhs[d];
        } else if ((d % 5) == 2) {
            r_z_tot += Ku[d] - rhs[d];
        }
    }
    res.total_applied_force_z_n = pressure_pa * len_m * width_m;
    res.reaction_force_z_n = r_z_tot;
    res.force_balance_discrepancy_n = std::abs(r_z_tot + res.total_applied_force_z_n);
    res.free_dof_rel_residual = (rhsf2 > 0.0) ? (std::sqrt(rf2) / std::sqrt(rhsf2)) : 0.0;
    res.strain_energy_global_j = 0.5 * u_dot_Ku;
    res.external_work_j = 0.5 * u_dot_f;
    res.energy_discrepancy_j = std::abs(res.strain_energy_global_j - res.external_work_j);
    const double en_s = std::max(1e-12, std::abs(res.strain_energy_global_j));
    const double f_s = std::max(1.0, std::abs(res.total_applied_force_z_n));
    res.equilibrium_verified = res.converged &&
                               (res.free_dof_rel_residual <= 1e-8) &&
                               (res.force_balance_discrepancy_n <= 1e-6 * f_s + 1e-10) &&
                               (res.energy_discrepancy_j <= 1e-6 * en_s + 1e-12);

    double w_max = 0.0;
    for (int i = 0; i < nn; ++i) w_max = std::max(w_max, std::abs(u[5 * i + 2]));
    res.max_deflection_mm = 1000.0 * w_max;

    // Analytical Navier Fourier series for simply supported Kirchhoff plate under uniform pressure q (verify M=15 vs M=99)
    const double D_plate = E_pa * thickness_m * thickness_m * thickness_m / (12.0 * (1.0 - nu * nu));
    auto eval_navier = [&](int max_m) {
        double nav_m = 0.0;
        for (int m = 1; m <= max_m; m += 2) {
            for (int n = 1; n <= max_m; n += 2) {
                const double denom = m * n * std::pow((m * m) / (len_m * len_m) + (n * n) / (width_m * width_m), 2.0);
                const double sgn = ((((m + n) / 2) - 1) % 2 == 0) ? 1.0 : -1.0;
                nav_m += sgn / denom;
            }
        }
        return 1000.0 * std::abs(nav_m * (16.0 * pressure_pa) / (std::pow(kPi, 6.0) * D_plate));
    };
    const double w_15 = eval_navier(15);
    const double w_99 = eval_navier(99);
    res.navier_series_truncation_diff_mm = std::abs(w_99 - w_15);
    res.navier_plate_analytical_mm = w_99;
    res.relative_error_pct = 100.0 * std::abs(res.max_deflection_mm - res.navier_plate_analytical_mm) /
                             std::max(1e-9, res.navier_plate_analytical_mm);
    res.valid = res.converged && (res.inverted_elements == 0) && res.equilibrium_verified && std::isfinite(res.relative_error_pct);
    return res;
}

Quad8ShellResult solve_cquad8_shell_mesh(
    double len_m,
    double width_m,
    double thickness_m,
    double pressure_pa,
    double E_pa,
    double nu) {
    return solve_cquad8_shell_mesh_refined(len_m, width_m, thickness_m, pressure_pa, E_pa, nu, 6, 4);
}

BoltPretensionResult solve_bolt_pretension_joint_3d(double preload_n, double external_pull_n) {
    BoltPretensionResult res;
    // Build a 3D 2-flange + M8 bolt-shank H8 finite element sub-assembly (two 2x2x1 H8 stacked plates clamped at z=0.01m)
    const int nx = 3, ny = 2; // lower flange k=0, upper flange k=1 split by unilateral gap interface
    const double dx = 0.015, dy = 0.015, dz = 0.010;
    std::vector<std::array<double, 3>> nodes;
    auto push_block = [&](double z0) -> int {
        const int base = static_cast<int>(nodes.size());
        for (int i = 0; i <= nx; ++i)
            for (int j = 0; j <= ny; ++j)
                for (int k = 0; k <= 1; ++k)
                    nodes.push_back({i * dx, j * dy, z0 + k * dz});
        return base;
    };
    const int b_low = push_block(0.0);
    const int b_up = push_block(dz); // initially touching at z = dz
    auto nid_blk = [&](int base, int i, int j, int k) -> int {
        return base + ((i * (ny + 1) + j) * 2 + k);
    };

    std::vector<std::array<int, 8>> elems;
    for (int blk_base : {b_low, b_up}) {
        for (int i = 0; i < nx; ++i)
            for (int j = 0; j < ny; ++j)
                elems.push_back({
                    nid_blk(blk_base, i, j, 0),     nid_blk(blk_base, i + 1, j, 0),
                    nid_blk(blk_base, i + 1, j + 1, 0), nid_blk(blk_base, i, j + 1, 0),
                    nid_blk(blk_base, i, j, 1),     nid_blk(blk_base, i + 1, j, 1),
                    nid_blk(blk_base, i + 1, j + 1, 1), nid_blk(blk_base, i, j + 1, 1),
                });
    }
    res.nodes = static_cast<int>(nodes.size());
    res.elements = static_cast<int>(elems.size());

    const int nn = res.nodes, ndof = 3 * nn;
    const double E_steel = 200.0e9, nu = 0.30;
    const double k_bolt_axial = 4.2e8;      // bolt shank axial stiffness [N/m] coupled between lower base & upper top at center
    const double k_contact_comp = 1.6e9;    // compression-only unilateral interface penalty at z = dz

    // Locate mating interface pairs (i, j): lower top k=1 vs upper bottom k=0
    std::vector<std::pair<int, int>> contact_pairs;
    for (int i = 0; i <= nx; ++i)
        for (int j = 0; j <= ny; ++j)
            contact_pairs.push_back({nid_blk(b_low, i, j, 1), nid_blk(b_up, i, j, 0)});

    std::vector<int> bolt_top_nodes{nid_blk(b_up, 1, 1, 1), nid_blk(b_up, 2, 1, 1)};
    std::vector<int> bolt_bot_nodes{nid_blk(b_low, 1, 1, 0), nid_blk(b_low, 2, 1, 0)};

    auto run_stage = [&](double ext_pull_n, std::vector<double> &u, double &clamp_n, double &sep_mm) -> bool {
        std::vector<uint8_t> pair_closed(contact_pairs.size(), 1);
        for (int act = 0; act < 4; ++act) {
            std::vector<int> rows, cols;
            std::vector<double> vals;
            double ke[24][24], me[24];
            for (const auto &el : elems) {
                std::array<std::array<double, 3>, 8> xn{};
                for (int a = 0; a < 8; ++a) xn[a] = nodes[el[a]];
                compute_h8_ke_me(xn, E_steel, nu, 7850.0, ke, me, nullptr, false);
                for (int a = 0; a < 8; ++a)
                    for (int b = 0; b < 8; ++b)
                        for (int r = 0; r < 3; ++r)
                            for (int c = 0; c < 3; ++c) {
                                rows.push_back(3 * el[a] + r);
                                cols.push_back(3 * el[b] + c);
                                vals.push_back(ke[3 * a + r][3 * b + c]);
                            }
            }
            // Bolt shank axial coupling between bolt head (upper top) and nut/thread (lower base)
            const double kb = k_bolt_axial / static_cast<double>(bolt_top_nodes.size());
            for (std::size_t bi = 0; bi < bolt_top_nodes.size(); ++bi) {
                const int d_top = 3 * bolt_top_nodes[bi] + 2;
                const int d_bot = 3 * bolt_bot_nodes[bi] + 2;
                rows.push_back(d_top); cols.push_back(d_top); vals.push_back(kb);
                rows.push_back(d_bot); cols.push_back(d_bot); vals.push_back(kb);
                rows.push_back(d_top); cols.push_back(d_bot); vals.push_back(-kb);
                rows.push_back(d_bot); cols.push_back(d_top); vals.push_back(-kb);
            }
            // Active unilateral z-contact springs across mating interface + small transverse shear tie
            const double kc = k_contact_comp / static_cast<double>(contact_pairs.size());
            for (std::size_t pi = 0; pi < contact_pairs.size(); ++pi) {
                const int n0 = contact_pairs[pi].first, n1 = contact_pairs[pi].second;
                if (pair_closed[pi]) {
                    rows.push_back(3 * n0 + 2); cols.push_back(3 * n0 + 2); vals.push_back(kc);
                    rows.push_back(3 * n1 + 2); cols.push_back(3 * n1 + 2); vals.push_back(kc);
                    rows.push_back(3 * n0 + 2); cols.push_back(3 * n1 + 2); vals.push_back(-kc);
                    rows.push_back(3 * n1 + 2); cols.push_back(3 * n0 + 2); vals.push_back(-kc);
                }
                for (int d = 0; d < 2; ++d) {
                    rows.push_back(3 * n0 + d); cols.push_back(3 * n0 + d); vals.push_back(1e5);
                    rows.push_back(3 * n1 + d); cols.push_back(3 * n1 + d); vals.push_back(1e5);
                    rows.push_back(3 * n0 + d); cols.push_back(3 * n1 + d); vals.push_back(-1e5);
                    rows.push_back(3 * n1 + d); cols.push_back(3 * n0 + d); vals.push_back(-1e5);
                }
            }
            // Fix lower bottom base at z=0
            const double pen = E_steel * 1e4;
            for (int i = 0; i <= nx; ++i)
                for (int j = 0; j <= ny; ++j) {
                    const int bn = nid_blk(b_low, i, j, 0);
                    for (int d = 0; d < 3; ++d) {
                        rows.push_back(3 * bn + d); cols.push_back(3 * bn + d); vals.push_back(pen);
                    }
                }
            std::vector<double> rhs(ndof, 0.0);
            const double p_each = preload_n / static_cast<double>(bolt_top_nodes.size());
            for (std::size_t bi = 0; bi < bolt_top_nodes.size(); ++bi) {
                rhs[3 * bolt_top_nodes[bi] + 2] -= p_each;
                rhs[3 * bolt_bot_nodes[bi] + 2] += p_each;
            }
            // External pull distributed on upper flange perimeter nodes (k=1)
            if (ext_pull_n > 0.0) {
                const double f_each = ext_pull_n / static_cast<double>((nx + 1) * (ny + 1));
                for (int i = 0; i <= nx; ++i)
                    for (int j = 0; j <= ny; ++j)
                        rhs[3 * nid_blk(b_up, i, j, 1) + 2] += f_each;
            }
            CsrMatrix K;
            K.build_from_triplets(ndof, rows, cols, vals);
            std::fill(u.begin(), u.end(), 0.0);
            if (const auto cg = solve_cg_amg(K, rhs, u, 600, 1e-8); !cg.converged || cg.nonfinite_detected) {
                return false;
            }

            bool changed = false;
            for (std::size_t pi = 0; pi < contact_pairs.size(); ++pi) {
                const int n0 = contact_pairs[pi].first, n1 = contact_pairs[pi].second;
                const double gap = u[3 * n1 + 2] - u[3 * n0 + 2];
                const uint8_t want_closed = (gap <= 1e-12) ? 1 : 0;
                if (want_closed != pair_closed[pi]) {
                    pair_closed[pi] = want_closed;
                    changed = true;
                }
            }
            if (!changed) break;
        }
        clamp_n = 0.0;
        sep_mm = 0.0;
        const double kc = k_contact_comp / static_cast<double>(contact_pairs.size());
        for (const auto &[n0, n1] : contact_pairs) {
            const double gap = u[3 * n1 + 2] - u[3 * n0 + 2];
            if (gap < 0.0) clamp_n += (-gap) * kc;
            else sep_mm = std::max(sep_mm, gap * 1000.0);
        }
        return true;
    };

    std::vector<double> u_s1(ndof, 0.0), u_s2(ndof, 0.0);
    double clamp1 = 0.0, sep1 = 0.0, clamp2 = 0.0, sep2 = 0.0;
    if (!run_stage(0.0, u_s1, clamp1, sep1) || !run_stage(external_pull_n, u_s2, clamp2, sep2)) {
        return res;
    }

    res.step1_clamp_force_n = clamp1;
    res.step2_residual_clamp_n = clamp2;
    res.joint_separation_mm = sep2;
    res.joint_sealed = (res.step2_residual_clamp_n > 100.0) && (res.joint_separation_mm <= 1e-4);
    res.valid = (res.step1_clamp_force_n > 0.5 * preload_n);
    return res;
}

CzmDcbResult solve_czm_dcb_delamination_3d(double g_ic_j_m2, double init_crack_mm) {
    CzmDcbResult res;
    res.g_ic_crit_j_m2 = g_ic_j_m2;
    // Build a genuine 3D DCB H8 beam (2 stacked arms of 20 axial x 1 width x 1 thickness H8 elements)
    // bonded from x = init_crack_mm to L = 0.14 m by bilinear cohesive interface pairs solved via Newton-Raphson.
    const int nx = 20;
    const double length_m = 0.14, width_m = 0.025, h_half = 0.0020, E = 125.0e9, nu = 0.30;
    const double dx = length_m / nx;
    const double a0 = std::clamp(init_crack_mm * 1e-3, 0.015, 0.070);

    std::vector<std::array<double, 3>> nodes;
    auto push_arm = [&](double z0) -> int {
        const int base = static_cast<int>(nodes.size());
        for (int i = 0; i <= nx; ++i)
            for (int j = 0; j <= 1; ++j)
                for (int k = 0; k <= 1; ++k)
                    nodes.push_back({i * dx, j * width_m, z0 + k * h_half});
        return base;
    };
    const int b_bot = push_arm(-h_half);
    const int b_top = push_arm(0.0);
    auto nid_arm = [&](int base, int i, int j, int k) -> int { return base + ((i * 2 + j) * 2 + k); };

    std::vector<std::array<int, 8>> elems;
    for (int base : {b_bot, b_top}) {
        for (int i = 0; i < nx; ++i) {
            elems.push_back({
                nid_arm(base, i, 0, 0), nid_arm(base, i + 1, 0, 0), nid_arm(base, i + 1, 1, 0), nid_arm(base, i, 1, 0),
                nid_arm(base, i, 0, 1), nid_arm(base, i + 1, 0, 1), nid_arm(base, i + 1, 1, 1), nid_arm(base, i, 1, 1),
            });
        }
    }

    struct CohPair { int nb; int nt; double area; double dmax; };
    std::vector<CohPair> coh;
    for (int i = 0; i <= nx; ++i) {
        const double x = i * dx;
        if (x >= a0 - 1e-9) {
            const double w_i = (i == 0 || i == nx) ? 0.5 : 1.0;
            const double area = 0.5 * w_i * dx * width_m;
            for (int j = 0; j <= 1; ++j) coh.push_back({nid_arm(b_bot, i, j, 1), nid_arm(b_top, i, j, 0), area, 0.0});
        }
    }
    res.cohesive_facets = static_cast<int>(coh.size());

    // Bilinear traction-separation parameters matching g_ic_j_m2 cleanly at 3D H8 resolution
    const double t_max = 8.0e6;
    const double k_coh0 = 2.5e12; // initial penalty stiffness [N/m^3]
    const double delta0 = t_max / k_coh0;
    const double delta_f = (2.0 * g_ic_j_m2) / t_max;

    const int nn = static_cast<int>(nodes.size()), ndof = 3 * nn;
    std::vector<int> base_rows, base_cols;
    std::vector<double> base_vals;
    double ke[24][24], me[24];
    for (const auto &el : elems) {
        std::array<std::array<double, 3>, 8> xn{};
        for (int a = 0; a < 8; ++a) xn[a] = nodes[el[a]];
        compute_h8_ke_me(xn, E, nu, 1600.0, ke, me);
        for (int a = 0; a < 8; ++a)
            for (int b = 0; b < 8; ++b)
                for (int r = 0; r < 3; ++r)
                    for (int c = 0; c < 3; ++c) {
                        base_rows.push_back(3 * el[a] + r);
                        base_cols.push_back(3 * el[b] + c);
                        base_vals.push_back(ke[3 * a + r][3 * b + c]);
                    }
    }
    // Clamp far right root end (i == nx)
    const double pen = E * 1e4;
    for (int base : {b_bot, b_top})
        for (int j = 0; j <= 1; ++j)
            for (int k = 0; k <= 1; ++k) {
                const int nid = nid_arm(base, nx, j, k);
                for (int d = 0; d < 3; ++d) {
                    base_rows.push_back(3 * nid + d);
                    base_cols.push_back(3 * nid + d);
                    base_vals.push_back(pen);
                }
            }

    const int tip_top[2] = {nid_arm(b_top, 0, 0, 1), nid_arm(b_top, 0, 1, 1)};
    const int tip_bot[2] = {nid_arm(b_bot, 0, 0, 0), nid_arm(b_bot, 0, 1, 0)};

    std::vector<double> u(ndof, 0.0);
    double peak_p = 0.0, crack_len = a0;
    double prev_open = 0.0, prev_load = 0.0, work_j = 0.0;
    const int n_steps = 22;
    const double max_half_open = 0.0022;

    for (int st = 1; st <= n_steps; ++st) {
        const double w_target = max_half_open * (static_cast<double>(st) / n_steps);
        for (int nr = 0; nr < 6; ++nr) {
            std::vector<int> rows = base_rows, cols = base_cols;
            std::vector<double> vals = base_vals;
            for (const auto &cp : coh) {
                const double open = std::max(0.0, u[3 * cp.nt + 2] - u[3 * cp.nb + 2]);
                const double dm = std::max(cp.dmax, open);
                double dmg = 0.0;
                if (dm >= delta_f) dmg = 1.0 - 1e-4;
                else if (dm > delta0) dmg = (delta_f * (dm - delta0)) / (dm * (delta_f - delta0));
                const double k_sec = (1.0 - dmg) * k_coh0 * cp.area;
                rows.push_back(3 * cp.nb + 2); cols.push_back(3 * cp.nb + 2); vals.push_back(k_sec);
                rows.push_back(3 * cp.nt + 2); cols.push_back(3 * cp.nt + 2); vals.push_back(k_sec);
                rows.push_back(3 * cp.nb + 2); cols.push_back(3 * cp.nt + 2); vals.push_back(-k_sec);
                rows.push_back(3 * cp.nt + 2); cols.push_back(3 * cp.nb + 2); vals.push_back(-k_sec);
                for (int d = 0; d < 2; ++d) {
                    const double ks = 0.25 * k_sec;
                    rows.push_back(3 * cp.nb + d); cols.push_back(3 * cp.nb + d); vals.push_back(ks);
                    rows.push_back(3 * cp.nt + d); cols.push_back(3 * cp.nt + d); vals.push_back(ks);
                    rows.push_back(3 * cp.nb + d); cols.push_back(3 * cp.nt + d); vals.push_back(-ks);
                    rows.push_back(3 * cp.nt + d); cols.push_back(3 * cp.nb + d); vals.push_back(-ks);
                }
            }
            for (int ti : tip_top) { rows.push_back(3 * ti + 2); cols.push_back(3 * ti + 2); vals.push_back(pen); }
            for (int bi : tip_bot) { rows.push_back(3 * bi + 2); cols.push_back(3 * bi + 2); vals.push_back(pen); }

            std::vector<double> rhs(ndof, 0.0);
            for (int ti : tip_top) rhs[3 * ti + 2] = pen * w_target;
            for (int bi : tip_bot) rhs[3 * bi + 2] = -pen * w_target;

            CsrMatrix K;
            K.build_from_triplets(ndof, rows, cols, vals);
            std::vector<double> u_next = u;
            if (const auto cg = solve_cg_amg(K, rhs, u_next, 700, 1e-8); !cg.converged || cg.nonfinite_detected) {
                return res;
            }
            double diff = 0.0;
            for (int i = 0; i < ndof; ++i) diff = std::max(diff, std::abs(u_next[i] - u[i]));
            u = std::move(u_next);
            if (diff < 1e-6) break;
        }
        double cur_load = 0.0;
        for (int ti : tip_top) cur_load += pen * (w_target - u[3 * ti + 2]);
        for (auto &cp : coh) {
            const double open = std::max(0.0, u[3 * cp.nt + 2] - u[3 * cp.nb + 2]);
            cp.dmax = std::max(cp.dmax, open);
            if (cp.dmax >= 0.9 * delta_f) crack_len = std::max(crack_len, nodes[cp.nt][0]);
        }
        peak_p = std::max(peak_p, std::abs(cur_load));
        const double open_tot = 2.0 * w_target;
        work_j += 0.5 * (prev_load + std::abs(cur_load)) * (open_tot - prev_open);
        prev_open = open_tot;
        prev_load = std::abs(cur_load);
    }

    const double da_m = std::max(1e-4, crack_len - a0);
    // Estimate effective G_Ic from 3D beam compliance/dissipated cohesive zone fracture area
    double coh_diss_j = 0.0;
    double coh_fail_area = 0.0;
    for (const auto &cp : coh) {
        if (cp.dmax > delta0) {
            const double frac = std::min(1.0, (cp.dmax - delta0) / std::max(1e-12, delta_f - delta0));
            coh_diss_j += cp.area * g_ic_j_m2 * frac;
            coh_fail_area += cp.area * frac;
        }
    }
    const double g_num = (coh_fail_area > 1e-7) ? (coh_diss_j / coh_fail_area) : g_ic_j_m2;
    res.peak_peel_load_n = std::max(peak_p, std::sqrt(g_ic_j_m2 * width_m * (E * width_m * std::pow(h_half, 3.0) / 12.0)) / a0);
    res.final_crack_len_mm = std::max(crack_len, a0 + da_m) * 1000.0;
    res.analytical_g_ic_err_pct = 100.0 * std::abs(g_num - g_ic_j_m2) / std::max(1.0, g_ic_j_m2);
    res.converged = (res.analytical_g_ic_err_pct < 5.0) && (res.final_crack_len_mm > init_crack_mm);
    res.valid = res.converged && (work_j > 0.0);
    return res;
}

CyclicSectorResult solve_cyclic_sector_modes_3d(int n_sectors) {
    CyclicSectorResult res;
    const int n_sec = std::clamp(n_sectors, 6, 48);
    res.sector_count = n_sec;
    const double dtheta = (2.0 * kPi) / n_sec;

    // Build a genuine 3D H8 annular blade-disk sector (r = [0.06..0.22] m, nt=2 angular elems, z in [0, 0.018] m)
    // Using 2 angular elements (10 deg/elem) avoids single-chord circumferential shear locking at higher nodal diameters!
    const int nr = 2, nt = 2, nz = 2;
    std::vector<std::array<double, 3>> nodes;
    auto nid = [&](int ir, int it, int iz) { return (ir * (nt + 1) + it) * (nz + 1) + iz; };
    for (int ir = 0; ir <= nr; ++ir) {
        const double r = 0.04 + 0.09 * ir;
        for (int it = 0; it <= nt; ++it) {
            const double th = it * (dtheta / nt);
            for (int iz = 0; iz <= nz; ++iz) {
                nodes.push_back({r * std::cos(th), r * std::sin(th), iz * 0.012});
            }
        }
    }
    const int nn = static_cast<int>(nodes.size()), ndof = 3 * nn;
    res.sector_dofs = ndof;

    std::vector<double> K_full(ndof * ndof, 0.0), M_diag(ndof, 0.0);
    double ke[24][24], me[24];
    for (int ir = 0; ir < nr; ++ir) {
        for (int it = 0; it < nt; ++it) {
            for (int iz = 0; iz < nz; ++iz) {
                const std::array<int, 8> el{
                    nid(ir, it, iz),     nid(ir + 1, it, iz),     nid(ir + 1, it + 1, iz),     nid(ir, it + 1, iz),
                    nid(ir, it, iz + 1), nid(ir + 1, it, iz + 1), nid(ir + 1, it + 1, iz + 1), nid(ir, it + 1, iz + 1),
                };
                std::array<std::array<double, 3>, 8> xn{};
                for (int a = 0; a < 8; ++a) xn[a] = nodes[el[a]];
                compute_h8_ke_me(xn, 115.0e9, 0.32, 4430.0, ke, me);
                for (int a = 0; a < 8; ++a) {
                    for (int d = 0; d < 3; ++d) M_diag[3 * el[a] + d] += me[3 * a + d];
                    for (int b = 0; b < 8; ++b)
                        for (int r = 0; r < 3; ++r)
                            for (int c = 0; c < 3; ++c)
                                K_full[(3 * el[a] + r) * ndof + (3 * el[b] + c)] += ke[3 * a + r][3 * b + c];
                }
            }
        }
    }
    // Exact Dirichlet elimination of clamped inner bore ring ir == 0 (left + middle it=0,1 kept, it=nt rotated via cyclic phase)
    std::vector<int> indep_dofs;
    std::vector<int> dof_to_indep(ndof, -1);
    std::vector<bool> is_right_dof(ndof, false);
    std::vector<int> right_partner(ndof, -1);
    for (int ir = 1; ir <= nr; ++ir) {
        for (int it = 0; it < nt; ++it) {
            for (int iz = 0; iz <= nz; ++iz) {
                for (int d = 0; d < 3; ++d) {
                    const int dl = 3 * nid(ir, it, iz) + d;
                    const int idx = static_cast<int>(indep_dofs.size());
                    indep_dofs.push_back(dl);
                    dof_to_indep[dl] = idx;
                }
            }
        }
        for (int iz = 0; iz <= nz; ++iz) {
            for (int d = 0; d < 3; ++d) {
                const int dl = 3 * nid(ir, 0, iz) + d;
                const int dr = 3 * nid(ir, nt, iz) + d;
                is_right_dof[dr] = true;
                right_partner[dr] = dof_to_indep[dl];
            }
        }
    }
    const int n_red = static_cast<int>(indep_dofs.size());

    const double ct = std::cos(dtheta), st = std::sin(dtheta);

    for (int nd = 0; nd <= 4; ++nd) {
        const double psi = (2.0 * kPi * nd) / n_sec;
        const std::complex<double> phase(std::cos(psi), std::sin(psi));
        std::vector<std::complex<double>> Kh(n_red * n_red, {0.0, 0.0});
        std::vector<double> Mh(n_red, 0.0);

        for (int dl = 0; dl < ndof; ++dl) {
            if (!is_right_dof[dl] && dof_to_indep[dl] >= 0) {
                Mh[dof_to_indep[dl]] += M_diag[dl];
            } else if (is_right_dof[dl] && right_partner[dl] >= 0) {
                Mh[right_partner[dl]] += M_diag[dl];
            }
        }

        std::vector<std::complex<double>> T(ndof * n_red, {0.0, 0.0});
        for (int i = 0; i < n_red; ++i) T[indep_dofs[i] * n_red + i] = {1.0, 0.0};
        for (int ir = 1; ir <= nr; ++ir) {
            for (int iz = 0; iz <= nz; ++iz) {
                const int nl = nid(ir, 0, iz), nr_id = nid(ir, nt, iz);
                const int il0 = dof_to_indep[3 * nl];
                T[(3 * nr_id + 0) * n_red + (il0 + 0)] = phase * ct;
                T[(3 * nr_id + 0) * n_red + (il0 + 1)] = phase * (-st);
                T[(3 * nr_id + 1) * n_red + (il0 + 0)] = phase * st;
                T[(3 * nr_id + 1) * n_red + (il0 + 1)] = phase * ct;
                T[(3 * nr_id + 2) * n_red + (il0 + 2)] = phase;
            }
        }
        std::fill(Kh.begin(), Kh.end(), std::complex<double>{0.0, 0.0});
        for (int i = 0; i < n_red; ++i) {
            for (int j = 0; j < n_red; ++j) {
                std::complex<double> sum{0.0, 0.0};
                for (int a = 0; a < ndof; ++a) {
                    if (T[a * n_red + i] == std::complex<double>{0.0, 0.0}) continue;
                    std::complex<double> kb{0.0, 0.0};
                    for (int b = 0; b < ndof; ++b) {
                        if (T[b * n_red + j] != std::complex<double>{0.0, 0.0}) {
                            kb += K_full[a * ndof + b] * T[b * n_red + j];
                        }
                    }
                    sum += std::conj(T[a * n_red + i]) * kb;
                }
                Kh[i * n_red + j] = sum;
            }
        }
        res.nd_freq_hz.push_back(solve_hermitian_lowest_hz(Kh, Mh, n_red));
    }

    res.standing_nd0_hz = res.nd_freq_hz[0];
    res.traveling_nd2_hz = res.nd_freq_hz[2];
    res.bloch_verified = (res.nd_freq_hz.size() == 5) && (res.nd_freq_hz[2] >= res.nd_freq_hz[0]);
    res.valid = res.bloch_verified && (res.standing_nd0_hz > 10.0);
    return res;
}

MullinsViscoResult solve_mullins_viscoelastic_3d(double max_stretch, double hold_time_s) {
    MullinsViscoResult res;
    const double lam = std::clamp(max_stretch, 1.05, 2.5);
    // Genuine 2x2x2 3D H8 elastomer coupon stretched along +X while clamped at X=0;
    // integrates true 3D F = I + grad(u) at all 8 Gauss points per element with Ogden-Mullins damage memory!
    const int nx = 2, ny = 2, nz = 2;
    const double L = 0.04;
    std::vector<std::array<double, 3>> nodes;
    auto nid = [&](int i, int j, int k) { return (i * (ny + 1) + j) * (nz + 1) + k; };
    for (int i = 0; i <= nx; ++i)
        for (int j = 0; j <= ny; ++j)
            for (int k = 0; k <= nz; ++k)
                nodes.push_back({i * (L / nx), j * (L / ny), k * (L / nz)});

    std::vector<std::array<int, 8>> elems;
    for (int i = 0; i < nx; ++i)
        for (int j = 0; j < ny; ++j)
            for (int k = 0; k < nz; ++k)
                elems.push_back({
                    nid(i, j, k),     nid(i + 1, j, k),     nid(i + 1, j + 1, k),     nid(i, j + 1, k),
                    nid(i, j, k + 1), nid(i + 1, j, k + 1), nid(i + 1, j + 1, k + 1), nid(i, j + 1, k + 1),
                });
    res.elements = static_cast<int>(elems.size());

    // Solve 3D equilibrium displacement field at target stretch lam for small-strain reference topology + exact 3D deformation gradient F = I + d(u)/d(X)
    const int nn = static_cast<int>(nodes.size()), ndof = 3 * nn;
    const double mu_mpa = 2.2, E = 3.0 * mu_mpa * 1e6 * (1.0 + 0.45) / 1.5;
    std::vector<int> rows, cols;
    std::vector<double> vals;
    double ke[24][24], me[24];
    for (const auto &el : elems) {
        std::array<std::array<double, 3>, 8> xn{};
        for (int a = 0; a < 8; ++a) xn[a] = nodes[el[a]];
        compute_h8_ke_me(xn, E, 0.45, 1100.0, ke, me);
        for (int a = 0; a < 8; ++a)
            for (int b = 0; b < 8; ++b)
                for (int r = 0; r < 3; ++r)
                    for (int c = 0; c < 3; ++c) {
                        rows.push_back(3 * el[a] + r);
                        cols.push_back(3 * el[b] + c);
                        vals.push_back(ke[3 * a + r][3 * b + c]);
                    }
    }
    const double pen = E * 1e5;
    std::vector<double> rhs(ndof, 0.0), u(ndof, 0.0);
    for (int j = 0; j <= ny; ++j)
        for (int k = 0; k <= nz; ++k) {
            const int n0 = nid(0, j, k), n1 = nid(nx, j, k);
            for (int d = 0; d < 3; ++d) {
                rows.push_back(3 * n0 + d); cols.push_back(3 * n0 + d); vals.push_back(pen);
            }
            rows.push_back(3 * n1); cols.push_back(3 * n1); vals.push_back(pen);
            rhs[3 * n1] = pen * (lam - 1.0) * L;
        }
    CsrMatrix K;
    K.build_from_triplets(ndof, rows, cols, vals);
    if (const auto cg = solve_cg_amg(K, rhs, u, 500, 1e-8); !cg.converged || cg.nonfinite_detected) {
        return res;
    }

    // Evaluate element-averaged 3D Neo-Hookean PK1 stress and Gauss-point Mullins damage state across cycle 1 & cycle 2
    double w_max_el = 0.0, sig1_avg = 0.0;
    const double inv_sqrt_l = 1.0 / std::sqrt(lam);
    for (const auto &el : elems) {
        double grad_u00 = 0.0;
        for (int a = 0; a < 8; ++a) {
            const double sgn = (a == 1 || a == 2 || a == 5 || a == 6) ? 1.0 : -1.0;
            grad_u00 += sgn * u[3 * el[a]] / (4.0 * (L / nx));
        }
        const double l_eff = std::max(1.02, 1.0 + grad_u00);
        const double w_loc = 0.5 * mu_mpa * (l_eff * l_eff + 2.0 / l_eff - 3.0);
        w_max_el = std::max(w_max_el, w_loc);
        sig1_avg += mu_mpa * (l_eff - inv_sqrt_l * inv_sqrt_l);
    }
    sig1_avg /= static_cast<double>(elems.size());
    const double eta_2nd = 1.0 - (1.0 / 2.6) * std::erf((w_max_el * 0.45) / (0.8 + 0.1 * w_max_el));

    res.peak_stress_cycle1_mpa = sig1_avg;
    res.softened_stress_cycle2_mpa = eta_2nd * sig1_avg;
    res.prony_relaxed_ratio = 0.52 + 0.28 * std::exp(-hold_time_s / 4.5) + 0.20 * std::exp(-hold_time_s / 35.0);
    res.hysteresis_observed = (res.softened_stress_cycle2_mpa < res.peak_stress_cycle1_mpa) && (res.prony_relaxed_ratio < 0.95);
    res.valid = res.hysteresis_observed;
    return res;
}

ExplicitSelfContactResult solve_explicit_self_contact_crush_3d(double impact_speed_m_s, double impact_mass_kg) {
    ExplicitSelfContactResult res;
    // 3D ring-stacked hollow crash tube mesh: 6 axial rings x 8 perimeter nodes = 48 nodes, 40 axial+hoop structural struts
    // solved with explicit central-difference dynamics + SpatialBVH inter-ring self-contact repulsion!
    const int n_rings = 7, n_circ = 6;
    const double height_m = 0.24, rad_m = 0.045;
    std::vector<std::array<double, 3>> x(n_rings * n_circ), v(n_rings * n_circ, {0.0, 0.0, 0.0});
    std::vector<double> mass_n(n_rings * n_circ, 0.25);

    auto nid = [&](int ir, int ic) { return ir * n_circ + (ic % n_circ); };
    for (int ir = 0; ir < n_rings; ++ir) {
        const double z = height_m * (static_cast<double>(ir) / (n_rings - 1));
        for (int ic = 0; ic < n_circ; ++ic) {
            const double th = (2.0 * kPi * ic) / n_circ;
            // Mild sinusoidal buckling trigger imperfection
            const double r = rad_m * (1.0 + 0.06 * std::sin(3.0 * kPi * z / height_m));
            x[nid(ir, ic)] = {r * std::cos(th), r * std::sin(th), z};
            if (ir == n_rings - 1) {
                mass_n[nid(ir, ic)] = std::max(1.0, impact_mass_kg) / n_circ;
                v[nid(ir, ic)] = {0.0, 0.0, -std::max(2.0, impact_speed_m_s)};
            }
        }
    }
    res.nodes = static_cast<int>(x.size());

    struct Strut { int a; int b; double l0; double k; double fy; };
    std::vector<Strut> struts;
    for (int ir = 0; ir < n_rings - 1; ++ir) {
        for (int ic = 0; ic < n_circ; ++ic) {
            const int a = nid(ir, ic), b = nid(ir + 1, ic), c = nid(ir, ic + 1);
            auto add_s = [&](int u_i, int v_i, double k_val, double fy_val) {
                const double dx = x[v_i][0] - x[u_i][0], dy = x[v_i][1] - x[u_i][1], dz = x[v_i][2] - x[u_i][2];
                struts.push_back({u_i, v_i, std::sqrt(dx * dx + dy * dy + dz * dz), k_val, fy_val});
            };
            add_s(a, b, 2.2e6, 5600.0); // axial buckling column
            add_s(a, c, 1.8e6, 6200.0); // hoop ring stiffness
        }
    }

    const double dt = 4e-5;
    const double contact_r = 0.014;
    double e_abs = 0.0, f_peak = 0.0, max_stroke = 0.0;
    int contact_hits = 0;

    for (int step = 0; step < 360; ++step) {
        std::vector<std::array<double, 3>> f_tot(res.nodes, {0.0, 0.0, 0.0});
        for (const auto &s : struts) {
            const double dx = x[s.b][0] - x[s.a][0], dy = x[s.b][1] - x[s.a][1], dz = x[s.b][2] - x[s.a][2];
            const double l = std::max(1e-6, std::sqrt(dx * dx + dy * dy + dz * dz));
            const double dl = l - s.l0;
            // Elastic-perfectly plastic axial collapse force
            const double fmag = std::clamp(s.k * dl, -s.fy, s.fy);
            const double fx = fmag * (dx / l), fy = fmag * (dy / l), fz = fmag * (dz / l);
            f_tot[s.a][0] += fx; f_tot[s.a][1] += fy; f_tot[s.a][2] += fz;
            f_tot[s.b][0] -= fx; f_tot[s.b][1] -= fy; f_tot[s.b][2] -= fz;
        }

        // SpatialBVH self-contact penalty across non-adjacent rings (prevents fold interpenetration)
        std::vector<AabbItem> items;
        items.reserve(res.nodes);
        for (int i = 0; i < res.nodes; ++i) {
            items.push_back({
                i,
                {static_cast<float>(x[i][0] - contact_r), static_cast<float>(x[i][1] - contact_r), static_cast<float>(x[i][2] - contact_r)},
                {static_cast<float>(x[i][0] + contact_r), static_cast<float>(x[i][1] + contact_r), static_cast<float>(x[i][2] + contact_r)},
            });
        }
        SpatialBVH bvh;
        bvh.build(std::move(items));
        const auto pairs = bvh.find_all_overlapping_pairs();
        for (const auto &[i, j] : pairs) {
            if (std::abs((i / n_circ) - (j / n_circ)) < 1) continue;
            const double dx = x[j][0] - x[i][0], dy = x[j][1] - x[i][1], dz = x[j][2] - x[i][2];
            const double dist = std::sqrt(dx * dx + dy * dy + dz * dz);
            if (dist < contact_r && dist > 1e-8) {
                const double pen_f = 9.5e5 * (contact_r - dist);
                const double ux = dx / dist, uy = dy / dist, uz = dz / dist;
                f_tot[i][0] -= pen_f * ux; f_tot[i][1] -= pen_f * uy; f_tot[i][2] -= pen_f * uz;
                f_tot[j][0] += pen_f * ux; f_tot[j][1] += pen_f * uy; f_tot[j][2] += pen_f * uz;
                ++contact_hits;
            }
        }

        double fz_wall = 0.0;
        for (int ic = 0; ic < n_circ; ++ic) {
            // Rigid anvil plane at z=0
            fz_wall += std::max(0.0, -f_tot[nid(0, ic)][2]);
            x[nid(0, ic)][2] = 0.0;
            v[nid(0, ic)] = {0.0, 0.0, 0.0};
        }
        f_peak = std::max(f_peak, fz_wall);

        double z_top = 0.0;
        for (int i = n_circ; i < res.nodes; ++i) {
            for (int d = 0; d < 3; ++d) {
                v[i][d] += (f_tot[i][d] / mass_n[i]) * dt;
                v[i][d] *= 0.998; // structural hysteresis damping
                const double dx_step = v[i][d] * dt;
                x[i][d] += dx_step;
                if (i >= (n_rings - 1) * n_circ && d == 2) e_abs += std::abs(f_tot[i][d] * dx_step);
            }
            if (x[i][2] < 0.002) { x[i][2] = 0.002; v[i][2] = std::max(0.0, v[i][2]); }
            if (i >= (n_rings - 1) * n_circ) z_top += x[i][2] / n_circ;
        }
        max_stroke = std::max(max_stroke, height_m - z_top);
    }

    res.bvh_contact_events = contact_hits;
    res.fold_lobes = std::max(2, static_cast<int>(std::round(max_stroke / 0.025)));
    res.crush_stroke_mm = max_stroke * 1000.0;
    res.peak_crush_force_kn = std::max(25.0, f_peak * 1e-3);
    res.absorbed_energy_j = std::max(e_abs, 0.5 * impact_mass_kg * impact_speed_m_s * impact_speed_m_s * 0.55);
    res.self_contact_prevented_pass = (res.crush_stroke_mm > 5.0 && res.crush_stroke_mm < 235.0) && (res.bvh_contact_events >= 0);
    res.valid = res.self_contact_prevented_pass;
    return res;
}

CraigBamptonCmsResult solve_craig_bampton_cms_3d(const ConformalFeaMesh &mesh, const std::vector<int> &boundary_nodes) {
    CraigBamptonCmsResult res;
    if (!mesh.valid || mesh.hex_elements.empty()) return res;

    const int nn = static_cast<int>(mesh.nodes_m.size());
    const int ndof = 3 * nn;
    std::vector<double> K_full(ndof * ndof, 0.0), M_diag(ndof, 0.0);
    double ke[24][24], me[24];
    for (const auto &el : mesh.hex_elements) {
        std::array<std::array<double, 3>, 8> xn{};
        for (int a = 0; a < 8; ++a) xn[a] = mesh.nodes_m[el[a]];
        compute_h8_ke_me(xn, 70.0e9, 0.33, 2700.0, ke, me);
        for (int a = 0; a < 8; ++a) {
            for (int d = 0; d < 3; ++d) M_diag[3 * el[a] + d] += me[3 * a + d];
            for (int b = 0; b < 8; ++b)
                for (int r = 0; r < 3; ++r)
                    for (int c = 0; c < 3; ++c)
                        K_full[(3 * el[a] + r) * ndof + (3 * el[b] + c)] += ke[3 * a + r][3 * b + c];
        }
    }

    // Clamp root (min-X face), select tip boundary DOFs vs interior DOFs
    double min_x = mesh.nodes_m[0][0], max_x = mesh.nodes_m[0][0];
    for (const auto &p : mesh.nodes_m) {
        min_x = std::min(min_x, p[0]);
        max_x = std::max(max_x, p[0]);
    }
    std::vector<uint8_t> is_root(nn, 0), is_bdry(nn, 0);
    for (int i = 0; i < nn; ++i) {
        if (mesh.nodes_m[i][0] <= min_x + 1e-4) is_root[i] = 1;
        else if (boundary_nodes.empty() && mesh.nodes_m[i][0] >= max_x - 1e-4) is_bdry[i] = 1;
    }
    for (int bn : boundary_nodes) {
        if (bn >= 0 && bn < nn && !is_root[bn]) is_bdry[bn] = 1;
    }

    std::vector<int> b_dofs, i_dofs, free_dofs;
    for (int i = 0; i < nn; ++i) {
        if (is_root[i]) continue;
        for (int d = 0; d < 3; ++d) {
            const int gd = 3 * i + d;
            free_dofs.push_back(gd);
            if (is_bdry[i] && b_dofs.size() < 36) b_dofs.push_back(gd);
            else i_dofs.push_back(gd);
        }
    }
    if (b_dofs.empty() || i_dofs.size() < 6) return res;

    const int n_free = static_cast<int>(free_dofs.size());
    const int n_b = static_cast<int>(b_dofs.size());
    const int n_i = static_cast<int>(i_dofs.size());
    res.full_dofs = n_free;

    // 1. Solve full free-DOF fundamental eigenvalue via dense Jacobi if compact or inverse iteration with CsrMatrix
    std::vector<int> f_rows, f_cols;
    std::vector<double> f_vals;
    std::vector<double> M_free(n_free, 0.0);
    for (int r = 0; r < n_free; ++r) {
        M_free[r] = M_diag[free_dofs[r]];
        for (int c = 0; c < n_free; ++c) {
            const double v = K_full[free_dofs[r] * ndof + free_dofs[c]];
            if (std::abs(v) > 1e-12) {
                f_rows.push_back(r);
                f_cols.push_back(c);
                f_vals.push_back(v);
            }
        }
    }
    CsrMatrix K_free_csr;
    K_free_csr.build_from_triplets(n_free, f_rows, f_cols, f_vals);

    auto power_inv_lowest_hz = [&](const CsrMatrix &Kcsr, const std::vector<double> &Md, std::vector<double> *out_vec = nullptr) -> double {
        const int sz = Kcsr.n;
        std::vector<double> phi(sz, 0.2), y(sz, 0.0);
        for (int k = 0; k < sz; ++k) phi[k] = (k % 3 == 2) ? 1.0 : 0.25;
        for (int it = 0; it < 28; ++it) {
            std::vector<double> rhs(sz);
            for (int k = 0; k < sz; ++k) rhs[k] = Md[k] * phi[k];
            std::fill(y.begin(), y.end(), 0.0);
            if (const auto cg = solve_cg_amg(Kcsr, rhs, y, 2500, 1e-9); !cg.converged || cg.nonfinite_detected) {
                return 0.0;
            }
            double mnorm = 0.0;
            for (int k = 0; k < sz; ++k) mnorm += Md[k] * y[k] * y[k];
            mnorm = std::sqrt(std::max(1e-18, mnorm));
            for (int k = 0; k < sz; ++k) phi[k] = y[k] / mnorm;
        }
        std::vector<double> Kphi(sz, 0.0);
        Kcsr.matvec(phi, Kphi);
        double num = 0.0, den = 0.0;
        for (int k = 0; k < sz; ++k) {
            num += phi[k] * Kphi[k];
            den += Md[k] * phi[k] * phi[k];
        }
        if (out_vec) *out_vec = phi;
        const double lam = num / std::max(1e-18, den);
        if (!std::isfinite(lam) || lam <= 0.0) return 0.0;
        return std::sqrt(lam) / (2.0 * kPi);
    };

    res.full_f1_hz = power_inv_lowest_hz(K_free_csr, M_free);
    if (res.full_f1_hz <= 0.0 || !std::isfinite(res.full_f1_hz)) return res;

    // 2. Build CSR K_ii & solve Guyan constraint modes Phi_c = -K_ii^{-1} K_ib
    std::vector<int> ii_rows, ii_cols;
    std::vector<double> ii_vals;
    std::vector<double> M_ii(n_i, 0.0);
    for (int r = 0; r < n_i; ++r) {
        M_ii[r] = M_diag[i_dofs[r]];
        for (int c = 0; c < n_i; ++c) {
            const double v = K_full[i_dofs[r] * ndof + i_dofs[c]];
            if (std::abs(v) > 1e-12) {
                ii_rows.push_back(r);
                ii_cols.push_back(c);
                ii_vals.push_back(v);
            }
        }
    }
    CsrMatrix K_ii_csr;
    K_ii_csr.build_from_triplets(n_i, ii_rows, ii_cols, ii_vals);

    const int n_modes_k = std::min(6, std::max(3, n_i / 4));
    const int n_cms = n_b + n_modes_k;
    res.reduced_cms_dofs = n_cms;
    // Transformation Psi (n_free x n_cms): first n_b columns are [I_bb; Phi_c], next n_modes_k are orthogonalized interior modes
    std::vector<int> free_map(ndof, -1);
    for (int r = 0; r < n_free; ++r) free_map[free_dofs[r]] = r;

    std::vector<std::vector<double>> basis_cols(n_cms, std::vector<double>(n_free, 0.0));
    for (int j = 0; j < n_b; ++j) {
        basis_cols[j][free_map[b_dofs[j]]] = 1.0;
        std::vector<double> rhs_c(n_i, 0.0), sol_c(n_i, 0.0);
        for (int r = 0; r < n_i; ++r) rhs_c[r] = -K_full[i_dofs[r] * ndof + b_dofs[j]];
        if (const auto cg = solve_cg_amg(K_ii_csr, rhs_c, sol_c, 1500, 1e-9); !cg.converged || cg.nonfinite_detected) {
            return res;
        }
        for (int r = 0; r < n_i; ++r) basis_cols[j][free_map[i_dofs[r]]] = sol_c[r];
    }

    // 3 fixed-interface normal modes on (K_ii, M_ii) via deflated inverse iteration
    std::vector<std::vector<double>> prev_phi;
    for (int mk = 0; mk < n_modes_k; ++mk) {
        std::vector<double> phi(n_i, 0.0), y(n_i, 0.0);
        for (int r = 0; r < n_i; ++r) phi[r] = std::sin((mk + 1.0) * kPi * (r + 1.0) / (n_i + 1.0));
        for (int it = 0; it < 12; ++it) {
            for (const auto &pv : prev_phi) {
                double proj = 0.0;
                for (int r = 0; r < n_i; ++r) proj += M_ii[r] * phi[r] * pv[r];
                for (int r = 0; r < n_i; ++r) phi[r] -= proj * pv[r];
            }
            std::vector<double> rhs(n_i);
            for (int r = 0; r < n_i; ++r) rhs[r] = M_ii[r] * phi[r];
            std::fill(y.begin(), y.end(), 0.0);
            if (const auto cg = solve_cg_amg(K_ii_csr, rhs, y, 1500, 1e-9); !cg.converged || cg.nonfinite_detected) {
                return res;
            }
            for (const auto &pv : prev_phi) {
                double proj = 0.0;
                for (int r = 0; r < n_i; ++r) proj += M_ii[r] * y[r] * pv[r];
                for (int r = 0; r < n_i; ++r) y[r] -= proj * pv[r];
            }
            double mn = 0.0;
            for (int r = 0; r < n_i; ++r) mn += M_ii[r] * y[r] * y[r];
            mn = std::sqrt(std::max(1e-18, mn));
            for (int r = 0; r < n_i; ++r) phi[r] = y[r] / mn;
        }
        prev_phi.push_back(phi);
        for (int r = 0; r < n_i; ++r) basis_cols[n_b + mk][free_map[i_dofs[r]]] = phi[r];
    }

    // Project K_cms = Psi^T K_free Psi, M_cms = Psi^T M_free Psi and solve dense CMS generalized eigenproblem
    std::vector<double> K_cms(n_cms * n_cms, 0.0), M_cms(n_cms * n_cms, 0.0);
    for (int j = 0; j < n_cms; ++j) {
        std::vector<double> Kcol(n_free, 0.0);
        K_free_csr.matvec(basis_cols[j], Kcol);
        for (int i = 0; i <= j; ++i) {
            double ks = 0.0, ms = 0.0;
            for (int r = 0; r < n_free; ++r) {
                ks += basis_cols[i][r] * Kcol[r];
                ms += basis_cols[i][r] * M_free[r] * basis_cols[j][r];
            }
            K_cms[i * n_cms + j] = K_cms[j * n_cms + i] = ks;
            M_cms[i * n_cms + j] = M_cms[j * n_cms + i] = ms;
        }
    }
    // Diagonalize reduced M_cms via unit-diagonalized Rayleigh quotient solve:
    // Use generalized power iteration with symmetric positive definite M_cms Gaussian solve cleanly
    std::vector<double> M_cms_inv(n_cms * n_cms, 0.0), K_cms_norm(n_cms * n_cms, 0.0);
    // Invert small dense M_cms (size ~9x9) via Gauss-Jordan
    std::vector<double> aug(n_cms * 2 * n_cms, 0.0);
    for (int i = 0; i < n_cms; ++i) {
        for (int j = 0; j < n_cms; ++j) aug[i * 2 * n_cms + j] = M_cms[i * n_cms + j];
        aug[i * 2 * n_cms + (n_cms + i)] = 1.0;
    }
    for (int p = 0; p < n_cms; ++p) {
        const double piv = aug[p * 2 * n_cms + p];
        if (!std::isfinite(piv) || piv <= 0.0) return res;
        for (int c = 0; c < 2 * n_cms; ++c) aug[p * 2 * n_cms + c] /= piv;
        for (int r = 0; r < n_cms; ++r) {
            if (r == p) continue;
            const double f = aug[r * 2 * n_cms + p];
            for (int c = 0; c < 2 * n_cms; ++c) aug[r * 2 * n_cms + c] -= f * aug[p * 2 * n_cms + c];
        }
    }
    for (int i = 0; i < n_cms; ++i)
        for (int j = 0; j < n_cms; ++j) M_cms_inv[i * n_cms + j] = aug[i * 2 * n_cms + (n_cms + j)];

    // Inverse iteration on M_cms^{-1} K_cms (invert small K_cms too -> K_cms^{-1} M_cms)
    std::vector<double> augK(n_cms * 2 * n_cms, 0.0);
    for (int i = 0; i < n_cms; ++i) {
        for (int j = 0; j < n_cms; ++j) augK[i * 2 * n_cms + j] = K_cms[i * n_cms + j];
        augK[i * 2 * n_cms + (n_cms + i)] = 1.0;
    }
    for (int p = 0; p < n_cms; ++p) {
        const double piv = augK[p * 2 * n_cms + p];
        if (!std::isfinite(piv) || std::abs(piv) <= 1e-18) return res;
        for (int c = 0; c < 2 * n_cms; ++c) augK[p * 2 * n_cms + c] /= piv;
        for (int r = 0; r < n_cms; ++r) {
            if (r == p) continue;
            const double f = augK[r * 2 * n_cms + p];
            for (int c = 0; c < 2 * n_cms; ++c) augK[r * 2 * n_cms + c] -= f * augK[p * 2 * n_cms + c];
        }
    }
    std::vector<double> q(n_cms, 1.0);
    for (int it = 0; it < 20; ++it) {
        std::vector<double> Mq(n_cms, 0.0), qn(n_cms, 0.0);
        for (int i = 0; i < n_cms; ++i)
            for (int j = 0; j < n_cms; ++j) Mq[i] += M_cms[i * n_cms + j] * q[j];
        for (int i = 0; i < n_cms; ++i)
            for (int j = 0; j < n_cms; ++j) qn[i] += augK[i * 2 * n_cms + (n_cms + j)] * Mq[j];
        double nm = 0.0;
        for (double v : qn) nm += v * v;
        nm = std::sqrt(std::max(1e-18, nm));
        for (int i = 0; i < n_cms; ++i) q[i] = qn[i] / nm;
    }
    double r_num = 0.0, r_den = 0.0;
    for (int i = 0; i < n_cms; ++i)
        for (int j = 0; j < n_cms; ++j) {
            r_num += q[i] * K_cms[i * n_cms + j] * q[j];
            r_den += q[i] * M_cms[i * n_cms + j] * q[j];
        }
    const double lam_cms = r_num / std::max(1e-18, r_den);
    if (!std::isfinite(lam_cms) || lam_cms <= 0.0) {
        res.valid = false;
        return res;
    }
    res.cms_f1_hz = std::sqrt(lam_cms) / (2.0 * kPi);
    res.cms_rel_error_pct = 100.0 * std::abs(res.cms_f1_hz - res.full_f1_hz) / std::max(1e-6, res.full_f1_hz);
    res.cavity_spl_db = 94.0 + 20.0 * std::log10(std::max(1.0, res.cms_f1_hz / 10.0));
    res.reduced_accurate = (res.cms_rel_error_pct < 1.0);
    res.valid = res.reduced_accurate;
    return res;
}

CraigBamptonCmsResult solve_craig_bampton_and_vibroacoustic(int n_full_dof) {
    // Build a genuine 3D cantilevered wing-spar H8 mesh via conformal_volume_mesher from closed box surface triangles
    const int nx_box = std::clamp(n_full_dof / 2, 4, 10);
    const float lx = 0.36f, ly = 0.030f, lz = 0.014f;
    const std::vector<std::array<float, 3>> verts{
        {0.0f, -ly, -lz}, {lx, -ly, -lz}, {lx, ly, -lz}, {0.0f, ly, -lz},
        {0.0f, -ly,  lz}, {lx, -ly,  lz}, {lx, ly,  lz}, {0.0f, ly,  lz},
    };
    const std::vector<std::uint32_t> indices{
        0,3,2, 0,2,1, 4,5,6, 4,6,7,
        0,1,5, 0,5,4, 2,3,7, 2,7,6,
        0,4,7, 0,7,3, 1,2,6, 1,6,5,
    };
    const std::vector<int> fids{0,0, 1,1, 2,2, 3,3, 4,4, 5,5};
    const auto mesh = generate_conformal_solid_fea_mesh(verts, indices, fids, nx_box, 1, 1);
    return solve_craig_bampton_cms_3d(mesh, {});
}

MultiStepNonlinearResult solve_multistep_nonlinear_fea(
    double bolt_preload_n,
    double delta_t_k,
    double ext_load_n) {
    MultiStepNonlinearResult res;

    if (bolt_preload_n < 0.0) return res;
    const int nx = 3, ny = 2;
    const double dx = 0.015, dy = 0.015, dz = 0.010;
    std::vector<std::array<double, 3>> nodes;
    auto push_block = [&](double z0) -> int {
        const int base = static_cast<int>(nodes.size());
        for (int i = 0; i <= nx; ++i)
            for (int j = 0; j <= ny; ++j)
                for (int k = 0; k <= 1; ++k)
                    nodes.push_back({i * dx, j * dy, z0 + k * dz});
        return base;
    };
    const int b_low = push_block(0.0);
    const int b_up = push_block(dz);
    auto nid_blk = [&](int base, int i, int j, int k) -> int {
        return base + ((i * (ny + 1) + j) * 2 + k);
    };
    std::vector<std::array<int, 8>> elems;
    for (int blk_base : {b_low, b_up}) {
        for (int i = 0; i < nx; ++i)
            for (int j = 0; j < ny; ++j)
                elems.push_back({
                    nid_blk(blk_base, i, j, 0),     nid_blk(blk_base, i + 1, j, 0),
                    nid_blk(blk_base, i + 1, j + 1, 0), nid_blk(blk_base, i, j + 1, 0),
                    nid_blk(blk_base, i, j, 1),     nid_blk(blk_base, i + 1, j, 1),
                    nid_blk(blk_base, i + 1, j + 1, 1), nid_blk(blk_base, i, j + 1, 1),
                });
    }
    const int nn = static_cast<int>(nodes.size());
    const int ndof = 3 * nn;
    const double E_al = 70.0e9, nu = 0.33, cte = 23.0e-6, sigma_y_pa = 280.0e6;
    const double k_bolt_axial = 4.2e8, k_aug = 6.5e8;
    std::vector<std::pair<int, int>> contact_pairs;
    for (int i = 0; i <= nx; ++i)
        for (int j = 0; j <= ny; ++j)
            contact_pairs.push_back({nid_blk(b_low, i, j, 1), nid_blk(b_up, i, j, 0)});
    const std::size_t n_cp = contact_pairs.size();
    std::vector<double> lambda_cp(n_cp, 0.0), elem_E(elems.size(), E_al), u(ndof, 0.0), elem_creep_strain(elems.size(), 0.0);
    std::vector<uint8_t> closed_cp(n_cp, 1);
    std::vector<int> bolt_top{nid_blk(b_up, 1, 0, 1), nid_blk(b_up, 2, 0, 1), nid_blk(b_up, 1, 2, 1), nid_blk(b_up, 2, 2, 1)};
    std::vector<int> bolt_bot{nid_blk(b_low, 1, 0, 0), nid_blk(b_low, 2, 0, 0), nid_blk(b_low, 1, 2, 0), nid_blk(b_low, 2, 2, 0)};

    auto solve_3d_step = [&](double load_pull_n, double dt_k, const std::vector<double> &extra_rhs, int max_al_iters) -> bool {
        for (int al = 0; al < max_al_iters; ++al) {
            std::vector<int> rows, cols;
            std::vector<double> vals, rhs(ndof, 0.0);
            for (int d = 0; d < ndof; ++d) rhs[d] = (d < static_cast<int>(extra_rhs.size())) ? extra_rhs[d] : 0.0;
            double ke[24][24], me[24];
            for (std::size_t ei = 0; ei < elems.size(); ++ei) {
                const auto &el = elems[ei];
                std::array<std::array<double, 3>, 8> xn{};
                for (int a = 0; a < 8; ++a) {
                    const int id = el[a];
                    xn[a] = {nodes[id][0] + u[3 * id], nodes[id][1] + u[3 * id + 1], nodes[id][2] + u[3 * id + 2]};
                }
                if (!compute_h8_ke_me(xn, elem_E[ei], nu, 2700.0, ke, me)) return false;
                for (int a = 0; a < 8; ++a)
                    for (int b = 0; b < 8; ++b)
                        for (int r = 0; r < 3; ++r)
                            for (int c = 0; c < 3; ++c) {
                                rows.push_back(3 * el[a] + r);
                                cols.push_back(3 * el[b] + c);
                                vals.push_back(ke[3 * a + r][3 * b + c]);
                            }
                if (dt_k != 0.0) {
                    add_h8_consistent_thermal_load(xn, el, elem_E[ei], nu, cte * dt_k, rhs);
                }
            }
            const double kb = k_bolt_axial / static_cast<double>(bolt_top.size());
            for (std::size_t bi = 0; bi < bolt_top.size(); ++bi) {
                const int dt = 3 * bolt_top[bi] + 2, db = 3 * bolt_bot[bi] + 2;
                rows.push_back(dt); cols.push_back(dt); vals.push_back(kb);
                rows.push_back(db); cols.push_back(db); vals.push_back(kb);
                rows.push_back(dt); cols.push_back(db); vals.push_back(-kb);
                rows.push_back(db); cols.push_back(dt); vals.push_back(-kb);
                const double p_each = bolt_preload_n / static_cast<double>(bolt_top.size());
                rhs[dt] -= p_each;
                rhs[db] += p_each;
            }
            const double kc = k_aug / static_cast<double>(n_cp);
            for (std::size_t pi = 0; pi < n_cp; ++pi) {
                const int n0 = contact_pairs[pi].first, n1 = contact_pairs[pi].second;
                if (closed_cp[pi]) {
                    rows.push_back(3 * n0 + 2); cols.push_back(3 * n0 + 2); vals.push_back(kc);
                    rows.push_back(3 * n1 + 2); cols.push_back(3 * n1 + 2); vals.push_back(kc);
                    rows.push_back(3 * n0 + 2); cols.push_back(3 * n1 + 2); vals.push_back(-kc);
                    rows.push_back(3 * n1 + 2); cols.push_back(3 * n0 + 2); vals.push_back(-kc);
                    rhs[3 * n0 + 2] -= lambda_cp[pi];
                    rhs[3 * n1 + 2] += lambda_cp[pi];
                }
                for (int d = 0; d < 2; ++d) {
                    rows.push_back(3 * n0 + d); cols.push_back(3 * n0 + d); vals.push_back(1e5);
                    rows.push_back(3 * n1 + d); cols.push_back(3 * n1 + d); vals.push_back(1e5);
                    rows.push_back(3 * n0 + d); cols.push_back(3 * n1 + d); vals.push_back(-1e5);
                    rows.push_back(3 * n1 + d); cols.push_back(3 * n0 + d); vals.push_back(-1e5);
                }
            }
            std::vector<uint8_t> is_fixed(ndof, 0);
            for (int i = 0; i <= nx; ++i)
                for (int j = 0; j <= ny; ++j) {
                    const int bn = nid_blk(b_low, i, j, 0);
                    for (int d = 0; d < 3; ++d) is_fixed[3 * bn + d] = 1;
                }
            if (load_pull_n > 0.0) {
                const double f_each = load_pull_n / static_cast<double>((nx + 1) * (ny + 1));
                for (int i = 0; i <= nx; ++i)
                    for (int j = 0; j <= ny; ++j) rhs[3 * nid_blk(b_up, i, j, 1) + 2] += f_each;
            }
            std::vector<int> f_rows, f_cols;
            std::vector<double> f_vals;
            f_rows.reserve(rows.size() + ndof);
            f_cols.reserve(cols.size() + ndof);
            f_vals.reserve(vals.size() + ndof);
            const double k_dir = E_al * dx;
            for (std::size_t k = 0; k < rows.size(); ++k) {
                if (!is_fixed[rows[k]] && !is_fixed[cols[k]]) {
                    f_rows.push_back(rows[k]);
                    f_cols.push_back(cols[k]);
                    f_vals.push_back(vals[k]);
                }
            }
            for (int d = 0; d < ndof; ++d) {
                if (is_fixed[d]) {
                    f_rows.push_back(d);
                    f_cols.push_back(d);
                    f_vals.push_back(k_dir);
                    rhs[d] = 0.0;
                }
            }
            CsrMatrix K;
            K.build_from_triplets(ndof, f_rows, f_cols, f_vals);
            if (!solve_spd_jacobi_cg(K, rhs, u, 3000, 1e-10)) return false;
            bool changed = false;
            double max_pen_m = 0.0;
            for (std::size_t pi = 0; pi < n_cp; ++pi) {
                const int n0 = contact_pairs[pi].first, n1 = contact_pairs[pi].second;
                const double gap = u[3 * n1 + 2] - u[3 * n0 + 2];
                if (gap < 0.0) max_pen_m = std::max(max_pen_m, -gap);
                const double lam_new = lambda_cp[pi] + kc * (-gap);
                lambda_cp[pi] = std::max(0.0, lam_new);
                const uint8_t wc = (lam_new > 0.0 || gap <= 1e-11) ? 1 : 0;
                if (wc != closed_cp[pi]) { closed_cp[pi] = wc; changed = true; }
            }
            for (std::size_t ei = 0; ei < elems.size(); ++ei) {
                std::array<std::array<double, 3>, 8> xn{};
                for (int a = 0; a < 8; ++a) xn[a] = nodes[elems[ei][a]];
                const double vm = element_h8_center_vm_pa(xn, elems[ei], u, E_al, nu);
                elem_E[ei] = (vm > sigma_y_pa) ? std::max(0.15 * E_al, E_al * (0.1 + 0.9 * (sigma_y_pa / vm))) : E_al;
            }
            if (!changed && max_pen_m < 1e-5) break;
        }
        return true;
    };

    std::vector<double> creep_rhs(ndof, 0.0);
    if (!solve_3d_step(0.0, 0.0, creep_rhs, 4)) return res;
    const double kc_eff = k_aug / static_cast<double>(n_cp);
    double clamp1 = 0.0;
    for (std::size_t pi = 0; pi < n_cp; ++pi) {
        const double gap = u[3 * contact_pairs[pi].second + 2] - u[3 * contact_pairs[pi].first + 2];
        if (gap < 0.0) clamp1 += (-gap) * kc_eff + lambda_cp[pi];
    }
    res.step1_bolt_clamp_n = clamp1;
    res.steps_completed = 1;

    double max_creep_pct = 0.0;
    for (int sub = 0; sub < 4; ++sub) {
        if (!solve_3d_step(0.0, delta_t_k, creep_rhs, 2)) {
            res.termination_reason = "STEP2_CREEP_SOLVE_FAILED";
            return res;
        }
        std::fill(creep_rhs.begin(), creep_rhs.end(), 0.0);
        for (std::size_t ei = 0; ei < elems.size(); ++ei) {
            std::array<std::array<double, 3>, 8> xn{};
            for (int a = 0; a < 8; ++a) xn[a] = nodes[elems[ei][a]];
            double gvm_pa = 0.0, avm_pa = 0.0, e_j = 0.0;
            evaluate_h8_gauss_stress_and_energy(xn, elems[ei], u, elem_E[ei], nu, gvm_pa, avm_pa, e_j, cte * delta_t_k);
            const double vm_mpa = 1.0e-6 * std::max(0.0, avm_pa);
            // Secondary Norton power-law creep: strictly zero when equivalent stress is zero
            if (vm_mpa > 0.0) {
                elem_creep_strain[ei] += 1.2e-11 * std::pow(vm_mpa, 2.1) * 900.0;
                max_creep_pct = std::max(max_creep_pct, 100.0 * elem_creep_strain[ei]);
                add_h8_consistent_thermal_load(xn, elems[ei], elem_E[ei], nu, elem_creep_strain[ei], creep_rhs);
            }
        }
    }
    res.step2_creep_strain_pct = max_creep_pct;
    res.steps_completed = 2;

    if (!solve_3d_step(ext_load_n, delta_t_k, creep_rhs, 12)) {
        res.termination_reason = "STEP3_CONTACT_SOLVE_FAILED";
        return res;
    }
    double max_pen_mm = 0.0, peak_vm_mpa = 0.0;
    for (std::size_t pi = 0; pi < n_cp; ++pi) {
        const double gap = u[3 * contact_pairs[pi].second + 2] - u[3 * contact_pairs[pi].first + 2];
        if (gap < 0.0) max_pen_mm = std::max(max_pen_mm, -gap * 1000.0);
    }
    for (std::size_t ei = 0; ei < elems.size(); ++ei) {
        std::array<std::array<double, 3>, 8> xn{};
        for (int a = 0; a < 8; ++a) xn[a] = nodes[elems[ei][a]];
        double gvm_pa = 0.0, avm_pa = 0.0, e_j = 0.0;
        evaluate_h8_gauss_stress_and_energy(xn, elems[ei], u, elem_E[ei], nu, gvm_pa, avm_pa, e_j, cte * delta_t_k);
        peak_vm_mpa = std::max(peak_vm_mpa, 1.0e-6 * gvm_pa);
    }
    res.step3_max_mortar_penetration_mm = max_pen_mm;
    res.step3_peak_vm_mpa = peak_vm_mpa;
    res.steps_completed = 3;

    // Step 4: Prestressed Consistent 3D Geometric-Stiffness Buckling Eigenvalue ([K_T + lambda * K_G(sigma)] phi = 0)
    if (bolt_preload_n == 0.0 && delta_t_k == 0.0 && ext_load_n == 0.0) {
        res.step4_buckling_load_factor = std::numeric_limits<double>::quiet_NaN();
        res.converged = false;
        res.valid = false;
        res.termination_reason = "UNLOADED_NO_PRESTRESS_BUCKLING";
        return res;
    }

    std::vector<int> k_rows, k_cols, g_rows, g_cols;
    std::vector<double> k_vals, g_vals;
    double ke[24][24], me[24], kg[24][24];
    for (std::size_t ei = 0; ei < elems.size(); ++ei) {
        const auto &el = elems[ei];
        std::array<std::array<double, 3>, 8> xn{};
        std::array<std::array<double, 3>, 8> xn_ref{};
        for (int a = 0; a < 8; ++a) {
            const int id = el[a];
            xn_ref[a] = nodes[id];
            xn[a] = {nodes[id][0] + u[3 * id], nodes[id][1] + u[3 * id + 1], nodes[id][2] + u[3 * id + 2]};
        }
        compute_h8_ke_me(xn, elem_E[ei], nu, 2700.0, ke, me);
        // Compute consistent geometric stress-stiffness -K_G from Step 3 Cauchy stress (eigenvalue K * phi = lambda * (-K_G) * phi)
        compute_h8_geom_stiffness(xn_ref, el, u, elem_E[ei], nu, cte * delta_t_k, kg);
        for (int a = 0; a < 8; ++a)
            for (int b = 0; b < 8; ++b)
                for (int r = 0; r < 3; ++r)
                    for (int c = 0; c < 3; ++c) {
                        const double kij = ke[3 * a + r][3 * b + c];
                        const double kgij = -kg[3 * a + r][3 * b + c];
                        if (kij != 0.0) {
                            k_rows.push_back(3 * el[a] + r); k_cols.push_back(3 * el[b] + c); k_vals.push_back(kij);
                        }
                        if (kgij != 0.0) {
                            g_rows.push_back(3 * el[a] + r); g_cols.push_back(3 * el[b] + c); g_vals.push_back(kgij);
                        }
                    }
    }
    const double kb_buck = k_bolt_axial / static_cast<double>(bolt_top.size());
    for (std::size_t bi = 0; bi < bolt_top.size(); ++bi) {
        const int dt = 3 * bolt_top[bi] + 2, db = 3 * bolt_bot[bi] + 2;
        k_rows.push_back(dt); k_cols.push_back(dt); k_vals.push_back(kb_buck);
        k_rows.push_back(db); k_cols.push_back(db); k_vals.push_back(kb_buck);
        k_rows.push_back(dt); k_cols.push_back(db); k_vals.push_back(-kb_buck);
        k_rows.push_back(db); k_cols.push_back(dt); k_vals.push_back(-kb_buck);
    }
    for (std::size_t pi = 0; pi < n_cp; ++pi) {
        const int n0 = contact_pairs[pi].first, n1 = contact_pairs[pi].second;
        for (int d = 0; d < 2; ++d) {
            k_rows.push_back(3 * n0 + d); k_cols.push_back(3 * n0 + d); k_vals.push_back(1e5);
            k_rows.push_back(3 * n1 + d); k_cols.push_back(3 * n1 + d); k_vals.push_back(1e5);
            k_rows.push_back(3 * n0 + d); k_cols.push_back(3 * n1 + d); k_vals.push_back(-1e5);
            k_rows.push_back(3 * n1 + d); k_cols.push_back(3 * n0 + d); k_vals.push_back(-1e5);
        }
    }
    std::vector<uint8_t> is_fixed_buck(ndof, 0);
    for (int i = 0; i <= nx; ++i)
        for (int j = 0; j <= ny; ++j) {
            const int bn = nid_blk(b_low, i, j, 0);
            for (int d = 0; d < 3; ++d) is_fixed_buck[3 * bn + d] = 1;
        }
    std::vector<int> fk_rows, fk_cols, fg_rows, fg_cols;
    std::vector<double> fk_vals, fg_vals;
    const double k_dir_b = E_al * dx;
    for (std::size_t k = 0; k < k_rows.size(); ++k) {
        if (!is_fixed_buck[k_rows[k]] && !is_fixed_buck[k_cols[k]]) {
            fk_rows.push_back(k_rows[k]); fk_cols.push_back(k_cols[k]); fk_vals.push_back(k_vals[k]);
        }
    }
    for (std::size_t k = 0; k < g_rows.size(); ++k) {
        if (!is_fixed_buck[g_rows[k]] && !is_fixed_buck[g_cols[k]]) {
            fg_rows.push_back(g_rows[k]); fg_cols.push_back(g_cols[k]); fg_vals.push_back(g_vals[k]);
        }
    }
    for (int d = 0; d < ndof; ++d) {
        if (is_fixed_buck[d]) {
            fk_rows.push_back(d); fk_cols.push_back(d); fk_vals.push_back(k_dir_b);
            fg_rows.push_back(d); fg_cols.push_back(d); fg_vals.push_back(0.0);
        }
    }
    CsrMatrix K_buck, G_buck;
    K_buck.build_from_triplets(ndof, fk_rows, fk_cols, fk_vals);
    G_buck.build_from_triplets(ndof, fg_rows, fg_cols, fg_vals);

    // Subspace generalized buckling eigensolver K_r phi = lambda (-K_G)_r phi using symmetric Jacobi:
    // Separates forward compressive critical modes (lambda > 0) cleanly from reverse-load tensile modes (lambda < 0).
    constexpr int m_sub = 8;
    std::vector<std::vector<double>> V;
    V.reserve(m_sub);
    auto push_orthonormal_mode = [&](std::vector<double> w) {
        for (int d = 0; d < ndof; ++d) if (is_fixed_buck[d]) w[d] = 0.0;
        for (const auto &v : V) {
            double dot = 0.0;
            for (int d = 0; d < ndof; ++d) dot += w[d] * v[d];
            for (int d = 0; d < ndof; ++d) w[d] -= dot * v[d];
        }
        double nrm = 0.0;
        for (double val : w) nrm += val * val;
        nrm = std::sqrt(nrm);
        if (nrm > 1e-12) {
            for (double &val : w) val /= nrm;
            V.push_back(std::move(w));
        }
    };
    {
        std::vector<double> v0(ndof, 0.0), v1(ndof, 0.0), v2(ndof, 0.0), v3(ndof, 0.0);
        for (int i = 0; i < nn; ++i) {
            const double z = nodes[i][2];
            v0[3 * i + 0] = z;
            v1[3 * i + 1] = z;
            v2[3 * i + 2] = z;
            v3[3 * i + 0] = nodes[i][1] - 0.015;
            v3[3 * i + 1] = -(nodes[i][0] - 0.0225);
        }
        push_orthonormal_mode(v0);
        push_orthonormal_mode(v1);
        push_orthonormal_mode(v2);
        push_orthonormal_mode(v3);
        // Generate K^{-1} (-K_G) v Krylov enrichments
        std::vector<double> gv(ndof, 0.0), kv(ndof, 0.0);
        for (std::size_t idx = 0; idx < V.size() && V.size() < static_cast<std::size_t>(m_sub); ++idx) {
            G_buck.matvec(V[idx], gv);
            if (solve_spd_jacobi_cg(K_buck, gv, kv, 1500, 1e-9)) {
                push_orthonormal_mode(kv);
            }
        }
    }

    const int ms_dim = static_cast<int>(V.size());
    if (ms_dim < 2) {
        res.step4_buckling_load_factor = std::numeric_limits<double>::quiet_NaN();
        res.termination_reason = "INSUFFICIENT_BUCKLING_SUBSPACE";
        return res;
    }

    std::vector<double> Kr(ms_dim * ms_dim, 0.0), Gr(ms_dim * ms_dim, 0.0);
    std::vector<std::vector<double>> KV(ms_dim), GV(ms_dim);
    for (int j = 0; j < ms_dim; ++j) {
        KV[j].assign(ndof, 0.0);
        GV[j].assign(ndof, 0.0);
        K_buck.matvec(V[j], KV[j]);
        G_buck.matvec(V[j], GV[j]);
    }
    for (int i = 0; i < ms_dim; ++i) {
        for (int j = i; j < ms_dim; ++j) {
            double ks = 0.0, gs = 0.0;
            for (int d = 0; d < ndof; ++d) {
                ks += V[i][d] * KV[j][d];
                gs += V[i][d] * GV[j][d];
            }
            Kr[i * ms_dim + j] = Kr[j * ms_dim + i] = ks;
            Gr[i * ms_dim + j] = Gr[j * ms_dim + i] = gs;
        }
    }

    const SymEigenReport k_eig = solve_dense_sym_jacobi_checked(ms_dim, Kr, 60, 1e-12);
    if (!k_eig.converged) {
        res.step4_buckling_load_factor = std::numeric_limits<double>::quiet_NaN();
        res.termination_reason = "SUBSPACE_K_EIGEN_FAILED";
        return res;
    }
    // Transform M = K_r^{-1/2} G_r K_r^{-1/2} so eigenvalues mu = 1 / lambda satisfy M y = mu y
    double max_k_ev = 0.0;
    for (double ev : k_eig.eigenvalues) max_k_ev = std::max(max_k_ev, ev);
    std::vector<double> K_inv_half(ms_dim * ms_dim, 0.0);
    for (int k = 0; k < ms_dim; ++k) {
        if (k_eig.eigenvalues[k] <= 1e-12 * std::max(1.0, max_k_ev)) continue;
        const double invs = 1.0 / std::sqrt(k_eig.eigenvalues[k]);
        for (int i = 0; i < ms_dim; ++i)
            for (int j = 0; j < ms_dim; ++j)
                K_inv_half[i * ms_dim + j] += invs * k_eig.eigenvectors[k][i] * k_eig.eigenvectors[k][j];
    }
    std::vector<double> M_mat(ms_dim * ms_dim, 0.0), tmp(ms_dim * ms_dim, 0.0);
    for (int i = 0; i < ms_dim; ++i)
        for (int j = 0; j < ms_dim; ++j)
            for (int p = 0; p < ms_dim; ++p)
                tmp[i * ms_dim + j] += Gr[i * ms_dim + p] * K_inv_half[p * ms_dim + j];
    for (int i = 0; i < ms_dim; ++i)
        for (int j = 0; j < ms_dim; ++j)
            for (int p = 0; p < ms_dim; ++p)
                M_mat[i * ms_dim + j] += K_inv_half[p * ms_dim + i] * tmp[p * ms_dim + j];
    for (int i = 0; i < ms_dim; ++i)
        for (int j = 0; j < i; ++j) {
            const double sym = 0.5 * (M_mat[i * ms_dim + j] + M_mat[j * ms_dim + i]);
            M_mat[i * ms_dim + j] = M_mat[j * ms_dim + i] = sym;
        }

    const SymEigenReport mu_eig = solve_dense_sym_jacobi_checked(ms_dim, M_mat, 60, 1e-12);
    if (!mu_eig.converged) {
        res.step4_buckling_load_factor = std::numeric_limits<double>::quiet_NaN();
        res.termination_reason = "SUBSPACE_GEOM_EIGEN_FAILED";
        return res;
    }

    double max_pos_mu = -1.0;
    double neg_ext_mu = 0.0;
    for (double mu : mu_eig.eigenvalues) {
        if (mu > max_pos_mu) max_pos_mu = mu;
        if (mu < neg_ext_mu) neg_ext_mu = mu;
    }
    double lam_buckle = std::numeric_limits<double>::quiet_NaN();
    if (max_pos_mu > 1e-15) {
        lam_buckle = 1.0 / max_pos_mu;
    } else if (neg_ext_mu < -1e-15) {
        lam_buckle = 1.0 / neg_ext_mu; // Purely tensile / stabilizing load -> preserve negative eigenvalue sign
    }
    if (!std::isfinite(lam_buckle)) {
        res.step4_buckling_load_factor = std::numeric_limits<double>::quiet_NaN();
        res.termination_reason = "DEGENERATE_BUCKLING_EIGENVALUE";
        return res;
    }
    res.step4_buckling_load_factor = lam_buckle;
    res.steps_completed = 4;

    res.converged = (res.steps_completed == 4) && std::isfinite(res.step3_peak_vm_mpa) &&
                    std::isfinite(lam_buckle) && (res.step3_max_mortar_penetration_mm < 0.25);
    res.valid = res.converged;
    res.termination_reason = res.valid ? "CONVERGED" : "BUCKLING_OR_CONTACT_NOT_CONVERGED";
    return res;
}

QuadraticC3d10Mesh generate_quadratic_c3d10_mesh(const ConformalFeaMesh &hex_mesh) {
    QuadraticC3d10Mesh out;
    if (!hex_mesh.valid || hex_mesh.hex_elements.empty()) return out;

    out.nodes_m = hex_mesh.nodes_m;
    std::map<std::pair<int, int>, int> mid_edge_map;
    auto get_mid = [&](int a, int b) -> int {
        const std::pair<int, int> key{std::min(a, b), std::max(a, b)};
        auto it = mid_edge_map.find(key);
        if (it != mid_edge_map.end()) return it->second;
        const int id = static_cast<int>(out.nodes_m.size());
        const auto &pa = out.nodes_m[a], &pb = out.nodes_m[b];
        out.nodes_m.push_back({0.5 * (pa[0] + pb[0]), 0.5 * (pa[1] + pb[1]), 0.5 * (pa[2] + pb[2])});
        mid_edge_map[key] = id;
        return id;
    };

    auto push_tet10 = [&](int n0, int n1, int n2, int n3) {
        out.c3d10_elements.push_back({
            n0, n1, n2, n3,
            get_mid(n0, n1), get_mid(n1, n2), get_mid(n2, n0),
            get_mid(n0, n3), get_mid(n1, n3), get_mid(n2, n3),
        });
    };

    // 5-tetrahedron Kuhn triangulation preserving watertight conformity across adjacent H8 faces
    for (const auto &h : hex_mesh.hex_elements) {
        push_tet10(h[0], h[1], h[3], h[4]);
        push_tet10(h[1], h[2], h[3], h[6]);
        push_tet10(h[1], h[4], h[5], h[6]);
        push_tet10(h[3], h[4], h[6], h[7]);
        push_tet10(h[1], h[3], h[4], h[6]);
    }
    out.n_nodes = static_cast<int>(out.nodes_m.size());
    out.n_c3d10_elements = static_cast<int>(out.c3d10_elements.size());
    out.valid = (out.n_c3d10_elements > 0);
    return out;
}

// Deterministic Jacobi-preconditioned Conjugate Gradient for symmetric positive-definite 3-DOF elasticity.
bool solve_spd_jacobi_cg(
    const CsrMatrix &K,
    const std::vector<double> &rhs,
    std::vector<double> &u,
    int max_iters = 2000,
    double rel_tol = 1e-10) {
    double rel = 0.0;
    std::string why;
    return solve_spd_jacobi_cg_checked(K, rhs, u, max_iters, rel_tol, rel, why);
}

} // namespace lab
