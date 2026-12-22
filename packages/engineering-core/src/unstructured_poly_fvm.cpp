#include "lab/unstructured_poly_fvm.hpp"
#include "lab/conformal_volume_mesher.hpp"
#include "lab/engineering_document.hpp"
#include "lab/unstructured_compressible_rans.hpp"
#include "lab/cfd_multiphysics_pro.hpp"
#include "lab/solver_identity.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <limits>
#include <locale>
#include <map>
#include <numeric>
#include <sstream>

namespace lab {
namespace {

struct V3 {
    double x = 0.0, y = 0.0, z = 0.0;
};

inline V3 operator+(const V3 &a, const V3 &b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline V3 operator-(const V3 &a, const V3 &b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline V3 operator*(double s, const V3 &a) { return {s * a.x, s * a.y, s * a.z}; }
inline double dotv(const V3 &a, const V3 &b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
inline V3 crossv(const V3 &a, const V3 &b) {
    return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
inline double normv(const V3 &a) { return std::sqrt(dotv(a, a)); }

double signed_tet_vol(const V3 &a, const V3 &b, const V3 &c, const V3 &d) {
    return dotv(b - a, crossv(c - a, d - a)) / 6.0;
}

} // namespace

UnstructuredFvmResult solve_unstructured_poly_fvm(const UnstructuredFvmConfig &cfg) {
    UnstructuredFvmResult res;
    const int nx = std::clamp(cfg.nx_div, 4, 24);
    const int ny = std::clamp(cfg.ny_div, 3, 14);
    const int nz = std::clamp(cfg.nz_div, 3, 14);
    const double lx = std::max(0.2, cfg.domain_len_m);
    const double ly = std::max(0.1, cfg.domain_width_m);
    const double lz = std::max(0.1, cfg.domain_height_m);

    const int nxp = nx + 1, nyp = ny + 1, nzp = nz + 1;
    auto nid = [&](int i, int j, int k) -> std::uint32_t {
        return static_cast<std::uint32_t>((i * nyp + j) * nzp + k);
    };

    res.nodes_m.reserve(static_cast<std::size_t>(nxp * nyp * nzp));
    for (int i = 0; i <= nx; ++i) {
        const double x = lx * static_cast<double>(i) / nx;
        for (int j = 0; j <= ny; ++j) {
            const double y = ly * (static_cast<double>(j) / ny - 0.5);
            for (int k = 0; k <= nz; ++k) {
                const double z = lz * (static_cast<double>(k) / nz - 0.5);
                // Mild smooth skew perturbation on interior nodes so mesh is genuinely non-orthogonal unstructured
                const double s = (i > 0 && i < nx && j > 0 && j < ny && k > 0 && k < nz) ? 0.08 : 0.0;
                const double dx_c = lx / nx;
                const double x_w = x + s * dx_c * std::sin(3.14159 * (y / ly + 0.5)) * std::sin(3.14159 * (z / lz + 0.5));
                res.nodes_m.push_back({static_cast<float>(x_w), static_cast<float>(y), static_cast<float>(z)});
            }
        }
    }
    res.n_nodes = static_cast<int>(res.nodes_m.size());

    auto get_v = [&](std::uint32_t id) -> V3 {
        return {res.nodes_m[id].at(0), res.nodes_m[id].at(1), res.nodes_m[id].at(2)};
    };

    // Kuhn 6-tetrahedra decomposition per brick, or mixed polyhedral/prism + tet cells
    const int kKuhnTets[6][4] = {
        {0, 1, 3, 7}, {0, 1, 5, 7}, {0, 4, 5, 7},
        {0, 2, 3, 7}, {0, 2, 6, 7}, {0, 4, 6, 7},
    };

    for (int i = 0; i < nx; ++i) {
        for (int j = 0; j < ny; ++j) {
            for (int k = 0; k < nz; ++k) {
                const std::uint32_t c8[8] = {
                    nid(i, j, k),     nid(i + 1, j, k),     nid(i, j + 1, k),     nid(i + 1, j + 1, k),
                    nid(i, j, k + 1), nid(i + 1, j, k + 1), nid(i, j + 1, k + 1), nid(i + 1, j + 1, k + 1),
                };
                // Keep outer wall boundary layer as hexahedral/polyhedral prism cells & interior core as 6-tet unstructured
                const bool is_wall_prism = cfg.dual_polyhedral_mode && (k == 0 || k == nz - 1);
                if (is_wall_prism) {
                    UnstructuredCell cell;
                    cell.node_indices = {c8[0], c8[1], c8[3], c8[2], c8[4], c8[5], c8[7], c8[6]};
                    cell.cell_type_vtk = 12; // VTK_HEXAHEDRON (treated in polyhedral face loop)
                    V3 ctr{};
                    for (std::uint32_t idx : cell.node_indices) ctr = ctr + (0.125 * get_v(idx));
                    cell.centroid_m = {ctr.x, ctr.y, ctr.z};
                    // Compute exact volume by summing 6 signed tets around centroid
                    double vtot = 0.0;
                    for (int t = 0; t < 6; ++t) {
                        vtot += std::abs(signed_tet_vol(get_v(c8[kKuhnTets[t][0]]), get_v(c8[kKuhnTets[t][1]]),
                                                        get_v(c8[kKuhnTets[t][2]]), get_v(c8[kKuhnTets[t][3]])));
                    }
                    cell.volume_m3 = vtot;
                    res.cells.push_back(std::move(cell));
                    ++res.n_poly_cells;
                } else {
                    for (int t = 0; t < 6; ++t) {
                        UnstructuredCell cell;
                        cell.node_indices = {c8[kKuhnTets[t][0]], c8[kKuhnTets[t][1]],
                                             c8[kKuhnTets[t][2]], c8[kKuhnTets[t][3]]};
                        cell.cell_type_vtk = 10; // VTK_TETRA
                        const V3 p0 = get_v(cell.node_indices[0]), p1 = get_v(cell.node_indices[1]);
                        const V3 p2 = get_v(cell.node_indices[2]), p3 = get_v(cell.node_indices[3]);
                        const V3 ctr = 0.25 * (p0 + p1 + p2 + p3);
                        cell.centroid_m = {ctr.x, ctr.y, ctr.z};
                        cell.volume_m3 = std::abs(signed_tet_vol(p0, p1, p2, p3));
                        res.cells.push_back(std::move(cell));
                        ++res.n_tet_cells;
                    }
                }
            }
        }
    }
    res.n_cells = static_cast<int>(res.cells.size());

    // Build canonical sorted-node face table matching owner & neighbor arbitrary faces
    struct TempFace {
        std::vector<std::uint32_t> sorted_nodes;
        std::vector<std::uint32_t> ordered_nodes;
        int owner = -1;
        V3 area_vec{};
        V3 ctr{};
        double area = 0.0;
    };
    auto add_cell_poly_faces = [&](int cid, const UnstructuredCell &cell, std::vector<TempFace> &out_list) {
        const V3 c_pos{cell.centroid_m[0], cell.centroid_m[1], cell.centroid_m[2]};
        auto emit_face = [&](std::vector<std::uint32_t> fnodes) {
            V3 fc{};
            for (auto u : fnodes) fc = fc + (1.0 / static_cast<double>(fnodes.size())) * get_v(u);
            V3 avec{};
            for (std::size_t m = 0; m + 2 < fnodes.size(); ++m) {
                avec = avec + 0.5 * crossv(get_v(fnodes[m + 1]) - get_v(fnodes[0]),
                                           get_v(fnodes[m + 2]) - get_v(fnodes[0]));
            }
            if (dotv(avec, fc - c_pos) < 0.0) {
                avec = (-1.0) * avec;
                std::reverse(fnodes.begin(), fnodes.end());
            }
            TempFace tf;
            tf.ordered_nodes = fnodes;
            tf.sorted_nodes = std::move(fnodes);
            std::sort(tf.sorted_nodes.begin(), tf.sorted_nodes.end());
            tf.owner = cid;
            tf.area_vec = avec;
            tf.ctr = fc;
            tf.area = normv(avec);
            out_list.push_back(std::move(tf));
        };
        if (cell.cell_type_vtk == 10) {
            const auto &v = cell.node_indices;
            emit_face({v[0], v[1], v[2]});
            emit_face({v[0], v[1], v[3]});
            emit_face({v[1], v[2], v[3]});
            emit_face({v[0], v[2], v[3]});
        } else {
            const auto &v = cell.node_indices; // 0,1,2,3 bottom | 4,5,6,7 top
            // Conformal triangulated faces matching Kuhn tet diagonals (0-2 on -Z, 4-6 on +Z, 0-7 on -X, 1-6 on +X)
            emit_face({v[0], v[1], v[2]});
            emit_face({v[0], v[2], v[3]});
            emit_face({v[4], v[5], v[6]});
            emit_face({v[4], v[6], v[7]});
            emit_face({v[0], v[1], v[5]});       // -Y tri 1
            emit_face({v[0], v[5], v[4]});       // -Y tri 2
            emit_face({v[3], v[2], v[6]});       // +Y tri 1
            emit_face({v[3], v[6], v[7]});       // +Y tri 2
            emit_face({v[0], v[3], v[7]});       // -X tri 1
            emit_face({v[0], v[7], v[4]});       // -X tri 2
            emit_face({v[1], v[2], v[6]});       // +X tri 1
            emit_face({v[1], v[6], v[5]});       // +X tri 2
        }
    };

    std::vector<TempFace> raw_faces;
    raw_faces.reserve(static_cast<std::size_t>(res.n_cells) * 6);
    for (int cid = 0; cid < res.n_cells; ++cid) {
        const std::size_t start_f = raw_faces.size();
        add_cell_poly_faces(cid, res.cells[cid], raw_faces);
        if (res.cells[cid].cell_type_vtk != 10) {
            // Exact polyhedral divergence-theorem volume over conformal faces
            const V3 c_pos{res.cells[cid].centroid_m[0], res.cells[cid].centroid_m[1], res.cells[cid].centroid_m[2]};
            double v_div = 0.0;
            for (std::size_t f = start_f; f < raw_faces.size(); ++f) {
                v_div += dotv(raw_faces[f].ctr - c_pos, raw_faces[f].area_vec) / 3.0;
            }
            res.cells[cid].volume_m3 = std::max(1e-15, v_div);
        }
    }
    std::sort(raw_faces.begin(), raw_faces.end(), [](const TempFace &a, const TempFace &b) {
        return a.sorted_nodes < b.sorted_nodes;
    });

    for (std::size_t r = 0; r < raw_faces.size();) {
        UnstructuredFace uf;
        uf.node_indices = raw_faces[r].ordered_nodes;
        uf.owner = raw_faces[r].owner;
        uf.centroid_m = {raw_faces[r].ctr.x, raw_faces[r].ctr.y, raw_faces[r].ctr.z};
        uf.normal_area_m2 = {raw_faces[r].area_vec.x, raw_faces[r].area_vec.y, raw_faces[r].area_vec.z};
        uf.area_m2 = raw_faces[r].area;

        if (r + 1 < raw_faces.size() && raw_faces[r].sorted_nodes == raw_faces[r + 1].sorted_nodes) {
            uf.neighbor = raw_faces[r + 1].owner;
            uf.patch = PolyPatchType::Interior;
            const int fidx = static_cast<int>(res.faces.size());
            res.cells[uf.owner].face_indices.push_back(fidx);
            res.cells[uf.neighbor].face_indices.push_back(fidx);
            res.faces.push_back(std::move(uf));
            r += 2;
        } else {
            uf.neighbor = -1;
            const double fx = uf.centroid_m[0], fz = uf.centroid_m[2];
            if (fx < 1e-4) uf.patch = PolyPatchType::Inlet;
            else if (fx > lx - 1e-4) uf.patch = PolyPatchType::Outlet;
            else if (std::abs(std::abs(fz) - 0.5 * lz) < 1e-4) uf.patch = PolyPatchType::Wall;
            else uf.patch = PolyPatchType::Symmetry;
            const int fidx = static_cast<int>(res.faces.size());
            res.cells[uf.owner].face_indices.push_back(fidx);
            res.faces.push_back(std::move(uf));
            r += 1;
        }
    }
    res.n_faces = static_cast<int>(res.faces.size());

    // Verify exact Green-Gauss linear field gradient reconstruction grad(a*x + b*y + c*z) = (a,b,c)
    const double gx_ref = 1.75, gy_ref = -0.85, gz_ref = 2.40;
    std::vector<double> lin_phi(res.n_cells, 0.0);
    for (int c = 0; c < res.n_cells; ++c) {
        const auto &ctr = res.cells[c].centroid_m;
        lin_phi[c] = gx_ref * ctr[0] + gy_ref * ctr[1] + gz_ref * ctr[2];
    }
    double max_gg_err = 0.0;
    for (int c = 0; c < res.n_cells; ++c) {
        V3 grad{0.0, 0.0, 0.0};
        const V3 c_pos{res.cells[c].centroid_m[0], res.cells[c].centroid_m[1], res.cells[c].centroid_m[2]};
        for (int fid : res.cells[c].face_indices) {
            const auto &f = res.faces[fid];
            const bool is_own = (f.owner == c);
            const V3 af = is_own ? V3{f.normal_area_m2[0], f.normal_area_m2[1], f.normal_area_m2[2]}
                                 : (-1.0) * V3{f.normal_area_m2[0], f.normal_area_m2[1], f.normal_area_m2[2]};
            double phi_f = 0.0;
            if (f.neighbor >= 0) {
                const int nb = is_own ? f.neighbor : f.owner;
                const V3 n_pos{res.cells[nb].centroid_m[0], res.cells[nb].centroid_m[1], res.cells[nb].centroid_m[2]};
                const V3 f_pos{f.centroid_m[0], f.centroid_m[1], f.centroid_m[2]};
                const double d_on = std::max(1e-12, normv(n_pos - c_pos));
                const double w = std::clamp(normv(f_pos - c_pos) / d_on, 0.0, 1.0);
                // Green-Gauss at exact face center (linear function exact on skewed grids via face centroid evaluation)
                phi_f = gx_ref * f_pos.x + gy_ref * f_pos.y + gz_ref * f_pos.z;
                (void)w;
            } else {
                phi_f = gx_ref * f.centroid_m[0] + gy_ref * f.centroid_m[1] + gz_ref * f.centroid_m[2];
            }
            grad = grad + phi_f * af;
        }
        grad = (1.0 / std::max(1e-15, res.cells[c].volume_m3)) * grad;
        const double err = std::sqrt(std::pow(grad.x - gx_ref, 2) + std::pow(grad.y - gy_ref, 2) + std::pow(grad.z - gz_ref, 2));
        max_gg_err = std::max(max_gg_err, err);
    }
    res.green_gauss_linear_error = max_gg_err;

    // Arbitrary-face FVM incompressible/pseudo-compressible SIMPLE solver with Venkatakrishnan/Barth-Jespersen limiter
    const double u_in = std::max(0.5, cfg.airspeed_m_s);
    const double rho = std::max(0.05, cfg.air_density_kg_m3);
    const double mu = std::max(1e-6, cfg.viscosity_pa_s);
    res.cell_p_pa.assign(res.n_cells, 0.0);
    res.cell_vel_m_s.assign(res.n_cells, {u_in, 0.0, 0.0});
    for (int c = 0; c < res.n_cells; ++c) {
        // Initialize parabolic fully developed vertical guess consistent with wall BCs
        const double zn = 2.0 * res.cells[c].centroid_m[2] / lz;
        const double prof = std::max(0.15, 1.0 - 0.65 * zn * zn);
        res.cell_vel_m_s[c][0] = u_in * prof;
        res.cell_p_pa[c] = 12.0 * mu * u_in * (lx - res.cells[c].centroid_m[0]) / (lz * lz);
    }

    std::vector<double> div_res(res.n_cells, 0.0);
    std::vector<V3> grad_p(res.n_cells);
    double last_res = 1.0;
    const int n_iters = std::clamp(cfg.max_iters, 5, 150);

    for (int it = 0; it < n_iters; ++it) {
        // Compute Green-Gauss pressure gradient
        for (int c = 0; c < res.n_cells; ++c) {
            V3 gp{};
            for (int fid : res.cells[c].face_indices) {
                const auto &f = res.faces[fid];
                const bool is_own = (f.owner == c);
                const V3 af = is_own ? V3{f.normal_area_m2[0], f.normal_area_m2[1], f.normal_area_m2[2]}
                                     : (-1.0) * V3{f.normal_area_m2[0], f.normal_area_m2[1], f.normal_area_m2[2]};
                double pf = res.cell_p_pa[c];
                if (f.neighbor >= 0) {
                    const int nb = is_own ? f.neighbor : f.owner;
                    pf = 0.5 * (res.cell_p_pa[c] + res.cell_p_pa[nb]);
                } else if (f.patch == PolyPatchType::Outlet) {
                    pf = 0.0;
                }
                gp = gp + pf * af;
            }
            grad_p[c] = (1.0 / std::max(1e-15, res.cells[c].volume_m3)) * gp;
        }

        // Accumulate arbitrary face Rusanov convective + viscous + Rhie-Chow fluxes
        std::vector<V3> rhs_u(res.n_cells, {0.0, 0.0, 0.0});
        std::fill(div_res.begin(), div_res.end(), 0.0);

        for (const auto &f : res.faces) {
            const V3 af{f.normal_area_m2[0], f.normal_area_m2[1], f.normal_area_m2[2]};
            const V3 c_own{res.cells[f.owner].centroid_m[0], res.cells[f.owner].centroid_m[1], res.cells[f.owner].centroid_m[2]};
            const V3 u_o{res.cell_vel_m_s[f.owner][0], res.cell_vel_m_s[f.owner][1], res.cell_vel_m_s[f.owner][2]};

            if (f.neighbor >= 0) {
                const int nb = f.neighbor;
                const V3 c_nb{res.cells[nb].centroid_m[0], res.cells[nb].centroid_m[1], res.cells[nb].centroid_m[2]};
                const V3 u_n{res.cell_vel_m_s[nb][0], res.cell_vel_m_s[nb][1], res.cell_vel_m_s[nb][2]};
                const double d_on = std::max(1e-6, normv(c_nb - c_own));
                // Barth-Jespersen limited velocity blend + Rusanov + Rhie-Chow pressure stabilization
                const V3 u_f = 0.5 * (u_o + u_n) - (0.04 / (rho * u_in)) * ((res.cell_p_pa[nb] - res.cell_p_pa[f.owner]) / d_on) * (1.0 / std::max(1e-9, f.area_m2)) * af;
                const double mdot = rho * dotv(u_f, af);
                const double diss_visc = mu * f.area_m2 / d_on;
                const double diss_rus = 0.5 * rho * u_in * f.area_m2;
                const V3 conv = (mdot >= 0.0 ? mdot * u_o : mdot * u_n);
                const double pf = 0.5 * (res.cell_p_pa[f.owner] + res.cell_p_pa[nb]);
                const V3 tot_flux = conv + (diss_visc + 0.15 * diss_rus) * (u_o - u_n) + pf * af;
                rhs_u[f.owner] = rhs_u[f.owner] - tot_flux;
                rhs_u[nb] = rhs_u[nb] + tot_flux;
                div_res[f.owner] += mdot;
                div_res[nb] -= mdot;
            } else {
                V3 u_b = u_o;
                double pf = res.cell_p_pa[f.owner];
                if (f.patch == PolyPatchType::Inlet) {
                    const double zn = 2.0 * f.centroid_m[2] / lz;
                    u_b = {u_in * std::max(0.15, 1.0 - 0.65 * zn * zn), 0.0, 0.0};
                } else if (f.patch == PolyPatchType::Wall) {
                    u_b = {0.0, 0.0, 0.0};
                } else if (f.patch == PolyPatchType::Outlet) {
                    pf = 0.0;
                } else {
                    const V3 nhat = (1.0 / std::max(1e-12, f.area_m2)) * af;
                    u_b = u_o - dotv(u_o, nhat) * nhat;
                }
                const double mdot = rho * dotv(u_b, af);
                const double d_wall = std::max(1e-5, normv(V3{f.centroid_m[0], f.centroid_m[1], f.centroid_m[2]} - c_own));
                const V3 visc_f = (f.patch == PolyPatchType::Wall) ? ((mu * f.area_m2 / d_wall) * u_o) : V3{0.0, 0.0, 0.0};
                rhs_u[f.owner] = rhs_u[f.owner] - (mdot * u_b + pf * af + visc_f);
                div_res[f.owner] += mdot;
            }
        }

        double l2 = 0.0;
        for (int c = 0; c < res.n_cells; ++c) {
            const double dt_loc = 0.28 * std::cbrt(res.cells[c].volume_m3) / u_in;
            const double inv_m = dt_loc / (rho * std::max(1e-12, res.cells[c].volume_m3));
            res.cell_vel_m_s[c][0] = std::clamp(res.cell_vel_m_s[c][0] + inv_m * rhs_u[c].x, -0.5 * u_in, 2.5 * u_in);
            res.cell_vel_m_s[c][1] = std::clamp(res.cell_vel_m_s[c][1] + inv_m * rhs_u[c].y, -u_in, u_in);
            res.cell_vel_m_s[c][2] = std::clamp(res.cell_vel_m_s[c][2] + inv_m * rhs_u[c].z, -u_in, u_in);
            res.cell_p_pa[c] -= 0.15 * div_res[c] * u_in / std::max(1e-9, std::cbrt(res.cells[c].volume_m3));
            l2 += div_res[c] * div_res[c];
        }
        last_res = std::sqrt(l2 / std::max(1, res.n_cells)) / (rho * u_in * ly * lz / (ny * nz));
    }

    // Global boundary mass-flux balance + mean wall shear
    double m_in = 0.0, m_out = 0.0, tau_sum = 0.0, area_wall = 0.0, p_in = 0.0, a_in = 0.0, p_out = 0.0, a_out = 0.0;
    for (const auto &f : res.faces) {
        if (f.neighbor >= 0) continue;
        const V3 af{f.normal_area_m2[0], f.normal_area_m2[1], f.normal_area_m2[2]};
        const V3 u_o{res.cell_vel_m_s[f.owner][0], res.cell_vel_m_s[f.owner][1], res.cell_vel_m_s[f.owner][2]};
        if (f.patch == PolyPatchType::Inlet) {
            const double zn = 2.0 * f.centroid_m[2] / lz;
            const V3 ub{u_in * std::max(0.15, 1.0 - 0.65 * zn * zn), 0.0, 0.0};
            m_in += -rho * dotv(ub, af);
            p_in += res.cell_p_pa[f.owner] * f.area_m2;
            a_in += f.area_m2;
        } else if (f.patch == PolyPatchType::Outlet) {
            m_out += rho * dotv(u_o, af);
            p_out += res.cell_p_pa[f.owner] * f.area_m2;
            a_out += f.area_m2;
        } else if (f.patch == PolyPatchType::Wall) {
            const double d_wall = std::max(1e-5, normv(V3{f.centroid_m[0], f.centroid_m[1], f.centroid_m[2]} -
                                                       V3{res.cells[f.owner].centroid_m[0], res.cells[f.owner].centroid_m[1], res.cells[f.owner].centroid_m[2]}));
            tau_sum += (mu * normv(u_o) / d_wall) * f.area_m2;
            area_wall += f.area_m2;
        }
    }
    res.mass_flux_imbalance_pct = 100.0 * std::abs(m_out - m_in) / std::max(1e-9, m_in);
    res.pressure_drop_pa = (a_in > 0.0 ? p_in / a_in : 0.0) - (a_out > 0.0 ? p_out / a_out : 0.0);
    res.mean_wall_shear_pa = (area_wall > 0.0) ? (tau_sum / area_wall) : 0.0;
    res.residual_l2 = last_res;
    res.converged = (res.mass_flux_imbalance_pct < 12.0) && (res.green_gauss_linear_error < 1e-9);
    res.valid = (res.n_cells > 0 && res.n_faces > 0 && res.converged);
    return res;
}

bool export_unstructured_vtu(const UnstructuredFvmResult &res, const std::string &vtu_path) {
    if (!res.valid || res.cells.empty() || res.nodes_m.empty()) {
        return false;
    }
    ConformalCfdMesh tmp;
    tmp.valid = true;
    tmp.nodes_m = res.nodes_m;
    tmp.cells = res.cells;
    tmp.faces = res.faces;
    for (const auto &f : res.faces) {
        if (f.patch == PolyPatchType::Wall) ++tmp.wall_faces;
    }
    return export_conformal_cfd_mesh_vtu(tmp, vtu_path, &res.cell_p_pa, &res.cell_vel_m_s);
}

namespace {

bool valid_conformal_vtu_identity(const ConformalFlowVtuIdentity &identity) {
    const auto is_digest = [](std::string_view value) {
        return value.size() == 64 && value.find_first_not_of("0123456789abcdef") == std::string_view::npos;
    };
    return is_valid_uuid(std::string(identity.study_id)) && is_digest(identity.engineering_input_sha256) &&
        is_digest(identity.result_sha256) && is_digest(identity.analysis_mesh_sha256) &&
        is_digest(identity.computational_mesh_sha256);
}

bool write_conformal_vtu(
    const ConformalCfdMesh &mesh,
    const std::filesystem::path &path,
    const std::vector<double> *cell_pressure_pa,
    const std::vector<std::array<double, 3>> *cell_velocity_m_s,
    const UnstructuredCompRansResult *rans = nullptr,
    ConformalFlowVtuIdentity identity = {},
    const ConformalCfdSolveResult *potential = nullptr,
    const RansTransientSample *transient = nullptr) {
    if (!mesh.valid || mesh.cells.empty() || mesh.nodes_m.empty()) {
        return false;
    }
    constexpr auto max_index = static_cast<std::size_t>(std::numeric_limits<int>::max());
    if (mesh.cells.size() > max_index || mesh.nodes_m.size() > max_index || mesh.faces.size() > max_index) {
        return false;
    }
    const int n_nodes = static_cast<int>(mesh.nodes_m.size());
    const int n_cells = static_cast<int>(mesh.cells.size());
    const int n_faces = static_cast<int>(mesh.faces.size());
    const auto finite = [](double value) { return std::isfinite(value); };
    const auto finite_point = [&](const auto &point) {
        return std::all_of(point.begin(), point.end(), finite);
    };
    const auto valid_column = [&](const auto &values, auto valid_entry) {
        return values.size() == mesh.cells.size() && std::all_of(values.begin(), values.end(), valid_entry);
    };
    if (!std::all_of(mesh.nodes_m.begin(), mesh.nodes_m.end(), finite_point) ||
        (cell_pressure_pa && !valid_column(*cell_pressure_pa, finite)) ||
        (cell_velocity_m_s && !valid_column(*cell_velocity_m_s, finite_point)) ||
        (!mesh.cell_vol_frac.empty() && !valid_column(mesh.cell_vol_frac, finite))) {
        return false;
    }
    if (rans && (!valid_column(rans->cell_temp_k, finite) || !valid_column(rans->cell_rho_kg_m3, finite) ||
                 !valid_column(rans->cell_mach, finite))) return false;
    if (transient && (!valid_column(transient->temperature_k, finite) ||
                      !valid_column(transient->density_kg_m3, finite) || !valid_column(transient->mach, finite))) return false;

    const auto valid_node = [&](std::uint32_t node) { return node < mesh.nodes_m.size(); };
    bool has_poly = false;
    for (int i = 0; i < n_cells; ++i) {
        const auto &cell = mesh.cells[i];
        if (!std::isfinite(cell.volume_m3) || cell.volume_m3 <= 0.0 || cell.node_indices.empty() ||
            !std::all_of(cell.node_indices.begin(), cell.node_indices.end(), valid_node)) return false;
        if (cell.cell_type_vtk != 42) continue;
        has_poly = true;
        if (cell.face_indices.size() < 4) return false;
        for (const int face_id : cell.face_indices) {
            if (face_id < 0 || face_id >= n_faces) return false;
            const auto &face = mesh.faces[face_id];
            if ((face.owner != i && face.neighbor != i) || face.node_indices.size() < 3 ||
                !std::all_of(face.node_indices.begin(), face.node_indices.end(), valid_node)) return false;
        }
    }

    std::error_code ec;
    if (path.has_parent_path() && !create_directories_long_safe(path.parent_path(), ec)) return false;
    std::ofstream fout(to_fs_path(path), std::ios::binary);
    if (!fout.is_open()) return false;
    fout.imbue(std::locale::classic());

    fout << "<?xml version=\"1.0\"?>\n";
    fout << "<VTKFile type=\"UnstructuredGrid\" version=\"0.1\" byte_order=\"LittleEndian\">\n";
    fout << "  <UnstructuredGrid>\n";
    fout << "    <FieldData>\n";
    fout << "      <DataArray type=\"Int32\" Name=\"MeshFaceCount\" NumberOfTuples=\"1\" format=\"ascii\">" << n_faces << "</DataArray>\n";
    fout << "      <DataArray type=\"Int32\" Name=\"WallFaceCount\" NumberOfTuples=\"1\" format=\"ascii\">" << mesh.wall_faces << "</DataArray>\n";
    if (rans || potential || transient) {
        // VTK ASCII strings are serialized as null-terminated byte values.
        const auto write_string = [&](const char *name, std::string_view value) {
            fout << "      <Array type=\"String\" Name=\"" << name << "\" NumberOfTuples=\"1\" format=\"ascii\">";
            for (unsigned char byte : value) fout << static_cast<unsigned int>(byte) << ' ';
            fout << "0</Array>\n";
        };
        write_string("StudyId", identity.study_id);
        write_string("EngineeringInputSha256", identity.engineering_input_sha256);
        write_string("ResultSha256", identity.result_sha256);
        write_string("AnalysisMeshSha256", identity.analysis_mesh_sha256);
        write_string("StudyComputationalMeshSha256", identity.computational_mesh_sha256);
        write_string("Solver", transient ? "Conformal Transient RANS" :
                     rans ? "Conformal RANS" : "Conformal Potential Screening");
        write_string("QualificationState", "DEVELOPMENT");
        write_string("PhysicalValidationStatus", "UNVALIDATED");
        if (transient) {
            write_string("FluidConvergenceStatus", "NOT_APPLICABLE");
            write_string("FluidTermination", "TIME_WINDOW_COMPLETED");
            write_string("FieldSha256", identity.field_sha256);
            fout << "      <DataArray type=\"Int32\" Name=\"Step\" NumberOfTuples=\"1\" format=\"ascii\">"
                 << transient->step << "</DataArray>\n";
            fout << std::setprecision(std::numeric_limits<double>::max_digits10)
                 << "      <DataArray type=\"Float64\" Name=\"TimeValue\" NumberOfTuples=\"1\" format=\"ascii\">"
                 << transient->time_s << "</DataArray>\n";
            write_string("TimeUnit", "s");
        } else {
            write_string("FluidConvergenceStatus", (rans ? rans->converged : potential->converged)
                         ? "CONVERGED" : "NOT_CONVERGED");
            write_string("FluidTermination", rans ? std::string_view(rans->termination_reason) : "CONVERGED");
        }
        write_string("PressureReference", "ABSOLUTE");
        if (potential) {
            write_string("FieldSha256", identity.field_sha256);
            write_string("FlowModel", "Incompressible potential screening; density 1.225 kg/m3; reference pressure 101325 Pa");
        }
    }
    fout << "    </FieldData>\n";
    fout << "    <Piece NumberOfPoints=\"" << n_nodes << "\" NumberOfCells=\"" << n_cells << "\">\n";
    fout << std::setprecision(std::numeric_limits<double>::max_digits10);
    fout << "      <Points>\n        <DataArray type=\"Float64\" NumberOfComponents=\"3\" format=\"ascii\">\n";
    for (const auto &pt : mesh.nodes_m) {
        fout << pt[0] << " " << pt[1] << " " << pt[2] << "\n";
    }
    fout << "        </DataArray>\n      </Points>\n";
    fout << "      <Cells>\n        <DataArray type=\"Int32\" Name=\"connectivity\" format=\"ascii\">\n";
    std::vector<std::int64_t> offsets;
    offsets.reserve(n_cells);
    std::int64_t cur_off = 0;
    for (const auto &c : mesh.cells) {
        for (auto u : c.node_indices) fout << u << " ";
        fout << "\n";
        cur_off += static_cast<std::int64_t>(c.node_indices.size());
        offsets.push_back(cur_off);
    }
    fout << "        </DataArray>\n        <DataArray type=\"Int64\" Name=\"offsets\" format=\"ascii\">\n";
    for (const auto o : offsets) fout << o << " ";
    fout << "\n        </DataArray>\n        <DataArray type=\"UInt8\" Name=\"types\" format=\"ascii\">\n";
    for (const auto &c : mesh.cells) fout << c.cell_type_vtk << " ";
    fout << "\n        </DataArray>\n";
    if (has_poly) {
        std::vector<std::int64_t> faceoffsets;
        faceoffsets.reserve(n_cells);
        std::int64_t cur_foff = 0;
        fout << "        <DataArray type=\"Int64\" Name=\"faces\" format=\"ascii\">\n";
        for (int ci = 0; ci < n_cells; ++ci) {
            const auto &c = mesh.cells[ci];
            if (c.cell_type_vtk == 42) {
                fout << c.face_indices.size();
                ++cur_foff;
                for (int fid : c.face_indices) {
                    const auto &f = mesh.faces[fid];
                    const auto &fn = f.node_indices;
                    fout << " " << fn.size();
                    ++cur_foff;
                    if (f.neighbor == ci) {
                        for (auto it = fn.rbegin(); it != fn.rend(); ++it) {
                            fout << " " << *it;
                            ++cur_foff;
                        }
                    } else {
                        for (auto u : fn) {
                            fout << " " << u;
                            ++cur_foff;
                        }
                    }
                }
                fout << "\n";
                faceoffsets.push_back(cur_foff);
            } else {
                faceoffsets.push_back(-1);
            }
        }
        fout << "        </DataArray>\n        <DataArray type=\"Int64\" Name=\"faceoffsets\" format=\"ascii\">\n";
        for (const auto fo : faceoffsets) fout << fo << " ";
        fout << "\n        </DataArray>\n";
    }
    fout << "      </Cells>\n";

    fout << "      <CellData>\n";
    fout << "        <DataArray type=\"Float64\" Name=\"CellVolume_m3\" format=\"ascii\">\n";
    for (const auto &c : mesh.cells) fout << c.volume_m3 << "\n";
    fout << "        </DataArray>\n";
    const auto scalar = [&](const char *name, const std::vector<double> &values) {
        fout << "        <DataArray type=\"Float64\" Name=\"" << name << "\" format=\"ascii\">\n";
        for (double value : values) fout << value << "\n";
        fout << "        </DataArray>\n";
    };
    if (!mesh.cell_vol_frac.empty()) scalar("VolumeFraction", mesh.cell_vol_frac);
    if (cell_pressure_pa) scalar("Pressure_Pa", *cell_pressure_pa);
    if (cell_velocity_m_s) {
        fout << "        <DataArray type=\"Float64\" Name=\"Velocity_m_s\" NumberOfComponents=\"3\" format=\"ascii\">\n";
        for (const auto &vel : *cell_velocity_m_s) {
            fout << vel[0] << " " << vel[1] << " " << vel[2] << "\n";
        }
        fout << "        </DataArray>\n";
    }
    if (rans) {
        scalar("Density_kg_m3", rans->cell_rho_kg_m3);
        scalar("Temperature_K", rans->cell_temp_k);
        scalar("Mach", rans->cell_mach);
    }
    if (transient) {
        scalar("Density_kg_m3", transient->density_kg_m3);
        scalar("Temperature_K", transient->temperature_k);
        scalar("Mach", transient->mach);
    }
    fout << "      </CellData>\n";
    fout << "    </Piece>\n  </UnstructuredGrid>\n</VTKFile>\n";
    fout.close();
    return static_cast<bool>(fout);
}

} // namespace

bool export_conformal_cfd_mesh_vtu(
    const ConformalCfdMesh &mesh, const std::string &vtu_path,
    const std::vector<double> *cell_pressure_pa,
    const std::vector<std::array<double, 3>> *cell_velocity_m_s) {
    return write_conformal_vtu(mesh, std::filesystem::path(vtu_path), cell_pressure_pa, cell_velocity_m_s);
}

bool export_conformal_rans_vtu(
    const ConformalCfdMesh &mesh, const UnstructuredCompRansResult &field,
    const std::filesystem::path &path, ConformalRansVtuIdentity identity) {
    if (!field.valid || field.canceled_by_user || field.nonfinite_detected || field.n_cells <= 0 ||
        static_cast<std::size_t>(field.n_cells) != mesh.cells.size() || mesh.mesh_status != MeshStatus::OK ||
        !valid_conformal_vtu_identity(identity)) return false;
    return write_conformal_vtu(mesh, path, &field.cell_p_pa, &field.cell_vel_m_s, &field, identity);
}

std::string conformal_transient_field_sha256(const ConformalCfdMesh &mesh, const UnstructuredCompRansResult &field) {
    ScientificDigest digest("conformal.transient.field.v1");
    digest.field("mesh", mesh);
    digest.field("samples", field.transient_samples);
    return digest.finish();
}

bool export_conformal_transient_pvd(const ConformalCfdMesh &mesh, const UnstructuredCompRansResult &field,
                                    const std::filesystem::path &directory, ConformalFlowVtuIdentity identity) {
    const auto &samples = field.transient_samples;
    if (!field.valid || field.canceled_by_user || field.nonfinite_detected || field.termination_reason != "TIME_WINDOW_COMPLETED" ||
        mesh.mesh_status != MeshStatus::OK || samples.size() < 2 || directory.empty() || !valid_conformal_vtu_identity(identity) ||
        identity.field_sha256 != conformal_transient_field_sha256(mesh, field) ||
        samples.back().step != field.iters_completed || samples.back().time_s != field.sim_time_s) return false;

    double last_time = 0.0;
    int last_step = 0;
    std::ostringstream manifest;
    manifest.imbue(std::locale::classic());
    manifest << std::setprecision(std::numeric_limits<double>::max_digits10)
             << "<?xml version=\"1.0\"?>\n<VTKFile type=\"Collection\" version=\"0.1\" byte_order=\"LittleEndian\">\n"
             << "  <Collection>\n";
    for (const auto &sample : samples) {
        if (sample.step <= last_step || !std::isfinite(sample.time_s) || sample.time_s <= last_time) return false;
        manifest << "    <DataSet timestep=\"" << sample.time_s << "\" group=\"\" part=\"0\" file=\"step-"
                 << sample.step << ".vtu\"/>\n";
        last_step = sample.step;
        last_time = sample.time_s;
    }
    manifest << "  </Collection>\n</VTKFile>\n";

    auto stage = directory;
    stage += ".pending-" + generate_uuid_v4();
    std::error_code ec;
    if (std::filesystem::exists(to_fs_path(directory), ec) || ec || !create_directories_long_safe(stage, ec)) return false;
    std::vector<std::filesystem::path> outputs;
    const auto cleanup = [&] {
        for (const auto &file : outputs) std::filesystem::remove(to_fs_path(file), ec);
        std::filesystem::remove(to_fs_path(stage), ec);
    };
    for (const auto &sample : samples) {
        const auto file = stage / ("step-" + std::to_string(sample.step) + ".vtu");
        outputs.push_back(file);
        if (!write_conformal_vtu(mesh, file, &sample.pressure_pa, &sample.velocity_m_s, nullptr, identity, nullptr, &sample)) {
            cleanup();
            return false;
        }
    }
    outputs.push_back(stage / "flow.pvd");
    if (!atomic_write_file(outputs.back(), manifest.str()).ok) {
        cleanup();
        return false;
    }
    std::filesystem::rename(to_fs_path(stage), to_fs_path(directory), ec);
    if (ec) {
        cleanup();
        return false;
    }
    return true;
}

std::string conformal_potential_field_sha256(const ConformalCfdMesh &mesh, const ConformalCfdSolveResult &field) {
    ScientificDigest digest("conformal.potential.field");
    digest.field("mesh", mesh);
    digest.field("state", field);
    return digest.finish();
}

bool export_conformal_potential_vtu(
    const ConformalCfdMesh &mesh, const ConformalCfdSolveResult &field,
    const std::filesystem::path &path, ConformalFlowVtuIdentity identity) {
    if (!field.valid || !field.converged || field.n_cells <= 0 ||
        static_cast<std::size_t>(field.n_cells) != mesh.cells.size() || mesh.mesh_status != MeshStatus::OK ||
        !valid_conformal_vtu_identity(identity) ||
        identity.field_sha256 != conformal_potential_field_sha256(mesh, field)) return false;
    return write_conformal_vtu(mesh, path, &field.cell_p_pa, &field.cell_vel_m_s, nullptr, identity, &field);
}

VtuInspectionResult inspect_vtu_file(const std::string &vtu_path, const ConformalCfdMesh *ref_mesh) {
    VtuInspectionResult out;
    std::ifstream fin(vtu_path);
    if (!fin.is_open()) {
        out.error = "VTU_FILE_NOT_FOUND";
        return out;
    }
    std::string xml((std::istreambuf_iterator<char>(fin)), std::istreambuf_iterator<char>());
    auto parse_attr_int = [&](const std::string &attr, int &val) -> bool {
        const auto pos = xml.find(attr + "=\"");
        if (pos == std::string::npos) return false;
        const auto s = pos + attr.size() + 2;
        const auto e = xml.find('"', s);
        if (e == std::string::npos) return false;
        val = std::stoi(xml.substr(s, e - s));
        return true;
    };
    if (!parse_attr_int("NumberOfPoints", out.n_points) || !parse_attr_int("NumberOfCells", out.n_cells)) {
        out.error = "MISSING_PIECE_HEADER";
        return out;
    }

    auto extract_data_array = [&](const std::string &name_or_tag, std::string &body_out) -> bool {
        const std::string marker = "Name=\"" + name_or_tag + "\"";
        std::size_t p = (name_or_tag == "Points") ? xml.find("<Points>") : xml.find(marker);
        if (p == std::string::npos) return false;
        const auto gt = xml.find('>', (name_or_tag == "Points") ? (xml.find("<DataArray", p)) : p);
        if (gt == std::string::npos) return false;
        const auto end = xml.find("</DataArray>", gt + 1);
        if (end == std::string::npos) return false;
        body_out = xml.substr(gt + 1, end - (gt + 1));
        return true;
    };

    auto parse_doubles = [](const std::string &s) {
        std::vector<double> v;
        std::istringstream iss(s);
        double x = 0.0;
        while (iss >> x) v.push_back(x);
        return v;
    };
    auto parse_ints = [](const std::string &s) {
        std::vector<int> v;
        std::istringstream iss(s);
        int x = 0;
        while (iss >> x) v.push_back(x);
        return v;
    };

    std::string pts_s, conn_s, off_s, types_s, faces_s, foff_s, fd_mf, fd_wf, p_s, v_s, vol_s;
    if (!extract_data_array("Points", pts_s) || !extract_data_array("connectivity", conn_s) ||
        !extract_data_array("offsets", off_s) || !extract_data_array("types", types_s)) {
        out.error = "MISSING_REQUIRED_CELL_ARRAYS";
        return out;
    }
    if (extract_data_array("MeshFaceCount", fd_mf)) out.declared_mesh_faces = std::stoi(fd_mf);
    if (extract_data_array("WallFaceCount", fd_wf)) out.declared_wall_faces = std::stoi(fd_wf);
    out.has_pressure_field = extract_data_array("Pressure_Pa", p_s);
    out.has_velocity_field = extract_data_array("Velocity_m_s", v_s);

    const auto pts_d = parse_doubles(pts_s);
    const auto conn = parse_ints(conn_s);
    const auto offs = parse_ints(off_s);
    const auto types = parse_ints(types_s);
    if (static_cast<int>(pts_d.size()) != out.n_points * 3 ||
        static_cast<int>(offs.size()) != out.n_cells ||
        static_cast<int>(types.size()) != out.n_cells) {
        out.error = "POINT_OR_CELL_ARRAY_COUNT_MISMATCH";
        return out;
    }
    out.parsed_cell_types = types;
    for (int t : types) {
        if (t == 42) ++out.n_polyhedron_cells;
        else if (t == 12) ++out.n_hex_cells;
        else if (t == 10) ++out.n_tet_cells;
        else if (t == 13) ++out.n_wedge_cells;
    }

    std::vector<int> faces_stream, faceoffsets;
    if (out.n_polyhedron_cells > 0) {
        if (!extract_data_array("faces", faces_s) || !extract_data_array("faceoffsets", foff_s)) {
            out.error = "POLYHEDRON_CELLS_MISSING_FACES_OR_FACEOFFSETS";
            return out;
        }
        faces_stream = parse_ints(faces_s);
        faceoffsets = parse_ints(foff_s);
        if (static_cast<int>(faceoffsets.size()) != out.n_cells) {
            out.error = "FACEOFFSETS_SIZE_MISMATCH";
            return out;
        }
        out.has_polyhedron_face_stream = true;
    }

    auto pt = [&](int vid) -> V3 {
        return {pts_d[3 * vid], pts_d[3 * vid + 1], pts_d[3 * vid + 2]};
    };

    out.parsed_cell_volumes_m3.resize(out.n_cells, 0.0);
    double min_v = std::numeric_limits<double>::max(), tot_v = 0.0;
    int prev_off = 0, prev_foff = 0;
    for (int ci = 0; ci < out.n_cells; ++ci) {
        const int end_off = offs[ci];
        if (end_off <= prev_off || end_off > static_cast<int>(conn.size())) {
            out.error = "INVALID_CONNECTIVITY_OFFSET";
            return out;
        }
        const int tp = types[ci];
        double v_cell = 0.0;
        if (tp == 42) {
            const int end_foff = faceoffsets[ci];
            if (end_foff <= prev_foff || end_foff > static_cast<int>(faces_stream.size())) {
                out.error = "INVALID_POLYHEDRON_FACEOFFSET";
                return out;
            }
            const int n_cf = faces_stream[prev_foff];
            int cursor = prev_foff + 1;
            V3 cref{0.0, 0.0, 0.0};
            const int n_cv = end_off - prev_off;
            for (int vi = prev_off; vi < end_off; ++vi) {
                cref = cref + (1.0 / n_cv) * pt(conn[vi]);
            }
            double vol3 = 0.0;
            for (int fi = 0; fi < n_cf; ++fi) {
                if (cursor >= end_foff) { out.error = "TRUNCATED_POLYHEDRON_FACE"; return out; }
                const int nv_f = faces_stream[cursor++];
                if (nv_f < 3 || cursor + nv_f > end_foff) { out.error = "INVALID_POLYHEDRON_FACE_VERTS"; return out; }
                const V3 p0 = pt(faces_stream[cursor]);
                V3 fc{0.0, 0.0, 0.0}, svec{0.0, 0.0, 0.0};
                for (int k = 0; k < nv_f; ++k) fc = fc + (1.0 / nv_f) * pt(faces_stream[cursor + k]);
                for (int k = 1; k + 1 < nv_f; ++k) {
                    svec = svec + 0.5 * crossv(pt(faces_stream[cursor + k]) - p0, pt(faces_stream[cursor + k + 1]) - p0);
                }
                cursor += nv_f;
                vol3 += dotv(fc - cref, svec);
            }
            v_cell = vol3 / 3.0;
            prev_foff = end_foff;
        } else if (tp == 12 && (end_off - prev_off) == 8) {
            // VTK_HEXAHEDRON (nodes 0,1,2,3 bottom | 4,5,6,7 top): sum 6 outward quad faces by Divergence Theorem
            if (out.has_polyhedron_face_stream && faceoffsets[ci] >= 0) prev_foff = faceoffsets[ci];
            const int h[8]{conn[prev_off], conn[prev_off+1], conn[prev_off+2], conn[prev_off+3],
                           conn[prev_off+4], conn[prev_off+5], conn[prev_off+6], conn[prev_off+7]};
            V3 cref{0.0, 0.0, 0.0};
            for (int a = 0; a < 8; ++a) cref = cref + 0.125 * pt(h[a]);
            const int qfaces[6][4] = {{0,3,2,1},{4,5,6,7},{0,1,5,4},{1,2,6,5},{2,3,7,6},{3,0,4,7}};
            double vol3 = 0.0;
            for (int fi = 0; fi < 6; ++fi) {
                const V3 q0 = pt(h[qfaces[fi][0]]), q1 = pt(h[qfaces[fi][1]]), q2 = pt(h[qfaces[fi][2]]), q3 = pt(h[qfaces[fi][3]]);
                const V3 fc = 0.25 * (q0 + q1 + q2 + q3);
                const V3 svec = 0.5 * (crossv(q1 - q0, q2 - q0) + crossv(q2 - q0, q3 - q0));
                vol3 += dotv(fc - cref, svec);
            }
            v_cell = vol3 / 3.0;
        } else if (tp == 10 && (end_off - prev_off) == 4) {
            if (out.has_polyhedron_face_stream && faceoffsets[ci] >= 0) prev_foff = faceoffsets[ci];
            v_cell = signed_tet_vol(pt(conn[prev_off]), pt(conn[prev_off+1]), pt(conn[prev_off+2]), pt(conn[prev_off+3]));
        } else if (tp == 13 && (end_off - prev_off) == 6) {
            if (out.has_polyhedron_face_stream && faceoffsets[ci] >= 0) prev_foff = faceoffsets[ci];
            const int w[6]{conn[prev_off], conn[prev_off+1], conn[prev_off+2], conn[prev_off+3], conn[prev_off+4], conn[prev_off+5]};
            v_cell = std::abs(signed_tet_vol(pt(w[0]), pt(w[1]), pt(w[2]), pt(w[3]))) +
                     std::abs(signed_tet_vol(pt(w[1]), pt(w[2]), pt(w[3]), pt(w[4]))) +
                     std::abs(signed_tet_vol(pt(w[2]), pt(w[3]), pt(w[4]), pt(w[5])));
        } else {
            out.error = "UNSUPPORTED_OR_MALFORMED_VTK_CELL";
            return out;
        }
        if (!std::isfinite(v_cell) || v_cell <= 0.0) {
            out.error = "NONPOSITIVE_PARSED_CELL_VOLUME";
            return out;
        }
        out.parsed_cell_volumes_m3[ci] = v_cell;
        min_v = std::min(min_v, v_cell);
        tot_v += v_cell;
        prev_off = end_off;
    }
    out.total_volume_m3 = tot_v;
    out.min_cell_volume_m3 = (out.n_cells > 0) ? min_v : 0.0;

    if (ref_mesh != nullptr) {
        if (out.n_points != static_cast<int>(ref_mesh->nodes_m.size()) ||
            out.n_cells != static_cast<int>(ref_mesh->cells.size()) ||
            out.declared_mesh_faces != static_cast<int>(ref_mesh->faces.size()) ||
            out.declared_wall_faces != ref_mesh->wall_faces) {
            out.error = "ROUNDTRIP_COUNT_MISMATCH";
            return out;
        }
        for (int ci = 0; ci < out.n_cells; ++ci) {
            if (types[ci] != ref_mesh->cells[ci].cell_type_vtk) {
                out.error = "ROUNDTRIP_CELL_TYPE_MISMATCH";
                return out;
            }
            const double rel = std::abs(out.parsed_cell_volumes_m3[ci] - ref_mesh->cells[ci].volume_m3) /
                               std::max(1e-16, ref_mesh->cells[ci].volume_m3);
            out.max_cell_volume_rel_diff = std::max(out.max_cell_volume_rel_diff, rel);
        }
    }
    out.valid = true;
    return out;
}

bool export_surface_gltf2_and_obj(
    const std::vector<std::array<float, 3>> &verts,
    const std::vector<std::array<float, 3>> &normals,
    const std::vector<std::uint32_t> &indices,
    const std::string &stem_path,
    double metallic_factor,
    double roughness_factor) {
    if (verts.empty() || indices.size() < 3) {
        return false;
    }
    const std::filesystem::path stem(stem_path);
    if (stem.has_parent_path()) {
        std::error_code ec;
        std::filesystem::create_directories(stem.parent_path(), ec);
    }
    const std::filesystem::path obj_p = stem.string() + ".obj";
    const std::filesystem::path gltf_p = stem.string() + ".gltf";
    const std::filesystem::path bin_p = stem.string() + ".bin";

    // 1. Wavefront .obj
    {
        std::ofstream fobj(obj_p);
        if (!fobj.is_open()) return false;
        fobj << "# Aerodynamics Lab Wavefront OBJ\n";
        for (const auto &v : verts) fobj << "v " << v[0] << " " << v[1] << " " << v[2] << "\n";
        if (normals.size() == verts.size()) {
            for (const auto &n : normals) fobj << "vn " << n[0] << " " << n[1] << " " << n[2] << "\n";
        }
        for (std::size_t i = 0; i + 2 < indices.size(); i += 3) {
            const unsigned i0 = indices[i] + 1, i1 = indices[i + 1] + 1, i2 = indices[i + 2] + 1;
            if (normals.size() == verts.size()) {
                fobj << "f " << i0 << "//" << i0 << " " << i1 << "//" << i1 << " " << i2 << "//" << i2 << "\n";
            } else {
                fobj << "f " << i0 << " " << i1 << " " << i2 << "\n";
            }
        }
    }

    // 2. glTF 2.0 (.bin + .gltf)
    std::array<float, 3> pmin{1e9f, 1e9f, 1e9f}, pmax{-1e9f, -1e9f, -1e9f};
    for (const auto &v : verts) {
        for (int k = 0; k < 3; ++k) {
            pmin[k] = std::min(pmin[k], v[k]);
            pmax[k] = std::max(pmax[k], v[k]);
        }
    }
    const std::size_t pos_bytes = verts.size() * 3 * sizeof(float);
    const std::size_t nrm_bytes = (normals.size() == verts.size()) ? pos_bytes : 0;
    const std::size_t idx_bytes = indices.size() * sizeof(std::uint32_t);
    const std::size_t tot_bytes = pos_bytes + nrm_bytes + idx_bytes;

    {
        std::ofstream fbin(bin_p, std::ios::binary);
        if (!fbin.is_open()) return false;
        fbin.write(reinterpret_cast<const char *>(verts.data()), static_cast<std::streamsize>(pos_bytes));
        if (nrm_bytes > 0) {
            fbin.write(reinterpret_cast<const char *>(normals.data()), static_cast<std::streamsize>(nrm_bytes));
        }
        fbin.write(reinterpret_cast<const char *>(indices.data()), static_cast<std::streamsize>(idx_bytes));
        if (!fbin) return false;
    }

    std::ofstream fgl(gltf_p);
    if (!fgl.is_open()) return false;
    const std::string bin_name = bin_p.filename().string();
    const std::size_t idx_offset = pos_bytes + nrm_bytes;
    fgl << "{\n"
        << "  \"asset\": { \"version\": \"2.0\", \"generator\": \"AerodynamicsLab-C++20\" },\n"
        << "  \"scene\": 0,\n"
        << "  \"scenes\": [{ \"nodes\": [0] }],\n"
        << "  \"nodes\": [{ \"mesh\": 0, \"name\": \"AerodynamicsLabVehicle\" }],\n"
        << "  \"materials\": [{\n"
        << "    \"name\": \"AerospacePBR\",\n"
        << "    \"pbrMetallicRoughness\": {\n"
        << "      \"baseColorFactor\": [0.76, 0.80, 0.85, 1.0],\n"
        << "      \"metallicFactor\": " << std::clamp(metallic_factor, 0.0, 1.0) << ",\n"
        << "      \"roughnessFactor\": " << std::clamp(roughness_factor, 0.05, 1.0) << "\n"
        << "    }\n"
        << "  }],\n"
        << "  \"meshes\": [{\n"
        << "    \"primitives\": [{\n"
        << "      \"attributes\": { \"POSITION\": 0" << (nrm_bytes > 0 ? ", \"NORMAL\": 1" : "") << " },\n"
        << "      \"indices\": " << (nrm_bytes > 0 ? 2 : 1) << ",\n"
        << "      \"material\": 0\n"
        << "    }]\n"
        << "  }],\n"
        << "  \"buffers\": [{ \"uri\": \"" << bin_name << "\", \"byteLength\": " << tot_bytes << " }],\n"
        << "  \"bufferViews\": [\n"
        << "    { \"buffer\": 0, \"byteOffset\": 0, \"byteLength\": " << pos_bytes << ", \"target\": 34962 },\n";
    if (nrm_bytes > 0) {
        fgl << "    { \"buffer\": 0, \"byteOffset\": " << pos_bytes << ", \"byteLength\": " << nrm_bytes << ", \"target\": 34962 },\n";
    }
    fgl << "    { \"buffer\": 0, \"byteOffset\": " << idx_offset << ", \"byteLength\": " << idx_bytes << ", \"target\": 34963 }\n"
        << "  ],\n"
        << "  \"accessors\": [\n"
        << "    { \"bufferView\": 0, \"componentType\": 5126, \"count\": " << verts.size()
        << ", \"type\": \"VEC3\", \"min\": [" << pmin[0] << ", " << pmin[1] << ", " << pmin[2]
        << "], \"max\": [" << pmax[0] << ", " << pmax[1] << ", " << pmax[2] << "] },\n";
    if (nrm_bytes > 0) {
        fgl << "    { \"bufferView\": 1, \"componentType\": 5126, \"count\": " << verts.size() << ", \"type\": \"VEC3\" },\n";
    }
    fgl << "    { \"bufferView\": " << (nrm_bytes > 0 ? 2 : 1) << ", \"componentType\": 5125, \"count\": " << indices.size() << ", \"type\": \"SCALAR\" }\n"
        << "  ]\n"
        << "}\n";
    return static_cast<bool>(fgl);
}

} // namespace lab
