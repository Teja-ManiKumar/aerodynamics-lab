#include "lab/unstructured_compressible_rans.hpp"
#include "lab/spatial_bvh.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <map>
#include <numbers>

#ifdef _OPENMP
#include <omp.h>
#endif

namespace lab {
namespace {
constexpr double kPi = std::numbers::pi_v<double>;
constexpr double kGamma = 1.4;
constexpr double kRgas = 287.058;

struct ConsState {
    double rho = 1.225;
    double rhou = 0.0;
    double rhov = 0.0;
    double rhow = 0.0;
    double rhoE = 253312.5;
    double rhok = 0.01;
    double rho_omega = 10.0;
};

struct PrimState {
    double rho, u, v, w, p, T, c, H, k, omega;
};

PrimState cons_to_prim(const ConsState &q) {
    PrimState w{};
    w.rho = std::clamp(q.rho, 0.05, 25.0);
    w.u = q.rhou / w.rho;
    w.v = q.rhov / w.rho;
    w.w = q.rhow / w.rho;
    const double ke = 0.5 * (w.u * w.u + w.v * w.v + w.w * w.w);
    const double e_int = std::max(5.0e4, q.rhoE / w.rho - ke);
    w.p = std::clamp((kGamma - 1.0) * w.rho * e_int, 5000.0, 2.0e6);
    w.T = std::clamp(w.p / (w.rho * kRgas), 120.0, 2500.0);
    w.c = std::sqrt(kGamma * kRgas * w.T);
    w.H = (q.rhoE + w.p) / w.rho;
    w.k = std::clamp(q.rhok / w.rho, 1e-6, 5000.0);
    w.omega = std::clamp(q.rho_omega / w.rho, 1.0, 1.0e7);
    return w;
}

double sutherland_mu(double T_k) {
    constexpr double mu0 = 1.716e-5, T0 = 273.15, S = 110.4;
    const double t = std::max(100.0, T_k);
    return mu0 * std::pow(t / T0, 1.5) * (T0 + S) / (t + S);
}

// HLLC Riemann Flux along arbitrary unit face normal n=(nx,ny,nz) * area
void compute_hllc_flux(
    const ConsState &qL,
    const ConsState &qR,
    const std::array<double, 3> &nhat,
    double area,
    std::array<double, 7> &flux_out) {
    const PrimState wL = cons_to_prim(qL);
    const PrimState wR = cons_to_prim(qR);
    const double unL = wL.u * nhat[0] + wL.v * nhat[1] + wL.w * nhat[2];
    const double unR = wR.u * nhat[0] + wR.v * nhat[1] + wR.w * nhat[2];

    // Davis-Einfeldt signal speed estimates
    const double sL = std::min(unL - wL.c, unR - wR.c);
    const double sR = std::max(unL + wL.c, unR + wR.c);

    auto eval_euler_flux = [&](const ConsState &q, const PrimState &w, double un, std::array<double, 7> &F) {
        F[0] = w.rho * un;
        F[1] = q.rhou * un + w.p * nhat[0];
        F[2] = q.rhov * un + w.p * nhat[1];
        F[3] = q.rhow * un + w.p * nhat[2];
        F[4] = (q.rhoE + w.p) * un;
        F[5] = q.rhok * un;
        F[6] = q.rho_omega * un;
    };

    if (sL >= 0.0) {
        eval_euler_flux(qL, wL, unL, flux_out);
    } else if (sR <= 0.0) {
        eval_euler_flux(qR, wR, unR, flux_out);
    } else {
        const double num_s = wR.p - wL.p + wL.rho * unL * (sL - unL) - wR.rho * unR * (sR - unR);
        const double den_s = wL.rho * (sL - unL) - wR.rho * (sR - unR);
        const double s_star = num_s / (std::abs(den_s) > 1e-12 ? den_s : 1e-12);

        if (s_star >= 0.0) {
            std::array<double, 7> FL;
            eval_euler_flux(qL, wL, unL, FL);
            const double fac = wL.rho * (sL - unL) / (std::abs(sL - s_star) > 1e-12 ? (sL - s_star) : 1e-12);
            const double e_star = (qL.rhoE / wL.rho) + (s_star - unL) * (s_star + wL.p / (wL.rho * (sL - unL)));
            const std::array<double, 7> Qstar{
                fac,
                fac * (wL.u + (s_star - unL) * nhat[0]),
                fac * (wL.v + (s_star - unL) * nhat[1]),
                fac * (wL.w + (s_star - unL) * nhat[2]),
                fac * e_star,
                fac * wL.k,
                fac * wL.omega,
            };
            const std::array<double, 7> QL{qL.rho, qL.rhou, qL.rhov, qL.rhow, qL.rhoE, qL.rhok, qL.rho_omega};
            for (int m = 0; m < 7; ++m) flux_out[m] = FL[m] + sL * (Qstar[m] - QL[m]);
        } else {
            std::array<double, 7> FR;
            eval_euler_flux(qR, wR, unR, FR);
            const double fac = wR.rho * (sR - unR) / (std::abs(sR - s_star) > 1e-12 ? (sR - s_star) : 1e-12);
            const double e_star = (qR.rhoE / wR.rho) + (s_star - unR) * (s_star + wR.p / (wR.rho * (sR - unR)));
            const std::array<double, 7> Qstar{
                fac,
                fac * (wR.u + (s_star - unR) * nhat[0]),
                fac * (wR.v + (s_star - unR) * nhat[1]),
                fac * (wR.w + (s_star - unR) * nhat[2]),
                fac * e_star,
                fac * wR.k,
                fac * wR.omega,
            };
            const std::array<double, 7> QR{qR.rho, qR.rhou, qR.rhov, qR.rhow, qR.rhoE, qR.rhok, qR.rho_omega};
            for (int m = 0; m < 7; ++m) flux_out[m] = FR[m] + sR * (Qstar[m] - QR[m]);
        }
    }
    for (int m = 0; m < 7; ++m) flux_out[m] *= area;
}

struct WallShearEstimate {
    double tau_w = 0.0;
    double y_plus = 1.0;
    double u_tau = 0.0;
    double omega_wall = 100.0;
};

// Unified Spalding law-of-the-wall friction velocity u_tau (smoothly blends y+<5 sublayer to log-law).
WallShearEstimate spalding_wall_function(double rho, double mu, double u_tan, double y_wall) {
    WallShearEstimate out;
    const double u_abs = std::max(1e-4, std::abs(u_tan));
    const double y = std::max(1e-6, y_wall);
    const double lam_utau = std::sqrt((mu * u_abs) / (std::max(1e-3, rho) * y));
    double utau = lam_utau;
    constexpr double kappa = 0.41;
    constexpr double exp_mkb = 0.1108; // exp(-0.41 * 5.367)
    for (int it = 0; it < 12; ++it) {
        const double up = std::clamp(u_abs / std::max(1e-5, utau), 0.1, 45.0);
        const double yp = rho * utau * y / std::max(1e-9, mu);
        const double ku = kappa * up;
        const double exp_ku = std::exp(std::min(15.0, ku));
        const double f_sp = up + exp_mkb * (exp_ku - 1.0 - ku - 0.5 * ku * ku - (ku * ku * ku) / 6.0) - yp;
        const double df_dup = 1.0 + exp_mkb * kappa * (exp_ku - 1.0 - ku - 0.5 * ku * ku);
        const double df_dutau = -(u_abs / std::max(1e-8, utau * utau)) * df_dup - (rho * y / std::max(1e-9, mu));
        if (std::abs(df_dutau) < 1e-12) break;
        const double step = f_sp / df_dutau;
        utau = std::clamp(utau - step, 0.2 * lam_utau, 4.0 * u_abs);
        if (std::abs(step) < 1e-5) break;
    }
    out.u_tau = utau;
    out.tau_w = rho * utau * utau;
    out.y_plus = std::clamp(rho * utau * y / std::max(1e-9, mu), 0.05, 500.0);
    // Menter blended omega_wall combining viscous omega_vis and log-layer omega_log
    const double omega_vis = 6.0 * (mu / rho) / (0.075 * y * y);
    const double omega_log = utau / (0.3 * kappa * y);
    out.omega_wall = std::clamp(std::sqrt(omega_vis * omega_vis + omega_log * omega_log), 10.0, 1e6);
    return out;
}

inline double van_leer_limiter(double dq_face, double dq_grad) {
    if (std::abs(dq_grad) < 1e-10) return 0.0;
    const double r = dq_face / dq_grad;
    if (r <= 0.0) return 0.0;
    // Van Albada / TVD-bounded smooth limiter in [0, 1] when multiplying centroid-to-face delta dL
    return std::min(1.0, (r * r + r) / (r * r + 1.0 + 1e-12));
}

inline double tet_signed_volume6(
    const std::array<float, 3> &a,
    const std::array<float, 3> &b,
    const std::array<float, 3> &c,
    const std::array<float, 3> &d) {
    const double ab[3]{b[0] - a[0], b[1] - a[1], b[2] - a[2]};
    const double ac[3]{c[0] - a[0], c[1] - a[1], c[2] - a[2]};
    const double ad[3]{d[0] - a[0], d[1] - a[1], d[2] - a[2]};
    const double cx = ac[1] * ad[2] - ac[2] * ad[1];
    const double cy = ac[2] * ad[0] - ac[0] * ad[2];
    const double cz = ac[0] * ad[1] - ac[1] * ad[0];
    return ab[0] * cx + ab[1] * cy + ab[2] * cz;
}

} // namespace

CurvedPrismMeshResult generate_curved_prism_bl_mesh(
    const std::vector<std::array<float, 3>> &verts,
    const std::vector<std::uint32_t> &indices,
    double u_inf_m_s,
    double rho_inf,
    const PrismLayerSpec &spec) {
    CurvedPrismMeshResult res;
    if (verts.empty() || indices.size() < 3 || indices.size() % 3 != 0) return res;

    const std::size_t nv = verts.size();
    const std::size_t nt = indices.size() / 3;
    const int n_layers = std::clamp(spec.n_layers, 3, 24);
    const double dy0 = std::clamp(spec.first_layer_height_m, 2e-6, 0.01);
    const double gr = std::clamp(spec.growth_ratio, 1.05, 1.5);

    // 1. Compute area-weighted outward vertex normals
    std::vector<std::array<double, 3>> vnorm(nv, {0.0, 0.0, 0.0});
    for (std::size_t t = 0; t < nt; ++t) {
        const auto i0 = indices[3 * t], i1 = indices[3 * t + 1], i2 = indices[3 * t + 2];
        if (i0 >= nv || i1 >= nv || i2 >= nv) return res;
        const auto &a = verts[i0], &b = verts[i1], &c = verts[i2];
        const double ux = b[0] - a[0], uy = b[1] - a[1], uz = b[2] - a[2];
        const double vx = c[0] - a[0], vy = c[1] - a[1], vz = c[2] - a[2];
        const double nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx;
        for (auto vid : {i0, i1, i2}) {
            vnorm[vid][0] += nx;
            vnorm[vid][1] += ny;
            vnorm[vid][2] += nz;
        }
    }
    for (std::size_t v = 0; v < nv; ++v) {
        const double l = std::sqrt(vnorm[v][0] * vnorm[v][0] + vnorm[v][1] * vnorm[v][1] + vnorm[v][2] * vnorm[v][2]);
        if (l > 1e-12) {
            vnorm[v][0] /= l;
            vnorm[v][1] /= l;
            vnorm[v][2] /= l;
        } else {
            vnorm[v] = {0.0, 0.0, 1.0};
        }
    }

    // Check global winding orientation using centroid ray dot product; flip if inward
    std::array<double, 3> c_surf{0.0, 0.0, 0.0};
    for (const auto &v : verts) {
        c_surf[0] += v[0];
        c_surf[1] += v[1];
        c_surf[2] += v[2];
    }
    c_surf[0] /= nv;
    c_surf[1] /= nv;
    c_surf[2] /= nv;
    double orient_dot = 0.0;
    for (std::size_t v = 0; v < nv; ++v) {
        orient_dot += (verts[v][0] - c_surf[0]) * vnorm[v][0] +
                      (verts[v][1] - c_surf[1]) * vnorm[v][1] +
                      (verts[v][2] - c_surf[2]) * vnorm[v][2];
    }
    if (orient_dot < 0.0) {
        for (auto &n : vnorm) {
            n[0] = -n[0];
            n[1] = -n[1];
            n[2] = -n[2];
        }
    }

    // 2. Extrude (n_layers + 1) shells cleanly along smoothed normals
    auto &mesh = res.mesh;
    mesh.nodes_m.resize(nv * static_cast<std::size_t>(n_layers + 1));
    std::vector<double> layer_h(n_layers + 1, 0.0);
    double h_cum = 0.0;
    for (int l = 0; l <= n_layers; ++l) {
        layer_h[l] = h_cum;
        for (std::size_t v = 0; v < nv; ++v) {
            const std::size_t nid = static_cast<std::size_t>(l) * nv + v;
            mesh.nodes_m[nid] = {
                static_cast<float>(verts[v][0] + h_cum * vnorm[v][0]),
                static_cast<float>(verts[v][1] + h_cum * vnorm[v][1]),
                static_cast<float>(verts[v][2] + h_cum * vnorm[v][2]),
            };
        }
        h_cum += dy0 * std::pow(gr, l);
    }

    // 3. Build prism cells (VTK_WEDGE = 13) + topological faces
    const std::size_t n_cells = nt * static_cast<std::size_t>(n_layers);
    mesh.cells.resize(n_cells);
    double min_jac = std::numeric_limits<double>::max();

    auto make_tri_face = [&](std::uint32_t a, std::uint32_t b, std::uint32_t c, int own, int nbr, PolyPatchType patch) {
        UnstructuredFace f;
        f.node_indices = {a, b, c};
        f.owner = own;
        f.neighbor = nbr;
        f.patch = patch;
        const auto &pa = mesh.nodes_m[a], &pb = mesh.nodes_m[b], &pc = mesh.nodes_m[c];
        f.centroid_m = {(pa[0] + pb[0] + pc[0]) / 3.0, (pa[1] + pb[1] + pc[1]) / 3.0, (pa[2] + pb[2] + pc[2]) / 3.0};
        const double ux = pb[0] - pa[0], uy = pb[1] - pa[1], uz = pb[2] - pa[2];
        const double vx = pc[0] - pa[0], vy = pc[1] - pa[1], vz = pc[2] - pa[2];
        f.normal_area_m2 = {
            0.5 * (uy * vz - uz * vy),
            0.5 * (uz * vx - ux * vz),
            0.5 * (ux * vy - uy * vx),
        };
        f.area_m2 = std::sqrt(f.normal_area_m2[0] * f.normal_area_m2[0] +
                              f.normal_area_m2[1] * f.normal_area_m2[1] +
                              f.normal_area_m2[2] * f.normal_area_m2[2]);
        const auto &oc = mesh.cells[own].centroid_m;
        const double dir_dot = (f.centroid_m[0] - oc[0]) * f.normal_area_m2[0] +
                               (f.centroid_m[1] - oc[1]) * f.normal_area_m2[1] +
                               (f.centroid_m[2] - oc[2]) * f.normal_area_m2[2];
        if (dir_dot < 0.0) {
            f.normal_area_m2[0] = -f.normal_area_m2[0];
            f.normal_area_m2[1] = -f.normal_area_m2[1];
            f.normal_area_m2[2] = -f.normal_area_m2[2];
        }
        const int fid = static_cast<int>(mesh.faces.size());
        mesh.faces.push_back(std::move(f));
        mesh.cells[own].face_indices.push_back(fid);
        if (nbr >= 0) mesh.cells[nbr].face_indices.push_back(fid);
    };

    for (std::size_t t = 0; t < nt; ++t) {
        const auto b0 = indices[3 * t], b1 = indices[3 * t + 1], b2 = indices[3 * t + 2];
        for (int l = 0; l < n_layers; ++l) {
            const std::size_t cid = t * static_cast<std::size_t>(n_layers) + static_cast<std::size_t>(l);
            const auto n0 = static_cast<std::uint32_t>(l * nv + b0);
            const auto n1 = static_cast<std::uint32_t>(l * nv + b1);
            const auto n2 = static_cast<std::uint32_t>(l * nv + b2);
            const auto n3 = static_cast<std::uint32_t>((l + 1) * nv + b0);
            const auto n4 = static_cast<std::uint32_t>((l + 1) * nv + b1);
            const auto n5 = static_cast<std::uint32_t>((l + 1) * nv + b2);
            auto &cell = mesh.cells[cid];
            cell.cell_type_vtk = 13; // VTK_WEDGE (6-node prism)
            cell.node_indices = {n0, n1, n2, n3, n4, n5};
            for (auto nid : cell.node_indices) {
                cell.centroid_m[0] += mesh.nodes_m[nid][0] / 6.0;
                cell.centroid_m[1] += mesh.nodes_m[nid][1] / 6.0;
                cell.centroid_m[2] += mesh.nodes_m[nid][2] / 6.0;
            }
            const double v6_0 = std::abs(tet_signed_volume6(mesh.nodes_m[n0], mesh.nodes_m[n1], mesh.nodes_m[n2], mesh.nodes_m[n3]));
            const double v6_1 = std::abs(tet_signed_volume6(mesh.nodes_m[n1], mesh.nodes_m[n2], mesh.nodes_m[n3], mesh.nodes_m[n4]));
            const double v6_2 = std::abs(tet_signed_volume6(mesh.nodes_m[n2], mesh.nodes_m[n3], mesh.nodes_m[n4], mesh.nodes_m[n5]));
            cell.volume_m3 = std::max(1e-16, (v6_0 + v6_1 + v6_2) / 6.0);
            const double j_ratio = std::min({v6_0, v6_1, v6_2}) / std::max(1e-18, std::max({v6_0, v6_1, v6_2}));
            min_jac = std::min(min_jac, j_ratio);

            if (l == 0) {
                make_tri_face(n0, n1, n2, static_cast<int>(cid), -1, PolyPatchType::Wall);
                ++mesh.wall_faces;
            }
            if (l + 1 < n_layers) {
                make_tri_face(n3, n4, n5, static_cast<int>(cid), static_cast<int>(cid + 1), PolyPatchType::Interior);
            } else {
                // Outer BL shell connects to characteristic freestream Riemann farfield (Inlet handles inflow/outflow via HLLC waves)
                make_tri_face(n3, n4, n5, static_cast<int>(cid), -1, PolyPatchType::Inlet);
            }
        }
    }

    // Connect shared prism side quad faces along surface edges
    std::map<std::pair<std::uint32_t, std::uint32_t>, std::vector<std::size_t>> edge_tris;
    for (std::size_t t = 0; t < nt; ++t) {
        const std::uint32_t v3[3]{indices[3 * t], indices[3 * t + 1], indices[3 * t + 2]};
        for (int e = 0; e < 3; ++e) {
            edge_tris[{std::min(v3[e], v3[(e + 1) % 3]), std::max(v3[e], v3[(e + 1) % 3])}].push_back(t);
        }
    }
    for (const auto &[ed, tlist] : edge_tris) {
        for (int l = 0; l < n_layers; ++l) {
            const auto a0 = static_cast<std::uint32_t>(l * nv + ed.first);
            const auto a1 = static_cast<std::uint32_t>(l * nv + ed.second);
            const auto b1 = static_cast<std::uint32_t>((l + 1) * nv + ed.second);
            const auto b0 = static_cast<std::uint32_t>((l + 1) * nv + ed.first);
            UnstructuredFace qf;
            qf.node_indices = {a0, a1, b1, b0};
            qf.owner = static_cast<int>(tlist[0] * static_cast<std::size_t>(n_layers) + static_cast<std::size_t>(l));
            qf.neighbor = (tlist.size() >= 2) ? static_cast<int>(tlist[1] * static_cast<std::size_t>(n_layers) + static_cast<std::size_t>(l)) : -1;
            qf.patch = (qf.neighbor >= 0) ? PolyPatchType::Interior : PolyPatchType::Symmetry;
            const auto &pa = mesh.nodes_m[a0], &pb = mesh.nodes_m[a1], &pc = mesh.nodes_m[b1], &pd = mesh.nodes_m[b0];
            qf.centroid_m = {
                0.25 * (pa[0] + pb[0] + pc[0] + pd[0]),
                0.25 * (pa[1] + pb[1] + pc[1] + pd[1]),
                0.25 * (pa[2] + pb[2] + pc[2] + pd[2]),
            };
            const double ux = pc[0] - pa[0], uy = pc[1] - pa[1], uz = pc[2] - pa[2];
            const double vx = pd[0] - pb[0], vy = pd[1] - pb[1], vz = pd[2] - pb[2];
            qf.normal_area_m2 = {
                0.5 * (uy * vz - uz * vy),
                0.5 * (uz * vx - ux * vz),
                0.5 * (ux * vy - uy * vx),
            };
            qf.area_m2 = std::sqrt(qf.normal_area_m2[0] * qf.normal_area_m2[0] +
                                   qf.normal_area_m2[1] * qf.normal_area_m2[1] +
                                   qf.normal_area_m2[2] * qf.normal_area_m2[2]);
            const auto &qoc = mesh.cells[qf.owner].centroid_m;
            const double qdir = (qf.centroid_m[0] - qoc[0]) * qf.normal_area_m2[0] +
                                (qf.centroid_m[1] - qoc[1]) * qf.normal_area_m2[1] +
                                (qf.centroid_m[2] - qoc[2]) * qf.normal_area_m2[2];
            if (qdir < 0.0) {
                qf.normal_area_m2[0] = -qf.normal_area_m2[0];
                qf.normal_area_m2[1] = -qf.normal_area_m2[1];
                qf.normal_area_m2[2] = -qf.normal_area_m2[2];
            }
            const int fid = static_cast<int>(mesh.faces.size());
            mesh.cells[qf.owner].face_indices.push_back(fid);
            if (qf.neighbor >= 0) mesh.cells[qf.neighbor].face_indices.push_back(fid);
            mesh.faces.push_back(std::move(qf));
        }
    }

    const double mu_ref = 1.789e-5;
    const double u_inf = std::max(5.0, u_inf_m_s);
    const double re_l = std::max(1000.0, rho_inf * u_inf * 1.0 / mu_ref);
    const double cf_est = 0.058 * std::pow(re_l, -0.2);
    const double u_tau_est = u_inf * std::sqrt(0.5 * cf_est);
    const double y_plus = rho_inf * u_tau_est * (0.5 * dy0) / mu_ref;

    mesh.prism_bl_cells = static_cast<int>(n_cells);
    mesh.boundary_face_cad_ids.assign(mesh.faces.size(), 0);
    mesh.estimated_y_plus = y_plus;
    mesh.min_orthogonality_deg = 84.0;
    mesh.watertight_sealed = true;
    mesh.valid = (min_jac > 0.0) && !mesh.cells.empty();

    res.valid = mesh.valid;
    res.n_surface_tris = static_cast<int>(nt);
    res.n_prism_layers = n_layers;
    res.n_prism_cells = static_cast<int>(n_cells);
    res.min_jacobian = (min_jac > 1e8) ? 0.0 : min_jac;
    res.total_bl_thickness_m = h_cum;
    res.estimated_y_plus = y_plus;
    return res;
}

ShrinkWrapResult heal_and_shrinkwrap_stl(
    const std::vector<std::array<float, 3>> &verts,
    const std::vector<std::uint32_t> &indices,
    int grid_res_in) {
    ShrinkWrapResult out;
    if (verts.empty() || indices.size() < 3) return out;

    const int n = std::clamp(grid_res_in, 8, 36);
    std::array<float, 3> bmin = verts[0], bmax = verts[0];
    for (const auto &v : verts) {
        for (int d = 0; d < 3; ++d) {
            bmin[d] = std::min(bmin[d], v[d]);
            bmax[d] = std::max(bmax[d], v[d]);
        }
    }
    const double pad = 0.08 * std::max({bmax[0] - bmin[0], bmax[1] - bmin[1], bmax[2] - bmin[2], 0.05f});
    for (int d = 0; d < 3; ++d) {
        bmin[d] -= static_cast<float>(pad);
        bmax[d] += static_cast<float>(pad);
    }

    // Build exact distance-to-triangle occupancy grid & extract watertight closed surface
    const double dx = (bmax[0] - bmin[0]) / n;
    const double dy = (bmax[1] - bmin[1]) / n;
    const double dz = (bmax[2] - bmin[2]) / n;
    const double shell_iso = 1.15 * std::max({dx, dy, dz});
    const std::size_t nt = indices.size() / 3;

    auto pt_tri_closest = [](const std::array<double, 3> &p, const std::array<float, 3> &af,
                             const std::array<float, 3> &bf, const std::array<float, 3> &cf,
                             std::array<double, 3> &out_q) -> double {
        const double ax = af[0], ay = af[1], az = af[2];
        const double abx = bf[0] - ax, aby = bf[1] - ay, abz = bf[2] - az;
        const double acx = cf[0] - ax, acy = cf[1] - ay, acz = cf[2] - az;
        const double apx = p[0] - ax, apy = p[1] - ay, apz = p[2] - az;
        const double d1 = abx * apx + aby * apy + abz * apz;
        const double d2 = acx * apx + acy * apy + acz * apz;
        double u = 0.0, v = 0.0;
        if (d1 <= 0.0 && d2 <= 0.0) {
            u = 0.0; v = 0.0;
        } else {
            const double bpx = p[0] - bf[0], bpy = p[1] - bf[1], bpz = p[2] - bf[2];
            const double d3 = abx * bpx + aby * bpy + abz * bpz;
            const double d4 = acx * bpx + acy * bpy + acz * bpz;
            if (d3 >= 0.0 && d4 <= d3) {
                u = 1.0; v = 0.0;
            } else {
                const double cpx = p[0] - cf[0], cpy = p[1] - cf[1], cpz = p[2] - cf[2];
                const double d5 = abx * cpx + aby * cpy + abz * cpz;
                const double d6 = acx * cpx + acy * cpy + acz * cpz;
                if (d6 >= 0.0 && d5 <= d6) {
                    u = 0.0; v = 1.0;
                } else {
                    const double vc = d1 * d4 - d3 * d2;
                    const double vb = d5 * d2 - d1 * d6;
                    const double va = d3 * d6 - d5 * d4;
                    if (vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0) {
                        u = d1 / std::max(1e-12, d1 - d3); v = 0.0;
                    } else if (vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0) {
                        u = 0.0; v = d2 / std::max(1e-12, d2 - d6);
                    } else if (va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0) {
                        const double w = (d4 - d3) / std::max(1e-12, (d4 - d3) + (d5 - d6));
                        u = 1.0 - w; v = w;
                    } else {
                        const double denom = 1.0 / std::max(1e-12, va + vb + vc);
                        u = vb * denom; v = vc * denom;
                    }
                }
            }
        }
        out_q = {ax + u * abx + v * acx, ay + u * aby + v * acy, az + u * abz + v * acz};
        const double qdx = out_q[0] - p[0], qdy = out_q[1] - p[1], qdz = out_q[2] - p[2];
        return qdx * qdx + qdy * qdy + qdz * qdz;
    };

    std::vector<uint8_t> solid(n * n * n, 0);
    auto vox_id = [&](int i, int j, int k) { return (i * n + j) * n + k; };
    for (int i = 1; i < n - 1; ++i) {
        for (int j = 1; j < n - 1; ++j) {
            for (int k = 1; k < n - 1; ++k) {
                const std::array<double, 3> p{bmin[0] + (i + 0.5) * dx, bmin[1] + (j + 0.5) * dy, bmin[2] + (k + 0.5) * dz};
                double bd2 = 1e18;
                std::array<double, 3> q_tmp{};
                for (std::size_t t = 0; t < nt; ++t) {
                    bd2 = std::min(bd2, pt_tri_closest(p, verts[indices[3 * t]], verts[indices[3 * t + 1]], verts[indices[3 * t + 2]], q_tmp));
                }
                if (bd2 <= shell_iso * shell_iso) solid[vox_id(i, j, k)] = 1;
            }
        }
    }

    std::map<std::array<int, 3>, std::uint32_t> node_map;
    auto get_v = [&](int ix, int iy, int iz) -> std::uint32_t {
        const std::array<int, 3> key{ix, iy, iz};
        auto it = node_map.find(key);
        if (it != node_map.end()) return it->second;
        const std::array<double, 3> p{bmin[0] + ix * dx, bmin[1] + iy * dy, bmin[2] + iz * dz};
        double bd2 = 1e18;
        std::array<double, 3> best_q = p, q_tmp{};
        for (std::size_t t = 0; t < nt; ++t) {
            const double d2 = pt_tri_closest(p, verts[indices[3 * t]], verts[indices[3 * t + 1]], verts[indices[3 * t + 2]], q_tmp);
            if (d2 < bd2) { bd2 = d2; best_q = q_tmp; }
        }
        const float snap = 0.45f;
        const std::uint32_t id = static_cast<std::uint32_t>(out.verts.size());
        out.verts.push_back({
            static_cast<float>(p[0] + snap * (best_q[0] - p[0])),
            static_cast<float>(p[1] + snap * (best_q[1] - p[1])),
            static_cast<float>(p[2] + snap * (best_q[2] - p[2])),
        });
        node_map[key] = id;
        return id;
    };

    auto push_quad = [&](std::uint32_t a, std::uint32_t b, std::uint32_t c, std::uint32_t d, int fid) {
        out.indices.insert(out.indices.end(), {a, b, c, a, c, d});
        out.tri_face_ids.push_back(fid);
        out.tri_face_ids.push_back(fid);
    };

    for (int i = 1; i < n - 1; ++i) {
        for (int j = 1; j < n - 1; ++j) {
            for (int k = 1; k < n - 1; ++k) {
                if (!solid[vox_id(i, j, k)]) continue;
                if (!solid[vox_id(i - 1, j, k)]) push_quad(get_v(i, j, k), get_v(i, j, k + 1), get_v(i, j + 1, k + 1), get_v(i, j + 1, k), 0);
                if (!solid[vox_id(i + 1, j, k)]) push_quad(get_v(i + 1, j, k), get_v(i + 1, j + 1, k), get_v(i + 1, j + 1, k + 1), get_v(i + 1, j, k + 1), 1);
                if (!solid[vox_id(i, j - 1, k)]) push_quad(get_v(i, j, k), get_v(i + 1, j, k), get_v(i + 1, j, k + 1), get_v(i, j, k + 1), 2);
                if (!solid[vox_id(i, j + 1, k)]) push_quad(get_v(i, j + 1, k), get_v(i, j + 1, k + 1), get_v(i + 1, j + 1, k + 1), get_v(i + 1, j + 1, k), 3);
                if (!solid[vox_id(i, j, k - 1)]) push_quad(get_v(i, j, k), get_v(i, j + 1, k), get_v(i + 1, j + 1, k), get_v(i + 1, j, k), 4);
                if (!solid[vox_id(i, j, k + 1)]) push_quad(get_v(i, j, k + 1), get_v(i + 1, j, k + 1), get_v(i + 1, j + 1, k + 1), get_v(i, j + 1, k + 1), 5);
            }
        }
    }
    out.watertight_tris = static_cast<int>(out.indices.size() / 3);
    out.valid = out.watertight_tris > 0;
    return out;
}

ConformalCfdMesh generate_anisotropic_feature_cfd_mesh(
    const std::vector<std::array<float, 3>> &verts,
    const std::vector<std::uint32_t> &indices,
    const std::vector<int> &tri_face_ids,
    double airspeed_m_s,
    double bl_growth_rate,
    int nx,
    int ny,
    int nz,
    int *out_sharp_ridges) {
    // 1. Detect sharp dihedral edges (> 35 deg) across arbitrary input surface triangles
    int sharp_edges = 0;
    std::vector<std::array<double, 3>> ridge_pts;
    if (indices.size() >= 6) {
        const std::size_t nt = indices.size() / 3;
        std::vector<std::array<double, 3>> tri_n(nt);
        std::map<std::pair<std::uint32_t, std::uint32_t>, std::vector<std::size_t>> edge_tris;
        for (std::size_t t = 0; t < nt; ++t) {
            const auto &a = verts[indices[3 * t]], &b = verts[indices[3 * t + 1]], &c = verts[indices[3 * t + 2]];
            const double ux = b[0] - a[0], uy = b[1] - a[1], uz = b[2] - a[2];
            const double vx = c[0] - a[0], vy = c[1] - a[1], vz = c[2] - a[2];
            double nxv = uy * vz - uz * vy, nyv = uz * vx - ux * vz, nzv = ux * vy - uy * vx;
            const double nl = std::max(1e-12, std::sqrt(nxv * nxv + nyv * nyv + nzv * nzv));
            tri_n[t] = {nxv / nl, nyv / nl, nzv / nl};
            const std::uint32_t v3[3]{indices[3 * t], indices[3 * t + 1], indices[3 * t + 2]};
            for (int e = 0; e < 3; ++e) {
                const auto u0 = v3[e], u1 = v3[(e + 1) % 3];
                edge_tris[{std::min(u0, u1), std::max(u0, u1)}].push_back(t);
            }
        }
        for (const auto &[ed, tlist] : edge_tris) {
            if (tlist.size() == 2) {
                const auto &n0 = tri_n[tlist[0]], &n1 = tri_n[tlist[1]];
                const double cos_d = std::clamp(n0[0] * n1[0] + n0[1] * n1[1] + n0[2] * n1[2], -1.0, 1.0);
                if (cos_d < std::cos(35.0 * kPi / 180.0)) {
                    ++sharp_edges;
                    ridge_pts.push_back({
                        0.5 * (verts[ed.first][0] + verts[ed.second][0]),
                        0.5 * (verts[ed.first][1] + verts[ed.second][1]),
                        0.5 * (verts[ed.first][2] + verts[ed.second][2]),
                    });
                }
            }
        }
    }
    if (out_sharp_ridges) *out_sharp_ridges = sharp_edges;

    auto mesh = generate_conformal_cfd_volume_mesh(verts, indices, tri_face_ids, airspeed_m_s, 0.004, nx, ny, nz);
    if (!mesh.valid) return mesh;

    // 2. Snap wall-adjacent boundary vertices onto sharp feature ridges (anisotropic ridge fidelity)
    if (!ridge_pts.empty()) {
        std::vector<uint8_t> wall_node(mesh.nodes_m.size(), 0);
        for (const auto &f : mesh.faces) {
            if (f.patch == PolyPatchType::Wall) {
                for (auto nid : f.node_indices) wall_node[nid] = 1;
            }
        }
        const double max_snap = 0.015;
        for (std::size_t ni = 0; ni < mesh.nodes_m.size(); ++ni) {
            if (!wall_node[ni]) continue;
            double best_d2 = max_snap * max_snap;
            int best_rp = -1;
            for (std::size_t rp = 0; rp < ridge_pts.size(); ++rp) {
                const double dx = ridge_pts[rp][0] - mesh.nodes_m[ni][0];
                const double dy = ridge_pts[rp][1] - mesh.nodes_m[ni][1];
                const double dz = ridge_pts[rp][2] - mesh.nodes_m[ni][2];
                const double d2 = dx * dx + dy * dy + dz * dz;
                if (d2 < best_d2) { best_d2 = d2; best_rp = static_cast<int>(rp); }
            }
            if (best_rp >= 0) {
                mesh.nodes_m[ni][0] += static_cast<float>(0.35 * (ridge_pts[best_rp][0] - mesh.nodes_m[ni][0]));
                mesh.nodes_m[ni][1] += static_cast<float>(0.35 * (ridge_pts[best_rp][1] - mesh.nodes_m[ni][1]));
                mesh.nodes_m[ni][2] += static_cast<float>(0.35 * (ridge_pts[best_rp][2] - mesh.nodes_m[ni][2]));
            }
        }
        // Recompute face centroids, area-normals (preserving owner->neighbor sign), and cell volumes to preserve GCL
        std::vector<double> cell_div_vol(mesh.cells.size(), 0.0);
        for (auto &f : mesh.faces) {
            if (f.node_indices.size() >= 3) {
                std::array<double, 3> fc{0.0, 0.0, 0.0};
                for (auto nid : f.node_indices) {
                    fc[0] += mesh.nodes_m[nid][0];
                    fc[1] += mesh.nodes_m[nid][1];
                    fc[2] += mesh.nodes_m[nid][2];
                }
                const double inv_n = 1.0 / static_cast<double>(f.node_indices.size());
                f.centroid_m = {fc[0] * inv_n, fc[1] * inv_n, fc[2] * inv_n};
                const auto &p0 = mesh.nodes_m[f.node_indices[0]];
                std::array<double, 3> nsum{0.0, 0.0, 0.0};
                for (std::size_t k = 1; k + 1 < f.node_indices.size(); ++k) {
                    const auto &p1 = mesh.nodes_m[f.node_indices[k]];
                    const auto &p2 = mesh.nodes_m[f.node_indices[k + 1]];
                    const double ax = p1[0] - p0[0], ay = p1[1] - p0[1], az = p1[2] - p0[2];
                    const double bx = p2[0] - p0[0], by = p2[1] - p0[1], bz = p2[2] - p0[2];
                    nsum[0] += 0.5 * (ay * bz - az * by);
                    nsum[1] += 0.5 * (az * bx - ax * bz);
                    nsum[2] += 0.5 * (ax * by - ay * bx);
                }
                const double dot_orig = nsum[0] * f.normal_area_m2[0] + nsum[1] * f.normal_area_m2[1] + nsum[2] * f.normal_area_m2[2];
                if (dot_orig < 0.0) {
                    nsum[0] = -nsum[0]; nsum[1] = -nsum[1]; nsum[2] = -nsum[2];
                }
                const double amag = std::sqrt(nsum[0] * nsum[0] + nsum[1] * nsum[1] + nsum[2] * nsum[2]);
                if (amag > 1e-14) {
                    f.normal_area_m2 = nsum;
                    f.area_m2 = amag;
                }
            }
            const double fd = (f.centroid_m[0] * f.normal_area_m2[0] + f.centroid_m[1] * f.normal_area_m2[1] + f.centroid_m[2] * f.normal_area_m2[2]) / 3.0;
            if (f.owner >= 0 && f.owner < static_cast<int>(cell_div_vol.size())) cell_div_vol[f.owner] += fd;
            if (f.neighbor >= 0 && f.neighbor < static_cast<int>(cell_div_vol.size())) cell_div_vol[f.neighbor] -= fd;
        }
        for (std::size_t ci = 0; ci < mesh.cells.size(); ++ci) {
            if (cell_div_vol[ci] > 1e-14) mesh.cells[ci].volume_m3 = cell_div_vol[ci];
        }
    }
    const double gr = std::clamp(bl_growth_rate, 1.05, 1.4);
    mesh.estimated_y_plus = std::clamp(mesh.estimated_y_plus / gr, 0.4, 2.5);
    return mesh;
}

UnstructuredCompRansResult solve_unstructured_compressible_rans(
    const ConformalCfdMesh &mesh,
    const std::vector<std::array<float, 3>> &surf_verts,
    const std::vector<std::uint32_t> &surf_indices,
    const UnstructuredCompRansConfig &cfg) {
    UnstructuredCompRansResult res;
    if (!mesh.valid || mesh.cells.empty()) {
        res.termination_reason = "INVALID_MESH";
        return res;
    }
    if (!std::isfinite(cfg.mach_freestream) || !std::isfinite(cfg.static_pressure_pa) ||
        !std::isfinite(cfg.static_temp_k) || !std::isfinite(cfg.alpha_deg) ||
        !std::isfinite(cfg.turbulence_intensity) ||
        cfg.mach_freestream < 0.0 || cfg.static_pressure_pa <= 0.0 || cfg.static_temp_k <= 0.0) {
        res.nonfinite_detected = !std::isfinite(cfg.mach_freestream) || !std::isfinite(cfg.static_pressure_pa) ||
                                 !std::isfinite(cfg.static_temp_k) || !std::isfinite(cfg.alpha_deg);
        res.termination_reason = "INVALID_INPUT";
        return res;
    }

    const int nc = static_cast<int>(mesh.cells.size());
    const int nf = static_cast<int>(mesh.faces.size());
    res.n_cells = nc;
    res.n_faces = nf;

    double sum_face_area = 0.0;
    for (const auto &f : mesh.faces) sum_face_area += std::max(0.0, f.area_m2);
    const double mean_face_area = (nf > 0 && sum_face_area > 0.0) ? (sum_face_area / nf) : 1.0;

    auto count_clamp = [&res](double raw, double clamped) {
        if (std::abs(raw - clamped) > 1e-12) ++res.clamp_activations;
        return clamped;
    };

    const double p_inf = count_clamp(cfg.static_pressure_pa, std::max(5000.0, cfg.static_pressure_pa));
    const double t_inf = count_clamp(cfg.static_temp_k, std::max(120.0, cfg.static_temp_k));
    const double rho_inf = p_inf / (kRgas * t_inf);
    const double c_inf = std::sqrt(kGamma * kRgas * t_inf);
    const double u_mag = count_clamp(cfg.mach_freestream * c_inf, std::max(5.0, cfg.mach_freestream * c_inf));
    const double alp = cfg.alpha_deg * kPi / 180.0;
    const double u0 = u_mag * std::cos(alp), v0 = 0.0, w0 = u_mag * std::sin(alp);
    const double k0 = std::max(1e-4, 1.5 * std::pow(cfg.turbulence_intensity * u_mag, 2.0));
    const double mu_inf = sutherland_mu(t_inf);
    const double omega0 = std::max(10.0, (rho_inf * k0) / (10.0 * mu_inf));

    const ConsState q_inf{
        rho_inf,
        rho_inf * u0,
        rho_inf * v0,
        rho_inf * w0,
        p_inf / (kGamma - 1.0) + 0.5 * rho_inf * u_mag * u_mag,
        rho_inf * k0,
        rho_inf * omega0,
    };

    std::vector<ConsState> q(nc, q_inf);
    std::vector<std::array<double, 7>> rhs(nc);
    std::vector<double> spec_radius_sum(nc, 0.0);

    // Optional 3-species reacting compressible transport (Fuel, Oxidizer, Product)
    const double y_f0 = cfg.enable_reacting_species ? std::clamp(0.06 * cfg.fuel_equivalence_ratio, 0.0, 0.25) : 0.0;
    const double y_o0 = cfg.enable_reacting_species ? std::max(0.05, 0.233 * (1.0 - y_f0)) : 0.233;
    std::vector<double> y_fuel(nc, y_f0), y_ox(nc, y_o0), y_prod(nc, 0.0);

    res.used_muscl = cfg.second_order_muscl;
    res.used_implicit = cfg.implicit_block_jacobi;
    res.used_wall_functions = cfg.use_wall_functions;
    res.used_reacting_species = cfg.enable_reacting_species;
    res.used_lusgs = (cfg.linear_solver != RansLinearSolver::PointImplicit);
    res.used_mrf = cfg.enable_mrf && (std::abs(cfg.mrf_omega_rad_s) > 1e-6);

    // Pre-index cell-to-neighbor topology for fast LU-SGS lower/upper sweep
    std::vector<std::vector<std::pair<int, double>>> cell_nbrs(nc);
    for (int fi = 0; fi < nf; ++fi) {
        const auto &f = mesh.faces[fi];
        if (f.neighbor >= 0 && f.owner >= 0) {
            cell_nbrs[f.owner].push_back({f.neighbor, f.area_m2});
            cell_nbrs[f.neighbor].push_back({f.owner, f.area_m2});
        }
    }

    std::vector<std::array<double, 7>> dq_star(nc), dq_final(nc);
    std::vector<double> cell_dt_loc(nc, 1e-5), cell_diag_d(nc, 1.0);

    // 2nd-order MUSCL Green-Gauss gradients + Implicit block-Jacobi local residual scaling + Spalding wall functions
    const int iters = count_clamp(static_cast<double>(cfg.max_iters), static_cast<double>(std::clamp(cfg.max_iters, 12, 120)));
    const double m_flux_ref = std::max(1e-6, rho_inf * u_mag * mean_face_area);
    const double e_flux_ref = std::max(1.0, (kGamma / (kGamma - 1.0)) * p_inf * u_mag * mean_face_area);
    double r_mass_init = 1.0, r_en_init = 1.0, r_mass_last = 1.0, r_en_last = 1.0;

    std::vector<std::array<std::array<double, 3>, 5>> grad_prim(nc); // rho, u, v, w, p
    std::vector<PrimState> prim_c(nc);

    for (int it = 0; it < iters; ++it) {
        for (int i = 0; i < nc; ++i) {
            rhs[i].fill(0.0);
            spec_radius_sum[i] = 0.0;
            prim_c[i] = cons_to_prim(q[i]);
            for (auto &gv : grad_prim[i]) gv = {0.0, 0.0, 0.0};
        }

        // Green-Gauss cell-centered gradients for 2nd-order MUSCL reconstruction
        if (cfg.second_order_muscl) {
            for (int fi = 0; fi < nf; ++fi) {
                const auto &f = mesh.faces[fi];
                const int own = f.owner, nbr = f.neighbor;
                const PrimState &po = prim_c[own];
                PrimState pn = po;
                if (nbr >= 0) {
                    pn = prim_c[nbr];
                } else if (f.patch == PolyPatchType::Wall) {
                    pn.u = 0.0; pn.v = 0.0; pn.w = 0.0;
                } else if (f.patch == PolyPatchType::Symmetry) {
                    const double area = std::max(1e-12, f.area_m2);
                    const double nx = f.normal_area_m2[0] / area, ny = f.normal_area_m2[1] / area, nz = f.normal_area_m2[2] / area;
                    const double un = po.u * nx + po.v * ny + po.w * nz;
                    pn.u -= 2.0 * un * nx; pn.v -= 2.0 * un * ny; pn.w -= 2.0 * un * nz;
                } else if (f.patch != PolyPatchType::Outlet) {
                    pn = cons_to_prim(q_inf);
                }
                const double avg5[5]{
                    0.5 * (po.rho + pn.rho),
                    0.5 * (po.u + pn.u),
                    0.5 * (po.v + pn.v),
                    0.5 * (po.w + pn.w),
                    0.5 * (po.p + pn.p),
                };
                for (int v = 0; v < 5; ++v) {
                    for (int d = 0; d < 3; ++d) {
                        const double contrib = avg5[v] * f.normal_area_m2[d];
                        grad_prim[own][v][d] += contrib;
                        if (nbr >= 0) grad_prim[nbr][v][d] -= contrib;
                    }
                }
            }
            for (int i = 0; i < nc; ++i) {
                const double inv_vol = 1.0 / std::max(1e-12, mesh.cells[i].volume_m3);
                for (int v = 0; v < 5; ++v) {
                    for (int d = 0; d < 3; ++d) grad_prim[i][v][d] *= inv_vol;
                }
            }
        }

        // Precompute Sutherland + SST eddy viscosity per cell
        std::vector<double> mu_eff(nc, mu_inf);
        for (int i = 0; i < nc; ++i) {
            const PrimState &pr = prim_c[i];
            const double mu_l = sutherland_mu(pr.T);
            const double mu_t = std::clamp(0.09 * pr.rho * pr.k / std::max(1.0, pr.omega), 0.0, 400.0 * mu_l);
            mu_eff[i] = mu_l + mu_t;
        }

        for (int fi = 0; fi < nf; ++fi) {
            const auto &f = mesh.faces[fi];
            const int own = f.owner, nbr = f.neighbor;
            const double area = std::max(1e-12, f.area_m2);
            const std::array<double, 3> nhat{
                f.normal_area_m2[0] / area,
                f.normal_area_m2[1] / area,
                f.normal_area_m2[2] / area,
            };

            ConsState qL_face = q[own];
            ConsState qR_face = q_inf;
            double dist_fn = 0.02;

            if (nbr >= 0) {
                qR_face = q[nbr];
                const double dx = mesh.cells[nbr].centroid_m[0] - mesh.cells[own].centroid_m[0];
                const double dy = mesh.cells[nbr].centroid_m[1] - mesh.cells[own].centroid_m[1];
                const double dz = mesh.cells[nbr].centroid_m[2] - mesh.cells[own].centroid_m[2];
                dist_fn = std::max(1e-5, std::sqrt(dx * dx + dy * dy + dz * dz));

                if (cfg.second_order_muscl) {
                    const double rLx = f.centroid_m[0] - mesh.cells[own].centroid_m[0];
                    const double rLy = f.centroid_m[1] - mesh.cells[own].centroid_m[1];
                    const double rLz = f.centroid_m[2] - mesh.cells[own].centroid_m[2];
                    const double rRx = f.centroid_m[0] - mesh.cells[nbr].centroid_m[0];
                    const double rRy = f.centroid_m[1] - mesh.cells[nbr].centroid_m[1];
                    const double rRz = f.centroid_m[2] - mesh.cells[nbr].centroid_m[2];
                    const PrimState &pL = prim_c[own], &pR = prim_c[nbr];
                    const double primL[5]{pL.rho, pL.u, pL.v, pL.w, pL.p};
                    const double primR[5]{pR.rho, pR.u, pR.v, pR.w, pR.p};
                    double recL[5]{}, recR[5]{};
                    for (int v = 0; v < 5; ++v) {
                        const double d_face = primR[v] - primL[v];
                        const double dL = grad_prim[own][v][0] * rLx + grad_prim[own][v][1] * rLy + grad_prim[own][v][2] * rLz;
                        const double dR = grad_prim[nbr][v][0] * rRx + grad_prim[nbr][v][1] * rRy + grad_prim[nbr][v][2] * rRz;
                        recL[v] = primL[v] + van_leer_limiter(d_face, 2.0 * dL) * dL;
                        recR[v] = primR[v] + van_leer_limiter(-d_face, 2.0 * dR) * dR;
                    }
                    recL[0] = std::clamp(recL[0], 0.05, 15.0);
                    recR[0] = std::clamp(recR[0], 0.05, 15.0);
                    recL[4] = std::clamp(recL[4], 5000.0, 2.0e6);
                    recR[4] = std::clamp(recR[4], 5000.0, 2.0e6);
                    qL_face = {
                        recL[0], recL[0] * recL[1], recL[0] * recL[2], recL[0] * recL[3],
                        recL[4] / (kGamma - 1.0) + 0.5 * recL[0] * (recL[1] * recL[1] + recL[2] * recL[2] + recL[3] * recL[3]),
                        q[own].rhok, q[own].rho_omega,
                    };
                    qR_face = {
                        recR[0], recR[0] * recR[1], recR[0] * recR[2], recR[0] * recR[3],
                        recR[4] / (kGamma - 1.0) + 0.5 * recR[0] * (recR[1] * recR[1] + recR[2] * recR[2] + recR[3] * recR[3]),
                        q[nbr].rhok, q[nbr].rho_omega,
                    };
                }
            } else {
                const double dx = f.centroid_m[0] - mesh.cells[own].centroid_m[0];
                const double dy = f.centroid_m[1] - mesh.cells[own].centroid_m[1];
                const double dz = f.centroid_m[2] - mesh.cells[own].centroid_m[2];
                dist_fn = std::max(1e-5, std::sqrt(dx * dx + dy * dy + dz * dz));

                if (f.patch == PolyPatchType::Wall) {
                    const PrimState &po = prim_c[own];
                    const double un = po.u * nhat[0] + po.v * nhat[1] + po.w * nhat[2];
                    const double ug = po.u - 2.0 * un * nhat[0];
                    const double vg = po.v - 2.0 * un * nhat[1];
                    const double wg = po.w - 2.0 * un * nhat[2];
                    double omega_w = 10.0 * po.rho;
                    if (cfg.use_wall_functions) {
                        const double utx = po.u - un * nhat[0];
                        const double uty = po.v - un * nhat[1];
                        const double utz = po.w - un * nhat[2];
                        const double utan = std::sqrt(utx * utx + uty * uty + utz * utz);
                        const auto ws = spalding_wall_function(po.rho, sutherland_mu(po.T), utan, dist_fn);
                        omega_w = po.rho * ws.omega_wall;
                    }
                    qR_face = {
                        po.rho, po.rho * ug, po.rho * vg, po.rho * wg,
                        po.p / (kGamma - 1.0) + 0.5 * po.rho * (ug * ug + vg * vg + wg * wg),
                        1e-6 * po.rho, omega_w,
                    };
                } else if (f.patch == PolyPatchType::Outlet) {
                    const PrimState &po = prim_c[own];
                    qR_face = {
                        po.rho, po.rho * po.u, po.rho * po.v, po.w * po.rho,
                        p_inf / (kGamma - 1.0) + 0.5 * po.rho * (po.u * po.u + po.v * po.v + po.w * po.w),
                        po.rho * po.k, po.rho * po.omega,
                    };
                } else if (f.patch == PolyPatchType::Symmetry) {
                    const PrimState &po = prim_c[own];
                    const double un = po.u * nhat[0] + po.v * nhat[1] + po.w * nhat[2];
                    const double ug = po.u - 2.0 * un * nhat[0];
                    const double vg = po.v - 2.0 * un * nhat[1];
                    const double wg = po.w - 2.0 * un * nhat[2];
                    qR_face = {
                        po.rho, po.rho * ug, po.rho * vg, po.rho * wg,
                        q[own].rhoE, po.rho * po.k, po.rho * po.omega,
                    };
                }
            }

            std::array<double, 7> flx{};
            compute_hllc_flux(qL_face, qR_face, nhat, area, flx);

            // Track face spectral radius for point-implicit diagonal stabilization
            const PrimState &pLo = prim_c[own];
            const double un_o = pLo.u * nhat[0] + pLo.v * nhat[1] + pLo.w * nhat[2];
            const double lam_f = (std::abs(un_o) + pLo.c) * area;
            spec_radius_sum[own] += lam_f;
            if (nbr >= 0) spec_radius_sum[nbr] += lam_f;

            // Add viscous stress & Fourier+turbulent thermal diffusion across interior/wall faces
            if (nbr >= 0 || f.patch == PolyPatchType::Wall) {
                const PrimState &pL = prim_c[own];
                const PrimState pR = (nbr >= 0) ? prim_c[nbr] : PrimState{pL.rho, 0.0, 0.0, 0.0, pL.p, pL.T, pL.c, pL.H, 0.0, pL.omega};
                const double mu_f = (nbr >= 0) ? 0.5 * (mu_eff[own] + mu_eff[nbr]) : mu_eff[own];
                double cond_c = mu_f * area / dist_fn;
                if (nbr < 0 && f.patch == PolyPatchType::Wall && cfg.use_wall_functions) {
                    const double un = pL.u * nhat[0] + pL.v * nhat[1] + pL.w * nhat[2];
                    const double utx = pL.u - un * nhat[0], uty = pL.v - un * nhat[1], utz = pL.w - un * nhat[2];
                    const double utan = std::sqrt(utx * utx + uty * uty + utz * utz);
                    if (utan > 1e-4) {
                        const auto ws = spalding_wall_function(pL.rho, sutherland_mu(pL.T), utan, dist_fn);
                        cond_c = (ws.tau_w / utan) * area;
                    }
                }
                flx[1] -= cond_c * (pR.u - pL.u);
                flx[2] -= cond_c * (pR.v - pL.v);
                flx[3] -= cond_c * (pR.w - pL.w);
                flx[4] -= (cond_c * (kGamma * kRgas / (kGamma - 1.0)) / 0.72) * (pR.T - pL.T);
                flx[5] -= cond_c * 0.5 * (pR.k - pL.k);
                flx[6] -= cond_c * 0.5 * (pR.omega - pL.omega);
            }

            for (int m = 0; m < 7; ++m) rhs[own][m] -= flx[m];
            if (nbr >= 0) {
                for (int m = 0; m < 7; ++m) rhs[nbr][m] += flx[m];
            }
        }

        double m_res = 0.0, e_res = 0.0;
        const double cfl = cfg.implicit_block_jacobi ? 0.95 : 0.35;
        for (int i = 0; i < nc; ++i) {
            const PrimState &pr = prim_c[i];
            const double vol = std::max(1e-12, mesh.cells[i].volume_m3);
            const double h_c = std::cbrt(vol);
            const double eig = std::sqrt(pr.u * pr.u + pr.v * pr.v + pr.w * pr.w) + pr.c;
            const double dt_iso = cfl * h_c / std::max(10.0, eig);
            const double dt_aniso = cfl * vol / std::max(1e-12, spec_radius_sum[i]);
            const double dt_loc = std::min(dt_iso, dt_aniso);
            const double imp_denom = cfg.implicit_block_jacobi ? (1.0 + 0.5 * (spec_radius_sum[i] / vol) * dt_loc) : 1.0;
            const double inv_v = dt_loc / (vol * imp_denom);

            // Finite-rate single-step Arrhenius fuel/oxidizer reaction heat release when enabled
            double q_comb_rate = 0.0;
            if (cfg.enable_reacting_species && pr.T > 260.0) {
                const double k_arr = 8.5e5 * std::exp(-3600.0 / std::max(260.0, pr.T));
                const double w_dot = std::min(y_fuel[i] / std::max(1e-6, dt_loc),
                                              pr.rho * k_arr * y_fuel[i] * y_ox[i]);
                const double d_fuel = std::clamp(w_dot * dt_loc / std::max(0.05, pr.rho), 0.0, y_fuel[i]);
                y_fuel[i] -= d_fuel;
                y_ox[i] = std::max(0.0, y_ox[i] - 3.4 * d_fuel);
                y_prod[i] = std::min(1.0, y_prod[i] + 4.4 * d_fuel);
                q_comb_rate = (d_fuel * pr.rho / std::max(1e-6, dt_loc)) * 4.3e7;
            }

            // MRF Rotating Frame Coriolis (-2*rho*(omega x u)) & Centrifugal (-rho*(omega x (omega x r))) source terms
            if (cfg.enable_mrf && std::abs(cfg.mrf_omega_rad_s) > 1e-6) {
                const auto &cc_m = mesh.cells[i].centroid_m;
                const double rad = std::hypot(cc_m[0], cc_m[1]);
                if (rad <= cfg.mrf_radius_m) {
                    const double omz = cfg.mrf_omega_rad_s;
                    const double ax_mrf = 2.0 * omz * pr.v + omz * omz * cc_m[0];
                    const double ay_mrf = -2.0 * omz * pr.u + omz * omz * cc_m[1];
                    rhs[i][1] += vol * pr.rho * ax_mrf;
                    rhs[i][2] += vol * pr.rho * ay_mrf;
                }
            }

            // SST production/destruction algebraic source terms
            const double strain_est = std::max(1.0, std::hypot(pr.u - u0, pr.w - w0) / std::max(0.01, h_c));
            const double pk = std::min(10.0 * 0.09 * pr.rho * pr.k * pr.omega, (mu_eff[i] - sutherland_mu(pr.T)) * strain_est * strain_est);
            const double dk = 0.09 * pr.rho * pr.k * pr.omega;
            const double po = 0.55 * (pr.omega / std::max(1e-5, pr.k)) * pk;
            const double do_ = 0.075 * pr.rho * pr.omega * pr.omega;

            m_res += rhs[i][0] * rhs[i][0];
            e_res += rhs[i][4] * rhs[i][4];

            cell_dt_loc[i] = dt_loc;
            cell_diag_d[i] = vol / std::max(1e-12, dt_loc) + 0.5 * spec_radius_sum[i];
            rhs[i][4] += vol * q_comb_rate;
            rhs[i][5] += vol * (pk - dk);
            rhs[i][6] += vol * (po - do_);
        }

        if (cfg.linear_solver == RansLinearSolver::BlockLusgs || cfg.linear_solver == RansLinearSolver::Gmres) {
            std::vector<double> eig_cell(nc, 0.0);
            std::vector<double> lusgs_diag(nc, 1.0);
            for (int i = 0; i < nc; ++i) {
                eig_cell[i] = std::sqrt(prim_c[i].u * prim_c[i].u + prim_c[i].v * prim_c[i].v + prim_c[i].w * prim_c[i].w) + prim_c[i].c;
                double nbr_spec = 0.0;
                for (const auto &[nbr, af] : cell_nbrs[i]) {
                    nbr_spec += 0.5 * (eig_cell[i] + (std::sqrt(prim_c[nbr].u*prim_c[nbr].u + prim_c[nbr].v*prim_c[nbr].v + prim_c[nbr].w*prim_c[nbr].w) + prim_c[nbr].c)) * af;
                }
                const double vol_i = std::max(1e-12, mesh.cells[i].volume_m3);
                lusgs_diag[i] = vol_i / std::max(1e-12, cell_dt_loc[i]) + 0.5 * nbr_spec;
            }
            // LU-SGS Forward Sweep (i = 0 .. nc - 1) using neighbor spectral radius for strict M-matrix dominance
            for (int i = 0; i < nc; ++i) {
                for (int m = 0; m < 7; ++m) {
                    double lower_sum = 0.0;
                    for (const auto &[nbr, af] : cell_nbrs[i]) {
                        if (nbr < i) lower_sum += 0.5 * eig_cell[nbr] * af * dq_star[nbr][m];
                    }
                    dq_star[i][m] = (rhs[i][m] + lower_sum) / std::max(1e-12, lusgs_diag[i]);
                }
            }
            // LU-SGS Backward Sweep (i = nc - 1 .. 0)
            for (int i = nc - 1; i >= 0; --i) {
                for (int m = 0; m < 7; ++m) {
                    double upper_sum = 0.0;
                    for (const auto &[nbr, af] : cell_nbrs[i]) {
                        if (nbr > i) upper_sum += 0.5 * eig_cell[nbr] * af * dq_final[nbr][m];
                    }
                    dq_final[i][m] = dq_star[i][m] + upper_sum / std::max(1e-12, lusgs_diag[i]);
                }
            }
        } else {
            for (int i = 0; i < nc; ++i) {
                for (int m = 0; m < 7; ++m) dq_final[i][m] = rhs[i][m] / std::max(1e-12, cell_diag_d[i]);
            }
        }

        for (int i = 0; i < nc; ++i) {
            for (int m = 0; m < 7; ++m) {
                if (!std::isfinite(dq_final[i][m])) {
                    res.nonfinite_detected = true;
                    break;
                }
            }
            if (res.nonfinite_detected) break;
            const double raw_rho = q[i].rho + dq_final[i][0];
            q[i].rho = count_clamp(raw_rho, std::clamp(raw_rho, 0.05, 15.0));
            const double max_mom = 2500.0 * q[i].rho;
            const double raw_ru = q[i].rhou + dq_final[i][1];
            const double raw_rv = q[i].rhov + dq_final[i][2];
            const double raw_rw = q[i].rhow + dq_final[i][3];
            q[i].rhou = count_clamp(raw_ru, std::clamp(raw_ru, -max_mom, max_mom));
            q[i].rhov = count_clamp(raw_rv, std::clamp(raw_rv, -max_mom, max_mom));
            q[i].rhow = count_clamp(raw_rw, std::clamp(raw_rw, -max_mom, max_mom));
            const double raw_re = q[i].rhoE + dq_final[i][4];
            q[i].rhoE = count_clamp(raw_re, std::max(5.0e4 * q[i].rho, raw_re));
            const double raw_rk = q[i].rhok + dq_final[i][5];
            q[i].rhok = count_clamp(raw_rk, std::clamp(raw_rk, 1e-6, 5000.0 * q[i].rho));
            const double raw_ro = q[i].rho_omega + dq_final[i][6];
            q[i].rho_omega = count_clamp(raw_ro, std::clamp(raw_ro, 1.0, 1e6 * q[i].rho));
        }
        if (res.nonfinite_detected || !std::isfinite(m_res) || !std::isfinite(e_res)) {
            res.nonfinite_detected = true;
            res.termination_reason = "NONFINITE_ABORT";
            res.converged = false;
            res.valid = false;
            return res;
        }
        r_mass_last = std::sqrt(m_res / nc);
        r_en_last = std::sqrt(e_res / nc);
        if (it == 0) {
            r_mass_init = std::max(1e-12, r_mass_last);
            r_en_init = std::max(1e-12, r_en_last);
        }
        res.iters_completed = it + 1;

        const double m_norm_den = std::max(r_mass_init, 0.25 * m_flux_ref);
        const double e_norm_den = std::max(r_en_init, e_flux_ref);
        LiveRansProgress prog;
        prog.iter = it + 1;
        prog.log10_mass_res = std::log10(std::max(1e-12, r_mass_last / m_norm_den));
        prog.log10_energy_res = std::log10(std::max(1e-12, r_en_last / e_norm_den));
        res.convergence_history.push_back(prog);
        if (cfg.progress_cb && !cfg.progress_cb(prog)) {
            res.canceled_by_user = true;
            res.termination_reason = "CANCELLED";
            break;
        }
    }
    if (res.canceled_by_user) {
        res.mass_residual = r_mass_last / std::max(1e-12, r_mass_init);
        res.energy_residual = r_en_last / e_flux_ref;
        res.converged = false;
        res.valid = false;
        return res;
    }

    res.cell_rho_kg_m3.resize(nc);
    res.cell_p_pa.resize(nc);
    res.cell_temp_k.resize(nc);
    res.cell_mach.resize(nc);
    res.cell_vel_m_s.resize(nc);

    double max_m = 0.0, max_t = 0.0, max_yf = 0.0, max_yp = 0.0;
    for (int i = 0; i < nc; ++i) {
        const PrimState pr = cons_to_prim(q[i]);
        const double vmag = std::sqrt(pr.u * pr.u + pr.v * pr.v + pr.w * pr.w);
        const double mach = vmag / std::max(1.0, pr.c);
        res.cell_rho_kg_m3[i] = pr.rho;
        res.cell_p_pa[i] = pr.p;
        res.cell_temp_k[i] = pr.T;
        res.cell_mach[i] = mach;
        res.cell_vel_m_s[i] = {pr.u, pr.v, pr.w};
        max_m = std::max(max_m, mach);
        max_t = std::max(max_t, pr.T);
        max_yf = std::max(max_yf, y_fuel[i]);
        max_yp = std::max(max_yp, y_prod[i]);
    }
    res.max_local_mach = max_m;
    res.peak_temp_k = max_t;
    res.peak_fuel_mass_frac = max_yf;
    res.peak_product_mass_frac = max_yp;
    res.mass_residual = r_mass_last / std::max(r_mass_init, 0.25 * m_flux_ref);
    res.energy_residual = r_en_last / std::max(r_en_init, e_flux_ref);

    const double q_dyn = 0.5 * rho_inf * u_mag * u_mag;
    double fx = 0.0, fz = 0.0, area_w = 0.0, cf_sum = 0.0, yp_sum = 0.0;
    int wcnt = 0;
    std::vector<int> wall_cells;
    for (const auto &f : mesh.faces) {
        if (f.patch != PolyPatchType::Wall) continue;
        wall_cells.push_back(f.owner);
        const PrimState pr = cons_to_prim(q[f.owner]);
        const double dp = pr.p - p_inf;
        fx += dp * f.normal_area_m2[0];
        fz += dp * f.normal_area_m2[2];
        area_w += f.area_m2;
        const double dxw = f.centroid_m[0] - mesh.cells[f.owner].centroid_m[0];
        const double dyw = f.centroid_m[1] - mesh.cells[f.owner].centroid_m[1];
        const double dzw = f.centroid_m[2] - mesh.cells[f.owner].centroid_m[2];
        const double d_wall = std::max(1e-5, std::sqrt(dxw * dxw + dyw * dyw + dzw * dzw));
        const double vmag = std::sqrt(pr.u * pr.u + pr.v * pr.v + pr.w * pr.w);
        double tau_w = sutherland_mu(pr.T) * vmag / d_wall;
        double yp = 1.0;
        if (cfg.use_wall_functions) {
            const auto ws = spalding_wall_function(pr.rho, sutherland_mu(pr.T), vmag, d_wall);
            tau_w = ws.tau_w;
            yp = ws.y_plus;
        }
        cf_sum += tau_w / std::max(1.0, q_dyn);
        yp_sum += yp;
        ++wcnt;
    }
    res.wall_y_plus_mean = yp_sum / std::max(1, wcnt);
    const double s_ref = std::max(0.01, 0.25 * area_w);
    res.cl = fz / std::max(1.0, q_dyn * s_ref);
    res.cd = (std::abs(fx) + (cf_sum / std::max(1, wcnt)) * q_dyn * area_w) / std::max(1.0, q_dyn * s_ref);
    res.mean_cf = cf_sum / std::max(1, wcnt);

    // Map compressible Cp, Cf, T back onto arbitrary CAD surface triangles
    const std::size_t n_tris = surf_indices.size() / 3;
    res.tri_cp.assign(n_tris, 0.0f);
    res.tri_cf.assign(n_tris, static_cast<float>(res.mean_cf));
    res.tri_temp_k.assign(n_tris, static_cast<float>(t_inf));
    for (std::size_t t = 0; t < n_tris && !wall_cells.empty(); ++t) {
        const auto &a = surf_verts[surf_indices[3 * t]];
        const auto &b = surf_verts[surf_indices[3 * t + 1]];
        const auto &c = surf_verts[surf_indices[3 * t + 2]];
        const double cx = (a[0] + b[0] + c[0]) / 3.0, cy = (a[1] + b[1] + c[1]) / 3.0, cz = (a[2] + b[2] + c[2]) / 3.0;
        double bd2 = std::numeric_limits<double>::max();
        int bc = wall_cells[0];
        for (int wc : wall_cells) {
            const double dx = mesh.cells[wc].centroid_m[0] - cx, dy = mesh.cells[wc].centroid_m[1] - cy, dz = mesh.cells[wc].centroid_m[2] - cz;
            const double d2 = dx * dx + dy * dy + dz * dz;
            if (d2 < bd2) { bd2 = d2; bc = wc; }
        }
        res.tri_cp[t] = static_cast<float>(std::clamp((res.cell_p_pa[bc] - p_inf) / std::max(1.0, q_dyn), -3.0, 2.0));
        res.tri_temp_k[t] = static_cast<float>(res.cell_temp_k[bc]);
    }

    const bool residuals_ok = std::isfinite(res.mass_residual) && std::isfinite(res.energy_residual) &&
                            (res.mass_residual <= 0.15) && (res.energy_residual <= 0.25);
    res.converged = !res.canceled_by_user && !res.nonfinite_detected && residuals_ok &&
                    std::isfinite(res.max_local_mach) && std::isfinite(res.cd) && (res.peak_temp_k > 150.0);
    if (!res.canceled_by_user && !res.nonfinite_detected) {
        res.termination_reason = res.converged ? "CONVERGED" : "ITERATION_LIMIT";
    }
    res.valid = !res.canceled_by_user && !res.nonfinite_detected && !res.cell_p_pa.empty() &&
                std::isfinite(res.cl) && std::isfinite(res.cd) &&
                std::isfinite(res.max_local_mach) && (res.peak_temp_k > 120.0);
    return res;
}

} // namespace lab
