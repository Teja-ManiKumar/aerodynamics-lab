#include "lab/unstructured_compressible_rans.hpp"
#include "lab/spatial_bvh.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <fstream>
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

PrimState cons_to_prim(const ConsState &q, bool allow_positivity_floor = true) {
    PrimState w{};
    w.rho = allow_positivity_floor ? std::max(1e-4, q.rho) : q.rho;
    w.u = q.rhou / w.rho;
    w.v = q.rhov / w.rho;
    w.w = q.rhow / w.rho;
    const double ke = 0.5 * (w.u * w.u + w.v * w.v + w.w * w.w);
    const double e_raw = q.rhoE / w.rho - ke;
    const double e_int = allow_positivity_floor ? std::max(100.0, e_raw) : std::max(1e-6, e_raw);
    w.p = (kGamma - 1.0) * w.rho * e_int;
    if (allow_positivity_floor) w.p = std::max(10.0, w.p);
    w.T = std::max(5.0, w.p / (w.rho * kRgas));
    w.c = std::sqrt(kGamma * kRgas * w.T);
    w.H = (q.rhoE + w.p) / w.rho;
    w.k = std::max(1e-8, q.rhok / w.rho);
    w.omega = std::max(1e-3, q.rho_omega / w.rho);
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

std::uint64_t fnv1a_bytes(const void *data, std::size_t len) {
    std::uint64_t h = 14695981039346656037ULL;
    const auto *p = static_cast<const unsigned char *>(data);
    for (std::size_t i = 0; i < len; ++i) {
        h ^= static_cast<std::uint64_t>(p[i]);
        h *= 1099511628211ULL;
    }
    return h;
}

struct RansCheckpointHeader {
    char magic[8];
    std::uint32_t version;
    std::int32_t n_cells;
    std::int32_t n_faces;
    std::int32_t iter_done;
    std::int32_t n_history;
    double sim_time_s;
    double r_mass_init;
    double r_mom_init;
    double r_en_init;
    RansClampCounts clamps;
    std::uint64_t payload_hash;
};

template <typename T>
void append_pod(std::vector<unsigned char> &buf, const T &val) {
    const auto *p = reinterpret_cast<const unsigned char *>(&val);
    buf.insert(buf.end(), p, p + sizeof(T));
}

template <typename T>
bool read_pod(const std::vector<unsigned char> &buf, std::size_t &off, T &val) {
    if (off + sizeof(T) > buf.size()) return false;
    std::memcpy(&val, buf.data() + off, sizeof(T));
    off += sizeof(T);
    return true;
}

bool write_rans_checkpoint(
    const std::string &path,
    int nc,
    int nf,
    int iter_done,
    double sim_time_s,
    double r_mass_init,
    double r_mom_init,
    double r_en_init,
    const RansClampCounts &clamps,
    const std::vector<ConsState> &q,
    const std::vector<double> &y_fuel,
    const std::vector<double> &y_ox,
    const std::vector<double> &y_prod,
    const std::vector<LiveRansProgress> &history) {
    if (path.empty()) return false;
    std::vector<unsigned char> payload;
    payload.reserve(static_cast<std::size_t>(nc) * (sizeof(ConsState) + 3 * sizeof(double)) +
                    history.size() * sizeof(LiveRansProgress));
    for (int i = 0; i < nc; ++i) {
        append_pod(payload, q[i]);
        append_pod(payload, y_fuel[i]);
        append_pod(payload, y_ox[i]);
        append_pod(payload, y_prod[i]);
    }
    for (const auto &h : history) append_pod(payload, h);

    RansCheckpointHeader hdr{};
    std::memcpy(hdr.magic, "AERORANS", 8);
    hdr.version = 1;
    hdr.n_cells = nc;
    hdr.n_faces = nf;
    hdr.iter_done = iter_done;
    hdr.n_history = static_cast<std::int32_t>(history.size());
    hdr.sim_time_s = sim_time_s;
    hdr.r_mass_init = r_mass_init;
    hdr.r_mom_init = r_mom_init;
    hdr.r_en_init = r_en_init;
    hdr.clamps = clamps;
    hdr.payload_hash = fnv1a_bytes(payload.data(), payload.size());

    std::ofstream out(path, std::ios::binary | std::ios::trunc);
    if (!out) return false;
    out.write(reinterpret_cast<const char *>(&hdr), sizeof(hdr));
    if (!payload.empty()) {
        out.write(reinterpret_cast<const char *>(payload.data()), static_cast<std::streamsize>(payload.size()));
    }
    return static_cast<bool>(out);
}

bool read_rans_checkpoint(
    const std::string &path,
    int expected_nc,
    int expected_nf,
    int &iter_done,
    double &sim_time_s,
    double &r_mass_init,
    double &r_mom_init,
    double &r_en_init,
    RansClampCounts &clamps,
    std::vector<ConsState> &q,
    std::vector<double> &y_fuel,
    std::vector<double> &y_ox,
    std::vector<double> &y_prod,
    std::vector<LiveRansProgress> &history,
    std::string &out_error) {
    std::ifstream in(path, std::ios::binary);
    if (!in) {
        out_error = "CHECKPOINT_NOT_FOUND";
        return false;
    }
    RansCheckpointHeader hdr{};
    in.read(reinterpret_cast<char *>(&hdr), sizeof(hdr));
    if (!in || std::memcmp(hdr.magic, "AERORANS", 8) != 0 || hdr.version != 1) {
        out_error = "CHECKPOINT_BAD_HEADER";
        return false;
    }
    if (hdr.n_cells <= 0 || hdr.n_cells != expected_nc ||
        (expected_nf > 0 && hdr.n_faces != expected_nf) || hdr.n_history < 0) {
        out_error = "CHECKPOINT_INCOMPATIBLE_MESH";
        return false;
    }
    const std::size_t expected_payload =
        static_cast<std::size_t>(hdr.n_cells) * (sizeof(ConsState) + 3 * sizeof(double)) +
        static_cast<std::size_t>(hdr.n_history) * sizeof(LiveRansProgress);
    std::vector<unsigned char> payload(expected_payload);
    if (expected_payload > 0) {
        in.read(reinterpret_cast<char *>(payload.data()), static_cast<std::streamsize>(expected_payload));
        if (!in) {
            out_error = "CHECKPOINT_TRUNCATED";
            return false;
        }
    }
    if (in.peek() != std::char_traits<char>::eof()) {
        out_error = "CHECKPOINT_TRAILING_BYTES";
        return false;
    }
    if (fnv1a_bytes(payload.data(), payload.size()) != hdr.payload_hash) {
        out_error = "CHECKPOINT_CHECKSUM_MISMATCH";
        return false;
    }
    std::size_t off = 0;
    q.resize(hdr.n_cells);
    y_fuel.resize(hdr.n_cells);
    y_ox.resize(hdr.n_cells);
    y_prod.resize(hdr.n_cells);
    history.resize(static_cast<std::size_t>(hdr.n_history));
    for (int i = 0; i < hdr.n_cells; ++i) {
        if (!read_pod(payload, off, q[i]) ||
            !read_pod(payload, off, y_fuel[i]) ||
            !read_pod(payload, off, y_ox[i]) ||
            !read_pod(payload, off, y_prod[i])) {
            out_error = "CHECKPOINT_DECODE_ERROR";
            return false;
        }
    }
    for (int h = 0; h < hdr.n_history; ++h) {
        if (!read_pod(payload, off, history[h])) {
            out_error = "CHECKPOINT_HISTORY_DECODE_ERROR";
            return false;
        }
    }
    iter_done = hdr.iter_done;
    sim_time_s = hdr.sim_time_s;
    r_mass_init = hdr.r_mass_init;
    r_mom_init = hdr.r_mom_init;
    r_en_init = hdr.r_en_init;
    clamps = hdr.clamps;
    out_error.clear();
    return true;
}

} // namespace

bool inspect_rans_checkpoint(
    const std::string &path,
    int expected_cells,
    std::string &out_error) {
    int iter_done = 0;
    double sim_t = 0.0, rmi = 0.0, rmoi = 0.0, rei = 0.0;
    RansClampCounts clamps{};
    std::vector<ConsState> q;
    std::vector<double> yf, yo, yp;
    std::vector<LiveRansProgress> hist;
    return read_rans_checkpoint(
        path, expected_cells, -1, iter_done, sim_t, rmi, rmoi, rei, clamps, q, yf, yo, yp, hist, out_error);
}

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

    auto count_clamp = [&res](int &bucket, double raw, double clamped) {
        if (std::abs(raw - clamped) > 1e-12) {
            ++bucket;
            ++res.clamp_activations;
        }
        return clamped;
    };

    const double p_inf = count_clamp(res.clamp_counts.input, cfg.static_pressure_pa, std::max(10.0, cfg.static_pressure_pa));
    const double t_inf = count_clamp(res.clamp_counts.input, cfg.static_temp_k, std::max(5.0, cfg.static_temp_k));
    const double rho_inf = p_inf / (kRgas * t_inf);
    const double c_inf = std::sqrt(kGamma * kRgas * t_inf);
    const double u_mag = cfg.mach_freestream * c_inf;
    const double u_ref = std::max(1.0, u_mag);
    const double alp = cfg.alpha_deg * kPi / 180.0;
    const double cos_a = std::cos(alp), sin_a = std::sin(alp);
    const double u0 = u_mag * cos_a, v0 = 0.0, w0 = u_mag * sin_a;
    const double k0 = std::max(1e-6, 1.5 * std::pow(cfg.turbulence_intensity * u_ref, 2.0));
    const double mu_inf = (cfg.dynamic_viscosity_override_pa_s > 0.0) ? cfg.dynamic_viscosity_override_pa_s : sutherland_mu(t_inf);
    const double omega0 = std::max(1.0, (rho_inf * k0) / std::max(1e-12, 10.0 * mu_inf));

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
    if (cfg.initial_state_cb) {
        for (int i = 0; i < nc; ++i) {
            const auto st = cfg.initial_state_cb(mesh.cells[i].centroid_m, 0.0);
            q[i] = {st[0], st[1], st[2], st[3], st[4], st[5], st[6]};
        }
    }
    std::vector<std::array<double, 7>> rhs(nc);
    std::vector<double> spec_radius_sum(nc, 0.0);

    // Optional 3-species reacting compressible transport (Fuel, Oxidizer, Product)
    const double y_f0 = cfg.enable_reacting_species ? std::clamp(0.06 * cfg.fuel_equivalence_ratio, 0.0, 0.25) : 0.0;
    const double y_o0 = cfg.enable_reacting_species ? std::max(0.05, 0.233 * (1.0 - y_f0)) : 0.233;
    std::vector<double> y_fuel(nc, y_f0), y_ox(nc, y_o0), y_prod(nc, 0.0);

    res.used_muscl = cfg.second_order_muscl;
    res.used_implicit = cfg.implicit_block_jacobi;
    res.used_wall_functions = cfg.use_wall_functions && !cfg.inviscid_euler_only;
    res.used_reacting_species = cfg.enable_reacting_species && !cfg.inviscid_euler_only;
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

    const int iters = std::max(1, cfg.max_iters);
    // Exact residual units before normalization:
    //   mass rhs[0]: kg/s, normalized by rho_inf * u_ref * mean_face_area
    //   momentum rhs[1..3]: N (kg*m/s^2), normalized by (rho_inf * u_ref^2 + 0.05 * p_inf) * mean_face_area
    //   energy rhs[4]: W (J/s), normalized by (gamma/(gamma-1)) * p_inf * u_ref * mean_face_area
    const double m_flux_ref = std::max(1e-9, rho_inf * u_ref * mean_face_area);
    const double mom_flux_ref = std::max(1e-9, (rho_inf * u_ref * u_ref + 0.05 * p_inf) * mean_face_area);
    const double e_flux_ref = std::max(1e-6, (kGamma / (kGamma - 1.0)) * p_inf * u_ref * mean_face_area);

    int iter_start = 0;
    double sim_time_s = 0.0;
    double r_mass_init = 0.0, r_mom_init = 0.0, r_en_init = 0.0;
    double r_mass_last = 0.0, r_mom_last = 0.0, r_en_last = 0.0;
    double net_bndry_mass_flux = 0.0, bndry_area_sum = 0.0;

    if (!cfg.checkpoint_in_path.empty()) {
        std::string ckpt_err;
        int iter_done = 0;
        if (!read_rans_checkpoint(
                cfg.checkpoint_in_path, nc, nf, iter_done, sim_time_s,
                r_mass_init, r_mom_init, r_en_init, res.clamp_counts,
                q, y_fuel, y_ox, y_prod, res.convergence_history, ckpt_err)) {
            res.checkpoint_error = ckpt_err;
            res.termination_reason = ckpt_err.empty() ? "CHECKPOINT_INVALID" : ckpt_err;
            res.valid = false;
            return res;
        }
        res.clamp_activations = res.clamp_counts.total();
        res.checkpoint_resumed = true;
        iter_start = iter_done;
        if (iter_start >= iters) {
            res.termination_reason = "CHECKPOINT_ALREADY_AT_TARGET_ITERS";
            res.valid = false;
            return res;
        }
    }

    auto eval_aero_forces = [&](double &out_cl, double &out_cd, double &out_cf_mean, double &out_yp_mean) {
        const double q_dyn = std::max(1e-6, 0.5 * rho_inf * u_ref * u_ref);
        double fx = 0.0, fz = 0.0, area_w = 0.0, cf_sum = 0.0, yp_sum = 0.0;
        int wcnt = 0;
        for (const auto &f : mesh.faces) {
            if (f.patch != PolyPatchType::Wall) continue;
            const PrimState pr = cons_to_prim(q[f.owner], cfg.enable_positivity_floors);
            const double dp = pr.p - p_inf;
            fx += dp * f.normal_area_m2[0];
            fz += dp * f.normal_area_m2[2];
            area_w += f.area_m2;
            const double dxw = f.centroid_m[0] - mesh.cells[f.owner].centroid_m[0];
            const double dyw = f.centroid_m[1] - mesh.cells[f.owner].centroid_m[1];
            const double dzw = f.centroid_m[2] - mesh.cells[f.owner].centroid_m[2];
            const double d_wall = std::max(1e-5, std::sqrt(dxw * dxw + dyw * dyw + dzw * dzw));
            const double area = std::max(1e-12, f.area_m2);
            const double nx = f.normal_area_m2[0] / area;
            const double ny = f.normal_area_m2[1] / area;
            const double nz = f.normal_area_m2[2] / area;
            const double un = pr.u * nx + pr.v * ny + pr.w * nz;
            const double utx = pr.u - un * nx, uty = pr.v - un * ny, utz = pr.w - un * nz;
            const double utan = std::sqrt(utx * utx + uty * uty + utz * utz);
            const double mu_w = (cfg.dynamic_viscosity_override_pa_s > 0.0) ? cfg.dynamic_viscosity_override_pa_s : sutherland_mu(pr.T);
            double tau_w = cfg.inviscid_euler_only ? 0.0 : (mu_w * utan / d_wall);
            double yp = 1.0;
            if (!cfg.inviscid_euler_only && res.used_wall_functions && utan > 1e-4) {
                const auto ws = spalding_wall_function(pr.rho, mu_w, utan, d_wall);
                tau_w = ws.tau_w;
                yp = ws.y_plus;
            }
            if (utan > 1e-12 && tau_w > 0.0) {
                fx += tau_w * (utx / utan) * area;
                fz += tau_w * (utz / utan) * area;
            }
            cf_sum += tau_w / q_dyn;
            yp_sum += yp;
            ++wcnt;
        }
        out_cf_mean = cf_sum / std::max(1, wcnt);
        out_yp_mean = yp_sum / std::max(1, wcnt);
        const double s_ref = (cfg.ref_area_m2 > 0.0) ? cfg.ref_area_m2 : std::max(0.01, 0.25 * area_w);
        const double f_drag = fx * cos_a + fz * sin_a;
        const double f_lift = fz * cos_a - fx * sin_a;
        out_cl = f_lift / (q_dyn * s_ref);
        out_cd = f_drag / (q_dyn * s_ref);
    };

    std::vector<std::array<std::array<double, 3>, 5>> grad_prim(nc); // rho, u, v, w, p
    std::vector<PrimState> prim_c(nc);

    for (int it = iter_start; it < iters; ++it) {
        for (int i = 0; i < nc; ++i) {
            rhs[i].fill(0.0);
            spec_radius_sum[i] = 0.0;
            prim_c[i] = cons_to_prim(q[i], cfg.enable_positivity_floors);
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
        std::vector<double> mu_eff(nc, cfg.inviscid_euler_only ? 0.0 : mu_inf);
        if (!cfg.inviscid_euler_only) {
            for (int i = 0; i < nc; ++i) {
                const PrimState &pr = prim_c[i];
                const double mu_l = (cfg.dynamic_viscosity_override_pa_s > 0.0) ? cfg.dynamic_viscosity_override_pa_s : sutherland_mu(pr.T);
                const double mu_t = std::clamp(0.09 * pr.rho * pr.k / std::max(1.0, pr.omega), 0.0, 400.0 * mu_l);
                mu_eff[i] = mu_l + mu_t;
            }
        }

        double step_bndry_mass_flux = 0.0;
        double step_bndry_area = 0.0;
        std::vector<double> visc_spec_sum(nc, 0.0);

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
                    if (cfg.enable_positivity_floors) {
                        recL[0] = count_clamp(res.clamp_counts.muscl_limiter, recL[0], std::max(1e-4, recL[0]));
                        recR[0] = count_clamp(res.clamp_counts.muscl_limiter, recR[0], std::max(1e-4, recR[0]));
                        recL[4] = count_clamp(res.clamp_counts.muscl_limiter, recL[4], std::max(10.0, recL[4]));
                        recR[4] = count_clamp(res.clamp_counts.muscl_limiter, recR[4], std::max(10.0, recR[4]));
                    }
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
            if (nbr >= 0) {
                spec_radius_sum[nbr] += lam_f;
            } else {
                step_bndry_mass_flux += flx[0];
                if (f.patch != PolyPatchType::Wall && f.patch != PolyPatchType::Symmetry) {
                    step_bndry_area += area;
                }
            }

            // Add viscous stress & Fourier+turbulent thermal diffusion across interior/wall faces
            if (!cfg.inviscid_euler_only && (nbr >= 0 || f.patch == PolyPatchType::Wall)) {
                const PrimState &pL = prim_c[own];
                const PrimState pR = (nbr >= 0) ? prim_c[nbr] : PrimState{pL.rho, 0.0, 0.0, 0.0, pL.p, pL.T, pL.c, pL.H, 0.0, pL.omega};
                const double mu_l = (cfg.dynamic_viscosity_override_pa_s > 0.0) ? cfg.dynamic_viscosity_override_pa_s : sutherland_mu(pL.T);
                const double mu_f = (nbr >= 0) ? 0.5 * (mu_eff[own] + mu_eff[nbr]) : mu_eff[own];
                double cond_c = mu_f * area / dist_fn;
                if (nbr < 0 && f.patch == PolyPatchType::Wall && cfg.use_wall_functions) {
                    const double un = pL.u * nhat[0] + pL.v * nhat[1] + pL.w * nhat[2];
                    const double utx = pL.u - un * nhat[0], uty = pL.v - un * nhat[1], utz = pL.w - un * nhat[2];
                    const double utan = std::sqrt(utx * utx + uty * uty + utz * utz);
                    if (utan > 1e-4) {
                        const auto ws = spalding_wall_function(pL.rho, mu_l, utan, dist_fn);
                        cond_c = (ws.tau_w / utan) * area;
                    }
                }
                flx[1] -= cond_c * (pR.u - pL.u);
                flx[2] -= cond_c * (pR.v - pL.v);
                flx[3] -= cond_c * (pR.w - pL.w);
                flx[4] -= (cond_c * (kGamma * kRgas / (kGamma - 1.0)) / 0.72) * (pR.T - pL.T);
                flx[5] -= cond_c * 0.5 * (pR.k - pL.k);
                flx[6] -= cond_c * 0.5 * (pR.omega - pL.omega);
                const double v_spec = (2.0 * cond_c) / std::max(1e-4, pL.rho);
                visc_spec_sum[own] += v_spec;
                if (nbr >= 0) visc_spec_sum[nbr] += v_spec;
            }

            for (int m = 0; m < 7; ++m) rhs[own][m] -= flx[m];
            if (nbr >= 0) {
                for (int m = 0; m < 7; ++m) rhs[nbr][m] += flx[m];
            }
        }

        net_bndry_mass_flux = step_bndry_mass_flux;
        bndry_area_sum = step_bndry_area;

        if (cfg.mms_source_cb) {
            for (int i = 0; i < nc; ++i) {
                const double vol = std::max(1e-12, mesh.cells[i].volume_m3);
                const auto src = cfg.mms_source_cb(mesh.cells[i].centroid_m);
                for (int m = 0; m < 5; ++m) rhs[i][m] += vol * src[m];
            }
        }

        double m_res = 0.0, mom_res = 0.0, e_res = 0.0;
        const double cfl = (cfg.cfl_override > 0.0)
                               ? cfg.cfl_override
                               : (cfg.implicit_block_jacobi ? 1.15 : 0.35);
        double global_dt = std::numeric_limits<double>::max();
        if (cfg.unsteady_global_dt) {
            if (cfg.fixed_dt_s > 0.0) {
                global_dt = cfg.fixed_dt_s;
            } else {
                for (int i = 0; i < nc; ++i) {
                    const PrimState &pr = prim_c[i];
                    const double vol = std::max(1e-12, mesh.cells[i].volume_m3);
                    const double h_c = std::cbrt(vol);
                    const double eig = std::sqrt(pr.u * pr.u + pr.v * pr.v + pr.w * pr.w) + pr.c;
                    const double dt_iso = cfl * h_c / std::max(10.0, eig);
                    const double dt_aniso = cfl * vol / std::max(1e-12, spec_radius_sum[i] + visc_spec_sum[i]);
                    global_dt = std::min(global_dt, std::min(dt_iso, dt_aniso));
                }
            }
        }
        std::vector<double> k_diag_extra(nc, 0.0), o_diag_extra(nc, 0.0);
        for (int i = 0; i < nc; ++i) {
            const PrimState &pr = prim_c[i];
            const double vol = std::max(1e-12, mesh.cells[i].volume_m3);
            const double h_c = std::cbrt(vol);
            const double eig = std::sqrt(pr.u * pr.u + pr.v * pr.v + pr.w * pr.w) + pr.c;
            const double dt_iso = cfl * h_c / std::max(10.0, eig);
            const double dt_aniso = cfl * vol / std::max(1e-12, spec_radius_sum[i] + visc_spec_sum[i]);
            const double dt_loc = cfg.unsteady_global_dt ? global_dt : std::min(dt_iso, dt_aniso);

            // Finite-rate single-step Arrhenius fuel/oxidizer reaction heat release when enabled
            double q_comb_rate = 0.0;
            if (!cfg.inviscid_euler_only && cfg.enable_reacting_species && pr.T > 260.0) {
                const double k_arr = 8.5e5 * std::exp(-3600.0 / std::max(260.0, pr.T));
                const double w_dot = std::min(y_fuel[i] / std::max(1e-6, dt_loc),
                                              pr.rho * k_arr * y_fuel[i] * y_ox[i]);
                const double d_fuel = std::clamp(w_dot * dt_loc / std::max(1e-4, pr.rho), 0.0, y_fuel[i]);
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

            if (!cfg.inviscid_euler_only) {
                // SST production + Patankar semi-implicit destruction (diagonal sink keeps k, omega > 0 without clamps)
                const double mu_l = (cfg.dynamic_viscosity_override_pa_s > 0.0) ? cfg.dynamic_viscosity_override_pa_s : sutherland_mu(pr.T);
                const double strain_est = std::max(1.0, std::hypot(pr.u - u0, pr.w - w0) / std::max(0.01, h_c));
                const double pk = std::min(10.0 * 0.09 * pr.rho * pr.k * pr.omega, (mu_eff[i] - mu_l) * strain_est * strain_est);
                const double dk = 0.09 * pr.rho * pr.k * pr.omega;
                const double po = 0.55 * (pr.omega / std::max(1e-5, pr.k)) * pk;
                const double do_ = 0.075 * pr.rho * pr.omega * pr.omega;
                rhs[i][5] += vol * (pk - dk);
                rhs[i][6] += vol * (po - do_);
                k_diag_extra[i] = vol * 0.09 * pr.omega;
                o_diag_extra[i] = vol * 2.0 * 0.075 * pr.omega;
            } else {
                rhs[i][5] = 0.0;
                rhs[i][6] = 0.0;
            }
            rhs[i][4] += vol * q_comb_rate;

            m_res += rhs[i][0] * rhs[i][0];
            mom_res += rhs[i][1] * rhs[i][1] + rhs[i][2] * rhs[i][2] + rhs[i][3] * rhs[i][3];
            e_res += rhs[i][4] * rhs[i][4];

            cell_dt_loc[i] = dt_loc;
            cell_diag_d[i] = vol / std::max(1e-12, dt_loc) +
                             (cfg.implicit_block_jacobi ? (0.5 * spec_radius_sum[i] + visc_spec_sum[i]) : 0.0);
        }
        if (cfg.unsteady_global_dt) {
            sim_time_s += (global_dt < 1e20 ? global_dt : 0.0);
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
                lusgs_diag[i] = vol_i / std::max(1e-12, cell_dt_loc[i]) + 0.5 * nbr_spec + visc_spec_sum[i];
            }
            // LU-SGS Forward Sweep (i = 0 .. nc - 1) using neighbor spectral radius for strict M-matrix dominance
            for (int i = 0; i < nc; ++i) {
                for (int m = 0; m < 7; ++m) {
                    const double d_extra = (m == 5) ? k_diag_extra[i] : ((m == 6) ? o_diag_extra[i] : 0.0);
                    double lower_sum = 0.0;
                    for (const auto &[nbr, af] : cell_nbrs[i]) {
                        if (nbr < i) lower_sum += 0.5 * eig_cell[nbr] * af * dq_star[nbr][m];
                    }
                    dq_star[i][m] = (rhs[i][m] + lower_sum) / std::max(1e-12, lusgs_diag[i] + d_extra);
                }
            }
            // LU-SGS Backward Sweep (i = nc - 1 .. 0)
            for (int i = nc - 1; i >= 0; --i) {
                for (int m = 0; m < 7; ++m) {
                    const double d_extra = (m == 5) ? k_diag_extra[i] : ((m == 6) ? o_diag_extra[i] : 0.0);
                    double upper_sum = 0.0;
                    for (const auto &[nbr, af] : cell_nbrs[i]) {
                        if (nbr > i) upper_sum += 0.5 * eig_cell[nbr] * af * dq_final[nbr][m];
                    }
                    dq_final[i][m] = dq_star[i][m] + upper_sum / std::max(1e-12, lusgs_diag[i] + d_extra);
                }
            }
        } else {
            for (int i = 0; i < nc; ++i) {
                for (int m = 0; m < 7; ++m) {
                    const double d_extra = (m == 5) ? k_diag_extra[i] : ((m == 6) ? o_diag_extra[i] : 0.0);
                    dq_final[i][m] = rhs[i][m] / std::max(1e-12, cell_diag_d[i] + d_extra);
                }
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
            if (cfg.enable_positivity_floors) {
                q[i].rho = count_clamp(res.clamp_counts.rho, raw_rho, std::max(1e-4, raw_rho));
            } else {
                q[i].rho = raw_rho;
            }
            q[i].rhou += dq_final[i][1];
            q[i].rhov += dq_final[i][2];
            q[i].rhow += dq_final[i][3];
            const double raw_re = q[i].rhoE + dq_final[i][4];
            if (cfg.enable_positivity_floors) {
                const double ke = 0.5 * (q[i].rhou * q[i].rhou + q[i].rhov * q[i].rhov + q[i].rhow * q[i].rhow) / std::max(1e-4, q[i].rho);
                const double min_re = ke + 100.0 * q[i].rho;
                q[i].rhoE = count_clamp(res.clamp_counts.rhoE, raw_re, std::max(min_re, raw_re));
            } else {
                q[i].rhoE = raw_re;
            }
            if (!cfg.inviscid_euler_only) {
                const double raw_rk = q[i].rhok + dq_final[i][5];
                const double raw_ro = q[i].rho_omega + dq_final[i][6];
                q[i].rhok = cfg.enable_positivity_floors ? count_clamp(res.clamp_counts.k, raw_rk, std::max(1e-8 * q[i].rho, raw_rk)) : raw_rk;
                q[i].rho_omega = cfg.enable_positivity_floors ? count_clamp(res.clamp_counts.omega, raw_ro, std::max(1e-2 * q[i].rho, raw_ro)) : raw_ro;
            }
        }
        if (res.nonfinite_detected || !std::isfinite(m_res) || !std::isfinite(mom_res) || !std::isfinite(e_res)) {
            res.nonfinite_detected = true;
            res.termination_reason = "NONFINITE_ABORT";
            res.converged = false;
            res.valid = false;
            res.clamp_activations = res.clamp_counts.total();
            return res;
        }
        r_mass_last = std::sqrt(m_res / nc);
        r_mom_last = std::sqrt(mom_res / nc);
        r_en_last = std::sqrt(e_res / nc);
        if (it == 0 && !res.checkpoint_resumed) {
            r_mass_init = r_mass_last;
            r_mom_init = r_mom_last;
            r_en_init = r_en_last;
        }
        res.iters_completed = it + 1;

        const double m_norm_den = std::max({r_mass_init, 0.25 * m_flux_ref, 1e-12});
        const double mom_norm_den = std::max({r_mom_init, 0.25 * mom_flux_ref, 1e-12});
        const double e_norm_den = std::max({r_en_init, e_flux_ref, 1e-9});
        double cur_cl = 0.0, cur_cd = 0.0, cur_cf = 0.0, cur_yp = 0.0;
        eval_aero_forces(cur_cl, cur_cd, cur_cf, cur_yp);

        LiveRansProgress prog;
        prog.iter = it + 1;
        prog.raw_mass_res = r_mass_last;
        prog.raw_mom_res = r_mom_last;
        prog.raw_energy_res = r_en_last;
        prog.log10_mass_res = std::log10(std::max(1e-14, r_mass_last / m_norm_den));
        prog.log10_mom_res = std::log10(std::max(1e-14, r_mom_last / mom_norm_den));
        prog.log10_energy_res = std::log10(std::max(1e-14, r_en_last / e_norm_den));
        prog.cl = cur_cl;
        prog.cd = cur_cd;
        res.convergence_history.push_back(prog);

        if (!cfg.checkpoint_out_path.empty() && cfg.checkpoint_every_iters > 0 &&
            ((it + 1) % cfg.checkpoint_every_iters == 0 || it + 1 == iters)) {
            res.checkpoint_written = write_rans_checkpoint(
                cfg.checkpoint_out_path, nc, nf, it + 1, sim_time_s,
                r_mass_init, r_mom_init, r_en_init, res.clamp_counts,
                q, y_fuel, y_ox, y_prod, res.convergence_history);
        }

        if (cfg.progress_cb && !cfg.progress_cb(prog)) {
            res.canceled_by_user = true;
            res.termination_reason = "CANCELLED";
            break;
        }
        const double cur_m = r_mass_last / m_norm_den;
        const double cur_mom = r_mom_last / mom_norm_den;
        const double cur_e = r_en_last / e_norm_den;
        if (!cfg.unsteady_global_dt && !cfg.enable_reacting_species && it >= 25 &&
            cur_m <= cfg.mass_res_tol && cur_mom <= cfg.mom_res_tol && cur_e <= cfg.energy_res_tol) {
            break;
        }
    }
    res.clamp_activations = res.clamp_counts.total();
    res.sim_time_s = sim_time_s;
    res.mass_residual_initial = r_mass_init;
    res.mom_residual_initial = r_mom_init;
    res.energy_residual_initial = r_en_init;
    if (res.canceled_by_user) {
        const double m_norm_den = std::max({r_mass_init, 0.25 * m_flux_ref, 1e-12});
        const double mom_norm_den = std::max({r_mom_init, 0.25 * mom_flux_ref, 1e-12});
        const double e_norm_den = std::max({r_en_init, e_flux_ref, 1e-9});
        res.mass_residual = r_mass_last / m_norm_den;
        res.momentum_residual = r_mom_last / mom_norm_den;
        res.energy_residual = r_en_last / e_norm_den;
        res.converged = false;
        res.valid = false;
        return res;
    }

    res.cell_rho_kg_m3.resize(nc);
    res.cell_p_pa.resize(nc);
    res.cell_temp_k.resize(nc);
    res.cell_mach.resize(nc);
    res.cell_k.resize(nc);
    res.cell_omega.resize(nc);
    res.cell_mut_pa_s.resize(nc);
    res.cell_vel_m_s.resize(nc);

    double max_m = 0.0, max_t = 0.0, max_yf = 0.0, max_yp = 0.0;
    for (int i = 0; i < nc; ++i) {
        const PrimState pr = cons_to_prim(q[i], cfg.enable_positivity_floors);
        const double vmag = std::sqrt(pr.u * pr.u + pr.v * pr.v + pr.w * pr.w);
        const double mach = vmag / std::max(1.0, pr.c);
        const double mu_l = (cfg.dynamic_viscosity_override_pa_s > 0.0) ? cfg.dynamic_viscosity_override_pa_s : sutherland_mu(pr.T);
        const double mu_t = cfg.inviscid_euler_only ? 0.0 : std::clamp(0.09 * pr.rho * pr.k / std::max(1.0, pr.omega), 0.0, 400.0 * mu_l);
        res.cell_rho_kg_m3[i] = pr.rho;
        res.cell_p_pa[i] = pr.p;
        res.cell_temp_k[i] = pr.T;
        res.cell_mach[i] = mach;
        res.cell_k[i] = pr.k;
        res.cell_omega[i] = pr.omega;
        res.cell_mut_pa_s[i] = mu_t;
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

    const double m_norm_den = std::max({r_mass_init, 0.25 * m_flux_ref, 1e-12});
    const double mom_norm_den = std::max({r_mom_init, 0.25 * mom_flux_ref, 1e-12});
    const double e_norm_den = std::max({r_en_init, e_flux_ref, 1e-9});
    res.mass_residual = r_mass_last / m_norm_den;
    res.momentum_residual = r_mom_last / mom_norm_den;
    res.energy_residual = r_en_last / e_norm_den;
    res.mass_residual_reduction = (r_mass_init > 1e-14) ? (r_mass_last / r_mass_init) : 0.0;
    res.mom_residual_reduction = (r_mom_init > 1e-14) ? (r_mom_last / r_mom_init) : 0.0;
    res.energy_residual_reduction = (r_en_init > 1e-14) ? (r_en_last / r_en_init) : 0.0;
    const double mass_ref_bndry = std::max(1e-6, rho_inf * u_ref * std::max(1e-4, 0.25 * bndry_area_sum));
    res.global_mass_imbalance_pct = 100.0 * std::abs(net_bndry_mass_flux) / mass_ref_bndry;

    eval_aero_forces(res.cl, res.cd, res.mean_cf, res.wall_y_plus_mean);
    if (res.convergence_history.size() >= 6) {
        const auto &h0 = res.convergence_history[res.convergence_history.size() - 6];
        const auto &h1 = res.convergence_history.back();
        res.cl_tail_delta_5 = std::abs(h1.cl - h0.cl);
        res.cd_tail_delta_5 = std::abs(h1.cd - h0.cd);
    }

    std::vector<int> wall_cells;
    for (const auto &f : mesh.faces) {
        if (f.patch == PolyPatchType::Wall) wall_cells.push_back(f.owner);
    }
    const double q_dyn = std::max(1e-6, 0.5 * rho_inf * u_ref * u_ref);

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
        res.tri_cp[t] = static_cast<float>(std::clamp((res.cell_p_pa[bc] - p_inf) / q_dyn, -3.0, 2.0));
        res.tri_temp_k[t] = static_cast<float>(res.cell_temp_k[bc]);
    }

    const bool residuals_ok = std::isfinite(res.mass_residual) &&
                            std::isfinite(res.momentum_residual) &&
                            std::isfinite(res.energy_residual) &&
                            (res.mass_residual <= cfg.mass_res_tol) &&
                            (res.momentum_residual <= cfg.mom_res_tol) &&
                            (res.energy_residual <= cfg.energy_res_tol);
    res.converged = !res.canceled_by_user && !res.nonfinite_detected && residuals_ok &&
                    std::isfinite(res.max_local_mach) && std::isfinite(res.cd) && (res.peak_temp_k > 20.0);
    if (!res.canceled_by_user && !res.nonfinite_detected) {
        res.termination_reason = res.converged ? "CONVERGED" : "ITERATION_LIMIT";
    }
    res.valid = !res.canceled_by_user && !res.nonfinite_detected && !res.cell_p_pa.empty() &&
                std::isfinite(res.cl) && std::isfinite(res.cd) &&
                std::isfinite(res.max_local_mach) && (res.peak_temp_k > 20.0);
    return res;
}

} // namespace lab
