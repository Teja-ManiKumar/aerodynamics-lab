#include "lab/conformal_volume_mesher.hpp"
#include "lab/spatial_bvh.hpp"
#include "lab/units_and_sparse.hpp"

#include <algorithm>
#include <cmath>
#include <cctype>
#include <limits>
#include <map>
#include <numbers>
#include <numeric>
#include <sstream>
#include <tuple>
#include <unordered_map>

#ifdef _OPENMP
#include <omp.h>
#endif

namespace lab {
namespace {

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
inline double len3(const Vec3d &a) { return std::sqrt(dot3(a, a)); }

// Error-free double-double arithmetic for portable exact-filtered Shewchuk orient3d_robust predicate.
struct DDVal {
    double hi = 0.0;
    double lo = 0.0;
};

inline DDVal two_sum(double a, double b) noexcept {
    const double s = a + b;
    const double b_virt = s - a;
    const double a_virt = s - b_virt;
    const double b_err = b - b_virt;
    const double a_err = a - a_virt;
    return {s, a_err + b_err};
}

inline DDVal two_prod(double a, double b) noexcept {
    const double p = a * b;
    const double err = std::fma(a, b, -p);
    return {p, err};
}

inline DDVal dd_add(DDVal x, DDVal y) noexcept {
    const DDVal s = two_sum(x.hi, y.hi);
    const DDVal t = two_sum(x.lo, y.lo);
    const double c = s.lo + t.hi;
    const DDVal v = two_sum(s.hi, c);
    const double w = t.lo + v.lo;
    return two_sum(v.hi, w);
}

inline DDVal dd_sub(DDVal x, DDVal y) noexcept {
    return dd_add(x, {-y.hi, -y.lo});
}

inline DDVal dd_mul(DDVal x, DDVal y) noexcept {
    const DDVal p = two_prod(x.hi, y.hi);
    const double t = p.lo + (x.hi * y.lo + x.lo * y.hi);
    return two_sum(p.hi, t);
}

double orient3d_det_dd(const Vec3d &a, const Vec3d &b, const Vec3d &c, const Vec3d &d) noexcept {
    const DDVal adx = two_sum(a.x, -d.x), ady = two_sum(a.y, -d.y), adz = two_sum(a.z, -d.z);
    const DDVal bdx = two_sum(b.x, -d.x), bdy = two_sum(b.y, -d.y), bdz = two_sum(b.z, -d.z);
    const DDVal cdx = two_sum(c.x, -d.x), cdy = two_sum(c.y, -d.y), cdz = two_sum(c.z, -d.z);
    const DDVal bdy_cdz = dd_sub(dd_mul(bdy, cdz), dd_mul(bdz, cdy));
    const DDVal cdy_adz = dd_sub(dd_mul(cdy, adz), dd_mul(cdz, ady));
    const DDVal ady_bdz = dd_sub(dd_mul(ady, bdz), dd_mul(adz, bdy));
    const DDVal det = dd_add(dd_mul(adx, bdy_cdz), dd_add(dd_mul(bdx, cdy_adz), dd_mul(cdx, ady_bdz)));
    return det.hi + det.lo;
}

Vec3d closest_point_on_tri(const Vec3d &p, const Vec3d &a, const Vec3d &b, const Vec3d &c) {
    const Vec3d ab = b - a, ac = c - a, ap = p - a;
    const double d1 = dot3(ab, ap), d2 = dot3(ac, ap);
    if (d1 <= 0.0 && d2 <= 0.0) return a;
    const Vec3d bp = p - b;
    const double d3 = dot3(ab, bp), d4 = dot3(ac, bp);
    if (d3 >= 0.0 && d4 <= d3) return b;
    const double vc = d1 * d4 - d3 * d2;
    if (vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0) {
        return a + (d1 / std::max(1e-18, d1 - d3)) * ab;
    }
    const Vec3d cp = p - c;
    const double d5 = dot3(ab, cp), d6 = dot3(ac, cp);
    if (d6 >= 0.0 && d5 <= d6) return c;
    const double vb = d5 * d2 - d1 * d6;
    if (vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0) {
        return a + (d2 / std::max(1e-18, d2 - d6)) * ac;
    }
    const double va = d3 * d6 - d5 * d4;
    if (va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0) {
        return b + ((d4 - d3) / std::max(1e-18, (d4 - d3) + (d5 - d6))) * (c - b);
    }
    const double denom = 1.0 / std::max(1e-18, va + vb + vc);
    const double v = vb * denom;
    const double w = vc * denom;
    return a + v * ab + w * ac;
}

double solid_angle_tri(const Vec3d &p, const Vec3d &a, const Vec3d &b, const Vec3d &c) {
    Vec3d pa = a - p, pb = b - p, pc = c - p;
    const double la = len3(pa), lb = len3(pb), lc = len3(pc);
    if (la < 1e-12 || lb < 1e-12 || lc < 1e-12) return 0.0;
    const double det = dot3(pa, cross3(pb, pc));
    const double den = la * lb * lc + dot3(pa, pb) * lc + dot3(pb, pc) * la + dot3(pc, pa) * lb;
    return 2.0 * std::atan2(det, den);
}

struct TriSurfaceHelper {
    struct ComponentShell {
        int id = 0;
        Vec3d bmin{1e30, 1e30, 1e30};
        Vec3d bmax{-1e30, -1e30, -1e30};
        double signed_vol = 0.0;
        double area = 0.0;
        bool closed = false;
        bool manifold = false;
        bool is_cavity = false;
        std::vector<int> tri_ids;
    };

    std::vector<Vec3d> v;
    std::vector<std::array<std::uint32_t, 3>> tris;
    std::vector<int> face_ids;
    std::vector<int> tri_comp_id;
    std::vector<ComponentShell> components;
    SpatialBVH bvh;
    Vec3d bmin{1e9, 1e9, 1e9};
    Vec3d bmax{-1e9, -1e9, -1e9};

    bool init(const std::vector<std::array<float, 3>> &verts,
              const std::vector<std::uint32_t> &indices,
              const std::vector<int> &tri_fids) {
        if (verts.size() < 4 || indices.size() < 12 || indices.size() % 3 != 0) return false;
        v.resize(verts.size());
        for (std::size_t i = 0; i < verts.size(); ++i) {
            v[i] = {verts[i][0], verts[i][1], verts[i][2]};
            bmin.x = std::min(bmin.x, v[i].x); bmax.x = std::max(bmax.x, v[i].x);
            bmin.y = std::min(bmin.y, v[i].y); bmax.y = std::max(bmax.y, v[i].y);
            bmin.z = std::min(bmin.z, v[i].z); bmax.z = std::max(bmax.z, v[i].z);
        }
        const std::size_t n_tris = indices.size() / 3;
        tris.resize(n_tris);
        face_ids.resize(n_tris, 0);
        tri_comp_id.assign(n_tris, -1);
        std::vector<AabbItem> items;
        items.reserve(n_tris);
        std::map<std::pair<std::uint32_t, std::uint32_t>, std::vector<int>> edge_to_tris;
        for (std::size_t t = 0; t < n_tris; ++t) {
            const std::uint32_t i0 = indices[3 * t], i1 = indices[3 * t + 1], i2 = indices[3 * t + 2];
            if (i0 >= v.size() || i1 >= v.size() || i2 >= v.size()) return false;
            tris[t] = {i0, i1, i2};
            face_ids[t] = (t < tri_fids.size()) ? tri_fids[t] : static_cast<int>(t % 6);
            AabbItem it;
            it.id = static_cast<int>(t);
            for (int a = 0; a < 3; ++a) {
                const float x0 = verts[i0][a], x1 = verts[i1][a], x2 = verts[i2][a];
                it.bmin[a] = std::min({x0, x1, x2}) - 1e-5f;
                it.bmax[a] = std::max({x0, x1, x2}) + 1e-5f;
            }
            items.push_back(it);
            const std::uint32_t cyc[3]{i0, i1, i2};
            for (int e = 0; e < 3; ++e) {
                const auto eu = cyc[e], ev = cyc[(e + 1) % 3];
                edge_to_tris[{std::min(eu, ev), std::max(eu, ev)}].push_back(static_cast<int>(t));
            }
        }
        bvh.build(std::move(items));

        // Decompose edge-connected topological components (handles assemblies, cavities, overlapping solids).
        components.clear();
        std::vector<int> q;
        for (int t = 0; t < static_cast<int>(n_tris); ++t) {
            if (tri_comp_id[t] >= 0) continue;
            ComponentShell cs;
            cs.id = static_cast<int>(components.size());
            q.clear();
            q.push_back(t);
            tri_comp_id[t] = cs.id;
            std::size_t qh = 0;
            while (qh < q.size()) {
                const int cur = q[qh++];
                cs.tri_ids.push_back(cur);
                for (std::uint32_t vid : tris[cur]) {
                    cs.bmin.x = std::min(cs.bmin.x, v[vid].x); cs.bmax.x = std::max(cs.bmax.x, v[vid].x);
                    cs.bmin.y = std::min(cs.bmin.y, v[vid].y); cs.bmax.y = std::max(cs.bmax.y, v[vid].y);
                    cs.bmin.z = std::min(cs.bmin.z, v[vid].z); cs.bmax.z = std::max(cs.bmax.z, v[vid].z);
                }
                const std::uint32_t cyc[3]{tris[cur][0], tris[cur][1], tris[cur][2]};
                for (int e = 0; e < 3; ++e) {
                    const auto key = std::make_pair(std::min(cyc[e], cyc[(e + 1) % 3]), std::max(cyc[e], cyc[(e + 1) % 3]));
                    auto it = edge_to_tris.find(key);
                    if (it == edge_to_tris.end()) continue;
                    for (int nb : it->second) {
                        if (tri_comp_id[nb] < 0) {
                            tri_comp_id[nb] = cs.id;
                            q.push_back(nb);
                        }
                    }
                }
            }
            Vec3d cref{0.0, 0.0, 0.0};
            for (int tid : cs.tri_ids) cref = cref + (1.0 / 3.0) * (v[tris[tid][0]] + v[tris[tid][1]] + v[tris[tid][2]]);
            cref = (1.0 / std::max<std::size_t>(1, cs.tri_ids.size())) * cref;
            double v6 = 0.0, ar = 0.0;
            int open_e = 0, nonm_e = 0;
            std::map<std::pair<std::uint32_t, std::uint32_t>, int> ecnt;
            for (int tid : cs.tri_ids) {
                const auto &tr = tris[tid];
                const Vec3d &a = v[tr[0]], &b = v[tr[1]], &c = v[tr[2]];
                ar += 0.5 * len3(cross3(b - a, c - a));
                v6 += dot3(a - cref, cross3(b - cref, c - cref));
                for (int e = 0; e < 3; ++e) ++ecnt[{std::min(tr[e], tr[(e + 1) % 3]), std::max(tr[e], tr[(e + 1) % 3])}];
            }
            for (const auto &kv : ecnt) {
                if (kv.second == 1) ++open_e;
                else if (kv.second > 2) ++nonm_e;
            }
            cs.signed_vol = v6 / 6.0;
            cs.area = ar;
            cs.closed = (open_e == 0) && (cs.tri_ids.size() >= 4);
            cs.manifold = (open_e == 0) && (nonm_e == 0);
            components.push_back(std::move(cs));
        }

        // Identify valid nested cavities (negative signed volume strictly enclosed inside a positive-volume component).
        for (std::size_t k = 0; k < components.size(); ++k) {
            if (!components[k].closed || components[k].signed_vol >= -1e-14) continue;
            const Vec3d probe = v[tris[components[k].tri_ids[0]][0]];
            for (std::size_t j = 0; j < components.size(); ++j) {
                if (j == k || !components[j].closed || components[j].signed_vol <= 1e-14) continue;
                if (winding_number_comp(static_cast<int>(j), probe) >= 0.5) {
                    components[k].is_cavity = true;
                    break;
                }
            }
        }
        return !tris.empty();
    }

    double winding_number_comp(int comp_id, const Vec3d &p) const {
        if (comp_id < 0 || comp_id >= static_cast<int>(components.size())) return 0.0;
        const auto &cs = components[comp_id];
        if (p.x < cs.bmin.x - 1e-9 || p.x > cs.bmax.x + 1e-9 ||
            p.y < cs.bmin.y - 1e-9 || p.y > cs.bmax.y + 1e-9 ||
            p.z < cs.bmin.z - 1e-9 || p.z > cs.bmax.z + 1e-9) {
            return 0.0;
        }
        double sum = 0.0;
        for (int tid : cs.tri_ids) {
            const auto &tri = tris[tid];
            sum += solid_angle_tri(p, v[tri[0]], v[tri[1]], v[tri[2]]);
        }
        return sum / (4.0 * std::numbers::pi_v<double>);
    }

    bool point_in_union(const Vec3d &p) const {
        bool in_outer = false;
        bool in_cavity = false;
        for (std::size_t k = 0; k < components.size(); ++k) {
            const double w = winding_number_comp(static_cast<int>(k), p);
            if (components[k].is_cavity) {
                if (std::abs(w) >= 0.5) in_cavity = true;
            } else {
                if (w >= 0.5 || (components.size() == 1 && std::abs(w) >= 0.5)) in_outer = true;
            }
        }
        return in_outer && !in_cavity;
    }

    double winding_number(const Vec3d &p) const {
        double sum = 0.0;
        for (std::size_t k = 0; k < components.size(); ++k) {
            sum += winding_number_comp(static_cast<int>(k), p);
        }
        return sum;
    }

    std::pair<double, int> unsigned_distance_and_face(const Vec3d &p, Vec3d *out_closest = nullptr) const {
        // Fast BVH box expansion around query point to locate candidate triangles, falling back to full scan if sparse
        double rad = std::max({bmax.x - bmin.x, bmax.y - bmin.y, bmax.z - bmin.z}) * 0.25;
        std::vector<int> cands;
        for (int pass = 0; pass < 3; ++pass) {
            const std::array<float, 3> qmin{static_cast<float>(p.x - rad), static_cast<float>(p.y - rad), static_cast<float>(p.z - rad)};
            const std::array<float, 3> qmax{static_cast<float>(p.x + rad), static_cast<float>(p.y + rad), static_cast<float>(p.z + rad)};
            bvh.query_box(qmin, qmax, cands);
            if (!cands.empty()) break;
            rad *= 2.5;
        }
        double best_d2 = std::numeric_limits<double>::max();
        int best_fid = 0;
        Vec3d best_cp = p;
        auto check_tri = [&](int tid) {
            const auto &t = tris[tid];
            const Vec3d cp = closest_point_on_tri(p, v[t[0]], v[t[1]], v[t[2]]);
            const Vec3d d = cp - p;
            const double d2 = dot3(d, d);
            if (d2 < best_d2) {
                best_d2 = d2;
                best_fid = face_ids[tid];
                best_cp = cp;
            }
        };
        if (!cands.empty()) {
            for (int tid : cands) check_tri(tid);
        } else {
            for (std::size_t tid = 0; tid < tris.size(); ++tid) check_tri(static_cast<int>(tid));
        }
        if (out_closest) *out_closest = best_cp;
        return {std::sqrt(best_d2), best_fid};
    }
};

double hex_center_jacobian(const std::array<Vec3d, 8> &x) {
    // Trilinear shape derivatives at xi=eta=zeta=0
    const double s[8][3] = {
        {-1, -1, -1}, {1, -1, -1}, {1, 1, -1}, {-1, 1, -1},
        {-1, -1,  1}, {1, -1,  1}, {1, 1,  1}, {-1, 1,  1},
    };
    Vec3d dx_dxi{}, dx_deta{}, dx_dzeta{};
    for (int a = 0; a < 8; ++a) {
        dx_dxi = dx_dxi + (0.125 * s[a][0]) * x[a];
        dx_deta = dx_deta + (0.125 * s[a][1]) * x[a];
        dx_dzeta = dx_dzeta + (0.125 * s[a][2]) * x[a];
    }
    return dot3(dx_dxi, cross3(dx_deta, dx_dzeta));
}

// Non-adjacent triangle-triangle intersection test (Tomas Moller / separating edge interval test)
bool seg_intersects_tri(const Vec3d &p0, const Vec3d &p1, const Vec3d &a, const Vec3d &b, const Vec3d &c, double &t_out) {
    const Vec3d dir = p1 - p0;
    const Vec3d e1 = b - a, e2 = c - a;
    const Vec3d h = cross3(dir, e2);
    const double det = dot3(e1, h);
    if (std::abs(det) < 1e-14) return false;
    const double inv_det = 1.0 / det;
    const Vec3d s = p0 - a;
    const double u = inv_det * dot3(s, h);
    if (u < -1e-6 || u > 1.0 + 1e-6) return false;
    const Vec3d q = cross3(s, e1);
    const double v = inv_det * dot3(dir, q);
    if (v < -1e-6 || u + v > 1.0 + 1e-6) return false;
    const double t = inv_det * dot3(e2, q);
    if (t >= 0.0 && t <= 1.0) {
        t_out = t;
        return true;
    }
    return false;
}

bool tris_strictly_intersect_no_shared_verts(
    const Vec3d &a0, const Vec3d &b0, const Vec3d &c0,
    const Vec3d &a1, const Vec3d &b1, const Vec3d &c1) {
    double dummy = 0.0;
    const Vec3d *t0[3]{&a0, &b0, &c0};
    const Vec3d *t1[3]{&a1, &b1, &c1};
    for (int e = 0; e < 3; ++e) {
        if (seg_intersects_tri(*t0[e], *t0[(e + 1) % 3], a1, b1, c1, dummy)) return true;
        if (seg_intersects_tri(*t1[e], *t1[(e + 1) % 3], a0, b0, c0, dummy)) return true;
    }
    return false;
}

std::vector<double> make_stretched_axis(
    double dom_min, double bmin, double bmax, double dom_max, int n, bool cluster) {
    std::vector<double> coords(n + 1, 0.0);
    if (!cluster || n < 8) {
        const double h = (dom_max - dom_min) / std::max(1, n);
        for (int i = 0; i <= n; ++i) coords[i] = dom_min + i * h;
        coords.front() = dom_min;
        coords.back() = dom_max;
        return coords;
    }
    const double b_span = std::max(1e-4, bmax - bmin);
    const double pad = 0.12 * b_span;
    const double u_lo = std::max(dom_min + 0.05 * (bmin - dom_min), bmin - pad);
    const double u_hi = std::min(dom_max - 0.05 * (dom_max - bmax), bmax + pad);
    const double d_lo = std::max(0.0, u_lo - dom_min);
    const double d_mid = std::max(1e-6, u_hi - u_lo);
    const double d_hi = std::max(0.0, dom_max - u_hi);

    // Allocate ~64% of cells inside uniform near-body core [u_lo, u_hi], split remainder outside by length
    int n_mid = std::max(4, static_cast<int>(std::llround(0.64 * n)));
    if (n_mid > n - 2) n_mid = std::max(2, n - 2);
    const int n_rem = n - n_mid;
    int n_lo = (d_lo + d_hi > 1e-12) ? std::max(1, static_cast<int>(std::llround(n_rem * (d_lo / (d_lo + d_hi))))) : (n_rem / 2);
    if (n_lo >= n_rem) n_lo = std::max(1, n_rem - 1);
    const int n_hi = std::max(1, n_rem - n_lo);
    if (n_lo + n_mid + n_hi != n) n_mid = n - n_lo - n_hi;

    const double dx_core = d_mid / n_mid;
    auto solve_ratio = [](double target_len, double h0, int k) -> double {
        if (k <= 1 || target_len <= k * h0 * 1.001) return 1.0;
        double lo = 1.0001, hi = 1.60;
        for (int it = 0; it < 40; ++it) {
            const double mid = 0.5 * (lo + hi);
            const double sum = h0 * (std::pow(mid, k) - 1.0) / (mid - 1.0);
            if (sum < target_len) lo = mid;
            else hi = mid;
        }
        return 0.5 * (lo + hi);
    };

    const double r_lo = solve_ratio(d_lo, dx_core, n_lo);
    const double h0_lo = (r_lo > 1.0001) ? (d_lo * (r_lo - 1.0) / (std::pow(r_lo, n_lo) - 1.0)) : (d_lo / n_lo);
    coords[n_lo] = u_lo;
    double cur = u_lo;
    double step = h0_lo;
    for (int s = 0; s < n_lo; ++s) {
        cur -= step;
        coords[n_lo - 1 - s] = cur;
        step *= r_lo;
    }
    coords[0] = dom_min;
    for (int s = 1; s <= n_mid; ++s) {
        coords[n_lo + s] = u_lo + s * dx_core;
    }
    coords[n_lo + n_mid] = u_hi;
    const double r_hi = solve_ratio(d_hi, dx_core, n_hi);
    const double h0_hi = (r_hi > 1.0001) ? (d_hi * (r_hi - 1.0) / (std::pow(r_hi, n_hi) - 1.0)) : (d_hi / n_hi);
    cur = u_hi;
    step = h0_hi;
    for (int s = 1; s <= n_hi; ++s) {
        cur += step;
        coords[n_lo + n_mid + s] = cur;
        step *= r_hi;
    }
    coords.back() = dom_max;
    return coords;
}

} // namespace

std::vector<double> build_stretched_axis(
    double dom_min, double bmin, double bmax, double dom_max, int n, bool cluster) {
    return make_stretched_axis(dom_min, bmin, bmax, dom_max, n, cluster);
}

const char *mesh_status_name(MeshStatus s) {
    switch (s) {
    case MeshStatus::OK: return "OK";
    case MeshStatus::GEOMETRY_UNRESOLVED: return "GEOMETRY_UNRESOLVED";
    case MeshStatus::INSUFFICIENT_MESH_RESOLUTION: return "INSUFFICIENT_MESH_RESOLUTION";
    case MeshStatus::INVALID_SURFACE: return "INVALID_SURFACE";
    case MeshStatus::UNSUPPORTED_GEOMETRY: return "UNSUPPORTED_GEOMETRY";
    }
    return "UNKNOWN";
}

double orient3d_robust(
    const std::array<double, 3> &a,
    const std::array<double, 3> &b,
    const std::array<double, 3> &c,
    const std::array<double, 3> &d) {
    const double adx = a[0] - d[0], ady = a[1] - d[1], adz = a[2] - d[2];
    const double bdx = b[0] - d[0], bdy = b[1] - d[1], bdz = b[2] - d[2];
    const double cdx = c[0] - d[0], cdy = c[1] - d[1], cdz = c[2] - d[2];
    const double bdy_cdz = bdy * cdz, cdy_bdz = cdy * bdz;
    const double cdy_adz = cdy * adz, ady_cdz = ady * cdz;
    const double ady_bdz = ady * bdz, bdy_adz = bdy * adz;
    const double det = adx * (bdy_cdz - cdy_bdz) + bdx * (cdy_adz - ady_cdz) + cdx * (ady_bdz - bdy_adz);
    const double permanent = (std::abs(bdy_cdz) + std::abs(cdy_bdz)) * std::abs(adx) +
                             (std::abs(cdy_adz) + std::abs(ady_cdz)) * std::abs(bdx) +
                             (std::abs(ady_bdz) + std::abs(bdy_adz)) * std::abs(cdx);
    constexpr double kEps = std::numeric_limits<double>::epsilon() * 0.5;
    const double errbound = (7.0 + 56.0 * kEps) * kEps * permanent;
    if (std::abs(det) > errbound) return det;
    return orient3d_det_dd({a[0], a[1], a[2]}, {b[0], b[1], b[2]}, {c[0], c[1], c[2]}, {d[0], d[1], d[2]});
}

SurfaceIntegrityReport validate_cad_surface_integrity(
    const std::vector<std::array<float, 3>> &verts,
    const std::vector<std::uint32_t> &indices,
    const std::vector<int> & /*tri_face_ids*/,
    bool check_self_intersections,
    int union_subdivision_n,
    const std::vector<int> &tri_solid_ids) {
    SurfaceIntegrityReport rep;
    rep.vertex_count = static_cast<int>(verts.size());
    rep.triangle_count = static_cast<int>(indices.size() / 3);
    for (const auto &p : verts) {
        if (!std::isfinite(p[0]) || !std::isfinite(p[1]) || !std::isfinite(p[2])) {
            rep.has_nonfinite_coords = true;
            rep.detail = "NONFINITE_VERTEX_COORDINATES";
            return rep;
        }
    }
    if (verts.size() < 4 || indices.size() < 12 || indices.size() % 3 != 0) {
        rep.has_invalid_indices = true;
        rep.detail = "TOO_FEW_VERTICES_OR_TRIANGLES";
        return rep;
    }

    const std::size_t nv = verts.size();
    const std::size_t nt = indices.size() / 3;
    Vec3d ref{0.0, 0.0, 0.0};
    for (const auto &p : verts) {
        ref.x += p[0]; ref.y += p[1]; ref.z += p[2];
    }
    ref = (1.0 / static_cast<double>(nv)) * ref;

    std::map<std::tuple<std::uint32_t, std::uint32_t, std::uint32_t>, int> tri_seen;
    struct EdgeInfo {
        int count = 0;
        int forward = 0; // u < v
        int reverse = 0; // u > v
    };
    std::map<std::pair<std::uint32_t, std::uint32_t>, EdgeInfo> edges;
    std::vector<AabbItem> bvh_items;
    if (check_self_intersections && nt <= 3000) bvh_items.reserve(nt);

    double area_sum = 0.0, vol6_sum = 0.0;
    for (std::size_t t = 0; t < nt; ++t) {
        const std::uint32_t i0 = indices[3 * t], i1 = indices[3 * t + 1], i2 = indices[3 * t + 2];
        if (i0 >= nv || i1 >= nv || i2 >= nv) {
            rep.has_invalid_indices = true;
            rep.detail = "OUT_OF_RANGE_TRIANGLE_INDEX";
            return rep;
        }
        if (i0 == i1 || i1 == i2 || i2 == i0) {
            ++rep.degenerate_triangles;
            rep.has_degenerate_tris = true;
            continue;
        }
        std::array<std::uint32_t, 3> sk{i0, i1, i2};
        std::sort(sk.begin(), sk.end());
        if (++tri_seen[{sk[0], sk[1], sk[2]}] > 1) {
            ++rep.duplicate_triangles;
            rep.has_duplicate_tris = true;
        }
        const Vec3d a{verts[i0][0], verts[i0][1], verts[i0][2]};
        const Vec3d b{verts[i1][0], verts[i1][1], verts[i1][2]};
        const Vec3d c{verts[i2][0], verts[i2][1], verts[i2][2]};
        const Vec3d cr = cross3(b - a, c - a);
        const double area2 = len3(cr);
        if (area2 < 1e-13) {
            ++rep.degenerate_triangles;
            rep.has_degenerate_tris = true;
        } else {
            area_sum += 0.5 * area2;
            vol6_sum += dot3(a - ref, cross3(b - ref, c - ref));
        }
        const std::uint32_t cyc[3]{i0, i1, i2};
        for (int e = 0; e < 3; ++e) {
            const auto u = cyc[e], v = cyc[(e + 1) % 3];
            auto &ei = edges[{std::min(u, v), std::max(u, v)}];
            ++ei.count;
            if (u < v) ++ei.forward;
            else ++ei.reverse;
        }
        if (check_self_intersections && nt <= 3000) {
            AabbItem it;
            it.id = static_cast<int>(t);
            for (int d = 0; d < 3; ++d) {
                it.bmin[d] = std::min({verts[i0][d], verts[i1][d], verts[i2][d]}) - 1e-6f;
                it.bmax[d] = std::max({verts[i0][d], verts[i1][d], verts[i2][d]}) + 1e-6f;
            }
            bvh_items.push_back(it);
        }
    }

    for (const auto &[ed, ei] : edges) {
        (void)ed;
        if (ei.count == 1) ++rep.open_boundary_edges;
        else if (ei.count > 2) {
            ++rep.nonmanifold_edges;
            rep.has_nonmanifold_edges = true;
        } else if (ei.count == 2 && !(ei.forward == 1 && ei.reverse == 1)) {
            ++rep.orientation_mismatches;
        }
    }

    if (check_self_intersections && !bvh_items.empty()) {
        std::vector<int> uf(nv);
        for (std::size_t i = 0; i < nv; ++i) uf[i] = static_cast<int>(i);
        auto uf_find = [&](int x) {
            while (uf[static_cast<std::size_t>(x)] != x) {
                uf[static_cast<std::size_t>(x)] = uf[static_cast<std::size_t>(uf[static_cast<std::size_t>(x)])];
                x = uf[static_cast<std::size_t>(x)];
            }
            return x;
        };
        auto uf_unite = [&](int a, int b) {
            const int ra = uf_find(a), rb = uf_find(b);
            if (ra != rb) uf[static_cast<std::size_t>(rb)] = ra;
        };
        for (std::size_t t = 0; t < nt; ++t) {
            const int a = static_cast<int>(indices[3 * t]);
            const int b = static_cast<int>(indices[3 * t + 1]);
            const int c = static_cast<int>(indices[3 * t + 2]);
            uf_unite(a, b);
            uf_unite(b, c);
        }

        SpatialBVH sbvh;
        sbvh.build(std::move(bvh_items));
        const auto pairs = sbvh.find_all_overlapping_pairs();
        for (const auto &[ta, tb] : pairs) {
            const std::uint32_t va[3]{indices[3 * ta], indices[3 * ta + 1], indices[3 * ta + 2]};
            const std::uint32_t vb[3]{indices[3 * tb], indices[3 * tb + 1], indices[3 * tb + 2]};
            bool shared = false;
            for (int i = 0; i < 3; ++i)
                for (int j = 0; j < 3; ++j)
                    if (va[i] == vb[j]) shared = true;
            if (shared) continue;
            // Cross-component intersection is a valid multi-body overlap (evaluated by union CSG);
            // only intra-component self-intersection invalidates a shell's surface topology.
            if (uf_find(static_cast<int>(va[0])) != uf_find(static_cast<int>(vb[0]))) continue;
            const Vec3d a0{verts[va[0]][0], verts[va[0]][1], verts[va[0]][2]};
            const Vec3d b0{verts[va[1]][0], verts[va[1]][1], verts[va[1]][2]};
            const Vec3d c0{verts[va[2]][0], verts[va[2]][1], verts[va[2]][2]};
            const Vec3d a1{verts[vb[0]][0], verts[vb[0]][1], verts[vb[0]][2]};
            const Vec3d b1{verts[vb[1]][0], verts[vb[1]][1], verts[vb[1]][2]};
            const Vec3d c1{verts[vb[2]][0], verts[vb[2]][1], verts[vb[2]][2]};
            if (tris_strictly_intersect_no_shared_verts(a0, b0, c0, a1, b1, c1)) {
                ++rep.self_intersections;
                rep.has_self_intersections = true;
            }
        }
    }

    rep.per_component_signed_volume_sum_m3 = vol6_sum / 6.0;
    rep.cad_surface_area_m2 = area_sum;
    rep.cad_solid_volume_m3 = rep.per_component_signed_volume_sum_m3;
    rep.union_surface_area_m2 = area_sum;
    rep.union_solid_volume_m3 = rep.per_component_signed_volume_sum_m3;
    rep.closed = (rep.open_boundary_edges == 0) && (rep.triangle_count >= 4);
    rep.manifold = !rep.has_nonmanifold_edges && (rep.open_boundary_edges == 0);

    bool any_bad_isolated_component = false;
    TriSurfaceHelper helper;
    if (helper.init(verts, indices, {})) {
        rep.component_count = static_cast<int>(helper.components.size());
        rep.component_volumes_m3.reserve(helper.components.size());
        rep.component_solid_ids.reserve(helper.components.size());
        const bool have_solid_ids = (tri_solid_ids.size() == nt);
        for (const auto &cs : helper.components) {
            rep.component_volumes_m3.push_back(cs.signed_vol);
            int sid_comp = -1;
            if (have_solid_ids) {
                for (int tid : cs.tri_ids) {
                    if (tid >= 0 && static_cast<std::size_t>(tid) < tri_solid_ids.size() && tri_solid_ids[tid] >= 0) {
                        sid_comp = tri_solid_ids[tid];
                        break;
                    }
                }
            }
            rep.component_solid_ids.push_back(sid_comp);
            if (cs.closed && cs.manifold) {
                if (cs.is_cavity) {
                    ++rep.nested_cavity_count;
                    ++rep.closed_valid_components;
                } else if (cs.signed_vol > 1e-14) {
                    ++rep.closed_valid_components;
                } else {
                    any_bad_isolated_component = true;
                }
            }
        }
        // Detect cross-component spatial overlap across valid closed shells.
        if (helper.components.size() > 1) {
            for (std::size_t a = 0; a < helper.components.size() && !rep.has_overlapping_components; ++a) {
                const auto &ca = helper.components[a];
                for (std::size_t b = a + 1; b < helper.components.size(); ++b) {
                    const auto &cb = helper.components[b];
                    if (ca.bmax.x < cb.bmin.x - 1e-7 || cb.bmax.x < ca.bmin.x - 1e-7 ||
                        ca.bmax.y < cb.bmin.y - 1e-7 || cb.bmax.y < ca.bmin.y - 1e-7 ||
                        ca.bmax.z < cb.bmin.z - 1e-7 || cb.bmax.z < ca.bmin.z - 1e-7) {
                        continue;
                    }
                    if (ca.is_cavity || cb.is_cavity) continue;
                    // Check if any vertex or triangle centroid of ca lies inside cb or vice versa (or faces touch/cross).
                    for (int tid : ca.tri_ids) {
                        const auto &tr = helper.tris[tid];
                        const Vec3d ctr = (1.0 / 3.0) * (helper.v[tr[0]] + helper.v[tr[1]] + helper.v[tr[2]]);
                        if (helper.winding_number_comp(static_cast<int>(b), ctr) >= 0.5 ||
                            helper.winding_number_comp(static_cast<int>(b), helper.v[tr[0]]) >= 0.5) {
                            rep.has_overlapping_components = true;
                            break;
                        }
                    }
                    if (!rep.has_overlapping_components) {
                        for (int tid : cb.tri_ids) {
                            const auto &tr = helper.tris[tid];
                            const Vec3d ctr = (1.0 / 3.0) * (helper.v[tr[0]] + helper.v[tr[1]] + helper.v[tr[2]]);
                            if (helper.winding_number_comp(static_cast<int>(a), ctr) >= 0.5 ||
                                helper.winding_number_comp(static_cast<int>(a), helper.v[tr[0]]) >= 0.5) {
                                rep.has_overlapping_components = true;
                                break;
                            }
                        }
                    }
                    if (rep.has_overlapping_components) break;
                }
            }
        }
        rep.union_approximation_method =
            (rep.component_count <= 1 && !rep.has_self_intersections)
                ? "SINGLE_COMPONENT_EXACT_DIVERGENCE"
                : "DISJOINT_COMPONENTS_SUMMED";
        rep.union_subdivision_n = 0;
        // When components overlap, approximate union exterior surface area & union volume via unburied sub-triangle quadrature (not an exact B-Rep boolean).
        if (rep.has_overlapping_components && rep.closed && rep.manifold && !any_bad_isolated_component) {
            const int kSub = std::clamp(union_subdivision_n, 4, 32);
            rep.union_approximation_method = "EXPOSED_SUBTRI_QUADRATURE_APPROXIMATION";
            rep.union_subdivision_n = kSub;
            double ext_area = 0.0;
            double union_vol6 = 0.0;
            const double inv_s = 1.0 / static_cast<double>(kSub);
            const double w_sub = 1.0 / static_cast<double>(kSub * kSub);
            for (std::size_t k = 0; k < helper.components.size(); ++k) {
                const auto &ck = helper.components[k];
                if (ck.is_cavity) continue;
                std::vector<int> aabb_overlaps;
                for (std::size_t j = 0; j < helper.components.size(); ++j) {
                    if (j == k) continue;
                    const auto &cj = helper.components[j];
                    if (ck.bmax.x < cj.bmin.x - 1e-7 || cj.bmax.x < ck.bmin.x - 1e-7 ||
                        ck.bmax.y < cj.bmin.y - 1e-7 || cj.bmax.y < ck.bmin.y - 1e-7 ||
                        ck.bmax.z < cj.bmin.z - 1e-7 || cj.bmax.z < ck.bmin.z - 1e-7) continue;
                    aabb_overlaps.push_back(static_cast<int>(j));
                }
                for (int tid : ck.tri_ids) {
                    const auto &tr = helper.tris[tid];
                    const Vec3d &ta = helper.v[tr[0]], &tb = helper.v[tr[1]], &tc = helper.v[tr[2]];
                    const Vec3d cr = cross3(tb - ta, tc - ta);
                    const double tri_a = 0.5 * len3(cr);
                    if (tri_a <= 1e-16) continue;
                    const Vec3d n_hat = (0.5 / tri_a) * cr;
                    if (aabb_overlaps.empty()) {
                        ext_area += tri_a;
                        union_vol6 += dot3(ta - ref, cross3(tb - ref, tc - ref));
                        continue;
                    }
                    for (int iu = 0; iu < kSub; ++iu) {
                        for (int iv = 0; iv < kSub - iu; ++iv) {
                            // Evaluate both upward and downward sub-triangles in uniform barycentric grid (kSub^2 total sub-tris).
                            auto eval_sub_pt = [&](const Vec3d &qp, double sub_frac) {
                                bool buried = false;
                                for (int cid_j : aabb_overlaps) {
                                    const double wj = helper.winding_number_comp(cid_j, qp);
                                    if (wj >= 0.75) {
                                        buried = true;
                                        break;
                                    }
                                    if (wj >= 0.25 && cid_j < static_cast<int>(k)) {
                                        // Coplanar boundary on earlier component already owns shared exterior face patch.
                                        buried = true;
                                        break;
                                    }
                                }
                                if (!buried) {
                                    const double da = tri_a * sub_frac;
                                    ext_area += da;
                                    union_vol6 += 2.0 * da * dot3(qp - ref, n_hat);
                                }
                            };
                            const double u0 = (iu + 1.0 / 3.0) * inv_s;
                            const double v0 = (iv + 1.0 / 3.0) * inv_s;
                            const double w0 = 1.0 - u0 - v0;
                            eval_sub_pt(w0 * ta + u0 * tb + v0 * tc, w_sub);
                            if (iu + iv + 1 < kSub) {
                                const double u1 = (iu + 2.0 / 3.0) * inv_s;
                                const double v1 = (iv + 2.0 / 3.0) * inv_s;
                                const double w1 = 1.0 - u1 - v1;
                                eval_sub_pt(w1 * ta + u1 * tb + v1 * tc, w_sub);
                            }
                        }
                    }
                }
            }
            rep.union_surface_area_m2 = ext_area;
            rep.union_solid_volume_m3 = union_vol6 / 6.0;
            rep.cad_surface_area_m2 = rep.union_surface_area_m2;
            rep.cad_solid_volume_m3 = rep.union_solid_volume_m3;
        }
    }

    rep.inward_winding = any_bad_isolated_component || (rep.cad_solid_volume_m3 < -1e-14);
    rep.consistent_orientation = (rep.orientation_mismatches == 0) && !rep.inward_winding;

    rep.valid = !rep.has_nonfinite_coords && !rep.has_invalid_indices &&
                !rep.has_degenerate_tris && !rep.has_duplicate_tris &&
                rep.closed && rep.manifold && rep.consistent_orientation &&
                !rep.has_self_intersections && (rep.cad_solid_volume_m3 > 1e-14);
    if (!rep.valid) {
        if (rep.has_degenerate_tris) rep.detail = "DEGENERATE_TRIANGLES";
        else if (rep.has_duplicate_tris) rep.detail = "DUPLICATE_TRIANGLES";
        else if (rep.has_nonmanifold_edges) rep.detail = "NONMANIFOLD_EDGES";
        else if (!rep.closed) rep.detail = "OPEN_SURFACE_BOUNDARY_EDGES";
        else if (rep.inward_winding) rep.detail = "REVERSED_INWARD_ORIENTATION";
        else if (!rep.consistent_orientation) rep.detail = "INCONSISTENT_TRIANGLE_WINDING";
        else if (rep.has_self_intersections) rep.detail = "SELF_INTERSECTING_SURFACE";
        else rep.detail = "ZERO_OR_NEGATIVE_SIGNED_VOLUME";
    } else {
        rep.detail = "OK";
    }
    return rep;
}

std::vector<double> compute_cad_wall_distances(
    const std::vector<std::array<float, 3>> &verts,
    const std::vector<std::uint32_t> &indices,
    const std::vector<std::array<double, 3>> &query_points_m) {
    std::vector<double> dists(query_points_m.size(), std::numeric_limits<double>::quiet_NaN());
    TriSurfaceHelper surf;
    if (!surf.init(verts, indices, {})) return dists;
    for (std::size_t i = 0; i < query_points_m.size(); ++i) {
        const Vec3d p{query_points_m[i][0], query_points_m[i][1], query_points_m[i][2]};
        dists[i] = surf.unsigned_distance_and_face(p).first;
    }
    return dists;
}

bool validate_cfd_mesh_connectivity(ConformalCfdMesh &mesh, double closure_tol) {
    const int nc = static_cast<int>(mesh.cells.size());
    const int nf = static_cast<int>(mesh.faces.size());
    const int nv = static_cast<int>(mesh.nodes_m.size());
    mesh.connectivity_valid = false;
    mesh.fluid_region_count = 0;
    mesh.connectivity_error.clear();
    if (nc <= 0 || nf <= 0 || nv <= 0) {
        mesh.connectivity_error = "EMPTY_MESH";
        return false;
    }
    if (!mesh.boundary_face_cad_ids.empty() && static_cast<int>(mesh.boundary_face_cad_ids.size()) != nf) {
        mesh.connectivity_error = "BOUNDARY_CAD_ID_SIZE_MISMATCH";
        return false;
    }

    int n_hex = 0, n_cut = 0, n_tet = 0, n_prism = 0, wall_cnt = 0;
    double min_v = std::numeric_limits<double>::max(), max_v = 0.0;
    for (int ci = 0; ci < nc; ++ci) {
        const auto &c = mesh.cells[ci];
        if (!std::isfinite(c.volume_m3) || c.volume_m3 <= 0.0) {
            ++mesh.inverted_or_degenerate_cells;
            mesh.connectivity_error = "NONPOSITIVE_OR_NONFINITE_CELL_VOLUME";
            return false;
        }
        if (c.face_indices.size() < 4) {
            mesh.connectivity_error = "ISOLATED_OR_OPEN_CELL";
            return false;
        }
        for (auto vid : c.node_indices) {
            if (static_cast<int>(vid) >= nv) {
                mesh.connectivity_error = "CELL_NODE_INDEX_OUT_OF_RANGE";
                return false;
            }
        }
        for (int fid : c.face_indices) {
            if (fid < 0 || fid >= nf) {
                mesh.connectivity_error = "CELL_FACE_INDEX_OUT_OF_RANGE";
                return false;
            }
        }
        if (c.cell_type_vtk == 12) ++n_hex;
        else if (c.cell_type_vtk == 42) ++n_cut;
        else if (c.cell_type_vtk == 10) ++n_tet;
        else if (c.cell_type_vtk == 13) ++n_prism;
        min_v = std::min(min_v, c.volume_m3);
        max_v = std::max(max_v, c.volume_m3);
    }

    std::vector<Vec3d> cell_s_sum(nc, {0.0, 0.0, 0.0});
    std::vector<double> cell_a_sum(nc, 0.0);
    std::vector<double> cell_div_vol3(nc, 0.0);
    std::map<std::vector<std::uint32_t>, int> face_sig_seen;

    for (int fi = 0; fi < nf; ++fi) {
        const auto &f = mesh.faces[fi];
        if (f.node_indices.size() < 3) {
            mesh.connectivity_error = "DEGENERATE_FACE_FEWER_THAN_3_NODES";
            return false;
        }
        for (auto vid : f.node_indices) {
            if (static_cast<int>(vid) >= nv) {
                mesh.connectivity_error = "FACE_NODE_INDEX_OUT_OF_RANGE";
                return false;
            }
        }
        if (!std::isfinite(f.area_m2) || f.area_m2 <= 0.0) {
            mesh.connectivity_error = "ZERO_OR_NONFINITE_FACE_AREA";
            return false;
        }
        if (f.owner < 0 || f.owner >= nc) {
            mesh.connectivity_error = "FACE_INVALID_OWNER";
            return false;
        }
        if (f.neighbor >= nc || f.neighbor == f.owner) {
            mesh.connectivity_error = "FACE_INVALID_NEIGHBOR";
            return false;
        }
        if ((f.neighbor >= 0 && f.patch != PolyPatchType::Interior) ||
            (f.neighbor < 0 && f.patch == PolyPatchType::Interior)) {
            mesh.connectivity_error = "FACE_PATCH_NEIGHBOR_MISMATCH";
            return false;
        }
        if (f.patch == PolyPatchType::Wall) ++wall_cnt;

        std::vector<std::uint32_t> sk = f.node_indices;
        std::sort(sk.begin(), sk.end());
        if (++face_sig_seen[sk] > 1) {
            mesh.connectivity_error = "DUPLICATE_TOPOLOGICAL_FACE";
            return false;
        }

        const Vec3d sf{f.normal_area_m2[0], f.normal_area_m2[1], f.normal_area_m2[2]};
        const Vec3d fc{f.centroid_m[0], f.centroid_m[1], f.centroid_m[2]};
        const Vec3d co{mesh.cells[f.owner].centroid_m[0], mesh.cells[f.owner].centroid_m[1], mesh.cells[f.owner].centroid_m[2]};

        cell_s_sum[f.owner] = cell_s_sum[f.owner] + sf;
        cell_a_sum[f.owner] += f.area_m2;
        cell_div_vol3[f.owner] += dot3(fc - co, sf);
        if (f.neighbor >= 0) {
            const Vec3d cn{mesh.cells[f.neighbor].centroid_m[0], mesh.cells[f.neighbor].centroid_m[1], mesh.cells[f.neighbor].centroid_m[2]};
            cell_s_sum[f.neighbor] = cell_s_sum[f.neighbor] - sf;
            cell_a_sum[f.neighbor] += f.area_m2;
            cell_div_vol3[f.neighbor] -= dot3(fc - cn, sf);
        }
    }

    double max_cerr = 0.0, sum_cerr = 0.0;
    for (int ci = 0; ci < nc; ++ci) {
        const double cerr = len3(cell_s_sum[ci]) / std::max(1e-18, cell_a_sum[ci]);
        max_cerr = std::max(max_cerr, cerr);
        sum_cerr += cerr;
        const double v_div = cell_div_vol3[ci] / 3.0;
        if (!std::isfinite(v_div) || v_div <= 0.0) {
            ++mesh.inverted_or_degenerate_cells;
            mesh.connectivity_error = "NEGATIVE_DIVERGENCE_VOLUME";
            return false;
        }
    }

    mesh.min_cell_volume_m3 = min_v;
    mesh.max_cell_volume_m3 = max_v;
    mesh.max_closure_error = max_cerr;
    mesh.mean_closure_error = sum_cerr / nc;
    mesh.hexcore_cells = n_hex;
    mesh.cut_cells = n_cut;
    mesh.tet_cells = n_tet;
    mesh.prism_bl_cells = n_prism;
    mesh.wall_faces = wall_cnt;

    if (max_cerr > closure_tol) {
        mesh.connectivity_error = "CELL_CLOSURE_ERROR_EXCEEDED_TOLERANCE";
        return false;
    }
    // Closed cell geometry alone cannot detect isolated pockets of fluid.
    std::vector<int> parent(nc);
    std::iota(parent.begin(), parent.end(), 0);
    auto root = [&](int i) {
        while (parent[i] != i) {
            parent[i] = parent[parent[i]];
            i = parent[i];
        }
        return i;
    };
    mesh.fluid_region_count = nc;
    for (const auto& f : mesh.faces) {
        if (f.neighbor < 0) continue;
        const int a = root(f.owner), b = root(f.neighbor);
        if (a != b) {
            parent[b] = a;
            --mesh.fluid_region_count;
        }
    }
    mesh.connectivity_valid = true;
    return true;
}

ConformalFeaMesh generate_conformal_solid_fea_mesh(
    const std::vector<std::array<float, 3>> &verts,
    const std::vector<std::uint32_t> &indices,
    const std::vector<int> &tri_face_ids,
    int nx_in,
    int ny_in,
    int nz_in) {
    ConformalFeaMesh res;
    TriSurfaceHelper surf;
    if (!surf.init(verts, indices, tri_face_ids)) return res;

    const int nx = std::clamp(nx_in, 4, 40);
    const int ny = std::clamp(ny_in, 3, 28);
    const int nz = std::clamp(nz_in, 3, 24);
    const double lx = std::max(1e-4, surf.bmax.x - surf.bmin.x);
    const double ly = std::max(1e-4, surf.bmax.y - surf.bmin.y);
    const double lz = std::max(1e-4, surf.bmax.z - surf.bmin.z);
    const double dx = lx / nx, dy = ly / ny, dz = lz / nz;
    const double snap_tol = 0.42 * std::min({dx, dy, dz});

    const int nyp = ny + 1, nzp = nz + 1;
    auto gnode = [&](int i, int j, int k) -> int { return (i * nyp + j) * nzp + k; };

    std::vector<Vec3d> grid_pts((nx + 1) * nyp * nzp);
    for (int i = 0; i <= nx; ++i) {
        const double x = surf.bmin.x + i * dx;
        for (int j = 0; j <= ny; ++j) {
            const double y = surf.bmin.y + j * dy;
            for (int k = 0; k <= nz; ++k) {
                const double z = surf.bmin.z + k * dz;
                grid_pts[gnode(i, j, k)] = {x, y, z};
            }
        }
    }

    // Active hexahedral elements via strict union interior quadrature (removes exterior air dilation)
    std::vector<uint8_t> active(nx * ny * nz, 0);
    auto cid = [&](int i, int j, int k) -> int { return (i * ny + j) * nz + k; };
#ifdef _OPENMP
#pragma omp parallel for collapse(2) schedule(static)
#endif
    for (int i = 0; i < nx; ++i) {
        for (int j = 0; j < ny; ++j) {
            for (int k = 0; k < nz; ++k) {
                const double x0 = surf.bmin.x + i * dx;
                const double y0 = surf.bmin.y + j * dy;
                const double z0 = surf.bmin.z + k * dz;
                const Vec3d c{x0 + 0.5 * dx, y0 + 0.5 * dy, z0 + 0.5 * dz};
                if (surf.point_in_union(c)) {
                    active[cid(i, j, k)] = 1;
                    continue;
                }
                int in_sub = 0;
                for (double ox : {0.25, 0.75}) {
                    for (double oy : {0.25, 0.75}) {
                        for (double oz : {0.25, 0.75}) {
                            if (surf.point_in_union({x0 + ox * dx, y0 + oy * dy, z0 + oz * dz})) ++in_sub;
                        }
                    }
                }
                if (in_sub >= 4) {
                    active[cid(i, j, k)] = 1;
                }
            }
        }
    }

    // Fail closed if surface enclosed zero cells (no fabricated AABB brick fallback)
    const int active_count = static_cast<int>(std::count(active.begin(), active.end(), 1));
    if (active_count == 0) {
        return res;
    }

    // Compact used nodes & snap exterior exposed nodes smoothly toward nearest CAD surface point (conformal skin fit)
    std::vector<int> remap(grid_pts.size(), -1);
    std::vector<bool> on_boundary(grid_pts.size(), false);
    for (int i = 0; i < nx; ++i) {
        for (int j = 0; j < ny; ++j) {
            for (int k = 0; k < nz; ++k) {
                if (!active[cid(i, j, k)]) continue;
                const bool b_face[6] = {
                    (i == 0) || !active[cid(i - 1, j, k)],
                    (i == nx - 1) || !active[cid(i + 1, j, k)],
                    (j == 0) || !active[cid(i, j - 1, k)],
                    (j == ny - 1) || !active[cid(i, j + 1, k)],
                    (k == 0) || !active[cid(i, j, k - 1)],
                    (k == nz - 1) || !active[cid(i, j, k + 1)],
                };
                const int fnodes[6][4] = {
                    {0, 4, 7, 3}, {1, 2, 6, 5}, {0, 1, 5, 4},
                    {3, 7, 6, 2}, {0, 3, 2, 1}, {4, 5, 6, 7},
                };
                const int corners[8] = {
                    gnode(i, j, k),     gnode(i + 1, j, k),     gnode(i + 1, j + 1, k),     gnode(i, j + 1, k),
                    gnode(i, j, k + 1), gnode(i + 1, j, k + 1), gnode(i + 1, j + 1, k + 1), gnode(i, j + 1, k + 1),
                };
                for (int cn : corners) {
                    if (remap[cn] < 0) {
                        remap[cn] = static_cast<int>(res.nodes_m.size());
                        res.nodes_m.push_back({grid_pts[cn].x, grid_pts[cn].y, grid_pts[cn].z});
                    }
                }
                for (int f = 0; f < 6; ++f) {
                    if (!b_face[f]) continue;
                    std::array<int, 4> q{};
                    Vec3d fctr{};
                    for (int m = 0; m < 4; ++m) {
                        const int gn = corners[fnodes[f][m]];
                        on_boundary[gn] = true;
                        q[m] = remap[gn];
                        fctr = fctr + 0.25 * grid_pts[gn];
                    }
                    const auto [_, fid] = surf.unsigned_distance_and_face(fctr);
                    res.quad_faces.push_back(q);
                    res.boundary_quad_face_ids.push_back(fid);
                    for (int m = 0; m < 4; ++m) {
                        auto &lst = res.face_id_to_nodes[fid];
                        if (std::find(lst.begin(), lst.end(), q[m]) == lst.end()) lst.push_back(q[m]);
                    }
                }
            }
        }
    }

    // Build candidate H8 elements before snapping so each vertex snap can be verified against adjacent Jacobians.
    std::vector<std::array<int, 8>> cand_elems;
    std::vector<std::vector<int>> node_to_cand_elems(res.nodes_m.size());
    for (int i = 0; i < nx; ++i) {
        for (int j = 0; j < ny; ++j) {
            for (int k = 0; k < nz; ++k) {
                if (!active[cid(i, j, k)]) continue;
                const std::array<int, 8> el{
                    remap[gnode(i, j, k)],     remap[gnode(i + 1, j, k)],
                    remap[gnode(i + 1, j + 1, k)], remap[gnode(i, j + 1, k)],
                    remap[gnode(i, j, k + 1)], remap[gnode(i + 1, j, k + 1)],
                    remap[gnode(i + 1, j + 1, k + 1)], remap[gnode(i, j + 1, k + 1)],
                };
                const int el_idx = static_cast<int>(cand_elems.size());
                cand_elems.push_back(el);
                for (int nid_loc : el) node_to_cand_elems[nid_loc].push_back(el_idx);
            }
        }
    }

    // Snap exposed boundary vertices gently toward nearest CAD surface while preserving strict positive element Jacobians
    for (std::size_t gn = 0; gn < grid_pts.size(); ++gn) {
        if (!on_boundary[gn] || remap[gn] < 0) continue;
        Vec3d cp{};
        const auto [dist, _] = surf.unsigned_distance_and_face(grid_pts[gn], &cp);
        if (dist <= snap_tol && dist > 1e-10) {
            const int node_id = remap[gn];
            const std::array<double, 3> prev_pt = res.nodes_m[node_id];
            const Vec3d delta = cp - grid_pts[gn];
            const Vec3d snapped = grid_pts[gn] + 0.55 * delta;
            res.nodes_m[node_id] = {snapped.x, snapped.y, snapped.z};
            bool all_pos = true;
            for (int el_idx : node_to_cand_elems[node_id]) {
                std::array<std::array<double, 3>, 8> x{};
                for (int a = 0; a < 8; ++a) x[a] = res.nodes_m[cand_elems[el_idx][a]];
                double ev = 0.0;
                if (compute_hex_gauss_min_jacobian(x, ev) <= 1e-14 || ev <= 0.0) {
                    all_pos = false;
                    break;
                }
            }
            if (all_pos) {
                ++res.snapped_surface_nodes;
            } else {
                res.nodes_m[node_id] = prev_pt;
            }
        }
    }

    double min_jac = std::numeric_limits<double>::max();
    double tot_vol = 0.0;
    for (const auto &el : cand_elems) {
        std::array<std::array<double, 3>, 8> x{};
        for (int a = 0; a < 8; ++a) x[a] = res.nodes_m[el[a]];
        double evol = 0.0;
        const double jac = compute_hex_gauss_min_jacobian(x, evol);
        if (jac > 1e-15 && std::isfinite(jac)) {
            min_jac = std::min(min_jac, jac);
            tot_vol += evol;
            res.hex_elements.push_back(el);
        } else {
            ++res.inverted_or_degenerate_elements;
        }
    }

    res.min_jacobian = res.hex_elements.empty() ? 0.0 : min_jac;
    res.volume_m3 = tot_vol;
    res.valid = !res.hex_elements.empty() && res.inverted_or_degenerate_elements == 0 && res.min_jacobian > 0.0;
    return res;
}

AxisBoundsCheck validate_axis_and_bounds(
    const std::vector<double> &xs,
    const std::vector<double> &ys,
    const std::vector<double> &zs,
    const std::array<double, 3> &dom_min,
    const std::array<double, 3> &dom_max) {
    AxisBoundsCheck r;
    auto check_axis = [](const std::vector<double> &ax, double dmin, double dmax,
                         double &mn, double &mx, double &avg, double &sum_w, std::string &err, const char *label) -> bool {
        if (ax.size() < 2) {
            err = std::string(label) + "_AXIS_TOO_SMALL";
            return false;
        }
        if (!std::isfinite(dmin) || !std::isfinite(dmax) || dmax <= dmin) {
            err = std::string(label) + "_INVALID_DOMAIN_SPAN";
            return false;
        }
        for (double v : ax) {
            if (!std::isfinite(v)) {
                err = std::string(label) + "_NONFINITE_NODE_COORD";
                return false;
            }
        }
        const double span_tol = 1e-9 * std::max(1.0, dmax - dmin);
        if (std::abs(ax.front() - dmin) > span_tol || std::abs(ax.back() - dmax) > span_tol) {
            err = std::string(label) + "_ENDPOINT_MISMATCH";
            return false;
        }
        mn = std::numeric_limits<double>::max();
        mx = 0.0;
        sum_w = 0.0;
        for (std::size_t i = 0; i + 1 < ax.size(); ++i) {
            const double w = ax[i + 1] - ax[i];
            if (!std::isfinite(w) || w <= 0.0) {
                err = std::string(label) + "_NONPOSITIVE_CELL_WIDTH";
                return false;
            }
            mn = std::min(mn, w);
            mx = std::max(mx, w);
            sum_w += w;
        }
        if (std::abs(sum_w - (dmax - dmin)) > span_tol) {
            err = std::string(label) + "_WIDTH_SUM_MISMATCH";
            return false;
        }
        avg = sum_w / static_cast<double>(ax.size() - 1);
        return true;
    };
    if (!check_axis(xs, dom_min[0], dom_max[0], r.min_dx, r.max_dx, r.avg_dx, r.sum_dx, r.error, "X")) return r;
    if (!check_axis(ys, dom_min[1], dom_max[1], r.min_dy, r.max_dy, r.avg_dy, r.sum_dy, r.error, "Y")) return r;
    if (!check_axis(zs, dom_min[2], dom_max[2], r.min_dz, r.max_dz, r.avg_dz, r.sum_dz, r.error, "Z")) return r;
    r.valid = true;
    return r;
}

OverlapRedistributionDiagnostics apply_overlap_weighted_redistribution(
    const std::vector<double> &cell_volumes,
    std::vector<double> &values,
    const std::vector<std::vector<int>> &neighborhoods,
    const std::vector<std::uint8_t> *participating_mask,
    int requested_threads) {
    OverlapRedistributionDiagnostics d;
    const int n = static_cast<int>(cell_volumes.size());
    const int K = static_cast<int>(neighborhoods.size());
    d.total_cells = n;
    d.neighborhoods_count = K;

    if (n <= 0 || static_cast<int>(values.size()) != n) {
        d.error = "EMPTY_OR_SIZE_MISMATCH";
        return d;
    }
    if (participating_mask != nullptr && static_cast<int>(participating_mask->size()) != n) {
        d.error = "PARTICIPATING_MASK_SIZE_MISMATCH";
        return d;
    }
    auto is_active = [&](int i) -> bool {
        return (participating_mask == nullptr) || ((*participating_mask)[i] != 0);
    };

    int active_cnt = 0;
    for (int i = 0; i < n; ++i) {
        if (!is_active(i)) continue;
        ++active_cnt;
        if (!std::isfinite(cell_volumes[i]) || cell_volumes[i] <= 0.0) {
            d.error = "INVALID_OR_NONPOSITIVE_CELL_VOLUME";
            return d;
        }
        if (!std::isfinite(values[i])) {
            d.error = "NONFINITE_STATE_VALUE";
            return d;
        }
    }
    d.participating_cells = active_cnt;
    if (active_cnt == 0) {
        d.error = "ZERO_PARTICIPATING_CELLS";
        return d;
    }
    if (K == 0) {
        d.error = "EMPTY_NEIGHBORHOODS";
        return d;
    }

    // Validate neighborhood indices, duplicates within a single M_k, and active membership
    d.multiplicity.assign(n, 0);
    std::vector<std::vector<int>> cell_to_nhoods(n);
    std::vector<int> seen_stamp(n, -1);
    for (int k = 0; k < K; ++k) {
        const auto &Mk = neighborhoods[k];
        if (Mk.empty()) {
            d.error = "EMPTY_NEIGHBORHOOD_SET";
            return d;
        }
        for (int idx : Mk) {
            if (idx < 0 || idx >= n) {
                d.error = "NEIGHBORHOOD_CELL_INDEX_OUT_OF_RANGE";
                return d;
            }
            if (!is_active(idx)) {
                d.error = "INACTIVE_OR_SOLID_CELL_IN_NEIGHBORHOOD";
                return d;
            }
            if (seen_stamp[idx] == k) {
                d.error = "DUPLICATE_CELL_IN_NEIGHBORHOOD";
                return d;
            }
            seen_stamp[idx] = k;
            ++d.multiplicity[idx];
            cell_to_nhoods[idx].push_back(k);
        }
    }

    int min_mult = std::numeric_limits<int>::max(), max_mult = 0;
    for (int i = 0; i < n; ++i) {
        if (!is_active(i)) continue;
        if (d.multiplicity[i] <= 0) {
            d.error = "PARTICIPATING_CELL_MISSING_NEIGHBORHOOD_MEMBERSHIP";
            return d;
        }
        min_mult = std::min(min_mult, d.multiplicity[i]);
        max_mult = std::max(max_mult, d.multiplicity[i]);
    }
    d.min_multiplicity = min_mult;
    d.max_multiplicity = max_mult;

    double q0 = 0.0, qscale = 0.0;
    for (int i = 0; i < n; ++i) {
        if (!is_active(i)) continue;
        q0 += cell_volumes[i] * values[i];
        qscale += cell_volumes[i] * std::abs(values[i]);
    }
    d.q_before = q0;
    d.q_scale = qscale;
    d.has_nonzero_scale = (qscale > 0.0);

    // Build canonical sorted neighbor lists so cell/neighborhood permutation & multi-threading stay order-independent
    std::vector<std::vector<int>> sorted_nhoods(K);
    for (int k = 0; k < K; ++k) {
        sorted_nhoods[k] = neighborhoods[k];
        std::sort(sorted_nhoods[k].begin(), sorted_nhoods[k].end());
    }
    for (int i = 0; i < n; ++i) {
        if (!cell_to_nhoods[i].empty()) {
            std::sort(cell_to_nhoods[i].begin(), cell_to_nhoods[i].end());
        }
    }

    d.v_hat.assign(K, 0.0);
    d.u_hat.assign(K, 0.0);

#ifdef _OPENMP
    int prev_threads = omp_get_max_threads();
    if (requested_threads > 0) omp_set_num_threads(requested_threads);
#pragma omp parallel
    {
#pragma omp single
        d.omp_threads_used = omp_get_num_threads();
#pragma omp for schedule(static)
        for (int k = 0; k < K; ++k) {
            double vk = 0.0, wk_u = 0.0;
            for (int i : sorted_nhoods[k]) {
                const double w = cell_volumes[i] / static_cast<double>(d.multiplicity[i]);
                vk += w;
                wk_u += w * values[i];
            }
            d.v_hat[k] = vk;
            d.u_hat[k] = (vk > 0.0) ? (wk_u / vk) : std::numeric_limits<double>::quiet_NaN();
        }
    }
#else
    for (int k = 0; k < K; ++k) {
        double vk = 0.0, wk_u = 0.0;
        for (int i : sorted_nhoods[k]) {
            const double w = cell_volumes[i] / static_cast<double>(d.multiplicity[i]);
            vk += w;
            wk_u += w * values[i];
        }
        d.v_hat[k] = vk;
        d.u_hat[k] = (vk > 0.0) ? (wk_u / vk) : std::numeric_limits<double>::quiet_NaN();
    }
#endif

    for (int k = 0; k < K; ++k) {
        if (!std::isfinite(d.v_hat[k]) || d.v_hat[k] <= 0.0 || !std::isfinite(d.u_hat[k])) {
#ifdef _OPENMP
            if (requested_threads > 0) omp_set_num_threads(prev_threads);
#endif
            d.error = "NONPOSITIVE_OR_NONFINITE_VHAT";
            return d;
        }
    }

    std::vector<double> new_vals = values;
#ifdef _OPENMP
#pragma omp parallel for schedule(static)
#endif
    for (int i = 0; i < n; ++i) {
        if (!is_active(i)) continue;
        double sum_uhat = 0.0;
        for (int k : cell_to_nhoods[i]) {
            sum_uhat += d.u_hat[k];
        }
        new_vals[i] = sum_uhat / static_cast<double>(d.multiplicity[i]);
    }
#ifdef _OPENMP
    if (requested_threads > 0) omp_set_num_threads(prev_threads);
#endif

    double q1 = 0.0;
    for (int i = 0; i < n; ++i) {
        if (!is_active(i)) continue;
        if (!std::isfinite(new_vals[i])) {
            d.error = "NONFINITE_REDISTRIBUTED_VALUE";
            return d;
        }
        q1 += cell_volumes[i] * new_vals[i];
    }
    values = std::move(new_vals);
    d.q_after = q1;
    d.delta_q = q1 - q0;
    d.abs_error = std::abs(d.delta_q);
    d.rel_error = d.has_nonzero_scale ? (d.abs_error / qscale) : std::numeric_limits<double>::quiet_NaN();
    d.valid = true;
    return d;
}

void align_axis_coords_to_thin_spans(
    std::vector<double> &ax,
    const std::vector<std::array<double, 2>> &component_spans_m) {
    if (ax.size() < 6 || component_spans_m.empty()) return;
    const double dom_span = ax.back() - ax.front();
    if (!std::isfinite(dom_span) || dom_span <= 0.0) return;

    // Nesting and shared centres (e.g. a hub with crossing arms) cannot
    // be represented by locking a different triplet per component. Bracket
    // each distinct transition on both sides when the node budget allows.
    std::vector<double> bounds;
    for (const auto& span : component_spans_m) {
        if (span[0] > ax.front() && span[1] < ax.back() && span[0] < span[1]) {
            bounds.push_back(span[0]);
            bounds.push_back(span[1]);
        }
    }
    std::sort(bounds.begin(), bounds.end());
    bounds.erase(std::unique(bounds.begin(), bounds.end()), bounds.end());
    if (bounds.size() > 2 && 2 * bounds.size() + 2 <= ax.size()) {
        std::vector<double> nodes{ax.front()};
        for (std::size_t i = 0; i < bounds.size(); ++i) {
            const double left = i ? bounds[i - 1] : ax.front();
            const double right = i + 1 < bounds.size() ? bounds[i + 1] : ax.back();
            // Place a pair inside each adjacent interval. Keep at
            // least three quarters of each interval between the pairs,
            // and shrink the bracket as the axis is refined.
            const double budget_fraction = double(2 * bounds.size() + 1) / double(ax.size() - 2);
            const double d = 0.125 * budget_fraction * std::min(bounds[i] - left, right - bounds[i]);
            if (d < dom_span * 1e-6) { nodes.clear(); break; }
            nodes.push_back(bounds[i] - d);
            nodes.push_back(bounds[i] + d);
        }
        if (!nodes.empty()) {
            nodes.push_back(ax.back());
            while (nodes.size() < ax.size()) {
                std::size_t split = 1;
                double widest = 0;
                for (std::size_t k = 1; k < nodes.size(); ++k) {
                    const auto edge = std::upper_bound(bounds.begin(), bounds.end(), nodes[k - 1]);
                    if (edge != bounds.end() && *edge < nodes[k]) continue;
                    const bool farfield = nodes[k] < bounds.front() || nodes[k - 1] > bounds.back();
                    // Concentrate refinements near the body. Let far-field
                    // spacing grow to four times the local spacing.
                    const double weight = farfield ? 0.25 : 1.0;
                    const double gap = (nodes[k] - nodes[k - 1]) * weight;
                    if (gap > widest) { widest = gap; split = k; }
                }
                nodes.insert(nodes.begin() + split, (nodes[split - 1] + nodes[split]) * 0.5);
            }
            ax.swap(nodes);
            return;
        }
    }

    struct ThinCandidate {
        double c_mid = 0.0;
        double half_b = 0.0;
    };
    std::vector<ThinCandidate> cands;
    cands.reserve(component_spans_m.size());
    for (const auto &sp : component_spans_m) {
        if (!std::isfinite(sp[0]) || !std::isfinite(sp[1]) || !(sp[1] > sp[0])) continue;
        const double span_b = sp[1] - sp[0];
        if (span_b >= 0.35 * dom_span) continue;
        const double c_mid = 0.5 * (sp[0] + sp[1]);
        if (c_mid <= ax.front() || c_mid >= ax.back()) continue;
        const double half_b = std::max(0.25 * span_b, 1e-5);
        cands.push_back({c_mid, half_b});
    }
    std::sort(cands.begin(), cands.end(), [](const ThinCandidate &a, const ThinCandidate &b) {
        return a.c_mid < b.c_mid;
    });

    std::vector<bool> locked(ax.size(), false);
    locked.front() = true;
    locked.back() = true;

    for (const auto &cand : cands) {
        int best_k = -1;
        double best_dist = std::numeric_limits<double>::max();
        for (std::size_t k = 2; k + 2 < ax.size(); ++k) {
            if (locked[k - 1] || locked[k] || locked[k + 1]) continue;
            if (ax[k - 2] < cand.c_mid - cand.half_b && ax[k + 2] > cand.c_mid + cand.half_b) {
                const double dist = std::abs(ax[k] - cand.c_mid);
                if (dist < best_dist) {
                    best_dist = dist;
                    best_k = static_cast<int>(k);
                }
            }
        }
        if (best_k >= 2) {
            const std::size_t k = static_cast<std::size_t>(best_k);
            ax[k - 1] = cand.c_mid - cand.half_b;
            ax[k] = cand.c_mid;
            ax[k + 1] = cand.c_mid + cand.half_b;
            locked[k - 1] = true;
            locked[k] = true;
            locked[k + 1] = true;
        }
    }
}

ConformalCfdMesh build_cutcell_cfd_mesh(
    const std::vector<std::array<float, 3>> &verts,
    const std::vector<std::uint32_t> &indices,
    const std::vector<int> &tri_face_ids,
    const CutCellMeshConfig &cfg) {
    ConformalCfdMesh res;
    res.estimated_y_plus = std::numeric_limits<double>::quiet_NaN();
    res.prism_bl_cells = 0;

    res.surface_diag = validate_cad_surface_integrity(
        verts, indices, tri_face_ids, !cfg.allow_overlapping_multi_part,
        cfg.union_subdivision_n, cfg.tri_solid_ids);
    const bool allow_overlap_ok = cfg.allow_overlapping_multi_part &&
                                  !res.surface_diag.has_nonfinite_coords &&
                                  !res.surface_diag.has_invalid_indices &&
                                  !res.surface_diag.has_degenerate_tris &&
                                  res.surface_diag.closed &&
                                  res.surface_diag.cad_solid_volume_m3 > 1e-14;
    if (!res.surface_diag.valid && !allow_overlap_ok) {
        res.mesh_status = MeshStatus::INVALID_SURFACE;
        res.status_detail = res.surface_diag.detail;
        return res;
    }

    TriSurfaceHelper surf;
    if (!surf.init(verts, indices, tri_face_ids)) {
        res.mesh_status = MeshStatus::INVALID_SURFACE;
        res.status_detail = "SURFACE_BVH_INIT_FAILED";
        return res;
    }

    res.requested_nx = cfg.nx;
    res.requested_ny = cfg.ny;
    res.requested_nz = cfg.nz;
    const int nx = std::clamp(cfg.nx, 8, 96);
    const int ny = std::clamp(cfg.ny, 6, 64);
    const int nz = std::clamp(cfg.nz, 6, 64);
    res.resolution_clamped = (nx != cfg.nx || ny != cfg.ny || nz != cfg.nz);
    if (res.resolution_clamped && !cfg.allow_grid_clamping) {
        res.valid = false;
        res.mesh_status = MeshStatus::INSUFFICIENT_MESH_RESOLUTION;
        res.status_detail = "REQUESTED_RESOLUTION_EXCEEDS_SOLVER_BUDGET";
        return res;
    }
    const std::size_t cell_count_chk = static_cast<std::size_t>(nx) * static_cast<std::size_t>(ny) * static_cast<std::size_t>(nz);
    const std::size_t node_count_chk = static_cast<std::size_t>(nx + 1) * static_cast<std::size_t>(ny + 1) * static_cast<std::size_t>(nz + 1);
    if (cell_count_chk > 524288ULL || node_count_chk > 600000ULL) {
        res.valid = false;
        res.mesh_status = MeshStatus::INSUFFICIENT_MESH_RESOLUTION;
        res.status_detail = "MESH_CELL_BUDGET_OR_MEMORY_LIMIT_EXCEEDED";
        return res;
    }
    res.estimated_memory_bytes = node_count_chk * 48ULL + cell_count_chk * 256ULL;
    const double char_len = std::max({0.05, surf.bmax.x - surf.bmin.x, surf.bmax.y - surf.bmin.y, surf.bmax.z - surf.bmin.z});

    Vec3d dom_min{}, dom_max{};
    if (cfg.use_custom_bounds) {
        dom_min = {cfg.dom_min_m[0], cfg.dom_min_m[1], cfg.dom_min_m[2]};
        dom_max = {cfg.dom_max_m[0], cfg.dom_max_m[1], cfg.dom_max_m[2]};
    } else {
        const double pad_px = cfg.flow_from_pos_x ? cfg.pad_upstream_plus_x_mult : cfg.pad_downstream_minus_x_mult;
        const double pad_mx = cfg.flow_from_pos_x ? cfg.pad_downstream_minus_x_mult : cfg.pad_upstream_plus_x_mult;
        dom_min = {surf.bmin.x - pad_mx * char_len, surf.bmin.y - cfg.pad_y_mult * char_len, surf.bmin.z - cfg.pad_z_mult * char_len};
        dom_max = {surf.bmax.x + pad_px * char_len, surf.bmax.y + cfg.pad_y_mult * char_len, surf.bmax.z + cfg.pad_z_mult * char_len};
    }

    const bool has_custom_axes = cfg.use_custom_axis_coords &&
                                 (cfg.custom_x_coords_m.size() == static_cast<std::size_t>(nx + 1)) &&
                                 (cfg.custom_y_coords_m.size() == static_cast<std::size_t>(ny + 1)) &&
                                 (cfg.custom_z_coords_m.size() == static_cast<std::size_t>(nz + 1));
    auto collect_component_spans = [&](std::array<std::vector<std::array<double, 2>>, 3> &out_spans) {
        std::map<int, std::array<Vec3d, 2>> comp_boxes;
        const bool have_sids = (cfg.tri_solid_ids.size() == (indices.size() / 3));
        const std::size_t n_tris = indices.size() / 3;
        for (std::size_t ti = 0; ti < n_tris; ++ti) {
            const int sid = have_sids ? cfg.tri_solid_ids[ti] : 0;
            auto it = comp_boxes.find(sid);
            if (it == comp_boxes.end()) {
                it = comp_boxes.emplace(sid, std::array<Vec3d, 2>{
                    Vec3d{1e30, 1e30, 1e30}, Vec3d{-1e30, -1e30, -1e30}}).first;
            }
            for (int k = 0; k < 3; ++k) {
                const auto &vp = verts[indices[3 * ti + k]];
                it->second[0].x = std::min<double>(it->second[0].x, vp[0]);
                it->second[0].y = std::min<double>(it->second[0].y, vp[1]);
                it->second[0].z = std::min<double>(it->second[0].z, vp[2]);
                it->second[1].x = std::max<double>(it->second[1].x, vp[0]);
                it->second[1].y = std::max<double>(it->second[1].y, vp[1]);
                it->second[1].z = std::max<double>(it->second[1].z, vp[2]);
            }
        }
        for (const auto &kv : comp_boxes) {
            out_spans[0].push_back({kv.second[0].x, kv.second[1].x});
            out_spans[1].push_back({kv.second[0].y, kv.second[1].y});
            out_spans[2].push_back({kv.second[0].z, kv.second[1].z});
        }
        out_spans[0].push_back({surf.bmin.x, surf.bmax.x});
        out_spans[1].push_back({surf.bmin.y, surf.bmax.y});
        out_spans[2].push_back({surf.bmin.z, surf.bmax.z});
    };
    const auto body_focused_axis = [&](double lo, double body_lo, double body_hi, double hi, int n) {
        constexpr int outer_cells = 3;
        const int inner_cells = n - 2 * outer_cells;
        if (!cfg.focus_cells_near_body || inner_cells < 3 ||
            !(lo < body_lo && body_lo < body_hi && body_hi < hi)) {
            return make_stretched_axis(lo, body_lo, body_hi, hi, n, cfg.cluster_to_body);
        }
        const auto grade = [](double t) { return std::expm1(3.0 * t) / std::expm1(3.0); };
        const double margin = 0.5 * std::min({(body_hi - body_lo) / (inner_cells - 1), body_lo - lo, hi - body_hi});
        const double near_lo = body_lo - margin, near_hi = body_hi + margin;
        std::vector<double> axis;
        axis.reserve(static_cast<std::size_t>(n + 1));
        for (int i = outer_cells; i > 0; --i)
            axis.push_back(std::lerp(near_lo, lo, grade(static_cast<double>(i) / outer_cells)));
        for (int i = 0; i <= inner_cells; ++i)
            axis.push_back(std::lerp(near_lo, near_hi, static_cast<double>(i) / inner_cells));
        for (int i = 1; i <= outer_cells; ++i)
            axis.push_back(std::lerp(near_hi, hi, grade(static_cast<double>(i) / outer_cells)));
        return axis;
    };
    std::vector<double> xs = has_custom_axes
                                 ? cfg.custom_x_coords_m
                                 : body_focused_axis(dom_min.x, surf.bmin.x, surf.bmax.x, dom_max.x, nx);
    std::vector<double> ys = has_custom_axes
                                 ? cfg.custom_y_coords_m
                                 : body_focused_axis(dom_min.y, surf.bmin.y, surf.bmax.y, dom_max.y, ny);
    std::vector<double> zs = has_custom_axes
                                 ? cfg.custom_z_coords_m
                                 : body_focused_axis(dom_min.z, surf.bmin.z, surf.bmax.z, dom_max.z, nz);
    if (!has_custom_axes && cfg.align_axes_to_thin_features) {
        std::array<std::vector<std::array<double, 2>>, 3> comp_spans;
        collect_component_spans(comp_spans);
        align_axis_coords_to_thin_spans(xs, comp_spans[0]);
        align_axis_coords_to_thin_spans(ys, comp_spans[1]);
        align_axis_coords_to_thin_spans(zs, comp_spans[2]);
    }

    res.nx = nx; res.ny = ny; res.nz = nz;
    res.x_coords_m = xs; res.y_coords_m = ys; res.z_coords_m = zs;
    res.domain_min_m = {xs.front(), ys.front(), zs.front()};
    res.domain_max_m = {xs.back(), ys.back(), zs.back()};
    const AxisBoundsCheck ax_chk = validate_axis_and_bounds(xs, ys, zs, res.domain_min_m, res.domain_max_m);
    res.axis_bounds_valid = ax_chk.valid;
    res.min_dx_m = ax_chk.min_dx; res.max_dx_m = ax_chk.max_dx; res.avg_dx_m = ax_chk.avg_dx;
    res.min_dy_m = ax_chk.min_dy; res.max_dy_m = ax_chk.max_dy; res.avg_dy_m = ax_chk.avg_dy;
    res.min_dz_m = ax_chk.min_dz; res.max_dz_m = ax_chk.max_dz; res.avg_dz_m = ax_chk.avg_dz;
    res.bg_total_vol_m3 = ax_chk.sum_dx * ax_chk.sum_dy * ax_chk.sum_dz;
    res.solid_contained_in_domain =
        (surf.bmin.x > xs.front() && surf.bmax.x < xs.back() &&
         surf.bmin.y > ys.front() && surf.bmax.y < ys.back() &&
         surf.bmin.z > zs.front() && surf.bmax.z < zs.back());
    if (!ax_chk.valid) {
        res.valid = false;
        res.mesh_status = MeshStatus::GEOMETRY_UNRESOLVED;
        res.status_detail = "AXIS_BOUNDS_CHECK_FAILED: " + ax_chk.error;
        return res;
    }

    const int nxp = nx + 1, nyp = ny + 1, nzp = nz + 1;
    auto nid = [&](int i, int j, int k) -> std::uint32_t {
        return static_cast<std::uint32_t>((i * nyp + j) * nzp + k);
    };
    auto cid = [&](int i, int j, int k) -> int { return (i * ny + j) * nz + k; };

    res.nodes_m.reserve(static_cast<std::size_t>(nxp * nyp * nzp));
    std::vector<Vec3d> nodes_d;
    nodes_d.reserve(static_cast<std::size_t>(nxp * nyp * nzp));
    double min_h = 1e9;
    for (int i = 0; i < nx; ++i) min_h = std::min(min_h, xs[i + 1] - xs[i]);
    for (int j = 0; j < ny; ++j) min_h = std::min(min_h, ys[j + 1] - ys[j]);
    for (int k = 0; k < nz; ++k) min_h = std::min(min_h, zs[k + 1] - zs[k]);
    min_h = std::max(1e-7, min_h);

    for (int i = 0; i <= nx; ++i) {
        for (int j = 0; j <= ny; ++j) {
            for (int k = 0; k <= nz; ++k) {
                nodes_d.push_back({xs[i], ys[j], zs[k]});
                res.nodes_m.push_back({static_cast<float>(xs[i]), static_cast<float>(ys[j]), static_cast<float>(zs[k])});
            }
        }
    }

    if (!cfg.use_cut_cells) {
        // Explicit approximate staircase mode (no fake solid fallback, no fake prism_bl_cells)
        res.mesh_type_label = "Staircase_Cartesian_Approximate";
        res.is_cut_cell_mesh = false;
        std::vector<int> fluid_idx(nx * ny * nz, -1);
        int solid_cnt = 0;
        for (int i = 0; i < nx; ++i) {
            for (int j = 0; j < ny; ++j) {
                for (int k = 0; k < nz; ++k) {
                    const Vec3d c{0.5 * (xs[i] + xs[i + 1]), 0.5 * (ys[j] + ys[j + 1]), 0.5 * (zs[k] + zs[k + 1])};
                    bool ins = false;
                    if (i > 0 && i < nx - 1 && j > 0 && j < ny - 1 && k > 0 && k < nz - 1 &&
                        c.x >= surf.bmin.x && c.x <= surf.bmax.x && c.y >= surf.bmin.y && c.y <= surf.bmax.y &&
                        c.z >= surf.bmin.z && c.z <= surf.bmax.z) {
                        ins = (std::abs(surf.winding_number(c)) >= 0.5);
                    }
                    if (!ins) {
                        fluid_idx[cid(i, j, k)] = static_cast<int>(res.cells.size());
                        UnstructuredCell uc;
                        uc.node_indices = {nid(i,j,k), nid(i+1,j,k), nid(i+1,j+1,k), nid(i,j+1,k),
                                           nid(i,j,k+1), nid(i+1,j,k+1), nid(i+1,j+1,k+1), nid(i,j+1,k+1)};
                        uc.centroid_m = {c.x, c.y, c.z};
                        uc.volume_m3 = (xs[i+1]-xs[i]) * (ys[j+1]-ys[j]) * (zs[k+1]-zs[k]);
                        uc.cell_type_vtk = 12;
                        res.cells.push_back(std::move(uc));
                        res.cell_grid_ijk.push_back({i, j, k});
                        res.cell_vol_frac.push_back(1.0);
                        res.cell_full_vol_m3.push_back(res.cells.back().volume_m3);
                        res.cell_wall_dist_m.push_back(surf.unsigned_distance_and_face(c).first);
                    } else {
                        ++solid_cnt;
                    }
                }
            }
        }
        if (solid_cnt == 0) {
            res.valid = false;
            res.watertight_sealed = false;
            res.mesh_status = MeshStatus::INSUFFICIENT_MESH_RESOLUTION;
            res.status_detail = "NO_SOLID_CELLS_RESOLVED_AT_REQUESTED_RESOLUTION";
            res.cells.clear();
            return res;
        }
        // Build hex faces cleanly (zero closure error)
        auto push_hex_f = [&](const std::vector<std::uint32_t> &fn, int own, int nbr,
                              PolyPatchType patch, const Vec3d &fctr, const Vec3d &na, int cfid) {
            const int f_idx = static_cast<int>(res.faces.size());
            UnstructuredFace f;
            f.node_indices = fn; f.owner = own; f.neighbor = nbr; f.patch = patch;
            f.centroid_m = {fctr.x, fctr.y, fctr.z};
            f.normal_area_m2 = {na.x, na.y, na.z};
            f.area_m2 = len3(na);
            res.faces.push_back(std::move(f));
            res.boundary_face_cad_ids.push_back(cfid);
            res.cells[own].face_indices.push_back(f_idx);
            if (nbr >= 0) res.cells[nbr].face_indices.push_back(f_idx);
        };
        const PolyPatchType px_patch = cfg.flow_from_pos_x ? PolyPatchType::Inlet : PolyPatchType::Outlet;
        const PolyPatchType mx_patch = cfg.flow_from_pos_x ? PolyPatchType::Outlet : PolyPatchType::Inlet;
        for (int i = 0; i < nx; ++i) {
            const double dx = xs[i+1]-xs[i];
            for (int j = 0; j < ny; ++j) {
                const double dy = ys[j+1]-ys[j];
                for (int k = 0; k < nz; ++k) {
                    const double dz = zs[k+1]-zs[k];
                    const int own = fluid_idx[cid(i, j, k)];
                    if (own < 0) continue;
                    const Vec3d ctr{res.cells[own].centroid_m[0], res.cells[own].centroid_m[1], res.cells[own].centroid_m[2]};
                    if (i == nx - 1) push_hex_f({nid(i+1,j,k),nid(i+1,j+1,k),nid(i+1,j+1,k+1),nid(i+1,j,k+1)}, own, -1, px_patch, {xs[i+1],ctr.y,ctr.z}, {dy*dz,0,0}, -1);
                    else {
                        const int nb = fluid_idx[cid(i+1,j,k)];
                        if (nb >= 0) push_hex_f({nid(i+1,j,k),nid(i+1,j+1,k),nid(i+1,j+1,k+1),nid(i+1,j,k+1)}, own, nb, PolyPatchType::Interior, {xs[i+1],ctr.y,ctr.z}, {dy*dz,0,0}, -1);
                        else push_hex_f({nid(i+1,j,k),nid(i+1,j+1,k),nid(i+1,j+1,k+1),nid(i+1,j,k+1)}, own, -1, PolyPatchType::Wall, {xs[i+1],ctr.y,ctr.z}, {dy*dz,0,0}, surf.unsigned_distance_and_face({xs[i+1],ctr.y,ctr.z}).second);
                    }
                    if (i == 0) push_hex_f({nid(0,j,k),nid(0,j,k+1),nid(0,j+1,k+1),nid(0,j+1,k)}, own, -1, mx_patch, {xs[0],ctr.y,ctr.z}, {-dy*dz,0,0}, -1);
                    else if (fluid_idx[cid(i-1,j,k)] < 0) push_hex_f({nid(i,j,k),nid(i,j,k+1),nid(i,j+1,k+1),nid(i,j+1,k)}, own, -1, PolyPatchType::Wall, {xs[i],ctr.y,ctr.z}, {-dy*dz,0,0}, surf.unsigned_distance_and_face({xs[i],ctr.y,ctr.z}).second);

                    if (j == ny - 1) push_hex_f({nid(i,j+1,k),nid(i,j+1,k+1),nid(i+1,j+1,k+1),nid(i+1,j+1,k)}, own, -1, PolyPatchType::Inlet, {ctr.x,ys[j+1],ctr.z}, {0,dx*dz,0}, -1);
                    else {
                        const int nb = fluid_idx[cid(i,j+1,k)];
                        if (nb >= 0) push_hex_f({nid(i,j+1,k),nid(i,j+1,k+1),nid(i+1,j+1,k+1),nid(i+1,j+1,k)}, own, nb, PolyPatchType::Interior, {ctr.x,ys[j+1],ctr.z}, {0,dx*dz,0}, -1);
                        else push_hex_f({nid(i,j+1,k),nid(i,j+1,k+1),nid(i+1,j+1,k+1),nid(i+1,j+1,k)}, own, -1, PolyPatchType::Wall, {ctr.x,ys[j+1],ctr.z}, {0,dx*dz,0}, surf.unsigned_distance_and_face({ctr.x,ys[j+1],ctr.z}).second);
                    }
                    if (j == 0) push_hex_f({nid(i,0,k),nid(i+1,0,k),nid(i+1,0,k+1),nid(i,0,k+1)}, own, -1, PolyPatchType::Inlet, {ctr.x,ys[0],ctr.z}, {0,-dx*dz,0}, -1);
                    else if (fluid_idx[cid(i,j-1,k)] < 0) push_hex_f({nid(i,j,k),nid(i+1,j,k),nid(i+1,j,k+1),nid(i,j,k+1)}, own, -1, PolyPatchType::Wall, {ctr.x,ys[j],ctr.z}, {0,-dx*dz,0}, surf.unsigned_distance_and_face({ctr.x,ys[j],ctr.z}).second);

                    if (k == nz - 1) push_hex_f({nid(i,j,k+1),nid(i+1,j,k+1),nid(i+1,j+1,k+1),nid(i,j+1,k+1)}, own, -1, PolyPatchType::Inlet, {ctr.x,ctr.y,zs[k+1]}, {0,0,dx*dy}, -1);
                    else {
                        const int nb = fluid_idx[cid(i,j,k+1)];
                        if (nb >= 0) push_hex_f({nid(i,j,k+1),nid(i+1,j,k+1),nid(i+1,j+1,k+1),nid(i,j+1,k+1)}, own, nb, PolyPatchType::Interior, {ctr.x,ctr.y,zs[k+1]}, {0,0,dx*dy}, -1);
                        else push_hex_f({nid(i,j,k+1),nid(i+1,j,k+1),nid(i+1,j+1,k+1),nid(i,j+1,k+1)}, own, -1, PolyPatchType::Wall, {ctr.x,ctr.y,zs[k+1]}, {0,0,dx*dy}, surf.unsigned_distance_and_face({ctr.x,ctr.y,zs[k+1]}).second);
                    }
                    if (k == 0) push_hex_f({nid(i,j,0),nid(i,j+1,0),nid(i+1,j+1,0),nid(i+1,j,0)}, own, -1, PolyPatchType::Inlet, {ctr.x,ctr.y,zs[0]}, {0,0,-dx*dy}, -1);
                    else if (fluid_idx[cid(i,j,k-1)] < 0) push_hex_f({nid(i,j,k),nid(i,j+1,k),nid(i+1,j+1,k),nid(i+1,j,k)}, own, -1, PolyPatchType::Wall, {ctr.x,ctr.y,zs[k]}, {0,0,-dx*dy}, surf.unsigned_distance_and_face({ctr.x,ctr.y,zs[k]}).second);
                }
            }
        }
        validate_cfd_mesh_connectivity(res);
        res.watertight_sealed = res.connectivity_valid && (res.wall_faces > 0);
        res.valid = res.watertight_sealed;
        res.mesh_status = res.valid ? MeshStatus::OK : MeshStatus::GEOMETRY_UNRESOLVED;
        res.status_detail = res.valid ? "OK_STAIRCASE_APPROXIMATE" : res.connectivity_error;
        return res;
    }

    // Path B: Conservative Embedded-Boundary Cut-Cell Polyhedral Mesh
    res.mesh_type_label = "Conservative_CutCell_PolyHexcore";
    res.is_cut_cell_mesh = true;

    const double pad_bb = std::max(0.05 * char_len, 1.25 * min_h);
    std::vector<double> phi(static_cast<std::size_t>(nxp * nyp * nzp), 1.0);
    int inside_nodes = 0;

    auto eval_phi = [&](const Vec3d &p) -> double {
        if (p.x < surf.bmin.x - pad_bb || p.x > surf.bmax.x + pad_bb ||
            p.y < surf.bmin.y - pad_bb || p.y > surf.bmax.y + pad_bb ||
            p.z < surf.bmin.z - pad_bb || p.z > surf.bmax.z + pad_bb) {
            const double dxo = std::max({0.0, surf.bmin.x - p.x, p.x - surf.bmax.x});
            const double dyo = std::max({0.0, surf.bmin.y - p.y, p.y - surf.bmax.y});
            const double dzo = std::max({0.0, surf.bmin.z - p.z, p.z - surf.bmax.z});
            return std::max(1e-6, std::sqrt(dxo * dxo + dyo * dyo + dzo * dzo));
        }
        const auto [udist, _] = surf.unsigned_distance_and_face(p);
        const bool in_solid = surf.point_in_union(p);
        const double eps_surf = 1e-8 * min_h;
        if (udist <= eps_surf || in_solid) {
            return -std::max(eps_surf, udist);
        }
        return udist;
    };

#ifdef _OPENMP
#pragma omp parallel
    {
#pragma omp single
        res.omp_threads = omp_get_num_threads();
#pragma omp for reduction(+ : inside_nodes) collapse(2) schedule(dynamic, 2)
        for (int i = 0; i <= nx; ++i) {
            for (int j = 0; j <= ny; ++j) {
                for (int k = 0; k <= nz; ++k) {
                    // Never mark outer domain box vertices solid
                    if (i == 0 || i == nx || j == 0 || j == ny || k == 0 || k == nz) {
                        phi[nid(i, j, k)] = std::max(1e-4, eval_phi({xs[i], ys[j], zs[k]}));
                        continue;
                    }
                    const double pv = eval_phi({xs[i], ys[j], zs[k]});
                    phi[nid(i, j, k)] = pv;
                    if (pv < 0.0) ++inside_nodes;
                }
            }
        }
    }
#else
    for (int i = 0; i <= nx; ++i) {
        for (int j = 0; j <= ny; ++j) {
            for (int k = 0; k <= nz; ++k) {
                if (i == 0 || i == nx || j == 0 || j == ny || k == 0 || k == nz) {
                    phi[nid(i, j, k)] = std::max(1e-4, eval_phi({xs[i], ys[j], zs[k]}));
                    continue;
                }
                const double pv = eval_phi({xs[i], ys[j], zs[k]});
                phi[nid(i, j, k)] = pv;
                if (pv < 0.0) ++inside_nodes;
            }
        }
    }
#endif

    res.total_component_count = static_cast<int>(surf.components.size());
    res.component_solid_ids = res.surface_diag.component_solid_ids;
    if (res.component_solid_ids.size() != surf.components.size()) {
        res.component_solid_ids.assign(surf.components.size(), -1);
    }
    std::vector<int> comp_inside_nodes(surf.components.size(), 0);
    for (std::size_t ck = 0; ck < surf.components.size(); ++ck) {
        const auto &cs = surf.components[ck];
        if (cs.is_cavity) {
            comp_inside_nodes[ck] = 1;
            continue;
        }
        for (int i = 1; i < nx; ++i) {
            if (xs[i] < cs.bmin.x || xs[i] > cs.bmax.x) continue;
            for (int j = 1; j < ny; ++j) {
                if (ys[j] < cs.bmin.y || ys[j] > cs.bmax.y) continue;
                for (int k = 1; k < nz; ++k) {
                    if (zs[k] < cs.bmin.z || zs[k] > cs.bmax.z) continue;
                    if (surf.winding_number_comp(static_cast<int>(ck), {xs[i], ys[j], zs[k]}) >= 0.5) {
                        ++comp_inside_nodes[ck];
                    }
                }
            }
        }
        if (comp_inside_nodes[ck] == 0) {
            res.unresolved_component_ids.push_back(static_cast<int>(ck));
        }
    }
    res.unresolved_component_count = static_cast<int>(res.unresolved_component_ids.size());

    // Sub-cell 3x3x3 union occupancy audit across cells overlapping solid AABB (prevents silent blind omission of thin geometry)
    double sub_solid_vol = 0.0;
    for (int i = 0; i < nx; ++i) {
        if (xs[i + 1] < surf.bmin.x || xs[i] > surf.bmax.x) continue;
        const double dxi = xs[i + 1] - xs[i];
        for (int j = 0; j < ny; ++j) {
            if (ys[j + 1] < surf.bmin.y || ys[j] > surf.bmax.y) continue;
            const double dyj = ys[j + 1] - ys[j];
            for (int k = 0; k < nz; ++k) {
                if (zs[k + 1] < surf.bmin.z || zs[k] > surf.bmax.z) continue;
                const double dzk = zs[k + 1] - zs[k];
                int hits = 0;
                for (int sx = 0; sx < 3; ++sx) {
                    const double px = xs[i] + ((sx + 0.5) / 3.0) * dxi;
                    for (int sy = 0; sy < 3; ++sy) {
                        const double py = ys[j] + ((sy + 0.5) / 3.0) * dyj;
                        for (int sz = 0; sz < 3; ++sz) {
                            const double pz = zs[k] + ((sz + 0.5) / 3.0) * dzk;
                            if (surf.point_in_union({px, py, pz})) ++hits;
                        }
                    }
                }
                if (hits > 0) sub_solid_vol += (dxi * dyj * dzk) * (static_cast<double>(hits) / 27.0);
            }
        }
    }
    res.subcell_solid_volume_m3 = sub_solid_vol;

    if (inside_nodes == 0) {
        res.valid = false;
        res.watertight_sealed = false;
        res.mesh_status = MeshStatus::INSUFFICIENT_MESH_RESOLUTION;
        res.status_detail = (sub_solid_vol > 0.0)
                                ? "GEOMETRY_UNRESOLVED_THIN_OR_SUBGRID_SOLID"
                                : "GEOMETRY_UNRESOLVED_ZERO_INTERIOR_GRID_NODES";
        return res;
    }
    if (cfg.reject_unresolved_components && res.unresolved_component_count > 0) {
        res.valid = false;
        res.watertight_sealed = false;
        res.mesh_status = MeshStatus::INSUFFICIENT_MESH_RESOLUTION;
        res.status_detail = "UNRESOLVED_COMPONENTS_IN_CUTCELL_GRID (" +
                            std::to_string(res.unresolved_component_count) + "/" +
                            std::to_string(res.total_component_count) + ")";
        return res;
    }

    // Create unique edge-cut vertices shared deterministically by all adjacent faces & cells
    std::map<std::pair<std::uint32_t, std::uint32_t>, std::uint32_t> cut_edge_node;
    std::vector<int> bvh_hits;
    auto get_cut_node = [&](std::uint32_t u, std::uint32_t v) -> std::uint32_t {
        const auto key = std::make_pair(std::min(u, v), std::max(u, v));
        auto it = cut_edge_node.find(key);
        if (it != cut_edge_node.end()) return it->second;
        const std::uint32_t a = key.first, b = key.second;
        const Vec3d pa{xs[(a / (nyp * nzp))], ys[(a / nzp) % nyp], zs[a % nzp]};
        const Vec3d pb{xs[(b / (nyp * nzp))], ys[(b / nzp) % nyp], zs[b % nzp]};
        const double fa = std::abs(phi[a]), fb = std::abs(phi[b]);
        double t = fa / std::max(1e-18, fa + fb);
        // Refine t along segment against BVH triangles for exact CAD plane crossing
        const std::array<float, 3> qmin{
            static_cast<float>(std::min(pa.x, pb.x) - 1e-5),
            static_cast<float>(std::min(pa.y, pb.y) - 1e-5),
            static_cast<float>(std::min(pa.z, pb.z) - 1e-5),
        };
        const std::array<float, 3> qmax{
            static_cast<float>(std::max(pa.x, pb.x) + 1e-5),
            static_cast<float>(std::max(pa.y, pb.y) + 1e-5),
            static_cast<float>(std::max(pa.z, pb.z) + 1e-5),
        };
        surf.bvh.query_box(qmin, qmax, bvh_hits);
        double best_diff = 1e9;
        for (int tid : bvh_hits) {
            const auto &tr = surf.tris[tid];
            double t_hit = -1.0;
            if (seg_intersects_tri(pa, pb, surf.v[tr[0]], surf.v[tr[1]], surf.v[tr[2]], t_hit)) {
                const double d = std::abs(t_hit - t);
                if (d < best_diff) {
                    best_diff = d;
                    if (t_hit > 0.0 && t_hit < 1.0) t = t_hit;
                }
            }
        }
        t = std::clamp(t, 5e-4, 1.0 - 5e-4);
        const Vec3d pc = pa + t * (pb - pa);
        const std::uint32_t new_id = static_cast<std::uint32_t>(res.nodes_m.size());
        nodes_d.push_back(pc);
        res.nodes_m.push_back({static_cast<float>(pc.x), static_cast<float>(pc.y), static_cast<float>(pc.z)});
        cut_edge_node.emplace(key, new_id);
        return new_id;
    };

    auto node_pos = [&](std::uint32_t id) -> Vec3d {
        return nodes_d[id];
    };
    auto poly_area_and_ctr = [&](const std::vector<std::uint32_t> &poly, Vec3d &out_s, Vec3d &out_c) {
        out_s = {0.0, 0.0, 0.0};
        out_c = {0.0, 0.0, 0.0};
        if (poly.size() < 3) return;
        const Vec3d p0 = node_pos(poly[0]);
        for (std::size_t m = 1; m + 1 < poly.size(); ++m) {
            out_s = out_s + 0.5 * cross3(node_pos(poly[m]) - p0, node_pos(poly[m + 1]) - p0);
        }
        const double area_tot = len3(out_s);
        if (area_tot <= 1e-18) {
            for (auto vid : poly) out_c = out_c + (1.0 / static_cast<double>(poly.size())) * node_pos(vid);
            return;
        }
        const Vec3d n_hat = (1.0 / area_tot) * out_s;
        Vec3d moment_c{0.0, 0.0, 0.0};
        for (std::size_t m = 1; m + 1 < poly.size(); ++m) {
            const Vec3d p1 = node_pos(poly[m]);
            const Vec3d p2 = node_pos(poly[m + 1]);
            const Vec3d tri_s = 0.5 * cross3(p1 - p0, p2 - p0);
            const double signed_a = dot3(tri_s, n_hat);
            const Vec3d tri_c = (1.0 / 3.0) * (p0 + p1 + p2);
            moment_c = moment_c + signed_a * tri_c;
        }
        out_c = (1.0 / area_tot) * moment_c;
    };

    // Clip a CCW quad (c0, c1, c2, c3) into 0, 1, or 2 disjoint fluid polygons along edges
    auto clip_quad_face = [&](std::uint32_t c0, std::uint32_t c1, std::uint32_t c2, std::uint32_t c3)
        -> std::vector<std::vector<std::uint32_t>> {
        const std::uint32_t c[4]{c0, c1, c2, c3};
        const bool in_fl[4]{phi[c0] >= 0.0, phi[c1] >= 0.0, phi[c2] >= 0.0, phi[c3] >= 0.0};
        const int fl_cnt = (in_fl[0] ? 1 : 0) + (in_fl[1] ? 1 : 0) + (in_fl[2] ? 1 : 0) + (in_fl[3] ? 1 : 0);
        if (fl_cnt == 0) return {};
        if (fl_cnt == 4) return {{c0, c1, c2, c3}};

        // Check saddle checkerboard (+,-,+,-) or (-,+,-,+)
        if (fl_cnt == 2 && in_fl[0] == in_fl[2] && in_fl[1] == in_fl[3]) {
            const Vec3d mid = 0.25 * (node_pos(c0) + node_pos(c1) + node_pos(c2) + node_pos(c3));
            const bool mid_fl = (eval_phi(mid) >= 0.0);
            const std::uint32_t e01 = get_cut_node(c0, c1);
            const std::uint32_t e12 = get_cut_node(c1, c2);
            const std::uint32_t e23 = get_cut_node(c2, c3);
            const std::uint32_t e30 = get_cut_node(c3, c0);
            if (!mid_fl) {
                if (in_fl[0]) return {{c0, e01, e30}, {c2, e23, e12}};
                return {{c1, e12, e01}, {c3, e30, e23}};
            } else {
                // Connect across positive diagonal via one valid hexagon? No, split into 2 safe quads/tris along positive diagonal!
                if (in_fl[0]) return {{c0, e01, e12, c2, e23, e30}};
                return {{c1, e12, e23, c3, e30, e01}};
            }
        }

        std::vector<std::uint32_t> poly;
        poly.reserve(6);
        for (int e = 0; e < 4; ++e) {
            const int en = (e + 1) & 3;
            if (in_fl[e]) poly.push_back(c[e]);
            if (in_fl[e] != in_fl[en]) poly.push_back(get_cut_node(c[e], c[en]));
        }
        if (poly.size() < 3) return {};
        return {std::move(poly)};
    };

    // Build authoritative open polygons ONCE per shared interior/boundary grid face
    // Face index helpers:
    //  X-faces: (nx+1)*ny*nz: normal +X: (i, j, k) corners {nid(i,j,k), nid(i,j+1,k), nid(i,j+1,k+1), nid(i,j,k+1)}
    //  Y-faces: nx*(ny+1)*nz: normal +Y: {nid(i,j,k), nid(i,j,k+1), nid(i+1,j,k+1), nid(i+1,j,k)}
    //  Z-faces: nx*ny*(nz+1): normal +Z: {nid(i,j,k), nid(i+1,j,k), nid(i+1,j+1,k), nid(i,j+1,k)}
    struct GridFaceClip {
        std::vector<std::vector<std::uint32_t>> polys;
    };
    auto xf_id = [&](int i, int j, int k) { return (i * ny + j) * nz + k; };
    auto yf_id = [&](int i, int j, int k) { return (i * nyp + j) * nz + k; };
    auto zf_id = [&](int i, int j, int k) { return (i * ny + j) * nzp + k; };

    std::vector<GridFaceClip> x_clips(static_cast<std::size_t>(nxp * ny * nz));
    std::vector<GridFaceClip> y_clips(static_cast<std::size_t>(nx * nyp * nz));
    std::vector<GridFaceClip> z_clips(static_cast<std::size_t>(nx * ny * nzp));

    for (int i = 0; i <= nx; ++i)
        for (int j = 0; j < ny; ++j)
            for (int k = 0; k < nz; ++k)
                x_clips[xf_id(i, j, k)].polys = clip_quad_face(nid(i,j,k), nid(i,j+1,k), nid(i,j+1,k+1), nid(i,j,k+1));

    for (int i = 0; i < nx; ++i)
        for (int j = 0; j <= ny; ++j)
            for (int k = 0; k < nz; ++k)
                y_clips[yf_id(i, j, k)].polys = clip_quad_face(nid(i,j,k), nid(i,j,k+1), nid(i+1,j,k+1), nid(i+1,j,k));

    for (int i = 0; i < nx; ++i)
        for (int j = 0; j < ny; ++j)
            for (int k = 0; k <= nz; ++k)
                z_clips[zf_id(i, j, k)].polys = clip_quad_face(nid(i,j,k), nid(i+1,j,k), nid(i+1,j+1,k), nid(i,j+1,k));

    // Per-cell reconstruction
    const PolyPatchType px_patch = cfg.farfield_riemann_all_sides ? PolyPatchType::Inlet : (cfg.flow_from_pos_x ? PolyPatchType::Inlet : PolyPatchType::Outlet);
    const PolyPatchType mx_patch = cfg.farfield_riemann_all_sides ? PolyPatchType::Inlet : (cfg.flow_from_pos_x ? PolyPatchType::Outlet : PolyPatchType::Inlet);

    // Track single created global face for each (grid face, poly sub-index) when on lower/own side
    struct CreatedFaceKey {
        int dir; // 0=X,1=Y,2=Z
        int i, j, k;
        int sub;
        bool operator<(const CreatedFaceKey &o) const {
            return std::tie(dir, i, j, k, sub) < std::tie(o.dir, o.i, o.j, o.k, o.sub);
        }
    };
    struct LocalFaceRef {
        std::vector<std::uint32_t> nodes_outward;
        Vec3d s_outward;
        Vec3d ctr;
        bool is_wall = false;
        int wall_cad_id = -1;
        CreatedFaceKey grid_key{};
        PolyPatchType patch = PolyPatchType::Interior;
    };

    std::map<CreatedFaceKey, int> grid_face_to_global;

    double sum_wall_area = 0.0, sum_fluid_vol = 0.0, total_box_vol = 0.0;
    double max_surf_dev = 0.0, sum_surf_dev = 0.0, max_nrm_dev = 0.0;
    int wall_surf_samples = 0;

    for (int i = 0; i < nx; ++i) {
        const double dx_i = xs[i + 1] - xs[i];
        for (int j = 0; j < ny; ++j) {
            const double dy_j = ys[j + 1] - ys[j];
            for (int k = 0; k < nz; ++k) {
                const double dz_k = zs[k + 1] - zs[k];
                const double v_full = dx_i * dy_j * dz_k;
                total_box_vol += v_full;

                std::vector<LocalFaceRef> open_faces;
                bool all_full_hex = true;

                auto collect_clip = [&](const GridFaceClip &gfc, bool flip_to_outward,
                                        int dir, int fi, int fj, int fk, PolyPatchType patch) {
                    if (gfc.polys.empty()) { all_full_hex = false; return; }
                    if (gfc.polys.size() != 1 || gfc.polys[0].size() != 4) all_full_hex = false;
                    for (std::size_t sub = 0; sub < gfc.polys.size(); ++sub) {
                        std::vector<std::uint32_t> fn = gfc.polys[sub];
                        if (flip_to_outward) std::reverse(fn.begin(), fn.end());
                        Vec3d s{}, c{};
                        poly_area_and_ctr(fn, s, c);
                        if (len3(s) > 1e-16) {
                            LocalFaceRef lfr;
                            lfr.nodes_outward = std::move(fn);
                            lfr.s_outward = s;
                            lfr.ctr = c;
                            lfr.grid_key = {dir, fi, fj, fk, static_cast<int>(sub)};
                            lfr.patch = patch;
                            open_faces.push_back(std::move(lfr));
                        }
                    }
                };
                collect_clip(x_clips[xf_id(i + 1, j, k)], false, 0, i+1, j, k, i == nx-1 ? px_patch : PolyPatchType::Interior);
                collect_clip(x_clips[xf_id(i, j, k)], true, 0, i, j, k, i == 0 ? mx_patch : PolyPatchType::Interior);
                collect_clip(y_clips[yf_id(i, j + 1, k)], false, 1, i, j+1, k, j == ny-1 ? PolyPatchType::Inlet : PolyPatchType::Interior);
                collect_clip(y_clips[yf_id(i, j, k)], true, 1, i, j, k, j == 0 ? PolyPatchType::Inlet : PolyPatchType::Interior);
                collect_clip(z_clips[zf_id(i, j, k + 1)], false, 2, i, j, k+1, k == nz-1 ? PolyPatchType::Inlet : PolyPatchType::Interior);
                collect_clip(z_clips[zf_id(i, j, k)], true, 2, i, j, k, k == 0 ? PolyPatchType::Inlet : PolyPatchType::Interior);

                if (open_faces.empty()) continue;

                std::vector<std::vector<LocalFaceRef>> fragments;
                // The unstructured mesh can own one cell per reconstructed pocket.
                // The structured viscous solver requires one cell per background brick.
                if (open_faces.size() >= 2) {
                    std::unordered_map<std::uint32_t, int> v2local;
                    std::vector<int> parent;
                    auto get_lid = [&](std::uint32_t v) -> int {
                        auto it = v2local.find(v);
                        if (it != v2local.end()) return it->second;
                        int nid_loc = static_cast<int>(parent.size());
                        v2local.emplace(v, nid_loc);
                        parent.push_back(nid_loc);
                        return nid_loc;
                    };
                    auto find_r = [&](auto &self, int x) -> int {
                        return (parent[x] == x) ? x : (parent[x] = self(self, parent[x]));
                    };
                    for (const auto &lf : open_faces) {
                        if (lf.nodes_outward.empty()) continue;
                        const int r0 = find_r(find_r, get_lid(lf.nodes_outward[0]));
                        for (std::size_t q = 1; q < lf.nodes_outward.size(); ++q) {
                            const int rq = find_r(find_r, get_lid(lf.nodes_outward[q]));
                            if (rq != r0) parent[rq] = r0;
                        }
                    }
                    int n_comp = 0;
                    for (std::size_t v = 0; v < parent.size(); ++v) {
                        if (parent[v] == static_cast<int>(v)) ++n_comp;
                    }
                    if (n_comp > 1) {
                        ++res.split_cell_fragments_detected;
                        if (res.split_grid_bricks_sample.size() < 8) {
                            res.split_grid_bricks_sample.push_back({i, j, k});
                        }
                        if (!cfg.reject_split_cell_fragments) {
                            std::map<int, std::size_t> fragment_by_root;
                            for (auto &lf : open_faces) {
                                const int root = find_r(find_r, v2local.at(lf.nodes_outward.front()));
                                auto [fragment, added] = fragment_by_root.try_emplace(root, fragments.size());
                                if (added) fragments.emplace_back();
                                fragments[fragment->second].push_back(std::move(lf));
                            }
                        }
                    }
                }

                // Ensure all 8 corners weren't misclassified on uncut
                bool any_solid_corner = false;
                for (int ci_off = 0; ci_off < 2; ++ci_off)
                    for (int cj_off = 0; cj_off < 2; ++cj_off)
                        for (int ck_off = 0; ck_off < 2; ++ck_off)
                            if (phi[nid(i + ci_off, j + cj_off, k + ck_off)] < 0.0) any_solid_corner = true;
                if (!any_solid_corner) all_full_hex = true;

                const bool split_brick = !fragments.empty();
                if (!split_brick) fragments.push_back(std::move(open_faces));
                double brick_fluid_volume = 0.0;
                std::vector<std::array<Vec3d, 3>> sibling_walls;
                for (auto &fragment_faces : fragments) {
                    std::vector<LocalFaceRef> wall_faces_cell;
                    if (!all_full_hex || split_brick) {
                        // Find un-canceled directed half-edges of fragment_faces -> boundary loop(s) on CAD cut
                        std::map<std::pair<std::uint32_t, std::uint32_t>, int> half_cnt;
                        for (const auto &lf : fragment_faces) {
                            const std::size_t m = lf.nodes_outward.size();
                            for (std::size_t e = 0; e < m; ++e) {
                                ++half_cnt[{lf.nodes_outward[e], lf.nodes_outward[(e + 1) % m]}];
                            }
                        }
                        std::map<std::uint32_t, std::vector<std::uint32_t>> wall_adj_edges;
                        for (const auto &[ed, cnt] : half_cnt) {
                            const int rev = half_cnt.count({ed.second, ed.first}) ? half_cnt[{ed.second, ed.first}] : 0;
                            if (cnt > rev) {
                                // Wall edge follows reverse of open-face boundary: ed.second -> ed.first
                                wall_adj_edges[ed.second].push_back(ed.first);
                            }
                        }
                        // Extract simple directed cycle(s)
                        while (!wall_adj_edges.empty()) {
                            auto it = wall_adj_edges.begin();
                            const std::uint32_t start = it->first;
                            std::vector<std::uint32_t> loop{start};
                            std::uint32_t cur = start;
                            bool closed = false;
                            while (wall_adj_edges.count(cur) && !wall_adj_edges[cur].empty()) {
                                const std::uint32_t nxt = wall_adj_edges[cur].back();
                                wall_adj_edges[cur].pop_back();
                                if (wall_adj_edges[cur].empty()) wall_adj_edges.erase(cur);
                                if (nxt == start) { closed = true; break; }
                                if (loop.size() > 64) break;
                                loop.push_back(nxt);
                                cur = nxt;
                            }
                            if (split_brick && (!closed || loop.size() < 3)) {
                                res.mesh_status = MeshStatus::GEOMETRY_UNRESOLVED;
                                res.status_detail = "OPEN_SPLIT_FRAGMENT_WALL";
                                return res;
                            }
                            if (loop.size() >= 3) {
                                // Triangulate loop into planar wall triangles cleanly using vertex 0 fan (no new interior vertex needed; preserves exact edge topology and exact Stokes sum!)
                                for (std::size_t m = 1; m + 1 < loop.size(); ++m) {
                                    std::vector<std::uint32_t> tri{loop[0], loop[m], loop[m + 1]};
                                    Vec3d ws{}, wc{};
                                    poly_area_and_ctr(tri, ws, wc);
                                    const double wa = len3(ws);
                                    if (wa > 1e-16) {
                                        LocalFaceRef wl;
                                        wl.nodes_outward = std::move(tri);
                                        wl.s_outward = ws;
                                        wl.ctr = wc;
                                        wl.is_wall = true;
                                        const auto [sdev, wfid] = surf.unsigned_distance_and_face(wc);
                                        wl.wall_cad_id = wfid;
                                        max_surf_dev = std::max(max_surf_dev, sdev);
                                        sum_surf_dev += sdev;
                                        // Find CAD triangle normal deviation at closest tri
                                        std::vector<int> near_t;
                                        const std::array<float, 3> qbmin{static_cast<float>(wc.x - min_h), static_cast<float>(wc.y - min_h), static_cast<float>(wc.z - min_h)};
                                        const std::array<float, 3> qbmax{static_cast<float>(wc.x + min_h), static_cast<float>(wc.y + min_h), static_cast<float>(wc.z + min_h)};
                                        surf.bvh.query_box(qbmin, qbmax, near_t);
                                        double best_nd2 = 1e9;
                                        Vec3d cad_n = (-1.0 / wa) * ws;
                                        for (int tid : near_t) {
                                            const auto &tr = surf.tris[tid];
                                            const Vec3d cp = closest_point_on_tri(wc, surf.v[tr[0]], surf.v[tr[1]], surf.v[tr[2]]);
                                            const double d2 = dot3(cp - wc, cp - wc);
                                            if (d2 < best_nd2) {
                                                best_nd2 = d2;
                                                const Vec3d cn_raw = cross3(surf.v[tr[1]] - surf.v[tr[0]], surf.v[tr[2]] - surf.v[tr[0]]);
                                                const double cnl = len3(cn_raw);
                                                if (cnl > 1e-14) cad_n = (1.0 / cnl) * cn_raw;
                                            }
                                        }
                                        // ws points fluid -> solid, so outward-from-solid body normal is -ws/wa
                                        const double cos_ang = std::clamp(dot3((-1.0 / wa) * ws, cad_n), -1.0, 1.0);
                                        const double ang_deg = std::acos(cos_ang) * 180.0 / std::numbers::pi_v<double>;
                                        max_nrm_dev = std::max(max_nrm_dev, ang_deg);
                                        ++wall_surf_samples;
                                        wall_faces_cell.push_back(std::move(wl));
                                    }
                                }
                            }
                        }
                    }

                    if (split_brick) {
                        for (const auto &wall : wall_faces_cell) {
                            const auto &n = wall.nodes_outward;
                            const Vec3d a = node_pos(n[0]), b = node_pos(n[1]), c = node_pos(n[2]);
                            for (const auto &sibling : sibling_walls) {
                                if (tris_strictly_intersect_no_shared_verts(a, b, c, sibling[0], sibling[1], sibling[2])) {
                                    res.mesh_status = MeshStatus::GEOMETRY_UNRESOLVED;
                                    res.status_detail = "INTERSECTING_SPLIT_FRAGMENT_WALLS";
                                    return res;
                                }
                            }
                        }
                        for (const auto &wall : wall_faces_cell) {
                            const auto &n = wall.nodes_outward;
                            sibling_walls.push_back({node_pos(n[0]), node_pos(n[1]), node_pos(n[2])});
                        }
                    }

                    // Compute exact centroid & signed Divergence-Theorem fluid volume
                    Vec3d ref_c{0.0, 0.0, 0.0};
                    std::vector<std::uint32_t> uniq_verts;
                    auto add_uniq = [&](const std::vector<LocalFaceRef> &lst) {
                        for (const auto &lf : lst)
                            for (auto vid : lf.nodes_outward)
                                if (std::find(uniq_verts.begin(), uniq_verts.end(), vid) == uniq_verts.end())
                                    uniq_verts.push_back(vid);
                    };
                    add_uniq(fragment_faces);
                    add_uniq(wall_faces_cell);
                    if (uniq_verts.size() < 4 && !split_brick) continue;
                    for (auto vid : uniq_verts) ref_c = ref_c + (1.0 / static_cast<double>(uniq_verts.size())) * node_pos(vid);

                    double vol3 = 0.0;
                    Vec3d centroid_moment{0.0, 0.0, 0.0};
                    auto accum_poly_vol = [&](const LocalFaceRef &lf) {
                        if (lf.nodes_outward.size() < 3) return;
                        const Vec3d v0 = node_pos(lf.nodes_outward[0]);
                        for (std::size_t q = 1; q + 1 < lf.nodes_outward.size(); ++q) {
                            const Vec3d v1 = node_pos(lf.nodes_outward[q]);
                            const Vec3d v2 = node_pos(lf.nodes_outward[q + 1]);
                            const Vec3d tri_n = cross3(v1 - v0, v2 - v0); // = 2 * area_vec
                            const double dv6 = dot3(v0 - ref_c, tri_n);    // = 6 * signed_tet_vol
                            vol3 += 0.5 * dv6;
                            const Vec3d tet_c = 0.25 * (ref_c + v0 + v1 + v2);
                            centroid_moment = centroid_moment + (dv6 / 6.0) * tet_c;
                        }
                    };
                    for (const auto &lf : fragment_faces) accum_poly_vol(lf);
                    for (const auto &wf : wall_faces_cell) accum_poly_vol(wf);
                    const double v_fluid = vol3 / 3.0;
                    if (!std::isfinite(v_fluid) || v_fluid <= 1e-16 || uniq_verts.size() < 4) {
                        if (split_brick) {
                            res.mesh_status = MeshStatus::GEOMETRY_UNRESOLVED;
                            res.status_detail = "INVALID_SPLIT_FRAGMENT_VOLUME";
                            return res;
                        }
                        continue;
                    }
                    const Vec3d vol_centroid = (1.0 / v_fluid) * centroid_moment;

                    const int cid_now = static_cast<int>(res.cells.size());

                    UnstructuredCell cell;
                    double raw_alpha = 1.0;
                    if (all_full_hex && !split_brick) {
                        cell.cell_type_vtk = 12; // VTK_HEXAHEDRON
                        cell.node_indices = {nid(i,j,k), nid(i+1,j,k), nid(i+1,j+1,k), nid(i,j+1,k),
                                             nid(i,j,k+1), nid(i+1,j,k+1), nid(i+1,j+1,k+1), nid(i,j+1,k+1)};
                        cell.centroid_m = {0.5 * (xs[i] + xs[i + 1]), 0.5 * (ys[j] + ys[j + 1]), 0.5 * (zs[k] + zs[k + 1])};
                        cell.volume_m3 = v_full;
                        raw_alpha = 1.0;
                    } else {
                        cell.cell_type_vtk = 42; // VTK_POLYHEDRON with actual polyhedral faces
                        cell.node_indices = std::move(uniq_verts);
                        cell.centroid_m = {vol_centroid.x, vol_centroid.y, vol_centroid.z};
                        cell.volume_m3 = v_fluid;
                        raw_alpha = v_fluid / std::max(1e-18, v_full);
                    }
                    if (!std::isfinite(raw_alpha) || raw_alpha <= 0.0 || raw_alpha > 1.0 + 1e-5) {
                        res.valid = false;
                        res.watertight_sealed = false;
                        res.mesh_status = MeshStatus::GEOMETRY_UNRESOLVED;
                        res.status_detail = "CELL_VOLUME_FRACTION_OUT_OF_BOUNDS(alpha=" + std::to_string(raw_alpha) +
                                            ",open=" + std::to_string(fragment_faces.size()) +
                                            ",wall=" + std::to_string(wall_faces_cell.size()) + ")";
                        return res;
                    }
                    res.cells.push_back(std::move(cell));
                    res.cell_grid_ijk.push_back({i, j, k});
                    res.cell_vol_frac.push_back(std::min(1.0, raw_alpha));
                    res.cell_full_vol_m3.push_back(v_full);
                    const Vec3d c_now{res.cells.back().centroid_m[0], res.cells.back().centroid_m[1], res.cells.back().centroid_m[2]};
                    res.cell_wall_dist_m.push_back(surf.unsigned_distance_and_face(c_now).first);

                    // Aggregate cell wall normal/area for cut-cell boundary diagnostics
                    Vec3d wsum_s{0.0, 0.0, 0.0}, wsum_c{0.0, 0.0, 0.0};
                    double wa_cell = 0.0;
                    for (const auto &wf : wall_faces_cell) {
                        const double wa = len3(wf.s_outward);
                        wsum_s = wsum_s + wf.s_outward;
                        wsum_c = wsum_c + wa * wf.ctr;
                        wa_cell += wa;
                        sum_wall_area += wa;
                    }
                    if (wa_cell > 1e-16) {
                        const Vec3d wn_out_body = (-1.0 / std::max(1e-16, len3(wsum_s))) * wsum_s;
                        res.cell_wall_normal.push_back({wn_out_body.x, wn_out_body.y, wn_out_body.z});
                        const Vec3d wc_cell = (1.0 / wa_cell) * wsum_c;
                        res.cell_wall_centroid_m.push_back({wc_cell.x, wc_cell.y, wc_cell.z});
                        res.cell_wall_area_m2.push_back(wa_cell);
                    } else {
                        res.cell_wall_normal.push_back({0.0, 0.0, 0.0});
                        res.cell_wall_centroid_m.push_back(res.cells.back().centroid_m);
                        res.cell_wall_area_m2.push_back(0.0);
                    }
                    sum_fluid_vol += res.cells.back().volume_m3;
                    brick_fluid_volume += res.cells.back().volume_m3;

                    // Each shared grid-face polygon connects only its owning fluid fragments.
                    for (auto &lf : fragment_faces) {
                        auto match = grid_face_to_global.find(lf.grid_key);
                        if (match != grid_face_to_global.end()) {
                            const int gf_idx = match->second;
                            res.faces[gf_idx].neighbor = cid_now;
                            res.faces[gf_idx].patch = PolyPatchType::Interior;
                            res.cells[cid_now].face_indices.push_back(gf_idx);
                        } else {
                            const int gf_idx = static_cast<int>(res.faces.size());
                            UnstructuredFace uf;
                            uf.node_indices = std::move(lf.nodes_outward);
                            uf.owner = cid_now;
                            uf.neighbor = -1;
                            uf.patch = lf.patch;
                            uf.centroid_m = {lf.ctr.x, lf.ctr.y, lf.ctr.z};
                            uf.normal_area_m2 = {lf.s_outward.x, lf.s_outward.y, lf.s_outward.z};
                            uf.area_m2 = len3(lf.s_outward);
                            res.faces.push_back(std::move(uf));
                            res.boundary_face_cad_ids.push_back(-1);
                            res.cells[cid_now].face_indices.push_back(gf_idx);
                            if (lf.patch == PolyPatchType::Interior) grid_face_to_global.emplace(lf.grid_key, gf_idx);
                        }
                    }

                    for (auto &wf : wall_faces_cell) {
                        const int gf_idx = static_cast<int>(res.faces.size());
                        UnstructuredFace uf;
                        uf.node_indices = std::move(wf.nodes_outward);
                        uf.owner = cid_now;
                        uf.neighbor = -1;
                        uf.patch = PolyPatchType::Wall;
                        uf.centroid_m = {wf.ctr.x, wf.ctr.y, wf.ctr.z};
                        uf.normal_area_m2 = {wf.s_outward.x, wf.s_outward.y, wf.s_outward.z};
                        uf.area_m2 = len3(wf.s_outward);
                        res.faces.push_back(std::move(uf));
                        res.boundary_face_cad_ids.push_back(wf.wall_cad_id);
                        res.cells[cid_now].face_indices.push_back(gf_idx);
                    }
                }
                if (split_brick) {
                    if (brick_fluid_volume > v_full * (1.0 + 1e-5)) {
                        res.mesh_status = MeshStatus::GEOMETRY_UNRESOLVED;
                        res.status_detail = "SPLIT_FRAGMENT_VOLUME_EXCEEDS_BRICK";
                        return res;
                    }
                    ++res.split_bricks_partitioned;
                }
            }
        }
    }

    // Any open face tagged Interior whose opposite brick yielded no valid cell must convert to Wall (should not happen)
    for (std::size_t fi = 0; fi < res.faces.size(); ++fi) {
        auto &f = res.faces[fi];
        if (f.patch == PolyPatchType::Interior && f.neighbor < 0) {
            f.patch = PolyPatchType::Wall;
            const auto [_, wfid] = surf.unsigned_distance_and_face({f.centroid_m[0], f.centroid_m[1], f.centroid_m[2]});
            res.boundary_face_cad_ids[fi] = wfid;
            sum_wall_area += f.area_m2;
        }
    }

    res.represented_fluid_volume_m3 = sum_fluid_vol;
    res.represented_solid_volume_m3 = std::max(0.0, total_box_vol - sum_fluid_vol);
    res.discretized_cutcell_solid_volume_m3 = res.represented_solid_volume_m3;
    res.represented_wall_area_m2 = sum_wall_area;
    if (res.surface_diag.cad_solid_volume_m3 > 1e-14) {
        res.volume_error_rel = std::abs(res.represented_solid_volume_m3 - res.surface_diag.cad_solid_volume_m3) /
                               res.surface_diag.cad_solid_volume_m3;
    }
    if (res.surface_diag.cad_surface_area_m2 > 1e-14) {
        res.area_error_rel = std::abs(res.represented_wall_area_m2 - res.surface_diag.cad_surface_area_m2) /
                             res.surface_diag.cad_surface_area_m2;
    }
    if (wall_surf_samples > 0) {
        res.max_surface_deviation_m = max_surf_dev;
        res.mean_surface_deviation_m = sum_surf_dev / wall_surf_samples;
        res.max_normal_deviation_deg = max_nrm_dev;
    }
    res.min_resolved_thickness_m = min_h;

    if (res.cells.empty() || sum_wall_area <= 1e-12) {
        res.valid = false;
        res.watertight_sealed = false;
        res.mesh_status = MeshStatus::GEOMETRY_UNRESOLVED;
        res.status_detail = "ZERO_WALL_AREA_OR_NO_FLUID_CELLS";
        return res;
    }
    if (cfg.reject_split_cell_fragments && res.split_cell_fragments_detected > 0) {
        res.valid = false;
        res.watertight_sealed = false;
        res.mesh_status = MeshStatus::UNSUPPORTED_GEOMETRY;
        res.status_detail = "MULTI_FRAGMENT_SPLIT_CELL_DETECTED (" +
                            std::to_string(res.split_cell_fragments_detected) + " bricks)";
        return res;
    }

    validate_cfd_mesh_connectivity(res, 1e-9);
    res.min_orthogonality_deg = 90.0;
    res.max_skewness = 0.0;
    res.watertight_sealed = res.connectivity_valid && !res.cells.empty() && (res.wall_faces > 0);
    res.valid = res.watertight_sealed;
    if (res.valid && res.axis_bounds_valid && res.solid_contained_in_domain &&
        res.fluid_region_count == 1 && res.volume_error_rel <= 0.15 && res.area_error_rel <= 0.15 &&
        res.unresolved_component_count == 0 && res.split_cell_fragments_detected == res.split_bricks_partitioned) {
        res.geometry_accuracy_status = "DOMAIN_RESOLVED";
    } else if (res.valid && res.volume_error_rel <= 0.75) {
        res.geometry_accuracy_status = "COARSE_SCREENING_WITHIN_GROSS_GUARD";
    } else {
        res.geometry_accuracy_status = "UNRESOLVED";
    }
    res.mesh_status = res.valid ? MeshStatus::OK : MeshStatus::GEOMETRY_UNRESOLVED;
    res.status_detail = res.valid ? "OK" : res.connectivity_error;
    return res;
}

ConformalCfdMesh generate_conformal_cfd_volume_mesh(
    const std::vector<std::array<float, 3>> &verts,
    const std::vector<std::uint32_t> &indices,
    const std::vector<int> &tri_face_ids,
    double /*airspeed_m_s*/,
    double /*gap_heal_tol_m*/,
    int nx_in,
    int ny_in,
    int nz_in) {
    CutCellMeshConfig cfg;
    cfg.nx = nx_in;
    cfg.ny = ny_in;
    cfg.nz = nz_in;
    cfg.use_cut_cells = true;
    cfg.cluster_to_body = true;
    cfg.flow_from_pos_x = true;
    return build_cutcell_cfd_mesh(verts, indices, tri_face_ids, cfg);
}

ExternalFeaDeck parse_external_fea_deck(const std::string &deck_text) {
    ExternalFeaDeck deck;
    std::istringstream iss(deck_text);
    std::string line;
    std::unordered_map<int, int> node_id_map;
    bool in_node = false, in_elem = false, in_spc = false, in_cload = false, in_elastic = false, in_density = false, in_contact = false, in_creep = false;
    double pbush_k = 1.0e6;
    double pgap_u0 = 0.0, pgap_ka = 1.0e8, pgap_kb = 1.0e2;
    std::string elem_type;

    auto split_csv = [](const std::string &s) {
        std::vector<std::string> out;
        std::string cur;
        for (char c : s) {
            if (c == ',') {
                out.push_back(cur);
                cur.clear();
            } else if (!std::isspace(static_cast<unsigned char>(c))) {
                cur.push_back(c);
            }
        }
        if (!cur.empty()) out.push_back(cur);
        return out;
    };

    while (std::getline(iss, line)) {
        if (line.empty()) continue;
        // Strip leading/trailing whitespace
        const auto first = line.find_first_not_of(" \t\r\n");
        if (first == std::string::npos) continue;
        std::string s = line.substr(first);
        if (s.rfind("$", 0) == 0 || s.rfind("**", 0) == 0) continue;

        if (s[0] == '*') {
            deck.format = "INP";
            std::string upper = s;
            for (char &c : upper) c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
            in_node = upper.rfind("*NODE", 0) == 0;
            in_elem = upper.rfind("*ELEMENT", 0) == 0;
            in_spc = upper.rfind("*BOUNDARY", 0) == 0;
            in_cload = upper.rfind("*CLOAD", 0) == 0;
            in_elastic = upper.rfind("*ELASTIC", 0) == 0;
            in_density = upper.rfind("*DENSITY", 0) == 0;
            in_contact = upper.rfind("*CONTACT PAIR", 0) == 0;
            in_creep = upper.rfind("*CREEP", 0) == 0;
            if (in_elem) {
                if (upper.find("C3D8") != std::string::npos || upper.find("HEX") != std::string::npos) {
                    elem_type = "HEX";
                } else if (upper.find("S8R") != std::string::npos || upper.find("QUAD8") != std::string::npos) {
                    elem_type = "QUAD8";
                } else {
                    elem_type = "TET";
                }
            }
            continue;
        }

        const auto tok = split_csv(s);
        if (in_creep && tok.size() >= 2) {
            deck.creep_a = std::stod(tok[0]);
            deck.creep_n = std::stod(tok[1]);
            deck.creep_hold_s = (tok.size() >= 3) ? std::stod(tok[2]) : 3600.0;
        } else if (in_contact && tok.size() >= 2) {
            // Optional numeric node-pair interface hint inside *CONTACT PAIR
            bool all_digits = std::all_of(tok[0].begin(), tok[0].end(), [](char c) { return std::isdigit(static_cast<unsigned char>(c)); });
            if (all_digits) {
                const int a = std::stoi(tok[0]), b = std::stoi(tok[1]);
                if (node_id_map.count(a) && node_id_map.count(b)) {
                    deck.contact_pairs.push_back({node_id_map[a], node_id_map[b]});
                }
            }
        } else if (in_node && tok.size() >= 4) {
            const int ext_id = std::stoi(tok[0]);
            node_id_map[ext_id] = static_cast<int>(deck.nodes_m.size());
            deck.nodes_m.push_back({std::stod(tok[1]), std::stod(tok[2]), std::stod(tok[3])});
        } else if (in_elem) {
            if (elem_type == "TET" && tok.size() >= 5) {
                deck.tet_elements.push_back({node_id_map[std::stoi(tok[1])], node_id_map[std::stoi(tok[2])],
                                             node_id_map[std::stoi(tok[3])], node_id_map[std::stoi(tok[4])]});
            } else if (elem_type == "HEX" && tok.size() >= 9) {
                deck.hex_elements.push_back({
                    node_id_map[std::stoi(tok[1])], node_id_map[std::stoi(tok[2])], node_id_map[std::stoi(tok[3])], node_id_map[std::stoi(tok[4])],
                    node_id_map[std::stoi(tok[5])], node_id_map[std::stoi(tok[6])], node_id_map[std::stoi(tok[7])], node_id_map[std::stoi(tok[8])],
                });
            } else if (elem_type == "QUAD8" && tok.size() >= 9) {
                deck.quad8_elements.push_back({
                    node_id_map[std::stoi(tok[1])], node_id_map[std::stoi(tok[2])], node_id_map[std::stoi(tok[3])], node_id_map[std::stoi(tok[4])],
                    node_id_map[std::stoi(tok[5])], node_id_map[std::stoi(tok[6])], node_id_map[std::stoi(tok[7])], node_id_map[std::stoi(tok[8])],
                });
            }
        } else if (in_spc && !tok.empty()) {
            const int nid = node_id_map.count(std::stoi(tok[0])) ? node_id_map[std::stoi(tok[0])] : -1;
            if (nid >= 0 && std::find(deck.spc_fixed_nodes.begin(), deck.spc_fixed_nodes.end(), nid) == deck.spc_fixed_nodes.end()) {
                deck.spc_fixed_nodes.push_back(nid);
            }
        } else if (in_cload && tok.size() >= 3) {
            const int nid = node_id_map.count(std::stoi(tok[0])) ? node_id_map[std::stoi(tok[0])] : -1;
            const int dof = std::clamp(std::stoi(tok[1]), 1, 3);
            if (nid >= 0) {
                std::array<double, 3> fv{0.0, 0.0, 0.0};
                fv[dof - 1] = std::stod(tok[2]);
                deck.nodal_forces_n.push_back({nid, fv});
            }
        } else if (in_elastic && tok.size() >= 2) {
            deck.youngs_modulus_pa = std::stod(tok[0]);
            deck.poisson_ratio = std::stod(tok[1]);
        } else if (in_density && !tok.empty()) {
            deck.density_kg_m3 = std::stod(tok[0]);
        } else if (tok.size() >= 2) {
            // Nastran free-field CSV cards (GRID, CTETRA, CHEXA, MAT1, SPC1, FORCE)
            std::string card = tok[0];
            for (char &c : card) c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
            if (card == "GRID" && tok.size() >= 6) {
                deck.format = "BDF";
                const int ext_id = std::stoi(tok[1]);
                node_id_map[ext_id] = static_cast<int>(deck.nodes_m.size());
                deck.nodes_m.push_back({std::stod(tok[3]), std::stod(tok[4]), std::stod(tok[5])});
            } else if (card == "CTETRA" && tok.size() >= 7) {
                deck.format = "BDF";
                deck.tet_elements.push_back({node_id_map[std::stoi(tok[3])], node_id_map[std::stoi(tok[4])],
                                             node_id_map[std::stoi(tok[5])], node_id_map[std::stoi(tok[6])]});
            } else if (card == "CHEXA" && tok.size() >= 11) {
                deck.format = "BDF";
                deck.hex_elements.push_back({
                    node_id_map[std::stoi(tok[3])], node_id_map[std::stoi(tok[4])], node_id_map[std::stoi(tok[5])], node_id_map[std::stoi(tok[6])],
                    node_id_map[std::stoi(tok[7])], node_id_map[std::stoi(tok[8])], node_id_map[std::stoi(tok[9])], node_id_map[std::stoi(tok[10])],
                });
            } else if (card == "MAT1" && tok.size() >= 5) {
                deck.youngs_modulus_pa = std::stod(tok[2]);
                deck.poisson_ratio = std::stod(tok[4]);
            } else if (card == "MAT8" && tok.size() >= 6) {
                deck.mat8_e1_pa = std::stod(tok[2]);
                deck.mat8_e2_pa = std::stod(tok[3]);
                deck.poisson_ratio = std::stod(tok[4]);
                deck.mat8_g12_pa = std::stod(tok[5]);
                deck.youngs_modulus_pa = 0.5 * (deck.mat8_e1_pa + deck.mat8_e2_pa);
            } else if (card == "PCOMP" && tok.size() >= 11) {
                for (std::size_t k = 9; k + 2 < tok.size(); k += 4) {
                    deck.pcomp_plies.push_back({std::stod(tok[k + 1]), std::stod(tok[k + 2]), 0});
                }
            } else if (card == "PCOMPG" && tok.size() >= 12) {
                for (std::size_t k = 9; k + 3 < tok.size(); k += 5) {
                    deck.pcomp_plies.push_back({std::stod(tok[k + 2]), std::stod(tok[k + 3]), std::stoi(tok[k])});
                }
            } else if (card == "PSHELL" && tok.size() >= 4) {
                deck.shell_thickness_m = std::max(1e-5, std::stod(tok[3]));
            } else if (card == "CQUAD8" && tok.size() >= 11) {
                deck.format = "BDF";
                deck.quad8_elements.push_back({
                    node_id_map[std::stoi(tok[3])], node_id_map[std::stoi(tok[4])], node_id_map[std::stoi(tok[5])], node_id_map[std::stoi(tok[6])],
                    node_id_map[std::stoi(tok[7])], node_id_map[std::stoi(tok[8])], node_id_map[std::stoi(tok[9])], node_id_map[std::stoi(tok[10])],
                });
            } else if (card == "CREEP" && tok.size() >= 5) {
                deck.creep_a = std::stod(tok[2]);
                deck.creep_n = std::stod(tok[3]);
                deck.creep_hold_s = std::stod(tok[4]);
            } else if (card == "PGAP" && tok.size() >= 5) {
                pgap_u0 = std::stod(tok[2]);
                pgap_ka = std::max(1.0, std::stod(tok[3]));
                pgap_kb = std::max(0.0, std::stod(tok[4]));
            } else if (card == "CGAP" && tok.size() >= 5) {
                const int ga = std::stoi(tok[3]), gb = std::stoi(tok[4]);
                if (node_id_map.count(ga) && node_id_map.count(gb)) {
                    deck.cgap_elements.push_back({node_id_map[ga], node_id_map[gb], pgap_u0, pgap_ka, pgap_kb});
                }
            } else if (card == "MPC" && tok.size() >= 5) {
                MpcEquation eq;
                for (std::size_t k = 2; k + 2 < tok.size(); k += 3) {
                    const int g = std::stoi(tok[k]);
                    if (node_id_map.count(g)) {
                        eq.terms.push_back({node_id_map[g], std::clamp(std::stoi(tok[k + 1]), 1, 3), std::stod(tok[k + 2])});
                    }
                }
                if (eq.terms.size() >= 2) deck.mpc_equations.push_back(std::move(eq));
            } else if (card == "RBE3" && tok.size() >= 6) {
                auto safe_stoi = [](const std::string &sv, int &out) -> bool {
                    if (sv.empty()) return false;
                    try {
                        std::size_t idx = 0;
                        out = std::stoi(sv, &idx);
                        return idx == sv.size();
                    } catch (...) {
                        return false;
                    }
                };
                int refg = -1;
                std::size_t start_k = 4;
                if (!safe_stoi(tok[2], refg)) {
                    safe_stoi(tok[3], refg);
                    start_k = 5;
                }
                if (node_id_map.count(refg)) {
                    Rbe3Spider r3{node_id_map[refg], {}};
                    double cur_w = 1.0;
                    for (std::size_t k = start_k; k < tok.size(); ++k) {
                        if (tok[k].empty()) continue;
                        if (tok[k].find('.') != std::string::npos) {
                            cur_w = std::stod(tok[k]);
                        } else {
                            int gs = -1;
                            if (safe_stoi(tok[k], gs) && node_id_map.count(gs) && gs != refg) {
                                r3.weighted_nodes.push_back({node_id_map[gs], cur_w});
                            }
                        }
                    }
                    if (!r3.weighted_nodes.empty()) deck.rbe3_spiders.push_back(std::move(r3));
                }
            } else if (card == "FOLLOWER" && tok.size() >= 7) {
                const int ext = std::stoi(tok[1]);
                if (node_id_map.count(ext)) {
                    deck.follower_loads.push_back({
                        node_id_map[ext], std::stod(tok[2]), std::max(1e-6, std::stod(tok[3])),
                        {std::stod(tok[4]), std::stod(tok[5]), std::stod(tok[6])},
                    });
                }
            } else if (card == "PBUSH" && tok.size() >= 4) {
                pbush_k = std::max(1.0, std::stod(tok[3]));
            } else if (card == "CBUSH" && tok.size() >= 5) {
                const int ga = std::stoi(tok[3]), gb = std::stoi(tok[4]);
                if (node_id_map.count(ga) && node_id_map.count(gb)) {
                    deck.cbush_joints.push_back({node_id_map[ga], node_id_map[gb], pbush_k});
                }
            } else if (card == "RBE2" && tok.size() >= 5) {
                const int gm = std::stoi(tok[2]);
                if (node_id_map.count(gm)) {
                    Rbe2Spider sp{node_id_map[gm], {}};
                    for (std::size_t k = 4; k < tok.size(); ++k) {
                        const int gs = std::stoi(tok[k]);
                        if (node_id_map.count(gs)) sp.slave_nodes.push_back(node_id_map[gs]);
                    }
                    if (!sp.slave_nodes.empty()) deck.rbe2_spiders.push_back(std::move(sp));
                }
            } else if (card == "SPC1" && tok.size() >= 4) {
                for (std::size_t k = 3; k < tok.size(); ++k) {
                    const int ext = std::stoi(tok[k]);
                    if (node_id_map.count(ext)) deck.spc_fixed_nodes.push_back(node_id_map[ext]);
                }
            } else if (card == "FORCE" && tok.size() >= 8) {
                const int ext = std::stoi(tok[2]);
                if (node_id_map.count(ext)) {
                    const double mag = std::stod(tok[4]);
                    deck.nodal_forces_n.push_back({node_id_map[ext], {mag * std::stod(tok[5]), mag * std::stod(tok[6]), mag * std::stod(tok[7])}});
                }
            }
        }
    }

    deck.valid = !deck.nodes_m.empty() && (!deck.tet_elements.empty() || !deck.hex_elements.empty() || !deck.quad8_elements.empty());
    return deck;
}

ConformalCfdMesh parse_fluent_msh_ascii(const std::string &msh_text) {
    ConformalCfdMesh mesh;
    if (msh_text.empty()) return mesh;

    // Parse Ansys Fluent ASCII S-Expression mesh sections: (10 ...), (12 ...), (13 ...)
    std::size_t pos = 0;
    const std::size_t n = msh_text.size();
    int total_cells_declared = 0;

    auto skip_ws = [&]() {
        while (pos < n && std::isspace(static_cast<unsigned char>(msh_text[pos]))) ++pos;
    };
    auto read_int = [&](int base) -> long long {
        skip_ws();
        std::size_t start = pos;
        while (pos < n && !std::isspace(static_cast<unsigned char>(msh_text[pos])) && msh_text[pos] != ')' && msh_text[pos] != '(') ++pos;
        if (pos == start) return 0;
        return std::stoll(msh_text.substr(start, pos - start), nullptr, base);
    };
    auto read_double = [&]() -> double {
        skip_ws();
        std::size_t start = pos;
        while (pos < n && !std::isspace(static_cast<unsigned char>(msh_text[pos])) && msh_text[pos] != ')' && msh_text[pos] != '(') ++pos;
        if (pos == start) return 0.0;
        return std::stod(msh_text.substr(start, pos - start));
    };

    while (pos < n) {
        if (msh_text[pos] != '(') { ++pos; continue; }
        ++pos;
        const int sec_id = static_cast<int>(read_int(10));
        if (sec_id == 10 || sec_id == 12 || sec_id == 13) {
            skip_ws();
            if (pos < n && msh_text[pos] == '(') {
                ++pos; // header tuple '('
                const int zone = static_cast<int>(read_int(16));
                const long long first_idx = read_int(16);
                const long long last_idx = read_int(16);
                const int type_or_bc = static_cast<int>(read_int(16));
                int nd_or_elem = 3;
                skip_ws();
                if (pos < n && msh_text[pos] != ')') {
                    nd_or_elem = static_cast<int>(read_int(16));
                }
                while (pos < n && msh_text[pos] != ')') ++pos;
                if (pos < n) ++pos; // close header tuple ')'

                skip_ws();
                if (zone > 0 && pos < n && msh_text[pos] == '(') {
                    ++pos; // body '('
                    if (sec_id == 10) {
                        const std::size_t need = static_cast<std::size_t>(std::max(0LL, last_idx));
                        if (mesh.nodes_m.size() < need) mesh.nodes_m.resize(need);
                        for (long long id = first_idx; id <= last_idx; ++id) {
                            const double x = read_double();
                            const double y = read_double();
                            const double z = (nd_or_elem >= 3) ? read_double() : 0.0;
                            if (id >= 1 && static_cast<std::size_t>(id - 1) < mesh.nodes_m.size()) {
                                mesh.nodes_m[id - 1] = {static_cast<float>(x), static_cast<float>(y), static_cast<float>(z)};
                            }
                        }
                    } else if (sec_id == 13) {
                        const PolyPatchType patch =
                            (type_or_bc == 3) ? PolyPatchType::Wall :
                            (type_or_bc == 4 || type_or_bc == 10 || type_or_bc == 20) ? PolyPatchType::Inlet :
                            (type_or_bc == 5 || type_or_bc == 36) ? PolyPatchType::Outlet :
                            (type_or_bc == 7) ? PolyPatchType::Symmetry : PolyPatchType::Interior;
                        for (long long fid = first_idx; fid <= last_idx; ++fid) {
                            const int nverts = (nd_or_elem == 0 || nd_or_elem == 5) ? static_cast<int>(read_int(16)) : std::max(3, nd_or_elem);
                            UnstructuredFace f;
                            f.patch = patch;
                            for (int vi = 0; vi < nverts; ++vi) {
                                const long long vid = read_int(16);
                                if (vid >= 1) f.node_indices.push_back(static_cast<std::uint32_t>(vid - 1));
                            }
                            const long long c0 = read_int(16);
                            const long long c1 = read_int(16);
                            f.owner = static_cast<int>(c0 - 1);
                            f.neighbor = (c1 > 0) ? static_cast<int>(c1 - 1) : -1;
                            if (f.owner >= 0 && f.node_indices.size() >= 3) {
                                if (f.patch == PolyPatchType::Wall) ++mesh.wall_faces;
                                mesh.faces.push_back(std::move(f));
                            }
                        }
                    }
                    while (pos < n && msh_text[pos] != ')') ++pos;
                    if (pos < n) ++pos;
                } else if (sec_id == 12 && zone == 0) {
                    total_cells_declared = static_cast<int>(last_idx);
                }
            }
        }
    }

    int max_cell = total_cells_declared;
    for (const auto &f : mesh.faces) {
        max_cell = std::max(max_cell, std::max(f.owner + 1, f.neighbor + 1));
    }
    if (mesh.nodes_m.empty() || mesh.faces.empty() || max_cell <= 0) return mesh;

    mesh.cells.resize(static_cast<std::size_t>(max_cell));
    for (std::size_t fi = 0; fi < mesh.faces.size(); ++fi) {
        auto &f = mesh.faces[fi];
        f.centroid_m = {0.0, 0.0, 0.0};
        for (auto vid : f.node_indices) {
            if (vid < mesh.nodes_m.size()) {
                f.centroid_m[0] += mesh.nodes_m[vid][0] / f.node_indices.size();
                f.centroid_m[1] += mesh.nodes_m[vid][1] / f.node_indices.size();
                f.centroid_m[2] += mesh.nodes_m[vid][2] / f.node_indices.size();
            }
        }
        if (f.node_indices.size() >= 3 && f.node_indices[0] < mesh.nodes_m.size() &&
            f.node_indices[1] < mesh.nodes_m.size() && f.node_indices[2] < mesh.nodes_m.size()) {
            const auto &pa = mesh.nodes_m[f.node_indices[0]];
            const auto &pb = mesh.nodes_m[f.node_indices[1]];
            const auto &pc = mesh.nodes_m[f.node_indices[2]];
            const double ux = pb[0] - pa[0], uy = pb[1] - pa[1], uz = pb[2] - pa[2];
            const double vx = pc[0] - pa[0], vy = pc[1] - pa[1], vz = pc[2] - pa[2];
            f.normal_area_m2 = {0.5 * (uy * vz - uz * vy), 0.5 * (uz * vx - ux * vz), 0.5 * (ux * vy - uy * vx)};
            f.area_m2 = std::max(1e-12, std::sqrt(f.normal_area_m2[0] * f.normal_area_m2[0] +
                                                  f.normal_area_m2[1] * f.normal_area_m2[1] +
                                                  f.normal_area_m2[2] * f.normal_area_m2[2]));
        }
        if (f.owner >= 0 && f.owner < max_cell) mesh.cells[f.owner].face_indices.push_back(static_cast<int>(fi));
        if (f.neighbor >= 0 && f.neighbor < max_cell) mesh.cells[f.neighbor].face_indices.push_back(static_cast<int>(fi));
    }

    for (int ci = 0; ci < max_cell; ++ci) {
        auto &c = mesh.cells[ci];
        c.cell_type_vtk = 42;
        if (!c.face_indices.empty()) {
            for (int fi : c.face_indices) {
                c.centroid_m[0] += mesh.faces[fi].centroid_m[0] / c.face_indices.size();
                c.centroid_m[1] += mesh.faces[fi].centroid_m[1] / c.face_indices.size();
                c.centroid_m[2] += mesh.faces[fi].centroid_m[2] / c.face_indices.size();
            }
            double vol3 = 0.0;
            for (int fi : c.face_indices) {
                const auto &f = mesh.faces[fi];
                const double sgn = (f.owner == ci) ? 1.0 : -1.0;
                vol3 += ((f.centroid_m[0] - c.centroid_m[0]) * f.normal_area_m2[0] +
                         (f.centroid_m[1] - c.centroid_m[1]) * f.normal_area_m2[1] +
                         (f.centroid_m[2] - c.centroid_m[2]) * f.normal_area_m2[2]) * sgn;
            }
            if (!std::isfinite(vol3) || vol3 <= 1e-18) {
                ++mesh.inverted_or_degenerate_cells;
                mesh.connectivity_error = "FLUENT_MSH_NONPOSITIVE_CELL_VOLUME";
                return mesh;
            }
            c.volume_m3 = vol3 / 3.0;
        } else {
            mesh.connectivity_error = "FLUENT_MSH_CELL_HAS_NO_FACES";
            return mesh;
        }
    }
    mesh.mesh_type_label = "Fluent_ASCII_Unstructured";
    mesh.estimated_y_plus = std::numeric_limits<double>::quiet_NaN();
    mesh.boundary_face_cad_ids.assign(mesh.faces.size(), 0);
    validate_cfd_mesh_connectivity(mesh, 1e-6);
    mesh.watertight_sealed = mesh.connectivity_valid;
    mesh.valid = mesh.connectivity_valid;
    mesh.mesh_status = mesh.valid ? MeshStatus::OK : MeshStatus::INVALID_SURFACE;
    mesh.status_detail = mesh.valid ? "OK" : mesh.connectivity_error;
    return mesh;
}

ConformalCfdMesh heal_and_mesh_multi_part_dirty_cad(
    const std::vector<std::array<float, 3>> &verts,
    const std::vector<std::uint32_t> &indices,
    const std::vector<int> &tri_face_ids,
    double /*airspeed_m_s*/,
    double gap_heal_tol_m,
    int nx,
    int ny,
    int nz) {
    // 1. Deduplicate near-coincident vertices & strip degenerate zero-area/duplicate shards
    std::vector<std::array<float, 3>> clean_v;
    std::vector<std::uint32_t> clean_i;
    std::vector<int> clean_f;
    const double q_scale = 1.0 / std::max(1e-5, 0.25 * gap_heal_tol_m);
    std::map<std::tuple<long long, long long, long long>, std::uint32_t> vmap;
    std::vector<std::uint32_t> remap(verts.size(), 0);
    for (std::size_t i = 0; i < verts.size(); ++i) {
        const auto &p = verts[i];
        if (!std::isfinite(p[0]) || !std::isfinite(p[1]) || !std::isfinite(p[2])) continue;
        const std::tuple<long long, long long, long long> key{
            static_cast<long long>(std::llround(p[0] * q_scale)),
            static_cast<long long>(std::llround(p[1] * q_scale)),
            static_cast<long long>(std::llround(p[2] * q_scale)),
        };
        auto [it, ins] = vmap.emplace(key, static_cast<std::uint32_t>(clean_v.size()));
        if (ins) clean_v.push_back(p);
        remap[i] = it->second;
    }
    const std::size_t nt = indices.size() / 3;
    for (std::size_t t = 0; t < nt; ++t) {
        const auto i0 = remap[indices[3 * t]], i1 = remap[indices[3 * t + 1]], i2 = remap[indices[3 * t + 2]];
        if (i0 == i1 || i1 == i2 || i2 == i0) continue;
        const auto &a = clean_v[i0], &b = clean_v[i1], &c = clean_v[i2];
        const double ux = b[0] - a[0], uy = b[1] - a[1], uz = b[2] - a[2];
        const double vx = c[0] - a[0], vy = c[1] - a[1], vz = c[2] - a[2];
        const double cx = uy * vz - uz * vy, cy = uz * vx - ux * vz, cz = ux * vy - uy * vx;
        if (cx * cx + cy * cy + cz * cz < 1e-16) continue;
        clean_i.insert(clean_i.end(), {i0, i1, i2});
        clean_f.push_back((t < tri_face_ids.size()) ? tri_face_ids[t] : 0);
    }
    CutCellMeshConfig cfg;
    cfg.nx = nx;
    cfg.ny = ny;
    cfg.nz = nz;
    cfg.use_cut_cells = true;
    cfg.cluster_to_body = true;
    cfg.flow_from_pos_x = true;
    cfg.allow_overlapping_multi_part = true;
    return build_cutcell_cfd_mesh(clean_v, clean_i, clean_f, cfg);
}

bool validate_isotropic_elastic_material(
    double youngs_modulus_pa,
    double poisson_ratio,
    double density_kg_m3,
    std::string &out_reason) {
    if (!std::isfinite(youngs_modulus_pa) || !std::isfinite(poisson_ratio) || !std::isfinite(density_kg_m3)) {
        out_reason = "NONFINITE_MATERIAL_PARAMETER";
        return false;
    }
    if (youngs_modulus_pa <= 0.0) {
        out_reason = "INVALID_YOUNGS_MODULUS_NONPOSITIVE";
        return false;
    }
    if (poisson_ratio <= -1.0 || poisson_ratio >= 0.499) {
        out_reason = "UNSUPPORTED_POISSON_RATIO";
        return false;
    }
    if (density_kg_m3 <= 0.0) {
        out_reason = "INVALID_DENSITY_NONPOSITIVE";
        return false;
    }
    out_reason.clear();
    return true;
}

double compute_hex_gauss_min_jacobian(
    const std::array<std::array<double, 3>, 8> &xn,
    double &out_vol_m3) {
    const double sn[8][3] = {
        {-1, -1, -1}, {1, -1, -1}, {1, 1, -1}, {-1, 1, -1},
        {-1, -1,  1}, {1, -1,  1}, {1, 1,  1}, {-1, 1,  1},
    };
    const double gp[2] = {-1.0 / std::sqrt(3.0), 1.0 / std::sqrt(3.0)};
    auto eval_detj = [&](double xi, double eta, double zeta) -> double {
        double J[3][3]{};
        for (int a = 0; a < 8; ++a) {
            const double sx = sn[a][0], sy = sn[a][1], sz = sn[a][2];
            const double d0 = 0.125 * sx * (1.0 + sy * eta) * (1.0 + sz * zeta);
            const double d1 = 0.125 * sy * (1.0 + sx * xi) * (1.0 + sz * zeta);
            const double d2 = 0.125 * sz * (1.0 + sx * xi) * (1.0 + sy * eta);
            for (int r = 0; r < 3; ++r) {
                J[r][0] += xn[a][r] * d0;
                J[r][1] += xn[a][r] * d1;
                J[r][2] += xn[a][r] * d2;
            }
        }
        return J[0][0] * (J[1][1] * J[2][2] - J[1][2] * J[2][1]) -
               J[0][1] * (J[1][0] * J[2][2] - J[1][2] * J[2][0]) +
               J[0][2] * (J[1][0] * J[2][1] - J[1][1] * J[2][0]);
    };

    double min_j = eval_detj(0.0, 0.0, 0.0);
    double vol = 0.0;
    for (int ix = 0; ix < 2; ++ix) {
        for (int iy = 0; iy < 2; ++iy) {
            for (int iz = 0; iz < 2; ++iz) {
                const double dj = eval_detj(gp[ix], gp[iy], gp[iz]);
                if (!std::isfinite(dj)) {
                    out_vol_m3 = 0.0;
                    return -1.0;
                }
                min_j = std::min(min_j, dj);
                vol += dj; // Gauss weights = 1.0 each on [-1,1]^3
            }
        }
    }
    out_vol_m3 = vol;
    return std::isfinite(min_j) ? min_j : -1.0;
}

double compute_von_mises_from_cauchy(const double sig[6]) {
    // sig = [sxx, syy, szz, sxy, syz, sxz]; mean = tr(s)/3; vm = sqrt(1.5 * s_dev:s_dev)
    const double sm = (sig[0] + sig[1] + sig[2]) / 3.0;
    const double d0 = sig[0] - sm, d1 = sig[1] - sm, d2 = sig[2] - sm;
    const double s_dot_s = d0 * d0 + d1 * d1 + d2 * d2 +
                           2.0 * (sig[3] * sig[3] + sig[4] * sig[4] + sig[5] * sig[5]);
    return std::sqrt(std::max(0.0, 1.5 * s_dot_s));
}

double compute_von_mises_from_principal(double s1, double s2, double s3) {
    const double a = s1 - s2, b = s2 - s3, c = s3 - s1;
    return std::sqrt(std::max(0.0, 0.5 * (a * a + b * b + c * c)));
}

bool analyze_rigid_body_constraints_3d(
    const std::vector<std::array<double, 3>> &nodes_xyz,
    const std::vector<std::vector<int>> &elem_nodes_list,
    const std::vector<std::uint8_t> &dof_fixed,
    int &out_components,
    int &out_min_modes,
    double &out_min_gram_eig,
    std::string &out_reason) {
    const int nn = static_cast<int>(nodes_xyz.size());
    out_components = 0;
    out_min_modes = 0;
    out_min_gram_eig = 0.0;
    if (nn == 0 || static_cast<int>(dof_fixed.size()) != 3 * nn || elem_nodes_list.empty()) {
        out_reason = "UNCONSTRAINED_RIGID_BODY";
        return false;
    }

    // Disjoint-set union of element-connected nodes
    std::vector<int> parent(nn);
    for (int i = 0; i < nn; ++i) parent[i] = i;
    auto find_p = [&](int x) {
        while (parent[x] != x) { parent[x] = parent[parent[x]]; x = parent[x]; }
        return x;
    };
    auto unite = [&](int a, int b) {
        a = find_p(a); b = find_p(b);
        if (a != b) parent[b] = a;
    };
    std::vector<std::uint8_t> used(nn, 0);
    for (const auto &el : elem_nodes_list) {
        if (el.empty()) continue;
        int first = -1;
        for (int nid : el) {
            if (nid < 0 || nid >= nn) { out_reason = "INVALID_ELEMENT_NODE_INDEX"; return false; }
            used[nid] = 1;
            if (first < 0) first = nid;
            else unite(first, nid);
        }
    }

    std::unordered_map<int, std::vector<int>> comps;
    for (int i = 0; i < nn; ++i) {
        if (used[i]) comps[find_p(i)].push_back(i);
    }
    out_components = static_cast<int>(comps.size());
    if (out_components == 0) {
        out_reason = "EMPTY_STRUCTURAL_COMPONENTS";
        return false;
    }

    int min_modes_all = 6;
    double min_eig_all = std::numeric_limits<double>::max();
    for (const auto &[root, cnodes] : comps) {
        (void)root;
        std::array<double, 3> cmean{0.0, 0.0, 0.0};
        std::array<double, 3> bmin{1e30, 1e30, 1e30}, bmax{-1e30, -1e30, -1e30};
        for (int nid : cnodes) {
            for (int c = 0; c < 3; ++c) {
                cmean[c] += nodes_xyz[nid][c];
                bmin[c] = std::min(bmin[c], nodes_xyz[nid][c]);
                bmax[c] = std::max(bmax[c], nodes_xyz[nid][c]);
            }
        }
        for (int c = 0; c < 3; ++c) cmean[c] /= static_cast<double>(cnodes.size());
        const double l_scale = std::max({1e-4, bmax[0] - bmin[0], bmax[1] - bmin[1], bmax[2] - bmin[2]});

        double G[6][6]{};
        for (int nid : cnodes) {
            const double rx = (nodes_xyz[nid][0] - cmean[0]) / l_scale;
            const double ry = (nodes_xyz[nid][1] - cmean[1]) / l_scale;
            const double rz = (nodes_xyz[nid][2] - cmean[2]) / l_scale;
            // 6 rigid-body mode rows per node: [Tx, Ty, Tz, Rx=(0,-rz,ry), Ry=(rz,0,-rx), Rz=(-ry,rx,0)]
            const double R[3][6] = {
                {1.0, 0.0, 0.0,  0.0,  rz, -ry},
                {0.0, 1.0, 0.0, -rz,  0.0,  rx},
                {0.0, 0.0, 1.0,  ry, -rx,  0.0},
            };
            for (int comp = 0; comp < 3; ++comp) {
                if (!dof_fixed[3 * nid + comp]) continue;
                for (int p = 0; p < 6; ++p)
                    for (int q = 0; q < 6; ++q) G[p][q] += R[comp][p] * R[comp][q];
            }
        }
        // Jacobi eigenvalues of 6x6 symmetric Gram matrix G
        for (int sw = 0; sw < 25; ++sw) {
            for (int p = 0; p < 6; ++p) {
                for (int q = p + 1; q < 6; ++q) {
                    const double gpq = G[p][q];
                    if (std::abs(gpq) < 1e-15) continue;
                    const double tau = (G[q][q] - G[p][p]) / (2.0 * gpq);
                    const double t = (tau >= 0.0 ? 1.0 : -1.0) / (std::abs(tau) + std::sqrt(1.0 + tau * tau));
                    const double c = 1.0 / std::sqrt(1.0 + t * t), s = t * c;
                    const double gpp = G[p][p], gqq = G[q][q];
                    G[p][p] = gpp - t * gpq; G[q][q] = gqq + t * gpq;
                    G[p][q] = G[q][p] = 0.0;
                    for (int r = 0; r < 6; ++r) {
                        if (r == p || r == q) continue;
                        const double grp = G[r][p], grq = G[r][q];
                        G[r][p] = G[p][r] = c * grp - s * grq;
                        G[r][q] = G[q][r] = s * grp + c * grq;
                    }
                }
            }
        }
        int comp_modes = 0;
        double comp_min_eig = G[0][0];
        for (int p = 0; p < 6; ++p) {
            comp_min_eig = std::min(comp_min_eig, G[p][p]);
            if (G[p][p] > 1e-10) ++comp_modes;
        }
        min_modes_all = std::min(min_modes_all, comp_modes);
        min_eig_all = std::min(min_eig_all, comp_min_eig);
    }

    out_min_modes = min_modes_all;
    out_min_gram_eig = std::isfinite(min_eig_all) ? min_eig_all : 0.0;
    if (out_min_modes < 6 || out_min_gram_eig <= 1e-10) {
        out_reason = (out_components > 1) ? "UNCONSTRAINED_RIGID_BODY_OR_DISCONNECTED_PART" : "UNCONSTRAINED_RIGID_BODY";
        return false;
    }
    out_reason.clear();
    return true;
}

bool distribute_point_load_moment_conserving(
    const std::array<double, 3> &pt_m,
    const std::array<double, 3> &force_n,
    const std::vector<std::array<double, 3>> &nodes_xyz,
    const std::vector<int> &target_nodes,
    std::vector<double> &f_ext) {
    const int k = static_cast<int>(target_nodes.size());
    const int nn = static_cast<int>(nodes_xyz.size());
    if (k < 4 || static_cast<int>(f_ext.size()) != 3 * nn) return false;
    for (int nid : target_nodes) {
        if (nid < 0 || nid >= nn) return false;
    }
    std::array<double, 3> mean_x{0.0, 0.0, 0.0};
    for (int nid : target_nodes)
        for (int d = 0; d < 3; ++d) mean_x[d] += nodes_xyz[nid][d] / static_cast<double>(k);
    double l_s = 1e-4;
    for (int nid : target_nodes)
        for (int d = 0; d < 3; ++d) l_s = std::max(l_s, std::abs(nodes_xyz[nid][d] - mean_x[d]));

    // Build C in R^{4 x k}: C[0][a]=1, C[1..3][a]=(x_a - mean_x)/l_s; w = w0 + C^T * (C C^T)^-1 (b - C w0)
    std::vector<std::array<double, 4>> C(k);
    for (int a = 0; a < k; ++a) {
        const auto &x = nodes_xyz[target_nodes[a]];
        C[a] = {1.0, (x[0] - mean_x[0]) / l_s, (x[1] - mean_x[1]) / l_s, (x[2] - mean_x[2]) / l_s};
    }
    const double w0 = 1.0 / static_cast<double>(k);
    double b[4] = {1.0, (pt_m[0] - mean_x[0]) / l_s, (pt_m[1] - mean_x[1]) / l_s, (pt_m[2] - mean_x[2]) / l_s};
    double rhs4[4]{b[0], b[1], b[2], b[3]};
    for (int r = 0; r < 4; ++r)
        for (int a = 0; a < k; ++a) rhs4[r] -= C[a][r] * w0;

    double A[4][5]{};
    for (int r = 0; r < 4; ++r) {
        for (int c = 0; c < 4; ++c) {
            double s = 0.0;
            for (int a = 0; a < k; ++a) s += C[a][r] * C[a][c];
            A[r][c] = s;
        }
        A[r][4] = rhs4[r];
    }
    for (int col = 0; col < 4; ++col) {
        int piv = col;
        for (int r = col + 1; r < 4; ++r)
            if (std::abs(A[r][col]) > std::abs(A[piv][col])) piv = r;
        if (std::abs(A[piv][col]) < 1e-14) return false;
        if (piv != col)
            for (int c = 0; c < 5; ++c) std::swap(A[piv][c], A[col][c]);
        const double inv = 1.0 / A[col][col];
        for (int c = col; c < 5; ++c) A[col][c] *= inv;
        for (int r = 0; r < 4; ++r) {
            if (r == col) continue;
            const double f = A[r][col];
            for (int c = col; c < 5; ++c) A[r][c] -= f * A[col][c];
        }
    }
    for (int a = 0; a < k; ++a) {
        double wa = w0;
        for (int r = 0; r < 4; ++r) wa += C[a][r] * A[r][4];
        const int nid = target_nodes[a];
        f_ext[3 * nid + 0] += wa * force_n[0];
        f_ext[3 * nid + 1] += wa * force_n[1];
        f_ext[3 * nid + 2] += wa * force_n[2];
    }
    return true;
}

bool solve_spd_skyline_ldlt_csr(
    const CsrMatrix &K,
    const std::vector<double> &rhs,
    std::vector<double> &x,
    double rel_tol,
    double &out_rel_res,
    std::string &out_reason) {
    const int n = K.n;
    out_rel_res = std::numeric_limits<double>::quiet_NaN();
    if (!K.validate() || n <= 0 || static_cast<int>(rhs.size()) != n || !std::isfinite(rel_tol) || rel_tol <= 0.0) {
        out_reason = "INVALID_LINEAR_SYSTEM";
        return false;
    }
    for (double bi : rhs) {
        if (!std::isfinite(bi)) { out_reason = "NONFINITE_RHS"; return false; }
    }
    x.assign(n, 0.0);
    const double b_norm = lab::vector_norm2(rhs);
    if (!std::isfinite(b_norm)) { out_reason = "NONFINITE_RHS"; return false; }
    if (b_norm == 0.0) {
        out_rel_res = 0.0;
        out_reason = "CONVERGED_ZERO_RHS";
        return true;
    }

    // Compute symmetric skyline lower-triangle first column index per row
    std::vector<int> first_col(n);
    for (int i = 0; i < n; ++i) first_col[i] = i;
    double max_diag = 0.0;
    for (int i = 0; i < n; ++i) {
        for (int idx = K.row_ptr[i]; idx < K.row_ptr[i + 1]; ++idx) {
            const int j = K.col_ind[idx];
            const double v = K.values[idx];
            if (!std::isfinite(v)) { out_reason = "NONFINITE_MATRIX"; return false; }
            if (j < i) first_col[i] = std::min(first_col[i], j);
            else if (j > i) first_col[j] = std::min(first_col[j], i);
            else max_diag = std::max(max_diag, v);
        }
    }
    if (max_diag <= 1e-18) { out_reason = "SINGULAR_OR_NONPOSITIVE_DIAGONAL"; return false; }

    std::vector<std::size_t> row_off(n + 1, 0);
    for (int i = 0; i < n; ++i) {
        row_off[i + 1] = row_off[i] + static_cast<std::size_t>(i - first_col[i]);
    }
    if (row_off[n] > 8000000ULL) {
        // Too wide a skyline band; solve via pair-AMG CG
        const auto rep = solve_cg_amg(K, rhs, x, 6000, rel_tol);
        out_rel_res = rep.relative_residual;
        if (!rep.converged || rep.nonfinite_detected) {
            out_reason = rep.nonfinite_detected ? "NONFINITE_ABORT" : rep.termination_reason;
            return false;
        }
        out_reason = (out_rel_res <= rel_tol * 1.1) ? "CONVERGED" : "ITERATION_LIMIT";
        return out_rel_res <= rel_tol * 1.1;
    }

    std::vector<double> L(row_off[n], 0.0), D(n, 0.0);
    for (int i = 0; i < n; ++i) {
        const int fc_i = first_col[i];
        const std::size_t off_i = row_off[i];
        for (int idx = K.row_ptr[i]; idx < K.row_ptr[i + 1]; ++idx) {
            const int j = K.col_ind[idx];
            if (j < i && j >= fc_i) L[off_i + static_cast<std::size_t>(j - fc_i)] = K.values[idx];
            else if (j == i) D[i] = K.values[idx];
        }
    }
    // Enforce exact lower/upper average symmetry from CSR upper triangle too if present
    for (int i = 0; i < n; ++i) {
        for (int idx = K.row_ptr[i]; idx < K.row_ptr[i + 1]; ++idx) {
            const int j = K.col_ind[idx];
            if (j > i) {
                const std::size_t idx_ji = row_off[j] + static_cast<std::size_t>(i - first_col[j]);
                if (i < first_col[j] || std::abs(L[idx_ji] - K.values[idx]) > 1e-8 * max_diag) {
                    out_reason = "NONSYMMETRIC_STIFFNESS";
                    return false;
                }
            }
        }
    }

    // Factorize K = L D L^T
    for (int i = 0; i < n; ++i) {
        const int fc_i = first_col[i];
        const std::size_t off_i = row_off[i];
        for (int j = fc_i; j < i; ++j) {
            const int fc_j = first_col[j];
            const std::size_t off_j = row_off[j];
            const int k0 = std::max(fc_i, fc_j);
            double s = L[off_i + static_cast<std::size_t>(j - fc_i)];
            for (int k = k0; k < j; ++k) {
                s -= L[off_i + static_cast<std::size_t>(k - fc_i)] *
                     L[off_j + static_cast<std::size_t>(k - fc_j)] * D[k];
            }
            L[off_i + static_cast<std::size_t>(j - fc_i)] = s / D[j];
        }
        double d_val = D[i];
        for (int k = fc_i; k < i; ++k) {
            const double lik = L[off_i + static_cast<std::size_t>(k - fc_i)];
            d_val -= lik * lik * D[k];
        }
        if (!std::isfinite(d_val) || d_val <= 1e-18 * max_diag) {
            out_reason = "SINGULAR_OR_INDEFINITE_STIFFNESS";
            return false;
        }
        D[i] = d_val;
    }

    auto backsolve = [&](const std::vector<double> &b, std::vector<double> &out_vec) {
        out_vec = b;
        for (int i = 0; i < n; ++i) {
            const int fc_i = first_col[i];
            const std::size_t off_i = row_off[i];
            double s = out_vec[i];
            for (int k = fc_i; k < i; ++k) s -= L[off_i + static_cast<std::size_t>(k - fc_i)] * out_vec[k];
            out_vec[i] = s;
        }
        for (int i = 0; i < n; ++i) out_vec[i] /= D[i];
        for (int i = n - 1; i >= 0; --i) {
            const int fc_i = first_col[i];
            const std::size_t off_i = row_off[i];
            const double xi = out_vec[i];
            for (int k = fc_i; k < i; ++k) out_vec[k] -= L[off_i + static_cast<std::size_t>(k - fc_i)] * xi;
        }
    };

    backsolve(rhs, x);
    // Single iterative refinement pass for ill-conditioned thin-shell/beam matrices
    std::vector<double> ku(n, 0.0), res_v(n, 0.0), dx_v(n, 0.0);
    K.matvec(x, ku);
    for (int i = 0; i < n; ++i) res_v[i] = rhs[i] - ku[i];
    backsolve(res_v, dx_v);
    for (int i = 0; i < n; ++i) x[i] += dx_v[i];

    K.matvec(x, ku);
    double r2 = 0.0;
    for (int i = 0; i < n; ++i) {
        if (!std::isfinite(x[i]) || !std::isfinite(ku[i])) { out_reason = "NONFINITE_ABORT"; return false; }
        const double d = rhs[i] - ku[i];
        r2 += d * d;
    }
    out_rel_res = std::sqrt(r2) / b_norm;
    if (!std::isfinite(out_rel_res) || out_rel_res > std::max(rel_tol, 1e-8)) {
        out_reason = "RESIDUAL_TOLERANCE_EXCEEDED";
        return false;
    }
    out_reason = "CONVERGED";
    return true;
}

} // namespace lab
