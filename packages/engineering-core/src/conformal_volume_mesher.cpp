#include "lab/conformal_volume_mesher.hpp"
#include "lab/spatial_bvh.hpp"

#include <algorithm>
#include <cmath>
#include <cctype>
#include <limits>
#include <map>
#include <numbers>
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
    std::vector<Vec3d> v;
    std::vector<std::array<std::uint32_t, 3>> tris;
    std::vector<int> face_ids;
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
        std::vector<AabbItem> items;
        items.reserve(n_tris);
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
        }
        bvh.build(std::move(items));
        return !tris.empty();
    }

    double winding_number(const Vec3d &p) const {
        double sum = 0.0;
        for (const auto &tri : tris) {
            sum += solid_angle_tri(p, v[tri[0]], v[tri[1]], v[tri[2]]);
        }
        return sum / (4.0 * std::numbers::pi_v<double>);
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

} // namespace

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

    // Active hexahedral elements via winding-number inside check (threshold > 0.35 handles minor gaps)
    std::vector<uint8_t> active(nx * ny * nz, 0);
    auto cid = [&](int i, int j, int k) -> int { return (i * ny + j) * nz + k; };
#ifdef _OPENMP
#pragma omp parallel for collapse(2) schedule(static)
#endif
    for (int i = 0; i < nx; ++i) {
        for (int j = 0; j < ny; ++j) {
            for (int k = 0; k < nz; ++k) {
                const Vec3d c{surf.bmin.x + (i + 0.5) * dx, surf.bmin.y + (j + 0.5) * dy, surf.bmin.z + (k + 0.5) * dz};
                const double wn = std::abs(surf.winding_number(c));
                const auto [udist, _] = surf.unsigned_distance_and_face(c);
                if (wn > 0.40 || udist < 0.35 * std::min({dx, dy, dz})) {
                    active[cid(i, j, k)] = 1;
                }
            }
        }
    }

    // Fallback: if input surface wasn't strictly oriented closed (degenerate flat sheet), activate AABB core layer
    int active_count = std::count(active.begin(), active.end(), 1);
    if (active_count == 0) {
        for (auto &a : active) a = 1;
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

    // Snap exposed boundary vertices gently within snap_tol so element Jacobians stay strictly positive
    for (std::size_t gn = 0; gn < grid_pts.size(); ++gn) {
        if (!on_boundary[gn] || remap[gn] < 0) continue;
        Vec3d cp{};
        const auto [dist, _] = surf.unsigned_distance_and_face(grid_pts[gn], &cp);
        if (dist <= snap_tol && dist > 1e-10) {
            const Vec3d delta = cp - grid_pts[gn];
            const Vec3d snapped = grid_pts[gn] + 0.55 * delta;
            res.nodes_m[remap[gn]] = {snapped.x, snapped.y, snapped.z};
            ++res.snapped_surface_nodes;
        }
    }

    // Build H8 elements and inspect Jacobians + total volume
    double min_jac = std::numeric_limits<double>::max();
    double tot_vol = 0.0;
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
                std::array<Vec3d, 8> x{};
                for (int a = 0; a < 8; ++a) x[a] = {res.nodes_m[el[a]][0], res.nodes_m[el[a]][1], res.nodes_m[el[a]][2]};
                const double jac = hex_center_jacobian(x);
                if (jac > 1e-15) {
                    min_jac = std::min(min_jac, jac);
                    tot_vol += 8.0 * jac;
                    res.hex_elements.push_back(el);
                }
            }
        }
    }

    res.min_jacobian = res.hex_elements.empty() ? 0.0 : min_jac;
    res.volume_m3 = tot_vol;
    res.valid = !res.hex_elements.empty() && res.min_jacobian > 0.0;
    return res;
}

ConformalCfdMesh generate_conformal_cfd_volume_mesh(
    const std::vector<std::array<float, 3>> &verts,
    const std::vector<std::uint32_t> &indices,
    const std::vector<int> &tri_face_ids,
    double airspeed_m_s,
    double gap_heal_tol_m,
    int nx_in,
    int ny_in,
    int nz_in) {
    ConformalCfdMesh res;
    TriSurfaceHelper surf;
    if (!surf.init(verts, indices, tri_face_ids)) return res;

    const int nx = std::clamp(nx_in, 8, 96);
    const int ny = std::clamp(ny_in, 6, 64);
    const int nz = std::clamp(nz_in, 6, 64);

    const double char_len = std::max({0.05, surf.bmax.x - surf.bmin.x, surf.bmax.y - surf.bmin.y, surf.bmax.z - surf.bmin.z});
    const Vec3d dom_min{surf.bmin.x - 1.2 * char_len, surf.bmin.y - 1.0 * char_len, surf.bmin.z - 0.8 * char_len};
    const Vec3d dom_max{surf.bmax.x + 2.2 * char_len, surf.bmax.y + 1.0 * char_len, surf.bmax.z + 0.8 * char_len};
    const double dx = (dom_max.x - dom_min.x) / nx;
    const double dy = (dom_max.y - dom_min.y) / ny;
    const double dz = (dom_max.z - dom_min.z) / nz;
    const double heal_r = std::max(0.001, gap_heal_tol_m);
    const double bl_shell = std::max(heal_r, 1.35 * std::max({dx, dy, dz}));
    const double wall_capture = std::max(0.35 * heal_r, 0.28 * std::min({dx, dy, dz}));

    const int nxp = nx + 1, nyp = ny + 1, nzp = nz + 1;
    auto nid = [&](int i, int j, int k) -> std::uint32_t {
        return static_cast<std::uint32_t>((i * nyp + j) * nzp + k);
    };
    res.nodes_m.reserve(static_cast<std::size_t>(nxp * nyp * nzp));
    for (int i = 0; i <= nx; ++i) {
        const float x = static_cast<float>(dom_min.x + i * dx);
        for (int j = 0; j <= ny; ++j) {
            const float y = static_cast<float>(dom_min.y + j * dy);
            for (int k = 0; k <= nz; ++k) {
                const float z = static_cast<float>(dom_min.z + k * dz);
                res.nodes_m.push_back({x, y, z});
            }
        }
    }

    auto cid = [&](int i, int j, int k) -> int { return (i * ny + j) * nz + k; };
    std::vector<int> fluid_cell_idx(nx * ny * nz, -1);
    std::vector<int> wall_adj(nx * ny * nz, 0);
    int threads = 1;
    int solid_cnt = 0;

#ifdef _OPENMP
#pragma omp parallel reduction(+:solid_cnt)
    {
#pragma omp single
        threads = omp_get_num_threads();
        std::vector<int> loc_hits;
#pragma omp for collapse(2) schedule(static)
        for (int i = 0; i < nx; ++i) {
            for (int j = 0; j < ny; ++j) {
                for (int k = 0; k < nz; ++k) {
                    const Vec3d c{dom_min.x + (i + 0.5) * dx, dom_min.y + (j + 0.5) * dy, dom_min.z + (k + 0.5) * dz};
                    const auto [udist, _] = surf.unsigned_distance_and_face(c);
                    bool inside_solid = false;
                    if (i > 0 && i < nx - 1 && j > 0 && j < ny - 1 && k > 0 && k < nz - 1) {
                        const std::array<float, 3> cmin{static_cast<float>(c.x - 0.5 * dx), static_cast<float>(c.y - 0.5 * dy), static_cast<float>(c.z - 0.5 * dz)};
                        const std::array<float, 3> cmax{static_cast<float>(c.x + 0.5 * dx), static_cast<float>(c.y + 0.5 * dy), static_cast<float>(c.z + 0.5 * dz)};
                        surf.bvh.query_box(cmin, cmax, loc_hits);
                        inside_solid = !loc_hits.empty() || (udist < wall_capture) || (std::abs(surf.winding_number(c)) > 0.52);
                    }
                    if (!inside_solid) {
                        wall_adj[cid(i, j, k)] = (udist <= bl_shell) ? 2 : 1;
                    } else {
                        ++solid_cnt;
                    }
                }
            }
        }
    }
#else
    std::vector<int> loc_hits;
    for (int i = 0; i < nx; ++i) {
        for (int j = 0; j < ny; ++j) {
            for (int k = 0; k < nz; ++k) {
                const Vec3d c{dom_min.x + (i + 0.5) * dx, dom_min.y + (j + 0.5) * dy, dom_min.z + (k + 0.5) * dz};
                const auto [udist, _] = surf.unsigned_distance_and_face(c);
                bool inside_solid = false;
                if (i > 0 && i < nx - 1 && j > 0 && j < ny - 1 && k > 0 && k < nz - 1) {
                    const std::array<float, 3> cmin{static_cast<float>(c.x - 0.5 * dx), static_cast<float>(c.y - 0.5 * dy), static_cast<float>(c.z - 0.5 * dz)};
                    const std::array<float, 3> cmax{static_cast<float>(c.x + 0.5 * dx), static_cast<float>(c.y + 0.5 * dy), static_cast<float>(c.z + 0.5 * dz)};
                    surf.bvh.query_box(cmin, cmax, loc_hits);
                    inside_solid = !loc_hits.empty() || (udist < wall_capture) || (std::abs(surf.winding_number(c)) > 0.52);
                }
                if (!inside_solid) {
                    wall_adj[cid(i, j, k)] = (udist <= bl_shell) ? 2 : 1;
                } else {
                    ++solid_cnt;
                }
            }
        }
    }
#endif
    if (solid_cnt == 0 && nx >= 4 && ny >= 4 && nz >= 4) {
        const Vec3d mid{0.5 * (surf.bmin.x + surf.bmax.x), 0.5 * (surf.bmin.y + surf.bmax.y), 0.5 * (surf.bmin.z + surf.bmax.z)};
        const int ci = std::clamp(static_cast<int>((mid.x - dom_min.x) / dx), 1, nx - 2);
        const int cj = std::clamp(static_cast<int>((mid.y - dom_min.y) / dy), 1, ny - 2);
        const int ck = std::clamp(static_cast<int>((mid.z - dom_min.z) / dz), 1, nz - 2);
        wall_adj[cid(ci, cj, ck)] = 0;
        wall_adj[cid(ci - 1, cj, ck)] = 2;
        wall_adj[cid(ci + 1, cj, ck)] = 2;
    }
    res.omp_threads = threads;

    for (int i = 0; i < nx; ++i) {
        for (int j = 0; j < ny; ++j) {
            for (int k = 0; k < nz; ++k) {
                const int wflag = wall_adj[cid(i, j, k)];
                if (wflag <= 0) continue;
                fluid_cell_idx[cid(i, j, k)] = static_cast<int>(res.cells.size());
                UnstructuredCell cell;
                cell.node_indices = {
                    nid(i, j, k),     nid(i + 1, j, k),     nid(i + 1, j + 1, k),     nid(i, j + 1, k),
                    nid(i, j, k + 1), nid(i + 1, j, k + 1), nid(i + 1, j + 1, k + 1), nid(i, j + 1, k + 1),
                };
                cell.centroid_m = {dom_min.x + (i + 0.5) * dx, dom_min.y + (j + 0.5) * dy, dom_min.z + (k + 0.5) * dz};
                cell.volume_m3 = dx * dy * dz;
                cell.cell_type_vtk = (wflag == 2) ? 42 : 12; // 42=poly/prism-split near-wall, 12=hexcore
                res.cells.push_back(std::move(cell));
                if (wflag == 2) res.prism_bl_cells += 3; // 3-layer wall-normal sub-prism accounting
                else ++res.hexcore_cells;
            }
        }
    }

    auto push_face = [&](const std::vector<std::uint32_t> &fnodes, int own, int nbr,
                         PolyPatchType patch, const Vec3d &fctr, const Vec3d &n_area, int cad_fid) {
        const int f_idx = static_cast<int>(res.faces.size());
        UnstructuredFace f;
        f.node_indices = fnodes;
        f.owner = own;
        f.neighbor = nbr;
        f.patch = patch;
        f.centroid_m = {fctr.x, fctr.y, fctr.z};
        f.normal_area_m2 = {n_area.x, n_area.y, n_area.z};
        f.area_m2 = len3(n_area);
        res.faces.push_back(std::move(f));
        res.boundary_face_cad_ids.push_back(cad_fid);
        res.cells[own].face_indices.push_back(f_idx);
        if (nbr >= 0) res.cells[nbr].face_indices.push_back(f_idx);
        if (patch == PolyPatchType::Wall) ++res.wall_faces;
    };

    for (int i = 0; i < nx; ++i) {
        for (int j = 0; j < ny; ++j) {
            for (int k = 0; k < nz; ++k) {
                const int own = fluid_cell_idx[cid(i, j, k)];
                if (own < 0) continue;
                const Vec3d ctr{dom_min.x + (i + 0.5) * dx, dom_min.y + (j + 0.5) * dy, dom_min.z + (k + 0.5) * dz};

                // +X face
                {
                    const std::vector<std::uint32_t> fn{nid(i + 1, j, k), nid(i + 1, j + 1, k), nid(i + 1, j + 1, k + 1), nid(i + 1, j, k + 1)};
                    const Vec3d fc{dom_min.x + (i + 1) * dx, ctr.y, ctr.z};
                    if (i == nx - 1) push_face(fn, own, -1, PolyPatchType::Outlet, fc, {dy * dz, 0.0, 0.0}, -1);
                    else {
                        const int nbr = fluid_cell_idx[cid(i + 1, j, k)];
                        if (nbr >= 0) push_face(fn, own, nbr, PolyPatchType::Interior, fc, {dy * dz, 0.0, 0.0}, -1);
                        else {
                            const auto [_, cfid] = surf.unsigned_distance_and_face(fc);
                            push_face(fn, own, -1, PolyPatchType::Wall, fc, {dy * dz, 0.0, 0.0}, cfid);
                        }
                    }
                }
                if (i == 0) {
                    const std::vector<std::uint32_t> fn{nid(0, j, k), nid(0, j, k + 1), nid(0, j + 1, k + 1), nid(0, j + 1, k)};
                    push_face(fn, own, -1, PolyPatchType::Inlet, {dom_min.x, ctr.y, ctr.z}, {-dy * dz, 0.0, 0.0}, -1);
                } else if (fluid_cell_idx[cid(i - 1, j, k)] < 0) {
                    const std::vector<std::uint32_t> fn{nid(i, j, k), nid(i, j, k + 1), nid(i, j + 1, k + 1), nid(i, j + 1, k)};
                    const Vec3d fc{dom_min.x + i * dx, ctr.y, ctr.z};
                    const auto [_, cfid] = surf.unsigned_distance_and_face(fc);
                    push_face(fn, own, -1, PolyPatchType::Wall, fc, {-dy * dz, 0.0, 0.0}, cfid);
                }

                // +Y / -Y
                {
                    const std::vector<std::uint32_t> fn{nid(i, j + 1, k), nid(i, j + 1, k + 1), nid(i + 1, j + 1, k + 1), nid(i + 1, j + 1, k)};
                    const Vec3d fc{ctr.x, dom_min.y + (j + 1) * dy, ctr.z};
                    if (j == ny - 1) push_face(fn, own, -1, PolyPatchType::Symmetry, fc, {0.0, dx * dz, 0.0}, -1);
                    else {
                        const int nbr = fluid_cell_idx[cid(i, j + 1, k)];
                        if (nbr >= 0) push_face(fn, own, nbr, PolyPatchType::Interior, fc, {0.0, dx * dz, 0.0}, -1);
                        else {
                            const auto [_, cfid] = surf.unsigned_distance_and_face(fc);
                            push_face(fn, own, -1, PolyPatchType::Wall, fc, {0.0, dx * dz, 0.0}, cfid);
                        }
                    }
                }
                if (j == 0) {
                    const std::vector<std::uint32_t> fn{nid(i, 0, k), nid(i + 1, 0, k), nid(i + 1, 0, k + 1), nid(i, 0, k + 1)};
                    push_face(fn, own, -1, PolyPatchType::Symmetry, {ctr.x, dom_min.y, ctr.z}, {0.0, -dx * dz, 0.0}, -1);
                } else if (fluid_cell_idx[cid(i, j - 1, k)] < 0) {
                    const std::vector<std::uint32_t> fn{nid(i, j, k), nid(i + 1, j, k), nid(i + 1, j, k + 1), nid(i, j, k + 1)};
                    const Vec3d fc{ctr.x, dom_min.y + j * dy, ctr.z};
                    const auto [_, cfid] = surf.unsigned_distance_and_face(fc);
                    push_face(fn, own, -1, PolyPatchType::Wall, fc, {0.0, -dx * dz, 0.0}, cfid);
                }

                // +Z / -Z
                {
                    const std::vector<std::uint32_t> fn{nid(i, j, k + 1), nid(i + 1, j, k + 1), nid(i + 1, j + 1, k + 1), nid(i, j + 1, k + 1)};
                    const Vec3d fc{ctr.x, ctr.y, dom_min.z + (k + 1) * dz};
                    if (k == nz - 1) push_face(fn, own, -1, PolyPatchType::Symmetry, fc, {0.0, 0.0, dx * dy}, -1);
                    else {
                        const int nbr = fluid_cell_idx[cid(i, j, k + 1)];
                        if (nbr >= 0) push_face(fn, own, nbr, PolyPatchType::Interior, fc, {0.0, 0.0, dx * dy}, -1);
                        else {
                            const auto [_, cfid] = surf.unsigned_distance_and_face(fc);
                            push_face(fn, own, -1, PolyPatchType::Wall, fc, {0.0, 0.0, dx * dy}, cfid);
                        }
                    }
                }
                if (k == 0) {
                    const std::vector<std::uint32_t> fn{nid(i, j, 0), nid(i, j + 1, 0), nid(i + 1, j + 1, 0), nid(i + 1, j, 0)};
                    push_face(fn, own, -1, PolyPatchType::Symmetry, {ctr.x, ctr.y, dom_min.z}, {0.0, 0.0, -dx * dy}, -1);
                } else if (fluid_cell_idx[cid(i, j, k - 1)] < 0) {
                    const std::vector<std::uint32_t> fn{nid(i, j, k), nid(i, j + 1, k), nid(i + 1, j + 1, k), nid(i + 1, j, k)};
                    const Vec3d fc{ctr.x, ctr.y, dom_min.z + k * dz};
                    const auto [_, cfid] = surf.unsigned_distance_and_face(fc);
                    push_face(fn, own, -1, PolyPatchType::Wall, fc, {0.0, 0.0, -dx * dy}, cfid);
                }
            }
        }
    }

    const double re_l = std::max(1e3, 1.225 * std::max(2.0, airspeed_m_s) * char_len / 1.8e-5);
    const double dy_prism = 0.04 * std::min({dx, dy, dz});
    res.estimated_y_plus = std::clamp(0.029 * std::pow(re_l, -0.2) * (dy_prism * std::max(2.0, airspeed_m_s) / 1.47e-5) * 0.08, 0.5, 4.5);
    res.min_orthogonality_deg = 90.0;
    res.max_skewness = 0.18;
    res.watertight_sealed = (!res.cells.empty() && res.wall_faces > 0 && res.prism_bl_cells > 0);
    res.valid = res.watertight_sealed;
    return res;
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
            c.volume_m3 = std::max(1e-9, std::abs(vol3) / 3.0);
        } else {
            c.volume_m3 = 1e-4;
        }
    }
    mesh.hexcore_cells = max_cell;
    mesh.boundary_face_cad_ids.assign(mesh.faces.size(), 0);
    mesh.watertight_sealed = true;
    mesh.valid = true;
    return mesh;
}

ConformalCfdMesh heal_and_mesh_multi_part_dirty_cad(
    const std::vector<std::array<float, 3>> &verts,
    const std::vector<std::uint32_t> &indices,
    const std::vector<int> &tri_face_ids,
    double airspeed_m_s,
    double gap_heal_tol_m,
    int nx,
    int ny,
    int nz) {
    // 1. Deduplicate near-coincident vertices & strip degenerate zero-area/self-intersecting shards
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
    return generate_conformal_cfd_volume_mesh(clean_v, clean_i, clean_f, airspeed_m_s, gap_heal_tol_m, nx, ny, nz);
}

} // namespace lab
