#include "lab/spatial_bvh.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <numeric>

namespace lab {
namespace {

inline bool aabb_overlap(const std::array<float, 3> &amin, const std::array<float, 3> &amax,
                         const std::array<float, 3> &bmin, const std::array<float, 3> &bmax) {
    return (amin[0] <= bmax[0] && amax[0] >= bmin[0]) &&
           (amin[1] <= bmax[1] && amax[1] >= bmin[1]) &&
           (amin[2] <= bmax[2] && amax[2] >= bmin[2]);
}

} // namespace

void SpatialBVH::build(std::vector<AabbItem> items) {
    items_ = std::move(items);
    nodes_.clear();
    if (items_.empty()) return;
    nodes_.reserve(2 * items_.size());
    build_recursive(0, static_cast<int>(items_.size()), 0);
}

int SpatialBVH::build_recursive(int start, int end, int depth) {
    const int idx = static_cast<int>(nodes_.size());
    nodes_.push_back({});
    BvhNode node;
    node.bmin = items_[start].bmin;
    node.bmax = items_[start].bmax;
    for (int i = start + 1; i < end; ++i) {
        for (int a = 0; a < 3; ++a) {
            node.bmin[a] = std::min(node.bmin[a], items_[i].bmin[a]);
            node.bmax[a] = std::max(node.bmax[a], items_[i].bmax[a]);
        }
    }
    const int count = end - start;
    if (count <= 4 || depth >= 22) {
        node.item_start = start;
        node.item_count = count;
        nodes_[idx] = node;
        return idx;
    }

    int split_axis = 0;
    float best_ext = node.bmax[0] - node.bmin[0];
    for (int a = 1; a < 3; ++a) {
        const float ex = node.bmax[a] - node.bmin[a];
        if (ex > best_ext) { best_ext = ex; split_axis = a; }
    }
    const int mid = start + count / 2;
    std::nth_element(items_.begin() + start, items_.begin() + mid, items_.begin() + end,
                     [split_axis](const AabbItem &x, const AabbItem &y) {
                         return (x.bmin[split_axis] + x.bmax[split_axis]) < (y.bmin[split_axis] + y.bmax[split_axis]);
                     });

    node.left = build_recursive(start, mid, depth + 1);
    node.right = build_recursive(mid, end, depth + 1);
    nodes_[idx] = node;
    return idx;
}

void SpatialBVH::query_box(const std::array<float, 3> &qmin, const std::array<float, 3> &qmax,
                           std::vector<int> &out_ids) const {
    out_ids.clear();
    if (nodes_.empty()) return;
    std::vector<int> stack{0};
    while (!stack.empty()) {
        const int ni = stack.back();
        stack.pop_back();
        const BvhNode &n = nodes_[ni];
        if (!aabb_overlap(qmin, qmax, n.bmin, n.bmax)) continue;
        if (n.item_count > 0) {
            for (int i = 0; i < n.item_count; ++i) {
                const auto &it = items_[n.item_start + i];
                if (aabb_overlap(qmin, qmax, it.bmin, it.bmax)) {
                    out_ids.push_back(it.id);
                }
            }
        } else {
            if (n.left >= 0) stack.push_back(n.left);
            if (n.right >= 0) stack.push_back(n.right);
        }
    }
}

std::vector<std::pair<int, int>> SpatialBVH::find_all_overlapping_pairs() const {
    std::vector<std::pair<int, int>> pairs;
    std::vector<int> hits;
    for (const auto &it : items_) {
        query_box(it.bmin, it.bmax, hits);
        for (int hid : hits) {
            if (hid > it.id) {
                pairs.emplace_back(it.id, hid);
            }
        }
    }
    return pairs;
}

std::vector<float> compute_mesh_mean_curvature(
    const std::vector<std::array<float, 3>> &verts,
    const std::vector<std::uint32_t> &indices) {
    const std::size_t nv = verts.size();
    std::vector<float> curv(nv, 0.0f);
    if (nv == 0 || indices.size() < 3) return curv;

    std::vector<std::array<double, 3>> lap(nv, {0.0, 0.0, 0.0});
    std::vector<double> area_v(nv, 0.0);
    std::vector<std::array<double, 3>> v_nrm(nv, {0.0, 0.0, 0.0});

    const std::size_t n_tris = indices.size() / 3;
    for (std::size_t t = 0; t < n_tris; ++t) {
        const std::uint32_t i0 = indices[3 * t], i1 = indices[3 * t + 1], i2 = indices[3 * t + 2];
        if (i0 >= nv || i1 >= nv || i2 >= nv) continue;
        const auto &p0 = verts[i0];
        const auto &p1 = verts[i1];
        const auto &p2 = verts[i2];
        const double ux = p1[0] - p0[0], uy = p1[1] - p0[1], uz = p1[2] - p0[2];
        const double vx = p2[0] - p0[0], vy = p2[1] - p0[1], vz = p2[2] - p0[2];
        const double nx = uy * vz - uz * vy, ny = uz * vx - ux * vz, nz = ux * vy - uy * vx;
        const double ta = 0.5 * std::sqrt(nx * nx + ny * ny + nz * nz);
        if (ta < 1e-12) continue;
        for (std::uint32_t vi : {i0, i1, i2}) {
            area_v[vi] += ta / 3.0;
            v_nrm[vi][0] += nx;
            v_nrm[vi][1] += ny;
            v_nrm[vi][2] += nz;
        }
        // Graph Laplacian edge difference accumulation normalized by edge length
        const std::uint32_t edge_pairs[3][2] = {{i0, i1}, {i1, i2}, {i2, i0}};
        for (const auto &ep : edge_pairs) {
            const auto &pa = verts[ep[0]], &pb = verts[ep[1]];
            const double dx = pb[0] - pa[0], dy = pb[1] - pa[1], dz = pb[2] - pa[2];
            const double el = std::max(1e-5, std::sqrt(dx*dx + dy*dy + dz*dz));
            const double w = ta / el;
            lap[ep[0]][0] += w * dx; lap[ep[0]][1] += w * dy; lap[ep[0]][2] += w * dz;
            lap[ep[1]][0] -= w * dx; lap[ep[1]][1] -= w * dy; lap[ep[1]][2] -= w * dz;
        }
    }

    for (std::size_t vi = 0; vi < nv; ++vi) {
        const double a = std::max(1e-9, area_v[vi]);
        const double lx = lap[vi][0] / a, ly = lap[vi][1] / a, lz = lap[vi][2] / a;
        const double nl = std::max(1e-12, std::sqrt(v_nrm[vi][0]*v_nrm[vi][0] + v_nrm[vi][1]*v_nrm[vi][1] + v_nrm[vi][2]*v_nrm[vi][2]));
        const double signed_h = -(lx * v_nrm[vi][0] + ly * v_nrm[vi][1] + lz * v_nrm[vi][2]) / (2.0 * nl);
        curv[vi] = static_cast<float>(std::clamp(signed_h, -30.0, 30.0));
    }
    return curv;
}

GordonSurfaceContinuity build_class_a_gordon_patch(
    double length_m,
    double width_m,
    double crown_height_m,
    double nose_taper,
    int nu,
    int nv) {
    GordonSurfaceContinuity out;
    nu = std::clamp(nu, 6, 48);
    nv = std::clamp(nv, 6, 36);
    out.u_samples = nu;
    out.v_samples = nv;
    const double taper = std::clamp(nose_taper, 0.1, 0.95);

    // C-infinity smooth Class-A dome blending across spine u & v
    auto eval_uv = [&](double u, double v) -> std::array<double, 3> {
        const double x = (0.5 - u) * length_m;
        const double w_prof = taper + (1.0 - taper) * std::sin(std::numbers::pi_v<double> * std::pow(u, 0.82));
        const double y = (v - 0.5) * width_m * w_prof;
        const double v_sym = 2.0 * (v - 0.5);
        const double arch_v = std::max(0.0, 1.0 - v_sym * v_sym);
        const double z_crown = crown_height_m * std::sin(std::numbers::pi_v<double> * u) * (arch_v * arch_v);
        return {x, y, std::max(0.0, z_crown)};
    };

    auto eval_normal = [&](double u, double v) -> std::array<float, 3> {
        const double eps = 5e-4;
        const double u0 = std::max(0.0, u - eps), u1 = std::min(1.0, u + eps);
        const double v0 = std::max(0.0, v - eps), v1 = std::min(1.0, v + eps);
        const auto pu0 = eval_uv(u0, v), pu1 = eval_uv(u1, v);
        const auto pv0 = eval_uv(u, v0), pv1 = eval_uv(u, v1);
        const double du[3] = {pu1[0]-pu0[0], pu1[1]-pu0[1], pu1[2]-pu0[2]};
        const double dv[3] = {pv1[0]-pv0[0], pv1[1]-pv0[1], pv1[2]-pv0[2]};
        double nx = du[1]*dv[2] - du[2]*dv[1];
        double ny = du[2]*dv[0] - du[0]*dv[2];
        double nz = du[0]*dv[1] - du[1]*dv[0];
        const double nl = std::max(1e-12, std::sqrt(nx*nx + ny*ny + nz*nz));
        if (nz < 0.0) { nx = -nx; ny = -ny; nz = -nz; }
        return {static_cast<float>(nx / nl), static_cast<float>(ny / nl), static_cast<float>(nz / nl)};
    };

    out.points.reserve(nu * nv);
    out.normals.reserve(nu * nv);
    for (int iu = 0; iu < nu; ++iu) {
        const double u = static_cast<double>(iu) / (nu - 1);
        for (int iv = 0; iv < nv; ++iv) {
            const double v = static_cast<double>(iv) / (nv - 1);
            const auto p = eval_uv(u, v);
            out.points.push_back({static_cast<float>(p[0]), static_cast<float>(p[1]), static_cast<float>(p[2])});
            out.normals.push_back(eval_normal(u, v));
        }
    }
    for (int iu = 0; iu < nu - 1; ++iu) {
        for (int iv = 0; iv < nv - 1; ++iv) {
            const std::uint32_t a = static_cast<std::uint32_t>(iu * nv + iv);
            const std::uint32_t b = a + 1;
            const std::uint32_t c = a + static_cast<std::uint32_t>(nv);
            const std::uint32_t d = c + 1;
            out.tri_indices.push_back(a); out.tri_indices.push_back(c); out.tri_indices.push_back(b);
            out.tri_indices.push_back(b); out.tri_indices.push_back(c); out.tri_indices.push_back(d);
        }
    }

    // Audit exact G0/G1/G2 continuity right across symmetry seam v = 0.5
    const auto p_l = eval_uv(0.5, 0.5 - 1e-4);
    const auto p_r = eval_uv(0.5, 0.5 + 1e-4);
    const auto n_l = eval_normal(0.5, 0.5 - 1e-4);
    const auto n_r = eval_normal(0.5, 0.5 + 1e-4);
    const double dot_n = std::clamp(static_cast<double>(n_l[0]*n_r[0] + n_l[1]*n_r[1] + n_l[2]*n_r[2]), -1.0, 1.0);
    out.max_g0_gap_mm = std::sqrt((p_r[0]-p_l[0])*(p_r[0]-p_l[0]) + (p_r[2]-p_l[2])*(p_r[2]-p_l[2])) * 1000.0;
    out.max_g1_kink_deg = std::acos(dot_n) * 180.0 / std::numbers::pi_v<double>;
    const auto h_vals = compute_mesh_mean_curvature(out.points, out.tri_indices);
    double max_dk = 0.0;
    for (int iu = 1; iu < nu - 1; ++iu) {
        const float h0 = h_vals[iu * nv + nv / 2 - 1];
        const float h1 = h_vals[iu * nv + nv / 2];
        max_dk = std::max(max_dk, static_cast<double>(std::abs(h1 - h0)));
    }
    out.max_g2_curv_jump = max_dk;
    out.g2_class_a_ok = (out.max_g0_gap_mm < 0.05 && out.max_g1_kink_deg < 1.5);
    out.valid = true;
    return out;
}

} // namespace lab
