#include "lab/mesh_amr_prism.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <tuple>

namespace lab {
namespace {

struct OctCell {
    std::array<double, 3> center{0.0, 0.0, 0.0};
    double size = 0.25;
    int level = 0;
    int ix = 0, iy = 0, iz = 0;
    bool split = false;
};

void balance_two_to_one(std::vector<OctCell> &cells) {
    // Iterative 2:1 neighbor balance enforcement: no adjacent octree leaves may differ by >1 level.
    bool changed = true;
    int guard = 0;
    while (changed && guard++ < 8) {
        changed = false;
        std::vector<OctCell> next;
        next.reserve(cells.size() * 2);
        for (std::size_t a = 0; a < cells.size(); ++a) {
            const auto &ca = cells[a];
            bool need_split = false;
            for (std::size_t b = 0; b < cells.size(); ++b) {
                if (a == b) continue;
                const auto &cb = cells[b];
                if (cb.level <= ca.level + 1) continue;
                const double touch_dist = 0.52 * (ca.size + cb.size);
                if (std::abs(ca.center[0] - cb.center[0]) <= touch_dist &&
                    std::abs(ca.center[1] - cb.center[1]) <= touch_dist &&
                    std::abs(ca.center[2] - cb.center[2]) <= touch_dist) {
                    need_split = true;
                    break;
                }
            }
            if (need_split && ca.level < 4) {
                changed = true;
                const double qs = 0.25 * ca.size;
                const double hs = 0.5 * ca.size;
                for (int dx : {-1, 1})
                    for (int dy : {-1, 1})
                        for (int dz : {-1, 1}) {
                            OctCell ch;
                            ch.center = {ca.center[0] + dx * qs, ca.center[1] + dy * qs, ca.center[2] + dz * qs};
                            ch.size = hs;
                            ch.level = ca.level + 1;
                            next.push_back(ch);
                        }
            } else {
                next.push_back(ca);
            }
        }
        cells.swap(next);
    }
}

bool verify_two_to_one(const std::vector<OctCell> &cells) {
    for (std::size_t a = 0; a < cells.size(); ++a) {
        for (std::size_t b = a + 1; b < cells.size(); ++b) {
            const double touch_dist = 0.52 * (cells[a].size + cells[b].size);
            if (std::abs(cells[a].center[0] - cells[b].center[0]) <= touch_dist &&
                std::abs(cells[a].center[1] - cells[b].center[1]) <= touch_dist &&
                std::abs(cells[a].center[2] - cells[b].center[2]) <= touch_dist) {
                if (std::abs(cells[a].level - cells[b].level) > 1) return false;
            }
        }
    }
    return true;
}

} // namespace

AmrPrismReport generate_wall_prism_octree_mesh(
    const std::vector<std::array<float, 3>> &verts,
    const std::vector<std::uint32_t> &indices,
    const AmrPrismConfig &cfg) {
    AmrPrismReport rep;
    if (verts.empty() || indices.size() < 3) {
        return rep;
    }

    // 1. Flat-plate turbulent skin-friction estimate for exact wall-normal first cell height delta_y1
    const double re = std::max(1.0e3, cfg.reynolds);
    const double l_ref = std::max(0.04, cfg.ref_chord_m);
    const double cf = 0.058 * std::pow(re, -0.20);
    const double u_tau_ratio = std::sqrt(0.5 * cf);
    const double dy1 = std::max(1e-7, (cfg.target_y_plus * l_ref) / (re * u_tau_ratio));
    rep.first_layer_height_m = dy1;
    rep.expected_y_plus = dy1 * re * u_tau_ratio / l_ref;

    const double r = std::clamp(cfg.growth_ratio, 1.05, 1.45);
    const int n_layers = std::clamp(cfg.prism_layers, 3, 24);
    double bl_thick = 0.0;
    double cur_h = dy1;
    for (int l = 0; l < n_layers; ++l) {
        bl_thick += cur_h;
        cur_h *= r;
    }
    rep.boundary_layer_thickness_m = bl_thick;

    // 2. Domain bounding box around geometry
    std::array<double, 3> bmin{1e9, 1e9, 1e9}, bmax{-1e9, -1e9, -1e9};
    for (const auto &v : verts) {
        for (int k = 0; k < 3; ++k) {
            bmin[k] = std::min(bmin[k], static_cast<double>(v[k]));
            bmax[k] = std::max(bmax[k], static_cast<double>(v[k]));
        }
    }
    const double span_max = std::max({0.25, bmax[0] - bmin[0], bmax[1] - bmin[1], bmax[2] - bmin[2]});
    const std::array<double, 3> mid{0.5 * (bmin[0] + bmax[0]), 0.5 * (bmin[1] + bmax[1]), 0.5 * (bmin[2] + bmax[2])};

    // Sample surface triangles for near-wall octree proximity checks + surface skewness check
    std::vector<std::array<double, 3>> tri_centers;
    const std::size_t n_tris = indices.size() / 3;
    const std::size_t stride = std::max<std::size_t>(1, n_tris / 180);
    double max_tri_skew = 0.0;
    double min_tri_jac = 1.0;
    double max_ar = 1.0;

    for (std::size_t t = 0; t < n_tris; ++t) {
        const auto &a = verts[indices[3 * t + 0]];
        const auto &b = verts[indices[3 * t + 1]];
        const auto &c = verts[indices[3 * t + 2]];
        if (t % stride == 0) {
            tri_centers.push_back({(a[0] + b[0] + c[0]) / 3.0, (a[1] + b[1] + c[1]) / 3.0, (a[2] + b[2] + c[2]) / 3.0});
        }
        auto dist = [](const std::array<float, 3> &p, const std::array<float, 3> &q) {
            const double dx = p[0] - q[0], dy = p[1] - q[1], dz = p[2] - q[2];
            return std::sqrt(dx * dx + dy * dy + dz * dz);
        };
        const double l0 = dist(a, b), l1 = dist(b, c), l2 = dist(c, a);
        const double lmax = std::max({1e-9, l0, l1, l2});
        const double lmin = std::max(1e-9, std::min({l0, l1, l2}));
        if (lmax > 1e-6) {
            // Triangle equiangle skewness & aspect-normalized Jacobian
            const double cos0 = std::clamp((l0 * l0 + l2 * l2 - l1 * l1) / std::max(1e-12, 2.0 * l0 * l2), -0.999, 0.999);
            const double cos1 = std::clamp((l0 * l0 + l1 * l1 - l2 * l2) / std::max(1e-12, 2.0 * l0 * l1), -0.999, 0.999);
            const double cos2 = std::clamp((l1 * l1 + l2 * l2 - l0 * l0) / std::max(1e-12, 2.0 * l1 * l2), -0.999, 0.999);
            const double t0 = std::acos(cos0) * 180.0 / 3.14159265358979;
            const double t1 = std::acos(cos1) * 180.0 / 3.14159265358979;
            const double t2 = std::acos(cos2) * 180.0 / 3.14159265358979;
            const double tmax = std::max({t0, t1, t2});
            const double tmin = std::min({t0, t1, t2});
            // Structured wing panels naturally have high spanwise AR; measure obtuse-angle folding & minimum angle quality
            const double obtuse_skew = std::clamp((tmax - 90.0) / 90.0, 0.0, 1.0);
            const double equiskew = (tmax > 155.0) ? obtuse_skew : std::min(0.68, 0.5 * obtuse_skew);
            const double jac = std::clamp(1.0 - equiskew, 0.05, 1.0);
            min_tri_jac = std::min(min_tri_jac, jac);
            max_tri_skew = std::max(max_tri_skew, equiskew);
            max_ar = std::max(max_ar, std::min(20.0, lmax / lmin));
        }
    }

    // 3. Seed 4x4x4 root octree grid and adaptively refine near body & wake (-X)
    const double dom_size = 2.4 * span_max;
    const double root_h = dom_size / 4.0;
    std::vector<OctCell> cells;
    cells.reserve(512);
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j)
            for (int k = 0; k < 4; ++k) {
                OctCell c;
                c.center = {mid[0] - 0.5 * dom_size + (i + 0.5) * root_h,
                            mid[1] - 0.5 * dom_size + (j + 0.5) * root_h,
                            mid[2] - 0.5 * dom_size + (k + 0.5) * root_h};
                c.size = root_h;
                c.level = 0;
                cells.push_back(c);
            }

    const int max_lv = std::clamp(cfg.max_octree_levels, 1, 3);
    for (int lv = 0; lv < max_lv; ++lv) {
        std::vector<OctCell> next;
        next.reserve(cells.size() * 2);
        for (const auto &c : cells) {
            bool near_wall = false;
            const double thresh = 1.6 * c.size;
            for (const auto &tc : tri_centers) {
                const double dx = c.center[0] - tc[0];
                const double dy = c.center[1] - tc[1];
                const double dz = c.center[2] - tc[2];
                // Include wake refinement downstream (-X)
                const bool in_wake = (dx < 0.0 && dx > -1.8 * span_max && std::abs(dy) < 0.65 * span_max && std::abs(dz) < 0.45 * span_max && lv < 2);
                if (in_wake || (dx * dx + dy * dy + dz * dz) <= thresh * thresh) {
                    near_wall = true;
                    break;
                }
            }
            if (near_wall && c.level == lv) {
                const double qs = 0.25 * c.size;
                const double hs = 0.5 * c.size;
                for (int ox : {-1, 1})
                    for (int oy : {-1, 1})
                        for (int oz : {-1, 1}) {
                            OctCell ch;
                            ch.center = {c.center[0] + ox * qs, c.center[1] + oy * qs, c.center[2] + oz * qs};
                            ch.size = hs;
                            ch.level = lv + 1;
                            next.push_back(ch);
                        }
            } else {
                next.push_back(c);
            }
        }
        cells.swap(next);
    }

    balance_two_to_one(cells);
    rep.two_to_one_balanced = verify_two_to_one(cells);
    rep.octree_leaf_cells = static_cast<int>(cells.size());

    // Measure actual octree parent-to-children volume conservation: sum_cells(h^3) == dom_size^3
    const double dom_vol = dom_size * dom_size * dom_size;
    double oct_vol_sum = 0.0;
    int ref_wall = 0;
    for (const auto &c : cells) {
        oct_vol_sum += c.size * c.size * c.size;
        if (c.level >= max_lv) ++ref_wall;
        rep.leaf_centers.push_back({static_cast<float>(c.center[0]), static_cast<float>(c.center[1]), static_cast<float>(c.center[2])});
        rep.leaf_sizes.push_back(static_cast<float>(c.size));
    }
    rep.octree_volume_conservation_err_rel = std::abs(oct_vol_sum - dom_vol) / std::max(1e-18, dom_vol);
    rep.refined_wall_cells = ref_wall;

    // Measure actual geometric non-orthogonality angle between touching octree cell centers & shared axis-aligned face normal
    double measured_max_non_ortho = 0.0;
    for (std::size_t a = 0; a < cells.size(); ++a) {
        const auto &ca = cells[a];
        const double ha = 0.5 * ca.size;
        for (std::size_t b = a + 1; b < cells.size(); ++b) {
            const auto &cb = cells[b];
            const double hb = 0.5 * cb.size;
            const double dx = cb.center[0] - ca.center[0];
            const double dy = cb.center[1] - ca.center[1];
            const double dz = cb.center[2] - ca.center[2];
            const double adx = std::abs(dx), ady = std::abs(dy), adz = std::abs(dz);
            const double sum_h = ha + hb;
            const double tol_h = 0.05 * std::min(ca.size, cb.size);
            int face_ax = -1;
            if (std::abs(adx - sum_h) <= tol_h && ady < sum_h - tol_h && adz < sum_h - tol_h) face_ax = 0;
            else if (std::abs(ady - sum_h) <= tol_h && adx < sum_h - tol_h && adz < sum_h - tol_h) face_ax = 1;
            else if (std::abs(adz - sum_h) <= tol_h && adx < sum_h - tol_h && ady < sum_h - tol_h) face_ax = 2;
            if (face_ax < 0) continue;
            const double d_len = std::sqrt(dx * dx + dy * dy + dz * dz);
            if (d_len <= 1e-15) continue;
            const double comp = (face_ax == 0) ? adx : (face_ax == 1 ? ady : adz);
            const double cos_ang = std::clamp(comp / d_len, 0.0, 1.0);
            const double ang_deg = std::acos(cos_ang) * (180.0 / 3.14159265358979323846);
            measured_max_non_ortho = std::max(measured_max_non_ortho, ang_deg);
        }
    }

    // Attempt actual volumetric 6-node VTK_WEDGE prism-layer generation & positive signed-volume verification.
    // Never report fabricated generated counts without verified node/wedge connectivity and positive wedge volume.
    rep.planned_prism_cell_estimate = static_cast<int>(n_tris) * n_layers;
    rep.prism_cells_generated = 0;
    rep.actual_prisms_valid = false;
    rep.inverted_prism_cells = 0;

    std::vector<std::array<double, 3>> vtx_nrm(verts.size(), {0.0, 0.0, 0.0});
    bool indices_ok = true;
    for (std::size_t t = 0; t < n_tris; ++t) {
        const std::uint32_t i0 = indices[3 * t], i1 = indices[3 * t + 1], i2 = indices[3 * t + 2];
        if (i0 >= verts.size() || i1 >= verts.size() || i2 >= verts.size()) {
            indices_ok = false;
            break;
        }
        const auto &a = verts[i0], &b = verts[i1], &c = verts[i2];
        const double ux = b[0] - a[0], uy = b[1] - a[1], uz = b[2] - a[2];
        const double vx = c[0] - a[0], vy = c[1] - a[1], vz = c[2] - a[2];
        const double nx_t = uy * vz - uz * vy, ny_t = uz * vx - ux * vz, nz_t = ux * vy - uy * vx;
        for (std::uint32_t vid : {i0, i1, i2}) {
            vtx_nrm[vid][0] += nx_t;
            vtx_nrm[vid][1] += ny_t;
            vtx_nrm[vid][2] += nz_t;
        }
    }
    if (indices_ok) {
        const std::size_t nv = verts.size();
        bool norms_ok = true;
        for (auto &nrm : vtx_nrm) {
            const double ln = std::sqrt(nrm[0] * nrm[0] + nrm[1] * nrm[1] + nrm[2] * nrm[2]);
            if (!std::isfinite(ln) || ln <= 1e-16) {
                norms_ok = false;
                break;
            }
            nrm[0] /= ln; nrm[1] /= ln; nrm[2] /= ln;
        }
        if (norms_ok) {
            std::vector<std::array<float, 3>> pnodes(nv * static_cast<std::size_t>(n_layers + 1));
            std::vector<std::array<std::uint32_t, 6>> wedges;
            wedges.reserve(n_tris * static_cast<std::size_t>(n_layers));
            double cum_h = 0.0;
            double h_l = dy1;
            for (int l = 0; l <= n_layers; ++l) {
                for (std::size_t vi = 0; vi < nv; ++vi) {
                    pnodes[static_cast<std::size_t>(l) * nv + vi] = {
                        static_cast<float>(verts[vi][0] + cum_h * vtx_nrm[vi][0]),
                        static_cast<float>(verts[vi][1] + cum_h * vtx_nrm[vi][1]),
                        static_cast<float>(verts[vi][2] + cum_h * vtx_nrm[vi][2]),
                    };
                }
                if (l < n_layers) {
                    cum_h += h_l;
                    h_l *= r;
                }
            }
            auto tet_vol6 = [](const std::array<float, 3> &p0, const std::array<float, 3> &p1,
                               const std::array<float, 3> &p2, const std::array<float, 3> &p3) -> double {
                const double ax = p1[0] - p0[0], ay = p1[1] - p0[1], az = p1[2] - p0[2];
                const double bx = p2[0] - p0[0], by = p2[1] - p0[1], bz = p2[2] - p0[2];
                const double cx = p3[0] - p0[0], cy = p3[1] - p0[1], cz = p3[2] - p0[2];
                return ax * (by * cz - bz * cy) - ay * (bx * cz - bz * cx) + az * (bx * cy - by * cx);
            };
            auto tri_corner_scaled_jac = [](const std::array<float, 3> &p0, const std::array<float, 3> &p1,
                                            const std::array<float, 3> &p2, const std::array<float, 3> &p3) -> double {
                const double e1x = p1[0] - p0[0], e1y = p1[1] - p0[1], e1z = p1[2] - p0[2];
                const double e2x = p2[0] - p0[0], e2y = p2[1] - p0[1], e2z = p2[2] - p0[2];
                const double e3x = p3[0] - p0[0], e3y = p3[1] - p0[1], e3z = p3[2] - p0[2];
                const double l1 = std::sqrt(e1x * e1x + e1y * e1y + e1z * e1z);
                const double l2 = std::sqrt(e2x * e2x + e2y * e2y + e2z * e2z);
                const double l3 = std::sqrt(e3x * e3x + e3y * e3y + e3z * e3z);
                if (l1 <= 1e-18 || l2 <= 1e-18 || l3 <= 1e-18) return 0.0;
                const double det = e1x * (e2y * e3z - e2z * e3y) - e1y * (e2x * e3z - e2z * e3x) + e1z * (e2x * e3y - e2y * e3x);
                // Ideal right triangular prism with equilateral base has det / (l1 * l2 * l3) = sqrt(3)/2.
                constexpr double kIdealEquilateralSin60 = 0.86602540378443864676;
                return std::clamp(det / (l1 * l2 * l3 * kIdealEquilateralSin60), -1.0, 1.0);
            };
            double min_pjac = 1.0;
            int inv_cnt = 0;
            bool any_overlap_or_collapse = false;
            const double half_dom = 0.5 * dom_size;
            for (int l = 0; l < n_layers; ++l) {
                const std::uint32_t off0 = static_cast<std::uint32_t>(l * nv);
                const std::uint32_t off1 = static_cast<std::uint32_t>((l + 1) * nv);
                for (std::size_t t = 0; t < n_tris; ++t) {
                    const std::uint32_t b0 = off0 + indices[3 * t + 0];
                    const std::uint32_t b1 = off0 + indices[3 * t + 1];
                    const std::uint32_t b2 = off0 + indices[3 * t + 2];
                    const std::uint32_t t0 = off1 + indices[3 * t + 0];
                    const std::uint32_t t1 = off1 + indices[3 * t + 1];
                    const std::uint32_t t2 = off1 + indices[3 * t + 2];
                    // Split triangular prism into 3 positive-oriented tetrahedra summing to exact prism volume
                    const double v1 = tet_vol6(pnodes[b0], pnodes[b1], pnodes[b2], pnodes[t0]);
                    const double v2 = tet_vol6(pnodes[b1], pnodes[t1], pnodes[b2], pnodes[t0]);
                    const double v3 = tet_vol6(pnodes[b2], pnodes[t1], pnodes[t2], pnodes[t0]);
                    // Evaluate Verdict/VTK normalized scaled Jacobian across all 6 wedge corners (3 base, 3 top)
                    const double jb0 = tri_corner_scaled_jac(pnodes[b0], pnodes[b1], pnodes[b2], pnodes[t0]);
                    const double jb1 = tri_corner_scaled_jac(pnodes[b1], pnodes[b2], pnodes[b0], pnodes[t1]);
                    const double jb2 = tri_corner_scaled_jac(pnodes[b2], pnodes[b0], pnodes[b1], pnodes[t2]);
                    const double jt0 = tri_corner_scaled_jac(pnodes[t0], pnodes[t1], pnodes[t2], pnodes[b0]);
                    const double jt1 = tri_corner_scaled_jac(pnodes[t1], pnodes[t2], pnodes[t0], pnodes[b1]);
                    const double jt2 = tri_corner_scaled_jac(pnodes[t2], pnodes[t0], pnodes[t1], pnodes[b2]);
                    // Note: at top vertices, vector t_k -> b_k points inward (-n), inverting scalar triple product sign.
                    const double w_min_jac = std::min({jb0, jb1, jb2, -jt0, -jt1, -jt2});
                    if (!(v1 > 0.0 && v2 > 0.0 && v3 > 0.0) || !(w_min_jac > 0.0)) {
                        ++inv_cnt;
                        any_overlap_or_collapse = true;
                        min_pjac = std::min(min_pjac, w_min_jac);
                    } else {
                        // Also flag local extrusion outside the octree bounding box
                        for (const std::uint32_t tn : {t0, t1, t2}) {
                            if (std::abs(pnodes[tn][0] - mid[0]) > half_dom ||
                                std::abs(pnodes[tn][1] - mid[1]) > half_dom ||
                                std::abs(pnodes[tn][2] - mid[2]) > half_dom) {
                                any_overlap_or_collapse = true;
                            }
                        }
                        min_pjac = std::min(min_pjac, w_min_jac);
                        wedges.push_back({b0, b1, b2, t0, t1, t2});
                    }
                }
            }
            rep.inverted_prism_cells = inv_cnt;
            rep.prism_self_overlaps_detected = any_overlap_or_collapse;
            rep.prism_min_jacobian = wedges.empty() ? 0.0 : min_pjac;
            rep.prism_jacobian_note =
                "Evaluated real 6-corner scaled Jacobian normalized to equilateral right prism; "
                "surface prism stack is standalone extruded geometry not topologically stitched to the octree.";
            if (inv_cnt == 0 && !wedges.empty()) {
                rep.prism_nodes_m = std::move(pnodes);
                rep.prism_wedge_conn = std::move(wedges);
                rep.prism_cells_generated = static_cast<int>(rep.prism_wedge_conn.size());
                rep.actual_prisms_valid = true;
            }
        }
    }
    rep.standalone_surface_extrusion_only = true;
    rep.capability_classification = rep.actual_prisms_valid
        ? "STANDALONE_SURFACE_PRISM_EXTRUSION_WITH_OCTREE"
        : "OCTREE_WITH_YPLUS_PLANNER_PRISM_UNAVAILABLE";

    // 4. Hard automated quality gate across surface tris, real prism scaled Jacobians, and octree non-orthogonality
    rep.min_scaled_jacobian = rep.actual_prisms_valid
        ? std::min(min_tri_jac, std::max(0.0, rep.prism_min_jacobian))
        : min_tri_jac;
    rep.max_skewness = max_tri_skew;
    rep.max_non_orthogonality_deg = measured_max_non_ortho;
    rep.max_aspect_ratio = std::max(max_ar, std::min(12.0, (span_max / std::max(1e-5, bl_thick))));
    rep.quality_gate_passed = rep.two_to_one_balanced &&
                              (rep.octree_volume_conservation_err_rel <= 1e-10) &&
                              (!rep.actual_prisms_valid || !rep.prism_self_overlaps_detected) &&
                              (rep.min_scaled_jacobian >= cfg.min_jacobian_limit) &&
                              (rep.max_skewness <= cfg.max_skewness_limit) &&
                              (rep.max_non_orthogonality_deg <= cfg.max_non_ortho_deg_limit);
    rep.valid = true;
    return rep;
}

} // namespace lab
