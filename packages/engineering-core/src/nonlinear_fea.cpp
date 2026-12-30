#include "lab/nonlinear_fea.hpp"
#include "lab/scientific_digest.hpp"
#include "lab/thermal_physics.hpp"
#include "lab/units_and_sparse.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <map>
#include <numbers>
#include <numeric>
#include <span>

namespace lab {
namespace {

constexpr double kPi = std::numbers::pi_v<double>;
constexpr double kGravity = 9.80665;
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();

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
    // Reference CFRP tape properties (benchmark baseline; not certified material allowables)
    return {135e9, 9.2e9, 5.1e9, 0.30, 2550e6, 1470e6, 62e6, 240e6, 98e6, 72e6, -0.5e-6, 28e-6};
}

double hashin_matrix_index(double transverse_stress, double in_plane_shear, const PlyMat &material) {
    const double shear = in_plane_shear / material.S12;
    if (transverse_stress >= 0.0) {
        const double tension = transverse_stress / material.Yt;
        return tension * tension + shear * shear;
    }
    const double compression = transverse_stress / (2.0 * material.S12);
    const double compressive_strength = material.Yc / (2.0 * material.S12);
    return compression * compression + shear * shear +
           (compressive_strength * compressive_strength - 1.0) * transverse_stress / material.Yc;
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

// Compute 8-node hex B matrix and signed Jacobian determinant at natural coords (xi, eta, zeta).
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
        return std::isfinite(detJ) ? detJ : -1.0;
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

inline double norm_vec3(const std::array<double, 3> &v) {
    return std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
}

inline std::array<double, 3> cross_vec3(const std::array<double, 3> &a, const std::array<double, 3> &b) {
    return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}

bool has_mesh_indices(const NonlinearFeaConfig &cfg) {
    return !cfg.fixed_node_indices.empty() || !cfg.prescribed_dofs.empty() || !cfg.nodal_forces_n.empty() ||
           !cfg.elem_material_ids.empty() || !cfg.elem_density_kg_m3.empty() || !cfg.elem_youngs_modulus_pa.empty() ||
           !cfg.elem_thermal_expansion_per_k.empty() || !cfg.elem_thermal_delta_c.empty();
}

// A rectilinear boundary is exactly representable when every face lies on
// a grid plane. Never round a plane to fit the requested element budget.
bool fit_structural_planes(const std::vector<std::array<float, 3>> &verts,
                           const std::vector<std::uint32_t> &indices,
                           const std::array<int, 3> &counts,
                           std::array<std::vector<double>, 3> &axes) {
    for (std::size_t t = 0; t < indices.size(); t += 3) {
        const auto &a = verts[indices[t]], &b = verts[indices[t + 1]], &c = verts[indices[t + 2]];
        int normal = -1;
        for (int k = 0; k < 3; ++k) {
            if (a[k] == b[k] && b[k] == c[k]) {
                if (normal >= 0) return false;
                normal = k;
            }
        }
        if (normal < 0) return false;
        axes[normal].push_back(a[normal]);
    }
    for (int k = 0; k < 3; ++k) {
        auto &ax = axes[k];
        std::sort(ax.begin(), ax.end());
        ax.erase(std::unique(ax.begin(), ax.end()), ax.end());
        if (ax.size() < 2 || static_cast<int>(ax.size()) > counts[k] + 1) return false;
        while (static_cast<int>(ax.size()) <= counts[k]) {
            std::size_t split = 1;
            for (std::size_t i = 2; i < ax.size(); ++i)
                if (ax[i] - ax[i-1] > ax[split] - ax[split-1]) split = i;
            ax.insert(ax.begin() + split, (ax[split] + ax[split-1]) * 0.5);
        }
    }
    return true;
}

// Integrals of the four bilinear basis functions in local unit-cell coordinates.
// For a straight extrusion each end of a vertical edge gets half the integral.
using CapWeights = std::array<double, 4>;
using XY = std::array<double, 2>;
using HexPoint = std::array<double, 4>; // xi, eta, zeta, reference volume weight
using HexRule = std::vector<HexPoint>;
struct CapTriangle {
    std::array<XY, 3> vertices;
    double projected_jacobian;
};

constexpr std::array<double, 3> kGauss3Points{-0.77459666924148338, 0.0, 0.77459666924148338};
constexpr std::array<double, 3> kGauss3Weights{5.0/9, 8.0/9, 5.0/9};

void append_extrusion_quadrature(const CapTriangle &triangle, HexRule &rule) {
    constexpr double gp[]{0.046910077030668004, 0.23076534494715845, 0.5,
                          0.76923465505284155, 0.95308992296933193};
    constexpr double gw[]{0.11846344252809454, 0.23931433524968324, 0.28444444444444444,
                          0.23931433524968324, 0.11846344252809454};
    // Map a square to the clipped cap triangle, then extrude along z.
    // The elastic H8 integrands have degree at most eight on the cap and
    // four through the height, including the finite-strain tangent terms.
    const auto &v = triangle.vertices;
    for (int i = 0; i < 5; ++i) {
        const double u = gp[i];
        for (int j = 0; j < 5; ++j) {
            const double t = (1.0 - u) * gp[j];
            const double x = v[0][0] + u * (v[1][0] - v[0][0]) + t * (v[2][0] - v[0][0]);
            const double y = v[0][1] + u * (v[1][1] - v[0][1]) + t * (v[2][1] - v[0][1]);
            const double cap_weight = 4.0 * triangle.projected_jacobian * (1.0 - u) * gw[i] * gw[j];
            for (std::size_t k = 0; k < kGauss3Points.size(); ++k)
                rule.push_back({2.0*x - 1.0, 2.0*y - 1.0, kGauss3Points[k], cap_weight * kGauss3Weights[k]});
        }
    }
}

void integrate_cap_triangle(std::vector<XY> poly, CapWeights &w, std::vector<CapTriangle> *triangles) {
    for (int axis : {0, 1}) {
        for (int bound : {0, 1}) {
            if (poly.size() < 3) return;
            std::vector<XY> clipped;
            auto prev = poly.back();
            const auto inside = [&](XY p) { return bound ? p[axis] <= 1 : p[axis] >= 0; };
            for (const auto &p : poly) {
                if (inside(p) != inside(prev)) {
                    const double t = (bound - prev[axis]) / (p[axis] - prev[axis]);
                    XY q{};
                    q[axis] = bound;
                    q[1-axis] = std::lerp(prev[1-axis], p[1-axis], t);
                    clipped.push_back(q);
                }
                if (inside(p)) clipped.push_back(p);
                prev = p;
            }
            poly.swap(clipped);
        }
    }
    // Triangulate the convex intersection. Three edge midpoints integrate
    // degree two exactly, including the xy term in each shape function.
    for (std::size_t i = 2; i < poly.size(); ++i) {
        const std::array v{poly[0], poly[i-1], poly[i]};
        const double jacobian = std::abs((v[1][0]-v[0][0])*(v[2][1]-v[0][1]) -
                                         (v[1][1]-v[0][1])*(v[2][0]-v[0][0]));
        const double weight = jacobian / 6.0;
        if (triangles && jacobian > 0.0) triangles->push_back({v, jacobian});
        for (int j = 0; j < 3; ++j) {
            const double x = (v[j][0] + v[(j+1)%3][0]) * 0.5;
            const double y = (v[j][1] + v[(j+1)%3][1]) * 0.5;
            w[0] += weight*(1-x)*(1-y);
            w[1] += weight*x*(1-y);
            w[2] += weight*x*y;
            w[3] += weight*(1-x)*y;
        }
    }
}

std::vector<CapWeights> extrusion_weights(
    const std::vector<std::array<float, 3>> &verts, const std::vector<std::uint32_t> &indices,
    const std::array<double, 3> &lo, const std::array<double, 3> &hi,
    int nx, int ny, double dx, double dy, double volume, bool allow_grid_aligned = false,
    std::vector<HexRule> *elastic_rules = nullptr) {
    std::vector<CapWeights> result(nx * ny);
    std::vector<std::vector<CapTriangle>> clipped_triangles(elastic_rules ? result.size() : 0);
    if (elastic_rules) elastic_rules->resize(result.size());
    int orientation = 0;
    for (std::size_t i = 0; i < indices.size(); i += 3) {
        int top = 0;
        XY p[3];
        for (int j = 0; j < 3; ++j) {
            const auto &v = verts[indices[i+j]];
            if (v[2] == hi[2]) ++top;
            else if (v[2] != lo[2]) return {};
            p[j] = {(v[0]-lo[0])/dx, (v[1]-lo[1])/dy};
        }
        if (top == 1 || top == 2) {
            // Every side triangle must include an exactly vertical edge.
            if (p[0] != p[1] && p[1] != p[2] && p[2] != p[0]) return {};
            continue;
        }
        double cross = (p[1][0]-p[0][0])*(p[2][1]-p[0][1]) -
                       (p[1][1]-p[0][1])*(p[2][0]-p[0][0]);
        if (!top) cross = -cross;
        if (!orientation) orientation = cross > 0 ? 1 : -1;
        if (orientation * cross <= 0) return {};
        if (!top) continue;
        for (int x = 0; x < nx; ++x) {
            if (std::max({p[0][0],p[1][0],p[2][0]}) <= x ||
                std::min({p[0][0],p[1][0],p[2][0]}) >= x+1) continue;
            for (int y = 0; y < ny; ++y) {
                if (std::max({p[0][1],p[1][1],p[2][1]}) <= y ||
                    std::min({p[0][1],p[1][1],p[2][1]}) >= y+1) continue;
                const auto cell = x*ny+y;
                integrate_cap_triangle({{p[0][0]-x,p[0][1]-y}, {p[1][0]-x,p[1][1]-y},
                                        {p[2][0]-x,p[2][1]-y}}, result[cell],
                                       elastic_rules ? &clipped_triangles[cell] : nullptr);
            }
        }
    }
    double area = 0;
    bool cut = false;
    for (std::size_t i = 0; i < result.size(); ++i) {
        auto &w = result[i];
        const double fraction = std::accumulate(w.begin(), w.end(), 0.0);
        if (fraction > 1 + 1e-10) return {};
        if (fraction < 1e-13) w.fill(0);
        else if (fraction >= 1 - 1e-13) w.fill(0.25);
        else {
            cut = true;
            // Full cells use the regular tensor rule, even when the input
            // cap happens to contain many small triangles.
            if (elastic_rules)
                for (const auto &triangle : clipped_triangles[i])
                    append_extrusion_quadrature(triangle, (*elastic_rules)[i]);
        }
        area += std::accumulate(w.begin(), w.end(), 0.0);
    }
    if ((!cut && !allow_grid_aligned) || std::abs(area*dx*dy*(hi[2]-lo[2]) - volume) > volume*1e-6) return {};
    return result;
}

template<std::size_t N>
std::array<HexPoint, N*N*N> tensor_hex_quadrature(const std::array<double, N> &points,
                                                 const std::array<double, N> &weights) {
    std::array<HexPoint, N*N*N> rule;
    std::size_t index = 0;
    for (std::size_t x = 0; x < N; ++x)
        for (std::size_t y = 0; y < N; ++y)
            for (std::size_t z = 0; z < N; ++z)
                rule[index++] = {points[x], points[y], points[z], weights[x]*weights[y]*weights[z]};
    return rule;
}

struct CellMass {
    std::array<double, 8> nodal_mass_kg{};
    double volume_m3 = 0.0;
};

struct ExtrudedComponentMass {
    std::vector<CellMass> cells;
    std::map<std::string, double> by_material_kg;
};

ExtrudedComponentMass integrate_extruded_component_mass(
    const std::vector<std::array<float, 3>> &verts, const std::vector<std::uint32_t> &indices,
    const NonlinearFeaConfig &cfg,
    const std::array<double, 3> &grid_origin, int nx, int ny, int nz, double dx, double dy, double dz) {
    std::map<int, std::vector<std::uint32_t>> by_solid;
    for (std::size_t t = 0; t < cfg.tri_solid_ids.size(); ++t) {
        auto &triangles = by_solid[cfg.tri_solid_ids[t]];
        triangles.insert(triangles.end(), indices.begin() + 3*t, indices.begin() + 3*t + 3);
    }
    if (by_solid.size() < 2 || by_solid.size() != cfg.region_materials.size()) return {};

    ExtrudedComponentMass out;
    out.cells.resize(static_cast<std::size_t>(nx * ny * nz));
    for (const auto &region : cfg.region_materials) {
        const auto found = by_solid.find(region.solid_id);
        if (found == by_solid.end() || !std::isfinite(region.density_kg_m3) || region.density_kg_m3 <= 0.0) return {};
        const auto &triangles = found->second;
        const auto surface = validate_cad_surface_integrity(verts, triangles);
        if (!surface.valid || !surface.closed || surface.component_count != 1 ||
            !(surface.cad_solid_volume_m3 > 1e-14)) return {};

        auto lo = grid_origin;
        auto hi = grid_origin;
        lo[2] = std::numeric_limits<double>::infinity();
        hi[2] = -lo[2];
        for (const auto index : triangles) {
            lo[2] = std::min(lo[2], static_cast<double>(verts[index][2]));
            hi[2] = std::max(hi[2], static_cast<double>(verts[index][2]));
        }
        const auto cap = extrusion_weights(verts, triangles, lo, hi, nx, ny, dx, dy,
                                           surface.cad_solid_volume_m3, true);
        if (cap.empty()) return {};

        // The trilinear weights separate into a bilinear cap integral and a linear
        // height integral. This preserves each component's gravity force and moment.
        double integrated_volume = 0.0;
        for (int z = 0; z < nz; ++z) {
            const double z0 = grid_origin[2] + z * dz;
            const double bottom = std::clamp(lo[2] - z0, 0.0, dz);
            const double top = std::clamp(hi[2] - z0, 0.0, dz);
            if (top <= bottom) continue;
            const double height = top - bottom;
            const double upper_weight = (top + bottom) / (2.0 * dz);
            const double slab_volume = dx * dy * height;
            for (int i = 0; i < nx * ny; ++i) {
                const double area_fraction = std::accumulate(cap[i].begin(), cap[i].end(), 0.0);
                if (area_fraction == 0.0) continue;
                const auto cell = static_cast<std::size_t>(i * nz + z);
                const double volume = slab_volume * area_fraction;
                integrated_volume += volume;
                out.cells[cell].volume_m3 += volume;
                for (int corner = 0; corner < 4; ++corner) {
                    const double edge_mass = slab_volume * cap[i][corner] * region.density_kg_m3;
                    out.cells[cell].nodal_mass_kg[corner] += edge_mass * (1.0 - upper_weight);
                    out.cells[cell].nodal_mass_kg[corner + 4] += edge_mass * upper_weight;
                }
            }
        }
        if (std::abs(integrated_volume - surface.cad_solid_volume_m3) > surface.cad_solid_volume_m3 * 1e-6)
            return {};
        out.by_material_kg[region.material_id] += integrated_volume * region.density_kg_m3;
    }
    return out;
}

using Point3 = std::array<double, 3>;

std::vector<Point3> clip_facet(const std::vector<Point3> &facet, int axis, double bound, bool keep_above) {
    if (facet.size() < 3) return {};
    const auto inside = [&](const Point3 &p) { return (p[axis] >= bound) == keep_above; };
    std::vector<Point3> clipped;
    clipped.reserve(facet.size() + 1);
    auto previous = facet.back();
    for (const auto &p : facet) {
        if (inside(previous) != inside(p)) {
            const double s = (bound - previous[axis]) / (p[axis] - previous[axis]);
            Point3 crossing{};
            for (int j = 0; j < 3; ++j) crossing[j] = std::lerp(previous[j], p[j], s);
            crossing[axis] = bound;
            clipped.push_back(crossing);
        }
        if (inside(p)) clipped.push_back(p);
        previous = p;
    }
    return clipped;
}

// The signed projection of the boundary onto XY integrates vertical
// primitives of the H8 shape functions. Facets above the cell contribute
// the full vertical primitive. Bottom and top facets cancel in empty cells.
void integrate_facet_mass(const std::vector<Point3> &facet, int ix, int iy, int iz,
                          std::array<double, 8> &weights) {
    constexpr double offset = 0.38729833462074169; // sqrt(3/5) / 2
    constexpr double gp[]{0.5-offset, 0.5, 0.5+offset};
    constexpr double gw[]{5.0/18, 4.0/9, 5.0/18};
    for (std::size_t i = 2; i < facet.size(); ++i) {
        Point3 du{}, dv{};
        for (int j = 0; j < 3; ++j) {
            du[j] = facet[i-1][j] - facet[0][j];
            dv[j] = facet[i][j] - facet[0][j];
        }
        const double projected_jacobian = du[0]*dv[1] - du[1]*dv[0];
        // A square-to-triangle map and 3-point Gauss in each direction
        // integrate the degree-four facet polynomial, including the map Jacobian.
        for (int a = 0; a < 3; ++a) {
            for (int b = 0; b < 3; ++b) {
                const double u = gp[a], v = (1-u)*gp[b];
                const double x = facet[0][0] - ix + u*du[0] + v*dv[0];
                const double y = facet[0][1] - iy + u*du[1] + v*dv[1];
                const double h = std::clamp(facet[0][2] - iz + u*du[2] + v*dv[2], 0.0, 1.0);
                const double dA = projected_jacobian * (1-u) * gw[a] * gw[b];
                const double upper = h*h/2;
                const double base[]{(1-x)*(1-y), x*(1-y), x*y, (1-x)*y};
                for (int j = 0; j < 4; ++j) {
                    weights[j] += dA * base[j] * (h-upper);
                    weights[j+4] += dA * base[j] * upper;
                }
            }
        }
    }
}

std::vector<CellMass> integrate_single_solid_mass(
    const std::vector<std::array<float, 3>> &verts, const std::vector<std::uint32_t> &indices,
    const Point3 &origin, const Point3 &spacing, int nx, int ny, int nz,
    double reference_volume, double density) {
    std::vector<std::array<double, 8>> weights(nx*ny*nz);
    for (std::size_t t = 0; t < indices.size(); t += 3) {
        std::vector<Point3> facet(3);
        for (int j = 0; j < 3; ++j)
            for (int a = 0; a < 3; ++a)
                facet[j][a] = (verts[indices[t+j]][a] - origin[a]) / spacing[a];
        const auto cell_index = [](double v, int count) {
            return std::clamp(static_cast<int>(v), 0, count-1);
        };
        const auto first = [&](int a, int count) {
            return cell_index(std::min({facet[0][a], facet[1][a], facet[2][a]}), count);
        };
        const auto last = [&](int a, int count) {
            return cell_index(std::max({facet[0][a], facet[1][a], facet[2][a]}), count);
        };
        const int x_last = last(0, nx), y_last = last(1, ny), z_last = last(2, nz);
        for (int x = first(0, nx); x <= x_last; ++x) {
            const auto strip = clip_facet(clip_facet(facet, 0, x, true), 0, x+1, false);
            for (int y = first(1, ny); y <= y_last; ++y) {
                const auto column = clip_facet(clip_facet(strip, 1, y, true), 1, y+1, false);
                if (column.size() < 3) continue;
                for (int z = 0; z <= z_last; ++z) {
                    const auto above_bottom = clip_facet(column, 2, z, true);
                    auto &w = weights[(x*ny+y)*nz+z];
                    integrate_facet_mass(clip_facet(above_bottom, 2, z+1, false), x, y, z, w);
                    integrate_facet_mass(clip_facet(above_bottom, 2, z+1, true), x, y, z, w);
                }
            }
        }
    }

    const double full_volume = spacing[0]*spacing[1]*spacing[2];
    double integrated_volume = 0.0;
    std::vector<CellMass> cells(weights.size());
    for (std::size_t i = 0; i < weights.size(); ++i) {
        auto &w = weights[i];
        for (auto &value : w) {
            if (!std::isfinite(value) || value < -1e-10 || value > 0.125 + 1e-10) return {};
            value = std::clamp(value, 0.0, 0.125);
        }
        const double fraction = std::accumulate(w.begin(), w.end(), 0.0);
        if (fraction <= 1e-10) continue;
        auto &cell = cells[i];
        cell.volume_m3 = full_volume * fraction;
        integrated_volume += cell.volume_m3;
        for (int a = 0; a < 8; ++a) cell.nodal_mass_kg[a] = w[a] * full_volume * density;
    }
    if (std::abs(integrated_volume-reference_volume) > reference_volume * 1e-6) return {};
    return cells;
}

NonlinearFeaResult solve_nonlinear_fea_impl(
    const std::vector<std::array<float, 3>> &verts,
    const std::vector<std::uint32_t> &indices,
    const NonlinearFeaConfig &cfg, bool structural_subset) {
    NonlinearFeaResult res;
    res.equilibrium.mass_consistency_verified = false;
    res.equilibrium.gross_mass_band_passed = false;
    if (verts.empty() || indices.size() < 6 || (indices.size() % 3) != 0) {
        res.termination_reason = "INVALID_MESH";
        return res;
    }
    for (std::uint32_t idx : indices) {
        if (idx >= verts.size()) {
            res.termination_reason = "INVALID_MESH_INDEX";
            return res;
        }
    }
    for (const auto &v : verts) {
        if (!std::isfinite(v[0]) || !std::isfinite(v[1]) || !std::isfinite(v[2])) {
            res.nonfinite_detected = true;
            res.termination_reason = "NONFINITE_MESH";
            return res;
        }
    }

    if (!cfg.tri_solid_ids.empty() && cfg.tri_solid_ids.size() != indices.size() / 3) {
        res.termination_reason = "TRI_SOLID_ID_SIZE_MISMATCH";
        return res;
    }
    std::map<int, const SolidRegionMaterialSpec *> region_by_solid;
    bool has_exclusions = false;
    for (const auto &rm : cfg.region_materials) {
        if (!region_by_solid.emplace(rm.solid_id, &rm).second) {
            res.termination_reason = "DUPLICATE_SOLID_REGION";
            return res;
        }
        has_exclusions |= !rm.participate_structural;
    }
    if (has_exclusions) {
        // Remove entire non-participating solids before computing bounds
        // or occupancy. Mixed surfaces need an explicit load-transfer map.
        auto &eq = res.equilibrium;
        eq.complete_assembly_mass_kg = cfg.complete_assembly_mass_kg;
        eq.lumped_nonstructural_mass_kg = cfg.nonstructural_lumped_mass_kg;
        std::map<int, bool> missing;
        for (int id : cfg.tri_solid_ids)
            if (!region_by_solid.count(id)) missing[id] = true;
        if (cfg.tri_solid_ids.empty() || !missing.empty()) {
            eq.unmapped_solid_ids_count = static_cast<int>(missing.size());
            eq.mass_reference_source = "UNAVAILABLE_INCOMPLETE_REGION_MATERIAL_MAPPING";
            eq.mass_consistency_status = "UNCHECKED_INCOMPLETE_REGION_MATERIAL_MAPPING";
            res.termination_reason = "INCOMPLETE_STRUCTURAL_PARTICIPATION_MAP";
            return res;
        }
        if (has_mesh_indices(cfg) || !cfg.tri_cp.empty() ||
            cfg.load_source == StructuralLoadSource::CfdSurfacePressure) {
            res.termination_reason = "STRUCTURAL_SUBSET_REQUIRES_LOAD_OR_INDEX_REMAP";
            return res;
        }
        NonlinearFeaConfig subset = cfg;
        subset.tri_solid_ids.clear();
        std::erase_if(subset.region_materials, [](const auto &rm) { return !rm.participate_structural; });
        std::vector<std::array<float, 3>> points;
        std::vector<std::uint32_t> faces;
        std::vector<int> remap(verts.size(), -1);
        for (std::size_t t = 0; t < cfg.tri_solid_ids.size(); ++t) {
            const int sid = cfg.tri_solid_ids[t];
            if (!region_by_solid.at(sid)->participate_structural) continue;
            subset.tri_solid_ids.push_back(sid);
            for (int j = 0; j < 3; ++j) {
                const auto v = indices[3*t+j];
                if (remap[v] < 0) {
                    remap[v] = static_cast<int>(points.size());
                    points.push_back(verts[v]);
                }
                faces.push_back(static_cast<std::uint32_t>(remap[v]));
            }
        }
        if (faces.empty()) {
            res.termination_reason = "NO_PARTICIPATING_STRUCTURAL_SOLIDS";
            return res;
        }
        auto result = solve_nonlinear_fea_impl(points, faces, subset, true);
        // No invented stress values on omitted triangles, and no claimed
        // assembly response without mount positions or transferred reactions.
        result.tri_vm_mpa.clear();
        result.tri_plastic_strain.clear();
        result.tri_damage_fi.clear();
        result.authoritative_result_accepted = false;
        if (result.structural_fos_available) {
            result.structural_fos_status = "UNAVAILABLE_INCOMPLETE_ASSEMBLY_LOADS";
        }
        result.structural_fos_available = false;
        result.structural_fos = kNaN;
        result.warnings.push_back("Structural subset only. Loads from excluded components are unavailable.");
        return result;
    }

    std::string mat_err;
    if (!validate_isotropic_elastic_material(cfg.youngs_modulus_pa, cfg.poisson_ratio, cfg.density_kg_m3, mat_err)) {
        res.nonfinite_detected = !std::isfinite(cfg.youngs_modulus_pa) || !std::isfinite(cfg.poisson_ratio) ||
                                 !std::isfinite(cfg.density_kg_m3);
        res.termination_reason = mat_err;
        return res;
    }
    if (!std::isfinite(cfg.load_factor_g) || !std::isfinite(cfg.aero_lift_n) ||
        !std::isfinite(cfg.impact_velocity_m_s) || !std::isfinite(cfg.impactor_mass_kg) ||
        !std::isfinite(cfg.reference_temp_c) || !std::isfinite(cfg.thermal_delta_c) ||
        (!std::isnan(cfg.thermal_expansion_per_k) && !std::isfinite(cfg.thermal_expansion_per_k)) ||
        !std::isfinite(cfg.newton_tol) ||
        !std::isfinite(cfg.body_accel_m_s2[0]) || !std::isfinite(cfg.body_accel_m_s2[1]) || !std::isfinite(cfg.body_accel_m_s2[2]) ||
        !std::isfinite(cfg.moment_ref_m[0]) || !std::isfinite(cfg.moment_ref_m[1]) || !std::isfinite(cfg.moment_ref_m[2])) {
        res.nonfinite_detected = true;
        res.termination_reason = "NONFINITE_INPUT";
        return res;
    }

    if (cfg.mode == NonlinearFeaMode::ExplicitBirdStrikeContact && cfg.impactor_mass_kg <= 0.0) {
        res.termination_reason = "INVALID_IMPACTOR_MASS";
        return res;
    }

    StructuralMaterialSpec resolved_mat{};
    bool has_resolved_mat = false;
    bool material_temp_out_of_range = false;
    std::string material_temp_err{};
    if (!cfg.material_id.empty()) {
        if (!lookup_structural_material(cfg.material_id, resolved_mat)) {
            res.termination_reason = "UNKNOWN_MATERIAL_ID";
            return res;
        }
        has_resolved_mat = true;
        if (cfg.mode == NonlinearFeaMode::ProgressiveCompositeCDM && resolved_mat.category != "composite") {
            res.constitutive_applicability_status = "UNSUPPORTED_NON_COMPOSITE_MATERIAL_WITH_CDM";
            res.termination_reason = "MATERIAL_CONSTITUTIVE_MISMATCH_METAL_WITH_COMPOSITE_CDM";
            return res;
        }
        const double op_t_c = cfg.reference_temp_c + cfg.thermal_delta_c;
        if (!validate_structural_material(resolved_mat, op_t_c, true, material_temp_err)) {
            if (cfg.enforce_material_temp_limits) {
                res.termination_reason = material_temp_err;
                return res;
            }
            material_temp_out_of_range = true;
            res.warnings.push_back("Material service-temperature range exceeded (" + material_temp_err +
                                   "); authoritative acceptance withheld.");
        }
    }

    // 1. Validate surface topology & discretize active hexahedral elements via strict solid interior occupancy
    const SurfaceIntegrityReport surf_info = validate_cad_surface_integrity(verts, indices, {}, false);
    if (surf_info.has_nonfinite_coords || surf_info.has_invalid_indices) {
        res.nonfinite_detected = surf_info.has_nonfinite_coords;
        res.termination_reason = surf_info.detail.empty() ? "INVALID_SURFACE" : surf_info.detail;
        return res;
    }

    std::array<double, 3> bmin{1e30, 1e30, 1e30}, bmax{-1e30, -1e30, -1e30};
    for (const auto &v : verts) {
        for (int a = 0; a < 3; ++a) {
            bmin[a] = std::min(bmin[a], static_cast<double>(v[a]));
            bmax[a] = std::max(bmax[a], static_cast<double>(v[a]));
        }
    }
    const std::array<double, 3> raw_ext{bmax[0] - bmin[0], bmax[1] - bmin[1], bmax[2] - bmin[2]};
    if (raw_ext[0] <= 1e-12 || raw_ext[1] <= 1e-12 || raw_ext[2] <= 1e-12) {
        res.termination_reason = "DEGENERATE_GEOMETRY_ZERO_SPAN";
        return res;
    }
    const std::array<double, 3> ext = raw_ext;

    const int nx = std::clamp(cfg.nx, 3, 16);
    const int ny = std::clamp(cfg.ny, 3, 24);
    const int nz = std::clamp(cfg.nz, 2, 10);
    const double dx = ext[0] / nx, dy = ext[1] / ny, dz = ext[2] / nz;

    std::vector<uint8_t> elem_active(nx * ny * nz, 0);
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
        tri_nrms[t] = (dl > 1e-14) ? std::array<double, 3>{cx / dl, cy / dl, cz / dl} : std::array<double, 3>{0, 0, 0};
    }

    auto point_winding = [&](const std::array<double, 3> &p) -> double {
        double sum = 0.0;
        for (std::size_t t = 0; t < n_tris; ++t) {
            const auto &a = verts[indices[3 * t]];
            const auto &b = verts[indices[3 * t + 1]];
            const auto &c = verts[indices[3 * t + 2]];
            const double pax = a[0] - p[0], pay = a[1] - p[1], paz = a[2] - p[2];
            const double pbx = b[0] - p[0], pby = b[1] - p[1], pbz = b[2] - p[2];
            const double pcx = c[0] - p[0], pcy = c[1] - p[1], pcz = c[2] - p[2];
            const double la = std::sqrt(pax * pax + pay * pay + paz * paz);
            const double lb = std::sqrt(pbx * pbx + pby * pby + pbz * pbz);
            const double lc = std::sqrt(pcx * pcx + pcy * pcy + pcz * pcz);
            if (la < 1e-12 || lb < 1e-12 || lc < 1e-12) continue;
            const double crx = pby * pcz - pbz * pcy;
            const double cry = pbz * pcx - pbx * pcz;
            const double crz = pbx * pcy - pby * pcx;
            const double det = pax * crx + pay * cry + paz * crz;
            const double dab = pax * pbx + pay * pby + paz * pbz;
            const double dbc = pbx * pcx + pby * pcy + pbz * pcz;
            const double dca = pcx * pax + pcy * pay + pcz * paz;
            const double den = la * lb * lc + dab * lc + dbc * la + dca * lb;
            sum += 2.0 * std::atan2(det, den);
        }
        return sum / (4.0 * 3.14159265358979323846);
    };

    auto tri_intersects_shrunk_box = [](const std::array<float, 3> &a,
                                        const std::array<float, 3> &b,
                                        const std::array<float, 3> &c,
                                        const std::array<double, 3> &bcenter,
                                        const std::array<double, 3> &half_ext) -> bool {
        const double v0[3] = {a[0] - bcenter[0], a[1] - bcenter[1], a[2] - bcenter[2]};
        const double v1[3] = {b[0] - bcenter[0], b[1] - bcenter[1], b[2] - bcenter[2]};
        const double v2[3] = {c[0] - bcenter[0], c[1] - bcenter[1], c[2] - bcenter[2]};
        for (int axis = 0; axis < 3; ++axis) {
            const double mn = std::min({v0[axis], v1[axis], v2[axis]});
            const double mx = std::max({v0[axis], v1[axis], v2[axis]});
            if (mn >= half_ext[axis] || mx <= -half_ext[axis]) return false;
        }
        const double e0[3] = {v1[0] - v0[0], v1[1] - v0[1], v1[2] - v0[2]};
        const double e1[3] = {v2[0] - v1[0], v2[1] - v1[1], v2[2] - v1[2]};
        const double e2[3] = {v0[0] - v2[0], v0[1] - v2[1], v0[2] - v2[2]};
        const double nrm[3] = {
            e0[1] * (v2[2] - v0[2]) - e0[2] * (v2[1] - v0[1]),
            e0[2] * (v2[0] - v0[0]) - e0[0] * (v2[2] - v0[2]),
            e0[0] * (v2[1] - v0[1]) - e0[1] * (v2[0] - v0[0]),
        };
        const double d_nrm = nrm[0] * v0[0] + nrm[1] * v0[1] + nrm[2] * v0[2];
        const double r_nrm = half_ext[0] * std::abs(nrm[0]) + half_ext[1] * std::abs(nrm[1]) + half_ext[2] * std::abs(nrm[2]);
        if (std::abs(d_nrm) >= r_nrm) return false;
        const double *edges[3] = {e0, e1, e2};
        for (const double *e : edges) {
            // 9 cross-product separating axes e x {ex, ey, ez}
            const double ax = std::abs(e[0]), ay = std::abs(e[1]), az = std::abs(e[2]);
            { // e x ex = (0, -ez, ey)
                const double p0 = -e[2] * v0[1] + e[1] * v0[2];
                const double p1 = -e[2] * v1[1] + e[1] * v1[2];
                const double p2 = -e[2] * v2[1] + e[1] * v2[2];
                const double rad = az * half_ext[1] + ay * half_ext[2];
                if (std::min({p0, p1, p2}) >= rad || std::max({p0, p1, p2}) <= -rad) return false;
            }
            { // e x ey = (ez, 0, -ex)
                const double p0 = e[2] * v0[0] - e[0] * v0[2];
                const double p1 = e[2] * v1[0] - e[0] * v1[2];
                const double p2 = e[2] * v2[0] - e[0] * v2[2];
                const double rad = az * half_ext[0] + ax * half_ext[2];
                if (std::min({p0, p1, p2}) >= rad || std::max({p0, p1, p2}) <= -rad) return false;
            }
            { // e x ez = (-ey, ex, 0)
                const double p0 = -e[1] * v0[0] + e[0] * v0[1];
                const double p1 = -e[1] * v1[0] + e[0] * v1[1];
                const double p2 = -e[1] * v2[0] + e[0] * v2[1];
                const double rad = ay * half_ext[0] + ax * half_ext[1];
                if (std::min({p0, p1, p2}) >= rad || std::max({p0, p1, p2}) <= -rad) return false;
            }
        }
        return true;
    };

    bool used_thin_envelope_fallback = false;
    const std::array<double, 3> half_shrunk{
        dx * (0.5 - 1e-5), dy * (0.5 - 1e-5), dz * (0.5 - 1e-5)};
    std::array<std::vector<double>, 3> axes;
    const bool fitted = surf_info.closed && !surf_info.has_degenerate_tris &&
        !has_mesh_indices(cfg) && !cfg.tri_solid_ids.empty() &&
        std::any_of(cfg.tri_solid_ids.begin(), cfg.tri_solid_ids.end(),
                    [&](int id) { return id != cfg.tri_solid_ids.front(); }) &&
        fit_structural_planes(verts, indices, {nx, ny, nz}, axes);
    std::vector<CapWeights> cap;
    std::vector<HexRule> elastic_extrusion_rules;
    const bool elastic_mode = cfg.mode == NonlinearFeaMode::TotalLagrangianElastic;
    if (surf_info.closed && !surf_info.has_degenerate_tris && !has_mesh_indices(cfg) &&
        surf_info.cad_solid_volume_m3 > 1e-14 &&
        std::all_of(cfg.tri_solid_ids.begin(), cfg.tri_solid_ids.end(),
                    [&](int id) { return id == cfg.tri_solid_ids.front(); })) {
        cap = extrusion_weights(verts, indices, bmin, bmax, nx, ny, dx, dy,
                                surf_info.cad_solid_volume_m3, false,
                                elastic_mode ? &elastic_extrusion_rules : nullptr);
    }
    const bool cut_cells = !cap.empty();
    const bool clipped_elastic_extrusion = cut_cells && elastic_mode;
    std::vector<CellMass> solid_mass;
    const bool single_material = cfg.region_materials.empty() ||
        (cfg.region_materials.size() == 1 && !cfg.tri_solid_ids.empty() &&
         std::all_of(cfg.tri_solid_ids.begin(), cfg.tri_solid_ids.end(),
                     [&](int id) { return id == cfg.region_materials.front().solid_id; }));
    if (cfg.integrate_single_solid_mass && !fitted && !cut_cells && !has_mesh_indices(cfg) &&
        single_material && cfg.mode == NonlinearFeaMode::TotalLagrangianElastic &&
        surf_info.valid && surf_info.closed && surf_info.component_count == 1 &&
        surf_info.cad_solid_volume_m3 > 1e-14) {
        const double density = cfg.region_materials.empty()
            ? cfg.density_kg_m3 : cfg.region_materials.front().density_kg_m3;
        if (!std::isfinite(density) || density <= 0.0) {
            res.termination_reason = "INVALID_ELEMENT_DENSITY";
            return res;
        }
        solid_mass = integrate_single_solid_mass(verts, indices, bmin, {dx, dy, dz}, nx, ny, nz,
                                                 surf_info.cad_solid_volume_m3, density);
        if (solid_mass.empty()) {
            res.termination_reason = "UNRESOLVED_CUT_SOLID_MASS";
            return res;
        }
        const double full_threshold = dx*dy*dz * (1.0 - 1e-10);
        if (std::none_of(solid_mass.begin(), solid_mass.end(), [&](const auto &cell) {
                return cell.volume_m3 > 0.0 && cell.volume_m3 < full_threshold;
            })) {
            solid_mass.clear(); // Grid-aligned solids retain the ordinary full-cell solve.
        }
    }
    const bool integrated_solid_mass = !solid_mass.empty();
    if (cut_cells) {
        for (int i = 0; i < nx * ny; ++i) {
            const double fraction = std::accumulate(cap[i].begin(), cap[i].end(), 0.0);
            if (fraction > 0 && fraction < 1e-8) {
                res.termination_reason = "UNRESOLVED_EXTRUSION_SLIVER";
                return res;
            }
            std::fill_n(elem_active.begin() + i*nz, nz, fraction > 0);
        }
        res.warnings.push_back(clipped_elastic_extrusion
            ? "Extrusion mass and elastic stiffness integrated over occupied material. "
              "Background displacement and stress fields are screening only. No safety factor."
            : "Extrusion mass integrated on clipped facets. Volume-weighted background "
              "stiffness and boundary stresses are screening only. No safety factor.");
    } else if (integrated_solid_mass) {
        for (std::size_t i = 0; i < elem_active.size(); ++i)
            elem_active[i] = solid_mass[i].volume_m3 > 0.0;
        res.warnings.push_back("Gravity uses mass integrated inside the analysis surface. "
                               "Volume-weighted background stiffness and surface stresses are screening only. No safety factor.");
    } else if (fitted) {
        // No boundary can cross a cell interior, so the center alone
        // determines occupancy. Shared faces produce shared H8 nodes.
        const auto mid = [&](int k, int i) { return (axes[k][i] + axes[k][i+1]) * 0.5; };
        for (int ix = 0; ix < nx; ++ix)
            for (int iy = 0; iy < ny; ++iy)
                for (int iz = 0; iz < nz; ++iz) {
                    const double w = point_winding({mid(0, ix), mid(1, iy), mid(2, iz)});
                    if (std::abs(w) > 1.5) {
                        res.termination_reason = "OVERLAPPING_STRUCTURAL_REGIONS";
                        return res;
                    }
                    elem_active[(ix * ny + iy) * nz + iz] = std::abs(w) >= 0.5;
                }
    } else if (surf_info.closed && surf_info.cad_solid_volume_m3 > 1e-14) {
        // Strict closed-solid interior occupancy + zero-padding strict-interior SAT surface crossing.
        for (int ix = 0; ix < nx; ++ix) {
            for (int iy = 0; iy < ny; ++iy) {
                for (int iz = 0; iz < nz; ++iz) {
                    const double x0 = bmin[0] + ix * dx;
                    const double y0 = bmin[1] + iy * dy;
                    const double z0 = bmin[2] + iz * dz;
                    if (std::abs(point_winding({x0 + 0.5 * dx, y0 + 0.5 * dy, z0 + 0.5 * dz})) >= 0.5) {
                        elem_active[(ix * ny + iy) * nz + iz] = 1;
                        continue;
                    }
                    int in_cnt = 0;
                    for (double ox : {0.25, 0.75}) {
                        for (double oy : {0.25, 0.75}) {
                            for (double oz : {0.25, 0.75}) {
                                if (std::abs(point_winding({x0 + ox * dx, y0 + oy * dy, z0 + oz * dz})) >= 0.5) {
                                    ++in_cnt;
                                }
                            }
                        }
                    }
                    if (in_cnt >= 2) {
                        elem_active[(ix * ny + iy) * nz + iz] = 1;
                    }
                }
            }
        }
        // Check thin solid features strictly passing through shrunk cell interiors (never padding into exterior air/cavities)
        for (std::size_t t = 0; t < n_tris; ++t) {
            const auto &p0 = verts[indices[3 * t]];
            const auto &p1 = verts[indices[3 * t + 1]];
            const auto &p2 = verts[indices[3 * t + 2]];
            const int ix0 = std::clamp(static_cast<int>(std::floor((std::min({p0[0], p1[0], p2[0]}) - bmin[0]) / dx)), 0, nx - 1);
            const int ix1 = std::clamp(static_cast<int>(std::floor((std::max({p0[0], p1[0], p2[0]}) - bmin[0]) / dx)), 0, nx - 1);
            const int iy0 = std::clamp(static_cast<int>(std::floor((std::min({p0[1], p1[1], p2[1]}) - bmin[1]) / dy)), 0, ny - 1);
            const int iy1 = std::clamp(static_cast<int>(std::floor((std::max({p0[1], p1[1], p2[1]}) - bmin[1]) / dy)), 0, ny - 1);
            const int iz0 = std::clamp(static_cast<int>(std::floor((std::min({p0[2], p1[2], p2[2]}) - bmin[2]) / dz)), 0, nz - 1);
            const int iz1 = std::clamp(static_cast<int>(std::floor((std::max({p0[2], p1[2], p2[2]}) - bmin[2]) / dz)), 0, nz - 1);
            for (int ix = ix0; ix <= ix1; ++ix) {
                for (int iy = iy0; iy <= iy1; ++iy) {
                    for (int iz = iz0; iz <= iz1; ++iz) {
                        if (elem_active[(ix * ny + iy) * nz + iz]) continue;
                        const std::array<double, 3> bc{
                            bmin[0] + (ix + 0.5) * dx,
                            bmin[1] + (iy + 0.5) * dy,
                            bmin[2] + (iz + 0.5) * dz};
                        if (tri_intersects_shrunk_box(p0, p1, p2, bc, half_shrunk)) {
                            elem_active[(ix * ny + iy) * nz + iz] = 1;
                        }
                    }
                }
            }
        }
    }
    if (!fitted && std::count(elem_active.begin(), elem_active.end(), 1) == 0) {
        // Zero-padding surface-intersection occupancy ONLY for open/sub-voxel thin shells; never claims tight mass match.
        used_thin_envelope_fallback = true;
        const double tight_eps = 1e-9;
        for (std::size_t t = 0; t < n_tris; ++t) {
            const auto &p0 = verts[indices[3 * t]];
            const auto &p1 = verts[indices[3 * t + 1]];
            const auto &p2 = verts[indices[3 * t + 2]];
            const int ix0 = std::clamp(static_cast<int>(std::floor((std::min({p0[0], p1[0], p2[0]}) - tight_eps - bmin[0]) / dx)), 0, nx - 1);
            const int ix1 = std::clamp(static_cast<int>(std::floor((std::max({p0[0], p1[0], p2[0]}) + tight_eps - bmin[0]) / dx)), 0, nx - 1);
            const int iy0 = std::clamp(static_cast<int>(std::floor((std::min({p0[1], p1[1], p2[1]}) - tight_eps - bmin[1]) / dy)), 0, ny - 1);
            const int iy1 = std::clamp(static_cast<int>(std::floor((std::max({p0[1], p1[1], p2[1]}) + tight_eps - bmin[1]) / dy)), 0, ny - 1);
            const int iz0 = std::clamp(static_cast<int>(std::floor((std::min({p0[2], p1[2], p2[2]}) - tight_eps - bmin[2]) / dz)), 0, nz - 1);
            const int iz1 = std::clamp(static_cast<int>(std::floor((std::max({p0[2], p1[2], p2[2]}) + tight_eps - bmin[2]) / dz)), 0, nz - 1);
            for (int ix = ix0; ix <= ix1; ++ix)
                for (int iy = iy0; iy <= iy1; ++iy)
                    for (int iz = iz0; iz <= iz1; ++iz)
                        elem_active[(ix * ny + iy) * nz + iz] = 1;
        }
    }

    ExtrudedComponentMass component_mass;
    if (structural_subset && !fitted && !cut_cells && !integrated_solid_mass && surf_info.closed &&
        cfg.mode == NonlinearFeaMode::TotalLagrangianElastic &&
        cfg.load_source == StructuralLoadSource::ExplicitNodalAndBodyLoads) {
        component_mass = integrate_extruded_component_mass(verts, indices, cfg, bmin, nx, ny, nz, dx, dy, dz);
    }
    const bool integrated_component_mass = !component_mass.cells.empty();
    const auto &integrated_mass = integrated_solid_mass ? solid_mass : component_mass.cells;
    if (integrated_component_mass) {
        for (std::size_t i = 0; i < elem_active.size(); ++i)
            elem_active[i] = component_mass.cells[i].volume_m3 > 0.0;
        used_thin_envelope_fallback = false;
        res.warnings.push_back("Gravity uses clipped component volumes and their assigned densities. "
                               "Overlapping components are summed. Volume-weighted background stiffness and joints remain unqualified.");
    }

    const int n_nx = nx + 1, n_ny = ny + 1, n_nz = nz + 1;
    auto raw_nid = [n_ny, n_nz](int ix, int iy, int iz) -> int { return (ix * n_ny + iy) * n_nz + iz; };
    std::vector<int> used_map(n_nx * n_ny * n_nz, -1);
    std::vector<std::array<double, 3>> nodes_xyz;
    struct HexElem {
        int n[8];
        std::array<double, 3> center;
        CapWeights weights{0.25, 0.25, 0.25, 0.25};
        double fraction = 1.0;
        const CellMass *integrated_mass = nullptr;
        const HexRule *clipped_rule = nullptr;
        double nodal_mass(int a) const {
            return integrated_mass ? integrated_mass->nodal_mass_kg[a] : mass_kg * (weights[a%4] / fraction) * 0.5;
        }
        double vol_m3 = 0.0;
        double mass_kg = 0.0;
        double e_pa = 70.0e9;
        double alpha_per_k = 0.0;
        double delta_t_c = 0.0;
        double d_scale = 1.0;
        double eq_p = 0.0;
        double vm_gauss_mpa = 0.0;
        double vm_elem_avg_mpa = 0.0;
        std::array<double, 6> avg_stress_pa{};
        std::array<double, 6> avg_strain{};
        double hashin_fi = 0.0;
    };
    std::vector<HexElem> elems;

    for (int ix = 0; ix < n_nx; ++ix) {
        for (int iy = 0; iy < n_ny; ++iy) {
            for (int iz = 0; iz < n_nz; ++iz) {
                bool touches_active = false;
                for (int dx_i = -1; dx_i <= 0 && !touches_active; ++dx_i) {
                    const int ex = ix + dx_i;
                    if (ex < 0 || ex >= nx) continue;
                    for (int dy_i = -1; dy_i <= 0 && !touches_active; ++dy_i) {
                        const int ey = iy + dy_i;
                        if (ey < 0 || ey >= ny) continue;
                        for (int dz_i = -1; dz_i <= 0; ++dz_i) {
                            const int ez = iz + dz_i;
                            if (ez >= 0 && ez < nz && elem_active[(ex * ny + ey) * nz + ez]) {
                                touches_active = true;
                                break;
                            }
                        }
                    }
                }
                if (touches_active) {
                    used_map[raw_nid(ix, iy, iz)] = static_cast<int>(nodes_xyz.size());
                    if (fitted) nodes_xyz.push_back({axes[0][ix], axes[1][iy], axes[2][iz]});
                    else nodes_xyz.push_back({bmin[0] + ix * dx, bmin[1] + iy * dy, bmin[2] + iz * dz});
                }
            }
        }
    }

    for (int ix = 0; ix < nx; ++ix) {
        for (int iy = 0; iy < ny; ++iy) {
            for (int iz = 0; iz < nz; ++iz) {
                if (!elem_active[(ix * ny + iy) * nz + iz]) continue;
                const int corners[8][3] = {
                    {ix, iy, iz}, {ix+1, iy, iz}, {ix+1, iy+1, iz}, {ix, iy+1, iz},
                    {ix, iy, iz+1}, {ix+1, iy, iz+1}, {ix+1, iy+1, iz+1}, {ix, iy+1, iz+1},
                };
                HexElem he;
                if (!integrated_mass.empty()) {
                    he.integrated_mass = &integrated_mass[(ix * ny + iy) * nz + iz];
                    he.fraction = std::min(he.integrated_mass->volume_m3 / (dx * dy * dz), 1.0);
                } else if (cut_cells) {
                    he.weights = cap[ix*ny+iy];
                    he.fraction = std::accumulate(he.weights.begin(), he.weights.end(), 0.0);
                    if (clipped_elastic_extrusion && !elastic_extrusion_rules[ix*ny+iy].empty())
                        he.clipped_rule = &elastic_extrusion_rules[ix*ny+iy];
                }
                std::array<double, 3> ctr{0, 0, 0};
                for (int a = 0; a < 8; ++a) {
                    const int rid = raw_nid(corners[a][0], corners[a][1], corners[a][2]);
                    he.n[a] = used_map[rid];
                    for (int c = 0; c < 3; ++c) ctr[c] += nodes_xyz[he.n[a]][c] * 0.125;
                }
                he.center = ctr;
                elems.push_back(he);
            }
        }
    }
    if (elems.empty()) {
        res.termination_reason = "EMPTY_SOLID_MESH";
        return res;
    }

    res.n_elements = static_cast<int>(elems.size());
    res.n_nodes = static_cast<int>(nodes_xyz.size());
    {
        ScientificDigest mesh("nonlinear.h8");
        mesh.field("nodes_m", nodes_xyz);
        mesh.field("elements", elems.size());
        for (const auto &e : elems) mesh.field("hex8", std::to_array(e.n));
        if (cut_cells) mesh.field("extrusion_integrals", cap);
        if (clipped_elastic_extrusion) mesh.field("extrusion_elastic_quadrature", elastic_extrusion_rules);
        if (integrated_solid_mass) {
            for (const auto &e : elems) mesh.field("solid_nodal_mass_kg", e.integrated_mass->nodal_mass_kg);
        }
        if (integrated_component_mass) {
            for (const auto &e : elems) mesh.field("component_nodal_mass_kg", e.integrated_mass->nodal_mass_kg);
        }
        res.computational_mesh_sha256 = mesh.finish();
    }
    const int n_dof = 3 * res.n_nodes;

    if (!cfg.elem_density_kg_m3.empty() && cfg.elem_density_kg_m3.size() != elems.size()) {
        res.termination_reason = "ELEMENT_DENSITY_SIZE_MISMATCH";
        return res;
    }
    if (!cfg.elem_material_ids.empty() && cfg.elem_material_ids.size() != elems.size()) {
        res.termination_reason = "ELEMENT_MATERIAL_ID_SIZE_MISMATCH";
        return res;
    }

    // Build optional CAD solid_id -> region material assignment lookup
    std::map<int, std::vector<std::size_t>> all_tris_by_solid;
    std::map<int, std::vector<std::size_t>> tris_by_solid;
    int unmapped_solids_cnt = 0;
    if (!cfg.tri_solid_ids.empty()) {
        for (std::size_t t = 0; t < cfg.tri_solid_ids.size(); ++t) {
            const int sid = cfg.tri_solid_ids[t];
            all_tris_by_solid[sid].push_back(t);
            if (!region_by_solid.empty() && region_by_solid.count(sid)) {
                tris_by_solid[sid].push_back(t);
            }
        }
        if (!region_by_solid.empty()) {
            for (const auto &[sid, _tlist] : all_tris_by_solid) {
                if (!region_by_solid.count(sid)) {
                    ++unmapped_solids_cnt;
                }
            }
        }
    }
    res.equilibrium.unmapped_solid_ids_count = unmapped_solids_cnt;
    res.equilibrium.all_regions_mapped = (!cfg.tri_solid_ids.empty() && !region_by_solid.empty() && unmapped_solids_cnt == 0);
    auto solid_angle_in = [&](const std::array<double, 3> &pt, const std::vector<std::size_t> &tlist) -> double {
        double omega = 0.0;
        for (const std::size_t tid : tlist) {
            const auto &va = verts[indices[3 * tid + 0]];
            const auto &vb = verts[indices[3 * tid + 1]];
            const auto &vc = verts[indices[3 * tid + 2]];
            const double ax = va[0] - pt[0], ay = va[1] - pt[1], az = va[2] - pt[2];
            const double bx = vb[0] - pt[0], by = vb[1] - pt[1], bz = vb[2] - pt[2];
            const double cx = vc[0] - pt[0], cy = vc[1] - pt[1], cz = vc[2] - pt[2];
            const double la = std::sqrt(ax * ax + ay * ay + az * az);
            const double lb = std::sqrt(bx * bx + by * by + bz * bz);
            const double lc = std::sqrt(cx * cx + cy * cy + cz * cz);
            if (la < 1e-13 || lb < 1e-13 || lc < 1e-13) return 0.5;
            const double bcx = by * cz - bz * cy, bcy = bz * cx - bx * cz, bcz = bx * cy - by * cx;
            const double det = ax * bcx + ay * bcy + az * bcz;
            const double dab = ax * bx + ay * by + az * bz;
            const double dbc = bx * cx + by * cy + bz * cz;
            const double dca = cx * ax + cy * ay + cz * az;
            const double den = la * lb * lc + dab * lc + dbc * la + dca * lb;
            omega += 2.0 * std::atan2(det, den);
        }
        return omega / (4.0 * kPi);
    };

    double min_jac = std::numeric_limits<double>::max();
    double total_mass = 0.0;
    double total_mesh_vol = 0.0;
    std::array<double, 3> com_num{0.0, 0.0, 0.0};
    std::vector<std::vector<int>> elem_conn_list;
    elem_conn_list.reserve(elems.size());
    std::vector<const SolidRegionMaterialSpec *> elem_region_ptr(elems.size(), nullptr);
    res.equilibrium.element_region_ids.assign(elems.size(), cfg.material_id.empty() ? "homogeneous_solid_region" : cfg.material_id);
    for (std::size_t ei = 0; ei < elems.size(); ++ei) {
        auto &he = elems[ei];
        std::array<std::array<double, 3>, 8> xn{};
        std::vector<int> conn_v(8);
        for (int a = 0; a < 8; ++a) {
            xn[a] = nodes_xyz[he.n[a]];
            conn_v[a] = he.n[a];
        }
        elem_conn_list.push_back(std::move(conn_v));
        double evol = 0.0;
        const double dj = compute_hex_gauss_min_jacobian(xn, evol);
        min_jac = std::min(min_jac, dj);
        if (dj <= 1e-15 || evol <= 0.0 || !std::isfinite(dj)) {
            ++res.inverted_elements;
        }
        const SolidRegionMaterialSpec *reg_spec = nullptr;
        if (!tris_by_solid.empty()) {
            for (const auto &[sid, tlist] : tris_by_solid) {
                if (cut_cells || integrated_solid_mass || std::abs(solid_angle_in(he.center, tlist)) >= 0.5) {
                    reg_spec = region_by_solid[sid];
                    break;
                }
            }
        }
        elem_region_ptr[ei] = reg_spec;
        if (!cfg.elem_material_ids.empty() && !cfg.elem_material_ids[ei].empty()) {
            res.equilibrium.element_region_ids[ei] = cfg.elem_material_ids[ei];
        } else if (reg_spec && !reg_spec->material_id.empty()) {
            res.equilibrium.element_region_ids[ei] = reg_spec->material_id;
        }
        double rho_el = cfg.density_kg_m3;
        if (!cfg.elem_density_kg_m3.empty()) {
            rho_el = cfg.elem_density_kg_m3[ei];
        } else if (reg_spec && reg_spec->density_kg_m3 > 0.0) {
            rho_el = reg_spec->density_kg_m3;
        }
        if (!std::isfinite(rho_el) || rho_el <= 0.0) {
            res.nonfinite_detected = !std::isfinite(rho_el);
            res.termination_reason = "INVALID_ELEMENT_DENSITY";
            return res;
        }
        evol *= he.fraction;
        if (he.integrated_mass) {
            const auto &mass = he.integrated_mass->nodal_mass_kg;
            he.vol_m3 = he.integrated_mass->volume_m3;
            he.mass_kg = std::accumulate(mass.begin(), mass.end(), 0.0);
        } else {
            he.vol_m3 = evol;
            he.mass_kg = rho_el * evol;
        }
        if (!integrated_component_mass) {
            res.equilibrium.region_masses_kg[res.equilibrium.element_region_ids[ei]] += he.mass_kg;
        }
        total_mesh_vol += he.vol_m3;
        total_mass += he.mass_kg;
        if (cut_cells || he.integrated_mass) {
            for (int a = 0; a < 8; ++a)
                for (int c = 0; c < 3; ++c) com_num[c] += he.nodal_mass(a) * xn[a][c];
        } else {
            for (int c = 0; c < 3; ++c) com_num[c] += he.mass_kg * he.center[c];
        }
    }
    if (integrated_component_mass) res.equilibrium.region_masses_kg = std::move(component_mass.by_material_kg);
    res.min_jacobian = std::isfinite(min_jac) && res.n_elements > 0 ? min_jac : 0.0;
    res.equilibrium.geometry_solid_volume_m3 = surf_info.closed ? surf_info.cad_solid_volume_m3 : 0.0;

    // Independent geometry-derived mass reference (never self-compare against voxel mesh mass sum):
    // For completely mapped CAD solid regions (zero unmapped regions), sum closed divergence volume V_s * rho_s.
    double cad_independent_geom_mass = 0.0;
    std::string geom_mass_source = "UNAVAILABLE_NO_INDEPENDENT_REFERENCE";
    const bool has_elem_density_override = !cfg.elem_density_kg_m3.empty();
    const bool has_region_mapping = (!tris_by_solid.empty() && !region_by_solid.empty());
    if (!has_elem_density_override && has_region_mapping && unmapped_solids_cnt > 0) {
        geom_mass_source = "UNAVAILABLE_INCOMPLETE_REGION_MATERIAL_MAPPING";
    } else if (!has_elem_density_override && has_region_mapping) {
        bool all_shells_closed = true;
        double region_cad_vol_sum = 0.0;
        double region_cad_mass_sum = 0.0;
        for (const auto &[sid, tlist] : tris_by_solid) {
            const auto *rm = region_by_solid[sid];
            if (!rm) {
                all_shells_closed = false;
                break;
            }
            const double rho_s = (rm->density_kg_m3 > 0.0) ? rm->density_kg_m3 : cfg.density_kg_m3;
            std::map<std::pair<std::uint32_t, std::uint32_t>, int> half_edges;
            double six_v = 0.0;
            for (const std::size_t tid : tlist) {
                const std::uint32_t i0 = indices[3 * tid + 0];
                const std::uint32_t i1 = indices[3 * tid + 1];
                const std::uint32_t i2 = indices[3 * tid + 2];
                const auto &p0 = verts[i0], &p1 = verts[i1], &p2 = verts[i2];
                const double x0 = p0[0], y0 = p0[1], z0 = p0[2];
                const double x1 = p1[0], y1 = p1[1], z1 = p1[2];
                const double x2 = p2[0], y2 = p2[1], z2 = p2[2];
                six_v += x0 * (y1 * z2 - z1 * y2) - y0 * (x1 * z2 - z1 * x2) + z0 * (x1 * y2 - y1 * x2);
                half_edges[{i0, i1}] += 1;
                half_edges[{i1, i2}] += 1;
                half_edges[{i2, i0}] += 1;
            }
            bool shell_closed = !tlist.empty();
            for (const auto &[edge, cnt] : half_edges) {
                const auto twin = half_edges.find({edge.second, edge.first});
                if (cnt != 1 || twin == half_edges.end() || twin->second != 1) {
                    shell_closed = false;
                    break;
                }
            }
            const double v_shell = std::abs(six_v) / 6.0;
            if (!shell_closed || v_shell <= 1e-15) {
                all_shells_closed = false;
                break;
            }
            region_cad_vol_sum += v_shell;
            region_cad_mass_sum += v_shell * rho_s;
        }
        if (all_shells_closed && region_cad_mass_sum > 0.0) {
            cad_independent_geom_mass = region_cad_mass_sum;
            res.equilibrium.geometry_solid_volume_m3 = region_cad_vol_sum;
            geom_mass_source = "INDEPENDENT_CLOSED_CAD_SOLID_REGIONS_DIVERGENCE";
        }
    } else if (!has_elem_density_override && res.equilibrium.geometry_solid_volume_m3 > 0.0) {
        cad_independent_geom_mass = res.equilibrium.geometry_solid_volume_m3 * cfg.density_kg_m3;
        geom_mass_source = "INDEPENDENT_HOMOGENEOUS_CAD_DIVERGENCE_VOLUME";
    }
    res.equilibrium.geometry_solid_mass_kg = cad_independent_geom_mass;
    res.equilibrium.participating_structural_mass_kg =
        (cfg.participating_structural_mass_kg > 0.0 && std::isfinite(cfg.participating_structural_mass_kg))
            ? cfg.participating_structural_mass_kg
            : res.equilibrium.geometry_solid_mass_kg;
    res.equilibrium.complete_assembly_mass_kg =
        (cfg.complete_assembly_mass_kg > 0.0 && std::isfinite(cfg.complete_assembly_mass_kg))
            ? cfg.complete_assembly_mass_kg
            : 0.0;
    res.equilibrium.lumped_nonstructural_mass_kg =
        (cfg.nonstructural_lumped_mass_kg > 0.0 && std::isfinite(cfg.nonstructural_lumped_mass_kg))
            ? cfg.nonstructural_lumped_mass_kg
            : 0.0;
    res.equilibrium.mesh_integrated_volume_m3 = total_mesh_vol;
    res.equilibrium.mesh_integrated_mass_kg = total_mass;
    res.equilibrium.structural_mass_kg = total_mass;
    if (total_mass > 0.0) {
        res.equilibrium.center_of_mass_m = {com_num[0] / total_mass, com_num[1] / total_mass, com_num[2] / total_mass};
    }
    double audit_ref_mass = 0.0;
    if (cfg.participating_structural_mass_kg > 0.0 && std::isfinite(cfg.participating_structural_mass_kg)) {
        audit_ref_mass = cfg.participating_structural_mass_kg;
        res.equilibrium.mass_reference_source = "EXPLICIT_PARTICIPATING_STRUCTURAL_MASS";
    } else if (cfg.expected_assembly_mass_kg > 0.0 && std::isfinite(cfg.expected_assembly_mass_kg)) {
        audit_ref_mass = cfg.expected_assembly_mass_kg;
        res.equilibrium.mass_reference_source = "EXPLICIT_EXPECTED_ASSEMBLY_MASS";
    } else if (res.equilibrium.geometry_solid_mass_kg > 0.0 && std::isfinite(res.equilibrium.geometry_solid_mass_kg)) {
        audit_ref_mass = res.equilibrium.geometry_solid_mass_kg;
        res.equilibrium.mass_reference_source = geom_mass_source;
    } else {
        res.equilibrium.mass_reference_source = geom_mass_source;
        res.equilibrium.mass_consistency_verified = false;
        res.equilibrium.mass_consistency_status =
            (unmapped_solids_cnt > 0 && !has_elem_density_override)
                ? "UNCHECKED_INCOMPLETE_REGION_MATERIAL_MAPPING"
                : "UNCHECKED_NO_INDEPENDENT_REFERENCE_MASS";
    }
    if (audit_ref_mass > 0.0 && std::isfinite(audit_ref_mass)) {
        res.equilibrium.expected_assembly_mass_kg = audit_ref_mass;
        res.equilibrium.mass_discrepancy_ratio = total_mass / audit_ref_mass;
        const bool gross_ok =
            std::isfinite(res.equilibrium.mass_discrepancy_ratio) &&
            res.equilibrium.mass_discrepancy_ratio >= 0.5 &&
            res.equilibrium.mass_discrepancy_ratio <= 2.0;
        const bool tight_ok =
            !used_thin_envelope_fallback && unmapped_solids_cnt == 0 &&
            std::isfinite(res.equilibrium.mass_discrepancy_ratio) &&
            res.equilibrium.mass_discrepancy_ratio >= 0.95 &&
            res.equilibrium.mass_discrepancy_ratio <= 1.05;
        res.equilibrium.gross_mass_band_passed = gross_ok;
        res.equilibrium.tight_mesh_mass_verified = tight_ok;
        res.equilibrium.mass_consistency_verified = tight_ok;
        if (tight_ok) {
            if (integrated_component_mass) res.equilibrium.mass_consistency_status = "COMPONENT_MASS_INTEGRATED";
            else if (integrated_solid_mass) res.equilibrium.mass_consistency_status = "CLIPPED_SOLID_MASS_INTEGRATED";
            else res.equilibrium.mass_consistency_status = "MESH_MASS_VERIFIED_WITHIN_5PCT";
        } else if (gross_ok) {
            res.equilibrium.mass_consistency_status = used_thin_envelope_fallback
                ? "UNRESOLVED_THIN_SHELL_ENVELOPE_GROSS_2X_ONLY"
                : "GROSS_SCREENING_ONLY_WITHIN_2X_BAND";
        } else {
            res.equilibrium.mass_consistency_status = "GROSS_MESH_MASS_MISMATCH_UNQUALIFIED";
        }
        if (!tight_ok) {
            res.warnings.push_back(
                "Structural mesh integrated mass (" + std::to_string(total_mass) + " kg) diverges from reference (" +
                std::to_string(audit_ref_mass) + " kg, ratio=" +
                std::to_string(res.equilibrium.mass_discrepancy_ratio) + "x; status=" +
                res.equilibrium.mass_consistency_status + "): authoritative structural acceptance withheld.");
        }
    }
    if (res.inverted_elements > 0 || res.min_jacobian <= 0.0) {
        res.termination_reason = "INVERTED_OR_DEGENERATE_ELEMENT";
        return res;
    }

    // 2. Material & Constitutive Setup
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
    double ex0 = cfg.youngs_modulus_pa, ey0 = cfg.youngs_modulus_pa;
    double gxy0 = 0.5 * cfg.youngs_modulus_pa / (1.0 + cfg.poisson_ratio);
    std::array<double, 3> comp_alpha_xy{0.0, 0.0, 0.0};
    auto compute_comp_alpha_eff = [&]() -> std::array<double, 3> {
        double A[3][3]{}, Nth[3]{};
        for (int p = 0; p < n_plies; ++p) {
            const double th_m = std::max(1e-5, plies[p].thickness_mm * 1e-3);
            const PlyMat pm = lookup_ply(plies[p].material);
            double qb[3][3]{};
            eval_qbar(pm, plies[p].angle_deg, ply_df[p], ply_dm[p], qb);
            const double rad = plies[p].angle_deg * kPi / 180.0;
            const double c = std::cos(rad), s = std::sin(rad);
            const double axy[3]{
                pm.alpha1 * c * c + pm.alpha2 * s * s,
                pm.alpha1 * s * s + pm.alpha2 * c * c,
                2.0 * (pm.alpha1 - pm.alpha2) * c * s,
            };
            for (int i = 0; i < 3; ++i) {
                for (int j = 0; j < 3; ++j) {
                    A[i][j] += qb[i][j] * th_m;
                    Nth[i] += qb[i][j] * axy[j] * th_m;
                }
            }
        }
        std::vector<double> a_flat(9), b_vec(3), x_vec;
        for (int i = 0; i < 3; ++i) {
            b_vec[i] = Nth[i];
            for (int j = 0; j < 3; ++j) a_flat[i * 3 + j] = A[i][j];
        }
        if (solve_dense_linear_checked(3, std::move(a_flat), std::move(b_vec), x_vec) && x_vec.size() == 3) {
            return {x_vec[0], x_vec[1], x_vec[2]};
        }
        return {0.0, 0.0, 0.0};
    };
    if (cfg.mode == NonlinearFeaMode::ProgressiveCompositeCDM) {
        compute_eff_moduli(ex0, ey0, gxy0);
        comp_alpha_xy = compute_comp_alpha_eff();
        res.material_model_label = "CLT_Effective_Modulus_Composite_Harmonic";
    } else if (cfg.mode == NonlinearFeaMode::J2ElastoPlastic) {
        res.material_model_label = "SmallStrain_J2_IsotropicHardening_RadialReturn";
    } else if (cfg.mode == NonlinearFeaMode::TotalLagrangianElastic) {
        res.material_model_label = "Homogeneous_Isotropic_SaintVenantKirchhoff_TL";
    } else {
        res.material_model_label = "Explicit_ReducedH8_Impact_UnqualifiedPhase6A";
    }
    res.eff_ex_gpa = ex0 * 1e-9;
    res.eff_ey_gpa = ey0 * 1e-9;
    res.eff_gxy_gpa = gxy0 * 1e-9;
    const double base_e_pa = (cfg.mode == NonlinearFeaMode::ProgressiveCompositeCDM) ? std::max(ex0, ey0) : cfg.youngs_modulus_pa;

    // Validate optional per-element moduli, CTE, and thermal deltas + resolve global CTE fail-closed
    const std::size_t n_el = elems.size();
    if (!cfg.elem_youngs_modulus_pa.empty() && cfg.elem_youngs_modulus_pa.size() != n_el) {
        res.termination_reason = "ELEMENT_MODULUS_SIZE_MISMATCH";
        return res;
    }
    if (!cfg.elem_thermal_expansion_per_k.empty() && cfg.elem_thermal_expansion_per_k.size() != n_el) {
        res.termination_reason = "ELEMENT_CTE_SIZE_MISMATCH";
        return res;
    }
    if (!cfg.elem_thermal_delta_c.empty() && cfg.elem_thermal_delta_c.size() != n_el) {
        res.termination_reason = "ELEMENT_TEMP_DELTA_SIZE_MISMATCH";
        return res;
    }

    const bool any_nonzero_elem_dt = std::any_of(cfg.elem_thermal_delta_c.begin(), cfg.elem_thermal_delta_c.end(),
                                                 [](double v) { return !std::isfinite(v) || v != 0.0; });
    const bool any_thermal = (cfg.thermal_delta_c != 0.0) || any_nonzero_elem_dt;

    double default_alpha = 0.0;
    if (!std::isnan(cfg.thermal_expansion_per_k)) {
        default_alpha = cfg.thermal_expansion_per_k;
    } else if (has_resolved_mat && std::isfinite(resolved_mat.thermal_expansion_per_k)) {
        default_alpha = resolved_mat.thermal_expansion_per_k;
    } else if (cfg.mode == NonlinearFeaMode::ProgressiveCompositeCDM) {
        default_alpha = 0.5 * (comp_alpha_xy[0] + comp_alpha_xy[1]);
    } else if (any_thermal && cfg.elem_thermal_expansion_per_k.empty()) {
        res.termination_reason = "MISSING_THERMAL_EXPANSION_COEFFICIENT";
        return res;
    }

    for (std::size_t ei = 0; ei < n_el; ++ei) {
        const SolidRegionMaterialSpec *reg = elem_region_ptr[ei];
        double e_el = cfg.elem_youngs_modulus_pa.empty()
                          ? ((reg && reg->youngs_modulus_pa > 0.0) ? reg->youngs_modulus_pa : base_e_pa)
                          : cfg.elem_youngs_modulus_pa[ei];
        double a_el = cfg.elem_thermal_expansion_per_k.empty()
                          ? ((reg && !std::isnan(reg->thermal_expansion_per_k)) ? reg->thermal_expansion_per_k : default_alpha)
                          : cfg.elem_thermal_expansion_per_k[ei];
        double dt_el = cfg.elem_thermal_delta_c.empty()
                           ? ((reg && !std::isnan(reg->thermal_delta_c)) ? reg->thermal_delta_c : cfg.thermal_delta_c)
                           : cfg.elem_thermal_delta_c[ei];
        if (!std::isfinite(e_el) || e_el <= 0.0) {
            res.nonfinite_detected = !std::isfinite(e_el);
            res.termination_reason = "INVALID_ELEMENT_MODULUS";
            return res;
        }
        if (!std::isfinite(a_el) || !std::isfinite(dt_el)) {
            res.nonfinite_detected = true;
            res.termination_reason = "NONFINITE_THERMAL_INPUT";
            return res;
        }
        elems[ei].e_pa = e_el;
        elems[ei].alpha_per_k = a_el;
        elems[ei].delta_t_c = dt_el;
    }
    if (!cfg.elem_youngs_modulus_pa.empty() || !cfg.elem_thermal_expansion_per_k.empty() ||
        !cfg.elem_density_kg_m3.empty() || (!tris_by_solid.empty() && region_by_solid.size() > 1)) {
        if (cfg.mode == NonlinearFeaMode::TotalLagrangianElastic) {
            res.material_model_label = "Piecewise_Isotropic_ThermoElastic_TL";
        }
    }

    // 3. Explicit Boundary Conditions & 6-DOF Rigid-Body Rank Verification
    const double y_mid = 0.5 * (bmin[1] + bmax[1]);
    const double root_band = std::max(0.65 * dy, 0.10 * ext[1]);
    std::vector<uint8_t> dof_fixed(n_dof, 0);
    std::vector<double> prescribed_val(n_dof, 0.0);

    if (!cfg.prescribed_dofs.empty()) {
        res.boundary_condition_label = "Prescribed_PerDOF_Dirichlet";
        for (const auto &pd : cfg.prescribed_dofs) {
            if (pd.node < 0 || pd.node >= res.n_nodes || pd.comp < 0 || pd.comp >= 3 || !std::isfinite(pd.value_m)) {
                res.termination_reason = !std::isfinite(pd.value_m) ? "NONFINITE_BC_VALUE" : "INVALID_BC_NODE_INDEX";
                return res;
            }
            const int gd = 3 * pd.node + pd.comp;
            if (dof_fixed[gd] && std::abs(prescribed_val[gd] - pd.value_m) > 1e-12) {
                res.termination_reason = "CONFLICTING_BOUNDARY_CONDITIONS";
                return res;
            }
            dof_fixed[gd] = 1;
            prescribed_val[gd] = pd.value_m;
        }
    }
    if (!cfg.fixed_node_indices.empty()) {
        if (cfg.prescribed_dofs.empty()) res.boundary_condition_label = "Explicit_Fixed_Node_Set";
        for (int ni : cfg.fixed_node_indices) {
            if (ni < 0 || ni >= res.n_nodes) {
                res.termination_reason = "INVALID_BC_NODE_INDEX";
                return res;
            }
            for (int c = 0; c < 3; ++c) {
                const int gd = 3 * ni + c;
                if (dof_fixed[gd] && std::abs(prescribed_val[gd]) > 1e-12) {
                    res.termination_reason = "CONFLICTING_BOUNDARY_CONDITIONS";
                    return res;
                }
                dof_fixed[gd] = 1;
                prescribed_val[gd] = 0.0;
            }
        }
    }
    if (cfg.prescribed_dofs.empty() && cfg.fixed_node_indices.empty() && cfg.enforce_default_root_y_mid_bc) {
        res.used_default_root_fixture = true;
        res.boundary_condition_label = "ExplicitDefault_Root_YMid_Cantilever";
        res.warnings.push_back("Default root y=y_mid cantilever support applied (enforce_default_root_y_mid_bc=true).");
        for (int ni = 0; ni < res.n_nodes; ++ni) {
            if (std::abs(nodes_xyz[ni][1] - y_mid) <= root_band) {
                for (int c = 0; c < 3; ++c) dof_fixed[3 * ni + c] = 1;
            }
        }
    }

    int comps = 0, rbm_modes = 0;
    double rbm_eig = 0.0;
    std::string rbm_err;
    res.equilibrium.rigid_body_constrained_modes = 0;
    if (!analyze_rigid_body_constraints_3d(nodes_xyz, elem_conn_list, dof_fixed, comps, rbm_modes, rbm_eig, rbm_err)) {
        res.equilibrium.connected_components = comps;
        res.equilibrium.rigid_body_constrained_modes = rbm_modes;
        res.equilibrium.rigid_body_min_gram_eig = rbm_eig;
        res.termination_reason = rbm_err;
        return res;
    }
    res.equilibrium.connected_components = comps;
    res.equilibrium.rigid_body_constrained_modes = rbm_modes;
    res.equilibrium.rigid_body_min_gram_eig = rbm_eig;

    // 4. Authoritative Load Assembly (Zero Fabricated Pressure, Zero Double Counting, Exact Gravity)
    std::vector<double> f_ref(n_dof, 0.0);
    for (const auto &nf : cfg.nodal_forces_n) {
        if (nf.first < 0 || nf.first >= res.n_nodes) {
            res.termination_reason = "INVALID_LOAD_NODE_INDEX";
            return res;
        }
        if (!std::isfinite(nf.second[0]) || !std::isfinite(nf.second[1]) || !std::isfinite(nf.second[2])) {
            res.nonfinite_detected = true;
            res.termination_reason = "NONFINITE_APPLIED_LOAD";
            return res;
        }
        f_ref[3 * nf.first + 0] += nf.second[0];
        f_ref[3 * nf.first + 1] += nf.second[1];
        f_ref[3 * nf.first + 2] += nf.second[2];
    }

    StructuralLoadSource active_source = cfg.load_source;
    if (active_source == StructuralLoadSource::AutoExplicitOrIntegrated) {
        if (!cfg.tri_cp.empty()) active_source = StructuralLoadSource::CfdSurfacePressure;
        else if (std::abs(cfg.aero_lift_n) > 0.0) active_source = StructuralLoadSource::IntegratedForceElliptical;
        else active_source = StructuralLoadSource::ExplicitNodalAndBodyLoads;
    }

    auto apply_surface_tri_pressure = [&](bool allow_synthetic) -> bool {
        if (cfg.tri_cp.size() != n_tris) {
            if (!allow_synthetic) {
                res.termination_reason = "MISSING_OR_MISMATCHED_CFD_PRESSURE";
                return false;
            }
        }
        if (!allow_synthetic) {
            if (!std::isfinite(cfg.cfd_provenance.dynamic_pressure_pa) || cfg.cfd_provenance.dynamic_pressure_pa <= 0.0 ||
                !std::isfinite(cfg.cfd_provenance.reference_pressure_pa)) {
                res.termination_reason = "INVALID_CFD_REFERENCE_PRESSURE";
                return false;
            }
            if (cfg.cfd_provenance.expected_design_rev_hash != 0 &&
                cfg.cfd_provenance.source_design_rev_hash != cfg.cfd_provenance.expected_design_rev_hash) {
                res.termination_reason = "STALE_CFD_DESIGN_REVISION";
                return false;
            }
            res.exploratory_unqualified_cfd_load = !cfg.cfd_provenance.cfd_qualified;
            if (res.exploratory_unqualified_cfd_load) {
                res.warnings.push_back("Transferred CFD pressure load is not fully qualified: exploratory structural estimate only.");
            }
            res.load_source_label = "CFD_Surface_Pressure_MomentConservingTransfer";
        } else {
            res.used_synthetic_teaching_load = true;
            res.fabricated_pressure_detected = cfg.tri_cp.empty();
            res.load_source_label = "Synthetic_Teaching_Demo_Pressure";
            res.warnings.push_back("Synthetic teaching load selected; not authoritative physical loading.");
        }

        const double q_inf = allow_synthetic ? std::max(1.0, std::abs(cfg.aero_lift_n) / std::max(0.02, ext[0] * ext[1]))
                                             : cfg.cfd_provenance.dynamic_pressure_pa;
        const double p_ref = allow_synthetic ? 0.0 : cfg.cfd_provenance.reference_pressure_pa;

        std::array<double, 3> src_F{0.0, 0.0, 0.0}, src_M{0.0, 0.0, 0.0};
        std::vector<double> f_tri_nodal(n_dof, 0.0);

        for (std::size_t t = 0; t < n_tris; ++t) {
            double cp = 0.0;
            if (t < cfg.tri_cp.size()) {
                cp = static_cast<double>(cfg.tri_cp[t]);
                if (!std::isfinite(cp)) {
                    res.nonfinite_detected = true;
                    res.termination_reason = "NONFINITE_CFD_PRESSURE";
                    return false;
                }
            } else {
                cp = -0.45 * (tri_nrms[t][2] > 0 ? 1.0 : -0.3);
            }
            // Surface traction on solid with outward normal n_out: t = -(p_ref + q_inf*Cp) * n_out
            const double p_abs = p_ref + q_inf * cp;
            const std::array<double, 3> ft{
                -p_abs * tri_area[t] * tri_nrms[t][0],
                -p_abs * tri_area[t] * tri_nrms[t][1],
                -p_abs * tri_area[t] * tri_nrms[t][2],
            };
            const std::array<double, 3> r_arm{
                tri_ctrs[t][0] - cfg.moment_ref_m[0],
                tri_ctrs[t][1] - cfg.moment_ref_m[1],
                tri_ctrs[t][2] - cfg.moment_ref_m[2],
            };
            const auto mt = cross_vec3(r_arm, ft);
            for (int c = 0; c < 3; ++c) {
                src_F[c] += ft[c];
                src_M[c] += mt[c];
            }

            // Locate nearest positive-Jacobian hex element to conserve force & 3D moment identically
            int best_e = 0;
            double best_d2 = std::numeric_limits<double>::max();
            for (int ei = 0; ei < res.n_elements; ++ei) {
                const double ddx = tri_ctrs[t][0] - elems[ei].center[0];
                const double ddy = tri_ctrs[t][1] - elems[ei].center[1];
                const double ddz = tri_ctrs[t][2] - elems[ei].center[2];
                const double d2 = ddx * ddx + ddy * ddy + ddz * ddz;
                if (d2 < best_d2) { best_d2 = d2; best_e = ei; }
            }
            const std::vector<int> e_nodes(std::begin(elems[best_e].n), std::end(elems[best_e].n));
            if (!distribute_point_load_moment_conserving(tri_ctrs[t], ft, nodes_xyz, e_nodes, f_tri_nodal)) {
                res.termination_reason = "LOAD_TRANSFER_SINGULAR_ELEMENT";
                return false;
            }
        }

        std::array<double, 3> tgt_F{0.0, 0.0, 0.0}, tgt_M{0.0, 0.0, 0.0};
        for (int ni = 0; ni < res.n_nodes; ++ni) {
            const std::array<double, 3> fn{f_tri_nodal[3 * ni + 0], f_tri_nodal[3 * ni + 1], f_tri_nodal[3 * ni + 2]};
            const std::array<double, 3> r_arm{
                nodes_xyz[ni][0] - cfg.moment_ref_m[0],
                nodes_xyz[ni][1] - cfg.moment_ref_m[1],
                nodes_xyz[ni][2] - cfg.moment_ref_m[2],
            };
            const auto mn = cross_vec3(r_arm, fn);
            for (int c = 0; c < 3; ++c) {
                tgt_F[c] += fn[c];
                tgt_M[c] += mn[c];
                f_ref[3 * ni + c] += fn[c];
            }
        }
        res.equilibrium.source_load_force_n = src_F;
        res.equilibrium.source_load_moment_nm = src_M;
        res.equilibrium.load_transfer_force_err_n = norm_vec3({tgt_F[0] - src_F[0], tgt_F[1] - src_F[1], tgt_F[2] - src_F[2]});
        res.equilibrium.load_transfer_moment_err_nm = norm_vec3({tgt_M[0] - src_M[0], tgt_M[1] - src_M[1], tgt_M[2] - src_M[2]});
        return true;
    };

    if (active_source == StructuralLoadSource::CfdSurfacePressure) {
        if (!apply_surface_tri_pressure(false)) return res;
    } else if (active_source == StructuralLoadSource::SyntheticTeachingDemo) {
        if (!apply_surface_tri_pressure(true)) return res;
    } else if (active_source == StructuralLoadSource::IntegratedForceElliptical) {
        res.load_source_label = "Integrated_Lift_Elliptical_NoCp";
        res.warnings.push_back("Assumed elliptical lift distribution. Structural response is exploratory.");
        if (std::abs(cfg.aero_lift_n) > 0.0) {
            std::vector<double> w_z(res.n_nodes, 0.0);
            double w_sum = 0.0;
            for (int ni = 0; ni < res.n_nodes; ++ni) {
                if (dof_fixed[3 * ni + 2]) continue;
                const double span_u = std::abs(nodes_xyz[ni][1] - y_mid) / std::max(1e-4, 0.5 * ext[1]);
                const double wi = std::sqrt(std::max(0.05, 1.0 - 0.85 * span_u * span_u));
                w_z[ni] = wi;
                w_sum += wi;
            }
            if (w_sum > 0.0) {
                for (int ni = 0; ni < res.n_nodes; ++ni) {
                    f_ref[3 * ni + 2] += cfg.aero_lift_n * (w_z[ni] / w_sum);
                }
            }
        }
    } else {
        res.load_source_label = "Explicit_Nodal_And_Body_Loads";
    }

    // Consistent element-volume gravitational/maneuver inertia load (int_Omega N^T rho b dV, zero 0.12 heuristic!)
    if (cfg.enable_gravity_inertia && cfg.load_factor_g != 0.0) {
        const std::array<double, 3> b_vec{
            cfg.body_accel_m_s2[0] * cfg.load_factor_g,
            cfg.body_accel_m_s2[1] * cfg.load_factor_g,
            cfg.body_accel_m_s2[2] * cfg.load_factor_g,
        };
        for (const auto &he : elems) {
            for (int a = 0; a < 8; ++a) {
                const double node_m = he.nodal_mass(a);
                f_ref[3 * he.n[a] + 0] += node_m * b_vec[0];
                f_ref[3 * he.n[a] + 1] += node_m * b_vec[1];
                f_ref[3 * he.n[a] + 2] += node_m * b_vec[2];
            }
        }
    }

    // Thermoelastic loads are evaluated consistently at Gauss points via E_el = E - E_th inside the constitutive law.

    {
        std::array<double, 3> app_F{0.0, 0.0, 0.0}, app_M{0.0, 0.0, 0.0};
        for (int ni = 0; ni < res.n_nodes; ++ni) {
            const std::array<double, 3> fn{f_ref[3 * ni + 0], f_ref[3 * ni + 1], f_ref[3 * ni + 2]};
            const std::array<double, 3> r_arm{
                nodes_xyz[ni][0] - cfg.moment_ref_m[0],
                nodes_xyz[ni][1] - cfg.moment_ref_m[1],
                nodes_xyz[ni][2] - cfg.moment_ref_m[2],
            };
            const auto mn = cross_vec3(r_arm, fn);
            for (int c = 0; c < 3; ++c) {
                app_F[c] += fn[c];
                app_M[c] += mn[c];
            }
        }
        res.equilibrium.applied_force_total_n = app_F;
        res.equilibrium.applied_moment_total_nm = app_M;
    }

    // 5. Solver Execution
    std::vector<double> u_tot(n_dof, 0.0);
    const double g2 = 1.0 / std::sqrt(3.0);
    const auto standard_rule = tensor_hex_quadrature(std::array{-g2, g2}, std::array{1.0, 1.0});
    const auto elastic_rule = tensor_hex_quadrature(kGauss3Points, kGauss3Weights);
    double peak_vm_gauss = 0.0;
    double peak_vm_elem_avg = 0.0;

    if (cfg.mode == NonlinearFeaMode::ExplicitBirdStrikeContact) {
        res.solver_name = "Explicit_CentralDiff_BirdStrike_Contact";
        res.element_type_label = "C3D8_1GP_Explicit";
        res.constitutive_applicability_status = "UNQUALIFIED_EXPLICIT_DYNAMIC_SCREENING";
        std::vector<double> m_node(n_dof, 0.0);
        for (const auto &he : elems) {
            for (int a = 0; a < 8; ++a)
                for (int c = 0; c < 3; ++c) m_node[3 * he.n[a] + c] += he.nodal_mass(a);
        }
        double h_min = std::min({dx, dy, dz});
        if (fitted) {
            for (const auto &ax : axes)
                for (std::size_t i = 1; i < ax.size(); ++i)
                    h_min = std::min(h_min, ax[i] - ax[i-1]);
        }
        const double c_wave = std::sqrt(base_e_pa / std::max(100.0, cfg.density_kg_m3));
        const double dt = std::min(5e-5, 0.45 * h_min / std::max(500.0, c_wave));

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
                double coords[8][3], ue[24];
                for (int a = 0; a < 8; ++a) {
                    for (int c = 0; c < 3; ++c) {
                        coords[a][c] = nodes_xyz[he.n[a]][c];
                        ue[3 * a + c] = u_tot[3 * he.n[a] + c];
                    }
                }
                double dNdx[8][3], B[6][24];
                const double detJ_center = hex_b_matrix(coords, 0.0, 0.0, 0.0, dNdx, B);
                const double vol_w = detJ_center * 8.0 * he.fraction;
                double eps[6]{};
                for (int i = 0; i < 6; ++i)
                    for (int j = 0; j < 24; ++j) eps[i] += B[i][j] * ue[j];
                double sig[6]{};
                for (int i = 0; i < 6; ++i)
                    for (int j = 0; j < 6; ++j) sig[i] += dmat[i][j] * eps[j] * he.d_scale;
                const double vm = compute_von_mises_from_cauchy(sig);
                he.vm_gauss_mpa = std::max(he.vm_gauss_mpa, vm * 1e-6);
                he.vm_elem_avg_mpa = he.vm_gauss_mpa;
                if (cfg.yield_strength_mpa > 0.0 && vm * 1e-6 > cfg.yield_strength_mpa) {
                    he.eq_p = std::max(he.eq_p, (vm * 1e-6 - cfg.yield_strength_mpa) / std::max(100.0, cfg.hardening_modulus_mpa));
                    he.d_scale = std::max(0.25, he.d_scale * 0.96);
                }
                for (int j = 0; j < 24; ++j) {
                    double fe = 0.0;
                    for (int i = 0; i < 6; ++i) fe += B[i][j] * sig[i];
                    f_int[3 * he.n[j / 3] + (j % 3)] += fe * vol_w;
                }
            }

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
                    // The nodal update below subtracts f_int once. The projectile
                    // receives the opposite reaction summed over all contacts.
                    f_int[3 * ni + 2] += fc;
                    fc_tot_z += fc;
                }
            }
            const double az_imp = fc_tot_z / cfg.impactor_mass_kg;
            max_fc = std::max(max_fc, fc_tot_z);
            max_g = std::max(max_g, az_imp / kGravity);
            imp_vz += az_imp * dt;
            imp_z += imp_vz * dt;

            for (int d = 0; d < n_dof; ++d) {
                if (dof_fixed[d]) { u_tot[d] = prescribed_val[d]; vel[d] = 0.0; continue; }
                const double acc = (f_ref[d] - f_int[d] - 0.02 * m_node[d] * vel[d] / dt) / std::max(1e-6, m_node[d]);
                if (!std::isfinite(acc)) {
                    res.nonfinite_detected = true;
                    break;
                }
                vel[d] += acc * dt;
                const double u_raw = u_tot[d] + vel[d] * dt;
                if (cfg.allow_displacement_clamp) {
                    const double cap = 0.5 * ext[1];
                    const double clamped = std::clamp(u_raw, -cap, cap);
                    if (std::abs(clamped - u_raw) > 1e-12) ++res.clamp_activations;
                    u_tot[d] = clamped;
                } else {
                    u_tot[d] = u_raw;
                }
            }
            if (res.nonfinite_detected) break;
        }
        res.load_steps_completed = res.nonfinite_detected ? 0 : n_exp;
        res.peak_contact_force_n = max_fc;
        res.peak_impact_accel_g = max_g;
        if (res.nonfinite_detected || !std::isfinite(max_fc) || !std::isfinite(max_g)) {
            res.nonfinite_detected = true;
            res.termination_reason = "NONFINITE_ABORT";
            res.converged = false;
            res.valid = false;
            return res;
        }
        res.converged = res.clamp_activations == 0 && max_fc > 0.0;
        if (res.clamp_activations != 0) res.termination_reason = "DISPLACEMENT_CLAMP_TRIGGERED";
        else if (max_fc == 0.0) res.termination_reason = "NO_CONTACT_DURING_EXPLICIT_STEPS";
        else res.termination_reason = "CONVERGED_EXPLICIT_DYNAMIC";
        double mx_u = 0.0;
        for (int ni = 0; ni < res.n_nodes; ++ni) {
            const double um = std::sqrt(u_tot[3*ni]*u_tot[3*ni] + u_tot[3*ni+1]*u_tot[3*ni+1] + u_tot[3*ni+2]*u_tot[3*ni+2]);
            mx_u = std::max(mx_u, um);
        }
        res.max_disp_mm = mx_u * 1000.0;
        res.residual_dent_mm = kNaN; // Unloading dent not simulated without full elastic-plastic unload pass
    } else {
        if (cfg.mode == NonlinearFeaMode::TotalLagrangianElastic) {
            res.solver_name = "TotalLagrangian_Nonlinear_C3D8";
            if (clipped_elastic_extrusion) res.element_type_label = "C3D8_TotalLagrangian_ClippedExtrusion";
            res.constitutive_applicability_status = "LINEAR_AND_TL_ELASTIC_SMALL_STRAIN_QUALIFIED_SCOPE";
        } else if (cfg.mode == NonlinearFeaMode::J2ElastoPlastic) {
            res.solver_name = "SmallStrain_J2_RadialReturn_C3D8";
            res.constitutive_applicability_status = "SMALL_STRAIN_J2_INCREMENTAL_ASSOCIATIVE";
        } else {
            res.solver_name = "TotalLagrangian_Progressive_Composite_CDM";
            res.constitutive_applicability_status = "UNQUALIFIED_PROGRESSIVE_COMPOSITE_CDM_PHASE6A";
        }

        std::vector<double> step_factors = cfg.load_history_factors;
        if (step_factors.empty()) {
            const int ns = std::clamp(cfg.load_steps, 1, 32);
            step_factors.reserve(ns);
            for (int s = 1; s <= ns; ++s) step_factors.push_back(static_cast<double>(s) / static_cast<double>(ns));
        } else {
            for (double v : step_factors) {
                if (!std::isfinite(v)) {
                    res.nonfinite_detected = true;
                    res.termination_reason = "NONFINITE_LOAD_HISTORY";
                    return res;
                }
            }
        }
        const int n_steps = static_cast<int>(step_factors.size());

        std::vector<double> f_int(n_dof, 0.0), r_vec(n_dof, 0.0), diag_k(n_dof, 1.0);
        std::vector<std::array<double, 24 * 24>> ke_list(elems.size());
        const std::size_t n_gps = elems.size() * 8;
        std::vector<std::array<double, 6>> gp_eps_p_comm(n_gps, std::array<double, 6>{0, 0, 0, 0, 0, 0});
        std::vector<std::array<double, 6>> gp_eps_p_trial(n_gps, std::array<double, 6>{0, 0, 0, 0, 0, 0});
        std::vector<double> gp_eq_p_comm(n_gps, 0.0), gp_eq_p_trial(n_gps, 0.0);
        std::vector<double> gp_diss_comm(n_gps, 0.0), gp_diss_trial(n_gps, 0.0);

        double strain_energy_elem = 0.0;
        double thermal_energy_elem = 0.0;
        double plastic_diss_total = 0.0;
        double max_yield_err_mpa = 0.0;
        int active_plastic_gps = 0;

        auto assemble_tangent_and_internal = [&](double e_scale_global, double th_scale) {
            std::fill(f_int.begin(), f_int.end(), 0.0);
            std::fill(diag_k.begin(), diag_k.end(), 0.0);
            strain_energy_elem = 0.0;
            thermal_energy_elem = 0.0;
            plastic_diss_total = 0.0;
            max_yield_err_mpa = 0.0;
            active_plastic_gps = 0;

            gp_eps_p_trial = gp_eps_p_comm;
            gp_eq_p_trial = gp_eq_p_comm;
            gp_diss_trial = gp_diss_comm;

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
                const double e_eff_elem = he.e_pa * e_scale_global * he.d_scale;
                double dmat[6][6];
                build_isotropic_d(e_eff_elem, cfg.poisson_ratio, 1.0, dmat);

                const double eps_th_lin = he.alpha_per_k * (he.delta_t_c * th_scale);
                double E_th[6]{0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
                if (cfg.mode == NonlinearFeaMode::ProgressiveCompositeCDM &&
                    std::isnan(cfg.thermal_expansion_per_k) && cfg.elem_thermal_expansion_per_k.empty()) {
                    const double dt_el = he.delta_t_c * th_scale;
                    const double ax = comp_alpha_xy[0] * dt_el;
                    const double ay = comp_alpha_xy[1] * dt_el;
                    const double az = 28.0e-6 * dt_el;
                    const double axy = comp_alpha_xy[2] * dt_el;
                    E_th[0] = ax + 0.5 * ax * ax;
                    E_th[1] = ay + 0.5 * ay * ay;
                    E_th[2] = az + 0.5 * az * az;
                    E_th[3] = axy;
                } else if (cfg.mode == NonlinearFeaMode::J2ElastoPlastic) {
                    E_th[0] = eps_th_lin;
                    E_th[1] = eps_th_lin;
                    E_th[2] = eps_th_lin;
                } else {
                    const double e_th_gl = eps_th_lin + 0.5 * eps_th_lin * eps_th_lin;
                    E_th[0] = e_th_gl;
                    E_th[1] = e_th_gl;
                    E_th[2] = e_th_gl;
                }

                double elem_vm_gp_max = 0.0;
                double elem_eq_p_max = 0.0;
                double sig_sum[6]{}, eps_sum[6]{};
                double sample_weight_sum = 0.0;
                std::span<const HexPoint> rule = standard_rule;
                if (clipped_elastic_extrusion) {
                    rule = he.clipped_rule ? std::span<const HexPoint>(*he.clipped_rule)
                                           : std::span<const HexPoint>(elastic_rule);
                }
                const double stiffness_fraction = clipped_elastic_extrusion ? 1.0 : he.fraction;
                for (std::size_t gp_local = 0; gp_local < rule.size(); ++gp_local) {
                    const auto [xi, eta, zeta, weight] = rule[gp_local];
                    double dNdx[8][3], B_lin[6][24];
                    const double detJ = weight * stiffness_fraction * hex_b_matrix(coords, xi, eta, zeta, dNdx, B_lin);
                    const double sample_weight = clipped_elastic_extrusion ? weight : 1.0;

                    double S[6]{};
                    double dmat_ep[6][6];
                    for (int i = 0; i < 6; ++i)
                        for (int j = 0; j < 6; ++j) dmat_ep[i][j] = dmat[i][j];

                    if (cfg.mode == NonlinearFeaMode::J2ElastoPlastic) {
                        const std::size_t gpid = ei * standard_rule.size() + gp_local;
                        // Small-strain incremental associative J2 radial-return plasticity
                        double eps_tot[6]{};
                        for (int i = 0; i < 6; ++i)
                            for (int j = 0; j < 24; ++j) eps_tot[i] += B_lin[i][j] * ue[j];

                        double eps_e_tr[6]{};
                        for (int i = 0; i < 6; ++i) {
                            eps_e_tr[i] = eps_tot[i] - E_th[i] - gp_eps_p_comm[gpid][i];
                            eps_sum[i] += eps_tot[i];
                        }
                        double sig_tr[6]{};
                        for (int i = 0; i < 6; ++i)
                            for (int j = 0; j < 6; ++j) sig_tr[i] += dmat[i][j] * eps_e_tr[j];

                        const double mu_s = 0.5 * e_eff_elem / (1.0 + cfg.poisson_ratio);
                        const double kappa_s = e_eff_elem / (3.0 * (1.0 - 2.0 * cfg.poisson_ratio));
                        const double p_tr = (sig_tr[0] + sig_tr[1] + sig_tr[2]) / 3.0;
                        const double s_tr[6]{
                            sig_tr[0] - p_tr, sig_tr[1] - p_tr, sig_tr[2] - p_tr,
                            sig_tr[3], sig_tr[4], sig_tr[5]};
                        const double s_norm2 = s_tr[0]*s_tr[0] + s_tr[1]*s_tr[1] + s_tr[2]*s_tr[2] +
                                               2.0 * (s_tr[3]*s_tr[3] + s_tr[4]*s_tr[4] + s_tr[5]*s_tr[5]);
                        const double s_norm = std::sqrt(s_norm2);
                        const double q_tr = std::sqrt(1.5) * s_norm;

                        const double sig_y0 = std::max(0.0, cfg.yield_strength_mpa) * 1e6;
                        const double h_pa = std::max(0.0, cfg.hardening_modulus_mpa) * 1e6;
                        const double sig_y_n = sig_y0 + h_pa * gp_eq_p_comm[gpid];
                        const double f_tr = q_tr - sig_y_n;

                        double eps_e_fin[6]{};
                        for (int i = 0; i < 6; ++i) eps_e_fin[i] = eps_e_tr[i];

                        if (sig_y0 > 0.0 && f_tr > 1e-8 * std::max(1.0, sig_y_n) && q_tr > 1e-12) {
                            const double d_ep = f_tr / (3.0 * mu_s + h_pa);
                            const double eq_p_new = gp_eq_p_comm[gpid] + d_ep;
                            const double sig_y_new = sig_y0 + h_pa * eq_p_new;
                            const double theta = std::clamp(1.0 - (3.0 * mu_s * d_ep) / q_tr, 0.0, 1.0);
                            const double n_hat[6]{
                                s_tr[0] / s_norm, s_tr[1] / s_norm, s_tr[2] / s_norm,
                                s_tr[3] / s_norm, s_tr[4] / s_norm, s_tr[5] / s_norm};

                            S[0] = p_tr + theta * s_tr[0];
                            S[1] = p_tr + theta * s_tr[1];
                            S[2] = p_tr + theta * s_tr[2];
                            S[3] = theta * s_tr[3];
                            S[4] = theta * s_tr[4];
                            S[5] = theta * s_tr[5];

                            for (int i = 0; i < 6; ++i) {
                                const double eng_scale = (i >= 3) ? 2.0 : 1.0;
                                const double dep_i = d_ep * std::sqrt(1.5) * n_hat[i] * eng_scale;
                                gp_eps_p_trial[gpid][i] = gp_eps_p_comm[gpid][i] + dep_i;
                                eps_e_fin[i] -= dep_i;
                            }
                            gp_eq_p_trial[gpid] = eq_p_new;
                            gp_diss_trial[gpid] = gp_diss_comm[gpid] + 0.5 * (sig_y_n + sig_y_new) * d_ep;
                            ++active_plastic_gps;

                            const double vm_ret = compute_von_mises_from_cauchy(S);
                            max_yield_err_mpa = std::max(max_yield_err_mpa, std::abs(vm_ret - sig_y_new) * 1e-6);

                            // Consistent elastoplastic tangent modulus C_ep
                            const double c_slope = theta - (h_pa / (3.0 * mu_s + h_pa));
                            for (int i = 0; i < 6; ++i) {
                                for (int j = 0; j < 6; ++j) {
                                    double pdev = 0.0;
                                    if (i < 3 && j < 3) pdev = (i == j ? 1.0 : 0.0) - (1.0 / 3.0);
                                    else if (i >= 3 && i == j) pdev = 0.5;
                                    const double k_vol = (i < 3 && j < 3) ? kappa_s : 0.0;
                                    dmat_ep[i][j] = k_vol + 2.0 * mu_s * (theta * pdev - c_slope * n_hat[i] * n_hat[j]);
                                }
                            }
                        } else {
                            for (int i = 0; i < 6; ++i) S[i] = sig_tr[i];
                        }

                        const double vm = compute_von_mises_from_cauchy(S);
                        elem_vm_gp_max = std::max(elem_vm_gp_max, vm * 1e-6);
                        elem_eq_p_max = std::max(elem_eq_p_max, gp_eq_p_trial[gpid]);
                        for (int i = 0; i < 6; ++i) sig_sum[i] += sample_weight * S[i];
                        sample_weight_sum += sample_weight;

                        double gp_el_en = 0.0, gp_th_en = 0.0;
                        for (int i = 0; i < 6; ++i) {
                            gp_el_en += 0.5 * S[i] * eps_e_fin[i];
                            gp_th_en += 0.5 * S[i] * (E_th[i] + gp_eps_p_trial[gpid][i]);
                        }
                        strain_energy_elem += gp_el_en * detJ;
                        thermal_energy_elem += gp_th_en * detJ;
                        plastic_diss_total += gp_diss_trial[gpid] * detJ;

                        for (int j = 0; j < 24; ++j) {
                            double sum = 0.0;
                            for (int i = 0; i < 6; ++i) sum += B_lin[i][j] * S[i];
                            fe[j] += sum * detJ;
                        }
                        double d_b[6][24]{};
                        for (int i = 0; i < 6; ++i)
                            for (int j = 0; j < 24; ++j)
                                for (int m = 0; m < 6; ++m)
                                    d_b[i][j] += dmat_ep[i][m] * B_lin[m][j];
                        for (int a = 0; a < 24; ++a) {
                            for (int b = a; b < 24; ++b) {
                                double km = 0.0;
                                for (int i = 0; i < 6; ++i) km += B_lin[i][a] * d_b[i][b];
                                ke[a][b] += km * detJ;
                            }
                        }
                    } else {
                        // Total Lagrangian Elastic / Composite CDM with exact consistent thermoelasticity
                        double F[3][3] = {{1,0,0},{0,1,0},{0,0,1}};
                        for (int a = 0; a < 8; ++a) {
                            for (int i = 0; i < 3; ++i)
                                for (int j = 0; j < 3; ++j)
                                    F[i][j] += ue[3 * a + i] * dNdx[a][j];
                        }
                        double C[3][3]{};
                        for (int i = 0; i < 3; ++i)
                            for (int j = 0; j < 3; ++j)
                                for (int k = 0; k < 3; ++k)
                                    C[i][j] += F[k][i] * F[k][j];
                        const double E_gl[6] = {
                            0.5 * (C[0][0] - 1.0), 0.5 * (C[1][1] - 1.0), 0.5 * (C[2][2] - 1.0),
                            C[0][1], C[1][2], C[0][2],
                        };
                        double E_el[6]{};
                        for (int i = 0; i < 6; ++i) {
                            E_el[i] = E_gl[i] - E_th[i];
                            eps_sum[i] += sample_weight * E_gl[i];
                        }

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

                        for (int i = 0; i < 6; ++i)
                            for (int j = 0; j < 6; ++j) S[i] += dmat[i][j] * E_el[j];

                        const double vm = compute_von_mises_from_cauchy(S);
                        elem_vm_gp_max = std::max(elem_vm_gp_max, vm * 1e-6);
                        for (int i = 0; i < 6; ++i) sig_sum[i] += sample_weight * S[i];
                        sample_weight_sum += sample_weight;

                        double gp_energy = 0.0, gp_th = 0.0;
                        for (int i = 0; i < 6; ++i) {
                            gp_energy += 0.5 * S[i] * E_el[i];
                            gp_th += 0.5 * S[i] * E_th[i];
                        }
                        strain_energy_elem += gp_energy * detJ;
                        thermal_energy_elem += gp_th * detJ;

                        for (int j = 0; j < 24; ++j) {
                            double sum = 0.0;
                            for (int i = 0; i < 6; ++i) sum += B_nl[i][j] * S[i];
                            fe[j] += sum * detJ;
                        }

                        double d_b[6][24]{};
                        for (int i = 0; i < 6; ++i)
                            for (int j = 0; j < 24; ++j)
                                for (int m = 0; m < 6; ++m)
                                    d_b[i][j] += dmat_ep[i][m] * B_nl[m][j];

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
                he.vm_gauss_mpa = elem_vm_gp_max;
                he.eq_p = elem_eq_p_max;
                if (sample_weight_sum > 0.0) {
                    for (int i = 0; i < 6; ++i) {
                        sig_sum[i] /= sample_weight_sum;
                        he.avg_stress_pa[i] = sig_sum[i];
                        he.avg_strain[i] = eps_sum[i] / sample_weight_sum;
                    }
                    he.vm_elem_avg_mpa = compute_von_mises_from_cauchy(sig_sum) * 1e-6;
                }
                for (int a = 0; a < 24; ++a)
                    for (int b = 0; b < a; ++b) ke[a][b] = ke[b][a];
                for (int a = 0; a < 24; ++a) {
                    const int gd = 3 * he.n[a / 3] + (a % 3);
                    f_int[gd] += fe[a];
                    diag_k[gd] += ke[a][a];
                    for (int b = 0; b < 24; ++b) ke_list[ei][a * 24 + b] = ke[a][b];
                }
            }
        };

        auto solve_ebe_pcg = [&](const std::vector<double> &rhs, std::vector<double> &dx_out, double &out_rel) -> bool {
            std::fill(dx_out.begin(), dx_out.end(), 0.0);
            std::vector<int> free_map(n_dof, -1), free_to_full;
            for (int d = 0; d < n_dof; ++d) {
                if (!dof_fixed[d]) {
                    free_map[d] = static_cast<int>(free_to_full.size());
                    free_to_full.push_back(d);
                }
            }
            const int n_free = static_cast<int>(free_to_full.size());
            if (n_free == 0) { out_rel = 0.0; return true; }
            std::vector<double> rhs_f(n_free, 0.0);
            double rhs2 = 0.0;
            for (int fi = 0; fi < n_free; ++fi) {
                const double rv = rhs[free_to_full[fi]];
                if (!std::isfinite(rv)) return false;
                rhs_f[fi] = rv;
                rhs2 += rv * rv;
            }
            if (rhs2 == 0.0) { out_rel = 0.0; return true; }

            std::vector<int> ff_r, ff_c;
            std::vector<double> ff_v;
            ff_r.reserve(elems.size() * 576);
            ff_c.reserve(elems.size() * 576);
            ff_v.reserve(elems.size() * 576);
            for (std::size_t ei = 0; ei < elems.size(); ++ei) {
                const auto &he = elems[ei];
                for (int a = 0; a < 24; ++a) {
                    const int rf = free_map[3 * he.n[a / 3] + (a % 3)];
                    if (rf < 0) continue;
                    for (int b = 0; b < 24; ++b) {
                        const int cf = free_map[3 * he.n[b / 3] + (b % 3)];
                        if (cf < 0) continue;
                        const double val = ke_list[ei][a * 24 + b];
                        if (val != 0.0) { ff_r.push_back(rf); ff_c.push_back(cf); ff_v.push_back(val); }
                    }
                }
            }
            CsrMatrix K_ff;
            K_ff.build_from_triplets(n_free, ff_r, ff_c, ff_v);
            std::vector<double> dx_f;
            std::string why;
            const bool ok = solve_spd_skyline_ldlt_csr(K_ff, rhs_f, dx_f, 1e-10, out_rel, why);
            if (ok && static_cast<int>(dx_f.size()) == n_free) {
                for (int fi = 0; fi < n_free; ++fi) dx_out[free_to_full[fi]] = dx_f[fi];
            }
            return ok;
        };

        // Baseline linear reference displacement for geometric_nonlinear_ratio (accounting for prescribed BCs)
        double linear_ref_disp = 0.0;
        {
            assemble_tangent_and_internal(1.0, 1.0);
            std::vector<double> rhs_lin = f_ref, u_lin(n_dof, 0.0);
            for (int d = 0; d < n_dof; ++d) if (!dof_fixed[d]) rhs_lin[d] -= f_int[d];
            for (std::size_t ei = 0; ei < elems.size(); ++ei) {
                const auto &he = elems[ei];
                for (int a = 0; a < 24; ++a) {
                    const int gd = 3 * he.n[a / 3] + (a % 3);
                    if (dof_fixed[gd]) continue;
                    for (int b = 0; b < 24; ++b) {
                        const int gdb = 3 * he.n[b / 3] + (b % 3);
                        if (dof_fixed[gdb]) rhs_lin[gd] -= ke_list[ei][a * 24 + b] * prescribed_val[gdb];
                    }
                }
            }
            double lin_rel = 0.0;
            solve_ebe_pcg(rhs_lin, u_lin, lin_rel);
            for (int d = 0; d < n_dof; ++d) if (dof_fixed[d]) u_lin[d] = prescribed_val[d];
            for (int ni = 0; ni < res.n_nodes; ++ni) {
                linear_ref_disp = std::max(linear_ref_disp,
                    std::sqrt(u_lin[3*ni]*u_lin[3*ni] + u_lin[3*ni+1]*u_lin[3*ni+1] + u_lin[3*ni+2]*u_lin[3*ni+2]));
            }
        }

        std::vector<double> du(n_dof, 0.0), u_comm = u_tot;
        double fpf_factor = kNaN, lpf_factor = kNaN;
        double f_free_norm = 0.0;
        for (int d = 0; d < n_dof; ++d) {
            if (!dof_fixed[d]) f_free_norm += f_ref[d] * f_ref[d];
        }
        f_free_norm = std::sqrt(f_free_norm);
        res.equilibrium.linear_system_symmetric = true; // Ke symmetrized explicitly by construction
        res.equilibrium.linear_solve_tol = 1e-11;

        double post_update_res_ratio = kNaN;
        double final_free_l2 = 0.0;
        double final_rhs_free_l2 = 0.0;
        bool all_steps_ok = true;
        bool pcg_ok_all = true;
        const double nr_tol = std::clamp(cfg.newton_tol, 1e-9, 1e-3);
        double max_yield_err_overall_mpa = 0.0;
        double lf_committed = 0.0;
        double th_lf_committed = 0.0;
        double e_ratio_committed = 1.0;

        for (int st = 1; st <= n_steps; ++st) {
            const double lf = step_factors[static_cast<std::size_t>(st - 1)];
            const double th_lf = cfg.ramp_thermal_with_load ? lf : 1.0;
            u_comm = u_tot;
            for (int d = 0; d < n_dof; ++d) {
                if (dof_fixed[d]) u_tot[d] = lf * prescribed_val[d];
            }
            double e_ratio = 1.0;
            if (cfg.mode == NonlinearFeaMode::ProgressiveCompositeCDM) {
                double ex_c, ey_c, gxy_c;
                compute_eff_moduli(ex_c, ey_c, gxy_c);
                e_ratio = std::clamp(std::max(ex_c, ey_c) / std::max(1e8, base_e_pa), 0.08, 1.0);
            }

            bool step_converged = false;
            const int max_nr = 25;
            double f_int_max_norm = 0.0;
            for (int nr = 0; nr < max_nr; ++nr) {
                assemble_tangent_and_internal(e_ratio, th_lf);
                double r_norm2 = 0.0, rhs_free2 = 0.0, fint_n2 = 0.0;
                for (int d = 0; d < n_dof; ++d) {
                    fint_n2 += f_int[d] * f_int[d];
                    if (dof_fixed[d]) { r_vec[d] = 0.0; continue; }
                    r_vec[d] = lf * f_ref[d] - f_int[d];
                    r_norm2 += r_vec[d] * r_vec[d];
                    rhs_free2 += (lf * f_ref[d]) * (lf * f_ref[d]);
                }
                final_free_l2 = std::sqrt(r_norm2);
                final_rhs_free_l2 = std::sqrt(rhs_free2);
                f_int_max_norm = std::max(f_int_max_norm, std::sqrt(fint_n2));
                const double bal_scale_ref = std::max(1.0, lf * norm_vec3(res.equilibrium.applied_force_total_n));
                const double scale_ref = std::max({final_rhs_free_l2, f_int_max_norm, 1.0});
                post_update_res_ratio = final_free_l2 / scale_ref;
                if (!std::isfinite(post_update_res_ratio)) {
                    res.nonfinite_detected = true;
                    break;
                }
                if (post_update_res_ratio <= nr_tol && final_free_l2 <= (1e-5 * bal_scale_ref + 1e-10) && nr > 0) {
                    step_converged = true;
                    break;
                }
                double pcg_rel = 0.0;
                const bool pcg_ok = solve_ebe_pcg(r_vec, du, pcg_rel);
                res.equilibrium.linear_relative_residual = pcg_rel;
                if (!pcg_ok) {
                    pcg_ok_all = false;
                    res.termination_reason = "LINEAR_SOLVE_FAILED";
                    break;
                }
                for (int d = 0; d < n_dof; ++d) {
                    if (!dof_fixed[d]) {
                        const double u_raw = u_tot[d] + du[d];
                        if (cfg.allow_displacement_clamp) {
                            const double cap = 0.45 * ext[1];
                            const double cl = std::clamp(u_raw, -cap, cap);
                            if (std::abs(cl - u_raw) > 1e-12) ++res.clamp_activations;
                            u_tot[d] = cl;
                        } else {
                            u_tot[d] = u_raw;
                        }
                    }
                }
                // Re-evaluate true post-update residual after the final NR iterate update
                assemble_tangent_and_internal(e_ratio, th_lf);
                double post_r2 = 0.0, post_fint2 = 0.0;
                for (int d = 0; d < n_dof; ++d) {
                    post_fint2 += f_int[d] * f_int[d];
                    if (!dof_fixed[d]) {
                        const double rr = lf * f_ref[d] - f_int[d];
                        post_r2 += rr * rr;
                    }
                }
                final_free_l2 = std::sqrt(post_r2);
                f_int_max_norm = std::max(f_int_max_norm, std::sqrt(post_fint2));
                const double scale_ref_post = std::max({final_rhs_free_l2, f_int_max_norm, 1.0});
                post_update_res_ratio = final_free_l2 / scale_ref_post;
                if (!std::isfinite(post_update_res_ratio)) {
                    res.nonfinite_detected = true;
                    break;
                }
                if (post_update_res_ratio <= nr_tol && final_free_l2 <= (1e-5 * bal_scale_ref + 1e-10) && res.clamp_activations == 0) {
                    step_converged = true;
                    break;
                }
            }

            if (res.nonfinite_detected) {
                u_tot = u_comm;
                gp_eps_p_trial = gp_eps_p_comm;
                gp_eq_p_trial = gp_eq_p_comm;
                gp_diss_trial = gp_diss_comm;
                ++res.rejected_newton_rollbacks;
                res.termination_reason = "NONFINITE_ABORT";
                res.converged = false;
                res.valid = false;
                return res;
            }
            if (!pcg_ok_all || res.clamp_activations > 0 || !step_converged) {
                // Roll back trial displacement and trial plasticity state to last converged increment
                u_tot = u_comm;
                gp_eps_p_trial = gp_eps_p_comm;
                gp_eq_p_trial = gp_eq_p_comm;
                gp_diss_trial = gp_diss_comm;
                ++res.rejected_newton_rollbacks;
                assemble_tangent_and_internal(e_ratio_committed, th_lf_committed);
                all_steps_ok = false;
                if (res.clamp_activations > 0) res.termination_reason = "DISPLACEMENT_CLAMP_TRIGGERED";
                else if (pcg_ok_all) res.termination_reason = "NEWTON_ITERATION_LIMIT";
                break;
            }

            // Commit accepted increment state (monotonicity & path history)
            gp_eps_p_comm = gp_eps_p_trial;
            gp_eq_p_comm = gp_eq_p_trial;
            gp_diss_comm = gp_diss_trial;
            u_comm = u_tot;
            lf_committed = lf;
            th_lf_committed = th_lf;
            e_ratio_committed = e_ratio;
            max_yield_err_overall_mpa = std::max(max_yield_err_overall_mpa, max_yield_err_mpa);

            if (cfg.mode == NonlinearFeaMode::ProgressiveCompositeCDM) {
                double peak_elem_vm_pa = 0.0;
                for (const auto &he : elems) peak_elem_vm_pa = std::max(peak_elem_vm_pa, he.vm_gauss_mpa * 1e6);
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
                    const double h_m = hashin_matrix_index(s2, t12, mat);
                    const double h_max = std::max(h_f, h_m);
                    // Only the accepted increment has a solved state. A
                    // square-root extrapolation assumes quadratic indices
                    // and a proportional stress path through that state.
                    if (h_max >= 1.0 && !std::isfinite(fpf_factor)) fpf_factor = lf;
                    if (h_f >= 1.0) { ply_df[p] = std::min(0.92, ply_df[p] + 0.55); ++failed_fiber_plies; }
                    if (h_m >= 1.0) { ply_dm[p] = std::min(0.90, ply_dm[p] + 0.45); }
                }
                if (failed_fiber_plies * 2 >= n_plies && !std::isfinite(lpf_factor)) lpf_factor = lf;
            }
            res.load_steps_completed = st;
        }

        // Populate exact post-solve equilibrium, reactions, energy, and separation of stress levels
        res.linear_solve_converged = pcg_ok_all;
        res.equilibrium.linear_solve_converged = pcg_ok_all;
        res.newton_final_residual = post_update_res_ratio;
        res.final_post_update_res_ratio = post_update_res_ratio;
        res.equilibrium.free_dof_residual_l2 = final_free_l2;
        res.equilibrium.free_dof_rhs_l2 = final_rhs_free_l2;
        res.equilibrium.free_dof_rel_residual = post_update_res_ratio;

        // Recover full support reaction forces & moments from final internal vs applied force
        std::array<double, 3> r_tot_F{0.0, 0.0, 0.0}, r_tot_M{0.0, 0.0, 0.0};
        const double lf_final = lf_committed;
        double u_dot_fext = 0.0;
        for (int ni = 0; ni < res.n_nodes; ++ni) {
            std::array<double, 3> r_node{0.0, 0.0, 0.0};
            for (int c = 0; c < 3; ++c) {
                const int gd = 3 * ni + c;
                const double fa = lf_final * f_ref[gd];
                if (dof_fixed[gd]) {
                    r_node[c] = f_int[gd] - fa; // Reaction exerted by support = f_int - f_ext at constrained DOF
                    u_dot_fext += u_tot[gd] * f_int[gd];
                } else {
                    u_dot_fext += u_tot[gd] * fa;
                }
            }
            const std::array<double, 3> r_arm{
                nodes_xyz[ni][0] - cfg.moment_ref_m[0],
                nodes_xyz[ni][1] - cfg.moment_ref_m[1],
                nodes_xyz[ni][2] - cfg.moment_ref_m[2],
            };
            const auto mn = cross_vec3(r_arm, r_node);
            for (int c = 0; c < 3; ++c) {
                r_tot_F[c] += r_node[c];
                r_tot_M[c] += mn[c];
            }
        }
        res.equilibrium.reaction_force_total_n = r_tot_F;
        res.equilibrium.reaction_moment_total_nm = r_tot_M;
        const double f_bal_err = norm_vec3({
            r_tot_F[0] + lf_final * res.equilibrium.applied_force_total_n[0],
            r_tot_F[1] + lf_final * res.equilibrium.applied_force_total_n[1],
            r_tot_F[2] + lf_final * res.equilibrium.applied_force_total_n[2],
        });
        const double m_bal_err = norm_vec3({
            r_tot_M[0] + lf_final * res.equilibrium.applied_moment_total_nm[0],
            r_tot_M[1] + lf_final * res.equilibrium.applied_moment_total_nm[1],
            r_tot_M[2] + lf_final * res.equilibrium.applied_moment_total_nm[2],
        });
        res.equilibrium.force_balance_discrepancy_n = f_bal_err;
        res.equilibrium.moment_balance_discrepancy_nm = m_bal_err;

        // Global energy balance accounting for thermal work & plastic dissipation
        double u_dot_fint = 0.0;
        for (int d = 0; d < n_dof; ++d) u_dot_fint += u_tot[d] * f_int[d];
        res.equilibrium.strain_energy_element_j = strain_energy_elem;
        res.recoverable_elastic_energy_j = strain_energy_elem;
        res.thermal_strain_energy_j = thermal_energy_elem;
        res.plastic_dissipation_j = plastic_diss_total;
        res.max_yield_consistency_err_mpa = max_yield_err_overall_mpa;
        res.plastic_gauss_points_active = active_plastic_gps;
        res.equilibrium.strain_energy_global_j = 0.5 * u_dot_fint;
        res.equilibrium.external_work_j = 0.5 * u_dot_fext;
        res.equilibrium.energy_assembly_discrepancy_j = std::abs((strain_energy_elem + thermal_energy_elem) - 0.5 * u_dot_fint);
        res.equilibrium.energy_equilibrium_discrepancy_j = std::abs((strain_energy_elem + thermal_energy_elem) - 0.5 * u_dot_fext);
        const double e_scale = std::max({1e-12, std::abs(strain_energy_elem), std::abs(0.5 * u_dot_fext)});
        res.equilibrium.energy_conservation_verified =
            (cfg.mode == NonlinearFeaMode::TotalLagrangianElastic) && all_steps_ok &&
            (res.equilibrium.energy_equilibrium_discrepancy_j <= 1e-4 * e_scale + 1e-12);

        const double f_scale = std::max(1.0, lf_final * norm_vec3(res.equilibrium.applied_force_total_n));
        res.equilibrium.equilibrium_verified =
            all_steps_ok && pcg_ok_all && (res.clamp_activations == 0) &&
            std::isfinite(post_update_res_ratio) && (post_update_res_ratio <= nr_tol) &&
            (f_bal_err <= 1e-4 * f_scale + 1e-10);

        res.converged = res.equilibrium.equilibrium_verified;
        if (res.converged) {
            res.termination_reason = "CONVERGED";
        } else if (res.termination_reason == "NOT_RUN") {
            res.termination_reason = "EQUILIBRIUM_RESIDUAL_TOLERANCE_NOT_MET";
        }

        if (std::isfinite(fpf_factor)) {
            res.fpf_observed = true;
            res.fpf_load_factor = fpf_factor;
            res.fpf_status = "FIRST_PLY_FAILURE_OBSERVED";
        } else {
            res.fpf_observed = false;
            res.fpf_load_factor = kNaN;
            res.fpf_status = (cfg.mode == NonlinearFeaMode::ProgressiveCompositeCDM)
                                 ? "FIRST_PLY_FAILURE_NOT_OBSERVED_WITHIN_TESTED_RANGE"
                                 : "NOT_APPLICABLE_ISOTROPIC_MODEL";
        }
        if (std::isfinite(lpf_factor)) {
            res.lpf_observed = true;
            res.lpf_ultimate_factor = lpf_factor;
            res.lpf_status = "LAST_PLY_FAILURE_OBSERVED";
        } else {
            res.lpf_observed = false;
            res.lpf_ultimate_factor = kNaN;
            res.lpf_status = (cfg.mode == NonlinearFeaMode::ProgressiveCompositeCDM)
                                 ? "LAST_PLY_FAILURE_NOT_OBSERVED_WITHIN_TESTED_RANGE"
                                 : "NOT_APPLICABLE_ISOTROPIC_MODEL";
        }

        res.nodal_disp_m = u_tot;
        double mx_u = 0.0;
        for (int ni = 0; ni < res.n_nodes; ++ni) {
            mx_u = std::max(mx_u, std::sqrt(u_tot[3*ni]*u_tot[3*ni] + u_tot[3*ni+1]*u_tot[3*ni+1] + u_tot[3*ni+2]*u_tot[3*ni+2]));
        }
        res.max_disp_mm = mx_u * 1000.0;
        res.geometric_nonlinear_ratio = (linear_ref_disp > 1e-10) ? (mx_u / linear_ref_disp) : 1.0;
    }

    // 6. Peak Stress, Interlaminar Applicability, Yield FoS, Ply Report & Surface Contours
    double peak_ep = 0.0;
    res.elem_von_mises_mpa.reserve(elems.size());
    res.elem_stress_avg_pa.reserve(elems.size());
    res.elem_strain_avg.reserve(elems.size());
    res.elem_eq_plastic_strain.reserve(elems.size());
    for (auto &he : elems) {
        peak_vm_gauss = std::max(peak_vm_gauss, he.vm_gauss_mpa);
        peak_vm_elem_avg = std::max(peak_vm_elem_avg, he.vm_elem_avg_mpa);
        peak_ep = std::max(peak_ep, he.eq_p);
        res.elem_von_mises_mpa.push_back(he.vm_elem_avg_mpa);
        res.elem_stress_avg_pa.push_back(he.avg_stress_pa);
        res.elem_strain_avg.push_back(he.avg_strain);
        res.elem_eq_plastic_strain.push_back(he.eq_p);
    }
    res.peak_von_mises_mpa = peak_vm_gauss;
    res.peak_eq_plastic_strain = peak_ep;
    res.equilibrium.peak_vm_gauss_mpa = peak_vm_gauss;
    res.equilibrium.peak_vm_elem_avg_mpa = peak_vm_elem_avg;

    // Nodal extrapolated contour (explicitly separated from raw Gauss/element peak!)
    std::vector<double> node_vm_acc(res.n_nodes, 0.0);
    std::vector<int> node_vm_cnt(res.n_nodes, 0);
    for (const auto &he : elems) {
        for (int a = 0; a < 8; ++a) {
            node_vm_acc[he.n[a]] += he.vm_elem_avg_mpa;
            ++node_vm_cnt[he.n[a]];
        }
    }
    double peak_nodal_vm = 0.0;
    for (int ni = 0; ni < res.n_nodes; ++ni) {
        if (node_vm_cnt[ni] > 0) peak_nodal_vm = std::max(peak_nodal_vm, node_vm_acc[ni] / node_vm_cnt[ni]);
    }
    res.equilibrium.peak_vm_nodal_extrap_mpa = peak_nodal_vm;

    // Never invent ILSS = 0.14 * vm: 2D CLT plane-stress plies do not resolve 3D transverse interlaminar shear
    res.interlaminar_shear_available = false;
    res.peak_interlaminar_tau_mpa = kNaN;
    res.interlaminar_shear_status = (cfg.mode == NonlinearFeaMode::ProgressiveCompositeCDM)
                                        ? "UNAVAILABLE_3D_TRANSVERSE_ILSS_NOT_MODELED_BY_2D_CLT"
                                        : "NOT_APPLICABLE";

    // Constitutive applicability & Safety factor semantics (Phase 6 + F4 temperature guard)
    if (cfg.mode == NonlinearFeaMode::TotalLagrangianElastic) {
        const double max_strain_est = (peak_vm_gauss * 1e6) / std::max(1.0, base_e_pa);
        res.model_within_applicability = res.converged && (max_strain_est <= 0.05) && !material_temp_out_of_range;
        if (material_temp_out_of_range) {
            res.constitutive_applicability_status = material_temp_err;
        } else if (max_strain_est > 0.05) {
            res.constitutive_applicability_status = "SMALL_STRAIN_ELASTIC_REGIME_EXCEEDED";
            res.warnings.push_back("Estimated elastic strain exceeds 5% small-strain limit.");
        }
    } else if (cfg.mode == NonlinearFeaMode::J2ElastoPlastic) {
        const double max_el_strain = (peak_vm_gauss * 1e6) / std::max(1.0, base_e_pa);
        const bool within_j2 = res.converged && (peak_ep <= 0.05) && (max_el_strain <= 0.05) && !material_temp_out_of_range;
        res.model_within_applicability = within_j2;
        res.constitutive_applicability_status = material_temp_out_of_range
                                                    ? material_temp_err
                                                    : (within_j2 ? "SMALL_STRAIN_J2_WITHIN_APPLICABILITY"
                                                                 : "SMALL_STRAIN_J2_REGIME_EXCEEDED_OR_UNCONVERGED");
    } else {
        res.model_within_applicability = false;
        if (material_temp_out_of_range) res.constitutive_applicability_status = material_temp_err;
    }

    if (cut_cells || !integrated_mass.empty()) {
        res.model_within_applicability = false;
        res.structural_fos_available = false;
        res.structural_fos = kNaN;
        res.structural_fos_status = integrated_component_mass
            ? "UNAVAILABLE_INCOMPLETE_ASSEMBLY_LOADS" : "UNQUALIFIED_CUT_CELL_STIFFNESS";
    } else if (!res.converged || res.clamp_activations > 0) {
        res.structural_fos_available = false;
        res.structural_fos = kNaN;
        res.structural_fos_status = "UNAVAILABLE_UNCONVERGED_OR_CLAMPED";
    } else if (cfg.mode == NonlinearFeaMode::ProgressiveCompositeCDM) {
        res.structural_fos_available = false;
        res.structural_fos = kNaN;
        res.structural_fos_status = "NOT_APPLICABLE_COMPOSITE_USE_PLY_FAILURE_CRITERIA";
    } else if (cfg.mode == NonlinearFeaMode::J2ElastoPlastic) {
        res.structural_fos_available = false;
        res.structural_fos = kNaN;
        res.structural_fos_status = (peak_ep > 1e-12) ? "PLASTIC_YIELDING_OCCURRED_USE_LIMIT_LOAD"
                                                      : "ELASTIC_WITHIN_J2_YIELD_SURFACE";
    } else if (cfg.mode != NonlinearFeaMode::TotalLagrangianElastic) {
        res.structural_fos_available = false;
        res.structural_fos = kNaN;
        res.structural_fos_status = "UNQUALIFIED_NONLINEAR_MODEL";
    } else if (cfg.yield_strength_mpa <= 0.0 || !std::isfinite(cfg.yield_strength_mpa)) {
        res.structural_fos_available = false;
        res.structural_fos = kNaN;
        res.structural_fos_status = "UNAVAILABLE_MISSING_YIELD_STRENGTH";
    } else if (peak_vm_gauss <= 1e-12) {
        res.structural_fos_available = false;
        res.structural_fos = kNaN;
        res.structural_fos_status = "UNBOUNDED_ZERO_EQUIVALENT_STRESS";
    } else if (!res.equilibrium.mass_consistency_verified) {
        res.structural_fos_available = false;
        res.structural_fos = kNaN;
        res.structural_fos_status = "UNAVAILABLE_UNVERIFIED_MESH_MASS";
    } else {
        res.structural_fos_available = true;
        res.structural_fos = cfg.yield_strength_mpa / peak_vm_gauss;
        res.structural_fos_status = "DUCTILE_VON_MISES_YIELD_RATIO_ONLY";
    }

    // Ply Hashin / Tsai-Wu global screening evaluation using actual homogenized worst-element strain (never fabricating spatial Z-ramps or local damage fields)
    int worst_elem_idx = 0;
    double worst_elem_vm = -1.0;
    for (int ei = 0; ei < res.n_elements; ++ei) {
        if (elems[ei].vm_gauss_mpa > worst_elem_vm) {
            worst_elem_vm = elems[ei].vm_gauss_mpa;
            worst_elem_idx = ei;
        }
    }
    const auto &worst_eps = (worst_elem_idx < static_cast<int>(elems.size()))
                                ? elems[worst_elem_idx].avg_strain
                                : std::array<double, 6>{0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    res.ply_strain_source =
        "WORST_ELEMENT_HOMOGENIZED_INPLANE_STRAIN_NOT_LOCAL_CLT_PLY_STATE";
    res.ply_local_stress_verified = false;
    res.f12_assumed_hoffman = true;
    for (int p = 0; p < n_plies; ++p) {
        const PlyMat mat = lookup_ply(plies[p].material);
        double qb[3][3];
        eval_qbar(mat, plies[p].angle_deg, ply_df[p], ply_dm[p], qb);
        const double th = plies[p].angle_deg * kPi / 180.0;
        const double c = std::cos(th), s = std::sin(th);
        // Consume computed 3D homogenized in-plane element strains {exx, eyy, gxy} uniformly without synthetic ply gradient ramps.
        const double exx = worst_eps[0];
        const double eyy = worst_eps[1];
        const double gxy = worst_eps[3];
        const double sxx = qb[0][0] * exx + qb[0][1] * eyy + qb[0][2] * gxy;
        const double syy = qb[1][0] * exx + qb[1][1] * eyy + qb[1][2] * gxy;
        const double txy = qb[2][0] * exx + qb[2][1] * eyy + qb[2][2] * gxy;
        const double s1 = c*c*sxx + s*s*syy + 2*c*s*txy;
        const double s2 = s*s*sxx + c*c*syy - 2*c*s*txy;
        const double t12 = -c*s*sxx + c*s*syy + (c*c - s*s)*txy;

        const double f1 = (1.0 / mat.Xt) - (1.0 / mat.Xc);
        const double f2 = (1.0 / mat.Yt) - (1.0 / mat.Yc);
        const double f11 = 1.0 / (mat.Xt * mat.Xc);
        const double f22 = 1.0 / (mat.Yt * mat.Yc);
        const double f66 = 1.0 / (mat.S12 * mat.S12);
        const double f12 = -0.5 * std::sqrt(f11 * f22); // Assumed Hoffman-style interaction term (UNVERIFIED_ESTIMATE)
        const double tw = std::max(0.0, f1*s1 + f2*s2 + f11*s1*s1 + f22*s2*s2 + f66*t12*t12 + 2.0*f12*s1*s2);

        const double hf = (s1 >= 0.0) ? ((s1/mat.Xt)*(s1/mat.Xt) + (t12/mat.S12)*(t12/mat.S12)) : ((std::abs(s1)/mat.Xc)*(std::abs(s1)/mat.Xc));
        const double hm = hashin_matrix_index(s2, t12, mat);
        const double hmax = std::max(hf, hm);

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

    res.tri_vm_mpa.resize(n_tris, 0.0f);
    res.tri_plastic_strain.resize(n_tris, 0.0f);
    res.tri_damage_fi.clear(); // Never fabricate local spatial damage by repeating a clamped scalar across triangles
    double worst_ply_hfi = 0.0;
    for (const auto &pr : res.ply_report) worst_ply_hfi = std::max(worst_ply_hfi, pr.hashin_fi);
    res.global_worst_ply_hashin_fi = worst_ply_hfi;
    res.spatial_damage_field_available = false;
    res.damage_field_status = (cfg.mode == NonlinearFeaMode::ProgressiveCompositeCDM)
                                  ? "GLOBAL_WORST_PLY_INDEX_ONLY_SPATIAL_DAMAGE_UNAVAILABLE"
                                  : "NOT_APPLICABLE_NO_PROGRESSIVE_DAMAGE_FIELD";
    for (std::size_t t = 0; t < n_tris; ++t) {
        int best_e = 0;
        double best_d2 = std::numeric_limits<double>::max();
        for (int ei = 0; ei < res.n_elements; ++ei) {
            const double ddx = tri_ctrs[t][0] - elems[ei].center[0];
            const double ddy = tri_ctrs[t][1] - elems[ei].center[1];
            const double ddz = tri_ctrs[t][2] - elems[ei].center[2];
            const double d2 = ddx * ddx + ddy * ddy + ddz * ddz;
            if (d2 < best_d2) { best_d2 = d2; best_e = ei; }
        }
        res.tri_vm_mpa[t] = static_cast<float>(elems[best_e].vm_gauss_mpa);
        res.tri_plastic_strain[t] = static_cast<float>(elems[best_e].eq_p);
    }

    res.valid = !res.nonfinite_detected && (res.inverted_elements == 0) &&
                res.converged && (res.clamp_activations == 0) &&
                std::isfinite(res.max_disp_mm) && std::isfinite(res.peak_von_mises_mpa);
    res.authoritative_result_accepted =
        res.valid && res.equilibrium.equilibrium_verified && res.equilibrium.mass_consistency_verified &&
        res.model_within_applicability && !res.exploratory_unqualified_cfd_load &&
        active_source != StructuralLoadSource::IntegratedForceElliptical &&
        !res.used_synthetic_teaching_load && !res.fabricated_pressure_detected;
    if (res.structural_fos_available && !res.authoritative_result_accepted) {
        res.structural_fos_available = false;
        res.structural_fos = kNaN;
        res.structural_fos_status = "UNAVAILABLE_UNQUALIFIED_STRUCTURAL_RESULT";
    }
    return res;
}

} // namespace

NonlinearFeaResult solve_nonlinear_fea_and_composites(
    const std::vector<std::array<float, 3>> &verts,
    const std::vector<std::uint32_t> &indices,
    const NonlinearFeaConfig &cfg) {
    return solve_nonlinear_fea_impl(verts, indices, cfg, false);
}

} // namespace lab
