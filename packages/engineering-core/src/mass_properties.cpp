#include "lab/mass_properties.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>

namespace lab {

MassProperties combine_mass_points(std::span<const MassPoint> parts) {
    if (parts.empty()) {
        throw std::invalid_argument("At least one part is required");
    }
    const Vector3 origin = parts.front().position_m;
    Vector3 moment = {0.0, 0.0, 0.0};
    double total_mass = 0.0;
    for (const auto &part : parts) {
        if (!std::isfinite(part.mass_kg) || part.mass_kg <= 0.0) {
            throw std::invalid_argument("Part masses must be finite and positive");
        }
        total_mass += part.mass_kg;
        for (std::size_t axis = 0; axis < 3; ++axis) {
            if (!std::isfinite(part.position_m[axis])) {
                throw std::invalid_argument("Part coordinates must be finite");
            }
            moment[axis] += part.mass_kg * (part.position_m[axis] - origin[axis]);
        }
    }
    if (!std::isfinite(total_mass)) {
        throw std::overflow_error("Combined mass exceeds the numerical range");
    }
    Vector3 center;
    for (std::size_t axis = 0; axis < 3; ++axis) {
        center[axis] = origin[axis] + moment[axis] / total_mass;
        if (!std::isfinite(center[axis])) {
            throw std::overflow_error("Mass moment exceeds the numerical range");
        }
    }
    return {total_mass, center};
}

Vector3 transform_point_wxyz(const Vector3 &translation_m, const QuaternionWxyz &q_wxyz, const Vector3 &local_m) {
    for (std::size_t i = 0; i < 3; ++i) {
        if (!std::isfinite(translation_m[i]) || !std::isfinite(local_m[i])) {
            throw std::invalid_argument("Datum coordinates must be finite");
        }
    }
    double norm2 = 0.0;
    for (double c : q_wxyz) {
        if (!std::isfinite(c)) {
            throw std::invalid_argument("Quaternion components must be finite");
        }
        norm2 += c * c;
    }
    if (std::abs(norm2 - 1.0) > 1e-8) {
        throw std::invalid_argument("Datum orientation must be a unit quaternion");
    }
    const double w = q_wxyz[0];
    const double x = q_wxyz[1];
    const double y = q_wxyz[2];
    const double z = q_wxyz[3];
    const double vx = local_m[0];
    const double vy = local_m[1];
    const double vz = local_m[2];

    const double tx = 2.0 * (y * vz - z * vy);
    const double ty = 2.0 * (z * vx - x * vz);
    const double tz = 2.0 * (x * vy - y * vx);

    return {
        translation_m[0] + vx + w * tx + (y * tz - z * ty),
        translation_m[1] + vy + w * ty + (z * tx - x * tz),
        translation_m[2] + vz + w * tz + (x * ty - y * tx),
    };
}

ClearanceResult evaluate_rotor_pair_clearance(std::span<const RotorDisk> rotors, double minimum_required_m) {
    if (!std::isfinite(minimum_required_m) || minimum_required_m < 0.0) {
        throw std::invalid_argument("Minimum clearance must be finite and non-negative");
    }
    if (rotors.size() < 2) {
        throw std::invalid_argument("At least two rotors are required for pairwise clearance");
    }
    for (const auto &r : rotors) {
        if (!std::isfinite(r.radius_m) || r.radius_m <= 0.0) {
            throw std::invalid_argument("Rotor radii must be finite and positive");
        }
        for (double c : r.position_m) {
            if (!std::isfinite(c)) {
                throw std::invalid_argument("Rotor positions must be finite");
            }
        }
    }
    double min_gap = std::numeric_limits<double>::infinity();
    for (std::size_t i = 0; i < rotors.size(); ++i) {
        for (std::size_t j = i + 1; j < rotors.size(); ++j) {
            const double dx = rotors[i].position_m[0] - rotors[j].position_m[0];
            const double dy = rotors[i].position_m[1] - rotors[j].position_m[1];
            const double dz = rotors[i].position_m[2] - rotors[j].position_m[2];
            const double dist = std::sqrt(dx * dx + dy * dy + dz * dz);
            const double gap = dist - (rotors[i].radius_m + rotors[j].radius_m);
            if (gap < min_gap) {
                min_gap = gap;
            }
        }
    }
    return {min_gap >= minimum_required_m, min_gap};
}

namespace {

Vector3 symmetric_eigenvalues_jacobi_3x3(const Matrix3 &A_in) {
    Matrix3 A = A_in;
    for (int iter = 0; iter < 40; ++iter) {
        int p = 0, q = 1;
        double best = std::abs(A[0][1]);
        if (std::abs(A[0][2]) > best) { p = 0; q = 2; best = std::abs(A[0][2]); }
        if (std::abs(A[1][2]) > best) { p = 1; q = 2; best = std::abs(A[1][2]); }
        if (best <= 1e-15) break;
        const double app = A[p][p];
        const double aqq = A[q][q];
        const double apq = A[p][q];
        const double tau = (aqq - app) / (2.0 * apq);
        const double t = (tau >= 0.0) ? (1.0 / (tau + std::sqrt(1.0 + tau * tau)))
                                      : (-1.0 / (-tau + std::sqrt(1.0 + tau * tau)));
        const double c = 1.0 / std::sqrt(1.0 + t * t);
        const double s = t * c;
        A[p][p] = app - t * apq;
        A[q][q] = aqq + t * apq;
        A[p][q] = 0.0;
        A[q][p] = 0.0;
        for (int r = 0; r < 3; ++r) {
            if (r == p || r == q) continue;
            const double arp = A[r][p];
            const double arq = A[r][q];
            A[r][p] = A[p][r] = c * arp - s * arq;
            A[r][q] = A[q][r] = s * arp + c * arq;
        }
    }
    Vector3 ev{A[0][0], A[1][1], A[2][2]};
    std::sort(ev.begin(), ev.end());
    return ev;
}

bool is_finite_v3(const Vector3 &v) {
    return std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2]);
}

bool is_finite_inertia(const InertiaTensor3 &t) {
    return std::isfinite(t.xx) && std::isfinite(t.yy) && std::isfinite(t.zz) &&
           std::isfinite(t.xy) && std::isfinite(t.xz) && std::isfinite(t.yz);
}

InertiaTensor3 shift_inertia_parallel_axis(const InertiaTensor3 &I_cog, double mass_kg, const Vector3 &d_m) {
    const double d2 = d_m[0] * d_m[0] + d_m[1] * d_m[1] + d_m[2] * d_m[2];
    InertiaTensor3 out = I_cog;
    out.xx += mass_kg * (d2 - d_m[0] * d_m[0]);
    out.yy += mass_kg * (d2 - d_m[1] * d_m[1]);
    out.zz += mass_kg * (d2 - d_m[2] * d_m[2]);
    out.xy += mass_kg * (-d_m[0] * d_m[1]);
    out.xz += mass_kg * (-d_m[0] * d_m[2]);
    out.yz += mass_kg * (-d_m[1] * d_m[2]);
    return out;
}

} // namespace

Matrix3 InertiaTensor3::to_matrix() const {
    return {{{xx, xy, xz}, {xy, yy, yz}, {xz, yz, zz}}};
}

InertiaTensor3 InertiaTensor3::from_matrix(const Matrix3 &m, double symmetry_tol) {
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            if (!std::isfinite(m[i][j])) {
                throw std::invalid_argument("Non-finite entry in inertia matrix");
            }
        }
    }
    if (std::abs(m[0][1] - m[1][0]) > symmetry_tol ||
        std::abs(m[0][2] - m[2][0]) > symmetry_tol ||
        std::abs(m[1][2] - m[2][1]) > symmetry_tol) {
        throw std::invalid_argument("Inertia matrix is not symmetric");
    }
    return InertiaTensor3{
        m[0][0], m[1][1], m[2][2],
        0.5 * (m[0][1] + m[1][0]),
        0.5 * (m[0][2] + m[2][0]),
        0.5 * (m[1][2] + m[2][1]),
    };
}

Matrix3 quaternion_wxyz_to_rotation_matrix(const QuaternionWxyz &q_wxyz, double unit_tol) {
    for (double qi : q_wxyz) {
        if (!std::isfinite(qi)) {
            throw std::invalid_argument("Quaternion contains non-finite component");
        }
    }
    const double norm = std::sqrt(q_wxyz[0] * q_wxyz[0] + q_wxyz[1] * q_wxyz[1] +
                                  q_wxyz[2] * q_wxyz[2] + q_wxyz[3] * q_wxyz[3]);
    if (norm <= 1e-12) {
        throw std::invalid_argument("Zero-norm quaternion is invalid");
    }
    if (std::abs(norm - 1.0) > unit_tol) {
        throw std::invalid_argument("Quaternion magnitude deviates from unity");
    }
    const double w = q_wxyz[0] / norm;
    const double x = q_wxyz[1] / norm;
    const double y = q_wxyz[2] / norm;
    const double z = q_wxyz[3] / norm;
    return {{
        {1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y)},
        {2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x)},
        {2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y)},
    }};
}

InertiaTensor3 rotate_inertia_tensor_wxyz(const InertiaTensor3 &I_local_cog, const QuaternionWxyz &q_wxyz) {
    if (!is_finite_inertia(I_local_cog)) {
        throw std::invalid_argument("Non-finite inertia tensor cannot be rotated");
    }
    const Matrix3 R = quaternion_wxyz_to_rotation_matrix(q_wxyz);
    const Matrix3 I_loc = I_local_cog.to_matrix();
    Matrix3 RI{};
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            RI[i][j] = R[i][0] * I_loc[0][j] + R[i][1] * I_loc[1][j] + R[i][2] * I_loc[2][j];
        }
    }
    Matrix3 out{};
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            out[i][j] = RI[i][0] * R[j][0] + RI[i][1] * R[j][1] + RI[i][2] * R[j][2];
        }
    }
    return InertiaTensor3::from_matrix(out, 1e-6);
}

bool validate_inertia_tensor_about_cog(const InertiaTensor3 &tensor, Vector3 *out_principal,
                                       std::string *out_reason) {
    if (!is_finite_inertia(tensor)) {
        if (out_reason) *out_reason = "Inertia tensor contains non-finite entries";
        return false;
    }
    const Vector3 ev = symmetric_eigenvalues_jacobi_3x3(tensor.to_matrix());
    if (out_principal) *out_principal = ev;
    const double max_abs = std::max({1.0, std::abs(ev[0]), std::abs(ev[1]), std::abs(ev[2])});
    if (ev[0] < -1e-12 * max_abs) {
        if (out_reason) *out_reason = "Inertia tensor has negative principal moment";
        return false;
    }
    if (ev[0] + ev[1] < ev[2] - 1e-9 * std::max(ev[2], 1.0)) {
        if (out_reason) *out_reason = "Inertia tensor violates principal moment triangle inequality (I1+I2 < I3)";
        return false;
    }
    return true;
}

AssemblyMassProperties combine_mass_objects(std::span<const MassObjectInput> objects, bool allow_zero_total_mass) {
    AssemblyMassProperties out;
    if (objects.empty()) {
        out.valid = false;
        out.error = "At least one mass object is required";
        return out;
    }
    struct ResolvedObj {
        double m = 0.0;
        Vector3 cog_w{0.0, 0.0, 0.0};
        InertiaTensor3 I_cog_w{};
    };
    std::vector<ResolvedObj> active;
    active.reserve(objects.size());

    for (const auto &obj : objects) {
        if (obj.suppressed) {
            ++out.suppressed_instance_count;
            continue;
        }
        ++out.included_instance_count;
        if (!obj.mass_known) {
            out.all_masses_known = false;
            out.valid = false;
            out.error = "Mass unknown for object '" + obj.id + "' (cannot substitute zero)";
            return out;
        }
        if (!std::isfinite(obj.mass_kg) || obj.mass_kg < 0.0) {
            out.valid = false;
            out.error = "Mass must be finite and >= 0 for object '" + obj.id + "'";
            return out;
        }
        if (!is_finite_v3(obj.position_m) || !is_finite_v3(obj.cog_local_m)) {
            out.valid = false;
            out.error = "Non-finite position or local CoG for object '" + obj.id + "'";
            return out;
        }
        if (!obj.inertia_known) {
            out.all_inertias_known = false;
        } else {
            std::string reason;
            if (!validate_inertia_tensor_about_cog(obj.inertia_about_own_cog, nullptr, &reason)) {
                out.valid = false;
                out.error = "Object '" + obj.id + "': " + reason;
                return out;
            }
        }
        Vector3 cog_world;
        InertiaTensor3 I_rot{};
        try {
            cog_world = transform_point_wxyz(obj.position_m, obj.orientation_wxyz, obj.cog_local_m);
            if (obj.inertia_known) {
                I_rot = rotate_inertia_tensor_wxyz(obj.inertia_about_own_cog, obj.orientation_wxyz);
            }
        } catch (const std::exception &ex) {
            out.valid = false;
            out.error = "Object '" + obj.id + "': " + ex.what();
            return out;
        }
        out.mass_kg += obj.mass_kg;
        active.push_back({obj.mass_kg, cog_world, I_rot});
    }

    if (active.empty()) {
        out.valid = false;
        out.error = "All assembly objects are suppressed";
        return out;
    }
    if (out.mass_kg <= 0.0) {
        if (!allow_zero_total_mass) {
            out.valid = false;
            out.error = "Assembly has zero total mass";
            return out;
        }
        out.center_of_mass_m = active.front().cog_w;
        out.inertia_about_cog = {};
        out.inertia_about_origin = {};
        out.principal_moments_kg_m2 = {0.0, 0.0, 0.0};
        return out;
    }

    const Vector3 shift_origin = active.front().cog_w;
    Vector3 moment_rel{0.0, 0.0, 0.0};
    for (const auto &a : active) {
        moment_rel[0] += a.m * (a.cog_w[0] - shift_origin[0]);
        moment_rel[1] += a.m * (a.cog_w[1] - shift_origin[1]);
        moment_rel[2] += a.m * (a.cog_w[2] - shift_origin[2]);
    }
    out.center_of_mass_m = {
        shift_origin[0] + moment_rel[0] / out.mass_kg,
        shift_origin[1] + moment_rel[1] / out.mass_kg,
        shift_origin[2] + moment_rel[2] / out.mass_kg,
    };

    for (const auto &a : active) {
        const Vector3 d{
            a.cog_w[0] - out.center_of_mass_m[0],
            a.cog_w[1] - out.center_of_mass_m[1],
            a.cog_w[2] - out.center_of_mass_m[2],
        };
        const InertiaTensor3 shifted = shift_inertia_parallel_axis(a.I_cog_w, a.m, d);
        out.inertia_about_cog.xx += shifted.xx;
        out.inertia_about_cog.yy += shifted.yy;
        out.inertia_about_cog.zz += shifted.zz;
        out.inertia_about_cog.xy += shifted.xy;
        out.inertia_about_cog.xz += shifted.xz;
        out.inertia_about_cog.yz += shifted.yz;
    }
    out.inertia_about_origin = shift_inertia_parallel_axis(out.inertia_about_cog, out.mass_kg, out.center_of_mass_m);

    std::string reason;
    if (!validate_inertia_tensor_about_cog(out.inertia_about_cog, &out.principal_moments_kg_m2, &reason)) {
        out.valid = false;
        out.error = reason;
    }
    return out;
}

MassObjectInput make_rectangular_solid_mass_object(const std::string &id, double dx_m, double dy_m, double dz_m,
                                                   double density_kg_m3, const Vector3 &cog_local_m,
                                                   const Vector3 &position_m, const QuaternionWxyz &orientation_wxyz) {
    if (!std::isfinite(dx_m) || !std::isfinite(dy_m) || !std::isfinite(dz_m) ||
        dx_m <= 0.0 || dy_m <= 0.0 || dz_m <= 0.0) {
        throw std::invalid_argument("Rectangular solid dimensions must be finite and > 0");
    }
    if (!std::isfinite(density_kg_m3) || density_kg_m3 <= 0.0) {
        throw std::invalid_argument("Material density must be finite and > 0");
    }
    const double vol_m3 = dx_m * dy_m * dz_m;
    const double m_kg = vol_m3 * density_kg_m3;
    MassObjectInput obj;
    obj.id = id;
    obj.mass_kg = m_kg;
    obj.mass_known = true;
    obj.cog_local_m = cog_local_m;
    obj.inertia_about_own_cog = {
        (1.0 / 12.0) * m_kg * (dy_m * dy_m + dz_m * dz_m),
        (1.0 / 12.0) * m_kg * (dx_m * dx_m + dz_m * dz_m),
        (1.0 / 12.0) * m_kg * (dx_m * dx_m + dy_m * dy_m),
        0.0, 0.0, 0.0,
    };
    obj.inertia_known = true;
    obj.position_m = position_m;
    obj.orientation_wxyz = orientation_wxyz;
    return obj;
}

} // namespace lab
