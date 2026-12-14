#include "viewport_gl.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>

namespace aerolab {
namespace {

constexpr float kPi = std::numbers::pi_v<float>;

const char *kSkyVert = R"GLSL(
#version 330 core
layout (location = 0) in vec2 aPos;
out vec2 vUv;
void main() {
    vUv = aPos * 0.5 + 0.5;
    gl_Position = vec4(aPos, 0.999, 1.0);
}
)GLSL";

const char *kSkyFrag = R"GLSL(
#version 330 core
in vec2 vUv;
out vec4 FragColor;
uniform vec3 uTopColor;
uniform vec3 uBotColor;
void main() {
    FragColor = vec4(mix(uBotColor, uTopColor, smoothstep(0.0, 1.0, vUv.y)), 1.0);
}
)GLSL";

const char *kShadowVert = R"GLSL(
#version 330 core
layout (location = 0) in vec3 aPos;
layout (location = 4) in vec4 aInstPosScale;
uniform mat4 uLightMVP;
uniform int uInstanced;
void main() {
    vec3 lpos = (uInstanced == 1) ? (aPos * aInstPosScale.w + aInstPosScale.xyz) : aPos;
    gl_Position = uLightMVP * vec4(lpos, 1.0);
}
)GLSL";

const char *kShadowFrag = R"GLSL(
#version 330 core
void main() {}
)GLSL";

const char *kMeshVert = R"GLSL(
#version 330 core
layout (location = 0) in vec3 aPos;
layout (location = 1) in vec3 aNormal;
layout (location = 2) in vec3 aColor;
layout (location = 3) in float aCp;
layout (location = 4) in vec4 aInstPosScale;
layout (location = 5) in vec3 aInstColor;
uniform mat4 uModel;
uniform mat4 uVP;
uniform mat4 uLightVP;
uniform int uShadowPass;
uniform float uShadowPlaneZ;
uniform int uCutEnabled;
uniform vec4 uCutPlane;
uniform int uInstanced;
out vec3 vWorldPos;
out vec3 vNormal;
out vec3 vColor;
out float vCp;
out float vMirrorHeight;
out float vCutDist;
out vec4 vLightPos;
void main() {
    vec3 lpos = (uInstanced == 1) ? (aPos * aInstPosScale.w + aInstPosScale.xyz) : aPos;
    float cdist = dot(lpos, uCutPlane.xyz) + uCutPlane.w;
    vCutDist = cdist;
    gl_ClipDistance[0] = (uCutEnabled == 1) ? cdist : 1.0;
    vec4 wp = uModel * vec4(lpos, 1.0);
    vec3 wn = normalize(mat3(uModel) * aNormal);
    vMirrorHeight = max(0.0, wp.z - uShadowPlaneZ);
    if (uShadowPass == 1) {
        vec3 ldir = normalize(vec3(0.32, 0.28, 1.0));
        wp.xy -= ldir.xy * (vMirrorHeight / ldir.z);
        wp.z = uShadowPlaneZ;
    } else if (uShadowPass == 2) {
        wp.z = 2.0 * uShadowPlaneZ - wp.z - 0.0015;
        wn.z = -wn.z;
    }
    vWorldPos = wp.xyz;
    vNormal = wn;
    vColor = (uInstanced == 1) ? aInstColor : aColor;
    vCp = aCp;
    vLightPos = uLightVP * wp;
    gl_Position = uVP * wp;
}
)GLSL";

const char *kMeshFrag = R"GLSL(
#version 330 core
in vec3 vWorldPos;
in vec3 vNormal;
in vec3 vColor;
in float vCp;
in float vMirrorHeight;
in float vCutDist;
in vec4 vLightPos;
uniform vec3 uEyePos;
uniform int uShowCp;
uniform int uHasSolvedStress;
uniform int uShadowPass;
uniform int uCutEnabled;
uniform int uHasShadowMap;
uniform int uHasEnvCube;
uniform sampler2D uShadowMap;
uniform samplerCube uEnvCube;
out vec4 FragColor;

vec3 cp_colormap(float cp) {
    float t = clamp((cp + 1.4) / 2.2, 0.0, 1.0);
    vec3 blue = vec3(0.08, 0.30, 0.85);
    vec3 cyan = vec3(0.10, 0.78, 0.75);
    vec3 yellow = vec3(0.95, 0.85, 0.16);
    vec3 red = vec3(0.90, 0.20, 0.15);
    if (t < 0.33) return mix(blue, cyan, t / 0.33);
    if (t < 0.66) return mix(cyan, yellow, (t - 0.33) / 0.33);
    return mix(yellow, red, (t - 0.66) / 0.34);
}

float eval_pcf_shadow(vec3 n, vec3 l1) {
    if (uHasShadowMap == 0 || uShadowPass != 0) return 1.0;
    vec3 proj = vLightPos.xyz / max(1e-4, vLightPos.w);
    proj = proj * 0.5 + 0.5;
    if (proj.z > 1.0 || proj.x < 0.0 || proj.x > 1.0 || proj.y < 0.0 || proj.y > 1.0) return 1.0;
    float bias = max(0.0025 * (1.0 - max(dot(n, l1), 0.0)), 0.0007);
    float texel = 1.0 / 1024.0;
    float lit = 0.0;
    for (int x = -1; x <= 1; ++x) {
        for (int y = -1; y <= 1; ++y) {
            float pcf_d = texture(uShadowMap, proj.xy + vec2(x, y) * texel).r;
            lit += (proj.z - bias <= pcf_d) ? 1.0 : 0.32;
        }
    }
    return lit / 9.0;
}

vec3 eval_studio_lit(vec3 base_col, vec3 n, vec3 v) {
    vec3 r = reflect(-v, n);
    float softbox_top = smoothstep(0.55, 0.86, r.z) * smoothstep(-0.3, 0.5, r.x);
    float softbox_rim = smoothstep(0.62, 0.94, dot(r, normalize(vec3(-0.65, 0.55, 0.52))));
    float horizon_band = exp(-abs(r.z) * 5.0) * 0.28;
    vec3 env_math = mix(vec3(0.52, 0.57, 0.65), vec3(0.94, 0.96, 1.0), 0.5 + 0.5 * r.z)
                  + vec3(0.95, 0.97, 1.0) * (0.85 * softbox_top + 0.55 * softbox_rim) + vec3(horizon_band);
    vec3 env_col = (uHasEnvCube == 1) ? mix(env_math, texture(uEnvCube, r).rgb * 1.35, 0.72) : env_math;

    vec3 l1 = normalize(vec3(0.50, 0.38, 0.78));
    vec3 l2 = normalize(vec3(-0.68, -0.35, 0.48));
    float shadow = eval_pcf_shadow(n, l1);
    float diff1 = max(dot(n, l1), 0.0) * shadow;
    float diff2 = max(dot(n, l2), 0.0) * 0.34;
    float hemi = 0.5 + 0.5 * n.z;
    // Cavity & crease proximity ambient occlusion near Z=0 ground & grazing silhouettes
    float ndv = max(dot(n, v), 0.0);
    float ss_ao = 0.82 + 0.18 * smoothstep(0.0, 0.45, ndv);
    vec3 h = normalize(l1 + v);
    float fresnel = 0.04 + 0.96 * pow(1.0 - ndv, 4.0);

    bool is_glass = (vColor.b > 0.22 && (vColor.r + vColor.g) < 0.32 && vColor.b > vColor.r * 1.3);
    bool is_glow = (vColor.g > 0.72 && vColor.b > 0.85 && vColor.r < 0.35);
    if (is_glow) {
        return mix(base_col, vec3(0.75, 0.96, 1.0), 0.45) + vec3(0.18, 0.45, 0.60) * (0.4 + 0.6 * fresnel);
    }
    if (is_glass) {
        float g_spec = pow(max(dot(n, h), 0.0), 140.0) * 0.95 * shadow;
        vec3 glass = base_col * (0.28 + 0.35 * diff1) + env_col * (0.42 * fresnel + 0.28 * softbox_top) + vec3(g_spec);
        return clamp(glass, 0.0, 1.0);
    }
    float metallic = smoothstep(0.18, 0.65, max(max(base_col.r, base_col.g), base_col.b)) * 0.52;
    float spec = pow(max(dot(n, h), 0.0), mix(44.0, 96.0, metallic)) * mix(0.28, 0.65, metallic) * shadow;
    vec3 lit = base_col * (0.30 * ss_ao + 0.22 * hemi + 0.55 * diff1 + diff2) * (1.0 - 0.35 * metallic)
             + env_col * mix(base_col, vec3(1.0), 0.25) * (0.26 * metallic + 0.24 * fresnel)
             + vec3(spec);
    return lit / (1.0 + 0.12 * lit);
}

void main() {
    if (uShadowPass == 1) {
        float ao = exp(-vMirrorHeight * 2.2);
        FragColor = vec4(0.10, 0.14, 0.22, 0.16 * (0.45 + 0.55 * ao));
        return;
    }
    vec3 n = normalize(vNormal);
    bool interior_face = (!gl_FrontFacing && uShadowPass == 0);
    if (interior_face) {
        n = -n;
    }
    vec3 v = normalize(uEyePos - vWorldPos);
    float r_root = length(vWorldPos.xy);
    float stress_scalar = 0.95 * exp(-r_root * 2.1) - 1.1;
    vec3 base = vColor;
    if (uShowCp == 1 || (uShowCp == 2 && uHasSolvedStress == 1) || uShowCp == 4 || uShowCp == 5 || uShowCp == 6) {
        base = cp_colormap(vCp);
    } else if (uShowCp == 2) {
        base = cp_colormap(stress_scalar);
    }
    if (interior_face && uCutEnabled == 1) {
        base = mix(base, vec3(0.24, 0.30, 0.38), 0.45);
    }
    vec3 lit = eval_studio_lit(base, n, v);
    if (uShowCp == 3 && uShadowPass == 0) {
        // Class-A Light-Tunnel Zebra Reflection Stripes for G0/G1/G2 highlight smoothness audit
        vec3 refl = reflect(-v, n);
        float stripe_s = dot(refl, normalize(vec3(0.45, 0.72, 0.52)));
        float zebra = smoothstep(-0.08, 0.08, sin(stripe_s * 36.0));
        vec3 glossy = mix(vec3(0.08, 0.11, 0.16), vec3(0.95, 0.97, 1.0), zebra);
        lit = mix(glossy, lit, 0.18);
    }
    if (uCutEnabled == 1 && uShadowPass == 0) {
        float cut_rim = 1.0 - smoothstep(0.0, 0.0055, abs(vCutDist));
        lit = mix(lit, vec3(0.96, 0.48, 0.08), cut_rim * 0.88);
    }
    if (uShadowPass == 2) {
        float fade = exp(-vMirrorHeight * 2.8) * 0.24;
        FragColor = vec4(lit, fade);
        return;
    }
    FragColor = vec4(clamp(lit, 0.0, 1.0), 1.0);
}
)GLSL";

const char *kLineVert = R"GLSL(
#version 330 core
layout (location = 0) in vec3 aPos;
layout (location = 1) in vec3 aColor;
uniform mat4 uModel;
uniform mat4 uVP;
uniform int uCutEnabled;
uniform vec4 uCutPlane;
out vec3 vColor;
void main() {
    gl_ClipDistance[0] = (uCutEnabled == 1) ? (dot(aPos, uCutPlane.xyz) + uCutPlane.w) : 1.0;
    vColor = aColor;
    gl_Position = uVP * uModel * vec4(aPos, 1.0);
}
)GLSL";

const char *kLineFrag = R"GLSL(
#version 330 core
in vec3 vColor;
out vec4 FragColor;
void main() {
    FragColor = vec4(vColor, 1.0);
}
)GLSL";

gl33::GLuint compile_program(gl33::Dispatch *gl, const char *vs_src, const char *fs_src) {
    auto compile = [&](gl33::GLenum type, const char *src) -> gl33::GLuint {
        gl33::GLuint s = gl->CreateShader(type);
        gl->ShaderSource(s, 1, &src, nullptr);
        gl->CompileShader(s);
        gl33::GLint ok = 0;
        gl->GetShaderiv(s, gl33::GL_COMPILE_STATUS_V, &ok);
        if (!ok) {
            gl->DeleteShader(s);
            return 0;
        }
        return s;
    };
    const gl33::GLuint vs = compile(gl33::GL_VERTEX_SHADER_V, vs_src);
    const gl33::GLuint fs = compile(gl33::GL_FRAGMENT_SHADER_V, fs_src);
    if (!vs || !fs) return 0;
    const gl33::GLuint p = gl->CreateProgram();
    gl->AttachShader(p, vs);
    gl->AttachShader(p, fs);
    gl->LinkProgram(p);
    gl->DeleteShader(vs);
    gl->DeleteShader(fs);
    gl33::GLint ok = 0;
    gl->GetProgramiv(p, gl33::GL_LINK_STATUS_V, &ok);
    if (!ok) {
        gl->DeleteProgram(p);
        return 0;
    }
    return p;
}

} // namespace

Mat4 mat4_identity() {
    Mat4 r{};
    r.m[0] = r.m[5] = r.m[10] = r.m[15] = 1.0f;
    return r;
}

Mat4 mat4_mul(const Mat4 &a, const Mat4 &b) {
    Mat4 r{};
    for (int col = 0; col < 4; ++col) {
        for (int row = 0; row < 4; ++row) {
            float sum = 0.0f;
            for (int k = 0; k < 4; ++k) {
                sum += a.m[k * 4 + row] * b.m[col * 4 + k];
            }
            r.m[col * 4 + row] = sum;
        }
    }
    return r;
}

Mat4 mat4_perspective(float fov_y_rad, float aspect, float z_near, float z_far) {
    Mat4 r{};
    const float f = 1.0f / std::tan(fov_y_rad * 0.5f);
    r.m[0] = f / std::max(0.01f, aspect);
    r.m[5] = f;
    r.m[10] = -(z_far + z_near) / (z_far - z_near);
    r.m[11] = -1.0f;
    r.m[14] = -(2.0f * z_far * z_near) / (z_far - z_near);
    return r;
}

Mat4 mat4_ortho(float half_w, float half_h, float z_near, float z_far) {
    Mat4 r{};
    r.m[0] = 1.0f / std::max(0.01f, half_w);
    r.m[5] = 1.0f / std::max(0.01f, half_h);
    r.m[10] = -2.0f / (z_far - z_near);
    r.m[14] = -(z_far + z_near) / (z_far - z_near);
    r.m[15] = 1.0f;
    return r;
}

Mat4 mat4_look_at(std::array<float, 3> eye, std::array<float, 3> target, std::array<float, 3> up) {
    auto norm = [](std::array<float, 3> v) -> std::array<float, 3> {
        const float l = std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
        return l > 1e-6f ? std::array<float, 3>{v[0] / l, v[1] / l, v[2] / l} : std::array<float, 3>{0, 0, 1};
    };
    auto cross = [](std::array<float, 3> a, std::array<float, 3> b) -> std::array<float, 3> {
        return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
    };
    const auto f = norm({target[0] - eye[0], target[1] - eye[1], target[2] - eye[2]});
    const auto s = norm(cross(f, up));
    const auto u = cross(s, f);
    Mat4 r = mat4_identity();
    r.m[0] = s[0];  r.m[4] = s[1];  r.m[8]  = s[2];
    r.m[1] = u[0];  r.m[5] = u[1];  r.m[9]  = u[2];
    r.m[2] = -f[0]; r.m[6] = -f[1]; r.m[10] = -f[2];
    r.m[12] = -(s[0] * eye[0] + s[1] * eye[1] + s[2] * eye[2]);
    r.m[13] = -(u[0] * eye[0] + u[1] * eye[1] + u[2] * eye[2]);
    r.m[14] = (f[0] * eye[0] + f[1] * eye[1] + f[2] * eye[2]);
    return r;
}

Mat4 mat4_from_pos_quat(std::array<double, 3> pos, std::array<double, 4> quat_wxyz) {
    const double w = quat_wxyz[0], x = quat_wxyz[1], y = quat_wxyz[2], z = quat_wxyz[3];
    Mat4 r = mat4_identity();
    r.m[0] = static_cast<float>(1.0 - 2.0 * (y * y + z * z));
    r.m[1] = static_cast<float>(2.0 * (x * y + w * z));
    r.m[2] = static_cast<float>(2.0 * (x * z - w * y));

    r.m[4] = static_cast<float>(2.0 * (x * y - w * z));
    r.m[5] = static_cast<float>(1.0 - 2.0 * (x * x + z * z));
    r.m[6] = static_cast<float>(2.0 * (y * z + w * x));

    r.m[8] = static_cast<float>(2.0 * (x * z + w * y));
    r.m[9] = static_cast<float>(2.0 * (y * z - w * x));
    r.m[10] = static_cast<float>(1.0 - 2.0 * (x * x + y * y));

    r.m[12] = static_cast<float>(pos[0]);
    r.m[13] = static_cast<float>(pos[1]);
    r.m[14] = static_cast<float>(pos[2]);
    return r;
}

ViewportGL::~ViewportGL() { shutdown(); }

bool ViewportGL::init(gl33::Dispatch *gl) {
    gl_ = gl;
    prog_sky_ = compile_program(gl_, kSkyVert, kSkyFrag);
    prog_mesh_ = compile_program(gl_, kMeshVert, kMeshFrag);
    prog_line_ = compile_program(gl_, kLineVert, kLineFrag);
    prog_shadow_ = compile_program(gl_, kShadowVert, kShadowFrag);
    if (!prog_sky_ || !prog_mesh_ || !prog_line_) return false;

    // 1024x1024 Directional PCF Shadow Map FBO
    if (prog_shadow_ && gl_->DrawBuffer && gl_->ReadBuffer) {
        gl_->GenFramebuffers(1, &shadow_fbo_);
        gl_->GenTextures(1, &shadow_depth_tex_);
        gl_->BindTexture(gl33::GL_TEXTURE_2D_V, shadow_depth_tex_);
        gl_->TexImage2D(gl33::GL_TEXTURE_2D_V, 0, gl33::GL_DEPTH_COMPONENT24_V, 1024, 1024, 0,
                        gl33::GL_DEPTH_COMPONENT_V, gl33::GL_FLOAT_V, nullptr);
        gl_->TexParameteri(gl33::GL_TEXTURE_2D_V, gl33::GL_TEXTURE_MIN_FILTER_V, gl33::GL_NEAREST_V);
        gl_->TexParameteri(gl33::GL_TEXTURE_2D_V, gl33::GL_TEXTURE_MAG_FILTER_V, gl33::GL_NEAREST_V);
        gl_->TexParameteri(gl33::GL_TEXTURE_2D_V, gl33::GL_TEXTURE_WRAP_S_V, gl33::GL_CLAMP_TO_EDGE_V);
        gl_->TexParameteri(gl33::GL_TEXTURE_2D_V, gl33::GL_TEXTURE_WRAP_T_V, gl33::GL_CLAMP_TO_EDGE_V);
        gl_->BindFramebuffer(gl33::GL_FRAMEBUFFER_V, shadow_fbo_);
        gl_->FramebufferTexture2D(gl33::GL_FRAMEBUFFER_V, gl33::GL_DEPTH_ATTACHMENT_V, gl33::GL_TEXTURE_2D_V, shadow_depth_tex_, 0);
        gl_->DrawBuffer(gl33::GL_NONE_V);
        gl_->ReadBuffer(gl33::GL_NONE_V);
        has_shadow_map_ = (gl_->CheckFramebufferStatus(gl33::GL_FRAMEBUFFER_V) == gl33::GL_FRAMEBUFFER_COMPLETE_V);
        gl_->BindFramebuffer(gl33::GL_FRAMEBUFFER_V, 0);
    }

    // 6-Face 64x64 Studio Softbox HDRI Environment Cubemap (GL_TEXTURE_CUBE_MAP)
    if (gl_->ActiveTexture) {
        gl_->GenTextures(1, &env_cubemap_tex_);
        gl_->BindTexture(gl33::GL_TEXTURE_CUBE_MAP_V, env_cubemap_tex_);
        constexpr int kEnvSz = 64;
        std::vector<std::uint8_t> face_px(static_cast<std::size_t>(kEnvSz) * kEnvSz * 4);
        for (int face = 0; face < 6; ++face) {
            for (int y = 0; y < kEnvSz; ++y) {
                for (int x = 0; x < kEnvSz; ++x) {
                    const float u = 2.0f * (static_cast<float>(x) + 0.5f) / kEnvSz - 1.0f;
                    const float v = 2.0f * (static_cast<float>(y) + 0.5f) / kEnvSz - 1.0f;
                    float dx = 0, dy = 0, dz = 0;
                    if (face == 0) { dx = 1; dy = -v; dz = -u; }
                    else if (face == 1) { dx = -1; dy = -v; dz = u; }
                    else if (face == 2) { dx = u; dy = 1; dz = v; }
                    else if (face == 3) { dx = u; dy = -1; dz = -v; }
                    else if (face == 4) { dx = u; dy = -v; dz = 1; }
                    else { dx = -u; dy = -v; dz = -1; }
                    const float inv = 1.0f / std::sqrt(dx * dx + dy * dy + dz * dz);
                    dx *= inv; dy *= inv; dz *= inv;
                    const float sky = 0.5f + 0.5f * dz;
                    const float softbox1 = (dz > 0.62f && std::abs(dx) < 0.55f) ? 1.0f : 0.0f;
                    const float softbox2 = (dx < -0.45f && dz > 0.25f && dz < 0.72f) ? 0.65f : 0.0f;
                    const float r = std::clamp(0.32f + 0.36f * sky + 0.35f * softbox1 + 0.22f * softbox2, 0.0f, 1.0f);
                    const float g = std::clamp(0.36f + 0.38f * sky + 0.36f * softbox1 + 0.24f * softbox2, 0.0f, 1.0f);
                    const float b = std::clamp(0.42f + 0.40f * sky + 0.38f * softbox1 + 0.26f * softbox2, 0.0f, 1.0f);
                    const std::size_t off = (static_cast<std::size_t>(y) * kEnvSz + x) * 4;
                    face_px[off + 0] = static_cast<std::uint8_t>(r * 255.0f);
                    face_px[off + 1] = static_cast<std::uint8_t>(g * 255.0f);
                    face_px[off + 2] = static_cast<std::uint8_t>(b * 255.0f);
                    face_px[off + 3] = 255;
                }
            }
            gl_->TexImage2D(gl33::GL_TEXTURE_CUBE_MAP_POSITIVE_X_V + face, 0, gl33::GL_RGBA8_V,
                            kEnvSz, kEnvSz, 0, gl33::GL_RGBA_V, gl33::GL_UNSIGNED_BYTE_V, face_px.data());
        }
        gl_->TexParameteri(gl33::GL_TEXTURE_CUBE_MAP_V, gl33::GL_TEXTURE_MIN_FILTER_V, gl33::GL_LINEAR_V);
        gl_->TexParameteri(gl33::GL_TEXTURE_CUBE_MAP_V, gl33::GL_TEXTURE_MAG_FILTER_V, gl33::GL_LINEAR_V);
        gl_->TexParameteri(gl33::GL_TEXTURE_CUBE_MAP_V, gl33::GL_TEXTURE_WRAP_S_V, gl33::GL_CLAMP_TO_EDGE_V);
        gl_->TexParameteri(gl33::GL_TEXTURE_CUBE_MAP_V, gl33::GL_TEXTURE_WRAP_T_V, gl33::GL_CLAMP_TO_EDGE_V);
        gl_->TexParameteri(gl33::GL_TEXTURE_CUBE_MAP_V, gl33::GL_TEXTURE_WRAP_R_V, gl33::GL_CLAMP_TO_EDGE_V);
        gl_->BindTexture(gl33::GL_TEXTURE_CUBE_MAP_V, 0);
    }

    const float sky_verts[] = {-1.f, -1.f, 1.f, -1.f, 1.f, 1.f, -1.f, -1.f, 1.f, 1.f, -1.f, 1.f};
    gl_->GenVertexArrays(1, &vao_sky_);
    gl_->GenBuffers(1, &vbo_sky_);
    gl_->BindVertexArray(vao_sky_);
    gl_->BindBuffer(gl33::GL_ARRAY_BUFFER_V, vbo_sky_);
    gl_->BufferData(gl33::GL_ARRAY_BUFFER_V, sizeof(sky_verts), sky_verts, gl33::GL_DYNAMIC_DRAW_V);
    gl_->VertexAttribPointer(0, 2, gl33::GL_FLOAT_V, gl33::GL_FALSE_V, 2 * sizeof(float), nullptr);
    gl_->EnableVertexAttribArray(0);

    gl_->GenVertexArrays(1, &vao_mesh_);
    gl_->GenBuffers(1, &vbo_mesh_);
    gl_->GenBuffers(1, &ebo_mesh_);
    gl_->BindVertexArray(vao_mesh_);
    gl_->BindBuffer(gl33::GL_ARRAY_BUFFER_V, vbo_mesh_);
    gl_->BindBuffer(gl33::GL_ELEMENT_ARRAY_BUFFER_V, ebo_mesh_);
    gl_->VertexAttribPointer(0, 3, gl33::GL_FLOAT_V, gl33::GL_FALSE_V, sizeof(MeshVertex), reinterpret_cast<void *>(0));
    gl_->EnableVertexAttribArray(0);
    gl_->VertexAttribPointer(1, 3, gl33::GL_FLOAT_V, gl33::GL_FALSE_V, sizeof(MeshVertex), reinterpret_cast<void *>(3 * sizeof(float)));
    gl_->EnableVertexAttribArray(1);
    gl_->VertexAttribPointer(2, 3, gl33::GL_FLOAT_V, gl33::GL_FALSE_V, sizeof(MeshVertex), reinterpret_cast<void *>(6 * sizeof(float)));
    gl_->EnableVertexAttribArray(2);
    gl_->VertexAttribPointer(3, 1, gl33::GL_FLOAT_V, gl33::GL_FALSE_V, sizeof(MeshVertex), reinterpret_cast<void *>(9 * sizeof(float)));
    gl_->EnableVertexAttribArray(3);

    gl_->GenVertexArrays(1, &vao_inst_);
    gl_->GenBuffers(1, &vbo_inst_);
    gl_->GenBuffers(1, &ebo_inst_);
    gl_->GenBuffers(1, &vbo_inst_data_);
    gl_->BindVertexArray(vao_inst_);
    gl_->BindBuffer(gl33::GL_ARRAY_BUFFER_V, vbo_inst_);
    gl_->BindBuffer(gl33::GL_ELEMENT_ARRAY_BUFFER_V, ebo_inst_);
    gl_->VertexAttribPointer(0, 3, gl33::GL_FLOAT_V, gl33::GL_FALSE_V, sizeof(MeshVertex), reinterpret_cast<void *>(0));
    gl_->EnableVertexAttribArray(0);
    gl_->VertexAttribPointer(1, 3, gl33::GL_FLOAT_V, gl33::GL_FALSE_V, sizeof(MeshVertex), reinterpret_cast<void *>(3 * sizeof(float)));
    gl_->EnableVertexAttribArray(1);
    gl_->VertexAttribPointer(2, 3, gl33::GL_FLOAT_V, gl33::GL_FALSE_V, sizeof(MeshVertex), reinterpret_cast<void *>(6 * sizeof(float)));
    gl_->EnableVertexAttribArray(2);
    gl_->VertexAttribPointer(3, 1, gl33::GL_FLOAT_V, gl33::GL_FALSE_V, sizeof(MeshVertex), reinterpret_cast<void *>(9 * sizeof(float)));
    gl_->EnableVertexAttribArray(3);
    gl_->BindBuffer(gl33::GL_ARRAY_BUFFER_V, vbo_inst_data_);
    gl_->VertexAttribPointer(4, 4, gl33::GL_FLOAT_V, gl33::GL_FALSE_V, sizeof(InstanceXform), reinterpret_cast<void *>(0));
    gl_->EnableVertexAttribArray(4);
    gl_->VertexAttribPointer(5, 3, gl33::GL_FLOAT_V, gl33::GL_FALSE_V, sizeof(InstanceXform), reinterpret_cast<void *>(4 * sizeof(float)));
    gl_->EnableVertexAttribArray(5);
    if (gl_->VertexAttribDivisor) {
        gl_->VertexAttribDivisor(4, 1);
        gl_->VertexAttribDivisor(5, 1);
    }

    auto init_line_vao = [&](gl33::GLuint &vao, gl33::GLuint &vbo) {
        gl_->GenVertexArrays(1, &vao);
        gl_->GenBuffers(1, &vbo);
        gl_->BindVertexArray(vao);
        gl_->BindBuffer(gl33::GL_ARRAY_BUFFER_V, vbo);
        gl_->VertexAttribPointer(0, 3, gl33::GL_FLOAT_V, gl33::GL_FALSE_V, sizeof(EdgeVertex), reinterpret_cast<void *>(0));
        gl_->EnableVertexAttribArray(0);
        gl_->VertexAttribPointer(1, 3, gl33::GL_FLOAT_V, gl33::GL_FALSE_V, sizeof(EdgeVertex), reinterpret_cast<void *>(3 * sizeof(float)));
        gl_->EnableVertexAttribArray(1);
    };
    init_line_vao(vao_edges_, vbo_edges_);
    init_line_vao(vao_wake_, vbo_wake_);
    init_line_vao(vao_grid_, vbo_grid_);
    init_line_vao(vao_path_, vbo_path_);
    init_line_vao(vao_gizmo_, vbo_gizmo_);
    init_line_vao(vao_vec_, vbo_vec_);

    gl_->GenVertexArrays(1, &vao_iso_);
    gl_->GenBuffers(1, &vbo_iso_);
    gl_->GenBuffers(1, &ebo_iso_);
    gl_->BindVertexArray(vao_iso_);
    gl_->BindBuffer(gl33::GL_ARRAY_BUFFER_V, vbo_iso_);
    gl_->BindBuffer(gl33::GL_ELEMENT_ARRAY_BUFFER_V, ebo_iso_);
    gl_->VertexAttribPointer(0, 3, gl33::GL_FLOAT_V, gl33::GL_FALSE_V, sizeof(MeshVertex), reinterpret_cast<void *>(0));
    gl_->EnableVertexAttribArray(0);
    gl_->VertexAttribPointer(1, 3, gl33::GL_FLOAT_V, gl33::GL_FALSE_V, sizeof(MeshVertex), reinterpret_cast<void *>(3 * sizeof(float)));
    gl_->EnableVertexAttribArray(1);
    gl_->VertexAttribPointer(2, 3, gl33::GL_FLOAT_V, gl33::GL_FALSE_V, sizeof(MeshVertex), reinterpret_cast<void *>(6 * sizeof(float)));
    gl_->EnableVertexAttribArray(2);
    gl_->VertexAttribPointer(3, 1, gl33::GL_FLOAT_V, gl33::GL_FALSE_V, sizeof(MeshVertex), reinterpret_cast<void *>(9 * sizeof(float)));
    gl_->EnableVertexAttribArray(3);

    upload_grid_and_bounds(2.5f, 0.25f);
    return true;
}

void ViewportGL::shutdown() {
    if (!gl_) return;
    if (vao_iso_) gl_->DeleteVertexArrays(1, &vao_iso_);
    if (vbo_iso_) gl_->DeleteBuffers(1, &vbo_iso_);
    if (ebo_iso_) gl_->DeleteBuffers(1, &ebo_iso_);
    if (vao_vec_) gl_->DeleteVertexArrays(1, &vao_vec_);
    if (vbo_vec_) gl_->DeleteBuffers(1, &vbo_vec_);
    vao_iso_ = vbo_iso_ = ebo_iso_ = vao_vec_ = vbo_vec_ = 0;
    if (msaa_fbo_) gl_->DeleteFramebuffers(1, &msaa_fbo_);
    if (msaa_color_rb_) gl_->DeleteRenderbuffers(1, &msaa_color_rb_);
    if (msaa_depth_rb_) gl_->DeleteRenderbuffers(1, &msaa_depth_rb_);
    if (fbo_) gl_->DeleteFramebuffers(1, &fbo_);
    if (color_tex_) gl_->DeleteTextures(1, &color_tex_);
    if (depth_rb_) gl_->DeleteRenderbuffers(1, &depth_rb_);
    if (prog_sky_) gl_->DeleteProgram(prog_sky_);
    if (prog_mesh_) gl_->DeleteProgram(prog_mesh_);
    if (prog_line_) gl_->DeleteProgram(prog_line_);
    if (prog_shadow_) gl_->DeleteProgram(prog_shadow_);
    if (shadow_fbo_) gl_->DeleteFramebuffers(1, &shadow_fbo_);
    if (shadow_depth_tex_) gl_->DeleteTextures(1, &shadow_depth_tex_);
    if (env_cubemap_tex_) gl_->DeleteTextures(1, &env_cubemap_tex_);
    shadow_fbo_ = shadow_depth_tex_ = env_cubemap_tex_ = prog_shadow_ = 0;
    has_shadow_map_ = false;
    if (vao_inst_) gl_->DeleteVertexArrays(1, &vao_inst_);
    if (vbo_inst_) gl_->DeleteBuffers(1, &vbo_inst_);
    if (ebo_inst_) gl_->DeleteBuffers(1, &ebo_inst_);
    if (vbo_inst_data_) gl_->DeleteBuffers(1, &vbo_inst_data_);
    vao_inst_ = vbo_inst_ = ebo_inst_ = vbo_inst_data_ = 0;
    inst_index_count_ = inst_count_ = 0;
    msaa_fbo_ = msaa_color_rb_ = msaa_depth_rb_ = fbo_ = color_tex_ = depth_rb_ = prog_sky_ = prog_mesh_ = prog_line_ = 0;
    has_msaa_ = false;
    gl_ = nullptr;
}

void ViewportGL::ensure_fbo(int width, int height) {
    if (width == fbo_w_ && height == fbo_h_ && fbo_ != 0) return;
    if (msaa_fbo_) gl_->DeleteFramebuffers(1, &msaa_fbo_);
    if (msaa_color_rb_) gl_->DeleteRenderbuffers(1, &msaa_color_rb_);
    if (msaa_depth_rb_) gl_->DeleteRenderbuffers(1, &msaa_depth_rb_);
    if (fbo_) gl_->DeleteFramebuffers(1, &fbo_);
    if (color_tex_) gl_->DeleteTextures(1, &color_tex_);
    if (depth_rb_) gl_->DeleteRenderbuffers(1, &depth_rb_);
    msaa_fbo_ = msaa_color_rb_ = msaa_depth_rb_ = fbo_ = color_tex_ = depth_rb_ = 0;
    has_msaa_ = false;
    fbo_w_ = std::max(1, width);
    fbo_h_ = std::max(1, height);

    gl_->GenFramebuffers(1, &fbo_);
    gl_->BindFramebuffer(gl33::GL_FRAMEBUFFER_V, fbo_);

    gl_->GenTextures(1, &color_tex_);
    gl_->BindTexture(gl33::GL_TEXTURE_2D_V, color_tex_);
    gl_->TexImage2D(gl33::GL_TEXTURE_2D_V, 0, gl33::GL_RGBA8_V, fbo_w_, fbo_h_, 0, gl33::GL_RGBA_V, gl33::GL_UNSIGNED_BYTE_V, nullptr);
    gl_->TexParameteri(gl33::GL_TEXTURE_2D_V, gl33::GL_TEXTURE_MIN_FILTER_V, gl33::GL_LINEAR_V);
    gl_->TexParameteri(gl33::GL_TEXTURE_2D_V, gl33::GL_TEXTURE_MAG_FILTER_V, gl33::GL_LINEAR_V);
    gl_->TexParameteri(gl33::GL_TEXTURE_2D_V, gl33::GL_TEXTURE_WRAP_S_V, gl33::GL_CLAMP_TO_EDGE_V);
    gl_->TexParameteri(gl33::GL_TEXTURE_2D_V, gl33::GL_TEXTURE_WRAP_T_V, gl33::GL_CLAMP_TO_EDGE_V);
    gl_->FramebufferTexture2D(gl33::GL_FRAMEBUFFER_V, gl33::GL_COLOR_ATTACHMENT0_V, gl33::GL_TEXTURE_2D_V, color_tex_, 0);

    gl_->GenRenderbuffers(1, &depth_rb_);
    gl_->BindRenderbuffer(gl33::GL_RENDERBUFFER_V, depth_rb_);
    gl_->RenderbufferStorage(gl33::GL_RENDERBUFFER_V, gl33::GL_DEPTH_COMPONENT24_V, fbo_w_, fbo_h_);
    gl_->FramebufferRenderbuffer(gl33::GL_FRAMEBUFFER_V, gl33::GL_DEPTH_ATTACHMENT_V, gl33::GL_RENDERBUFFER_V, depth_rb_);

    // Attempt 4x MSAA renderbuffer FBO for jagged-free RealView edges; fallback cleanly if driver lacks MSAA
    if (gl_->RenderbufferStorageMultisample && gl_->BlitFramebuffer) {
        gl_->GenFramebuffers(1, &msaa_fbo_);
        gl_->BindFramebuffer(gl33::GL_FRAMEBUFFER_V, msaa_fbo_);
        gl_->GenRenderbuffers(1, &msaa_color_rb_);
        gl_->BindRenderbuffer(gl33::GL_RENDERBUFFER_V, msaa_color_rb_);
        gl_->RenderbufferStorageMultisample(gl33::GL_RENDERBUFFER_V, 4, gl33::GL_RGBA8_V, fbo_w_, fbo_h_);
        gl_->FramebufferRenderbuffer(gl33::GL_FRAMEBUFFER_V, gl33::GL_COLOR_ATTACHMENT0_V, gl33::GL_RENDERBUFFER_V, msaa_color_rb_);

        gl_->GenRenderbuffers(1, &msaa_depth_rb_);
        gl_->BindRenderbuffer(gl33::GL_RENDERBUFFER_V, msaa_depth_rb_);
        gl_->RenderbufferStorageMultisample(gl33::GL_RENDERBUFFER_V, 4, gl33::GL_DEPTH_COMPONENT24_V, fbo_w_, fbo_h_);
        gl_->FramebufferRenderbuffer(gl33::GL_FRAMEBUFFER_V, gl33::GL_DEPTH_ATTACHMENT_V, gl33::GL_RENDERBUFFER_V, msaa_depth_rb_);

        if (gl_->CheckFramebufferStatus(gl33::GL_FRAMEBUFFER_V) == gl33::GL_FRAMEBUFFER_COMPLETE_V) {
            has_msaa_ = true;
        } else {
            gl_->DeleteFramebuffers(1, &msaa_fbo_);
            gl_->DeleteRenderbuffers(1, &msaa_color_rb_);
            gl_->DeleteRenderbuffers(1, &msaa_depth_rb_);
            msaa_fbo_ = msaa_color_rb_ = msaa_depth_rb_ = 0;
        }
    }

    gl_->BindFramebuffer(gl33::GL_FRAMEBUFFER_V, 0);
}

void ViewportGL::set_selection_highlight(
    bool enabled, std::array<float, 3> center_m, std::array<float, 3> half_ext_m) noexcept {
    has_selection_box_ = enabled;
    selection_center_ = center_m;
    selection_half_ext_ = {
        std::max(0.012f, half_ext_m[0]),
        std::max(0.012f, half_ext_m[1]),
        std::max(0.012f, half_ext_m[2]),
    };
}

void ViewportGL::upload_scene(const GeneratedCADScene &scene) {
    if (!gl_) return;
    if (scene.geometry_version != 0 && scene.geometry_version == uploaded_geometry_version_) {
        ++gpu_cache_hit_count_;
        return;
    }
    ++gpu_upload_count_;
    uploaded_geometry_version_ = scene.geometry_version;

    auto upload_buf = [&](gl33::GLenum target, gl33::GLuint buf, std::size_t &cap_bytes,
                          std::size_t bytes, const void *data, gl33::GLenum usage) {
        gl_->BindBuffer(target, buf);
        if (bytes == 0) {
            if (cap_bytes != 0) {
                gl_->BufferData(target, 0, nullptr, usage);
                cap_bytes = 0;
            }
            return;
        }
        if (gl_->BufferSubData && bytes <= cap_bytes && cap_bytes <= bytes * 4) {
            gl_->BufferSubData(target, 0, static_cast<gl33::GLsizeiptr>(bytes), data);
        } else {
            gl_->BufferData(target, static_cast<gl33::GLsizeiptr>(bytes), data, usage);
            cap_bytes = bytes;
        }
    };

    gl_->BindVertexArray(vao_mesh_);
    upload_buf(gl33::GL_ARRAY_BUFFER_V, vbo_mesh_, cap_mesh_v_,
               scene.vertices.size() * sizeof(MeshVertex),
               scene.vertices.empty() ? nullptr : scene.vertices.data(), gl33::GL_DYNAMIC_DRAW_V);
    upload_buf(gl33::GL_ELEMENT_ARRAY_BUFFER_V, ebo_mesh_, cap_mesh_i_,
               scene.indices.size() * sizeof(std::uint32_t),
               scene.indices.empty() ? nullptr : scene.indices.data(), gl33::GL_DYNAMIC_DRAW_V);
    mesh_index_count_ = static_cast<gl33::GLsizei>(scene.indices.size());

    upload_buf(gl33::GL_ARRAY_BUFFER_V, vbo_edges_, cap_edges_,
               scene.cad_edges.size() * sizeof(EdgeVertex),
               scene.cad_edges.empty() ? nullptr : scene.cad_edges.data(), gl33::GL_DYNAMIC_DRAW_V);
    edge_vert_count_ = static_cast<gl33::GLsizei>(scene.cad_edges.size());

    upload_buf(gl33::GL_ARRAY_BUFFER_V, vbo_wake_, cap_wake_,
               scene.wake_lines.size() * sizeof(EdgeVertex),
               scene.wake_lines.empty() ? nullptr : scene.wake_lines.data(), gl33::GL_DYNAMIC_DRAW_V);
    wake_vert_count_ = static_cast<gl33::GLsizei>(scene.wake_lines.size());

    gl_->BindVertexArray(vao_inst_);
    const std::size_t proto_v_bytes = scene.instance_proto_verts.size() * sizeof(MeshVertex);
    const std::size_t proto_i_bytes = scene.instance_proto_indices.size() * sizeof(std::uint32_t);
    std::uint64_t proto_hash = 14695981039346656037ULL;
    auto mix_u64 = [&](std::uint64_t v) {
        proto_hash ^= v;
        proto_hash *= 1099511628211ULL;
    };
    mix_u64(proto_v_bytes);
    mix_u64(proto_i_bytes);
    if (!scene.instance_proto_verts.empty()) {
        const auto &vf = scene.instance_proto_verts.front();
        const auto &vb = scene.instance_proto_verts.back();
        mix_u64(static_cast<std::uint64_t>(std::lround(vf.px * 1e6f)));
        mix_u64(static_cast<std::uint64_t>(std::lround(vb.pz * 1e6f)));
    }
    if (proto_hash != uploaded_proto_hash_ || proto_v_bytes != uploaded_proto_v_bytes_ ||
        proto_i_bytes != uploaded_proto_i_bytes_) {
        upload_buf(gl33::GL_ARRAY_BUFFER_V, vbo_inst_, cap_inst_v_, proto_v_bytes,
                   scene.instance_proto_verts.empty() ? nullptr : scene.instance_proto_verts.data(), gl33::GL_DYNAMIC_DRAW_V);
        upload_buf(gl33::GL_ELEMENT_ARRAY_BUFFER_V, ebo_inst_, cap_inst_i_, proto_i_bytes,
                   scene.instance_proto_indices.empty() ? nullptr : scene.instance_proto_indices.data(), gl33::GL_DYNAMIC_DRAW_V);
        uploaded_proto_hash_ = proto_hash;
        uploaded_proto_v_bytes_ = proto_v_bytes;
        uploaded_proto_i_bytes_ = proto_i_bytes;
    }
    inst_index_count_ = static_cast<gl33::GLsizei>(scene.instance_proto_indices.size());
    upload_buf(gl33::GL_ARRAY_BUFFER_V, vbo_inst_data_, cap_inst_data_,
               scene.instances.size() * sizeof(InstanceXform),
               scene.instances.empty() ? nullptr : scene.instances.data(), gl33::GL_DYNAMIC_DRAW_V);
    inst_count_ = static_cast<gl33::GLsizei>(scene.instances.size());

    if (scene.vertices.empty()) {
        bounds_min_ = std::array<float, 3>{-0.6f, -0.6f, -0.3f};
        bounds_max_ = std::array<float, 3>{0.6f, 0.6f, 0.3f};
    } else {
        bounds_min_ = std::array<float, 3>{scene.vertices[0].px, scene.vertices[0].py, scene.vertices[0].pz};
        bounds_max_ = bounds_min_;
        for (const auto &v : scene.vertices) {
            bounds_min_[0] = std::min(bounds_min_[0], v.px);
            bounds_min_[1] = std::min(bounds_min_[1], v.py);
            bounds_min_[2] = std::min(bounds_min_[2], v.pz);
            bounds_max_[0] = std::max(bounds_max_[0], v.px);
            bounds_max_[1] = std::max(bounds_max_[1], v.py);
            bounds_max_[2] = std::max(bounds_max_[2], v.pz);
        }
        for (int a = 0; a < 3; ++a) {
            if (bounds_max_[a] - bounds_min_[a] < 0.04f) {
                const float mid = 0.5f * (bounds_min_[a] + bounds_max_[a]);
                bounds_min_[a] = mid - 0.02f;
                bounds_max_[a] = mid + 0.02f;
            }
        }
    }
}

void ViewportGL::upload_trajectory_path(const std::vector<std::array<double, 3>> &traj_pos_m) {
    if (!gl_) return;
    std::vector<EdgeVertex> path_verts;
    path_verts.reserve(traj_pos_m.size());
    for (const auto &pt : traj_pos_m) {
        path_verts.push_back({static_cast<float>(pt[0]), static_cast<float>(pt[1]), static_cast<float>(pt[2]),
                              0.10f, 0.36f, 0.88f});
    }
    gl_->BindBuffer(gl33::GL_ARRAY_BUFFER_V, vbo_path_);
    gl_->BufferData(gl33::GL_ARRAY_BUFFER_V, static_cast<gl33::GLsizeiptr>(path_verts.size() * sizeof(EdgeVertex)),
                    path_verts.empty() ? nullptr : path_verts.data(), gl33::GL_DYNAMIC_DRAW_V);
    path_vert_count_ = static_cast<gl33::GLsizei>(path_verts.size());
}

void ViewportGL::upload_isosurface(const std::vector<MeshVertex> &verts, const std::vector<std::uint32_t> &indices) {
    if (!gl_ || !vao_iso_) return;
    gl_->BindVertexArray(vao_iso_);
    gl_->BindBuffer(gl33::GL_ARRAY_BUFFER_V, vbo_iso_);
    gl_->BufferData(gl33::GL_ARRAY_BUFFER_V, static_cast<gl33::GLsizeiptr>(verts.size() * sizeof(MeshVertex)),
                    verts.empty() ? nullptr : verts.data(), gl33::GL_DYNAMIC_DRAW_V);
    gl_->BindBuffer(gl33::GL_ELEMENT_ARRAY_BUFFER_V, ebo_iso_);
    gl_->BufferData(gl33::GL_ELEMENT_ARRAY_BUFFER_V, static_cast<gl33::GLsizeiptr>(indices.size() * sizeof(std::uint32_t)),
                    indices.empty() ? nullptr : indices.data(), gl33::GL_DYNAMIC_DRAW_V);
    iso_index_count_ = static_cast<gl33::GLsizei>(indices.size());
}

void ViewportGL::upload_velocity_vectors(const std::vector<EdgeVertex> &cones) {
    if (!gl_ || !vao_vec_) return;
    gl_->BindBuffer(gl33::GL_ARRAY_BUFFER_V, vbo_vec_);
    gl_->BufferData(gl33::GL_ARRAY_BUFFER_V, static_cast<gl33::GLsizeiptr>(cones.size() * sizeof(EdgeVertex)),
                    cones.empty() ? nullptr : cones.data(), gl33::GL_DYNAMIC_DRAW_V);
    vec_vert_count_ = static_cast<gl33::GLsizei>(cones.size());
}

void ViewportGL::upload_grid_and_bounds(float extent_m, float step_m) {
    std::vector<EdgeVertex> lines;
    const int n = static_cast<int>(std::round(extent_m / step_m));
    for (int i = -n; i <= n; ++i) {
        const float p = static_cast<float>(i) * step_m;
        const bool major = (i % 4 == 0);
        const float c = major ? 0.72f : 0.85f;
        if (i == 0) {
            lines.push_back({-extent_m, 0.0f, -0.002f, 0.82f, 0.25f, 0.25f});
            lines.push_back({extent_m, 0.0f, -0.002f, 0.82f, 0.25f, 0.25f});
            lines.push_back({0.0f, -extent_m, -0.002f, 0.22f, 0.65f, 0.28f});
            lines.push_back({0.0f, extent_m, -0.002f, 0.22f, 0.65f, 0.28f});
        } else {
            lines.push_back({-extent_m, p, -0.002f, c, c + 0.02f, c + 0.04f});
            lines.push_back({extent_m, p, -0.002f, c, c + 0.02f, c + 0.04f});
            lines.push_back({p, -extent_m, -0.002f, c, c + 0.02f, c + 0.04f});
            lines.push_back({p, extent_m, -0.002f, c, c + 0.02f, c + 0.04f});
        }
    }
    gl_->BindBuffer(gl33::GL_ARRAY_BUFFER_V, vbo_grid_);
    gl_->BufferData(gl33::GL_ARRAY_BUFFER_V, static_cast<gl33::GLsizeiptr>(lines.size() * sizeof(EdgeVertex)),
                    lines.data(), gl33::GL_DYNAMIC_DRAW_V);
    grid_vert_count_ = static_cast<gl33::GLsizei>(lines.size());
}

void ViewportGL::render_single_camera(const Mat4 &vp, const std::array<float, 3> &eye, const Mat4 &model,
                                      ShadingMode shading, bool dark_canvas, bool show_wake, bool show_cog,
                                      const std::array<double, 3> &cog_m, bool has_solved_stress,
                                      const SectionCutState &section_cut, bool show_isosurface,
                                      bool show_velocity_vectors, bool show_transform_gizmo,
                                      std::array<float, 3> gizmo_anchor, int active_gizmo_axis) {
    // 1. Gradient studio sky background
    gl_->Disable(gl33::GL_CLIP_DISTANCE0_V);
    gl_->Disable(gl33::GL_DEPTH_TEST_V);
    gl_->DepthMask(gl33::GL_FALSE_V);
    gl_->UseProgram(prog_sky_);
    const float top_c[3] = {dark_canvas ? 0.13f : 0.96f, dark_canvas ? 0.15f : 0.97f, dark_canvas ? 0.19f : 0.99f};
    const float bot_c[3] = {dark_canvas ? 0.08f : 0.86f, dark_canvas ? 0.09f : 0.90f, dark_canvas ? 0.12f : 0.94f};
    gl_->Uniform3fv(gl_->GetUniformLocation(prog_sky_, "uTopColor"), 1, top_c);
    gl_->Uniform3fv(gl_->GetUniformLocation(prog_sky_, "uBotColor"), 1, bot_c);
    gl_->BindVertexArray(vao_sky_);
    gl_->DrawArrays(gl33::GL_TRIANGLES_V, 0, 6);

    gl_->DepthMask(gl33::GL_TRUE_V);
    gl_->Enable(gl33::GL_DEPTH_TEST_V);
    gl_->DepthFunc(gl33::GL_LEQUAL_V);

    const std::array<float, 4> cut_plane = section_cut.plane_equation();
    const int cut_on = section_cut.enabled ? 1 : 0;

    // 2. Ground engineering grid (world identity, never clipped)
    const Mat4 id = mat4_identity();
    gl_->UseProgram(prog_line_);
    gl_->Uniform1i(gl_->GetUniformLocation(prog_line_, "uCutEnabled"), 0);
    gl_->Uniform4fv(gl_->GetUniformLocation(prog_line_, "uCutPlane"), 1, cut_plane.data());
    gl_->UniformMatrix4fv(gl_->GetUniformLocation(prog_line_, "uModel"), 1, gl33::GL_FALSE_V, id.m);
    gl_->UniformMatrix4fv(gl_->GetUniformLocation(prog_line_, "uVP"), 1, gl33::GL_FALSE_V, vp.m);
    gl_->BindVertexArray(vao_grid_);
    gl_->DrawArrays(gl33::GL_LINES_V, 0, grid_vert_count_);

    if (section_cut.enabled) {
        gl_->Enable(gl33::GL_CLIP_DISTANCE0_V);
    }

    // 2b. Glossy RealView Studio floor mirror reflection + soft contact shadow (Solid Edge / Inventor depth)
    if (mesh_index_count_ > 0 && (shading == ShadingMode::ShadedEdges || shading == ShadingMode::ShadedOnly) && !dark_canvas) {
        gl_->Enable(gl33::GL_BLEND_V);
        gl_->BlendFunc(gl33::GL_SRC_ALPHA_V, gl33::GL_ONE_MINUS_SRC_ALPHA_V);
        gl_->DepthMask(gl33::GL_FALSE_V);
        gl_->UseProgram(prog_mesh_);
        gl_->Uniform1i(gl_->GetUniformLocation(prog_mesh_, "uInstanced"), 0);
        gl_->Uniform1i(gl_->GetUniformLocation(prog_mesh_, "uCutEnabled"), cut_on);
        gl_->Uniform4fv(gl_->GetUniformLocation(prog_mesh_, "uCutPlane"), 1, cut_plane.data());
        gl_->UniformMatrix4fv(gl_->GetUniformLocation(prog_mesh_, "uModel"), 1, gl33::GL_FALSE_V, model.m);
        gl_->UniformMatrix4fv(gl_->GetUniformLocation(prog_mesh_, "uVP"), 1, gl33::GL_FALSE_V, vp.m);
        gl_->UniformMatrix4fv(gl_->GetUniformLocation(prog_mesh_, "uLightVP"), 1, gl33::GL_FALSE_V, light_vp_.m);
        gl_->Uniform3fv(gl_->GetUniformLocation(prog_mesh_, "uEyePos"), 1, eye.data());
        gl_->Uniform1i(gl_->GetUniformLocation(prog_mesh_, "uHasShadowMap"), has_shadow_map_ ? 1 : 0);
        gl_->Uniform1i(gl_->GetUniformLocation(prog_mesh_, "uHasEnvCube"), env_cubemap_tex_ ? 1 : 0);
        if (gl_->ActiveTexture && has_shadow_map_) {
            gl_->ActiveTexture(gl33::GL_TEXTURE0_V);
            gl_->BindTexture(gl33::GL_TEXTURE_2D_V, shadow_depth_tex_);
            gl_->Uniform1i(gl_->GetUniformLocation(prog_mesh_, "uShadowMap"), 0);
        }
        if (gl_->ActiveTexture && env_cubemap_tex_) {
            gl_->ActiveTexture(gl33::GL_TEXTURE1_V);
            gl_->BindTexture(gl33::GL_TEXTURE_CUBE_MAP_V, env_cubemap_tex_);
            gl_->Uniform1i(gl_->GetUniformLocation(prog_mesh_, "uEnvCube"), 1);
        }
        gl_->Uniform1i(gl_->GetUniformLocation(prog_mesh_, "uShowCp"), 0);
        gl_->Uniform1i(gl_->GetUniformLocation(prog_mesh_, "uHasSolvedStress"), 0);
        gl_->Uniform1f(gl_->GetUniformLocation(prog_mesh_, "uShadowPlaneZ"), -0.0014f);

        // Pass 2: Faded mirror floor reflection
        gl_->Uniform1i(gl_->GetUniformLocation(prog_mesh_, "uShadowPass"), 2);
        gl_->BindVertexArray(vao_mesh_);
        gl_->DrawElements(gl33::GL_TRIANGLES_V, mesh_index_count_, gl33::GL_UNSIGNED_INT_V, nullptr);

        // Pass 1: Soft AO cast floor shadow
        gl_->Uniform1i(gl_->GetUniformLocation(prog_mesh_, "uShadowPass"), 1);
        gl_->DrawElements(gl33::GL_TRIANGLES_V, mesh_index_count_, gl33::GL_UNSIGNED_INT_V, nullptr);

        gl_->DepthMask(gl33::GL_TRUE_V);
        gl_->Disable(gl33::GL_BLEND_V);
    }

    // 3. Solid CAD geometry (with polygon offset so edges remain crisp)
    if (mesh_index_count_ > 0 && shading != ShadingMode::Wireframe) {
        gl_->Enable(gl33::GL_POLYGON_OFFSET_FILL_V);
        gl_->PolygonOffset(1.0f, 1.0f);
        gl_->UseProgram(prog_mesh_);
        gl_->Uniform1i(gl_->GetUniformLocation(prog_mesh_, "uInstanced"), 0);
        gl_->Uniform1i(gl_->GetUniformLocation(prog_mesh_, "uCutEnabled"), cut_on);
        gl_->Uniform4fv(gl_->GetUniformLocation(prog_mesh_, "uCutPlane"), 1, cut_plane.data());
        gl_->UniformMatrix4fv(gl_->GetUniformLocation(prog_mesh_, "uModel"), 1, gl33::GL_FALSE_V, model.m);
        gl_->UniformMatrix4fv(gl_->GetUniformLocation(prog_mesh_, "uVP"), 1, gl33::GL_FALSE_V, vp.m);
        gl_->UniformMatrix4fv(gl_->GetUniformLocation(prog_mesh_, "uLightVP"), 1, gl33::GL_FALSE_V, light_vp_.m);
        gl_->Uniform3fv(gl_->GetUniformLocation(prog_mesh_, "uEyePos"), 1, eye.data());
        gl_->Uniform1i(gl_->GetUniformLocation(prog_mesh_, "uHasShadowMap"), has_shadow_map_ ? 1 : 0);
        gl_->Uniform1i(gl_->GetUniformLocation(prog_mesh_, "uHasEnvCube"), env_cubemap_tex_ ? 1 : 0);
        if (gl_->ActiveTexture && has_shadow_map_) {
            gl_->ActiveTexture(gl33::GL_TEXTURE0_V);
            gl_->BindTexture(gl33::GL_TEXTURE_2D_V, shadow_depth_tex_);
            gl_->Uniform1i(gl_->GetUniformLocation(prog_mesh_, "uShadowMap"), 0);
        }
        if (gl_->ActiveTexture && env_cubemap_tex_) {
            gl_->ActiveTexture(gl33::GL_TEXTURE1_V);
            gl_->BindTexture(gl33::GL_TEXTURE_CUBE_MAP_V, env_cubemap_tex_);
            gl_->Uniform1i(gl_->GetUniformLocation(prog_mesh_, "uEnvCube"), 1);
        }
        gl_->Uniform1i(gl_->GetUniformLocation(prog_mesh_, "uShadowPass"), 0);
        int mode_i = 0;
        if (shading == ShadingMode::SurfaceCp) mode_i = 1;
        else if (shading == ShadingMode::StressVonMises) mode_i = 2;
        else if (shading == ShadingMode::ZebraStripes) mode_i = 3;
        else if (shading == ShadingMode::SurfaceCurvature) mode_i = 4;
        else if (shading == ShadingMode::PlasticCompositeDamage) mode_i = 5;
        else if (shading == ShadingMode::ViscousYPlusThermal) mode_i = 6;
        gl_->Uniform1i(gl_->GetUniformLocation(prog_mesh_, "uShowCp"), mode_i);
        gl_->Uniform1i(gl_->GetUniformLocation(prog_mesh_, "uHasSolvedStress"), has_solved_stress ? 1 : 0);
        gl_->BindVertexArray(vao_mesh_);
        gl_->DrawElements(gl33::GL_TRIANGLES_V, mesh_index_count_, gl33::GL_UNSIGNED_INT_V, nullptr);
        if (inst_count_ > 0 && inst_index_count_ > 0 && gl_->DrawElementsInstanced) {
            gl_->Uniform1i(gl_->GetUniformLocation(prog_mesh_, "uInstanced"), 1);
            gl_->BindVertexArray(vao_inst_);
            gl_->DrawElementsInstanced(gl33::GL_TRIANGLES_V, inst_index_count_, gl33::GL_UNSIGNED_INT_V, nullptr, inst_count_);
            gl_->Uniform1i(gl_->GetUniformLocation(prog_mesh_, "uInstanced"), 0);
        }
        gl_->Disable(gl33::GL_POLYGON_OFFSET_FILL_V);
    }

    // 4. Crisp CAD crease & silhouette edges (clipped coherently with solid CAD geometry)
    if (edge_vert_count_ > 0 && shading != ShadingMode::ShadedOnly) {
        gl_->UseProgram(prog_line_);
        gl_->Uniform1i(gl_->GetUniformLocation(prog_line_, "uCutEnabled"), cut_on);
        gl_->Uniform4fv(gl_->GetUniformLocation(prog_line_, "uCutPlane"), 1, cut_plane.data());
        gl_->UniformMatrix4fv(gl_->GetUniformLocation(prog_line_, "uModel"), 1, gl33::GL_FALSE_V, model.m);
        gl_->UniformMatrix4fv(gl_->GetUniformLocation(prog_line_, "uVP"), 1, gl33::GL_FALSE_V, vp.m);
        gl_->BindVertexArray(vao_edges_);
        gl_->DrawArrays(gl33::GL_LINES_V, 0, edge_vert_count_);
    }

    gl_->Disable(gl33::GL_CLIP_DISTANCE0_V);

    // 5. Trailing aerodynamic vortex wake filaments (unclipped for full flow context)
    if (show_wake && wake_vert_count_ > 0) {
        gl_->UseProgram(prog_line_);
        gl_->Uniform1i(gl_->GetUniformLocation(prog_line_, "uCutEnabled"), 0);
        gl_->UniformMatrix4fv(gl_->GetUniformLocation(prog_line_, "uModel"), 1, gl33::GL_FALSE_V, model.m);
        gl_->UniformMatrix4fv(gl_->GetUniformLocation(prog_line_, "uVP"), 1, gl33::GL_FALSE_V, vp.m);
        gl_->BindVertexArray(vao_wake_);
        gl_->DrawArrays(gl33::GL_LINES_V, 0, wake_vert_count_);
    }

    // 5b. 6-DoF simulated trajectory ribbon in world frame
    if (path_vert_count_ > 1) {
        gl_->UseProgram(prog_line_);
        gl_->Uniform1i(gl_->GetUniformLocation(prog_line_, "uCutEnabled"), 0);
        gl_->UniformMatrix4fv(gl_->GetUniformLocation(prog_line_, "uModel"), 1, gl33::GL_FALSE_V, id.m);
        gl_->UniformMatrix4fv(gl_->GetUniformLocation(prog_line_, "uVP"), 1, gl33::GL_FALSE_V, vp.m);
        gl_->BindVertexArray(vao_path_);
        gl_->DrawArrays(gl33::GL_LINE_STRIP_V, 0, path_vert_count_);
    }

    // 6. CoG datum crosshair
    if (show_cog) {
        const float cx = static_cast<float>(cog_m[0]);
        const float cy = static_cast<float>(cog_m[1]);
        const float cz = static_cast<float>(cog_m[2]);
        const float s = 0.08f;
        const EdgeVertex cog_cross[] = {
            {cx - s, cy, cz, 0.90f, 0.15f, 0.15f}, {cx + s, cy, cz, 0.90f, 0.15f, 0.15f},
            {cx, cy - s, cz, 0.15f, 0.72f, 0.25f}, {cx, cy + s, cz, 0.15f, 0.72f, 0.25f},
            {cx, cy, cz - s, 0.15f, 0.42f, 0.92f}, {cx, cy, cz + s, 0.15f, 0.42f, 0.92f},
        };
        gl_->BindBuffer(gl33::GL_ARRAY_BUFFER_V, vbo_gizmo_);
        gl_->BufferData(gl33::GL_ARRAY_BUFFER_V, sizeof(cog_cross), cog_cross, gl33::GL_DYNAMIC_DRAW_V);
        gl_->UseProgram(prog_line_);
        gl_->Uniform1i(gl_->GetUniformLocation(prog_line_, "uCutEnabled"), 0);
        gl_->UniformMatrix4fv(gl_->GetUniformLocation(prog_line_, "uModel"), 1, gl33::GL_FALSE_V, model.m);
        gl_->UniformMatrix4fv(gl_->GetUniformLocation(prog_line_, "uVP"), 1, gl33::GL_FALSE_V, vp.m);
        gl_->BindVertexArray(vao_gizmo_);
        gl_->DrawArrays(gl33::GL_LINES_V, 0, 6);
    }

    // 6b. Interactive 3D Section Plane Frame Guide
    if (section_cut.enabled && section_cut.show_plane_guide) {
        const float pad = 0.06f * std::max({bounds_max_[0] - bounds_min_[0],
                                            bounds_max_[1] - bounds_min_[1],
                                            bounds_max_[2] - bounds_min_[2], 0.25f});
        const float x0 = bounds_min_[0] - pad, x1 = bounds_max_[0] + pad;
        const float y0 = bounds_min_[1] - pad, y1 = bounds_max_[1] + pad;
        const float z0 = bounds_min_[2] - pad, z1 = bounds_max_[2] + pad;
        const float o = section_cut.offset_m;
        const float r = 0.96f, g = 0.48f, b = 0.08f;
        std::array<EdgeVertex, 8> rect{};
        if (section_cut.axis == SectionCutAxis::X) {
            rect = {{{o, y0, z0, r, g, b}, {o, y1, z0, r, g, b}, {o, y1, z0, r, g, b}, {o, y1, z1, r, g, b},
                     {o, y1, z1, r, g, b}, {o, y0, z1, r, g, b}, {o, y0, z1, r, g, b}, {o, y0, z0, r, g, b}}};
        } else if (section_cut.axis == SectionCutAxis::Y) {
            rect = {{{x0, o, z0, r, g, b}, {x1, o, z0, r, g, b}, {x1, o, z0, r, g, b}, {x1, o, z1, r, g, b},
                     {x1, o, z1, r, g, b}, {x0, o, z1, r, g, b}, {x0, o, z1, r, g, b}, {x0, o, z0, r, g, b}}};
        } else {
            rect = {{{x0, y0, o, r, g, b}, {x1, y0, o, r, g, b}, {x1, y0, o, r, g, b}, {x1, y1, o, r, g, b},
                     {x1, y1, o, r, g, b}, {x0, y1, o, r, g, b}, {x0, y1, o, r, g, b}, {x0, y0, o, r, g, b}}};
        }
        gl_->BindBuffer(gl33::GL_ARRAY_BUFFER_V, vbo_gizmo_);
        gl_->BufferData(gl33::GL_ARRAY_BUFFER_V, sizeof(rect), rect.data(), gl33::GL_DYNAMIC_DRAW_V);
        gl_->UseProgram(prog_line_);
        gl_->Uniform1i(gl_->GetUniformLocation(prog_line_, "uCutEnabled"), 0);
        gl_->UniformMatrix4fv(gl_->GetUniformLocation(prog_line_, "uModel"), 1, gl33::GL_FALSE_V, model.m);
        gl_->UniformMatrix4fv(gl_->GetUniformLocation(prog_line_, "uVP"), 1, gl33::GL_FALSE_V, vp.m);
        gl_->BindVertexArray(vao_gizmo_);
        gl_->DrawArrays(gl33::GL_LINES_V, 0, 8);
    }

    // 7. Volumetric Marching-Tetrahedra Iso-Surface Shell
    if (show_isosurface && iso_index_count_ > 0) {
        gl_->UseProgram(prog_mesh_);
        gl_->Uniform1i(gl_->GetUniformLocation(prog_mesh_, "uInstanced"), 0);
        gl_->Uniform1i(gl_->GetUniformLocation(prog_mesh_, "uCutEnabled"), 0);
        gl_->Uniform1i(gl_->GetUniformLocation(prog_mesh_, "uShadowPass"), 0);
        gl_->Uniform1i(gl_->GetUniformLocation(prog_mesh_, "uShowCp"), 1);
        gl_->Uniform1i(gl_->GetUniformLocation(prog_mesh_, "uHasSolvedStress"), 1);
        gl_->UniformMatrix4fv(gl_->GetUniformLocation(prog_mesh_, "uModel"), 1, gl33::GL_FALSE_V, model.m);
        gl_->UniformMatrix4fv(gl_->GetUniformLocation(prog_mesh_, "uVP"), 1, gl33::GL_FALSE_V, vp.m);
        gl_->UniformMatrix4fv(gl_->GetUniformLocation(prog_mesh_, "uLightVP"), 1, gl33::GL_FALSE_V, light_vp_.m);
        gl_->Uniform3fv(gl_->GetUniformLocation(prog_mesh_, "uEyePos"), 1, eye.data());
        gl_->Uniform1i(gl_->GetUniformLocation(prog_mesh_, "uHasShadowMap"), has_shadow_map_ ? 1 : 0);
        gl_->Uniform1i(gl_->GetUniformLocation(prog_mesh_, "uHasEnvCube"), env_cubemap_tex_ ? 1 : 0);
        if (gl_->ActiveTexture && has_shadow_map_) {
            gl_->ActiveTexture(gl33::GL_TEXTURE0_V);
            gl_->BindTexture(gl33::GL_TEXTURE_2D_V, shadow_depth_tex_);
            gl_->Uniform1i(gl_->GetUniformLocation(prog_mesh_, "uShadowMap"), 0);
        }
        if (gl_->ActiveTexture && env_cubemap_tex_) {
            gl_->ActiveTexture(gl33::GL_TEXTURE1_V);
            gl_->BindTexture(gl33::GL_TEXTURE_CUBE_MAP_V, env_cubemap_tex_);
            gl_->Uniform1i(gl_->GetUniformLocation(prog_mesh_, "uEnvCube"), 1);
        }
        gl_->BindVertexArray(vao_iso_);
        gl_->DrawElements(gl33::GL_TRIANGLES_V, iso_index_count_, gl33::GL_UNSIGNED_INT_V, nullptr);
    }

    // 8. 3D Velocity Arrow Cones
    if (show_velocity_vectors && vec_vert_count_ > 0) {
        gl_->UseProgram(prog_line_);
        gl_->Uniform1i(gl_->GetUniformLocation(prog_line_, "uCutEnabled"), 0);
        gl_->UniformMatrix4fv(gl_->GetUniformLocation(prog_line_, "uModel"), 1, gl33::GL_FALSE_V, model.m);
        gl_->UniformMatrix4fv(gl_->GetUniformLocation(prog_line_, "uVP"), 1, gl33::GL_FALSE_V, vp.m);
        gl_->BindVertexArray(vao_vec_);
        gl_->DrawArrays(gl33::GL_LINES_V, 0, vec_vert_count_);
    }

    // 9. Interactive 3D XYZ Translation/Transform Gizmo with Arrowheads (drawn clear on top)
    if (show_transform_gizmo) {
        const float gx = gizmo_anchor[0], gy = gizmo_anchor[1], gz = gizmo_anchor[2];
        const float L = 0.28f, tip = 0.045f;
        const auto ax_col = [&](int axis, float br, float bg, float bb) -> std::array<float, 3> {
            return (active_gizmo_axis == axis) ? std::array<float, 3>{1.0f, 0.85f, 0.12f} : std::array<float, 3>{br, bg, bb};
        };
        const auto cx_col = ax_col(0, 0.92f, 0.18f, 0.18f);
        const auto cy_col = ax_col(1, 0.16f, 0.82f, 0.24f);
        const auto cz_col = ax_col(2, 0.18f, 0.45f, 0.96f);
        const EdgeVertex gizmo_lines[] = {
            // +X shaft + arrowhead
            {gx, gy, gz, cx_col[0], cx_col[1], cx_col[2]}, {gx + L, gy, gz, cx_col[0], cx_col[1], cx_col[2]},
            {gx + L, gy, gz, cx_col[0], cx_col[1], cx_col[2]}, {gx + L - tip, gy + 0.4f * tip, gz, cx_col[0], cx_col[1], cx_col[2]},
            {gx + L, gy, gz, cx_col[0], cx_col[1], cx_col[2]}, {gx + L - tip, gy - 0.4f * tip, gz, cx_col[0], cx_col[1], cx_col[2]},
            // +Y shaft + arrowhead
            {gx, gy, gz, cy_col[0], cy_col[1], cy_col[2]}, {gx, gy + L, gz, cy_col[0], cy_col[1], cy_col[2]},
            {gx, gy + L, gz, cy_col[0], cy_col[1], cy_col[2]}, {gx + 0.4f * tip, gy + L - tip, gz, cy_col[0], cy_col[1], cy_col[2]},
            {gx, gy + L, gz, cy_col[0], cy_col[1], cy_col[2]}, {gx - 0.4f * tip, gy + L - tip, gz, cy_col[0], cy_col[1], cy_col[2]},
            // +Z shaft + arrowhead
            {gx, gy, gz, cz_col[0], cz_col[1], cz_col[2]}, {gx, gy, gz + L, cz_col[0], cz_col[1], cz_col[2]},
            {gx, gy, gz + L, cz_col[0], cz_col[1], cz_col[2]}, {gx + 0.4f * tip, gy, gz + L - tip, cz_col[0], cz_col[1], cz_col[2]},
            {gx, gy, gz + L, cz_col[0], cz_col[1], cz_col[2]}, {gx - 0.4f * tip, gy, gz + L - tip, cz_col[0], cz_col[1], cz_col[2]},
        };
        gl_->Disable(gl33::GL_DEPTH_TEST_V);
        gl_->BindBuffer(gl33::GL_ARRAY_BUFFER_V, vbo_gizmo_);
        gl_->BufferData(gl33::GL_ARRAY_BUFFER_V, sizeof(gizmo_lines), gizmo_lines, gl33::GL_DYNAMIC_DRAW_V);
        gl_->UseProgram(prog_line_);
        gl_->Uniform1i(gl_->GetUniformLocation(prog_line_, "uCutEnabled"), 0);
        gl_->UniformMatrix4fv(gl_->GetUniformLocation(prog_line_, "uModel"), 1, gl33::GL_FALSE_V, model.m);
        gl_->UniformMatrix4fv(gl_->GetUniformLocation(prog_line_, "uVP"), 1, gl33::GL_FALSE_V, vp.m);
        gl_->BindVertexArray(vao_gizmo_);
        gl_->DrawArrays(gl33::GL_LINES_V, 0, 18);
        gl_->Enable(gl33::GL_DEPTH_TEST_V);
    }

    // 9b. Presentation-only Selection Highlight Box (O(1) without rebuilding CAD/GPU scene buffers)
    if (has_selection_box_) {
        const float x0 = selection_center_[0] - selection_half_ext_[0];
        const float x1 = selection_center_[0] + selection_half_ext_[0];
        const float y0 = selection_center_[1] - selection_half_ext_[1];
        const float y1 = selection_center_[1] + selection_half_ext_[1];
        const float z0 = selection_center_[2] - selection_half_ext_[2];
        const float z1 = selection_center_[2] + selection_half_ext_[2];
        const float sr = 0.08f, sg = 0.72f, sb = 0.98f;
        const EdgeVertex sel_box[24] = {
            {x0, y0, z0, sr, sg, sb}, {x1, y0, z0, sr, sg, sb},
            {x1, y0, z0, sr, sg, sb}, {x1, y1, z0, sr, sg, sb},
            {x1, y1, z0, sr, sg, sb}, {x0, y1, z0, sr, sg, sb},
            {x0, y1, z0, sr, sg, sb}, {x0, y0, z0, sr, sg, sb},
            {x0, y0, z1, sr, sg, sb}, {x1, y0, z1, sr, sg, sb},
            {x1, y0, z1, sr, sg, sb}, {x1, y1, z1, sr, sg, sb},
            {x1, y1, z1, sr, sg, sb}, {x0, y1, z1, sr, sg, sb},
            {x0, y1, z1, sr, sg, sb}, {x0, y0, z1, sr, sg, sb},
            {x0, y0, z0, sr, sg, sb}, {x0, y0, z1, sr, sg, sb},
            {x1, y0, z0, sr, sg, sb}, {x1, y0, z1, sr, sg, sb},
            {x1, y1, z0, sr, sg, sb}, {x1, y1, z1, sr, sg, sb},
            {x0, y1, z0, sr, sg, sb}, {x0, y1, z1, sr, sg, sb},
        };
        gl_->Disable(gl33::GL_DEPTH_TEST_V);
        gl_->BindBuffer(gl33::GL_ARRAY_BUFFER_V, vbo_gizmo_);
        gl_->BufferData(gl33::GL_ARRAY_BUFFER_V, sizeof(sel_box), sel_box, gl33::GL_DYNAMIC_DRAW_V);
        gl_->UseProgram(prog_line_);
        gl_->Uniform1i(gl_->GetUniformLocation(prog_line_, "uCutEnabled"), 0);
        gl_->UniformMatrix4fv(gl_->GetUniformLocation(prog_line_, "uModel"), 1, gl33::GL_FALSE_V, model.m);
        gl_->UniformMatrix4fv(gl_->GetUniformLocation(prog_line_, "uVP"), 1, gl33::GL_FALSE_V, vp.m);
        gl_->BindVertexArray(vao_gizmo_);
        gl_->DrawArrays(gl33::GL_LINES_V, 0, 24);
        gl_->Enable(gl33::GL_DEPTH_TEST_V);
    }
}

void ViewportGL::render(int width, int height, const CameraOrbitState &cam, ViewportLayout layout, ShadingMode shading,
                        bool dark_canvas, bool show_wake, bool show_cog, const std::array<double, 3> &cog_m,
                        const std::array<double, 3> &vehicle_pos_m, const std::array<double, 4> &vehicle_quat_wxyz,
                        bool has_solved_stress, const SectionCutState &section_cut,
                        bool show_isosurface, bool show_velocity_vectors,
                        bool show_transform_gizmo, std::array<float, 3> gizmo_anchor,
                        int active_gizmo_axis) {
    if (!gl_ || width <= 0 || height <= 0) return;
    ensure_fbo(width, height);

    const Mat4 model = mat4_from_pos_quat(vehicle_pos_m, vehicle_quat_wxyz);

    // 0. 1024x1024 Directional Light Depth Shadow Pass for inter-part 3D self-shadowing
    if (has_shadow_map_ && prog_shadow_ && mesh_index_count_ > 0 && shading != ShadingMode::Wireframe) {
        const float cx = 0.5f * (bounds_min_[0] + bounds_max_[0]);
        const float cy = 0.5f * (bounds_min_[1] + bounds_max_[1]);
        const float cz = 0.5f * (bounds_min_[2] + bounds_max_[2]);
        const float rad = std::max({bounds_max_[0] - bounds_min_[0], bounds_max_[1] - bounds_min_[1],
                                    bounds_max_[2] - bounds_min_[2], 0.8f}) * 0.95f;
        const std::array<float, 3> lpos{cx + 2.2f * rad, cy + 1.65f * rad, cz + 3.4f * rad};
        light_vp_ = mat4_mul(
            mat4_ortho(rad, rad, 0.05f, 12.0f * rad),
            mat4_look_at(lpos, {cx, cy, cz}, {0.0f, 0.0f, 1.0f}));
        const Mat4 light_mvp = mat4_mul(light_vp_, model);

        gl_->BindFramebuffer(gl33::GL_FRAMEBUFFER_V, shadow_fbo_);
        gl_->Viewport(0, 0, 1024, 1024);
        gl_->Enable(gl33::GL_DEPTH_TEST_V);
        gl_->DepthMask(gl33::GL_TRUE_V);
        gl_->Clear(gl33::GL_DEPTH_BUFFER_BIT_V);
        gl_->UseProgram(prog_shadow_);
        gl_->UniformMatrix4fv(gl_->GetUniformLocation(prog_shadow_, "uLightMVP"), 1, gl33::GL_FALSE_V, light_mvp.m);
        gl_->Uniform1i(gl_->GetUniformLocation(prog_shadow_, "uInstanced"), 0);
        gl_->BindVertexArray(vao_mesh_);
        gl_->DrawElements(gl33::GL_TRIANGLES_V, mesh_index_count_, gl33::GL_UNSIGNED_INT_V, nullptr);
        if (inst_count_ > 0 && inst_index_count_ > 0 && gl_->DrawElementsInstanced) {
            gl_->Uniform1i(gl_->GetUniformLocation(prog_shadow_, "uInstanced"), 1);
            gl_->BindVertexArray(vao_inst_);
            gl_->DrawElementsInstanced(gl33::GL_TRIANGLES_V, inst_index_count_, gl33::GL_UNSIGNED_INT_V, nullptr, inst_count_);
            gl_->Uniform1i(gl_->GetUniformLocation(prog_shadow_, "uInstanced"), 0);
        }
    }

    gl_->BindFramebuffer(gl33::GL_FRAMEBUFFER_V, has_msaa_ ? msaa_fbo_ : fbo_);
    if (has_msaa_) gl_->Enable(gl33::GL_MULTISAMPLE_V);
    gl_->Enable(gl33::GL_LINE_SMOOTH_V);
    gl_->Enable(gl33::GL_SCISSOR_TEST_V);
    gl_->Viewport(0, 0, fbo_w_, fbo_h_);
    gl_->Scissor(0, 0, fbo_w_, fbo_h_);
    gl_->ClearColor(0.92f, 0.94f, 0.97f, 1.0f);
    gl_->Clear(gl33::GL_COLOR_BUFFER_BIT_V | gl33::GL_DEPTH_BUFFER_BIT_V);

    const float yaw = cam.yaw_deg * kPi / 180.0f;
    const float pitch = std::clamp(cam.pitch_deg, -85.0f, 85.0f) * kPi / 180.0f;
    const std::array<float, 3> iso_eye{
        cam.target_m[0] + cam.distance_m * std::cos(pitch) * std::cos(yaw),
        cam.target_m[1] + cam.distance_m * std::cos(pitch) * std::sin(yaw),
        cam.target_m[2] + cam.distance_m * std::sin(pitch),
    };

    if (layout == ViewportLayout::Single3D) {
        const float aspect = static_cast<float>(fbo_w_) / static_cast<float>(fbo_h_);
        const Mat4 proj = mat4_perspective(42.0f * kPi / 180.0f, aspect, 0.04f, 80.0f);
        const Mat4 view = mat4_look_at(iso_eye, cam.target_m, {0.0f, 0.0f, 1.0f});
        render_single_camera(mat4_mul(proj, view), iso_eye, model, shading, dark_canvas, show_wake, show_cog, cog_m,
                             has_solved_stress, section_cut, show_isosurface, show_velocity_vectors,
                             show_transform_gizmo, gizmo_anchor, active_gizmo_axis);
    } else {
        const int hw = std::max(1, fbo_w_ / 2);
        const int hh = std::max(1, fbo_h_ / 2);
        const float q_aspect = static_cast<float>(hw) / static_cast<float>(hh);
        const float half_span = std::max(0.35f, cam.distance_m * 0.58f);
        const Mat4 ortho_p = mat4_ortho(half_span * q_aspect, half_span, 0.05f, 50.0f);

        // Top-Left: TOP Ortho (+Z looking down, nose +X pointing up)
        gl_->Viewport(0, hh, hw - 1, hh);
        gl_->Scissor(0, hh, hw - 1, hh);
        const std::array<float, 3> top_eye{cam.target_m[0], cam.target_m[1], cam.target_m[2] + 6.0f};
        render_single_camera(mat4_mul(ortho_p, mat4_look_at(top_eye, cam.target_m, {1.0f, 0.0f, 0.0f})),
                             top_eye, model, shading, dark_canvas, show_wake, show_cog, cog_m, has_solved_stress, section_cut,
                             show_isosurface, show_velocity_vectors, show_transform_gizmo, gizmo_anchor, active_gizmo_axis);

        // Top-Right: SIDE Ortho (+Y looking towards aircraft)
        gl_->Viewport(hw + 1, hh, fbo_w_ - hw - 1, hh);
        gl_->Scissor(hw + 1, hh, fbo_w_ - hw - 1, hh);
        const std::array<float, 3> side_eye{cam.target_m[0], cam.target_m[1] + 6.0f, cam.target_m[2]};
        render_single_camera(mat4_mul(ortho_p, mat4_look_at(side_eye, cam.target_m, {0.0f, 0.0f, 1.0f})),
                             side_eye, model, shading, dark_canvas, show_wake, show_cog, cog_m, has_solved_stress, section_cut,
                             show_isosurface, show_velocity_vectors, show_transform_gizmo, gizmo_anchor, active_gizmo_axis);

        // Bottom-Left: FRONT Ortho (+X looking aft)
        gl_->Viewport(0, 0, hw - 1, hh - 1);
        gl_->Scissor(0, 0, hw - 1, hh - 1);
        const std::array<float, 3> front_eye{cam.target_m[0] + 6.0f, cam.target_m[1], cam.target_m[2]};
        render_single_camera(mat4_mul(ortho_p, mat4_look_at(front_eye, cam.target_m, {0.0f, 0.0f, 1.0f})),
                             front_eye, model, shading, dark_canvas, show_wake, show_cog, cog_m, has_solved_stress, section_cut,
                             show_isosurface, show_velocity_vectors, show_transform_gizmo, gizmo_anchor, active_gizmo_axis);

        // Bottom-Right: 3D ISO Perspective
        gl_->Viewport(hw + 1, 0, fbo_w_ - hw - 1, hh - 1);
        gl_->Scissor(hw + 1, 0, fbo_w_ - hw - 1, hh - 1);
        const Mat4 proj = mat4_perspective(42.0f * kPi / 180.0f, q_aspect, 0.04f, 80.0f);
        render_single_camera(mat4_mul(proj, mat4_look_at(iso_eye, cam.target_m, {0.0f, 0.0f, 1.0f})),
                             iso_eye, model, shading, dark_canvas, show_wake, show_cog, cog_m, has_solved_stress, section_cut,
                             show_isosurface, show_velocity_vectors, show_transform_gizmo, gizmo_anchor, active_gizmo_axis);
    }

    gl_->Disable(gl33::GL_SCISSOR_TEST_V);
    if (has_msaa_ && gl_->BlitFramebuffer) {
        gl_->BindFramebuffer(gl33::GL_READ_FRAMEBUFFER_V, msaa_fbo_);
        gl_->BindFramebuffer(gl33::GL_DRAW_FRAMEBUFFER_V, fbo_);
        gl_->BlitFramebuffer(0, 0, fbo_w_, fbo_h_, 0, 0, fbo_w_, fbo_h_,
                             gl33::GL_COLOR_BUFFER_BIT_V, gl33::GL_NEAREST_V);
    }
    gl_->BindFramebuffer(gl33::GL_FRAMEBUFFER_V, 0);
}

bool ViewportGL::read_fbo_rgba(int width, int height, std::vector<std::uint8_t> &out_rgba) {
    if (!gl_ || !fbo_ || width <= 0 || height <= 0) return false;
    gl_->BindFramebuffer(gl33::GL_FRAMEBUFFER_V, fbo_);
    out_rgba.resize(static_cast<std::size_t>(width) * height * 4);
    gl_->ReadPixels(0, 0, width, height, gl33::GL_RGBA_V, gl33::GL_UNSIGNED_BYTE_V, out_rgba.data());
    gl_->BindFramebuffer(gl33::GL_FRAMEBUFFER_V, 0);
    return true;
}

} // namespace aerolab
