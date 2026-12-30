#include "viewport_gl.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>

namespace aerolab {
namespace {

constexpr float kPi = std::numbers::pi_v<float>;

float eval_srgb_comp_to_lin(float c) {
    c = std::clamp(c, 0.0f, 1.0f);
    return (c <= 0.04045f) ? (c / 12.92f) : std::pow((c + 0.055f) / 1.055f, 2.4f);
}

std::array<float, 3> eval_stops(const float stops[][3], int n_stops, float t) {
    const float tc = std::clamp(t, 0.0f, 1.0f);
    const float scaled = tc * static_cast<float>(n_stops - 1);
    const int idx = std::min(n_stops - 2, std::max(0, static_cast<int>(std::floor(scaled))));
    const float f = scaled - static_cast<float>(idx);
    return {
        stops[idx][0] + (stops[idx + 1][0] - stops[idx][0]) * f,
        stops[idx][1] + (stops[idx + 1][1] - stops[idx][1]) * f,
        stops[idx][2] + (stops[idx + 1][2] - stops[idx][2]) * f,
    };
}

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

const char *kGbufVert = R"GLSL(
#version 330 core
layout (location = 0) in vec3 aPos;
layout (location = 1) in vec3 aNormal;
layout (location = 4) in vec4 aInstPosScale;
uniform mat4 uModel;
uniform mat4 uView;
uniform mat4 uVP;
uniform int uCutEnabled;
uniform vec4 uCutPlane;
uniform int uInstanced;
out vec3 vViewNormal;
void main() {
    vec3 lpos = (uInstanced == 1) ? (aPos * aInstPosScale.w + aInstPosScale.xyz) : aPos;
    gl_ClipDistance[0] = (uCutEnabled == 1) ? (dot(lpos, uCutPlane.xyz) + uCutPlane.w) : 1.0;
    vec4 wp = uModel * vec4(lpos, 1.0);
    vec3 wn = normalize(mat3(uModel) * aNormal);
    vViewNormal = normalize(mat3(uView) * wn);
    gl_Position = uVP * wp;
}
)GLSL";

const char *kGbufFrag = R"GLSL(
#version 330 core
in vec3 vViewNormal;
out vec4 FragColor;
void main() {
    vec3 n = normalize(vViewNormal);
    if (!gl_FrontFacing) n = -n;
    FragColor = vec4(n * 0.5 + 0.5, 1.0);
}
)GLSL";

const char *kSsaoFrag = R"GLSL(
#version 330 core
in vec2 vUv;
out vec4 FragColor;
uniform sampler2D uDepthTex;
uniform sampler2D uNormTex;
uniform mat4 uProj;
uniform mat4 uInvProj;
uniform float uRadius;
uniform vec2 uViewportOrigin;
uniform vec2 uViewportScale;

vec3 reconstruct_view_pos(vec2 tex_uv, float depth) {
    vec2 sub_uv = clamp((tex_uv - uViewportOrigin) / max(uViewportScale, vec2(1e-4)), 0.0, 1.0);
    vec4 ndc = vec4(sub_uv * 2.0 - 1.0, depth * 2.0 - 1.0, 1.0);
    vec4 vp = uInvProj * ndc;
    float denom = (vp.w >= 0.0) ? max(vp.w, 1e-6) : min(vp.w, -1e-6);
    return vp.xyz / denom;
}

void main() {
    float depth = texture(uDepthTex, vUv).r;
    if (depth >= 0.9999) {
        FragColor = vec4(1.0);
        return;
    }
    vec3 pos = reconstruct_view_pos(vUv, depth);
    vec3 n = normalize(texture(uNormTex, vUv).xyz * 2.0 - 1.0);

    // Deterministic per-pixel rotation angle from screen pixel coordinates
    float angle = fract(sin(dot(floor(gl_FragCoord.xy), vec2(12.9898, 78.233))) * 43758.5453) * 6.2831853;
    float ca = cos(angle), sa = sin(angle);
    vec3 rvec = vec3(ca, sa, 0.0);
    vec3 tangent = normalize(rvec - n * dot(rvec, n));
    vec3 bitangent = cross(n, tangent);
    mat3 tbn = mat3(tangent, bitangent, n);

    const vec3 kernel[16] = vec3[16](
        vec3( 0.04,  0.02, 0.14), vec3(-0.08,  0.06, 0.22),
        vec3( 0.12, -0.10, 0.28), vec3(-0.14, -0.14, 0.34),
        vec3( 0.24,  0.08, 0.32), vec3(-0.22,  0.20, 0.38),
        vec3( 0.06,  0.30, 0.42), vec3(-0.32, -0.06, 0.44),
        vec3( 0.38, -0.22, 0.48), vec3(-0.12, -0.36, 0.52),
        vec3( 0.26,  0.34, 0.58), vec3(-0.42,  0.26, 0.62),
        vec3( 0.52,  0.10, 0.66), vec3(-0.28, -0.44, 0.72),
        vec3( 0.18,  0.54, 0.76), vec3(-0.56, -0.32, 0.78)
    );

    float occ = 0.0;
    float bias = max(0.002, uRadius * 0.04);
    for (int i = 0; i < 16; ++i) {
        vec3 smp = pos + (tbn * kernel[i]) * uRadius;
        vec4 clip = uProj * vec4(smp, 1.0);
        vec2 sub_uv = (clip.xy / max(abs(clip.w), 1e-6)) * 0.5 + 0.5;
        vec2 tex_uv = uViewportOrigin + sub_uv * uViewportScale;
        if (tex_uv.x < uViewportOrigin.x || tex_uv.x > uViewportOrigin.x + uViewportScale.x ||
            tex_uv.y < uViewportOrigin.y || tex_uv.y > uViewportOrigin.y + uViewportScale.y) {
            continue;
        }
        float sd = texture(uDepthTex, tex_uv).r;
        if (sd >= 0.9999) continue;
        vec3 sview = reconstruct_view_pos(tex_uv, sd);
        float range_check = smoothstep(0.0, 1.0, uRadius / max(1e-4, abs(pos.z - sview.z)));
        occ += ((sview.z >= smp.z + bias) ? 1.0 : 0.0) * range_check;
    }
    float ao = clamp(1.0 - (occ / 16.0), 0.25, 1.0);
    FragColor = vec4(ao, ao, ao, 1.0);
}
)GLSL";

const char *kSsaoBlurFrag = R"GLSL(
#version 330 core
in vec2 vUv;
out vec4 FragColor;
uniform sampler2D uSsaoTex;
uniform sampler2D uDepthTex;
uniform vec2 uTexelSize;
void main() {
    float center_d = texture(uDepthTex, vUv).r;
    if (center_d >= 0.9999) {
        FragColor = vec4(1.0);
        return;
    }
    float sum = 0.0;
    float wsum = 0.0;
    for (int x = -1; x <= 2; ++x) {
        for (int y = -1; y <= 2; ++y) {
            vec2 off = vec2(float(x) - 0.5, float(y) - 0.5) * uTexelSize;
            float sd = texture(uDepthTex, vUv + off).r;
            float w = exp(-abs(sd - center_d) * 900.0);
            sum += texture(uSsaoTex, vUv + off).r * w;
            wsum += w;
        }
    }
    float ao = (wsum > 1e-4) ? (sum / wsum) : texture(uSsaoTex, vUv).r;
    FragColor = vec4(ao, ao, ao, 1.0);
}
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
uniform int uHasSsao;
uniform float uSsaoStrength;
uniform vec2 uFboSize;
uniform int uColormap;
uniform float uScalarMin;
uniform float uScalarMax;
uniform int uScalarValid;
uniform int uUnlitScientific;
uniform float uTranslucentAlpha;
uniform int uDisableClipRim;
uniform vec3 uCustomPbr;
uniform sampler2D uShadowMap;
uniform samplerCube uEnvCube;
uniform sampler2D uSsaoTex;
out vec4 FragColor;

const float PI = 3.14159265359;

vec3 srgb_to_linear(vec3 c) {
    vec3 cl = clamp(c, 0.0, 1.0);
    return mix(cl / 12.92, pow((cl + 0.055) / 1.055, vec3(2.4)), step(vec3(0.04045), cl));
}

vec3 linear_to_srgb(vec3 c) {
    vec3 cl = clamp(c, 0.0, 1.0);
    return mix(cl * 12.92, 1.055 * pow(cl, vec3(1.0 / 2.4)) - 0.055, step(vec3(0.0031308), cl));
}

vec3 aces_tonemap(vec3 x) {
    return clamp((x * (2.51 * x + 0.03)) / (x * (2.43 * x + 0.59) + 0.14), 0.0, 1.0);
}

vec3 sample_stops_5(vec3 s0, vec3 s1, vec3 s2, vec3 s3, vec3 s4, float t) {
    float sc = clamp(t, 0.0, 1.0) * 4.0;
    if (sc < 1.0) return mix(s0, s1, sc);
    if (sc < 2.0) return mix(s1, s2, sc - 1.0);
    if (sc < 3.0) return mix(s2, s3, sc - 2.0);
    return mix(s3, s4, sc - 3.0);
}

vec3 eval_paraview_colormap(float scalar_val) {
    if (isnan(scalar_val) || isinf(scalar_val) || !(scalar_val == scalar_val)) {
        return vec3(0.48, 0.48, 0.50);
    }
    float span = max(1e-8, uScalarMax - uScalarMin);
    float t = clamp((scalar_val - uScalarMin) / span, 0.0, 1.0);
    if (uColormap == 1) {
        // Viridis
        return sample_stops_5(
            vec3(0.267, 0.005, 0.329),
            vec3(0.229, 0.322, 0.545),
            vec3(0.128, 0.567, 0.551),
            vec3(0.369, 0.789, 0.383),
            vec3(0.993, 0.906, 0.144), t);
    }
    if (uColormap == 2) {
        // Plasma
        return sample_stops_5(
            vec3(0.050, 0.030, 0.528),
            vec3(0.494, 0.012, 0.658),
            vec3(0.798, 0.280, 0.470),
            vec3(0.973, 0.580, 0.254),
            vec3(0.940, 0.975, 0.131), t);
    }
    if (uColormap == 3) {
        // Turbo
        float sc = t * 6.0;
        vec3 c0 = vec3(0.190, 0.072, 0.232);
        vec3 c1 = vec3(0.276, 0.468, 0.937);
        vec3 c2 = vec3(0.110, 0.816, 0.686);
        vec3 c3 = vec3(0.643, 0.989, 0.234);
        vec3 c4 = vec3(0.986, 0.650, 0.149);
        vec3 c5 = vec3(0.868, 0.242, 0.033);
        vec3 c6 = vec3(0.479, 0.016, 0.010);
        if (sc < 1.0) return mix(c0, c1, sc);
        if (sc < 2.0) return mix(c1, c2, sc - 1.0);
        if (sc < 3.0) return mix(c2, c3, sc - 2.0);
        if (sc < 4.0) return mix(c3, c4, sc - 3.0);
        if (sc < 5.0) return mix(c4, c5, sc - 4.0);
        return mix(c5, c6, sc - 5.0);
    }
    // ParaView Cool-to-Warm (Moreland diverging)
    return sample_stops_5(
        vec3(0.230, 0.299, 0.754),
        vec3(0.553, 0.690, 0.996),
        vec3(0.865, 0.865, 0.865),
        vec3(0.957, 0.604, 0.486),
        vec3(0.706, 0.016, 0.150), t);
}

float eval_pcf_shadow(vec3 n, vec3 l1) {
    if (uHasShadowMap == 0 || uShadowPass != 0) return 1.0;
    vec3 proj = vLightPos.xyz / max(1e-4, vLightPos.w);
    proj = proj * 0.5 + 0.5;
    if (proj.z > 1.0 || proj.x < 0.0 || proj.x > 1.0 || proj.y < 0.0 || proj.y > 1.0) return 1.0;
    float bias = max(0.0022 * (1.0 - max(dot(n, l1), 0.0)), 0.0006);
    float texel = 1.0 / 1024.0;
    float lit = 0.0;
    for (int x = -1; x <= 1; ++x) {
        for (int y = -1; y <= 1; ++y) {
            float pcf_d = texture(uShadowMap, proj.xy + vec2(x, y) * texel).r;
            lit += (proj.z - bias <= pcf_d) ? 1.0 : 0.28;
        }
    }
    return lit / 9.0;
}

float ggx_ndf(float NoH, float roughness) {
    float a = roughness * roughness;
    float a2 = a * a;
    float d = NoH * NoH * (a2 - 1.0) + 1.0;
    return a2 / max(PI * d * d, 1e-6);
}

float smith_g1(float NoV, float k) {
    return NoV / max(NoV * (1.0 - k) + k, 1e-5);
}

vec3 eval_ggx_studio_pbr(vec3 base_srgb, vec3 N, vec3 V, bool is_glass, bool is_glow) {
    vec3 albedo = srgb_to_linear(base_srgb);
    float NoV = max(dot(N, V), 1e-4);
    vec3 R = reflect(-V, N);

    vec3 env_math_srgb = mix(vec3(0.50, 0.55, 0.63), vec3(0.95, 0.97, 1.0), 0.5 + 0.5 * R.z);
    float sb1 = smoothstep(0.55, 0.88, R.z) * smoothstep(-0.3, 0.5, R.x);
    float sb2 = smoothstep(0.60, 0.94, dot(R, normalize(vec3(-0.65, 0.55, 0.52))));
    env_math_srgb += vec3(0.92, 0.95, 1.0) * (0.65 * sb1 + 0.42 * sb2);
    vec3 env_srgb = (uHasEnvCube == 1) ? mix(env_math_srgb, texture(uEnvCube, R).rgb * 1.15, 0.72) : env_math_srgb;
    vec3 env_lin = srgb_to_linear(env_srgb);

    if (is_glow) {
        float rim = pow(1.0 - NoV, 3.0);
        vec3 col = mix(albedo, vec3(0.55, 0.90, 1.0), 0.42) + vec3(0.25, 0.55, 0.80) * (0.45 + 0.75 * rim);
        return linear_to_srgb(aces_tonemap(col));
    }

    float metallic = (uCustomPbr.x > 0.5)
                         ? clamp(uCustomPbr.y, 0.0, 1.0)
                         : smoothstep(0.22, 0.72, max(max(base_srgb.r, base_srgb.g), base_srgb.b)) * 0.62;
    float roughness = is_glass ? 0.06 : ((uCustomPbr.x > 0.5) ? clamp(uCustomPbr.z, 0.04, 0.98) : mix(0.44, 0.24, metallic));
    vec3 F0 = is_glass ? vec3(0.055) : mix(vec3(0.04), albedo, metallic);

    vec3 L1 = normalize(vec3(0.50, 0.38, 0.78));
    vec3 L2 = normalize(vec3(-0.68, -0.35, 0.48));
    float shadow = eval_pcf_shadow(N, L1);

    vec3 Lo = vec3(0.0);
    // Light 1 (Key light with PCF shadow)
    {
        vec3 H = normalize(L1 + V);
        float NoL = max(dot(N, L1), 0.0);
        float NoH = max(dot(N, H), 0.0);
        float HoV = max(dot(H, V), 0.0);
        float D = ggx_ndf(NoH, roughness);
        float k = (roughness + 1.0);
        k = (k * k) * 0.125;
        float G = smith_g1(NoV, k) * smith_g1(NoL, k);
        vec3 F = F0 + (1.0 - F0) * pow(1.0 - HoV, 5.0);
        vec3 kD = (vec3(1.0) - F) * (1.0 - metallic);
        vec3 spec = (D * G * F) / max(4.0 * NoV * NoL, 0.001);
        vec3 rad1 = vec3(2.25, 2.22, 2.15) * shadow;
        Lo += (kD * albedo / PI + spec) * rad1 * NoL;
    }
    // Light 2 (Studio cool fill)
    {
        vec3 H = normalize(L2 + V);
        float NoL = max(dot(N, L2), 0.0);
        float NoH = max(dot(N, H), 0.0);
        float HoV = max(dot(H, V), 0.0);
        float D = ggx_ndf(NoH, roughness);
        float k = (roughness + 1.0);
        k = (k * k) * 0.125;
        float G = smith_g1(NoV, k) * smith_g1(NoL, k);
        vec3 F = F0 + (1.0 - F0) * pow(1.0 - HoV, 5.0);
        vec3 kD = (vec3(1.0) - F) * (1.0 - metallic);
        vec3 spec = (D * G * F) / max(4.0 * NoV * NoL, 0.001);
        vec3 rad2 = vec3(0.75, 0.82, 0.94);
        Lo += (kD * albedo / PI + spec) * rad2 * NoL;
    }

    float ssao = 1.0;
    if (uHasSsao == 1 && uShadowPass == 0) {
        vec2 frag_uv = gl_FragCoord.xy / max(uFboSize, vec2(1.0));
        float raw_ao = texture(uSsaoTex, clamp(frag_uv, 0.0, 1.0)).r;
        ssao = mix(1.0, raw_ao, clamp(uSsaoStrength, 0.0, 1.0));
    }

    vec3 F_env = F0 + (max(vec3(1.0 - roughness), F0) - F0) * pow(1.0 - NoV, 5.0);
    vec3 kD_env = (vec3(1.0) - F_env) * (1.0 - metallic);
    float hemi = 0.5 + 0.5 * N.z;
    vec3 ambient_diff = kD_env * albedo * mix(vec3(0.24, 0.27, 0.32), vec3(0.64, 0.70, 0.78), hemi) * ssao;
    vec3 ambient_spec = env_lin * F_env * mix(0.65, 1.0, ssao) * (1.0 - 0.55 * roughness);

    vec3 hdr = Lo + ambient_diff + ambient_spec;
    return linear_to_srgb(aces_tonemap(hdr));
}

void main() {
    if (uShadowPass == 1) {
        float ao = exp(-vMirrorHeight * 2.2);
        FragColor = vec4(0.10, 0.14, 0.22, 0.16 * (0.45 + 0.55 * ao));
        return;
    }
    vec3 N = normalize(vNormal);
    bool interior_face = (!gl_FrontFacing && uShadowPass == 0);
    if (interior_face) {
        N = -N;
    }
    vec3 V = normalize(uEyePos - vWorldPos);

    bool is_scientific = (uShowCp == 1 || uShowCp == 2 || uShowCp == 4 || uShowCp == 5 || uShowCp == 6);
    if (is_scientific && uShadowPass == 0) {
        if ((uShowCp == 2 && uHasSolvedStress == 0) || uScalarValid == 0) {
            // Honest un-solved surface (no fabricated analytical stress gradient)
            vec3 neutral = eval_ggx_studio_pbr(vec3(0.58, 0.62, 0.68), N, V, false, false);
            FragColor = vec4(neutral, 1.0);
            return;
        }
        vec3 cmap = eval_paraview_colormap(vCp);
        if (uUnlitScientific == 0) {
            cmap = eval_ggx_studio_pbr(cmap, N, V, false, false);
        }
        if (uCutEnabled == 1 && uDisableClipRim == 0) {
            float cut_rim = 1.0 - smoothstep(0.0, 0.005, abs(vCutDist));
            cmap = mix(cmap, vec3(0.96, 0.48, 0.08), cut_rim * 0.85);
        }
        FragColor = vec4(clamp(cmap, 0.0, 1.0), 1.0);
        return;
    }

    vec3 base = vColor;
    if (interior_face && uCutEnabled == 1) {
        base = mix(base, vec3(0.24, 0.30, 0.38), 0.45);
    }
    bool is_glass = (uTranslucentAlpha < 0.98) || (vColor.b > 0.22 && (vColor.r + vColor.g) < 0.32 && vColor.b > vColor.r * 1.3);
    bool is_glow = (vColor.g > 0.72 && vColor.b > 0.85 && vColor.r < 0.35);
    vec3 lit = eval_ggx_studio_pbr(base, N, V, is_glass, is_glow);

    if (uShowCp == 3 && uShadowPass == 0) {
        vec3 refl = reflect(-V, N);
        float stripe_s = dot(refl, normalize(vec3(0.45, 0.72, 0.52)));
        float zebra = smoothstep(-0.08, 0.08, sin(stripe_s * 36.0));
        vec3 glossy = mix(vec3(0.08, 0.11, 0.16), vec3(0.95, 0.97, 1.0), zebra);
        lit = mix(glossy, lit, 0.16);
    }
    if (uCutEnabled == 1 && uShadowPass == 0 && uDisableClipRim == 0) {
        float cut_rim = 1.0 - smoothstep(0.0, 0.005, abs(vCutDist));
        lit = mix(lit, vec3(0.96, 0.48, 0.08), cut_rim * 0.88);
    }
    if (uShadowPass == 2) {
        float fade = exp(-vMirrorHeight * 2.8) * 0.22;
        FragColor = vec4(lit, fade);
        return;
    }
    float out_alpha = (uTranslucentAlpha < 0.98) ? clamp(uTranslucentAlpha + 0.30 * pow(1.0 - max(dot(N, V), 0.0), 3.0), 0.18, 0.92) : 1.0;
    FragColor = vec4(clamp(lit, 0.0, 1.0), out_alpha);
}
)GLSL";

const char *kCapVert = R"GLSL(
#version 330 core
layout (location = 0) in vec3 aPos;
uniform mat4 uModel;
uniform mat4 uVP;
out vec3 vLocalPos;
void main() {
    vLocalPos = aPos;
    gl_Position = uVP * uModel * vec4(aPos, 1.0);
}
)GLSL";

const char *kCapFrag = R"GLSL(
#version 330 core
in vec3 vLocalPos;
out vec4 FragColor;
void main() {
    float coord = (vLocalPos.x + vLocalPos.y + vLocalPos.z) * 190.0;
    float stripe = smoothstep(0.65, 0.92, abs(sin(coord)));
    vec3 hatch_col = mix(vec3(0.84, 0.56, 0.30), vec3(0.32, 0.22, 0.16), stripe * 0.72);
    FragColor = vec4(hatch_col, 1.0);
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

std::array<float, 3> eval_scientific_colormap(ColormapPreset preset, float t_norm) {
    const float t = std::clamp(t_norm, 0.0f, 1.0f);
    if (preset == ColormapPreset::Viridis) {
        static constexpr float kStops[5][3] = {
            {0.267f, 0.005f, 0.329f},
            {0.229f, 0.322f, 0.545f},
            {0.128f, 0.567f, 0.551f},
            {0.369f, 0.789f, 0.383f},
            {0.993f, 0.906f, 0.144f},
        };
        return eval_stops(kStops, 5, t);
    }
    if (preset == ColormapPreset::Plasma) {
        static constexpr float kStops[5][3] = {
            {0.050f, 0.030f, 0.528f},
            {0.494f, 0.012f, 0.658f},
            {0.798f, 0.280f, 0.470f},
            {0.973f, 0.580f, 0.254f},
            {0.940f, 0.975f, 0.131f},
        };
        return eval_stops(kStops, 5, t);
    }
    if (preset == ColormapPreset::Turbo) {
        static constexpr float kStops[7][3] = {
            {0.190f, 0.072f, 0.232f},
            {0.276f, 0.468f, 0.937f},
            {0.110f, 0.816f, 0.686f},
            {0.643f, 0.989f, 0.234f},
            {0.986f, 0.650f, 0.149f},
            {0.868f, 0.242f, 0.033f},
            {0.479f, 0.016f, 0.010f},
        };
        return eval_stops(kStops, 7, t);
    }
    static constexpr float kCoolWarm[5][3] = {
        {0.230f, 0.299f, 0.754f},
        {0.553f, 0.690f, 0.996f},
        {0.865f, 0.865f, 0.865f},
        {0.957f, 0.604f, 0.486f},
        {0.706f, 0.016f, 0.150f},
    };
    return eval_stops(kCoolWarm, 5, t);
}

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

Mat4 mat4_inverse(const Mat4 &m) {
    float inv[16]{};
    const float *a = m.m;
    inv[0] = a[5]*a[10]*a[15] - a[5]*a[11]*a[14] - a[9]*a[6]*a[15] + a[9]*a[7]*a[14] + a[13]*a[6]*a[11] - a[13]*a[7]*a[10];
    inv[4] = -a[4]*a[10]*a[15] + a[4]*a[11]*a[14] + a[8]*a[6]*a[15] - a[8]*a[7]*a[14] - a[12]*a[6]*a[11] + a[12]*a[7]*a[10];
    inv[8] = a[4]*a[9]*a[15] - a[4]*a[11]*a[13] - a[8]*a[5]*a[15] + a[8]*a[7]*a[13] + a[12]*a[5]*a[11] - a[12]*a[7]*a[9];
    inv[12] = -a[4]*a[9]*a[14] + a[4]*a[10]*a[13] + a[8]*a[5]*a[14] - a[8]*a[6]*a[13] - a[12]*a[5]*a[10] + a[12]*a[6]*a[9];
    inv[1] = -a[1]*a[10]*a[15] + a[1]*a[11]*a[14] + a[9]*a[2]*a[15] - a[9]*a[3]*a[14] - a[13]*a[2]*a[11] + a[13]*a[3]*a[10];
    inv[5] = a[0]*a[10]*a[15] - a[0]*a[11]*a[14] - a[8]*a[2]*a[15] + a[8]*a[3]*a[14] + a[12]*a[2]*a[11] - a[12]*a[3]*a[10];
    inv[9] = -a[0]*a[9]*a[15] + a[0]*a[11]*a[13] + a[8]*a[1]*a[15] - a[8]*a[3]*a[13] - a[12]*a[1]*a[11] + a[12]*a[3]*a[9];
    inv[13] = a[0]*a[9]*a[14] - a[0]*a[10]*a[13] - a[8]*a[1]*a[14] + a[8]*a[2]*a[13] + a[12]*a[1]*a[10] - a[12]*a[2]*a[9];
    inv[2] = a[1]*a[6]*a[15] - a[1]*a[7]*a[14] - a[5]*a[2]*a[15] + a[5]*a[3]*a[14] + a[13]*a[2]*a[7] - a[13]*a[3]*a[6];
    inv[6] = -a[0]*a[6]*a[15] + a[0]*a[7]*a[14] + a[4]*a[2]*a[15] - a[4]*a[3]*a[14] - a[12]*a[2]*a[7] + a[12]*a[3]*a[6];
    inv[10] = a[0]*a[5]*a[15] - a[0]*a[7]*a[13] - a[4]*a[1]*a[15] + a[4]*a[3]*a[13] + a[12]*a[1]*a[7] - a[12]*a[3]*a[5];
    inv[14] = -a[0]*a[5]*a[14] + a[0]*a[6]*a[13] + a[4]*a[1]*a[14] - a[4]*a[2]*a[13] - a[12]*a[1]*a[6] + a[12]*a[2]*a[5];
    inv[3] = -a[1]*a[6]*a[11] + a[1]*a[7]*a[10] + a[5]*a[2]*a[11] - a[5]*a[3]*a[10] - a[9]*a[2]*a[7] + a[9]*a[3]*a[6];
    inv[7] = a[0]*a[6]*a[11] - a[0]*a[7]*a[10] - a[4]*a[2]*a[11] + a[4]*a[3]*a[10] + a[8]*a[2]*a[7] - a[8]*a[3]*a[6];
    inv[11] = -a[0]*a[5]*a[11] + a[0]*a[7]*a[9] + a[4]*a[1]*a[11] - a[4]*a[3]*a[9] - a[8]*a[1]*a[7] + a[8]*a[3]*a[5];
    inv[15] = a[0]*a[5]*a[10] - a[0]*a[6]*a[9] - a[4]*a[1]*a[10] + a[4]*a[2]*a[9] + a[8]*a[1]*a[6] - a[8]*a[2]*a[5];
    float det = a[0]*inv[0] + a[1]*inv[4] + a[2]*inv[8] + a[3]*inv[12];
    if (std::abs(det) < 1e-12f) return mat4_identity();
    det = 1.0f / det;
    Mat4 out{};
    for (int i = 0; i < 16; ++i) out.m[i] = inv[i] * det;
    return out;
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

std::array<float, 3> compute_camera_eye(const CameraOrbitState &cam) {
    const float yaw = cam.yaw_deg * kPi / 180.0f;
    const float pitch = std::clamp(cam.pitch_deg, -89.0f, 89.0f) * kPi / 180.0f;
    return {
        cam.target_m[0] + cam.distance_m * std::cos(pitch) * std::cos(yaw),
        cam.target_m[1] + cam.distance_m * std::cos(pitch) * std::sin(yaw),
        cam.target_m[2] + cam.distance_m * std::sin(pitch),
    };
}

Mat4 build_camera_proj(int width, int height, const CameraOrbitState &cam, bool perspective) {
    const float aspect = static_cast<float>(std::max(1, width)) / static_cast<float>(std::max(1, height));
    if (perspective) {
        return mat4_perspective(42.0f * kPi / 180.0f, aspect, 0.04f, 80.0f);
    }
    const float half_h = std::max(0.08f, cam.distance_m * std::tan(21.0f * kPi / 180.0f));
    return mat4_ortho(half_h * aspect, half_h, -60.0f, 120.0f);
}

Mat4 build_camera_view(const CameraOrbitState &cam) {
    return mat4_look_at(compute_camera_eye(cam), cam.target_m, {0.0f, 0.0f, 1.0f});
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
    prog_gbuf_ = compile_program(gl_, kGbufVert, kGbufFrag);
    prog_ssao_ = compile_program(gl_, kSkyVert, kSsaoFrag);
    prog_ssao_blur_ = compile_program(gl_, kSkyVert, kSsaoBlurFrag);
    prog_cap_ = compile_program(gl_, kCapVert, kCapFrag);
    if (!prog_sky_ || !prog_mesh_ || !prog_line_) return false;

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
    gl_->GenBuffers(1, &ebo_trans_);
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
    if (ebo_trans_) gl_->DeleteBuffers(1, &ebo_trans_);
    vao_iso_ = vbo_iso_ = ebo_iso_ = vao_vec_ = vbo_vec_ = ebo_trans_ = 0;
    if (gbuf_fbo_) gl_->DeleteFramebuffers(1, &gbuf_fbo_);
    if (gbuf_norm_tex_) gl_->DeleteTextures(1, &gbuf_norm_tex_);
    if (gbuf_depth_tex_) gl_->DeleteTextures(1, &gbuf_depth_tex_);
    if (ssao_fbo_) gl_->DeleteFramebuffers(1, &ssao_fbo_);
    if (ssao_raw_tex_) gl_->DeleteTextures(1, &ssao_raw_tex_);
    if (ssao_blur_fbo_) gl_->DeleteFramebuffers(1, &ssao_blur_fbo_);
    if (ssao_blur_tex_) gl_->DeleteTextures(1, &ssao_blur_tex_);
    gbuf_fbo_ = gbuf_norm_tex_ = gbuf_depth_tex_ = ssao_fbo_ = ssao_raw_tex_ = ssao_blur_fbo_ = ssao_blur_tex_ = 0;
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
    if (prog_gbuf_) gl_->DeleteProgram(prog_gbuf_);
    if (prog_ssao_) gl_->DeleteProgram(prog_ssao_);
    if (prog_ssao_blur_) gl_->DeleteProgram(prog_ssao_blur_);
    if (prog_cap_) gl_->DeleteProgram(prog_cap_);
    if (shadow_fbo_) gl_->DeleteFramebuffers(1, &shadow_fbo_);
    if (shadow_depth_tex_) gl_->DeleteTextures(1, &shadow_depth_tex_);
    if (env_cubemap_tex_) gl_->DeleteTextures(1, &env_cubemap_tex_);
    shadow_fbo_ = shadow_depth_tex_ = env_cubemap_tex_ = prog_shadow_ = prog_gbuf_ = prog_ssao_ = prog_ssao_blur_ = prog_cap_ = 0;
    has_shadow_map_ = false;
    if (vao_inst_) gl_->DeleteVertexArrays(1, &vao_inst_);
    if (vbo_inst_) gl_->DeleteBuffers(1, &vbo_inst_);
    if (ebo_inst_) gl_->DeleteBuffers(1, &ebo_inst_);
    if (vbo_inst_data_) gl_->DeleteBuffers(1, &vbo_inst_data_);
    vao_inst_ = vbo_inst_ = ebo_inst_ = vbo_inst_data_ = 0;
    inst_index_count_ = inst_count_ = 0;
    msaa_fbo_ = msaa_color_rb_ = msaa_depth_rb_ = fbo_ = color_tex_ = depth_rb_ = prog_sky_ = prog_mesh_ = prog_line_ = 0;
    has_msaa_ = false;
    configured_msaa_ = -1;
    active_msaa_samples_ = 0;
    ssao_active_ = false;
    gl_ = nullptr;
}

void ViewportGL::ensure_fbo(int width, int height, int requested_msaa, bool need_ssao) {
    const int req_samples = (requested_msaa >= 4) ? 4 : ((requested_msaa >= 2) ? 2 : 0);
    const int w = std::max(1, width);
    const int h = std::max(1, height);
    const int sw = std::max(1, w / 2);
    const int sh = std::max(1, h / 2);

    const bool rebuild_main = (w != fbo_w_ || h != fbo_h_ || req_samples != configured_msaa_ || fbo_ == 0);
    if (rebuild_main) {
        if (msaa_fbo_) gl_->DeleteFramebuffers(1, &msaa_fbo_);
        if (msaa_color_rb_) gl_->DeleteRenderbuffers(1, &msaa_color_rb_);
        if (msaa_depth_rb_) gl_->DeleteRenderbuffers(1, &msaa_depth_rb_);
        if (fbo_) gl_->DeleteFramebuffers(1, &fbo_);
        if (color_tex_) gl_->DeleteTextures(1, &color_tex_);
        if (depth_rb_) gl_->DeleteRenderbuffers(1, &depth_rb_);
        msaa_fbo_ = msaa_color_rb_ = msaa_depth_rb_ = fbo_ = color_tex_ = depth_rb_ = 0;
        has_msaa_ = false;
        active_msaa_samples_ = 0;
        configured_msaa_ = req_samples;
        fbo_w_ = w;
        fbo_h_ = h;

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
        gl_->RenderbufferStorage(gl33::GL_RENDERBUFFER_V, gl33::GL_DEPTH24_STENCIL8_V, fbo_w_, fbo_h_);
        gl_->FramebufferRenderbuffer(gl33::GL_FRAMEBUFFER_V, gl33::GL_DEPTH_STENCIL_ATTACHMENT_V, gl33::GL_RENDERBUFFER_V, depth_rb_);

        if (req_samples > 0 && gl_->RenderbufferStorageMultisample && gl_->BlitFramebuffer) {
            gl_->GenFramebuffers(1, &msaa_fbo_);
            gl_->BindFramebuffer(gl33::GL_FRAMEBUFFER_V, msaa_fbo_);
            gl_->GenRenderbuffers(1, &msaa_color_rb_);
            gl_->BindRenderbuffer(gl33::GL_RENDERBUFFER_V, msaa_color_rb_);
            gl_->RenderbufferStorageMultisample(gl33::GL_RENDERBUFFER_V, req_samples, gl33::GL_RGBA8_V, fbo_w_, fbo_h_);
            gl_->FramebufferRenderbuffer(gl33::GL_FRAMEBUFFER_V, gl33::GL_COLOR_ATTACHMENT0_V, gl33::GL_RENDERBUFFER_V, msaa_color_rb_);

            gl_->GenRenderbuffers(1, &msaa_depth_rb_);
            gl_->BindRenderbuffer(gl33::GL_RENDERBUFFER_V, msaa_depth_rb_);
            gl_->RenderbufferStorageMultisample(gl33::GL_RENDERBUFFER_V, req_samples, gl33::GL_DEPTH24_STENCIL8_V, fbo_w_, fbo_h_);
            gl_->FramebufferRenderbuffer(gl33::GL_FRAMEBUFFER_V, gl33::GL_DEPTH_STENCIL_ATTACHMENT_V, gl33::GL_RENDERBUFFER_V, msaa_depth_rb_);

            if (gl_->CheckFramebufferStatus(gl33::GL_FRAMEBUFFER_V) == gl33::GL_FRAMEBUFFER_COMPLETE_V) {
                has_msaa_ = true;
                active_msaa_samples_ = req_samples;
                if (gl_->GetIntegerv) {
                    gl33::GLint q_samples = req_samples;
                    gl_->GetIntegerv(gl33::GL_SAMPLES_V, &q_samples);
                    if (q_samples > 0) active_msaa_samples_ = q_samples;
                }
            } else {
                gl_->DeleteFramebuffers(1, &msaa_fbo_);
                gl_->DeleteRenderbuffers(1, &msaa_color_rb_);
                gl_->DeleteRenderbuffers(1, &msaa_depth_rb_);
                msaa_fbo_ = msaa_color_rb_ = msaa_depth_rb_ = 0;
            }
        }
    }

    const bool rebuild_ssao = need_ssao && (sw != ssao_w_ || sh != ssao_h_ || gbuf_fbo_ == 0);
    if (!need_ssao && gbuf_fbo_ != 0) {
        gl_->DeleteFramebuffers(1, &gbuf_fbo_);
        gl_->DeleteTextures(1, &gbuf_norm_tex_);
        gl_->DeleteTextures(1, &gbuf_depth_tex_);
        gl_->DeleteFramebuffers(1, &ssao_fbo_);
        gl_->DeleteTextures(1, &ssao_raw_tex_);
        gl_->DeleteFramebuffers(1, &ssao_blur_fbo_);
        gl_->DeleteTextures(1, &ssao_blur_tex_);
        gbuf_fbo_ = gbuf_norm_tex_ = gbuf_depth_tex_ = ssao_fbo_ = ssao_raw_tex_ = ssao_blur_fbo_ = ssao_blur_tex_ = 0;
        ssao_w_ = ssao_h_ = 0;
        ssao_active_ = false;
    } else if (rebuild_ssao && prog_gbuf_ && prog_ssao_ && prog_ssao_blur_) {
        if (gbuf_fbo_) gl_->DeleteFramebuffers(1, &gbuf_fbo_);
        if (gbuf_norm_tex_) gl_->DeleteTextures(1, &gbuf_norm_tex_);
        if (gbuf_depth_tex_) gl_->DeleteTextures(1, &gbuf_depth_tex_);
        if (ssao_fbo_) gl_->DeleteFramebuffers(1, &ssao_fbo_);
        if (ssao_raw_tex_) gl_->DeleteTextures(1, &ssao_raw_tex_);
        if (ssao_blur_fbo_) gl_->DeleteFramebuffers(1, &ssao_blur_fbo_);
        if (ssao_blur_tex_) gl_->DeleteTextures(1, &ssao_blur_tex_);
        ssao_w_ = sw;
        ssao_h_ = sh;

        gl_->GenFramebuffers(1, &gbuf_fbo_);
        gl_->BindFramebuffer(gl33::GL_FRAMEBUFFER_V, gbuf_fbo_);
        gl_->GenTextures(1, &gbuf_norm_tex_);
        gl_->BindTexture(gl33::GL_TEXTURE_2D_V, gbuf_norm_tex_);
        gl_->TexImage2D(gl33::GL_TEXTURE_2D_V, 0, gl33::GL_RGBA8_V, ssao_w_, ssao_h_, 0, gl33::GL_RGBA_V, gl33::GL_UNSIGNED_BYTE_V, nullptr);
        gl_->TexParameteri(gl33::GL_TEXTURE_2D_V, gl33::GL_TEXTURE_MIN_FILTER_V, gl33::GL_NEAREST_V);
        gl_->TexParameteri(gl33::GL_TEXTURE_2D_V, gl33::GL_TEXTURE_MAG_FILTER_V, gl33::GL_NEAREST_V);
        gl_->TexParameteri(gl33::GL_TEXTURE_2D_V, gl33::GL_TEXTURE_WRAP_S_V, gl33::GL_CLAMP_TO_EDGE_V);
        gl_->TexParameteri(gl33::GL_TEXTURE_2D_V, gl33::GL_TEXTURE_WRAP_T_V, gl33::GL_CLAMP_TO_EDGE_V);
        gl_->FramebufferTexture2D(gl33::GL_FRAMEBUFFER_V, gl33::GL_COLOR_ATTACHMENT0_V, gl33::GL_TEXTURE_2D_V, gbuf_norm_tex_, 0);

        gl_->GenTextures(1, &gbuf_depth_tex_);
        gl_->BindTexture(gl33::GL_TEXTURE_2D_V, gbuf_depth_tex_);
        gl_->TexImage2D(gl33::GL_TEXTURE_2D_V, 0, gl33::GL_DEPTH_COMPONENT24_V, ssao_w_, ssao_h_, 0,
                        gl33::GL_DEPTH_COMPONENT_V, gl33::GL_FLOAT_V, nullptr);
        gl_->TexParameteri(gl33::GL_TEXTURE_2D_V, gl33::GL_TEXTURE_MIN_FILTER_V, gl33::GL_NEAREST_V);
        gl_->TexParameteri(gl33::GL_TEXTURE_2D_V, gl33::GL_TEXTURE_MAG_FILTER_V, gl33::GL_NEAREST_V);
        gl_->TexParameteri(gl33::GL_TEXTURE_2D_V, gl33::GL_TEXTURE_WRAP_S_V, gl33::GL_CLAMP_TO_EDGE_V);
        gl_->TexParameteri(gl33::GL_TEXTURE_2D_V, gl33::GL_TEXTURE_WRAP_T_V, gl33::GL_CLAMP_TO_EDGE_V);
        gl_->FramebufferTexture2D(gl33::GL_FRAMEBUFFER_V, gl33::GL_DEPTH_ATTACHMENT_V, gl33::GL_TEXTURE_2D_V, gbuf_depth_tex_, 0);
        const bool g_ok = (gl_->CheckFramebufferStatus(gl33::GL_FRAMEBUFFER_V) == gl33::GL_FRAMEBUFFER_COMPLETE_V);

        gl_->GenFramebuffers(1, &ssao_fbo_);
        gl_->BindFramebuffer(gl33::GL_FRAMEBUFFER_V, ssao_fbo_);
        gl_->GenTextures(1, &ssao_raw_tex_);
        gl_->BindTexture(gl33::GL_TEXTURE_2D_V, ssao_raw_tex_);
        gl_->TexImage2D(gl33::GL_TEXTURE_2D_V, 0, gl33::GL_RGBA8_V, ssao_w_, ssao_h_, 0, gl33::GL_RGBA_V, gl33::GL_UNSIGNED_BYTE_V, nullptr);
        gl_->TexParameteri(gl33::GL_TEXTURE_2D_V, gl33::GL_TEXTURE_MIN_FILTER_V, gl33::GL_LINEAR_V);
        gl_->TexParameteri(gl33::GL_TEXTURE_2D_V, gl33::GL_TEXTURE_MAG_FILTER_V, gl33::GL_LINEAR_V);
        gl_->TexParameteri(gl33::GL_TEXTURE_2D_V, gl33::GL_TEXTURE_WRAP_S_V, gl33::GL_CLAMP_TO_EDGE_V);
        gl_->TexParameteri(gl33::GL_TEXTURE_2D_V, gl33::GL_TEXTURE_WRAP_T_V, gl33::GL_CLAMP_TO_EDGE_V);
        gl_->FramebufferTexture2D(gl33::GL_FRAMEBUFFER_V, gl33::GL_COLOR_ATTACHMENT0_V, gl33::GL_TEXTURE_2D_V, ssao_raw_tex_, 0);
        const bool s_ok = (gl_->CheckFramebufferStatus(gl33::GL_FRAMEBUFFER_V) == gl33::GL_FRAMEBUFFER_COMPLETE_V);

        gl_->GenFramebuffers(1, &ssao_blur_fbo_);
        gl_->BindFramebuffer(gl33::GL_FRAMEBUFFER_V, ssao_blur_fbo_);
        gl_->GenTextures(1, &ssao_blur_tex_);
        gl_->BindTexture(gl33::GL_TEXTURE_2D_V, ssao_blur_tex_);
        gl_->TexImage2D(gl33::GL_TEXTURE_2D_V, 0, gl33::GL_RGBA8_V, ssao_w_, ssao_h_, 0, gl33::GL_RGBA_V, gl33::GL_UNSIGNED_BYTE_V, nullptr);
        gl_->TexParameteri(gl33::GL_TEXTURE_2D_V, gl33::GL_TEXTURE_MIN_FILTER_V, gl33::GL_LINEAR_V);
        gl_->TexParameteri(gl33::GL_TEXTURE_2D_V, gl33::GL_TEXTURE_MAG_FILTER_V, gl33::GL_LINEAR_V);
        gl_->TexParameteri(gl33::GL_TEXTURE_2D_V, gl33::GL_TEXTURE_WRAP_S_V, gl33::GL_CLAMP_TO_EDGE_V);
        gl_->TexParameteri(gl33::GL_TEXTURE_2D_V, gl33::GL_TEXTURE_WRAP_T_V, gl33::GL_CLAMP_TO_EDGE_V);
        gl_->FramebufferTexture2D(gl33::GL_FRAMEBUFFER_V, gl33::GL_COLOR_ATTACHMENT0_V, gl33::GL_TEXTURE_2D_V, ssao_blur_tex_, 0);
        const bool b_ok = (gl_->CheckFramebufferStatus(gl33::GL_FRAMEBUFFER_V) == gl33::GL_FRAMEBUFFER_COMPLETE_V);
        ssao_active_ = (g_ok && s_ok && b_ok);
    } else if (need_ssao && gbuf_fbo_ != 0) {
        ssao_active_ = true;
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

void ViewportGL::set_hidden_solids(const std::set<std::uint32_t> &hidden_solids) {
    if (hidden_solids_ == hidden_solids) return;
    hidden_solids_ = hidden_solids;
    rebuild_visibility_indices();
}

void ViewportGL::rebuild_visibility_indices() {
    if (!gl_ || !vao_mesh_) return;
    const std::size_t n_tris = cached_indices_.size() / 3;
    const bool has_solid_filter = !hidden_solids_.empty() && cached_tri_solid_ids_.size() == n_tris;
    const bool has_trans_flags = (cached_tri_translucent_flags_.size() == n_tris);

    auto upload_ebo = [&](gl33::GLuint buf, std::size_t &cap_bytes, const std::vector<std::uint32_t> &idx) {
        gl_->BindBuffer(gl33::GL_ELEMENT_ARRAY_BUFFER_V, buf);
        const std::size_t bytes = idx.size() * sizeof(std::uint32_t);
        if (bytes == 0) {
            if (cap_bytes != 0) {
                gl_->BufferData(gl33::GL_ELEMENT_ARRAY_BUFFER_V, 0, nullptr, gl33::GL_DYNAMIC_DRAW_V);
                cap_bytes = 0;
            }
            return;
        }
        if (gl_->BufferSubData && bytes <= cap_bytes && cap_bytes <= bytes * 4) {
            gl_->BufferSubData(gl33::GL_ELEMENT_ARRAY_BUFFER_V, 0, static_cast<gl33::GLsizeiptr>(bytes), idx.data());
        } else {
            gl_->BufferData(gl33::GL_ELEMENT_ARRAY_BUFFER_V, static_cast<gl33::GLsizeiptr>(bytes), idx.data(), gl33::GL_DYNAMIC_DRAW_V);
            cap_bytes = bytes;
        }
    };

    gl_->BindVertexArray(vao_mesh_);
    if (!has_solid_filter && !has_trans_flags) {
        upload_ebo(ebo_mesh_, cap_mesh_i_, cached_indices_);
        mesh_index_count_ = static_cast<gl33::GLsizei>(cached_indices_.size());
        trans_index_count_ = 0;
        return;
    }

    std::vector<std::uint32_t> opaque_idx;
    std::vector<std::uint32_t> trans_idx;
    opaque_idx.reserve(cached_indices_.size());
    for (std::size_t t = 0; t < n_tris; ++t) {
        if (has_solid_filter && hidden_solids_.count(cached_tri_solid_ids_[t]) != 0) {
            continue;
        }
        const bool is_tr = has_trans_flags && (cached_tri_translucent_flags_[t] != 0);
        auto &dst = is_tr ? trans_idx : opaque_idx;
        dst.push_back(cached_indices_[3 * t + 0]);
        dst.push_back(cached_indices_[3 * t + 1]);
        dst.push_back(cached_indices_[3 * t + 2]);
    }
    upload_ebo(ebo_mesh_, cap_mesh_i_, opaque_idx);
    mesh_index_count_ = static_cast<gl33::GLsizei>(opaque_idx.size());
    upload_ebo(ebo_trans_, cap_trans_i_, trans_idx);
    trans_index_count_ = static_cast<gl33::GLsizei>(trans_idx.size());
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
    cached_indices_ = scene.indices;
    cached_tri_solid_ids_ = scene.tri_solid_ids;
    cached_tri_translucent_flags_ = scene.tri_translucent_flags;
    custom_translucent_alpha_ = std::clamp(scene.custom_translucent_alpha, 0.08f, 0.96f);
    custom_pbr_enabled_ = scene.has_custom_pbr;
    custom_pbr_metallic_ = std::clamp(scene.custom_pbr_metallic, 0.0f, 1.0f);
    custom_pbr_roughness_ = std::clamp(scene.custom_pbr_roughness, 0.04f, 0.98f);
    rebuild_visibility_indices();

    upload_buf(gl33::GL_ARRAY_BUFFER_V, vbo_edges_, cap_edges_,
               scene.cad_edges.size() * sizeof(EdgeVertex),
               scene.cad_edges.empty() ? nullptr : scene.cad_edges.data(), gl33::GL_DYNAMIC_DRAW_V);
    edge_vert_count_ = static_cast<gl33::GLsizei>(scene.cad_edges.size());
    solid_edge_offsets_ = scene.solid_edge_offsets;
    solid_edge_offsets_.push_back(scene.cad_edges.size());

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

void ViewportGL::render_ssao_pass(const Mat4 &vp, const Mat4 &proj, const Mat4 &view, const Mat4 &model,
                                  const SectionCutState &section_cut, const GraphicsSettings &gcfg,
                                  int vp_x, int vp_y, int vp_w, int vp_h) {
    if (!ssao_active_ || (mesh_index_count_ <= 0 && inst_count_ <= 0)) return;
    const int hx = std::max(0, (vp_x * ssao_w_) / std::max(1, fbo_w_));
    const int hy = std::max(0, (vp_y * ssao_h_) / std::max(1, fbo_h_));
    const int hw = std::max(1, (vp_w * ssao_w_) / std::max(1, fbo_w_));
    const int hh = std::max(1, (vp_h * ssao_h_) / std::max(1, fbo_h_));
    const std::array<float, 4> cut_plane = section_cut.plane_equation();

    // Step 1: Half-res view-normal + depth pre-pass
    gl_->BindFramebuffer(gl33::GL_FRAMEBUFFER_V, gbuf_fbo_);
    gl_->Viewport(hx, hy, hw, hh);
    gl_->Scissor(hx, hy, hw, hh);
    gl_->Enable(gl33::GL_SCISSOR_TEST_V);
    gl_->Enable(gl33::GL_DEPTH_TEST_V);
    gl_->DepthMask(gl33::GL_TRUE_V);
    gl_->DepthFunc(gl33::GL_LESS_V);
    gl_->ClearColor(0.5f, 0.5f, 1.0f, 1.0f);
    gl_->Clear(gl33::GL_COLOR_BUFFER_BIT_V | gl33::GL_DEPTH_BUFFER_BIT_V);
    if (section_cut.enabled) gl_->Enable(gl33::GL_CLIP_DISTANCE0_V);
    else gl_->Disable(gl33::GL_CLIP_DISTANCE0_V);

    gl_->UseProgram(prog_gbuf_);
    gl_->UniformMatrix4fv(gl_->GetUniformLocation(prog_gbuf_, "uModel"), 1, gl33::GL_FALSE_V, model.m);
    gl_->UniformMatrix4fv(gl_->GetUniformLocation(prog_gbuf_, "uView"), 1, gl33::GL_FALSE_V, view.m);
    gl_->UniformMatrix4fv(gl_->GetUniformLocation(prog_gbuf_, "uVP"), 1, gl33::GL_FALSE_V, vp.m);
    gl_->Uniform1i(gl_->GetUniformLocation(prog_gbuf_, "uCutEnabled"), section_cut.enabled ? 1 : 0);
    gl_->Uniform4fv(gl_->GetUniformLocation(prog_gbuf_, "uCutPlane"), 1, cut_plane.data());
    if (mesh_index_count_ > 0) {
        gl_->Uniform1i(gl_->GetUniformLocation(prog_gbuf_, "uInstanced"), 0);
        gl_->BindVertexArray(vao_mesh_);
        gl_->BindBuffer(gl33::GL_ELEMENT_ARRAY_BUFFER_V, ebo_mesh_);
        gl_->DrawElements(gl33::GL_TRIANGLES_V, mesh_index_count_, gl33::GL_UNSIGNED_INT_V, nullptr);
    }
    if (inst_count_ > 0 && inst_index_count_ > 0 && gl_->DrawElementsInstanced) {
        gl_->Uniform1i(gl_->GetUniformLocation(prog_gbuf_, "uInstanced"), 1);
        gl_->BindVertexArray(vao_inst_);
        gl_->DrawElementsInstanced(gl33::GL_TRIANGLES_V, inst_index_count_, gl33::GL_UNSIGNED_INT_V, nullptr, inst_count_);
        gl_->Uniform1i(gl_->GetUniformLocation(prog_gbuf_, "uInstanced"), 0);
    }
    gl_->Disable(gl33::GL_CLIP_DISTANCE0_V);

    // Step 2: 16-tap oriented-hemisphere SSAO
    gl_->BindFramebuffer(gl33::GL_FRAMEBUFFER_V, ssao_fbo_);
    gl_->Disable(gl33::GL_DEPTH_TEST_V);
    gl_->DepthMask(gl33::GL_FALSE_V);
    gl_->ClearColor(1.0f, 1.0f, 1.0f, 1.0f);
    gl_->Clear(gl33::GL_COLOR_BUFFER_BIT_V);
    gl_->UseProgram(prog_ssao_);
    const Mat4 inv_proj = mat4_inverse(proj);
    gl_->UniformMatrix4fv(gl_->GetUniformLocation(prog_ssao_, "uProj"), 1, gl33::GL_FALSE_V, proj.m);
    gl_->UniformMatrix4fv(gl_->GetUniformLocation(prog_ssao_, "uInvProj"), 1, gl33::GL_FALSE_V, inv_proj.m);
    gl_->Uniform1f(gl_->GetUniformLocation(prog_ssao_, "uRadius"), std::max(0.01f, gcfg.ssao_radius_m));
    const float vp_origin[2] = {static_cast<float>(hx) / ssao_w_, static_cast<float>(hy) / ssao_h_};
    const float vp_scale[2] = {static_cast<float>(hw) / ssao_w_, static_cast<float>(hh) / ssao_h_};
    if (gl_->Uniform2fv) {
        gl_->Uniform2fv(gl_->GetUniformLocation(prog_ssao_, "uViewportOrigin"), 1, vp_origin);
        gl_->Uniform2fv(gl_->GetUniformLocation(prog_ssao_, "uViewportScale"), 1, vp_scale);
    }
    if (gl_->ActiveTexture) {
        gl_->ActiveTexture(gl33::GL_TEXTURE0_V);
        gl_->BindTexture(gl33::GL_TEXTURE_2D_V, gbuf_depth_tex_);
        gl_->Uniform1i(gl_->GetUniformLocation(prog_ssao_, "uDepthTex"), 0);
        gl_->ActiveTexture(gl33::GL_TEXTURE1_V);
        gl_->BindTexture(gl33::GL_TEXTURE_2D_V, gbuf_norm_tex_);
        gl_->Uniform1i(gl_->GetUniformLocation(prog_ssao_, "uNormTex"), 1);
    }
    gl_->BindVertexArray(vao_sky_);
    gl_->DrawArrays(gl33::GL_TRIANGLES_V, 0, 6);

    // Step 3: Edge-preserving bilateral blur
    gl_->BindFramebuffer(gl33::GL_FRAMEBUFFER_V, ssao_blur_fbo_);
    gl_->Clear(gl33::GL_COLOR_BUFFER_BIT_V);
    gl_->UseProgram(prog_ssao_blur_);
    const float texel[2] = {1.0f / ssao_w_, 1.0f / ssao_h_};
    if (gl_->Uniform2fv) gl_->Uniform2fv(gl_->GetUniformLocation(prog_ssao_blur_, "uTexelSize"), 1, texel);
    if (gl_->ActiveTexture) {
        gl_->ActiveTexture(gl33::GL_TEXTURE0_V);
        gl_->BindTexture(gl33::GL_TEXTURE_2D_V, ssao_raw_tex_);
        gl_->Uniform1i(gl_->GetUniformLocation(prog_ssao_blur_, "uSsaoTex"), 0);
        gl_->ActiveTexture(gl33::GL_TEXTURE1_V);
        gl_->BindTexture(gl33::GL_TEXTURE_2D_V, gbuf_depth_tex_);
        gl_->Uniform1i(gl_->GetUniformLocation(prog_ssao_blur_, "uDepthTex"), 1);
    }
    gl_->DrawArrays(gl33::GL_TRIANGLES_V, 0, 6);
    gl_->DepthMask(gl33::GL_TRUE_V);
    gl_->Enable(gl33::GL_DEPTH_TEST_V);
}

void ViewportGL::render_single_camera(const Mat4 &vp, const Mat4 &proj, const Mat4 &view,
                                      const std::array<float, 3> &eye, const Mat4 &model,
                                      ShadingMode shading, bool dark_canvas, bool show_wake, bool show_cog,
                                      const std::array<double, 3> &cog_m, bool has_solved_stress,
                                      const SectionCutState &section_cut, bool show_isosurface,
                                      bool show_velocity_vectors, bool show_transform_gizmo,
                                      std::array<float, 3> gizmo_anchor, int active_gizmo_axis,
                                      const GraphicsSettings &gcfg, const ScalarTransferFunction &tf,
                                      bool use_ssao, int scissor_x, int scissor_y, int scissor_w, int scissor_h) {
    if (use_ssao && shading != ShadingMode::Wireframe) {
        render_ssao_pass(vp, proj, view, model, section_cut, gcfg, scissor_x, scissor_y, scissor_w, scissor_h);
        gl_->BindFramebuffer(gl33::GL_FRAMEBUFFER_V, has_msaa_ ? msaa_fbo_ : fbo_);
        gl_->Viewport(scissor_x, scissor_y, scissor_w, scissor_h);
        gl_->Scissor(scissor_x, scissor_y, scissor_w, scissor_h);
    }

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

    // 2. Ground engineering grid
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

    auto bind_mesh_common_uniforms = [&](int mode_i, bool shadow_en, bool reflection_pass, float alpha_val) {
        gl_->UseProgram(prog_mesh_);
        gl_->Uniform1i(gl_->GetUniformLocation(prog_mesh_, "uInstanced"), 0);
        gl_->Uniform1i(gl_->GetUniformLocation(prog_mesh_, "uCutEnabled"), cut_on);
        gl_->Uniform4fv(gl_->GetUniformLocation(prog_mesh_, "uCutPlane"), 1, cut_plane.data());
        gl_->UniformMatrix4fv(gl_->GetUniformLocation(prog_mesh_, "uModel"), 1, gl33::GL_FALSE_V, model.m);
        gl_->UniformMatrix4fv(gl_->GetUniformLocation(prog_mesh_, "uVP"), 1, gl33::GL_FALSE_V, vp.m);
        gl_->UniformMatrix4fv(gl_->GetUniformLocation(prog_mesh_, "uLightVP"), 1, gl33::GL_FALSE_V, light_vp_.m);
        gl_->Uniform3fv(gl_->GetUniformLocation(prog_mesh_, "uEyePos"), 1, eye.data());
        gl_->Uniform1i(gl_->GetUniformLocation(prog_mesh_, "uHasShadowMap"), (shadow_en && has_shadow_map_) ? 1 : 0);
        gl_->Uniform1i(gl_->GetUniformLocation(prog_mesh_, "uHasEnvCube"), env_cubemap_tex_ ? 1 : 0);
        gl_->Uniform1i(gl_->GetUniformLocation(prog_mesh_, "uHasSsao"), (use_ssao && ssao_active_ && !reflection_pass) ? 1 : 0);
        gl_->Uniform1f(gl_->GetUniformLocation(prog_mesh_, "uSsaoStrength"), gcfg.ssao_strength);
        const float fbo_sz[2] = {static_cast<float>(fbo_w_), static_cast<float>(fbo_h_)};
        if (gl_->Uniform2fv) gl_->Uniform2fv(gl_->GetUniformLocation(prog_mesh_, "uFboSize"), 1, fbo_sz);
        gl_->Uniform1i(gl_->GetUniformLocation(prog_mesh_, "uColormap"), static_cast<int>(tf.preset));
        gl_->Uniform1f(gl_->GetUniformLocation(prog_mesh_, "uScalarMin"), tf.disp_min);
        gl_->Uniform1f(gl_->GetUniformLocation(prog_mesh_, "uScalarMax"), tf.disp_max);
        gl_->Uniform1i(gl_->GetUniformLocation(prog_mesh_, "uScalarValid"), (tf.available || mode_i == 0 || mode_i == 3) ? 1 : 0);
        gl_->Uniform1i(gl_->GetUniformLocation(prog_mesh_, "uUnlitScientific"), gcfg.unlit_scientific ? 1 : 0);
        gl_->Uniform1f(gl_->GetUniformLocation(prog_mesh_, "uTranslucentAlpha"), alpha_val);
        gl_->Uniform1i(gl_->GetUniformLocation(prog_mesh_, "uDisableClipRim"), reflection_pass ? 1 : 0);
        const float cpbr[3] = {custom_pbr_enabled_ ? 1.0f : 0.0f, custom_pbr_metallic_, custom_pbr_roughness_};
        if (gl_->Uniform3fv) gl_->Uniform3fv(gl_->GetUniformLocation(prog_mesh_, "uCustomPbr"), 1, cpbr);
        if (gl_->ActiveTexture && shadow_en && has_shadow_map_) {
            gl_->ActiveTexture(gl33::GL_TEXTURE0_V);
            gl_->BindTexture(gl33::GL_TEXTURE_2D_V, shadow_depth_tex_);
            gl_->Uniform1i(gl_->GetUniformLocation(prog_mesh_, "uShadowMap"), 0);
        }
        if (gl_->ActiveTexture && env_cubemap_tex_) {
            gl_->ActiveTexture(gl33::GL_TEXTURE1_V);
            gl_->BindTexture(gl33::GL_TEXTURE_CUBE_MAP_V, env_cubemap_tex_);
            gl_->Uniform1i(gl_->GetUniformLocation(prog_mesh_, "uEnvCube"), 1);
        }
        if (gl_->ActiveTexture && use_ssao && ssao_active_ && !reflection_pass) {
            gl_->ActiveTexture(gl33::GL_TEXTURE2_V);
            gl_->BindTexture(gl33::GL_TEXTURE_2D_V, ssao_blur_tex_);
            gl_->Uniform1i(gl_->GetUniformLocation(prog_mesh_, "uSsaoTex"), 2);
        }
        gl_->Uniform1i(gl_->GetUniformLocation(prog_mesh_, "uShowCp"), mode_i);
        gl_->Uniform1i(gl_->GetUniformLocation(prog_mesh_, "uHasSolvedStress"), has_solved_stress ? 1 : 0);
    };

    // 2b. Glossy RealView Studio floor mirror reflection + soft contact shadow
    if (gcfg.enable_reflections && mesh_index_count_ > 0 &&
        (shading == ShadingMode::ShadedEdges || shading == ShadingMode::ShadedOnly) && !dark_canvas) {
        gl_->Enable(gl33::GL_BLEND_V);
        gl_->BlendFunc(gl33::GL_SRC_ALPHA_V, gl33::GL_ONE_MINUS_SRC_ALPHA_V);
        gl_->DepthMask(gl33::GL_FALSE_V);
        bind_mesh_common_uniforms(0, false, true, 1.0f);
        gl_->Uniform1f(gl_->GetUniformLocation(prog_mesh_, "uShadowPlaneZ"), -0.0014f);

        gl_->Uniform1i(gl_->GetUniformLocation(prog_mesh_, "uShadowPass"), 2);
        gl_->BindVertexArray(vao_mesh_);
        gl_->BindBuffer(gl33::GL_ELEMENT_ARRAY_BUFFER_V, ebo_mesh_);
        gl_->DrawElements(gl33::GL_TRIANGLES_V, mesh_index_count_, gl33::GL_UNSIGNED_INT_V, nullptr);

        if (gcfg.enable_shadows) {
            gl_->Uniform1i(gl_->GetUniformLocation(prog_mesh_, "uShadowPass"), 1);
            gl_->DrawElements(gl33::GL_TRIANGLES_V, mesh_index_count_, gl33::GL_UNSIGNED_INT_V, nullptr);
        }
        gl_->DepthMask(gl33::GL_TRUE_V);
        gl_->Disable(gl33::GL_BLEND_V);
    }

    int mode_i = 0;
    if (shading == ShadingMode::SurfaceCp) mode_i = 1;
    else if (shading == ShadingMode::StressVonMises) mode_i = 2;
    else if (shading == ShadingMode::ZebraStripes) mode_i = 3;
    else if (shading == ShadingMode::SurfaceCurvature) mode_i = 4;
    else if (shading == ShadingMode::PlasticCompositeDamage) mode_i = 5;
    else if (shading == ShadingMode::ViscousYPlusThermal) mode_i = 6;

    // 3. Opaque Solid CAD geometry
    if (mesh_index_count_ > 0 && shading != ShadingMode::Wireframe) {
        gl_->Enable(gl33::GL_POLYGON_OFFSET_FILL_V);
        gl_->PolygonOffset(1.0f, 1.0f);
        bind_mesh_common_uniforms(mode_i, gcfg.enable_shadows, false, 1.0f);
        gl_->Uniform1i(gl_->GetUniformLocation(prog_mesh_, "uShadowPass"), 0);
        gl_->BindVertexArray(vao_mesh_);
        gl_->BindBuffer(gl33::GL_ELEMENT_ARRAY_BUFFER_V, ebo_mesh_);
        gl_->DrawElements(gl33::GL_TRIANGLES_V, mesh_index_count_, gl33::GL_UNSIGNED_INT_V, nullptr);
        if (inst_count_ > 0 && inst_index_count_ > 0 && gl_->DrawElementsInstanced) {
            gl_->Uniform1i(gl_->GetUniformLocation(prog_mesh_, "uInstanced"), 1);
            gl_->BindVertexArray(vao_inst_);
            gl_->DrawElementsInstanced(gl33::GL_TRIANGLES_V, inst_index_count_, gl33::GL_UNSIGNED_INT_V, nullptr, inst_count_);
            gl_->Uniform1i(gl_->GetUniformLocation(prog_mesh_, "uInstanced"), 0);
        }
        gl_->Disable(gl33::GL_POLYGON_OFFSET_FILL_V);

        // 3b. Stencil-capped solid Section-Cut Cross-Section Hatch
        if (section_cut.enabled && gcfg.enable_section_caps && prog_cap_ &&
            gl_->StencilFunc && gl_->StencilOpSeparate && gl_->ColorMask && gl_->ClearStencil && gl_->StencilMask) {
            gl_->Enable(gl33::GL_STENCIL_TEST_V);
            gl_->StencilMask(0xFF);
            gl_->ClearStencil(0);
            gl_->Clear(gl33::GL_STENCIL_BUFFER_BIT_V);

            gl_->ColorMask(gl33::GL_FALSE_V, gl33::GL_FALSE_V, gl33::GL_FALSE_V, gl33::GL_FALSE_V);
            gl_->DepthMask(gl33::GL_FALSE_V);
            gl_->Disable(gl33::GL_DEPTH_TEST_V);
            gl_->StencilFunc(gl33::GL_ALWAYS_V, 0, 0xFF);
            gl_->StencilOpSeparate(gl33::GL_FRONT_V, gl33::GL_KEEP_V, gl33::GL_KEEP_V, gl33::GL_DECR_WRAP_V);
            gl_->StencilOpSeparate(gl33::GL_BACK_V, gl33::GL_KEEP_V, gl33::GL_KEEP_V, gl33::GL_INCR_WRAP_V);
            gl_->BindVertexArray(vao_mesh_);
            gl_->BindBuffer(gl33::GL_ELEMENT_ARRAY_BUFFER_V, ebo_mesh_);
            gl_->DrawElements(gl33::GL_TRIANGLES_V, mesh_index_count_, gl33::GL_UNSIGNED_INT_V, nullptr);

            gl_->ColorMask(gl33::GL_TRUE_V, gl33::GL_TRUE_V, gl33::GL_TRUE_V, gl33::GL_TRUE_V);
            gl_->DepthMask(gl33::GL_TRUE_V);
            gl_->Enable(gl33::GL_DEPTH_TEST_V);
            gl_->StencilFunc(gl33::GL_NOTEQUAL_V, 0, 0xFF);
            gl_->StencilOpSeparate(gl33::GL_FRONT_AND_BACK_V, gl33::GL_KEEP_V, gl33::GL_KEEP_V, gl33::GL_KEEP_V);
            gl_->Disable(gl33::GL_CLIP_DISTANCE0_V);

            const float rad = std::max({bounds_max_[0] - bounds_min_[0], bounds_max_[1] - bounds_min_[1],
                                        bounds_max_[2] - bounds_min_[2], 1.2f}) * 1.15f;
            const float cx = 0.5f * (bounds_min_[0] + bounds_max_[0]);
            const float cy = 0.5f * (bounds_min_[1] + bounds_max_[1]);
            const float cz = 0.5f * (bounds_min_[2] + bounds_max_[2]);
            const float o = section_cut.offset_m;
            std::array<std::array<float, 3>, 6> qv{};
            if (section_cut.axis == SectionCutAxis::X) {
                qv = {{{o, cy - rad, cz - rad}, {o, cy + rad, cz - rad}, {o, cy + rad, cz + rad},
                       {o, cy - rad, cz - rad}, {o, cy + rad, cz + rad}, {o, cy - rad, cz + rad}}};
            } else if (section_cut.axis == SectionCutAxis::Y) {
                qv = {{{cx - rad, o, cz - rad}, {cx + rad, o, cz - rad}, {cx + rad, o, cz + rad},
                       {cx - rad, o, cz - rad}, {cx + rad, o, cz + rad}, {cx - rad, o, cz + rad}}};
            } else {
                qv = {{{cx - rad, cy - rad, o}, {cx + rad, cy - rad, o}, {cx + rad, cy + rad, o},
                       {cx - rad, cy - rad, o}, {cx + rad, cy + rad, o}, {cx - rad, cy + rad, o}}};
            }
            EdgeVertex cap_verts[6]{};
            for (int k = 0; k < 6; ++k) {
                cap_verts[k] = {qv[k][0], qv[k][1], qv[k][2], 0.8f, 0.5f, 0.25f};
            }
            gl_->UseProgram(prog_cap_);
            gl_->UniformMatrix4fv(gl_->GetUniformLocation(prog_cap_, "uModel"), 1, gl33::GL_FALSE_V, model.m);
            gl_->UniformMatrix4fv(gl_->GetUniformLocation(prog_cap_, "uVP"), 1, gl33::GL_FALSE_V, vp.m);
            gl_->BindVertexArray(vao_gizmo_);
            gl_->BindBuffer(gl33::GL_ARRAY_BUFFER_V, vbo_gizmo_);
            gl_->BufferData(gl33::GL_ARRAY_BUFFER_V, sizeof(cap_verts), cap_verts, gl33::GL_DYNAMIC_DRAW_V);
            gl_->DrawArrays(gl33::GL_TRIANGLES_V, 0, 6);

            gl_->Disable(gl33::GL_STENCIL_TEST_V);
            gl_->Enable(gl33::GL_CLIP_DISTANCE0_V);
        }
    }

    // 4. Crisp CAD crease & silhouette edges
    if (edge_vert_count_ > 0 && shading != ShadingMode::ShadedOnly) {
        gl_->UseProgram(prog_line_);
        gl_->Uniform1i(gl_->GetUniformLocation(prog_line_, "uCutEnabled"), cut_on);
        gl_->Uniform4fv(gl_->GetUniformLocation(prog_line_, "uCutPlane"), 1, cut_plane.data());
        gl_->UniformMatrix4fv(gl_->GetUniformLocation(prog_line_, "uModel"), 1, gl33::GL_FALSE_V, model.m);
        gl_->UniformMatrix4fv(gl_->GetUniformLocation(prog_line_, "uVP"), 1, gl33::GL_FALSE_V, vp.m);
        gl_->BindVertexArray(vao_edges_);
        std::size_t first = 0;
        for (auto sid : hidden_solids_) {
            if (sid >= solid_edge_offsets_.size() - 1) break;
            const auto end = solid_edge_offsets_[sid];
            if (end > first) {
                gl_->DrawArrays(gl33::GL_LINES_V, static_cast<gl33::GLint>(first),
                                static_cast<gl33::GLsizei>(end - first));
            }
            first = solid_edge_offsets_[sid + 1];
        }
        const auto remaining = edge_vert_count_ - static_cast<gl33::GLsizei>(first);
        if (remaining > 0) gl_->DrawArrays(gl33::GL_LINES_V, static_cast<gl33::GLint>(first), remaining);
    }

    // 4b. Alpha-blended Translucent Parts (e.g. canopy glazing, sensor domes)
    if (trans_index_count_ > 0 && shading != ShadingMode::Wireframe) {
        if (gcfg.enable_transparency) {
            gl_->Enable(gl33::GL_BLEND_V);
            gl_->BlendFunc(gl33::GL_SRC_ALPHA_V, gl33::GL_ONE_MINUS_SRC_ALPHA_V);
            gl_->DepthMask(gl33::GL_FALSE_V);
        }
        bind_mesh_common_uniforms(mode_i, gcfg.enable_shadows, false, gcfg.enable_transparency ? custom_translucent_alpha_ : 1.0f);
        gl_->Uniform1i(gl_->GetUniformLocation(prog_mesh_, "uShadowPass"), 0);
        gl_->BindVertexArray(vao_mesh_);
        gl_->BindBuffer(gl33::GL_ELEMENT_ARRAY_BUFFER_V, ebo_trans_);
        gl_->DrawElements(gl33::GL_TRIANGLES_V, trans_index_count_, gl33::GL_UNSIGNED_INT_V, nullptr);
        if (gcfg.enable_transparency) {
            gl_->DepthMask(gl33::GL_TRUE_V);
            gl_->Disable(gl33::GL_BLEND_V);
        }
    }

    gl_->Disable(gl33::GL_CLIP_DISTANCE0_V);

    // 5. Trailing aerodynamic vortex wake filaments
    // Wake and joint guides describe the complete assembly.
    if (show_wake && hidden_solids_.empty() && wake_vert_count_ > 0) {
        gl_->UseProgram(prog_line_);
        gl_->Uniform1i(gl_->GetUniformLocation(prog_line_, "uCutEnabled"), 0);
        gl_->UniformMatrix4fv(gl_->GetUniformLocation(prog_line_, "uModel"), 1, gl33::GL_FALSE_V, model.m);
        gl_->UniformMatrix4fv(gl_->GetUniformLocation(prog_line_, "uVP"), 1, gl33::GL_FALSE_V, vp.m);
        gl_->BindVertexArray(vao_wake_);
        gl_->DrawArrays(gl33::GL_LINES_V, 0, wake_vert_count_);
    }

    // 5b. 6-DoF trajectory ribbon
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
        if (gcfg.enable_transparency) {
            gl_->Enable(gl33::GL_BLEND_V);
            gl_->BlendFunc(gl33::GL_SRC_ALPHA_V, gl33::GL_ONE_MINUS_SRC_ALPHA_V);
            gl_->DepthMask(gl33::GL_FALSE_V);
        }
        // The isosurface is a constant Cp shell. Its vertex tint remains
        // available when the solid legend describes a different quantity.
        const int iso_mode = tf.field == ScalarFieldId::Cp && tf.available ? 1 : 0;
        bind_mesh_common_uniforms(iso_mode, false, true, gcfg.enable_transparency ? 0.55f : 1.0f);
        gl_->Uniform1i(gl_->GetUniformLocation(prog_mesh_, "uShadowPass"), 0);
        gl_->BindVertexArray(vao_iso_);
        gl_->DrawElements(gl33::GL_TRIANGLES_V, iso_index_count_, gl33::GL_UNSIGNED_INT_V, nullptr);
        if (gcfg.enable_transparency) {
            gl_->DepthMask(gl33::GL_TRUE_V);
            gl_->Disable(gl33::GL_BLEND_V);
        }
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

    // 9. Interactive 3D XYZ Transform Gizmo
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
            {gx, gy, gz, cx_col[0], cx_col[1], cx_col[2]}, {gx + L, gy, gz, cx_col[0], cx_col[1], cx_col[2]},
            {gx + L, gy, gz, cx_col[0], cx_col[1], cx_col[2]}, {gx + L - tip, gy + 0.4f * tip, gz, cx_col[0], cx_col[1], cx_col[2]},
            {gx + L, gy, gz, cx_col[0], cx_col[1], cx_col[2]}, {gx + L - tip, gy - 0.4f * tip, gz, cx_col[0], cx_col[1], cx_col[2]},
            {gx, gy, gz, cy_col[0], cy_col[1], cy_col[2]}, {gx, gy + L, gz, cy_col[0], cy_col[1], cy_col[2]},
            {gx, gy + L, gz, cy_col[0], cy_col[1], cy_col[2]}, {gx + 0.4f * tip, gy + L - tip, gz, cy_col[0], cy_col[1], cy_col[2]},
            {gx, gy + L, gz, cy_col[0], cy_col[1], cy_col[2]}, {gx - 0.4f * tip, gy + L - tip, gz, cy_col[0], cy_col[1], cy_col[2]},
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

    // 9b. Presentation-only Selection Highlight Box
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

void ViewportGL::render(int width, int height, const CameraOrbitState &orbit, ViewportLayout layout, ShadingMode shading,
                        bool dark_canvas, bool show_wake, bool show_cog, const std::array<double, 3> &cog_m,
                        const std::array<double, 3> &vehicle_pos_m, const std::array<double, 4> &vehicle_quat_wxyz,
                        bool has_solved_stress, const SectionCutState &section_cut,
                        bool show_isosurface, bool show_velocity_vectors,
                        bool show_transform_gizmo, std::array<float, 3> gizmo_anchor,
                        int active_gizmo_axis, const GraphicsSettings *gfx,
                        const ScalarTransferFunction *scalar_tf) {
    if (!gl_ || width <= 0 || height <= 0) return;

    const GraphicsSettings gcfg = gfx ? *gfx : GraphicsSettings{};
    ScalarTransferFunction tf = scalar_tf ? *scalar_tf : ScalarTransferFunction{};
    if (!scalar_tf) {
        tf.preset = gcfg.colormap;
        tf.unlit_scientific = gcfg.unlit_scientific;
        tf.available = (shading == ShadingMode::SurfaceCp) || (shading == ShadingMode::StressVonMises && has_solved_stress);
        if (shading == ShadingMode::StressVonMises) {
            tf.disp_min = 0.0f;
            tf.disp_max = 100.0f;
        }
    }

    ensure_fbo(width, height, gcfg.msaa_samples, gcfg.enable_ssao);
    const Mat4 model = mat4_from_pos_quat(vehicle_pos_m, vehicle_quat_wxyz);
    // Keep the user's pan relative to the aircraft without accumulating motion on seek or pause.
    auto cam = orbit;
    for (std::size_t axis = 0; axis < cam.target_m.size(); ++axis)
        cam.target_m[axis] += static_cast<float>(vehicle_pos_m[axis]);

    if (gcfg.enable_shadows && has_shadow_map_ && prog_shadow_ && mesh_index_count_ > 0 && shading != ShadingMode::Wireframe) {
        const float cx = static_cast<float>(vehicle_pos_m[0]) + 0.5f * (bounds_min_[0] + bounds_max_[0]);
        const float cy = static_cast<float>(vehicle_pos_m[1]) + 0.5f * (bounds_min_[1] + bounds_max_[1]);
        const float cz = static_cast<float>(vehicle_pos_m[2]) + 0.5f * (bounds_min_[2] + bounds_max_[2]);
        const float rad = std::max({bounds_max_[0] - bounds_min_[0], bounds_max_[1] - bounds_min_[1],
                                    bounds_max_[2] - bounds_min_[2], 0.8f}) * 0.95f;
        const std::array<float, 3> lpos{cx + 2.2f * rad, cy + 1.65f * rad, cz + 3.4f * rad};
        light_vp_ = mat4_mul(
            mat4_ortho(rad, rad, 0.05f, 12.0f * rad),
            mat4_look_at(lpos, {cx, cy, cz}, {0.0f, 0.0f, 1.0f}));
        const Mat4 light_mvp = mat4_mul(light_vp_, model);

        gl_->BindFramebuffer(gl33::GL_FRAMEBUFFER_V, shadow_fbo_);
        gl_->Viewport(0, 0, 1024, 1024);
        gl_->Disable(gl33::GL_SCISSOR_TEST_V);
        gl_->Enable(gl33::GL_DEPTH_TEST_V);
        gl_->DepthMask(gl33::GL_TRUE_V);
        gl_->Clear(gl33::GL_DEPTH_BUFFER_BIT_V);
        gl_->UseProgram(prog_shadow_);
        gl_->UniformMatrix4fv(gl_->GetUniformLocation(prog_shadow_, "uLightMVP"), 1, gl33::GL_FALSE_V, light_mvp.m);
        gl_->Uniform1i(gl_->GetUniformLocation(prog_shadow_, "uInstanced"), 0);
        gl_->BindVertexArray(vao_mesh_);
        gl_->BindBuffer(gl33::GL_ELEMENT_ARRAY_BUFFER_V, ebo_mesh_);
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
    else gl_->Disable(gl33::GL_MULTISAMPLE_V);
    gl_->Enable(gl33::GL_LINE_SMOOTH_V);
    gl_->Enable(gl33::GL_SCISSOR_TEST_V);
    gl_->Viewport(0, 0, fbo_w_, fbo_h_);
    gl_->Scissor(0, 0, fbo_w_, fbo_h_);
    gl_->ClearColor(0.92f, 0.94f, 0.97f, 1.0f);
    gl_->Clear(gl33::GL_COLOR_BUFFER_BIT_V | gl33::GL_DEPTH_BUFFER_BIT_V);

    const std::array<float, 3> iso_eye = compute_camera_eye(cam);
    const bool use_ssao = gcfg.enable_ssao && ssao_active_;

    if (layout == ViewportLayout::Single3D) {
        const Mat4 proj = build_camera_proj(fbo_w_, fbo_h_, cam, gcfg.perspective_projection);
        const Mat4 view = build_camera_view(cam);
        render_single_camera(mat4_mul(proj, view), proj, view, iso_eye, model, shading, dark_canvas, show_wake,
                             show_cog, cog_m, has_solved_stress, section_cut, show_isosurface,
                             show_velocity_vectors, show_transform_gizmo, gizmo_anchor, active_gizmo_axis,
                             gcfg, tf, use_ssao, 0, 0, fbo_w_, fbo_h_);
    } else {
        const int hw = std::max(1, fbo_w_ / 2);
        const int hh = std::max(1, fbo_h_ / 2);
        const float q_aspect = static_cast<float>(hw) / static_cast<float>(hh);
        const float half_span = std::max(0.35f, cam.distance_m * 0.58f);
        const Mat4 ortho_p = mat4_ortho(half_span * q_aspect, half_span, -40.0f, 80.0f);

        // Top-Left: TOP Ortho
        gl_->Viewport(0, hh, hw - 1, hh);
        gl_->Scissor(0, hh, hw - 1, hh);
        const std::array<float, 3> top_eye{cam.target_m[0], cam.target_m[1], cam.target_m[2] + 6.0f};
        const Mat4 top_v = mat4_look_at(top_eye, cam.target_m, {1.0f, 0.0f, 0.0f});
        render_single_camera(mat4_mul(ortho_p, top_v), ortho_p, top_v,
                             top_eye, model, shading, dark_canvas, show_wake, show_cog, cog_m, has_solved_stress, section_cut,
                             show_isosurface, show_velocity_vectors, show_transform_gizmo, gizmo_anchor, active_gizmo_axis,
                             gcfg, tf, use_ssao, 0, hh, hw - 1, hh);

        // Top-Right: SIDE Ortho
        gl_->Viewport(hw + 1, hh, fbo_w_ - hw - 1, hh);
        gl_->Scissor(hw + 1, hh, fbo_w_ - hw - 1, hh);
        const std::array<float, 3> side_eye{cam.target_m[0], cam.target_m[1] + 6.0f, cam.target_m[2]};
        const Mat4 side_v = mat4_look_at(side_eye, cam.target_m, {0.0f, 0.0f, 1.0f});
        render_single_camera(mat4_mul(ortho_p, side_v), ortho_p, side_v,
                             side_eye, model, shading, dark_canvas, show_wake, show_cog, cog_m, has_solved_stress, section_cut,
                             show_isosurface, show_velocity_vectors, show_transform_gizmo, gizmo_anchor, active_gizmo_axis,
                             gcfg, tf, use_ssao, hw + 1, hh, fbo_w_ - hw - 1, hh);

        // Bottom-Left: FRONT Ortho
        gl_->Viewport(0, 0, hw - 1, hh - 1);
        gl_->Scissor(0, 0, hw - 1, hh - 1);
        const std::array<float, 3> front_eye{cam.target_m[0] + 6.0f, cam.target_m[1], cam.target_m[2]};
        const Mat4 front_v = mat4_look_at(front_eye, cam.target_m, {0.0f, 0.0f, 1.0f});
        render_single_camera(mat4_mul(ortho_p, front_v), ortho_p, front_v,
                             front_eye, model, shading, dark_canvas, show_wake, show_cog, cog_m, has_solved_stress, section_cut,
                             show_isosurface, show_velocity_vectors, show_transform_gizmo, gizmo_anchor, active_gizmo_axis,
                             gcfg, tf, use_ssao, 0, 0, hw - 1, hh - 1);

        // Bottom-Right: 3D ISO
        gl_->Viewport(hw + 1, 0, fbo_w_ - hw - 1, hh - 1);
        gl_->Scissor(hw + 1, 0, fbo_w_ - hw - 1, hh - 1);
        const Mat4 proj = build_camera_proj(fbo_w_ - hw - 1, hh - 1, cam, gcfg.perspective_projection);
        const Mat4 iso_v = build_camera_view(cam);
        render_single_camera(mat4_mul(proj, iso_v), proj, iso_v,
                             iso_eye, model, shading, dark_canvas, show_wake, show_cog, cog_m, has_solved_stress, section_cut,
                             show_isosurface, show_velocity_vectors, show_transform_gizmo, gizmo_anchor, active_gizmo_axis,
                             gcfg, tf, use_ssao, hw + 1, 0, fbo_w_ - hw - 1, hh - 1);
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
