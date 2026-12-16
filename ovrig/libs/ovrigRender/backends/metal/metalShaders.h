// The Metal backend's shaders, as Metal Shading Language source compiled
// when the renderer starts (a few tens of milliseconds), so the build needs
// no Metal toolchain step. The structs mirror metalTypes.h field for field.
#ifndef OVRIG_RENDER_METAL_SHADERS_H
#define OVRIG_RENDER_METAL_SHADERS_H

namespace ovrig::render::metal {

inline const char *kShaderSource = R"MSL(
#include <metal_stdlib>
#include <metal_raytracing>
using namespace metal;
using namespace metal::raytracing;

constant float kPi = 3.14159265358979323846f;

struct FrameUniforms {
    float4x4 viewProj;
    float4x4 invViewProj;
    float4x4 shadowViewProj;
    float4 eye;        // xyz; w 1 perspective, 0 orthographic
    float4 forward;    // the view direction; w the exposure
    float4 keyDir;     // toward the key light; w 1 when it casts shadows
    float4 keyColor;   // its irradiance, exposed
    float4 dome;       // rgb radiance, exposed; w 1 with a texture
    float4 domeRow0;   // the dome's world-to-texture rotation, rows
    float4 domeRow1;
    float4 domeRow2;
    float4 params;     // x key cone (radians), y shadow bias, z light count, w dome mip count
    uint4 info;        // x width, y height, z frame index, w samples so far
    float4x4 prevViewProj; // last frame's, for motion
    float4 jitter;     // xy this frame's sample offset in pixels; z 1 real time
    float4 limits;     // x max bounces, y extra specular/transmissive bounces, z pixel filter radius
    float4 keyResponse; // the key light's: x diffuse, y specular
};

struct GpuLight {
    float4 position;  // world
    float4 direction; // world, the way it shines
    float4 color;     // radiance or irradiance, exposed
    float4 params;    // x kind (0 distant, 1 omni, 2 one-sided area), y radius, z area, w shape
    float4 axisX;     // the light's X axis; w half its width or length
    float4 axisY;     // its Y axis; w half its height
    float4 shaping;     // x cone angle (radians), y softness, z focus, w 1 when shaped
    float4 focusTint;   // rgb
    float4 response;    // x diffuse, y specular
};

// Light shapes the camera sees.
constant float kShapeSphere = 1.0f;
constant float kShapeDisk = 2.0f;
constant float kShapeRect = 3.0f;
constant float kShapeCylinder = 4.0f;

// A UsdUVTexture as the shaders read it (one a texture slot).
struct GpuTexRef {
    float4 scale;
    float4 bias;
    float4 xform; // UsdTransform2d: scale xy, translation zw
    float4 opts;  // x rotation (radians), y channel (0-3 r g b a, 4 rgb), z wrapS, w wrapT
    texture2d<float> texture;
    ulong pad;
};

constant uint kTexDiffuse = 0u;
constant uint kTexEmissive = 1u;
constant uint kTexSpecular = 2u;
constant uint kTexRoughness = 3u;
constant uint kTexMetallic = 4u;
constant uint kTexOpacity = 5u;
constant uint kTexNormal = 6u;
constant uint kTexClearcoat = 7u;
constant uint kTexClearcoatRoughness = 8u;
constant uint kTexOcclusion = 9u;

struct GpuMaterial {
    float4 diffuse;
    float4 emissive;
    float4 specular;
    float4 params;    // x opacity, y roughness, z metallic, w ior
    float4 coat;      // x clearcoat, y its roughness, z occlusion, w emission scale
    uint4 flags;      // x textured slots (a bit each), z specular workflow
    float4 extra;     // x opacity threshold; row 0: y, z the default coat and its roughness, w the default roughness
    GpuTexRef tex[10];
};

struct GpuGeom {
    float4x4 world;
    float4x4 normalWorld;
    float4x4 prevWorld; // last frame's
    device const packed_float3 *points;
    device const uint *triPoints;
    device const packed_float3 *cornerNormals;
    device const float4 *cornerColors;
    device const float2 *cornerST;
    device const uint *triMaterial;
    device const packed_float3 *prevPoints; // last frame's
    ulong pad;
    float4 constColor;
    uint4 info; // x pick id, y flags, z selection group, w material base
};

constant uint kDoubleSided = 1u;
constant uint kCastsShadow = 4u;
constant uint kReactive = 8u; // its colours changed: no history to trust

struct DrawArgs {
    uint geom;
    uint firstTriangle;
    int material;
    uint pad;
};

struct VertexOut {
    float4 position [[position]];
    float3 world;
    float3 normal;
    float4 color;
    float2 st;
    uint geom [[flat]];
    int material [[flat]];
};

vertex VertexOut vs_main(uint vid [[vertex_id]],
                         constant DrawArgs &args [[buffer(0)]],
                         device const GpuGeom *geoms [[buffer(1)]],
                         constant FrameUniforms &u [[buffer(2)]])
{
    device const GpuGeom &g = geoms[args.geom];
    const uint corner = args.firstTriangle * 3u + vid;
    const float3 p = float3(g.points[g.triPoints[corner]]);
    const float4 world = g.world * float4(p, 1.0f);
    VertexOut out;
    out.position = u.viewProj * world;
    out.world = world.xyz;
    out.normal = (g.normalWorld * float4(float3(g.cornerNormals[corner]), 0.0f)).xyz;
    out.color = g.cornerColors ? g.cornerColors[corner] : g.constColor;
    out.st = g.cornerST ? g.cornerST[corner] : float2(0.0f);
    out.geom = args.geom;
    out.material = args.material;
    return out;
}

struct ShadowOut {
    float4 position [[position]];
};

vertex ShadowOut vs_shadow(uint vid [[vertex_id]],
                           constant DrawArgs &args [[buffer(0)]],
                           device const GpuGeom *geoms [[buffer(1)]],
                           constant FrameUniforms &u [[buffer(2)]])
{
    device const GpuGeom &g = geoms[args.geom];
    const uint corner = args.firstTriangle * 3u + vid;
    const float3 p = float3(g.points[g.triPoints[corner]]);
    ShadowOut out;
    out.position = u.shadowViewProj * (g.world * float4(p, 1.0f));
    return out;
}

// ---- Shading -----------------------------------------------------------------

struct Surface {
    float ior;
    float3 base;
    float3 f0;
    float3 emissive;
    float roughness;
    float metallic;
    float opacity;
    float coat;          // clearcoat weight
    float coatRoughness;
    float3 mapNormal;    // tangent space, from a normal map
    bool hasMapNormal;
};

float decode_srgb1(float c)
{
    return c <= 0.04045f ? c / 12.92f : pow((c + 0.055f) / 1.055f, 2.4f);
}

float3 decode_srgb(float3 c)
{
    return select(pow((c + 0.055f) / 1.055f, 2.4f), c / 12.92f, c <= 0.04045f);
}

// One axis of UsdUVTexture's wrap: 0 repeat, 1 clamp, 2 mirror, 3 black.
float wrap_axis(float x, float mode, thread bool &black)
{
    if (mode == 2.0f) {
        const float m = x - 2.0f * floor(x * 0.5f);
        return m > 1.0f ? 2.0f - m : m;
    }
    if (mode == 3.0f && (x < 0.0f || x > 1.0f)) {
        black = true;
    }
    if (mode == 0.0f) {
        return x - floor(x);
    }
    return clamp(x, 0.0f, 1.0f);
}

// A texture slot at st: UsdTransform2d, the wrap modes, the image (not
// premultiplied), then UsdUVTexture's scale and bias.
float4 sample_slot(device const GpuTexRef &t, float2 st)
{
    float2 c = st * t.xform.xy;
    const float sn = sin(t.opts.x), cs = cos(t.opts.x);
    c = float2(c.x * cs - c.y * sn, c.x * sn + c.y * cs) + t.xform.zw;
    bool black = false;
    float2 uv;
    if (t.opts.z == 0.0f && t.opts.w == 0.0f) {
        uv = float2(c.x, 1.0f - c.y);
    } else {
        uv = float2(wrap_axis(c.x, t.opts.z, black), 1.0f - wrap_axis(c.y, t.opts.w, black));
    }
    float4 v = float4(0.0f);
    if (!black) {
        constexpr sampler repeat(filter::linear, mip_filter::linear, address::repeat);
        v = t.texture.sample(repeat, uv, level(0.0f));
        if (v.a > 0.0f) {
            v.rgb /= v.a; // the image was premultiplied as it loaded
        }
    }
    return v * t.scale + t.bias;
}

float slot_scalar(device const GpuTexRef &t, float4 v)
{
    const uint ch = uint(t.opts.y);
    return ch < 4u ? v[ch] : v.r;
}

float3 slot_color(device const GpuTexRef &t, float4 v)
{
    const uint ch = uint(t.opts.y);
    return ch < 4u ? float3(v[ch]) : v.rgb;
}

Surface surface_of(device const GpuMaterial *materials, int material, float4 color, float2 st)
{
    Surface s;
    s.coat = 0.0f;
    s.coatRoughness = 0.01f;
    s.hasMapNormal = false;
    s.mapNormal = float3(0.0f, 0.0f, 1.0f);
    if (material < 0) {
        s.base = color.rgb;
        s.f0 = float3(0.04f);
        s.emissive = float3(0.0f);
        s.roughness = materials[0].extra.w;
        s.coat = materials[0].extra.y;
        s.coatRoughness = materials[0].extra.z;
        s.metallic = 0.0f;
        s.opacity = color.a;
        s.ior = 1.0f;
        return s;
    }
    device const GpuMaterial &m = materials[material];
    const uint mask = m.flags.x;
    float3 base = m.diffuse.rgb;
    float3 emissive = m.emissive.rgb;
    float3 specular = m.specular.rgb;
    float opacity = m.params.x;
    float roughness = m.params.y;
    float metallic = m.params.z;
    s.coat = m.coat.x;
    s.coatRoughness = m.coat.y;
    if (mask != 0u) {
        if (mask & (1u << kTexDiffuse)) {
            base = slot_color(m.tex[kTexDiffuse], sample_slot(m.tex[kTexDiffuse], st));
        }
        if (mask & (1u << kTexEmissive)) {
            emissive = slot_color(m.tex[kTexEmissive], sample_slot(m.tex[kTexEmissive], st)) * m.coat.w;
        }
        if (mask & (1u << kTexSpecular)) {
            specular = slot_color(m.tex[kTexSpecular], sample_slot(m.tex[kTexSpecular], st));
        }
        if (mask & (1u << kTexOpacity)) {
            opacity = slot_scalar(m.tex[kTexOpacity], sample_slot(m.tex[kTexOpacity], st));
        }
        if (mask & (1u << kTexRoughness)) {
            roughness = slot_scalar(m.tex[kTexRoughness], sample_slot(m.tex[kTexRoughness], st));
        }
        if (mask & (1u << kTexMetallic)) {
            metallic = slot_scalar(m.tex[kTexMetallic], sample_slot(m.tex[kTexMetallic], st));
        }
        if (mask & (1u << kTexClearcoat)) {
            s.coat = slot_scalar(m.tex[kTexClearcoat], sample_slot(m.tex[kTexClearcoat], st));
        }
        if (mask & (1u << kTexClearcoatRoughness)) {
            s.coatRoughness =
                slot_scalar(m.tex[kTexClearcoatRoughness], sample_slot(m.tex[kTexClearcoatRoughness], st));
        }
        if (mask & (1u << kTexNormal)) {
            const float3 t = slot_color(m.tex[kTexNormal], sample_slot(m.tex[kTexNormal], st));
            if (dot(t, t) > 1e-8f) {
                s.mapNormal = normalize(t);
                s.hasMapNormal = true;
            }
        }
    }
    s.base = max(base, 0.0f);
    s.metallic = saturate(metallic);
    s.roughness = clamp(roughness, 0.03f, 1.0f);
    s.coat = saturate(s.coat);
    s.coatRoughness = clamp(s.coatRoughness, 0.03f, 1.0f);
    const float ior = max(m.params.w, 1.0f);
    s.ior = ior;
    const float f = (ior - 1.0f) / (ior + 1.0f);
    s.f0 = m.flags.z != 0u ? specular : mix(float3(f * f), s.base, s.metallic);
    s.emissive = max(emissive, 0.0f);
    s.opacity = saturate(opacity);
    if (m.extra.x > 0.0f) {
        s.opacity = s.opacity < m.extra.x ? 0.0f : 1.0f;
    }
    return s;
}

// A normal map's tangent-space normal put on the surface: `t` and `b` are
// the directions st's s and t grow along.
float3 perturb_normal(float3 n, float3 t, float3 b, float3 m)
{
    t = t - n * dot(n, t);
    if (dot(t, t) < 1e-12f) {
        return n;
    }
    t = normalize(t);
    const float3 bb = cross(n, t) * (dot(cross(n, t), b) < 0.0f ? -1.0f : 1.0f);
    return normalize(t * m.x + bb * m.y + n * m.z);
}

float ggx_d(float nh, float a)
{
    const float a2 = a * a;
    const float d = nh * nh * (a2 - 1.0f) + 1.0f;
    return a2 / max(kPi * d * d, 1e-7f);
}

float smith_g1(float nx, float a)
{
    const float k = a * 0.5f;
    return nx / max(nx * (1.0f - k) + k, 1e-5f);
}

float3 fresnel(float3 f0, float vh)
{
    return f0 + (1.0f - f0) * pow(1.0f - vh, 5.0f);
}

// Light leaving toward v from irradiance `e` arriving along l; `response`
// is the light's share of the diffuse (x) and specular (y) lobes.
float3 brdf_light(Surface s, float3 n, float3 v, float3 l, float3 e, float2 response = float2(1.0f))
{
    const float nl = dot(n, l);
    if (nl <= 0.0f) {
        return float3(0.0f);
    }
    const float nv = max(dot(n, v), 1e-4f);
    const float3 h = normalize(l + v);
    const float a = s.roughness * s.roughness;
    const float3 F = fresnel(s.f0, max(dot(v, h), 0.0f));
    const float spec = ggx_d(max(dot(n, h), 0.0f), a) * smith_g1(nl, a) * smith_g1(nv, a) /
                       max(4.0f * nl * nv, 1e-4f);
    // What the specular lobe does not reflect of the light as it arrives:
    // Fresnel at the light's angle.
    const float3 diffuse = s.base * (1.0f - s.metallic) * (1.0f - fresnel(s.f0, nl)) / kPi;
    float3 out = (diffuse * response.x + F * spec * response.y) * e * nl;
    if (s.coat > 0.0f) {
        // UsdPreviewSurface's clearcoat: a second, colourless GGX lobe of
        // ior 1.5 over the rest, which dims what it reflects.
        const float ac = s.coatRoughness * s.coatRoughness;
        const float Fc = s.coat * fresnel(float3(0.04f), max(dot(v, h), 0.0f)).x;
        const float specC = ggx_d(max(dot(n, h), 0.0f), ac) * smith_g1(nl, ac) * smith_g1(nv, ac) /
                            max(4.0f * nl * nv, 1e-4f);
        // Light reaches the layers under the coat through it, in and out.
        const float through = (1.0f - s.coat * fresnel(float3(0.04f), nl).x) *
                              (1.0f - s.coat * fresnel(float3(0.04f), nv).x);
        out = out * through + Fc * specC * response.y * e * nl;
    }
    return out;
}

float2 latlong(float3 d, constant FrameUniforms &u)
{
    const float3 t = float3(dot(u.domeRow0.xyz, d), dot(u.domeRow1.xyz, d), dot(u.domeRow2.xyz, d));
    const float phi = atan2(t.x, -t.z);
    const float theta = acos(clamp(t.y, -1.0f, 1.0f));
    return float2(0.5f + phi / (2.0f * kPi), theta / kPi);
}

float3 dome_radiance(float3 d, float lod, constant FrameUniforms &u, texture2d<float> dome)
{
    if (u.dome.w == 0.0f) {
        return u.dome.rgb;
    }
    constexpr sampler s(filter::linear, mip_filter::linear, address::repeat);
    return dome.sample(s, latlong(d, u), level(lod)).rgb * u.dome.rgb;
}

float shadow_factor(float3 world, float3 n, constant FrameUniforms &u, depth2d<float> map)
{
    if (u.keyDir.w == 0.0f) {
        return 1.0f;
    }
    const float3 lifted = world + n * u.params.y;
    const float4 clip = u.shadowViewProj * float4(lifted, 1.0f);
    float2 uv = clip.xy * float2(0.5f, -0.5f) + 0.5f;
    if (any(uv < 0.0f) || any(uv > 1.0f) || clip.z < 0.0f || clip.z > 1.0f) {
        return 1.0f;
    }
    constexpr sampler cmp(filter::linear, compare_func::less_equal, address::clamp_to_edge);
    const float2 texel = 1.0f / float2(map.get_width(), map.get_height());
    float lit = 0.0f;
    for (int y = -1; y <= 1; ++y) {
        for (int x = -1; x <= 1; ++x) {
            lit += map.sample_compare(cmp, uv + float2(x, y) * texel * 1.5f, clip.z - 0.0005f);
        }
    }
    return lit / 9.0f;
}

// ShapingAPI: how much of a light leaves along `out` (from the light toward
// the surface). The focus pulls light toward the light's axis as cos^focus,
// what it takes away tinted by focusTint; the cone cuts it off past its
// angle, softness widening the falloff inward from the edge.
float3 shaping_of(device const GpuLight &l, float3 out)
{
    if (l.shaping.w == 0.0f) {
        return float3(1.0f);
    }
    const float c = dot(out, l.direction.xyz);
    float3 w = float3(1.0f);
    if (l.shaping.z > 0.0f) {
        w = mix(l.focusTint.rgb, float3(1.0f), pow(max(c, 0.0f), l.shaping.z));
    }
    const float angle = l.shaping.x;
    const float theta = acos(clamp(c, -1.0f, 1.0f));
    if (theta > angle) {
        return float3(0.0f);
    }
    const float inner = angle * (1.0f - saturate(l.shaping.y));
    if (theta > inner) {
        w *= 1.0f - smoothstep(inner, angle, theta);
    }
    return w;
}

float3 point_light(Surface s, float3 n, float3 v, float3 p, device const GpuLight &light)
{
    const float3 to = light.position.xyz - p;
    const float d2 = max(dot(to, to), 1e-6f);
    const float3 l = to * rsqrt(d2);
    float facing = 1.0f;
    if (light.params.x == 2.0f) {
        facing = max(dot(-l, light.direction.xyz), 0.0f);
    }
    return brdf_light(s, n, v, l, light.color.rgb * light.params.z * facing / d2 * shaping_of(light, -l),
                      light.response.xy);
}

fragment float4 fs_main(VertexOut in [[stage_in]], bool front [[front_facing]],
                        constant FrameUniforms &u [[buffer(0)]],
                        device const GpuMaterial *materials [[buffer(1)]],
                        device const GpuLight *lights [[buffer(2)]],
                        device const GpuGeom *geoms [[buffer(3)]],
                        depth2d<float> shadowMap [[texture(0)]],
                        texture2d<float> dome [[texture(1)]])
{
    const Surface s = surface_of(materials, in.material, in.color, in.st);
    if (s.opacity <= 0.001f) {
        discard_fragment();
    }
    const float3 v = u.eye.w > 0.5f ? normalize(u.eye.xyz - in.world) : -u.forward.xyz;
    float3 n = normalize(in.normal);
    if (s.hasMapNormal) {
        const float3 dp1 = dfdx(in.world), dp2 = dfdy(in.world);
        const float2 du1 = dfdx(in.st), du2 = dfdy(in.st);
        const float det = du1.x * du2.y - du1.y * du2.x;
        if (abs(det) > 1e-12f) {
            const float r = 1.0f / det;
            n = perturb_normal(n, (dp1 * du2.y - dp2 * du1.y) * r, (dp2 * du1.x - dp1 * du2.x) * r, s.mapNormal);
        }
    }
    if (dot(n, v) < 0.0f) {
        n = -n; // double-sided, or a face that turned away
    }
    float3 color = s.emissive;
    const float shadow = shadow_factor(in.world, n, u, shadowMap);
    color += brdf_light(s, n, v, u.keyDir.xyz, u.keyColor.rgb, u.keyResponse.xy) *
             shadow;
    const uint count = uint(u.params.z);
    for (uint i = 0; i < count; ++i) {
        device const GpuLight &light = lights[i];
        if (light.params.x == 0.0f) {
            color += brdf_light(s, n, v, -light.direction.xyz, light.color.rgb, light.response.xy);
        } else {
            color += point_light(s, n, v, in.world, light);
        }
    }
    // The dome: its irradiance over the hemisphere, and a reflection.
    const float mips = max(u.params.w - 1.0f, 0.0f);
    const float3 sky = dome_radiance(n, mips, u, dome);
    const float nv = max(dot(n, v), 0.0f);
    const float3 F = s.f0 + (max(float3(1.0f - s.roughness), s.f0) - s.f0) * pow(1.0f - nv, 5.0f);
    color += s.base * (1.0f - s.metallic) * (1.0f - F) * sky;
    const float3 r = reflect(-v, n);
    color += F * dome_radiance(r, s.roughness * mips, u, dome) * (1.0f - s.roughness * 0.7f);
    return float4(color * s.opacity, s.opacity);
}

// The sky behind everything: the dome's radiance along each view ray.
struct SkyOut {
    float4 position [[position]];
    float2 ndc;
};

vertex SkyOut vs_fullscreen(uint vid [[vertex_id]])
{
    const float2 p = float2((vid << 1) & 2, vid & 2) * 2.0f - 1.0f;
    SkyOut out;
    out.position = float4(p, 0.0f, 1.0f);
    out.ndc = p;
    return out;
}

fragment float4 fs_sky(SkyOut in [[stage_in]], constant FrameUniforms &u [[buffer(0)]],
                       texture2d<float> dome [[texture(1)]])
{
    const float4 a = u.invViewProj * float4(in.ndc, 1.0f, 1.0f);
    const float4 b = u.invViewProj * float4(in.ndc, 0.0001f, 1.0f);
    const float3 d = normalize(b.xyz / b.w - a.xyz / a.w);
    return float4(dome_radiance(d, 0.0f, u, dome), 1.0f);
}

// ---- Ids for picking and selection ----------------------------------------------

struct IdOut {
    uint id [[color(0)]];
    float4 normal [[color(1)]];
};

fragment IdOut fs_id(VertexOut in [[stage_in]],
                     device const GpuMaterial *materials [[buffer(1)]],
                     device const GpuGeom *geoms [[buffer(3)]],
                     constant FrameUniforms &u [[buffer(0)]])
{
    const Surface s = surface_of(materials, in.material, in.color, in.st);
    if (s.opacity <= 0.001f) {
        discard_fragment();
    }
    float3 n = normalize(in.normal);
    const float3 v = u.eye.w > 0.5f ? normalize(u.eye.xyz - in.world) : -u.forward.xyz;
    if (dot(n, v) < 0.0f) {
        n = -n;
    }
    IdOut out;
    out.id = geoms[in.geom].info.x;
    out.normal = float4(n, 1.0f);
    return out;
}

// ---- The finished frame -----------------------------------------------------------

struct SelectionStyle {
    float4 outline;
    float4 fill;
    float4 width; // x pixels
};

struct FinalUniforms {
    uint4 info;    // x selection on, y search radius, z frame width, w height
    float4 params; // x exposure scale
};

float3 aces(float3 x)
{
    const float a = 2.51f, b = 0.03f, c = 2.43f, d = 0.59f, e = 0.14f;
    return clamp((x * (a * x + b)) / (x * (c * x + d) + e), 0.0f, 1.0f);
}

float3 encode_srgb(float3 c)
{
    return select(1.055f * pow(c, 1.0f / 2.4f) - 0.055f, c * 12.92f, c <= 0.0031308f);
}

fragment float4 fs_final(SkyOut in [[stage_in]],
                         constant FinalUniforms &f [[buffer(0)]],
                         device const uint *groupOf [[buffer(1)]],
                         device const SelectionStyle *styles [[buffer(2)]],
                         texture2d<float> hdr [[texture(0)]],
                         texture2d<uint> ids [[texture(1)]])
{
    const uint2 p = uint2(in.position.xy);
    float3 c = hdr.read(p).rgb * f.params.x;
    c = encode_srgb(aces(c));
    if (f.info.x != 0u) {
        const uint own = groupOf[ids.read(p).r];
        if (own != 0u) {
            const float4 fill = styles[own].fill;
            c = mix(c, fill.rgb, fill.a);
        }
        // The outline: the nearest pixel of another selected group within
        // its width, drawn outside that group's silhouette.
        const int r = int(f.info.y);
        float best = 1e9f;
        uint bestGroup = 0u;
        const int2 size = int2(f.info.z, f.info.w);
        for (int y = -r; y <= r; ++y) {
            for (int x = -r; x <= r; ++x) {
                const int2 q = int2(p) + int2(x, y);
                if (any(q < 0) || any(q >= size)) {
                    continue;
                }
                const uint g = groupOf[ids.read(uint2(q)).r];
                if (g == 0u || g == own) {
                    continue;
                }
                const float d = length(float2(x, y));
                if (d < best && d <= styles[g].width.x) {
                    best = d;
                    bestGroup = g;
                }
            }
        }
        if (bestGroup != 0u) {
            const float4 o = styles[bestGroup].outline;
            const float edge = clamp(styles[bestGroup].width.x - best + 0.5f, 0.0f, 1.0f);
            c = mix(c, o.rgb, o.a * edge);
        }
    }
    return float4(c, 1.0f);
}

// ---- Path tracing --------------------------------------------------------------------

struct Rng {
    uint state;
};

float rnd(thread Rng &r)
{
    r.state = r.state * 747796405u + 2891336453u;
    uint w = ((r.state >> ((r.state >> 28u) + 4u)) ^ r.state) * 277803737u;
    w = (w >> 22u) ^ w;
    return float(w) * (1.0f / 4294967296.0f);
}

float3 orthonormal_x(float3 n)
{
    return abs(n.x) > 0.9f ? normalize(cross(n, float3(0, 1, 0))) : normalize(cross(n, float3(1, 0, 0)));
}

float3 cosine_dir(float3 n, thread Rng &r)
{
    const float u1 = rnd(r), u2 = rnd(r);
    const float rr = sqrt(u1), phi = 2.0f * kPi * u2;
    const float3 t = orthonormal_x(n);
    const float3 b = cross(n, t);
    return normalize(t * (rr * cos(phi)) + b * (rr * sin(phi)) + n * sqrt(max(1.0f - u1, 0.0f)));
}

float3 ggx_half(float3 n, float a, thread Rng &r)
{
    const float u1 = rnd(r), u2 = rnd(r);
    const float phi = 2.0f * kPi * u2;
    const float ct = sqrt((1.0f - u1) / (1.0f + (a * a - 1.0f) * u1));
    const float st = sqrt(max(1.0f - ct * ct, 0.0f));
    const float3 t = orthonormal_x(n);
    const float3 b = cross(n, t);
    return normalize(t * (st * cos(phi)) + b * (st * sin(phi)) + n * ct);
}

float3 cone_dir(float3 axis, float halfAngle, thread Rng &r)
{
    if (halfAngle <= 0.0f) {
        return axis;
    }
    const float ct = mix(1.0f, cos(halfAngle), rnd(r));
    const float st = sqrt(max(1.0f - ct * ct, 0.0f));
    const float phi = 2.0f * kPi * rnd(r);
    const float3 t = orthonormal_x(axis);
    const float3 b = cross(axis, t);
    return normalize(t * (st * cos(phi)) + b * (st * sin(phi)) + axis * ct);
}

constant uint kMaskCamera = 1u;
constant uint kMaskShadow = 2u;

struct Hit {
    bool hit;
    float distance;
    uint geom;
    uint triangle;
    float2 bary;
};

Hit trace(ray r, instance_acceleration_structure accel, uint mask, device const uint *instanceGeom)
{
    intersector<triangle_data, instancing> isect;
    isect.assume_geometry_type(geometry_type::triangle);
    isect.force_opacity(forced_opacity::opaque);
    const auto result = isect.intersect(r, accel, mask);
    Hit h;
    h.hit = result.type != intersection_type::none;
    h.distance = result.distance;
    h.geom = h.hit ? instanceGeom[result.instance_id] : 0u;
    h.triangle = result.primitive_id;
    h.bary = result.triangle_barycentric_coord;
    return h;
}

// Shadow rays pass through translucent surfaces, dimmed by their opacity.
float3 transmittance(float3 origin, float3 dir, float tmax, instance_acceleration_structure accel,
                     device const uint *instanceGeom, device const GpuGeom *geoms,
                     device const GpuMaterial *materials)
{
    float3 t = float3(1.0f);
    float3 o = origin;
    float left = tmax;
    for (int i = 0; i < 8; ++i) {
        ray r(o, dir, 1e-4f, left);
        const Hit h = trace(r, accel, kMaskShadow, instanceGeom);
        if (!h.hit) {
            return t;
        }
        device const GpuGeom &g = geoms[h.geom];
        const int material = int(g.triMaterial[h.triangle]);
        const uint c0 = h.triangle * 3u;
        const float w0 = 1.0f - h.bary.x - h.bary.y;
        float4 color = g.constColor;
        if (g.cornerColors) {
            color = g.cornerColors[c0] * w0 + g.cornerColors[c0 + 1] * h.bary.x + g.cornerColors[c0 + 2] * h.bary.y;
        }
        float2 st = float2(0.0f);
        if (g.cornerST) {
            st = g.cornerST[c0] * w0 + g.cornerST[c0 + 1] * h.bary.x + g.cornerST[c0 + 2] * h.bary.y;
        }
        const Surface s = surface_of(materials, material == int(0xffffffffu) ? -1 : material + int(g.info.w), color, st);
        t *= 1.0f - s.opacity;
        if (all(t < 1e-3f)) {
            return float3(0.0f);
        }
        o = o + dir * (h.distance + 1e-4f);
        left -= h.distance + 1e-4f;
        if (left <= 0.0f) {
            return t;
        }
    }
    return t;
}

// Where a ray meets a light's shape, or INFINITY.
float light_shape_hit(float3 o, float3 d, device const GpuLight &l)
{
    const float shape = l.params.w;
    const float3 c = l.position.xyz;
    if (shape == kShapeSphere) {
        const float3 oc = o - c;
        const float b = dot(oc, d);
        const float q = dot(oc, oc) - l.params.y * l.params.y;
        const float disc = b * b - q;
        if (disc < 0.0f) {
            return INFINITY;
        }
        const float t = -b - sqrt(disc);
        return t > 1e-4f ? t : INFINITY;
    }
    if (shape == kShapeDisk || shape == kShapeRect) {
        // One-sided: seen from the side it shines to.
        const float3 n = l.direction.xyz;
        const float dn = dot(d, n);
        if (dn >= 0.0f) {
            return INFINITY;
        }
        const float t = dot(c - o, n) / dn;
        if (t <= 1e-4f) {
            return INFINITY;
        }
        const float3 p = o + d * t - c;
        if (shape == kShapeDisk) {
            return dot(p, p) <= l.params.y * l.params.y ? t : INFINITY;
        }
        return abs(dot(p, l.axisX.xyz)) <= l.axisX.w && abs(dot(p, l.axisY.xyz)) <= l.axisY.w ? t
                                                                                               : INFINITY;
    }
    if (shape == kShapeCylinder) {
        // Along the light's X axis.
        const float3 a = l.axisX.xyz;
        const float3 oc = o - c;
        const float3 dp = d - a * dot(d, a);
        const float3 op = oc - a * dot(oc, a);
        const float A = dot(dp, dp);
        const float B = 2.0f * dot(dp, op);
        const float C = dot(op, op) - l.params.y * l.params.y;
        const float disc = B * B - 4.0f * A * C;
        if (A < 1e-12f || disc < 0.0f) {
            return INFINITY;
        }
        const float t = (-B - sqrt(disc)) / (2.0f * A);
        if (t <= 1e-4f) {
            return INFINITY;
        }
        return abs(dot(oc + d * t, a)) <= l.axisX.w ? t : INFINITY;
    }
    return INFINITY;
}

// The specular albedo a surface reflects of uniform light (Karis' fit).
float3 env_albedo(float3 f0, float nv, float roughness)
{
    const float4 c0 = float4(-1.0f, -0.0275f, -0.572f, 0.022f);
    const float4 c1 = float4(1.0f, 0.0425f, 1.04f, -0.04f);
    const float4 r = roughness * c0 + c1;
    const float a004 = min(r.x * r.x, exp2(-9.28f * nv)) * r.x + r.y;
    const float2 ab = float2(-1.04f, 1.04f) * a004 + r.zw;
    return f0 * ab.x + ab.y;
}

// One path a pixel. In the real-time mode
// (u.jitter.z) one sample a frame goes to MetalFX's denoiser with the
// primary hit's depth, motion, normal, albedos and roughness; in the
// path-traced mode samples accumulate until something changes.
kernel void path_trace(uint2 pid [[thread_position_in_grid]],
                       constant FrameUniforms &u [[buffer(0)]],
                       device const GpuMaterial *materials [[buffer(1)]],
                       device const GpuLight *lights [[buffer(2)]],
                       device const GpuGeom *geoms [[buffer(3)]],
                       device const uint *instanceGeom [[buffer(4)]],
                       instance_acceleration_structure accel [[buffer(5)]],
                       texture2d<float, access::read_write> accum [[texture(0)]],
                       texture2d<float, access::write> hdr [[texture(1)]],
                       texture2d<float> dome [[texture(2)]],
                       texture2d<float, access::write> depthOut [[texture(3)]],
                       texture2d<float, access::write> motionOut [[texture(4)]],
                       texture2d<float, access::write> normalOut [[texture(5)]],
                       texture2d<float, access::write> diffuseOut [[texture(6)]],
                       texture2d<float, access::write> specularOut [[texture(7)]],
                       texture2d<float, access::write> roughnessOut [[texture(8)]],
                       texture2d<float, access::write> reactiveOut [[texture(9)]])
{
    if (pid.x >= u.info.x || pid.y >= u.info.y) {
        return;
    }
    const bool realtime = u.jitter.z > 0.5f;
    Rng rng;
    rng.state = (pid.y * u.info.x + pid.x) * 9781u + u.info.z * 6271u + 1u;
    rnd(rng);
    // Path traced: a triangle pixel filter, its radius in pixels.
    // Real time: the frame's Halton offset, which the denoiser undoes.
    float2 jitter = u.jitter.xy;
    if (!realtime) {
        const float2 e = float2(rnd(rng), rnd(rng));
        jitter = float2(e.x < 0.5f ? sqrt(2.0f * e.x) - 1.0f : 1.0f - sqrt(2.0f - 2.0f * e.x),
                        e.y < 0.5f ? sqrt(2.0f * e.y) - 1.0f : 1.0f - sqrt(2.0f - 2.0f * e.y)) *
                 u.limits.z;
    }
    // Bounce limits: any bounce up to maxBounces, and specular or
    // transmissive ones limits.y further.
    const int maxBounces = int(u.limits.x);
    const int maxSpecular = maxBounces + int(u.limits.y);
    const float2 size = float2(u.info.xy);
    const float2 ndc = float2((float(pid.x) + 0.5f + jitter.x) / size.x * 2.0f - 1.0f,
                              1.0f - (float(pid.y) + 0.5f + jitter.y) / size.y * 2.0f);
    const float4 nearP = u.invViewProj * float4(ndc, 1.0f, 1.0f);
    const float4 farP = u.invViewProj * float4(ndc, 0.0001f, 1.0f);
    float3 origin = nearP.xyz / nearP.w;
    float3 dir = normalize(farP.xyz / farP.w - origin);
    const float3 primaryDir = dir;

    float3 radiance = float3(0.0f);
    float3 throughput = float3(1.0f);
    bool seenSurface = false;
    bool diffuseBounce = false; // the dome was gathered at the last hit
    float depth = 0.0f;
    float2 motion = float2(0.0f);
    float3 auxNormal = float3(0.0f);
    float3 auxDiffuse = float3(1.0f);
    float3 auxSpecular = float3(0.0f);
    float auxRoughness = 1.0f;
    float reactive = 0.0f;
    const float mips = max(u.params.w - 1.0f, 0.0f);

    // What the first surface sends straight back (its emission and the
    // lights it sees): the firefly clamp holds bounced light only.
    float3 direct = float3(0.0f);
    bool leftFirst = false;
    for (int bounce = 0, passes = 0; bounce <= maxSpecular && passes < 64; ++passes) {
        if (bounce >= 1 && !leftFirst) {
            direct = radiance;
            leftFirst = true;
        }
        ray r(origin, dir, bounce == 0 ? 0.0f : 1e-4f, INFINITY);
        const Hit h = trace(r, accel, kMaskCamera, instanceGeom);
        // Lights show to the camera in front of a surface: against the sky
        // (a ray that meets nothing) they do not, nor outside their shaping
        // cone.
        if (bounce == 0 && h.hit) {
            float nearest = h.distance;
            float3 seen = float3(0.0f);
            const uint lightCount = uint(u.params.z);
            for (uint i = 0; i < lightCount; ++i) {
                const float t = light_shape_hit(origin, dir, lights[i]);
                if (t < nearest) {
                    nearest = t;
                    seen = lights[i].color.rgb * shaping_of(lights[i], -dir);
                }
            }
            if (any(seen > 0.0f)) {
                // A light's shape shows far dimmer than it shines, at
                // 1/27 of its radiance.
                radiance += throughput * seen * (1.0f / 27.0f);
                break;
            }
        }
        if (!h.hit) {
            if (!diffuseBounce) {
                radiance += throughput * dome_radiance(dir, bounce == 0 ? 0.0f : mips * 0.5f, u, dome);
            }
            break;
        }
        device const GpuGeom &g = geoms[h.geom];
        const uint c0 = h.triangle * 3u;
        const float w0 = 1.0f - h.bary.x - h.bary.y;
        const float3 nl = float3(g.cornerNormals[c0]) * w0 + float3(g.cornerNormals[c0 + 1]) * h.bary.x +
                          float3(g.cornerNormals[c0 + 2]) * h.bary.y;
        float3 n = normalize((g.normalWorld * float4(nl, 0.0f)).xyz);
        float4 color = g.constColor;
        if (g.cornerColors) {
            color = g.cornerColors[c0] * w0 + g.cornerColors[c0 + 1] * h.bary.x + g.cornerColors[c0 + 2] * h.bary.y;
        }
        float2 st = float2(0.0f);
        if (g.cornerST) {
            st = g.cornerST[c0] * w0 + g.cornerST[c0 + 1] * h.bary.x + g.cornerST[c0 + 2] * h.bary.y;
        }
        const uint mi = g.triMaterial[h.triangle];
        const Surface s = surface_of(materials, mi == 0xffffffffu ? -1 : int(mi + g.info.w), color, st);
        const float3 p = origin + dir * h.distance;
        if (s.hasMapNormal && g.cornerST) {
            // The tangents of the triangle's st, for its normal map.
            const float3 q0 = (g.world * float4(float3(g.points[g.triPoints[c0]]), 1.0f)).xyz;
            const float3 q1 = (g.world * float4(float3(g.points[g.triPoints[c0 + 1]]), 1.0f)).xyz;
            const float3 q2 = (g.world * float4(float3(g.points[g.triPoints[c0 + 2]]), 1.0f)).xyz;
            const float2 du1 = g.cornerST[c0 + 1] - g.cornerST[c0];
            const float2 du2 = g.cornerST[c0 + 2] - g.cornerST[c0];
            const float det = du1.x * du2.y - du1.y * du2.x;
            if (abs(det) > 1e-12f) {
                const float r = 1.0f / det;
                const float3 dp1 = q1 - q0, dp2 = q2 - q0;
                n = perturb_normal(n, (dp1 * du2.y - dp2 * du1.y) * r, (dp2 * du1.x - dp1 * du2.x) * r, s.mapNormal);
            }
        }
        // Translucency: a share of the rays go on through. With an ior the
        // surface is glass that refracts, or reflects by Fresnel; at an ior
        // of 1 (the onion skin's ghosts) it is a thin wall light passes
        // straight through.
        if (rnd(rng) >= s.opacity) {
            if (s.ior <= 1.001f) {
                origin = p + dir * 1e-4f;
                continue;
            }
            if (bounce >= maxSpecular) {
                break;
            }
            const bool entering = dot(dir, n) < 0.0f;
            const float3 nn = entering ? n : -n;
            const float eta = entering ? 1.0f / s.ior : s.ior;
            const float cosi = clamp(-dot(dir, nn), 0.0f, 1.0f);
            const float f0 = ((s.ior - 1.0f) / (s.ior + 1.0f)) * ((s.ior - 1.0f) / (s.ior + 1.0f));
            const float fr = f0 + (1.0f - f0) * pow(1.0f - cosi, 5.0f);
            const float3 refracted = refract(dir, nn, eta);
            if (dot(refracted, refracted) < 1e-6f || rnd(rng) < fr) {
                dir = reflect(dir, nn);
                origin = p + nn * 1e-4f;
            } else {
                dir = normalize(refracted);
                origin = p - nn * 1e-4f;
            }
            diffuseBounce = false;
            ++bounce;
            continue;
        }
        const float3 v = -dir;
        if (dot(n, v) < 0.0f) {
            n = -n;
        }
        const float nv = max(dot(n, v), 1e-4f);
        if (!seenSurface) {
            seenSurface = true;
            const float4 clip = u.viewProj * float4(p, 1.0f);
            depth = clip.z / clip.w;
            // Where this point of the surface was last frame: the same
            // barycentric point of last frame's triangle, placed by last
            // frame's matrix.
            const uint3 corners = uint3(g.triPoints[c0], g.triPoints[c0 + 1], g.triPoints[c0 + 2]);
            const float3 before = float3(g.prevPoints[corners.x]) * w0 + float3(g.prevPoints[corners.y]) * h.bary.x +
                                  float3(g.prevPoints[corners.z]) * h.bary.y;
            const float4 was = u.prevViewProj * (g.prevWorld * float4(before, 1.0f));
            reactive = (g.info.y & kReactive) != 0u ? 1.0f : 0.0f;
            const float2 now = clip.xy / clip.w;
            const float2 then = was.xy / was.w;
            motion = (then - now) * float2(0.5f, -0.5f);
            auxNormal = n;
            // An emissive surface's texture is detail the denoiser must keep,
            // not light to smooth: its exposed emission joins the albedo.
            auxDiffuse = saturate(s.base * (1.0f - s.metallic) + s.emissive * u.forward.w);
            auxSpecular = env_albedo(s.f0, nv, s.roughness);
            auxRoughness = s.roughness;
        }
        const float3 lifted = p + n * 1e-4f;
        radiance += throughput * s.emissive;
        const float3 F = fresnel(s.f0, nv);
        const float coatF = s.coat * fresnel(float3(0.04f), nv).x;
        // The diffuse albedo. Light gathered or bounced along l reaches it
        // through Fresnel at both the view's and the light's angle, their
        // geometric mean.
        const float3 diffuseWeight = s.base * (1.0f - s.metallic) * (1.0f - coatF);
        // The key light, through a cone as wide as its angle.
        if (any(u.keyColor.rgb > 0.0f)) {
            const float3 l = cone_dir(u.keyDir.xyz, u.params.x, rng);
            if (dot(n, l) > 0.0f) {
                const float3 vis = transmittance(lifted, l, INFINITY, accel, instanceGeom, geoms, materials);
                radiance += throughput * brdf_light(s, n, v, l, u.keyColor.rgb, u.keyResponse.xy) * vis;
            }
        }
        const uint count = uint(u.params.z);
        for (uint i = 0; i < count; ++i) {
            device const GpuLight &light = lights[i];
            float3 l;
            float3 e;
            float tmax = INFINITY;
            if (light.params.x == 0.0f) {
                l = -light.direction.xyz;
                e = light.color.rgb;
            } else {
                const float3 sample = light.position.xyz + (float3(rnd(rng), rnd(rng), rnd(rng)) - 0.5f) * 2.0f * light.params.y;
                const float3 to = sample - lifted;
                const float d2 = max(dot(to, to), 1e-6f);
                l = to * rsqrt(d2);
                tmax = sqrt(d2) - 1e-3f;
                float facing = 1.0f;
                if (light.params.x == 2.0f) {
                    facing = max(dot(-l, light.direction.xyz), 0.0f);
                }
                e = light.color.rgb * light.params.z * facing / d2 * shaping_of(light, -l);
            }
            if (dot(n, l) > 0.0f && any(e > 0.0f)) {
                const float3 vis = transmittance(lifted, l, tmax, accel, instanceGeom, geoms, materials);
                radiance += throughput * brdf_light(s, n, v, l, e, light.response.xy) * vis;
            }
        }
        // The dome through the diffuse lobe, gathered here with a shadow
        // ray along a cosine-weighted direction: its estimate is the dome's
        // radiance times the diffuse albedo times what the ray sees.
        if (any(diffuseWeight > 0.0f)) {
            const float3 l = cosine_dir(n, rng);
            const float3 sky = dome_radiance(l, mips * 0.5f, u, dome);
            if (any(sky > 0.0f)) {
                const float3 vis = transmittance(lifted, l, INFINITY, accel, instanceGeom, geoms, materials);
                radiance += throughput * diffuseWeight * sqrt((1.0f - F) * (1.0f - fresnel(s.f0, max(dot(n, l), 0.0f)))) * sky * vis;
            }
        }
        // The next direction: the specular lobe or the diffuse one, by how
        // much each reflects.
        const float specWeight = clamp(max(F.r, max(F.g, F.b)), 0.05f, 0.95f);
        const float a = s.roughness * s.roughness;
        float3 next;
        if (bounce >= maxSpecular) {
            break;
        }
        // The clearcoat first, by its Fresnel weight; what it lets through
        // goes on to the layers under it.
        const float coatPick = coatF > 0.0f ? clamp(coatF, 0.05f, 0.95f) : 0.0f;
        if (coatPick > 0.0f && rnd(rng) < coatPick) {
            const float ac = s.coatRoughness * s.coatRoughness;
            const float3 hv = ggx_half(n, ac, rng);
            next = reflect(-v, hv);
            const float nl2 = dot(n, next);
            if (nl2 <= 0.0f) {
                break;
            }
            const float vh = max(dot(v, hv), 1e-4f);
            const float Fc = s.coat * fresnel(float3(0.04f), vh).x;
            const float weight = smith_g1(nl2, ac) * smith_g1(nv, ac) * vh / max(nv * max(dot(n, hv), 1e-4f), 1e-4f);
            throughput *= Fc * weight / coatPick;
            diffuseBounce = false;
            origin = lifted;
            dir = next;
            ++bounce;
            continue;
        }
        throughput *= (1.0f - coatF) / (1.0f - coatPick);
        if (rnd(rng) < specWeight) {
            const float3 hv = ggx_half(n, a, rng);
            next = reflect(-v, hv);
            const float nl2 = dot(n, next);
            if (nl2 <= 0.0f) {
                break;
            }
            const float vh = max(dot(v, hv), 1e-4f);
            const float3 Fh = fresnel(s.f0, vh);
            const float weight = smith_g1(nl2, a) * smith_g1(nv, a) * vh / max(nv * max(dot(n, hv), 1e-4f), 1e-4f);
            throughput *= Fh * weight / specWeight;
            diffuseBounce = false;
        } else {
            if (bounce >= maxBounces) {
                break;
            }
            next = cosine_dir(n, rng);
            throughput *= diffuseWeight * sqrt((1.0f - F) * (1.0f - fresnel(s.f0, max(dot(n, next), 0.0f)))) / (1.0f - specWeight);
            diffuseBounce = true;
        }
        origin = lifted;
        dir = next;
        ++bounce;
        if (bounce >= 2) {
            const float q = clamp(max(throughput.r, max(throughput.g, throughput.b)), 0.05f, 0.95f);
            if (rnd(rng) > q) {
                break;
            }
            throughput /= q;
        }
    }
    // Fireflies: no bounced light brighter than 64 times white once exposed.
    if (!leftFirst) {
        direct = radiance;
    }
    radiance = direct + min(radiance - direct, float3(64.0f / max(u.forward.w, 1e-6f)));
    if (!seenSurface) {
        // The sky: it moves only with the camera.
        const float4 clip = u.viewProj * float4(primaryDir, 0.0f);
        const float4 was = u.prevViewProj * float4(primaryDir, 0.0f);
        if (clip.w > 1e-6f && was.w > 1e-6f) {
            motion = (was.xy / was.w - clip.xy / clip.w) * float2(0.5f, -0.5f);
        }
    }
    if (realtime) {
        // Exposed already: the denoiser works on display-range colour.
        hdr.write(float4(radiance * u.forward.w, 1.0f), pid);
        depthOut.write(float4(depth), pid);
        motionOut.write(float4(motion, 0.0f, 0.0f), pid);
        normalOut.write(float4(auxNormal, 0.0f), pid);
        diffuseOut.write(float4(auxDiffuse, 1.0f), pid);
        specularOut.write(float4(auxSpecular, 1.0f), pid);
        roughnessOut.write(float4(auxRoughness), pid);
        reactiveOut.write(float4(reactive), pid);
        return;
    }
    const float total = float(u.info.w);
    const float3 sum = total > 0.0f ? accum.read(pid).rgb * total : float3(0.0f);
    const float3 mean = (sum + radiance) / (total + 1.0f);
    accum.write(float4(mean, 1.0f), pid);
    hdr.write(float4(mean, 1.0f), pid);
}
)MSL";

} // namespace ovrig::render::metal

#endif // OVRIG_RENDER_METAL_SHADERS_H
