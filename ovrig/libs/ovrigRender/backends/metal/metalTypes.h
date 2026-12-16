// The structs the Metal backend's shaders read, as the CPU writes them. Each
// mirrors the struct of the same name in metalShaders.h; the static_asserts
// hold the sizes the shader side lays out.
#ifndef OVRIG_RENDER_METAL_TYPES_H
#define OVRIG_RENDER_METAL_TYPES_H

#import <Metal/Metal.h>
#include <simd/simd.h>

#include <cstdint>

namespace ovrig::render::metal {

struct FrameUniforms {
    simd_float4x4 viewProj;
    simd_float4x4 invViewProj;
    simd_float4x4 shadowViewProj;
    simd_float4 eye;
    simd_float4 forward;
    simd_float4 keyDir;
    simd_float4 keyColor;
    simd_float4 dome;
    simd_float4 domeRow0;
    simd_float4 domeRow1;
    simd_float4 domeRow2;
    simd_float4 params;
    simd_uint4 info;
    simd_float4x4 prevViewProj;
    simd_float4 jitter;
    simd_float4 limits;
    simd_float4 keyResponse; // the key light's: x diffuse, y specular
};
static_assert(sizeof(FrameUniforms) == 464, "FrameUniforms layout");

struct GpuLight {
    simd_float4 position;
    simd_float4 direction;
    simd_float4 color;
    simd_float4 params;
    simd_float4 axisX;
    simd_float4 axisY;
    simd_float4
        shaping; // x cone angle (radians), y softness, z focus, w 1 when shaped
    simd_float4 focusTint; // rgb
    simd_float4 response;  // x diffuse, y specular
};
static_assert(sizeof(GpuLight) == 144, "GpuLight layout");

// A UsdUVTexture as the shaders read it (one a texture slot).
struct GpuTexRef {
    simd_float4 scale;
    simd_float4 bias;
    simd_float4 xform; // UsdTransform2d: scale xy, translation zw
    simd_float4 opts;  // x rotation (radians), y channel, z wrapS, w wrapT
    MTLResourceID texture;
    uint64_t pad;
};
static_assert(sizeof(GpuTexRef) == 80, "GpuTexRef layout");

constexpr uint32_t kGpuTexSlots = 10;

struct GpuMaterial {
    simd_float4 diffuse;
    simd_float4 emissive;
    simd_float4 specular;
    simd_float4 params; // x opacity, y roughness, z metallic, w ior
    simd_float4
        coat; // x clearcoat, y its roughness, z occlusion, w emission scale
    simd_uint4 flags; // x textured slots (a bit each), z specular workflow
    simd_float4
        extra; // x opacity threshold; row 0: y, z the default coat and its roughness, w the default roughness
    GpuTexRef tex[kGpuTexSlots];
};
static_assert(sizeof(GpuMaterial) == 912, "GpuMaterial layout");

struct GpuGeom {
    simd_float4x4 world;
    simd_float4x4 normalWorld;
    simd_float4x4 prevWorld;
    uint64_t points;
    uint64_t triPoints;
    uint64_t cornerNormals;
    uint64_t cornerColors;
    uint64_t cornerST;
    uint64_t triMaterial;
    uint64_t prevPoints;
    uint64_t pad;
    simd_float4 constColor;
    simd_uint4 info; // x pick id, y flags, z selection group, w material base
};
static_assert(sizeof(GpuGeom) == 288, "GpuGeom layout");

struct DrawArgs {
    uint32_t geom;
    uint32_t firstTriangle;
    int32_t material;
    uint32_t pad;
};

struct SelectionStyle {
    simd_float4 outline;
    simd_float4 fill;
    simd_float4 width;
};

struct FinalUniforms {
    simd_uint4 info;
    simd_float4 params;
};

struct PresentUniforms {
    simd_int4 scene;
    simd_float4 params;
    simd_int4 glass; // xy its top-left in the window, zw its size
};

constexpr uint32_t kDoubleSided = 1u;
constexpr uint32_t kLeftHanded = 2u;
constexpr uint32_t kCastsShadow = 4u;
constexpr uint32_t kReactive = 8u;
constexpr uint32_t kNoMaterial = 0xffffffffu;

} // namespace ovrig::render::metal

#endif // OVRIG_RENDER_METAL_TYPES_H
