// The Metal backend (macOS): ovRig's own renderer behind the render
// library's contract. See ovrig/docs/architecture.md, "Metal backend".
//
// Shape: three scene stores (sceneData.h), read through OpenUSD: the stage
// itself, the onion skin's ghost layer at /OvRig/Ghosts and the weight heat
// layer at /OvRig/Heat. Each drawable prim's points, triangles and corner
// attributes live in shared MTLBuffers that poses write into. A frame is either rasterised (shadowed key light, dome,
// the stage's other lights, UsdPreviewSurface) or path traced on Metal's
// ray-tracing acceleration structures, refit as poses move points and
// accumulated until something changes. Picking reads an id target drawn in
// the same frame; selection outlines are drawn from it in the pass that
// tone maps the frame into 8-bit RGBA, which is what read_color returns and
// what the Metal presenter (presenterMetal.mm) composites under the overlay.
#include "backend.h"
#include "metalShaders.h"
#include "metalTypes.h"
#include "sceneData.h"

#import <Foundation/Foundation.h>
#import <ImageIO/ImageIO.h>
#import <Metal/Metal.h>
#import <MetalFX/MetalFX.h>

// MetalFX's temporal denoiser came with the macOS 26 SDK. Built with an
// older SDK the real-time mode has none, and a frame is traced or rasterised
// as on a device that cannot denoise.
#if defined(__MAC_OS_X_VERSION_MAX_ALLOWED) && \
    __MAC_OS_X_VERSION_MAX_ALLOWED >= 260000
#define OVRIG_METAL_DENOISER 1
typedef id<MTLFXTemporalDenoisedScaler> OvrigDenoiser;
#else
#define OVRIG_METAL_DENOISER 0
typedef id OvrigDenoiser;
#endif

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#if !__has_feature(objc_arc)
#error "metalBackend.mm is built with ARC (-fobjc-arc)"
#endif

namespace ovrig::render {
namespace {

using namespace ovrig::render::metal;

constexpr double kPi = 3.14159265358979323846;
constexpr const char *kGhostsPath = "/OvRig/Ghosts";
constexpr const char *kHeatPath = "/OvRig/Heat";
constexpr NSUInteger kSamples = 4;
constexpr NSUInteger kShadowSize = 2048;
// Scene radiance to display, before the ACES curve: the default dome (300)
// seen directly shows as sRGB grey 168. A physical camera at ISO 100,
// 1/50 s and f/5 gives nearly the same (0.0008). OVRIG_METAL_EXPOSURE
// scales it.
constexpr float kExposure = 1.0f / 1141.44f;
// Frames the denoiser takes a geom's pixels fresh after its colours change.
constexpr uint32_t kReactiveFrames = 3;

ovrig_status_t
Fail(std::string message)
{
    SetLastError("metal backend: " + std::move(message));
    return OVRIG_ERROR;
}

// ---- Row-vector 4x4 doubles, OpenUSD's convention ------------------------

struct M4 {
    double m[16] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
};

M4
Mul(const M4 &a, const M4 &b)
{
    M4 r;
    for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 4; ++j) {
            double s = 0.0;
            for (int k = 0; k < 4; ++k) {
                s += a.m[i * 4 + k] * b.m[k * 4 + j];
            }
            r.m[i * 4 + j] = s;
        }
    }
    return r;
}

M4
Transpose(const M4 &a)
{
    M4 r;
    for (int i = 0; i < 4; ++i) {
        for (int j = 0; j < 4; ++j) {
            r.m[i * 4 + j] = a.m[j * 4 + i];
        }
    }
    return r;
}

M4
Inverse(const M4 &a)
{
    const double *m = a.m;
    double inv[16];
    inv[0] = m[5] * m[10] * m[15] - m[5] * m[11] * m[14] - m[9] * m[6] * m[15] +
             m[9] * m[7] * m[14] + m[13] * m[6] * m[11] - m[13] * m[7] * m[10];
    inv[4] = -m[4] * m[10] * m[15] + m[4] * m[11] * m[14] +
             m[8] * m[6] * m[15] - m[8] * m[7] * m[14] - m[12] * m[6] * m[11] +
             m[12] * m[7] * m[10];
    inv[8] = m[4] * m[9] * m[15] - m[4] * m[11] * m[13] - m[8] * m[5] * m[15] +
             m[8] * m[7] * m[13] + m[12] * m[5] * m[11] - m[12] * m[7] * m[9];
    inv[12] = -m[4] * m[9] * m[14] + m[4] * m[10] * m[13] +
              m[8] * m[5] * m[14] - m[8] * m[6] * m[13] - m[12] * m[5] * m[10] +
              m[12] * m[6] * m[9];
    inv[1] = -m[1] * m[10] * m[15] + m[1] * m[11] * m[14] +
             m[9] * m[2] * m[15] - m[9] * m[3] * m[14] - m[13] * m[2] * m[11] +
             m[13] * m[3] * m[10];
    inv[5] = m[0] * m[10] * m[15] - m[0] * m[11] * m[14] - m[8] * m[2] * m[15] +
             m[8] * m[3] * m[14] + m[12] * m[2] * m[11] - m[12] * m[3] * m[10];
    inv[9] = -m[0] * m[9] * m[15] + m[0] * m[11] * m[13] +
             m[8] * m[1] * m[15] - m[8] * m[3] * m[13] - m[12] * m[1] * m[11] +
             m[12] * m[3] * m[9];
    inv[13] = m[0] * m[9] * m[14] - m[0] * m[10] * m[13] - m[8] * m[1] * m[14] +
              m[8] * m[2] * m[13] + m[12] * m[1] * m[10] - m[12] * m[2] * m[9];
    inv[2] = m[1] * m[6] * m[15] - m[1] * m[7] * m[14] - m[5] * m[2] * m[15] +
             m[5] * m[3] * m[14] + m[13] * m[2] * m[7] - m[13] * m[3] * m[6];
    inv[6] = -m[0] * m[6] * m[15] + m[0] * m[7] * m[14] + m[4] * m[2] * m[15] -
             m[4] * m[3] * m[14] - m[12] * m[2] * m[7] + m[12] * m[3] * m[6];
    inv[10] = m[0] * m[5] * m[15] - m[0] * m[7] * m[13] - m[4] * m[1] * m[15] +
              m[4] * m[3] * m[13] + m[12] * m[1] * m[7] - m[12] * m[3] * m[5];
    inv[14] = -m[0] * m[5] * m[14] + m[0] * m[6] * m[13] +
              m[4] * m[1] * m[14] - m[4] * m[2] * m[13] - m[12] * m[1] * m[6] +
              m[12] * m[2] * m[5];
    inv[3] = -m[1] * m[6] * m[11] + m[1] * m[7] * m[10] + m[5] * m[2] * m[11] -
             m[5] * m[3] * m[10] - m[9] * m[2] * m[7] + m[9] * m[3] * m[6];
    inv[7] = m[0] * m[6] * m[11] - m[0] * m[7] * m[10] - m[4] * m[2] * m[11] +
             m[4] * m[3] * m[10] + m[8] * m[2] * m[7] - m[8] * m[3] * m[6];
    inv[11] = -m[0] * m[5] * m[11] + m[0] * m[7] * m[9] + m[4] * m[1] * m[11] -
              m[4] * m[3] * m[9] - m[8] * m[1] * m[7] + m[8] * m[3] * m[5];
    inv[15] = m[0] * m[5] * m[10] - m[0] * m[6] * m[9] - m[4] * m[1] * m[10] +
              m[4] * m[2] * m[9] + m[8] * m[1] * m[6] - m[8] * m[2] * m[5];
    double det = m[0] * inv[0] + m[1] * inv[4] + m[2] * inv[8] + m[3] * inv[12];
    M4 r;
    if (std::fabs(det) < 1e-300) {
        return r;
    }
    det = 1.0 / det;
    for (int i = 0; i < 16; ++i) {
        r.m[i] = inv[i] * det;
    }
    return r;
}

double
Det3(const M4 &a)
{
    const double *m = a.m;
    return m[0] * (m[5] * m[10] - m[6] * m[9]) -
           m[1] * (m[4] * m[10] - m[6] * m[8]) +
           m[2] * (m[4] * m[9] - m[5] * m[8]);
}

// A row-vector matrix as the column-vector float4x4 a shader multiplies
// with: the same sixteen numbers in the same order.
simd_float4x4
ToSimd(const M4 &a)
{
    simd_float4x4 r;
    for (int c = 0; c < 4; ++c) {
        r.columns[c] = simd_make_float4(float(a.m[c * 4 + 0]),
                                        float(a.m[c * 4 + 1]),
                                        float(a.m[c * 4 + 2]),
                                        float(a.m[c * 4 + 3]));
    }
    return r;
}

simd_float3
Row3(const M4 &a, int row)
{
    return simd_make_float3(float(a.m[row * 4]), float(a.m[row * 4 + 1]),
                            float(a.m[row * 4 + 2]));
}

simd_float3
Normalized(simd_float3 v)
{
    const float len = simd_length(v);
    return len > 1e-20f ? v / len : simd_make_float3(0, 0, 1);
}

// ---- Images ------------------------------------------------------------------

// Loads an image file into a mipmapped texture: 8-bit sRGB for colour maps,
// 8-bit with its values as stored for data (`srgb` false: roughness, normal
// maps), 32-bit float linear for a dome. Premultiplied, as Core Graphics
// draws.
id<MTLTexture>
LoadTexture(id<MTLDevice> device, id<MTLCommandQueue> queue,
            const std::string &path, bool hdr, bool srgb = true)
{
    NSURL *url = [NSURL fileURLWithPath:[NSString stringWithUTF8String:path.c_str()]];
    CGImageSourceRef source = CGImageSourceCreateWithURL((__bridge CFURLRef)url, nullptr);
    if (!source) {
        return nil;
    }
    NSDictionary *options = @{(id)kCGImageSourceShouldAllowFloat : @(hdr)};
    CGImageRef image = CGImageSourceCreateImageAtIndex(
        source, 0, (__bridge CFDictionaryRef)options);
    CFRelease(source);
    if (!image) {
        return nil;
    }
    const size_t width = CGImageGetWidth(image);
    const size_t height = CGImageGetHeight(image);
    const size_t pixel = hdr ? 16 : 4;
    std::vector<uint8_t> pixels(width * height * pixel);
    // Data is drawn in its own colour space so no value changes on the way.
    CGColorSpaceRef own = CGImageGetColorSpace(image);
    CGColorSpaceRef space =
        !hdr && !srgb && own &&
                CGColorSpaceGetModel(own) == kCGColorSpaceModelRGB
            ? CGColorSpaceRetain(own)
            : CGColorSpaceCreateWithName(hdr ? kCGColorSpaceExtendedLinearSRGB
                                             : kCGColorSpaceSRGB);
    const uint32_t info =
        hdr ? uint32_t(kCGImageAlphaPremultipliedLast) |
                  uint32_t(kCGBitmapFloatComponents) |
                  uint32_t(kCGBitmapByteOrder32Little)
            : uint32_t(kCGImageAlphaPremultipliedLast) |
                  uint32_t(kCGBitmapByteOrder32Big);
    CGContextRef context =
        CGBitmapContextCreate(pixels.data(), width, height, hdr ? 32 : 8,
                              width * pixel, space, info);
    CGColorSpaceRelease(space);
    if (!context) {
        CGImageRelease(image);
        return nil;
    }
    CGContextDrawImage(context, CGRectMake(0, 0, width, height), image);
    CGContextRelease(context);
    CGImageRelease(image);
    MTLTextureDescriptor *desc = [MTLTextureDescriptor
        texture2DDescriptorWithPixelFormat:hdr    ? MTLPixelFormatRGBA32Float
                                           : srgb ? MTLPixelFormatRGBA8Unorm_sRGB
                                                  : MTLPixelFormatRGBA8Unorm
                                     width:width
                                    height:height
                                 mipmapped:YES];
    desc.usage = MTLTextureUsageShaderRead;
    desc.storageMode = MTLStorageModeShared;
    id<MTLTexture> texture = [device newTextureWithDescriptor:desc];
    [texture replaceRegion:MTLRegionMake2D(0, 0, width, height)
               mipmapLevel:0
                 withBytes:pixels.data()
               bytesPerRow:width * pixel];
    id<MTLCommandBuffer> commands = [queue commandBuffer];
    id<MTLBlitCommandEncoder> blit = [commands blitCommandEncoder];
    [blit generateMipmapsForTexture:texture];
    [blit endEncoding];
    [commands commit];
    [commands waitUntilCompleted];
    return texture;
}

// ---- Expanding primvars onto triangle corners --------------------------------

// The value index a primvar gives triangle `t`'s corner `c` (0..2).
int64_t
ValueIndex(const Primvar &pv, const Geom &g, size_t t, int c)
{
    int64_t i = 0;
    switch (pv.interp) {
    case Interp::None:
        return -1;
    case Interp::Constant:
        i = 0;
        break;
    case Interp::Uniform:
        i = g.triFace[t];
        break;
    case Interp::Vertex:
        i = g.triPoints[t * 3 + size_t(c)];
        break;
    case Interp::FaceVarying:
        i = g.triFaceVertex[t * 3 + size_t(c)];
        break;
    }
    if (!pv.indices.empty()) {
        if (i < 0 || size_t(i) >= pv.indices.size()) {
            return -1;
        }
        i = pv.indices[size_t(i)];
    }
    if (i < 0 || size_t(i) * pv.components + pv.components > pv.values.size()) {
        return -1;
    }
    return i;
}

bool
Varies(const Primvar &pv)
{
    return pv.interp != Interp::None &&
           !(pv.interp == Interp::Constant ||
             (pv.values.size() <= pv.components && pv.indices.empty()));
}

// The normals of the triangle corners: the authored ones, else smooth
// normals a point from the area-weighted face normals around it.
void
CornerNormals(const Geom &g, const std::vector<float> &points, bool posed,
              std::vector<float> *out)
{
    const size_t tris = g.triFace.size();
    out->assign(tris * 9, 0.0f);
    // Authored normals win even once a pose moves the points: a pose writes
    // `points` alone, and shading keeps the normals the stage authored.
    (void)posed;
    if (g.kind != GeomKind::Curves && g.kind != GeomKind::Points &&
        g.normals.interp != Interp::None) {
        bool complete = true;
        for (size_t t = 0; t < tris && complete; ++t) {
            for (int c = 0; c < 3; ++c) {
                const int64_t i = ValueIndex(g.normals, g, t, c);
                if (i < 0) {
                    complete = false;
                    break;
                }
                const float sign = g.leftHanded ? -1.0f : 1.0f;
                for (int k = 0; k < 3; ++k) {
                    (*out)[t * 9 + size_t(c) * 3 + size_t(k)] =
                        sign * g.normals.values[size_t(i) * 3 + size_t(k)];
                }
            }
        }
        if (complete) {
            return;
        }
    }
    const size_t pointCount = points.size() / 3;
    std::vector<float> acc(pointCount * 3, 0.0f);
    std::vector<float> faceNormal(size_t(g.faceCount) * 3, 0.0f);
    for (size_t t = 0; t < tris; ++t) {
        const uint32_t a = g.triPoints[t * 3], b = g.triPoints[t * 3 + 1],
                       c = g.triPoints[t * 3 + 2];
        if (a >= pointCount || b >= pointCount || c >= pointCount) {
            continue;
        }
        const float *pa = &points[a * 3], *pb = &points[b * 3],
                    *pc = &points[c * 3];
        const float e1[3] = {pb[0] - pa[0], pb[1] - pa[1], pb[2] - pa[2]};
        const float e2[3] = {pc[0] - pa[0], pc[1] - pa[1], pc[2] - pa[2]};
        const float n[3] = {e1[1] * e2[2] - e1[2] * e2[1],
                            e1[2] * e2[0] - e1[0] * e2[2],
                            e1[0] * e2[1] - e1[1] * e2[0]};
        for (uint32_t p : {a, b, c}) {
            for (int k = 0; k < 3; ++k) {
                acc[p * 3 + size_t(k)] += n[k];
            }
        }
        const size_t f = g.triFace[t];
        if (f < g.faceCount) {
            for (int k = 0; k < 3; ++k) {
                faceNormal[f * 3 + size_t(k)] += n[k];
            }
        }
    }
    // A mesh with no normals that does not subdivide is shaded flat, a
    // normal a face; a refined surface and the tubes of
    // curves are smooth.
    const float sign = g.leftHanded ? -1.0f : 1.0f;
    if (g.flatShaded) {
        for (size_t t = 0; t < tris; ++t) {
            const size_t f = g.triFace[t];
            const float *n = f < g.faceCount ? &faceNormal[f * 3] : nullptr;
            float v[3] = {0, 0, 1};
            if (n) {
                const float len = std::sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
                if (len > 1e-30f) {
                    v[0] = n[0] / len;
                    v[1] = n[1] / len;
                    v[2] = n[2] / len;
                }
            }
            for (int c = 0; c < 3; ++c) {
                for (int k = 0; k < 3; ++k) {
                    (*out)[t * 9 + size_t(c) * 3 + size_t(k)] = sign * v[k];
                }
            }
        }
        return;
    }
    for (size_t t = 0; t < tris; ++t) {
        for (int c = 0; c < 3; ++c) {
            const uint32_t p = g.triPoints[t * 3 + size_t(c)];
            const float *n = p < pointCount ? &acc[p * 3] : nullptr;
            float v[3] = {0, 0, 1};
            if (n) {
                const float len =
                    std::sqrt(n[0] * n[0] + n[1] * n[1] + n[2] * n[2]);
                if (len > 1e-30f) {
                    v[0] = n[0] / len;
                    v[1] = n[1] / len;
                    v[2] = n[2] / len;
                }
            }
            for (int k = 0; k < 3; ++k) {
                (*out)[t * 9 + size_t(c) * 3 + size_t(k)] = sign * v[k];
            }
        }
    }
}

// ---- The GPU side of a scene store ------------------------------------------

struct GeomGpu {
    id<MTLBuffer> points;
    id<MTLBuffer> triPoints;
    id<MTLBuffer> normals;
    id<MTLBuffer> colors; // nil: the constant colour
    id<MTLBuffer> st;     // nil: no texture coordinates
    id<MTLBuffer> triMaterial;
    simd_float4 constColor = simd_make_float4(0.18f, 0.18f, 0.18f, 1.0f);
    bool translucent = false;
    bool posed = false;
    // The acceleration structure for path tracing, built on first use and
    // refit when the points move.
    id<MTLAccelerationStructure> blas;
    bool blasStale = true;
    bool blasRefit = false;
    uint32_t pointCount = 0;
    uint32_t triangleCount = 0;
    // Last frame's points, for the denoiser's motion vectors: copied from
    // `points` before the first write of a frame, and once more the frame
    // after the last write.
    id<MTLBuffer> prevPoints;
    bool changedThisFrame = false;
    bool stalePrev = false;
    // Frames left in which the denoiser keeps no history for this geom: its
    // colours or material changed in place, which no motion explains.
    uint32_t reactive = 0;
};

struct Store {
    SceneData data;
    std::vector<GeomGpu> gpu;
    std::vector<M4> worlds;
    std::unordered_map<int32_t, M4> overrides; // node -> world
    // Points written to a geom (a pose, a ghost, a mapping), by path, so a
    // reload keeps them.
    std::unordered_map<std::string, std::vector<float>> posed;
    // Colours written to a geom (the heat mesh's), by path.
    std::unordered_map<std::string, std::vector<float>> colors;
    bool present = false;
    bool worldsStale = true;
    // Last frame's world matrices, for the denoiser's motion vectors.
    std::vector<M4> prevWorlds;
};

class MetalBackend final : public Backend {
public:
    ~MetalBackend() override = default;

    ovrig_status_t Open(const ovrig_render_desc_t &desc)
    {
        _device = MTLCreateSystemDefaultDevice();
        if (!_device) {
            SetLastError("metal backend: this Mac has no Metal device");
            return OVRIG_UNAVAILABLE;
        }
        _queue = [_device newCommandQueue];
        _width = std::max<uint32_t>(desc.width, 1);
        _height = std::max<uint32_t>(desc.height, 1);
        if (const char *exposure = std::getenv("OVRIG_METAL_EXPOSURE")) {
            const float scale = float(std::atof(exposure));
            if (scale > 0.0f) {
                _exposure = kExposure * scale;
            }
        }
        if (!MakePipelines()) {
            return OVRIG_UNAVAILABLE;
        }
        const std::string root =
            desc.root_layer.data
                ? std::string(desc.root_layer.data, desc.root_layer.size)
                : std::string();
        std::string error;
        // The earliest time until a pose says which time it is.
        if (!LoadRootLayer(root, -1.7976931348623157e308, &_main.data,
                           &error)) {
            SetLastError(error);
            return OVRIG_UNAVAILABLE;
        }
        _main.present = true;
        UploadStore(&_main);
        MakeTargets();
        return OVRIG_OK;
    }

    ovrig_render_backend_t Kind() const override
    {
        return OVRIG_RENDER_METAL;
    }

    void *MetalDevice() override
    {
        return (__bridge void *)_device;
    }

    void *MetalCommandQueue() override
    {
        return (__bridge void *)_queue;
    }

    ovrig_status_t Resize(uint32_t width, uint32_t height) override
    {
        _width = std::max<uint32_t>(width, 1);
        _height = std::max<uint32_t>(height, 1);
        // A window shows the next frames while the denoiser for the new
        // size is built; an offscreen frame waits for it, so it is the same
        // frame whichever size it was asked at.
        MakeTargets(_presenting);
        Changed();
        return OVRIG_OK;
    }

    ovrig_status_t SetMode(ovrig_render_mode_t mode) override
    {
        if (mode == OVRIG_RENDER_MODE_PATH_TRACED &&
            !_device.supportsRaytracing) {
            SetLastError("metal backend: this GPU has no ray tracing");
            return OVRIG_UNAVAILABLE;
        }
        _mode = mode;
        Changed();
        return OVRIG_OK;
    }

    ovrig_status_t SetCamera(const ovrig_camera_t &camera) override
    {
        if (!_hasCamera ||
            std::memcmp(&camera, &_camera, sizeof(camera)) != 0) {
            Changed();
        }
        _camera = camera;
        _hasCamera = true;
        return OVRIG_OK;
    }

    ovrig_status_t PublishPose(const ovrig_pose_packet_t &packet,
                               const PathTable &paths) override
    {
        _main.data.time = packet.time;
        const ovrig_status_t placed = WriteXforms(
            packet.xform_prims, packet.xform_matrices, packet.xform_count, paths);
        if (placed != OVRIG_OK) {
            return placed;
        }
        // Rig primvars are kept for the materials that read them; the
        // preview surface reads none.
        for (uint32_t i = 0; i < packet.primvar_count; ++i) {
            const ovrig_primvar_span_t &span = packet.primvars[i];
            if (!span.values || !span.name.data) {
                continue;
            }
            _primvars[paths.at(span.prim) + ":" +
                      std::string(span.name.data, span.name.size)]
                .assign(span.values,
                        span.values + size_t(span.value_count) * span.components);
        }
        return WritePoints(packet.points, packet.points_count, paths);
    }

    ovrig_status_t WriteXforms(const ovrig_path_id_t *prims,
                               const double *matrices, uint32_t count,
                               const PathTable &paths) override
    {
        for (uint32_t i = 0; i < count; ++i) {
            const std::string &path = paths.at(prims[i]);
            Store *store = StoreFor(path);
            if (!store) {
                continue;
            }
            const auto node = store->data.nodeByPath.find(path);
            if (node == store->data.nodeByPath.end()) {
                continue; // no prim there to draw
            }
            M4 world;
            std::copy(matrices + 16 * size_t(i), matrices + 16 * size_t(i) + 16,
                      world.m);
            store->overrides[node->second] = world;
            store->worldsStale = true;
            if (store == &_main) {
                _overridePaths[path] = world;
            }
        }
        if (count) {
            Changed();
        }
        return OVRIG_OK;
    }

    ovrig_status_t WritePoints(const ovrig_points_span_t *points,
                               uint32_t count, const PathTable &paths) override
    {
        for (uint32_t i = 0; i < count; ++i) {
            const std::string &path = paths.at(points[i].prim);
            Store *store = StoreFor(path);
            if (!store) {
                continue;
            }
            const auto geom = store->data.geomByPath.find(path);
            if (geom == store->data.geomByPath.end()) {
                continue;
            }
            std::vector<float> &posed = store->posed[path];
            posed.assign(points[i].points,
                         points[i].points + size_t(points[i].point_count) * 3);
            ApplyPoints(store, size_t(geom->second));
        }
        if (count) {
            Changed();
        }
        return OVRIG_OK;
    }

    ovrig_status_t WriteColors(const ovrig_points_span_t *colors,
                               uint32_t count, const PathTable &paths) override
    {
        for (uint32_t i = 0; i < count; ++i) {
            const std::string &path = paths.at(colors[i].prim);
            Store *store = StoreFor(path);
            if (!store) {
                continue;
            }
            const auto geom = store->data.geomByPath.find(path);
            if (geom == store->data.geomByPath.end()) {
                continue;
            }
            store->colors[path].assign(
                colors[i].points,
                colors[i].points + size_t(colors[i].point_count) * 3);
            UploadColors(store, size_t(geom->second));
        }
        if (count) {
            Changed();
        }
        return OVRIG_OK;
    }

    ovrig_status_t SetGhosts(const std::string &usda) override
    {
        return SetSide(&_ghosts, kGhostsPath, usda);
    }

    ovrig_status_t SetHeat(const std::string &usda) override
    {
        return SetSide(&_heat, kHeatPath, usda);
    }

    ovrig_status_t NotifyEdits(const std::vector<std::string> &primPaths,
                               bool structural) override
    {
        std::string error;
        Refreshed refreshed;
        bool done = !structural &&
                    RefreshPrims(primPaths, &_main.data, &refreshed, &error);
        if (done) {
            for (int32_t g : refreshed.geoms) {
                UploadGeom(&_main, size_t(g));
            }
            if (refreshed.nodes) {
                _main.worldsStale = true;
            }
            if (refreshed.materials || !refreshed.geoms.empty()) {
                _materialsStale = true;
            }
            if (refreshed.materials) {
                for (GeomGpu &gpu : _main.gpu) {
                    gpu.reactive = kReactiveFrames;
                }
            }
        } else {
            if (!Reload(&_main.data, &error)) {
                return Fail(error);
            }
            // Overrides name nodes by index, which a reload renumbers.
            RemapOverrides(&_main);
            UploadStore(&_main);
        }
        _drawStale = true;
        Changed();
        return OVRIG_OK;
    }

    ovrig_status_t SetOverlay(const ovrig_overlay_draw_list_t &) override
    {
        // The host composites the overlay: over read_color's
        // pixels, or in the presenter's layer.
        return OVRIG_OK;
    }

    ovrig_status_t Frame() override
    {
        @autoreleasepool {
            return Render();
        }
    }

    ovrig_status_t ReadColor(std::vector<uint8_t> *rgba, uint32_t *width,
                             uint32_t *height) override
    {
        if (_presenting && !_keepCpuColor) {
            SetLastError("metal backend: a presenter takes the colour on the "
                         "GPU and no CPU copy was asked for");
            return OVRIG_UNAVAILABLE;
        }
        if (_cpuColor.empty()) {
            SetLastError("metal backend: no frame rendered yet");
            return OVRIG_PENDING;
        }
        *rgba = _cpuColor;
        *width = _cpuWidth;
        *height = _cpuHeight;
        return OVRIG_OK;
    }

    ovrig_status_t AttachDeviceColor(void *stream, bool keepCpuColor) override
    {
        _presenting = stream != nullptr;
        _keepCpuColor = !stream || keepCpuColor;
        return OVRIG_OK;
    }

    ovrig_status_t AcquireDeviceColor(DeviceColor *color) override
    {
        if (!_rendered) {
            return OVRIG_PENDING;
        }
        color->array = (__bridge void *)_color;
        color->width = _width;
        color->height = _height;
        return OVRIG_OK;
    }

    void ReleaseDeviceColor(void *) override
    {
    }

    ovrig_status_t EnqueuePick(float left, float top, float right, float bottom,
                               uint32_t ticket) override
    {
        auto x = [this](float v) {
            return std::clamp(int((v + 1.0f) * 0.5f * float(_width)), 0,
                              int(_width) - 1);
        };
        auto y = [this](float v) {
            return std::clamp(int((1.0f - v) * 0.5f * float(_height)), 0,
                              int(_height) - 1);
        };
        Pick pick{ticket, x(left), y(top), x(right), y(bottom)};
        pick.x1 = std::max(pick.x1, pick.x0);
        pick.y1 = std::max(pick.y1, pick.y0);
        _pickQueue.push_back(pick);
        _pickResults.erase(ticket);
        return OVRIG_OK;
    }

    ovrig_status_t FetchPick(uint32_t ticket,
                             std::vector<ovrig_pick_hit_t> *hits) override
    {
        const auto it = _pickResults.find(ticket);
        if (it == _pickResults.end()) {
            const bool queued =
                std::any_of(_pickQueue.begin(), _pickQueue.end(),
                            [&](const Pick &p) { return p.ticket == ticket; });
            if (queued) {
                return OVRIG_PENDING;
            }
            SetLastError("metal backend: unknown pick ticket");
            return OVRIG_NOT_FOUND;
        }
        _servedPaths = std::move(it->second.paths);
        std::vector<ovrig_pick_hit_t> served = std::move(it->second.hits);
        _pickResults.erase(it);
        for (size_t i = 0; i < served.size(); ++i) {
            served[i].prim_path =
                ovrig_str_t{_servedPaths[i].data(), _servedPaths[i].size()};
        }
        *hits = std::move(served);
        return OVRIG_OK;
    }

    ovrig_status_t
    SetSelection(uint32_t group,
                 const std::vector<std::string> &primPaths) override
    {
        if (group > 255) {
            SetLastError("metal backend: selection groups run from 0 to 255");
            return OVRIG_INVALID_ARGUMENT;
        }
        // The group's old members not in the list leave it, and
        // group 0 takes the listed prims out of every group.
        std::vector<std::string> &members = _members[group];
        bool changed = false;
        for (const std::string &old : members) {
            if (std::find(primPaths.begin(), primPaths.end(), old) ==
                primPaths.end()) {
                changed |= _selection.erase(old) > 0;
            }
        }
        for (const std::string &path : primPaths) {
            if (group == 0) {
                changed |= _selection.erase(path) > 0;
                for (auto &entry : _members) {
                    auto &list = entry.second;
                    list.erase(std::remove(list.begin(), list.end(), path),
                               list.end());
                }
            } else {
                auto at = _selection.find(path);
                if (at == _selection.end() || at->second != group) {
                    _selection[path] = group;
                    changed = true;
                }
            }
        }
        members = group == 0 ? std::vector<std::string>() : primPaths;
        if (changed) {
            _groupsStale = true;
        }
        return OVRIG_OK;
    }

    ovrig_status_t SetSelectionStyle(uint32_t group, ovrig_rgba_t outline,
                                     ovrig_rgba_t fill,
                                     float widthPixels) override
    {
        if (group == 0 || group > 255) {
            SetLastError("metal backend: style groups run from 1 to 255");
            return OVRIG_INVALID_ARGUMENT;
        }
        SelectionStyle &style = _styles[group];
        style.outline =
            simd_make_float4(outline.r, outline.g, outline.b, outline.a);
        style.fill = simd_make_float4(fill.r, fill.g, fill.b, fill.a);
        style.width = simd_make_float4(widthPixels, 0, 0, 0);
        return OVRIG_OK;
    }

    // A mapping is a buffer of ours seeded with the prim's points; unmapping
    // writes it as a pose would. CPU memory is a vector, Metal memory a
    // shared MTLBuffer whose contents the caller writes.
    ovrig_status_t MapPoints(const std::string &primPath, ovrig_memory_t memory,
                             ovrig_generation_t,
                             ovrig_mapped_points_t *out) override
    {
        if (memory == OVRIG_MEMORY_CUDA) {
            SetLastError("metal backend: there is no CUDA on macOS; map the "
                         "points to CPU or Metal memory");
            return OVRIG_UNAVAILABLE;
        }
        if (memory != OVRIG_MEMORY_CPU && memory != OVRIG_MEMORY_METAL) {
            SetLastError("metal backend: unknown memory kind");
            return OVRIG_INVALID_ARGUMENT;
        }
        Store *store = StoreFor(primPath);
        const auto geom = store ? store->data.geomByPath.find(primPath)
                                : decltype(_main.data.geomByPath)::iterator();
        if (!store || geom == store->data.geomByPath.end()) {
            SetLastError("metal backend: the prim has no points to map");
            return OVRIG_NOT_FOUND;
        }
        const Geom &g = store->data.geoms[size_t(geom->second)];
        const auto posed = store->posed.find(primPath);
        const std::vector<float> &seed =
            posed != store->posed.end() ? posed->second : g.sourcePoints;
        Mapping mapping;
        mapping.prim = primPath;
        mapping.memory = memory;
        void *data = nullptr;
        const size_t bytes = seed.size() * sizeof(float);
        if (memory == OVRIG_MEMORY_METAL) {
            mapping.buffer =
                [_device newBufferWithLength:std::max<size_t>(bytes, 4)
                                     options:MTLResourceStorageModeShared];
            std::memcpy(mapping.buffer.contents, seed.data(), bytes);
            data = mapping.buffer.contents;
        } else {
            mapping.host = seed;
            data = mapping.host.data();
        }
        mapping.floats = seed.size();
        const uint64_t handle = _nextMapping++;
        out->handle = handle;
        out->point_count = uint32_t(seed.size() / 3);
        out->points.data = data;
        out->points.size_bytes = bytes;
        out->points.memory = memory;
        out->points.device = -1;
        _mappings.emplace(handle, std::move(mapping));
        return OVRIG_OK;
    }

    ovrig_status_t UnmapPoints(uint64_t handle, void *stream) override
    {
        const auto it = _mappings.find(handle);
        if (it == _mappings.end()) {
            SetLastError("metal backend: unknown points mapping");
            return OVRIG_NOT_FOUND;
        }
        if (stream) {
            SetLastError("metal backend: a mapping takes no CUDA stream");
            return OVRIG_INVALID_ARGUMENT;
        }
        Mapping mapping = std::move(it->second);
        _mappings.erase(it);
        Store *store = StoreFor(mapping.prim);
        if (!store) {
            return OVRIG_NOT_FOUND;
        }
        const auto geom = store->data.geomByPath.find(mapping.prim);
        if (geom == store->data.geomByPath.end()) {
            return OVRIG_NOT_FOUND;
        }
        const float *data =
            mapping.memory == OVRIG_MEMORY_METAL
                ? static_cast<const float *>(mapping.buffer.contents)
                : mapping.host.data();
        store->posed[mapping.prim].assign(data, data + mapping.floats);
        ApplyPoints(store, size_t(geom->second));
        Changed();
        return OVRIG_OK;
    }

private:
    struct Pick {
        uint32_t ticket;
        int x0, y0, x1, y1;
    };

    struct PickResult {
        std::vector<std::string> paths;
        std::vector<ovrig_pick_hit_t> hits;
    };

    struct Mapping {
        std::string prim;
        ovrig_memory_t memory = OVRIG_MEMORY_CPU;
        std::vector<float> host;
        id<MTLBuffer> buffer;
        size_t floats = 0;
    };

    // A geom drawn this frame.
    struct Draw {
        Store *store;
        uint32_t geom;
        uint32_t materialBase;
        bool translucent;
        double depth; // to the eye, for sorting what is see-through
        M4 world;     // the geom's, or one instance's of a prototype
    };

    // Where a geom is drawn: its node's world matrix, or for a prototype of
    // a PointInstancer one a visible instance (empty when it has none).
    // `prev` gives last frame's.
    std::vector<M4> Placements(const Store &store, const Geom &g, bool prev) const
    {
        const std::vector<M4> &worlds =
            prev && store.prevWorlds.size() == store.worlds.size() ? store.prevWorlds
                                                                   : store.worlds;
        const M4 &own = worlds[size_t(g.node)];
        if (g.instancer < 0) {
            return {own};
        }
        const Instancer &inst = store.data.instancers[size_t(g.instancer)];
        const std::vector<double> &xs = inst.instances[size_t(g.prototype)];
        const M4 &at = worlds[size_t(inst.node)];
        // Its place under the instancer, moved by each instance.
        const M4 local = Mul(own, Inverse(at));
        std::vector<M4> out;
        out.reserve(xs.size() / 16);
        for (size_t i = 0; i + 16 <= xs.size(); i += 16) {
            M4 x;
            std::copy(xs.begin() + long(i), xs.begin() + long(i) + 16, x.m);
            out.push_back(Mul(Mul(local, x), at));
        }
        return out;
    }

    // Something the frame shows changed: path tracing starts again.
    void Changed()
    {
        _samples = 0;
    }

    Store *StoreFor(const std::string &path)
    {
        auto under = [&](const char *root) {
            const size_t n = std::strlen(root);
            return path.compare(0, n, root) == 0 &&
                   (path.size() == n || path[n] == '/' || path[n] == '.');
        };
        if (under(kGhostsPath)) {
            return _ghosts.present ? &_ghosts : nullptr;
        }
        if (under(kHeatPath)) {
            return _heat.present ? &_heat : nullptr;
        }
        return &_main;
    }

    ovrig_status_t SetSide(Store *store, const char *root,
                           const std::string &usda)
    {
        if (usda.empty()) {
            *store = Store();
        } else {
            Store fresh;
            std::string error;
            if (!LoadLayerText(usda, root, &fresh.data, &error)) {
                return Fail(error);
            }
            fresh.present = true;
            *store = std::move(fresh);
            UploadStore(store);
        }
        _drawStale = true;
        _materialsStale = true;
        Changed();
        return OVRIG_OK;
    }

    // A reload numbers the nodes again; the overrides are found again by
    // the paths they were written to.
    void RemapOverrides(Store *store)
    {
        std::unordered_map<int32_t, M4> remapped;
        for (const auto &entry : _overridePaths) {
            const auto node = store->data.nodeByPath.find(entry.first);
            if (node != store->data.nodeByPath.end()) {
                remapped[node->second] = entry.second;
            }
        }
        store->overrides = std::move(remapped);
        store->worldsStale = true;
    }

    // ---- Uploads ---------------------------------------------------------

    id<MTLBuffer> Buffer(const void *data, size_t bytes)
    {
        if (!data || bytes == 0) {
            // An empty array (a mesh with no points yet): a placeholder.
            return [_device newBufferWithLength:16
                                        options:MTLResourceStorageModeShared];
        }
        return [_device newBufferWithBytes:data
                                    length:std::max<size_t>(bytes, 4)
                                   options:MTLResourceStorageModeShared];
    }

    void UploadStore(Store *store)
    {
        store->gpu.assign(store->data.geoms.size(), GeomGpu());
        for (size_t g = 0; g < store->data.geoms.size(); ++g) {
            UploadGeom(store, g);
        }
        store->worldsStale = true;
        _drawStale = true;
        _materialsStale = true;
    }

    void UploadGeom(Store *store, size_t index)
    {
        Geom &g = store->data.geoms[index];
        if (store->gpu.size() <= index) {
            store->gpu.resize(index + 1);
        }
        GeomGpu &gpu = store->gpu[index];
        const auto posed = store->posed.find(g.path);
        if (posed != store->posed.end() &&
            posed->second.size() == g.sourcePoints.size()) {
            g.sourcePoints = posed->second;
            RegenerateGeometry(&g);
            gpu.posed = true;
        }
        gpu.points = Buffer(g.points.data(), g.points.size() * sizeof(float));
        gpu.triPoints =
            Buffer(g.triPoints.data(), g.triPoints.size() * sizeof(uint32_t));
        gpu.prevPoints = Buffer(g.points.data(), g.points.size() * sizeof(float));
        gpu.changedThisFrame = false;
        gpu.stalePrev = false;
        gpu.pointCount = uint32_t(g.points.size() / 3);
        gpu.triangleCount = uint32_t(g.triFace.size());
        std::vector<float> normals;
        CornerNormals(g, g.points, gpu.posed, &normals);
        gpu.normals = Buffer(normals.data(), normals.size() * sizeof(float));
        std::vector<uint32_t> materials(g.triFace.size(), kNoMaterial);
        for (const Part &part : g.parts) {
            for (uint32_t t = 0; t < part.triangleCount; ++t) {
                materials[part.firstTriangle + t] =
                    part.material < 0 ? kNoMaterial : uint32_t(part.material);
            }
        }
        gpu.triMaterial =
            Buffer(materials.data(), materials.size() * sizeof(uint32_t));
        // Texture coordinates a corner.
        gpu.st = nil;
        if (g.st.interp != Interp::None) {
            std::vector<float> st(g.triFace.size() * 6, 0.0f);
            for (size_t t = 0; t < g.triFace.size(); ++t) {
                for (int c = 0; c < 3; ++c) {
                    const int64_t i = ValueIndex(g.st, g, t, c);
                    if (i >= 0) {
                        st[t * 6 + size_t(c) * 2] = g.st.values[size_t(i) * 2];
                        st[t * 6 + size_t(c) * 2 + 1] =
                            g.st.values[size_t(i) * 2 + 1];
                    }
                }
            }
            gpu.st = Buffer(st.data(), st.size() * sizeof(float));
        }
        UploadColors(store, index);
        gpu.blasStale = true;
        gpu.blas = nil;
    }

    // displayColor and displayOpacity, a corner, or one constant colour.
    void UploadColors(Store *store, size_t index)
    {
        const Geom &g = store->data.geoms[index];
        GeomGpu &gpu = store->gpu[index];
        Primvar color = g.displayColor;
        const auto written = store->colors.find(g.path);
        if (written != store->colors.end()) {
            // Written colours replace displayColor value for value.
            if (color.interp == Interp::None) {
                color.interp = Interp::Vertex;
                color.components = 3;
            }
            color.values = written->second;
            color.indices.clear();
            // Colours come a cage point; a refined surface takes them to
            // its own points.
            RefinePrimvar(g, &color);
        }
        const Primvar &opacity = g.displayOpacity;
        float constant[4] = {0.18f, 0.18f, 0.18f, 1.0f};
        if (!color.values.empty() && color.indices.empty()) {
            std::copy(color.values.begin(), color.values.begin() + 3, constant);
        } else if (!color.values.empty() && !color.indices.empty() &&
                   color.indices[0] >= 0 &&
                   size_t(color.indices[0]) * 3 + 3 <= color.values.size()) {
            std::copy(color.values.begin() + color.indices[0] * 3,
                      color.values.begin() + color.indices[0] * 3 + 3,
                      constant);
        }
        if (!opacity.values.empty()) {
            constant[3] = opacity.values[0];
        }
        gpu.constColor =
            simd_make_float4(constant[0], constant[1], constant[2], constant[3]);
        gpu.colors = nil;
        bool translucent = constant[3] < 0.999f;
        if (Varies(color) || Varies(opacity)) {
            std::vector<float> corners(g.triFace.size() * 12, 0.0f);
            for (size_t t = 0; t < g.triFace.size(); ++t) {
                for (int c = 0; c < 3; ++c) {
                    float *out = &corners[t * 12 + size_t(c) * 4];
                    std::copy(constant, constant + 4, out);
                    const int64_t ci = ValueIndex(color, g, t, c);
                    if (ci >= 0) {
                        std::copy(color.values.begin() + ci * 3,
                                  color.values.begin() + ci * 3 + 3, out);
                    }
                    const int64_t oi = ValueIndex(opacity, g, t, c);
                    if (oi >= 0) {
                        out[3] = opacity.values[size_t(oi)];
                    }
                    translucent = translucent || out[3] < 0.999f;
                }
            }
            gpu.colors = Buffer(corners.data(), corners.size() * sizeof(float));
        }
        gpu.translucent = translucent;
        gpu.reactive = kReactiveFrames;
    }

    // Points written to a geom reach its buffers; the topology stays.
    void ApplyPoints(Store *store, size_t index)
    {
        Geom &g = store->data.geoms[index];
        GeomGpu &gpu = store->gpu[index];
        const std::vector<float> &posed = store->posed[g.path];
        if (posed.size() != g.sourcePoints.size()) {
            return; // a pose of another topology is refused
        }
        g.sourcePoints = posed;
        RegenerateGeometry(&g);
        if (g.points.size() / 3 != gpu.pointCount) {
            UploadGeom(store, index);
            return;
        }
        if (!gpu.changedThisFrame) {
            std::memcpy(gpu.prevPoints.contents, gpu.points.contents,
                        g.points.size() * sizeof(float));
            gpu.changedThisFrame = true;
        }
        std::memcpy(gpu.points.contents, g.points.data(),
                    g.points.size() * sizeof(float));
        std::vector<float> normals;
        CornerNormals(g, g.points, true, &normals);
        if (gpu.normals.length >= normals.size() * sizeof(float)) {
            std::memcpy(gpu.normals.contents, normals.data(),
                        normals.size() * sizeof(float));
        }
        gpu.posed = true;
        gpu.blasRefit = gpu.blas != nil;
    }

    // ---- Pipelines and targets ---------------------------------------------

    bool MakePipelines()
    {
        NSError *error = nil;
        MTLCompileOptions *options = [MTLCompileOptions new];
        options.languageVersion = MTLLanguageVersion3_1;
        id<MTLLibrary> library =
            [_device newLibraryWithSource:@(kShaderSource)
                                  options:options
                                    error:&error];
        if (!library) {
            SetLastError(std::string("metal backend: the shaders did not "
                                     "compile: ") +
                         error.localizedDescription.UTF8String);
            return false;
        }
        _library = library;
        auto function = [&](const char *name) {
            return [library newFunctionWithName:@(name)];
        };
        auto pipeline = [&](MTLRenderPipelineDescriptor *desc,
                            __strong id<MTLRenderPipelineState> *out) {
            NSError *e = nil;
            *out = [_device newRenderPipelineStateWithDescriptor:desc error:&e];
            if (!*out) {
                SetLastError(std::string("metal backend: a pipeline failed: ") +
                             e.localizedDescription.UTF8String);
            }
            return *out != nil;
        };

        MTLRenderPipelineDescriptor *main = [MTLRenderPipelineDescriptor new];
        main.vertexFunction = function("vs_main");
        main.fragmentFunction = function("fs_main");
        main.colorAttachments[0].pixelFormat = MTLPixelFormatRGBA16Float;
        main.depthAttachmentPixelFormat = MTLPixelFormatDepth32Float;
        main.rasterSampleCount = kSamples;
        if (!pipeline(main, &_opaque)) {
            return false;
        }
        main.colorAttachments[0].blendingEnabled = YES;
        main.colorAttachments[0].sourceRGBBlendFactor = MTLBlendFactorOne;
        main.colorAttachments[0].sourceAlphaBlendFactor = MTLBlendFactorOne;
        main.colorAttachments[0].destinationRGBBlendFactor =
            MTLBlendFactorOneMinusSourceAlpha;
        main.colorAttachments[0].destinationAlphaBlendFactor =
            MTLBlendFactorOneMinusSourceAlpha;
        if (!pipeline(main, &_translucent)) {
            return false;
        }

        MTLRenderPipelineDescriptor *sky = [MTLRenderPipelineDescriptor new];
        sky.vertexFunction = function("vs_fullscreen");
        sky.fragmentFunction = function("fs_sky");
        sky.colorAttachments[0].pixelFormat = MTLPixelFormatRGBA16Float;
        sky.depthAttachmentPixelFormat = MTLPixelFormatDepth32Float;
        sky.rasterSampleCount = kSamples;
        if (!pipeline(sky, &_sky)) {
            return false;
        }

        MTLRenderPipelineDescriptor *ids = [MTLRenderPipelineDescriptor new];
        ids.vertexFunction = function("vs_main");
        ids.fragmentFunction = function("fs_id");
        ids.colorAttachments[0].pixelFormat = MTLPixelFormatR32Uint;
        ids.colorAttachments[1].pixelFormat = MTLPixelFormatRGBA16Float;
        ids.depthAttachmentPixelFormat = MTLPixelFormatDepth32Float;
        if (!pipeline(ids, &_ids)) {
            return false;
        }

        MTLRenderPipelineDescriptor *shadow = [MTLRenderPipelineDescriptor new];
        shadow.vertexFunction = function("vs_shadow");
        shadow.fragmentFunction = nil;
        shadow.depthAttachmentPixelFormat = MTLPixelFormatDepth32Float;
        if (!pipeline(shadow, &_shadow)) {
            return false;
        }

        MTLRenderPipelineDescriptor *final = [MTLRenderPipelineDescriptor new];
        final.vertexFunction = function("vs_fullscreen");
        final.fragmentFunction = function("fs_final");
        final.colorAttachments[0].pixelFormat = MTLPixelFormatRGBA8Unorm;
        if (!pipeline(final, &_final)) {
            return false;
        }

        if (_device.supportsRaytracing) {
            NSError *e = nil;
            _trace = [_device
                newComputePipelineStateWithFunction:function("path_trace")
                                              error:&e];
            if (!_trace) {
                SetLastError(std::string("metal backend: the path tracer did "
                                         "not build: ") +
                             e.localizedDescription.UTF8String);
                return false;
            }
        }

        MTLDepthStencilDescriptor *depth = [MTLDepthStencilDescriptor new];
        // Reversed depth: 1 at the near plane, 0 far away.
        depth.depthCompareFunction = MTLCompareFunctionGreaterEqual;
        depth.depthWriteEnabled = YES;
        _depthWrite = [_device newDepthStencilStateWithDescriptor:depth];
        depth.depthWriteEnabled = NO;
        _depthRead = [_device newDepthStencilStateWithDescriptor:depth];
        depth.depthCompareFunction = MTLCompareFunctionAlways;
        _depthNone = [_device newDepthStencilStateWithDescriptor:depth];
        depth.depthCompareFunction = MTLCompareFunctionLess;
        depth.depthWriteEnabled = YES;
        _depthShadow = [_device newDepthStencilStateWithDescriptor:depth];

        MTLTextureDescriptor *one = [MTLTextureDescriptor
            texture2DDescriptorWithPixelFormat:MTLPixelFormatRGBA32Float
                                         width:1
                                        height:1
                                     mipmapped:NO];
        _blackDome = [_device newTextureWithDescriptor:one];
        const float white[4] = {1, 1, 1, 1};
        [_blackDome replaceRegion:MTLRegionMake2D(0, 0, 1, 1)
                      mipmapLevel:0
                        withBytes:white
                      bytesPerRow:16];
        MTLTextureDescriptor *oneId = [MTLTextureDescriptor
            texture2DDescriptorWithPixelFormat:MTLPixelFormatR32Uint
                                         width:1
                                        height:1
                                     mipmapped:NO];
        _noIds = [_device newTextureWithDescriptor:oneId];
        const uint32_t zero = 0;
        [_noIds replaceRegion:MTLRegionMake2D(0, 0, 1, 1)
                  mipmapLevel:0
                    withBytes:&zero
                  bytesPerRow:4];
        MTLTextureDescriptor *shadowDesc = [MTLTextureDescriptor
            texture2DDescriptorWithPixelFormat:MTLPixelFormatDepth32Float
                                         width:kShadowSize
                                        height:kShadowSize
                                     mipmapped:NO];
        shadowDesc.usage = MTLTextureUsageRenderTarget | MTLTextureUsageShaderRead;
        shadowDesc.storageMode = MTLStorageModePrivate;
        _shadowMap = [_device newTextureWithDescriptor:shadowDesc];
        for (uint32_t g = 1; g < 256; ++g) {
            // The selection look until a style is set: an outline of sRGB
            // (214, 141, 38) two pixels wide and no fill.
            _styles[g].outline =
                simd_make_float4(214.0f / 255.0f, 141.0f / 255.0f,
                                 38.0f / 255.0f, 1.0f);
            _styles[g].fill = simd_make_float4(0, 0, 0, 0);
            _styles[g].width = simd_make_float4(2.0f, 0, 0, 0);
        }
        _styles[0] = SelectionStyle{};
        return true;
    }

    id<MTLTexture> Target(MTLPixelFormat format, NSUInteger samples,
                          MTLTextureUsage usage, MTLStorageMode storage)
    {
        MTLTextureDescriptor *desc = [MTLTextureDescriptor
            texture2DDescriptorWithPixelFormat:format
                                         width:_width
                                        height:_height
                                     mipmapped:NO];
        desc.textureType =
            samples > 1 ? MTLTextureType2DMultisample : MTLTextureType2D;
        desc.sampleCount = samples;
        desc.usage = usage;
        desc.storageMode = storage;
        return [_device newTextureWithDescriptor:desc];
    }

    void MakeTargets(bool background = false)
    {
        _msaaColor = Target(MTLPixelFormatRGBA16Float, kSamples,
                            MTLTextureUsageRenderTarget,
                            MTLStorageModeMemoryless);
        _msaaDepth = Target(MTLPixelFormatDepth32Float, kSamples,
                            MTLTextureUsageRenderTarget,
                            MTLStorageModeMemoryless);
        _hdr = Target(MTLPixelFormatRGBA16Float, 1,
                      MTLTextureUsageRenderTarget | MTLTextureUsageShaderRead |
                          MTLTextureUsageShaderWrite,
                      MTLStorageModePrivate);
        _accum = Target(MTLPixelFormatRGBA32Float, 1,
                        MTLTextureUsageShaderRead | MTLTextureUsageShaderWrite,
                        MTLStorageModePrivate);
        _idTarget = Target(MTLPixelFormatR32Uint, 1,
                           MTLTextureUsageRenderTarget |
                               MTLTextureUsageShaderRead,
                           MTLStorageModePrivate);
        _normalTarget = Target(MTLPixelFormatRGBA16Float, 1,
                               MTLTextureUsageRenderTarget,
                               MTLStorageModePrivate);
        _idDepth = Target(MTLPixelFormatDepth32Float, 1,
                          MTLTextureUsageRenderTarget,
                          MTLStorageModePrivate);
        _color = Target(MTLPixelFormatRGBA8Unorm, 1,
                        MTLTextureUsageRenderTarget | MTLTextureUsageShaderRead,
                        MTLStorageModePrivate);
        if (background) {
            RequestRealtime();
        } else {
            MakeRealtime();
        }
        _rendered = false;
        _samples = 0;
    }

    // The real-time mode: one path a pixel a frame, and MetalFX's temporal
    // denoiser over it with the primary hits' depth, motion, normals,
    // albedos and roughness.
    bool CanDenoise() const
    {
#if OVRIG_METAL_DENOISER
        return _trace &&
               [MTLFXTemporalDenoisedScalerDescriptor supportsDevice:_device];
#else
        return false;
#endif
    }

#if OVRIG_METAL_DENOISER
    static MTLFXTemporalDenoisedScalerDescriptor *
    DenoiserDescriptor(uint32_t width, uint32_t height)
    {
        MTLFXTemporalDenoisedScalerDescriptor *desc =
            [MTLFXTemporalDenoisedScalerDescriptor new];
        desc.colorTextureFormat = MTLPixelFormatRGBA16Float;
        desc.depthTextureFormat = MTLPixelFormatR32Float;
        desc.motionTextureFormat = MTLPixelFormatRG16Float;
        desc.diffuseAlbedoTextureFormat = MTLPixelFormatRGBA16Float;
        desc.specularAlbedoTextureFormat = MTLPixelFormatRGBA16Float;
        desc.normalTextureFormat = MTLPixelFormatRGBA16Float;
        desc.roughnessTextureFormat = MTLPixelFormatR16Float;
        desc.reactiveMaskTextureEnabled = YES;
        desc.reactiveMaskTextureFormat = MTLPixelFormatR16Float;
        desc.outputTextureFormat = MTLPixelFormatRGBA16Float;
        desc.inputWidth = width;
        desc.inputHeight = height;
        desc.outputWidth = width;
        desc.outputHeight = height;
        desc.requiresSynchronousInitialization = YES;
        return desc;
    }
#endif

    // Builds the denoiser for this size now.
    void MakeRealtime()
    {
        {
            std::lock_guard<std::mutex> hold(_pending->lock);
            ++_pending->wanted;
            _pending->denoiser = nil;
        }
        _denoiser = nil;
        if (!CanDenoise()) {
            return;
        }
#if OVRIG_METAL_DENOISER
        UseDenoiser(
            [DenoiserDescriptor(_width, _height) newTemporalDenoisedScalerWithDevice:_device]);
#endif
    }

    // Builds the denoiser for this size on another thread: MetalFX takes
    // tens of milliseconds to set one up, and a window being resized asks
    // for a size a frame. Until it is ready the frames are rasterised; only
    // the newest size's is kept.
    void RequestRealtime()
    {
        _denoiser = nil;
        if (!CanDenoise()) {
            return;
        }
#if OVRIG_METAL_DENOISER
        std::shared_ptr<PendingDenoiser> pending = _pending;
        uint64_t generation = 0;
        {
            std::lock_guard<std::mutex> hold(pending->lock);
            generation = ++pending->wanted;
            pending->denoiser = nil;
        }
        id<MTLDevice> device = _device;
        const uint32_t width = _width;
        const uint32_t height = _height;
        dispatch_async(_denoiserQueue, ^{
          {
              std::lock_guard<std::mutex> hold(pending->lock);
              if (pending->wanted != generation) {
                  return;
              }
          }
          OvrigDenoiser built = [DenoiserDescriptor(width, height)
              newTemporalDenoisedScalerWithDevice:device];
          std::lock_guard<std::mutex> hold(pending->lock);
          if (pending->wanted == generation) {
              pending->denoiser = built;
          }
        });
#endif
    }

    // Takes up a denoiser built on another thread, once it is ready.
    void TakeRealtime()
    {
        if (_denoiser) {
            return;
        }
        OvrigDenoiser ready;
        {
            std::lock_guard<std::mutex> hold(_pending->lock);
            ready = _pending->denoiser;
            _pending->denoiser = nil;
        }
        if (ready) {
            UseDenoiser(ready);
        }
    }

    void UseDenoiser(OvrigDenoiser denoiser)
    {
        _denoiser = denoiser;
        if (!_denoiser) {
            return;
        }
#if OVRIG_METAL_DENOISER
        auto target = [&](MTLPixelFormat format, MTLTextureUsage usage) {
            return Target(format, 1,
                          usage | MTLTextureUsageShaderWrite |
                              MTLTextureUsageShaderRead,
                          MTLStorageModePrivate);
        };
        _rtColor = target(MTLPixelFormatRGBA16Float, _denoiser.colorTextureUsage);
        _rtDepth = target(MTLPixelFormatR32Float, _denoiser.depthTextureUsage);
        _rtMotion = target(MTLPixelFormatRG16Float, _denoiser.motionTextureUsage);
        _rtNormal = target(MTLPixelFormatRGBA16Float, _denoiser.normalTextureUsage);
        _rtDiffuse = target(MTLPixelFormatRGBA16Float,
                            _denoiser.diffuseAlbedoTextureUsage);
        _rtSpecular = target(MTLPixelFormatRGBA16Float,
                             _denoiser.specularAlbedoTextureUsage);
        _rtRoughness =
            target(MTLPixelFormatR16Float, _denoiser.roughnessTextureUsage);
        _rtReactive =
            target(MTLPixelFormatR16Float, _denoiser.reactiveMaskTextureUsage);
        _denoised = target(MTLPixelFormatRGBA16Float, _denoiser.outputTextureUsage);
#endif
        _resetHistory = true;
        // The motion vectors need the geom table written again.
        _drawStale = true;
        Changed();
    }

    bool Realtime() const
    {
        return _mode == OVRIG_RENDER_MODE_INTERACTIVE && _denoiser;
    }

    // ---- A frame ----------------------------------------------------------

    void UpdateWorlds(Store *store)
    {
        if (!store->worldsStale) {
            return;
        }
        const std::vector<Node> &nodes = store->data.nodes;
        store->worlds.assign(nodes.size(), M4());
        for (size_t i = 0; i < nodes.size(); ++i) {
            const auto over = store->overrides.find(int32_t(i));
            if (over != store->overrides.end()) {
                store->worlds[i] = over->second;
                continue;
            }
            M4 local;
            std::copy(nodes[i].local, nodes[i].local + 16, local.m);
            const int32_t parent = nodes[i].parent;
            store->worlds[i] =
                (parent < 0 || nodes[i].resetsXformStack)
                    ? local
                    : Mul(local, store->worlds[size_t(parent)]);
        }
        store->worldsStale = false;
        _drawStale = true;
    }

    // The materials of every store, one table; each store's start in it.
    void UploadMaterials()
    {
        if (!_materialsStale) {
            return;
        }
        std::vector<GpuMaterial> table;
        _materialBase.clear();
        _textures.clear();
        for (Store *store : {&_main, &_ghosts, &_heat}) {
            _materialBase[store] = uint32_t(table.size());
            if (!store->present) {
                continue;
            }
            for (const Material &m : store->data.materials) {
                GpuMaterial g{};
                g.diffuse = simd_make_float4(m.diffuse[0], m.diffuse[1],
                                             m.diffuse[2], 1.0f);
                // An emissiveColor of 1 emits the radiance the camera
                // exposes to 1. A mesh light's emission is already a
                // radiance.
                const float emission =
                    m.emissiveIsRadiance ? 1.0f : 1.0f / kExposure;
                g.emissive = simd_make_float4(m.emissive[0] * emission,
                                              m.emissive[1] * emission,
                                              m.emissive[2] * emission, 0.0f);
                g.specular = simd_make_float4(m.specular[0], m.specular[1],
                                              m.specular[2], 0.0f);
                g.params = simd_make_float4(m.opacity, m.roughness, m.metallic,
                                            m.ior);
                g.coat = simd_make_float4(m.clearcoat, m.clearcoatRoughness,
                                          m.occlusion, emission);
                g.extra = simd_make_float4(m.opacityThreshold, 0, 0, 0);
                uint32_t textured = 0;
                for (uint32_t slot = 0; slot < kGpuTexSlots; ++slot) {
                    const TextureRef &ref = m.textures[slot];
                    GpuTexRef &t = g.tex[slot];
                    t.texture = _blackDome.gpuResourceID;
                    if (ref.file.empty()) {
                        continue;
                    }
                    const std::string key =
                        ref.file + (ref.srgb ? "|srgb" : "|raw");
                    auto cached = _textureCache.find(key);
                    if (cached == _textureCache.end()) {
                        cached = _textureCache
                                     .emplace(key, LoadTexture(_device, _queue,
                                                               ref.file, false,
                                                               ref.srgb))
                                     .first;
                    }
                    id<MTLTexture> texture = cached->second;
                    if (!texture) {
                        continue; // unreadable: the input's value stands
                    }
                    textured |= 1u << slot;
                    t.texture = texture.gpuResourceID;
                    _textures.push_back(texture);
                    t.scale = simd_make_float4(ref.scale[0], ref.scale[1],
                                               ref.scale[2], ref.scale[3]);
                    t.bias = simd_make_float4(ref.bias[0], ref.bias[1],
                                              ref.bias[2], ref.bias[3]);
                    t.xform = simd_make_float4(
                        ref.stScale[0], ref.stScale[1], ref.stTranslation[0],
                        ref.stTranslation[1]);
                    t.opts = simd_make_float4(
                        ref.stRotation * float(M_PI) / 180.0f,
                        float(ref.channel), float(ref.wrapS),
                        float(ref.wrapT));
                }
                g.flags = simd_make_uint4(textured, 0u,
                                          m.specularWorkflow ? 1u : 0u, 0u);
                table.push_back(g);
            }
        }
        if (table.empty()) {
            table.push_back(GpuMaterial{});
            for (GpuTexRef &t : table.back().tex) {
                t.texture = _blackDome.gpuResourceID;
            }
        }
        // The default material, for a prim with no material of its own,
        // which the shaders read from the table's first row: a rough base
        // (0.45) under a faint sharp clear coat (0.25, roughness 0.05), for
        // a small sharp highlight of the sun and faint reflections.
        static const float defaultRoughness = [] {
            const char *text = std::getenv("OVRIG_METAL_DEFAULT_ROUGHNESS");
            return text ? float(std::atof(text)) : 0.45f;
        }();
        static const simd_float2 defaultCoat = [] {
            const char *text = std::getenv("OVRIG_METAL_DEFAULT_COAT");
            float c = 0.25f, r = 0.05f;
            if (text) {
                std::sscanf(text, "%f,%f", &c, &r);
            }
            return simd_make_float2(c, r);
        }();
        table[0].extra.w = defaultRoughness;
        table[0].extra.y = defaultCoat.x;
        table[0].extra.z = defaultCoat.y;
        _materials = Buffer(table.data(), table.size() * sizeof(GpuMaterial));
        _materialsStale = false;
        _drawStale = true;
        Changed();
    }

    bool Translucent(const Store &store, uint32_t geom) const
    {
        const GeomGpu &gpu = store.gpu[geom];
        if (gpu.translucent) {
            return true;
        }
        for (const Part &part : store.data.geoms[geom].parts) {
            if (part.material >= 0) {
                const Material &m = store.data.materials[size_t(part.material)];
                if (m.opacity < 0.999f || !m.textures[kTexOpacity].file.empty() || m.opacityThreshold > 0.0f) {
                    return true;
                }
            }
        }
        return false;
    }

    // The geom table: every visible drawable of every store, with its world
    // matrix, buffers' addresses, pick id and selection group.
    void UpdateDraws()
    {
        for (Store *store : {&_main, &_ghosts, &_heat}) {
            if (store->present) {
                UpdateWorlds(store);
            }
        }
        UploadMaterials();
        // The motion vectors carry last frame's transforms, so the real-time
        // mode writes the table every frame.
        if (!_drawStale && !_groupsStale && !Realtime()) {
            return;
        }
        _draws.clear();
        std::vector<GpuGeom> table;
        _pickPaths.assign(1, std::string());
        _boundsLo = simd_make_float3(1e30f, 1e30f, 1e30f);
        _boundsHi = simd_make_float3(-1e30f, -1e30f, -1e30f);
        for (Store *store : {&_main, &_ghosts, &_heat}) {
            if (!store->present) {
                continue;
            }
            for (uint32_t i = 0; i < store->data.geoms.size(); ++i) {
                const Geom &g = store->data.geoms[i];
                const GeomGpu &gpu = store->gpu[i];
                if (!g.visible || gpu.triangleCount == 0) {
                    continue;
                }
                const std::vector<M4> places = Placements(*store, g, false);
                const std::vector<M4> before = Placements(*store, g, true);
                // A prototype picks and selects as its instancer.
                const std::string &path =
                    g.instancer >= 0
                        ? store->data.instancers[size_t(g.instancer)].path
                        : g.path;
                const bool translucent = Translucent(*store, i);
                for (size_t k = 0; k < places.size(); ++k) {
                const M4 &world = places[k];
                GpuGeom row{};
                row.world = ToSimd(world);
                row.normalWorld = ToSimd(Transpose(Inverse(world)));
                const M4 &prev = k < before.size() ? before[k] : world;
                row.prevWorld = ToSimd(prev);
                row.prevPoints = gpu.prevPoints.gpuAddress;
                row.points = gpu.points.gpuAddress;
                row.triPoints = gpu.triPoints.gpuAddress;
                row.cornerNormals = gpu.normals.gpuAddress;
                row.cornerColors = gpu.colors ? gpu.colors.gpuAddress : 0;
                row.cornerST = gpu.st ? gpu.st.gpuAddress : 0;
                row.triMaterial = gpu.triMaterial.gpuAddress;
                row.constColor = gpu.constColor;
                uint32_t flags = 0;
                flags |= g.doubleSided ? kDoubleSided : 0u;
                flags |= (g.leftHanded != (Det3(world) < 0.0)) ? kLeftHanded
                                                                : 0u;
                flags |= g.castsShadow ? kCastsShadow : 0u;
                flags |= gpu.reactive > 0 ? kReactive : 0u;
                const uint32_t pick = uint32_t(table.size()) + 1;
                row.info = simd_make_uint4(pick, flags, GroupOf(path),
                                           _materialBase[store]);
                table.push_back(row);
                _pickPaths.push_back(path);
                // World bounds from the local box's corners.
                for (int c = 0; c < 8; ++c) {
                    const double p[3] = {g.bounds[(c & 1) ? 3 : 0],
                                         g.bounds[(c & 2) ? 4 : 1],
                                         g.bounds[(c & 4) ? 5 : 2]};
                    double w[3];
                    for (int j = 0; j < 3; ++j) {
                        w[j] = p[0] * world.m[j] + p[1] * world.m[4 + j] +
                               p[2] * world.m[8 + j] + world.m[12 + j];
                    }
                    if (g.castsShadow) {
                        const simd_float3 v =
                            simd_make_float3(float(w[0]), float(w[1]), float(w[2]));
                        _boundsLo = simd_min(_boundsLo, v);
                        _boundsHi = simd_max(_boundsHi, v);
                    }
                }
                _draws.push_back(Draw{store, i, _materialBase[store],
                                      translucent, 0.0, world});
                }
            }
        }
        if (table.empty()) {
            table.push_back(GpuGeom{});
        }
        _geomTable = Buffer(table.data(), table.size() * sizeof(GpuGeom));
        std::vector<uint32_t> groups(table.size() + 1, 0);
        _anySelected = false;
        for (size_t i = 0; i < _draws.size(); ++i) {
            groups[i + 1] = table[i].info.z;
            _anySelected = _anySelected || groups[i + 1] != 0;
        }
        _groupOf = Buffer(groups.data(), groups.size() * sizeof(uint32_t));
        _drawStale = false;
        _groupsStale = false;
        _tlasStale = true;
    }

    // The selection group of a prim: its own, else its nearest selected
    // ancestor's.
    uint32_t GroupOf(const std::string &path) const
    {
        if (_selection.empty()) {
            return 0;
        }
        std::string p = path;
        while (!p.empty()) {
            const auto it = _selection.find(p);
            if (it != _selection.end()) {
                return it->second;
            }
            const size_t slash = p.rfind('/');
            if (slash == 0 || slash == std::string::npos) {
                break;
            }
            p.resize(slash);
        }
        return 0;
    }

    struct Lighting {
        simd_float3 keyDir = simd_make_float3(0, 1, 0);
        simd_float3 keyColor = simd_make_float3(0, 0, 0);
        float keyAngle = 0.0f;
        bool keyShadows = false;
        simd_float4 keyResponse = simd_make_float4(1, 1, 0, 0);
        simd_float3 dome = simd_make_float3(0, 0, 0);
        id<MTLTexture> domeTexture;
        M4 domeWorld;
        std::vector<GpuLight> others;
    };

    Lighting Lights()
    {
        Lighting lit;
        std::vector<Light> lights;
        std::vector<M4> worlds;
        for (const Light &light : _main.data.lights) {
            if (light.visible && light.node >= 0) {
                lights.push_back(light);
                worlds.push_back(_main.worlds[size_t(light.node)]);
            }
        }
        if (lights.empty()) {
            // The default lights for a stage with none of its own.
            Light sky;
            sky.kind = LightKind::Dome;
            sky.intensity = 300.0f;
            Light key;
            key.kind = LightKind::Distant;
            key.intensity = 1000.0f;
            lights = {sky, key};
            // rotateXYZ (-35, 25, 0): X first, then Y, as row vectors.
            const double ax = -35.0 * kPi / 180.0, ay = 25.0 * kPi / 180.0;
            M4 rx, ry;
            rx.m[5] = std::cos(ax);
            rx.m[6] = std::sin(ax);
            rx.m[9] = -std::sin(ax);
            rx.m[10] = std::cos(ax);
            ry.m[0] = std::cos(ay);
            ry.m[2] = -std::sin(ay);
            ry.m[8] = std::sin(ay);
            ry.m[10] = std::cos(ay);
            worlds = {M4(), Mul(rx, ry)};
        }
        float keyPower = -1.0f;
        for (size_t i = 0; i < lights.size(); ++i) {
            const Light &light = lights[i];
            const M4 &world = worlds[i];
            const simd_float3 color =
                simd_make_float3(light.color[0], light.color[1],
                                 light.color[2]) *
                light.intensity;
            // A light shines down its -Z.
            const simd_float3 down = Normalized(-Row3(world, 2));
            const simd_float3 at = Row3(world, 3);
            // ShadowAPI is not read: shadow:enable and shadow:color leave
            // the picture as it is.
            const simd_float4 response =
                simd_make_float4(light.diffuse, light.specular, 0, 0);
            switch (light.kind) {
            case LightKind::Dome:
                lit.dome += color;
                if (!lit.domeTexture && !light.texture.empty()) {
                    auto cached = _textureCache.find("dome:" + light.texture);
                    if (cached == _textureCache.end()) {
                        cached = _textureCache
                                     .emplace("dome:" + light.texture,
                                              LoadTexture(_device, _queue,
                                                          light.texture, true))
                                     .first;
                    }
                    lit.domeTexture = cached->second;
                    lit.domeWorld = world;
                }
                break;
            case LightKind::Distant: {
                // A surface square to a distant light receives pi times its
                // intensity.
                const simd_float3 irradiance = color * float(kPi);
                const float power = simd_reduce_add(color);
                if (power > keyPower) {
                    if (keyPower >= 0.0f) {
                        lit.others.push_back(DistantLight(lit));
                    }
                    keyPower = power;
                    lit.keyDir = -down;
                    lit.keyColor = irradiance;
                    lit.keyAngle = float(light.angle * kPi / 360.0);
                    lit.keyShadows = true;
                    lit.keyResponse = response;
                } else {
                    GpuLight g{};
                    g.direction = simd_make_float4(down, 0);
                    g.color = simd_make_float4(irradiance, 0);
                    g.params = simd_make_float4(0, 0, 0, 0);
                    g.response = response;
                    lit.others.push_back(g);
                }
                break;
            }
            default: {
                float area = 1.0f;
                float kind = 1.0f;
                float radius = light.radius;
                switch (light.kind) {
                case LightKind::Sphere:
                    area = float(kPi) * light.radius * light.radius;
                    break;
                case LightKind::Disk:
                    area = float(kPi) * light.radius * light.radius;
                    kind = 2.0f;
                    break;
                case LightKind::Rect:
                    area = light.width * light.height;
                    radius = 0.5f * std::sqrt(area);
                    kind = 2.0f;
                    break;
                case LightKind::Cylinder:
                    // A cylinder light lights with its outline, not its
                    // surface.
                    area = 2.0f * light.radius * light.length;
                    break;
                default:
                    break;
                }
                GpuLight g{};
                g.position = simd_make_float4(at, 1);
                g.direction = simd_make_float4(down, 0);
                g.color = simd_make_float4(color, 0);
                const float shape =
                    light.kind == LightKind::Sphere   ? 1.0f
                    : light.kind == LightKind::Disk   ? 2.0f
                    : light.kind == LightKind::Rect   ? 3.0f
                    : light.kind == LightKind::Cylinder ? 4.0f
                                                        : 0.0f;
                g.params = simd_make_float4(kind, radius,
                                            light.normalize ? 1.0f : area, shape);
                const float halfX = light.kind == LightKind::Rect ? 0.5f * light.width
                                    : light.kind == LightKind::Cylinder ? 0.5f * light.length
                                                                        : 0.0f;
                g.axisX = simd_make_float4(Normalized(Row3(world, 0)), halfX);
                g.axisY = simd_make_float4(Normalized(Row3(world, 1)),
                                           light.kind == LightKind::Rect ? 0.5f * light.height : 0.0f);
                g.response = response;
                if (light.shaped) {
                    g.shaping = simd_make_float4(
                        float(std::clamp(light.coneAngle, 0.0f, 180.0f) * kPi / 180.0),
                        light.coneSoftness, light.focus, 1.0f);
                    g.focusTint = simd_make_float4(light.focusTint[0],
                                                   light.focusTint[1],
                                                   light.focusTint[2], 0);
                }
                lit.others.push_back(g);
                break;
            }
            }
        }
        return lit;
    }

    static GpuLight DistantLight(const Lighting &lit)
    {
        GpuLight g{};
        g.direction = simd_make_float4(-lit.keyDir, 0);
        g.color = simd_make_float4(lit.keyColor, 0);
        g.response = lit.keyResponse;
        return g;
    }

    // View and projection, reversed depth, row-vector.
    void Matrices(M4 *view, M4 *proj)
    {
        M4 worldFromCamera;
        ovrig_camera_t camera = _camera;
        if (!_hasCamera) {
            // Ten units back on +Z until the app sets a camera.
            worldFromCamera.m[14] = 10.0;
            camera.projection = OVRIG_PROJECTION_PERSPECTIVE;
            camera.vertical_fov_degrees = 45.0;
            camera.near_clip = 0.1;
            camera.far_clip = 10000.0;
        } else {
            std::copy(camera.world_from_camera, camera.world_from_camera + 16,
                      worldFromCamera.m);
        }
        *view = Inverse(worldFromCamera);
        const double aspect = double(_width) / double(_height);
        const double n = camera.near_clip, f = camera.far_clip;
        M4 p;
        std::fill(p.m, p.m + 16, 0.0);
        if (camera.projection == OVRIG_PROJECTION_ORTHOGRAPHIC) {
            const double h = std::max(camera.ortho_height, 1e-6) * 0.5;
            p.m[0] = 1.0 / (h * aspect);
            p.m[5] = 1.0 / h;
            p.m[10] = 1.0 / (f - n);
            p.m[14] = f / (f - n);
            p.m[15] = 1.0;
        } else {
            const double t =
                1.0 / std::tan(std::max(camera.vertical_fov_degrees, 1e-3) *
                               kPi / 360.0);
            p.m[0] = t / aspect;
            p.m[5] = t;
            p.m[10] = n / (f - n);
            p.m[11] = -1.0;
            p.m[14] = n * f / (f - n);
        }
        *proj = p;
        _eye = Row3(worldFromCamera, 3);
        _forward = Normalized(-Row3(worldFromCamera, 2));
        _ortho = camera.projection == OVRIG_PROJECTION_ORTHOGRAPHIC;
    }

    FrameUniforms Uniforms(const Lighting &lit)
    {
        M4 view, proj;
        Matrices(&view, &proj);
        const M4 viewProj = Mul(view, proj);
        FrameUniforms u{};
        u.viewProj = ToSimd(viewProj);
        u.invViewProj = ToSimd(Inverse(viewProj));
        _viewProj = viewProj;
        u.eye = simd_make_float4(_eye, _ortho ? 0.0f : 1.0f);
        u.forward = simd_make_float4(_forward, _exposure);
        u.keyColor = simd_make_float4(lit.keyColor, 0.0f);
        u.keyResponse = lit.keyResponse;
        u.dome = simd_make_float4(lit.dome, lit.domeTexture ? 1.0f : 0.0f);
        // The dome's frame, world to texture: its world rotation inverted.
        const M4 inv = Inverse(lit.domeWorld);
        u.domeRow0 = simd_make_float4(Normalized(simd_make_float3(
                                          float(inv.m[0]), float(inv.m[4]),
                                          float(inv.m[8]))),
                                      0);
        u.domeRow1 = simd_make_float4(Normalized(simd_make_float3(
                                          float(inv.m[1]), float(inv.m[5]),
                                          float(inv.m[9]))),
                                      0);
        u.domeRow2 = simd_make_float4(Normalized(simd_make_float3(
                                          float(inv.m[2]), float(inv.m[6]),
                                          float(inv.m[10]))),
                                      0);
        // The shadow map: an orthographic view down the key light around
        // what casts shadows.
        const bool shadows = lit.keyShadows && _boundsHi.x >= _boundsLo.x;
        if (shadows) {
            const simd_float3 centre = (_boundsLo + _boundsHi) * 0.5f;
            const float radius =
                std::max(simd_length(_boundsHi - _boundsLo) * 0.5f, 1e-3f);
            const simd_float3 z = Normalized(lit.keyDir);
            simd_float3 up = std::fabs(z.y) > 0.95f ? simd_make_float3(1, 0, 0)
                                                    : simd_make_float3(0, 1, 0);
            const simd_float3 x = Normalized(simd_cross(up, z));
            const simd_float3 y = simd_cross(z, x);
            const simd_float3 eye = centre + z * radius * 2.0f;
            M4 lightWorld;
            const simd_float3 rows[4] = {x, y, z, eye};
            for (int r = 0; r < 4; ++r) {
                lightWorld.m[r * 4 + 0] = rows[r].x;
                lightWorld.m[r * 4 + 1] = rows[r].y;
                lightWorld.m[r * 4 + 2] = rows[r].z;
                lightWorld.m[r * 4 + 3] = r == 3 ? 1.0 : 0.0;
            }
            const M4 lightView = Inverse(lightWorld);
            M4 ortho;
            std::fill(ortho.m, ortho.m + 16, 0.0);
            const double n = radius * 0.01, f = radius * 4.0;
            ortho.m[0] = 1.0 / radius;
            ortho.m[5] = 1.0 / radius;
            ortho.m[10] = -1.0 / (f - n);
            ortho.m[14] = -n / (f - n);
            ortho.m[15] = 1.0;
            u.shadowViewProj = ToSimd(Mul(lightView, ortho));
            u.params.y = radius * 2.0f / float(kShadowSize) * 1.5f;
        }
        u.keyDir = simd_make_float4(Normalized(lit.keyDir), shadows ? 1.0f : 0.0f);
        u.params.x = lit.keyAngle;
        u.params.z = float(lit.others.size());
        u.params.w = lit.domeTexture ? float(lit.domeTexture.mipmapLevelCount)
                                     : 1.0f;
        u.info = simd_make_uint4(_width, _height, _frameIndex, _samples);
        u.prevViewProj = ToSimd(_hasPrev ? _prevViewProj : viewProj);
        // Halton (2, 3): this frame's sample offset within the pixel.
        auto halton = [](uint32_t i, uint32_t b) {
            float f = 1.0f, r = 0.0f;
            for (; i > 0; i /= b) {
                f /= float(b);
                r += f * float(i % b);
            }
            return r;
        };
        const uint32_t k = (_frameIndex % 32) + 1;
        u.jitter = simd_make_float4(halton(k, 2) - 0.5f, halton(k, 3) - 0.5f,
                                    Realtime() ? 1.0f : 0.0f, 0.0f);
        _jitter = simd_make_float2(u.jitter.x, u.jitter.y);
        // Bounce limits: real time 3, and 24 more specular and transmissive
        // ones; path traced 4 and 2, through a triangle filter one pixel
        // wide.
        u.limits = Realtime() ? simd_make_float4(3.0f, 24.0f, 1.0f, 0.0f)
                              : simd_make_float4(4.0f, 2.0f, 1.0f, 0.0f);
        _view = view;
        _proj = proj;
        return u;
    }

    void UseGeomResources(id<MTLRenderCommandEncoder> encoder,
                          MTLRenderStages stages)
    {
        for (const Draw &d : _draws) {
            const GeomGpu &gpu = d.store->gpu[d.geom];
            [encoder useResource:gpu.points usage:MTLResourceUsageRead stages:stages];
            [encoder useResource:gpu.triPoints usage:MTLResourceUsageRead stages:stages];
            [encoder useResource:gpu.normals usage:MTLResourceUsageRead stages:stages];
            [encoder useResource:gpu.triMaterial usage:MTLResourceUsageRead stages:stages];
            if (gpu.colors) {
                [encoder useResource:gpu.colors usage:MTLResourceUsageRead stages:stages];
            }
            if (gpu.st) {
                [encoder useResource:gpu.st usage:MTLResourceUsageRead stages:stages];
            }
        }
        for (id<MTLTexture> texture : _textures) {
            [encoder useResource:texture
                           usage:MTLResourceUsageRead
                          stages:MTLRenderStageFragment];
        }
        [encoder useResource:_blackDome
                       usage:MTLResourceUsageRead
                      stages:MTLRenderStageFragment];
    }

    // Draws every part of the geoms in `order`.
    void DrawGeoms(id<MTLRenderCommandEncoder> encoder,
                   const std::vector<uint32_t> &order, bool culling)
    {
        for (uint32_t d : order) {
            const Draw &draw = _draws[d];
            const Geom &g = draw.store->data.geoms[draw.geom];
            const bool left = (g.leftHanded != (Det3(draw.store->worlds[size_t(
                                                    g.node)]) < 0.0));
            [encoder setCullMode:(culling && !g.doubleSided) ? MTLCullModeBack
                                                             : MTLCullModeNone];
            [encoder setFrontFacingWinding:left ? MTLWindingClockwise
                                                : MTLWindingCounterClockwise];
            for (const Part &part : g.parts) {
                DrawArgs args{d, part.firstTriangle,
                              part.material < 0
                                  ? -1
                                  : int32_t(draw.materialBase) + part.material,
                              0};
                [encoder setVertexBytes:&args length:sizeof(args) atIndex:0];
                [encoder drawPrimitives:MTLPrimitiveTypeTriangle
                            vertexStart:0
                            vertexCount:NSUInteger(part.triangleCount) * 3];
            }
        }
    }

    void SortDraws(std::vector<uint32_t> *opaque,
                   std::vector<uint32_t> *translucent)
    {
        for (uint32_t i = 0; i < _draws.size(); ++i) {
            Draw &d = _draws[i];
            const Geom &g = d.store->data.geoms[d.geom];
            const M4 &world = d.world;
            const double c[3] = {(g.bounds[0] + g.bounds[3]) * 0.5,
                                 (g.bounds[1] + g.bounds[4]) * 0.5,
                                 (g.bounds[2] + g.bounds[5]) * 0.5};
            simd_float3 w;
            w.x = float(c[0] * world.m[0] + c[1] * world.m[4] + c[2] * world.m[8] + world.m[12]);
            w.y = float(c[0] * world.m[1] + c[1] * world.m[5] + c[2] * world.m[9] + world.m[13]);
            w.z = float(c[0] * world.m[2] + c[1] * world.m[6] + c[2] * world.m[10] + world.m[14]);
            d.depth = _ortho ? simd_dot(w - _eye, _forward)
                             : simd_length(w - _eye);
            (d.translucent ? translucent : opaque)->push_back(i);
        }
        std::sort(translucent->begin(), translucent->end(),
                  [&](uint32_t a, uint32_t b) {
                      return _draws[a].depth > _draws[b].depth;
                  });
    }

    void EncodeShadow(id<MTLCommandBuffer> commands, const FrameUniforms &u,
                      const std::vector<uint32_t> &opaque)
    {
        MTLRenderPassDescriptor *pass = [MTLRenderPassDescriptor renderPassDescriptor];
        pass.depthAttachment.texture = _shadowMap;
        pass.depthAttachment.loadAction = MTLLoadActionClear;
        pass.depthAttachment.storeAction = MTLStoreActionStore;
        pass.depthAttachment.clearDepth = 1.0;
        id<MTLRenderCommandEncoder> encoder =
            [commands renderCommandEncoderWithDescriptor:pass];
        [encoder setRenderPipelineState:_shadow];
        [encoder setDepthStencilState:_depthShadow];
        [encoder setVertexBuffer:_geomTable offset:0 atIndex:1];
        [encoder setVertexBytes:&u length:sizeof(u) atIndex:2];
        UseGeomResources(encoder, MTLRenderStageVertex);
        std::vector<uint32_t> casters;
        for (uint32_t d : opaque) {
            if (_draws[d].store->data.geoms[_draws[d].geom].castsShadow) {
                casters.push_back(d);
            }
        }
        [encoder setDepthBias:0.0f slopeScale:2.0f clamp:0.01f];
        DrawGeoms(encoder, casters, false);
        [encoder endEncoding];
    }

    void BindMain(id<MTLRenderCommandEncoder> encoder, const FrameUniforms &u,
                  id<MTLBuffer> lights, id<MTLTexture> dome)
    {
        [encoder setVertexBuffer:_geomTable offset:0 atIndex:1];
        [encoder setVertexBytes:&u length:sizeof(u) atIndex:2];
        [encoder setFragmentBytes:&u length:sizeof(u) atIndex:0];
        [encoder setFragmentBuffer:_materials offset:0 atIndex:1];
        [encoder setFragmentBuffer:lights offset:0 atIndex:2];
        [encoder setFragmentBuffer:_geomTable offset:0 atIndex:3];
        [encoder setFragmentTexture:_shadowMap atIndex:0];
        [encoder setFragmentTexture:dome atIndex:1];
    }

    void EncodeRaster(id<MTLCommandBuffer> commands, const FrameUniforms &u,
                      id<MTLBuffer> lights, id<MTLTexture> dome,
                      const std::vector<uint32_t> &opaque,
                      const std::vector<uint32_t> &translucent)
    {
        MTLRenderPassDescriptor *pass = [MTLRenderPassDescriptor renderPassDescriptor];
        pass.colorAttachments[0].texture = _msaaColor;
        pass.colorAttachments[0].resolveTexture = _hdr;
        pass.colorAttachments[0].loadAction = MTLLoadActionDontCare;
        pass.colorAttachments[0].storeAction = MTLStoreActionMultisampleResolve;
        pass.depthAttachment.texture = _msaaDepth;
        pass.depthAttachment.loadAction = MTLLoadActionClear;
        pass.depthAttachment.storeAction = MTLStoreActionDontCare;
        pass.depthAttachment.clearDepth = 0.0;
        id<MTLRenderCommandEncoder> encoder =
            [commands renderCommandEncoderWithDescriptor:pass];
        [encoder setRenderPipelineState:_sky];
        [encoder setDepthStencilState:_depthNone];
        [encoder setFragmentBytes:&u length:sizeof(u) atIndex:0];
        [encoder setFragmentTexture:dome atIndex:1];
        [encoder drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:0 vertexCount:3];

        UseGeomResources(encoder, MTLRenderStageVertex | MTLRenderStageFragment);
        BindMain(encoder, u, lights, dome);
        [encoder setRenderPipelineState:_opaque];
        [encoder setDepthStencilState:_depthWrite];
        DrawGeoms(encoder, opaque, true);
        if (!translucent.empty()) {
            [encoder setRenderPipelineState:_translucent];
            [encoder setDepthStencilState:_depthRead];
            DrawGeoms(encoder, translucent, true);
        }
        [encoder endEncoding];
    }

    void EncodeIds(id<MTLCommandBuffer> commands, const FrameUniforms &u,
                   const std::vector<uint32_t> &opaque,
                   const std::vector<uint32_t> &translucent)
    {
        MTLRenderPassDescriptor *pass = [MTLRenderPassDescriptor renderPassDescriptor];
        pass.colorAttachments[0].texture = _idTarget;
        pass.colorAttachments[0].loadAction = MTLLoadActionClear;
        pass.colorAttachments[0].storeAction = MTLStoreActionStore;
        pass.colorAttachments[0].clearColor = MTLClearColorMake(0, 0, 0, 0);
        pass.colorAttachments[1].texture = _normalTarget;
        pass.colorAttachments[1].loadAction = MTLLoadActionClear;
        pass.colorAttachments[1].storeAction = MTLStoreActionStore;
        pass.depthAttachment.texture = _idDepth;
        pass.depthAttachment.loadAction = MTLLoadActionClear;
        pass.depthAttachment.storeAction = MTLStoreActionStore;
        pass.depthAttachment.clearDepth = 0.0;
        id<MTLRenderCommandEncoder> encoder =
            [commands renderCommandEncoderWithDescriptor:pass];
        UseGeomResources(encoder, MTLRenderStageVertex | MTLRenderStageFragment);
        [encoder setRenderPipelineState:_ids];
        [encoder setDepthStencilState:_depthWrite];
        [encoder setVertexBuffer:_geomTable offset:0 atIndex:1];
        [encoder setVertexBytes:&u length:sizeof(u) atIndex:2];
        [encoder setFragmentBytes:&u length:sizeof(u) atIndex:0];
        [encoder setFragmentBuffer:_materials offset:0 atIndex:1];
        [encoder setFragmentBuffer:_geomTable offset:0 atIndex:3];
        DrawGeoms(encoder, opaque, true);
        DrawGeoms(encoder, translucent, true);
        [encoder endEncoding];
    }

    // ---- Path tracing ------------------------------------------------------

    id<MTLAccelerationStructure> BuildAccel(id<MTLCommandBuffer> commands,
                                            MTLAccelerationStructureDescriptor *desc,
                                            id<MTLAccelerationStructure> refit)
    {
        const MTLAccelerationStructureSizes sizes =
            [_device accelerationStructureSizesWithDescriptor:desc];
        id<MTLAccelerationStructureCommandEncoder> encoder =
            [commands accelerationStructureCommandEncoder];
        id<MTLAccelerationStructure> accel = refit;
        if (refit) {
            id<MTLBuffer> scratch = [_device
                newBufferWithLength:std::max<NSUInteger>(sizes.refitScratchBufferSize, 16)
                            options:MTLResourceStorageModePrivate];
            [encoder refitAccelerationStructure:refit
                                     descriptor:desc
                                    destination:nil
                                  scratchBuffer:scratch
                            scratchBufferOffset:0];
        } else {
            accel = [_device newAccelerationStructureWithSize:sizes.accelerationStructureSize];
            id<MTLBuffer> scratch = [_device
                newBufferWithLength:std::max<NSUInteger>(sizes.buildScratchBufferSize, 16)
                            options:MTLResourceStorageModePrivate];
            [encoder buildAccelerationStructure:accel
                                     descriptor:desc
                                  scratchBuffer:scratch
                            scratchBufferOffset:0];
        }
        [encoder endEncoding];
        return accel;
    }

    MTLPrimitiveAccelerationStructureDescriptor *GeomDescriptor(const GeomGpu &gpu)
    {
        MTLAccelerationStructureTriangleGeometryDescriptor *tri =
            [MTLAccelerationStructureTriangleGeometryDescriptor descriptor];
        tri.vertexBuffer = gpu.points;
        tri.vertexStride = 12;
        tri.vertexFormat = MTLAttributeFormatFloat3;
        tri.indexBuffer = gpu.triPoints;
        tri.indexType = MTLIndexTypeUInt32;
        tri.triangleCount = gpu.triangleCount;
        tri.opaque = YES;
        MTLPrimitiveAccelerationStructureDescriptor *desc =
            [MTLPrimitiveAccelerationStructureDescriptor descriptor];
        desc.geometryDescriptors = @[ tri ];
        desc.usage = MTLAccelerationStructureUsageRefit;
        return desc;
    }

    void EncodeTrace(id<MTLCommandBuffer> commands, const FrameUniforms &u,
                     id<MTLBuffer> lights, id<MTLTexture> dome)
    {
        // Per geom: build once, refit as its points move.
        NSMutableArray<id<MTLAccelerationStructure>> *blases = [NSMutableArray array];
        for (const Draw &d : _draws) {
            GeomGpu &gpu = d.store->gpu[d.geom];
            if (!gpu.blas || gpu.blasStale) {
                gpu.blas = BuildAccel(commands, GeomDescriptor(gpu), nil);
                gpu.blasStale = false;
                gpu.blasRefit = false;
                _tlasStale = true;
            } else if (gpu.blasRefit) {
                BuildAccel(commands, GeomDescriptor(gpu), gpu.blas);
                gpu.blasRefit = false;
            }
            [blases addObject:gpu.blas];
        }
        std::vector<MTLAccelerationStructureInstanceDescriptor> instances(_draws.size());
        std::vector<uint32_t> instanceGeom(std::max<size_t>(_draws.size(), 1), 0);
        for (size_t i = 0; i < _draws.size(); ++i) {
            const Draw &d = _draws[i];
            const Geom &g = d.store->data.geoms[d.geom];
            const M4 &w = d.world;
            MTLAccelerationStructureInstanceDescriptor &inst = instances[i];
            for (int c = 0; c < 4; ++c) {
                inst.transformationMatrix.columns[c] =
                    MTLPackedFloat3Make(float(w.m[c * 4]), float(w.m[c * 4 + 1]),
                                        float(w.m[c * 4 + 2]));
            }
            inst.options = MTLAccelerationStructureInstanceOptionOpaque |
                           MTLAccelerationStructureInstanceOptionDisableTriangleCulling;
            inst.mask = 1u | (g.castsShadow ? 2u : 0u);
            inst.intersectionFunctionTableOffset = 0;
            inst.accelerationStructureIndex = uint32_t(i);
            instanceGeom[i] = uint32_t(i);
        }
        if (instances.empty()) {
            _tlas = nil;
        } else {
            id<MTLBuffer> instanceBuffer = Buffer(
                instances.data(),
                instances.size() * sizeof(MTLAccelerationStructureInstanceDescriptor));
            MTLInstanceAccelerationStructureDescriptor *desc =
                [MTLInstanceAccelerationStructureDescriptor descriptor];
            desc.instancedAccelerationStructures = blases;
            desc.instanceCount = instances.size();
            desc.instanceDescriptorBuffer = instanceBuffer;
            _tlas = BuildAccel(commands, desc, nil);
            _tlasBlases = blases;
        }
        id<MTLBuffer> instanceTable =
            Buffer(instanceGeom.data(), instanceGeom.size() * sizeof(uint32_t));

        id<MTLComputeCommandEncoder> encoder = [commands computeCommandEncoder];
        [encoder setComputePipelineState:_trace];
        [encoder setBytes:&u length:sizeof(u) atIndex:0];
        [encoder setBuffer:_materials offset:0 atIndex:1];
        [encoder setBuffer:lights offset:0 atIndex:2];
        [encoder setBuffer:_geomTable offset:0 atIndex:3];
        [encoder setBuffer:instanceTable offset:0 atIndex:4];
        if (_tlas) {
            [encoder setAccelerationStructure:_tlas atBufferIndex:5];
            for (id<MTLAccelerationStructure> blas in blases) {
                [encoder useResource:blas usage:MTLResourceUsageRead];
            }
        }
        for (const Draw &d : _draws) {
            const GeomGpu &gpu = d.store->gpu[d.geom];
            for (id<MTLBuffer> b : {gpu.points, gpu.triPoints, gpu.normals,
                                    gpu.triMaterial, gpu.colors, gpu.st,
                                    gpu.prevPoints}) {
                if (b) {
                    [encoder useResource:b usage:MTLResourceUsageRead];
                }
            }
        }
        for (id<MTLTexture> texture : _textures) {
            [encoder useResource:texture usage:MTLResourceUsageRead];
        }
        [encoder useResource:_blackDome usage:MTLResourceUsageRead];
        [encoder setTexture:_accum atIndex:0];
        [encoder setTexture:_hdr atIndex:1];
        [encoder setTexture:dome atIndex:2];
        const bool realtime = Realtime();
        [encoder setTexture:realtime ? _rtColor : _hdr atIndex:1];
        [encoder setTexture:realtime ? _rtDepth : _hdr atIndex:3];
        [encoder setTexture:realtime ? _rtMotion : _hdr atIndex:4];
        [encoder setTexture:realtime ? _rtNormal : _hdr atIndex:5];
        [encoder setTexture:realtime ? _rtDiffuse : _hdr atIndex:6];
        [encoder setTexture:realtime ? _rtSpecular : _hdr atIndex:7];
        [encoder setTexture:realtime ? _rtRoughness : _hdr atIndex:8];
        [encoder setTexture:realtime ? _rtReactive : _hdr atIndex:9];
        const MTLSize threads = MTLSizeMake(8, 8, 1);
        const MTLSize groups =
            MTLSizeMake((_width + 7) / 8, (_height + 7) / 8, 1);
        [encoder dispatchThreadgroups:groups threadsPerThreadgroup:threads];
        [encoder endEncoding];
        ++_samples;
    }

    void EncodeDenoise(id<MTLCommandBuffer> commands)
    {
#if OVRIG_METAL_DENOISER
        _denoiser.colorTexture = _rtColor;
        _denoiser.depthTexture = _rtDepth;
        _denoiser.motionTexture = _rtMotion;
        _denoiser.normalTexture = _rtNormal;
        _denoiser.diffuseAlbedoTexture = _rtDiffuse;
        _denoiser.specularAlbedoTexture = _rtSpecular;
        _denoiser.roughnessTexture = _rtRoughness;
        _denoiser.reactiveMaskTexture = _rtReactive;
        _denoiser.outputTexture = _denoised;
        // The offset back from where this frame sampled to the pixel's
        // centre.
        _denoiser.jitterOffsetX = -_jitter.x;
        _denoiser.jitterOffsetY = -_jitter.y;
        // Motion is written in the unit square; the denoiser wants pixels.
        _denoiser.motionVectorScaleX = float(_width);
        _denoiser.motionVectorScaleY = float(_height);
        _denoiser.depthReversed = YES;
        _denoiser.worldToViewMatrix = ToSimd(_view);
        _denoiser.viewToClipMatrix = ToSimd(_proj);
        _denoiser.shouldResetHistory = _resetHistory;
        [_denoiser encodeToCommandBuffer:commands];
#else
        (void)commands;
#endif
        _resetHistory = false;
    }

    void EncodeFinal(id<MTLCommandBuffer> commands, bool selection,
                     id<MTLTexture> source, float exposure)
    {
        MTLRenderPassDescriptor *pass = [MTLRenderPassDescriptor renderPassDescriptor];
        pass.colorAttachments[0].texture = _color;
        pass.colorAttachments[0].loadAction = MTLLoadActionDontCare;
        pass.colorAttachments[0].storeAction = MTLStoreActionStore;
        id<MTLRenderCommandEncoder> encoder =
            [commands renderCommandEncoderWithDescriptor:pass];
        [encoder setRenderPipelineState:_final];
        float widest = 0.0f;
        if (selection) {
            for (uint32_t g = 1; g < 256; ++g) {
                widest = std::max(widest, _styles[g].width.x);
            }
        }
        FinalUniforms f{};
        f.info = simd_make_uint4(selection ? 1u : 0u,
                                 uint32_t(std::min(std::ceil(widest), 16.0f)),
                                 _width, _height);
        f.params = simd_make_float4(exposure, 0, 0, 0);
        [encoder setFragmentBytes:&f length:sizeof(f) atIndex:0];
        [encoder setFragmentBuffer:_groupOf offset:0 atIndex:1];
        id<MTLBuffer> styles =
            Buffer(_styles.data(), sizeof(SelectionStyle) * _styles.size());
        [encoder setFragmentBuffer:styles offset:0 atIndex:2];
        [encoder setFragmentTexture:source atIndex:0];
        [encoder setFragmentTexture:selection ? _idTarget : _noIds atIndex:1];
        [encoder drawPrimitives:MTLPrimitiveTypeTriangle vertexStart:0 vertexCount:3];
        [encoder endEncoding];
    }

    // Points written last frame and not since: last frame's points are
    // now these.
    void SyncPrevPoints()
    {
        for (Store *store : {&_main, &_ghosts, &_heat}) {
            for (GeomGpu &gpu : store->gpu) {
                if (gpu.stalePrev && !gpu.changedThisFrame && gpu.prevPoints &&
                    gpu.points) {
                    std::memcpy(gpu.prevPoints.contents, gpu.points.contents,
                                std::min(gpu.prevPoints.length, gpu.points.length));
                    gpu.stalePrev = false;
                }
            }
        }
    }

    void EndFrame()
    {
        for (Store *store : {&_main, &_ghosts, &_heat}) {
            store->prevWorlds = store->worlds;
            for (GeomGpu &gpu : store->gpu) {
                gpu.stalePrev = gpu.stalePrev || gpu.changedThisFrame;
                gpu.changedThisFrame = false;
                gpu.reactive = gpu.reactive > 0 ? gpu.reactive - 1 : 0;
            }
        }
    }

    ovrig_status_t Render()
    {
        TakeRealtime();
        SyncPrevPoints();
        UpdateDraws();
        Lighting lit = Lights();
        if (lit.others.empty()) {
            lit.others.push_back(GpuLight{});
            lit.others.back().params.x = -1.0f;
        }
        const size_t lightCount =
            lit.others.size() == 1 && lit.others[0].params.x < 0.0f
                ? 0
                : lit.others.size();
        FrameUniforms u = Uniforms(lit);
        u.params.z = float(lightCount);
        id<MTLBuffer> lights =
            Buffer(lit.others.data(), lit.others.size() * sizeof(GpuLight));
        id<MTLTexture> dome = lit.domeTexture ? lit.domeTexture : _blackDome;

        std::vector<uint32_t> opaque, translucent;
        SortDraws(&opaque, &translucent);
        const bool picking = !_pickQueue.empty();
        const bool selection = _anySelected;

        id<MTLCommandBuffer> commands = [_queue commandBuffer];
        // Both modes are path traced where the GPU traces rays; the raster
        // path is for a GPU that cannot, and draws the sky
        // alone when there is nothing to trace.
        const bool realtime = Realtime() && !_draws.empty();
        const bool trace = _trace && !_draws.empty() &&
                           (realtime || _mode == OVRIG_RENDER_MODE_PATH_TRACED);
        id<MTLTexture> shown = _hdr;
        if (trace) {
            EncodeTrace(commands, u, lights, dome);
            if (realtime) {
                EncodeDenoise(commands);
                shown = _denoised;
            }
        } else {
            if (u.keyDir.w != 0.0f) {
                EncodeShadow(commands, u, opaque);
            }
            EncodeRaster(commands, u, lights, dome, opaque, translucent);
        }
        if (picking || selection) {
            EncodeIds(commands, u, opaque, translucent);
        }
        // The real-time path exposes before the denoiser does its work.
        EncodeFinal(commands, selection, shown,
                    shown == _denoised ? 1.0f : _exposure);

        // Read-backs: the picks' rectangles and, when asked, the colour.
        struct Readback {
            Pick pick;
            id<MTLBuffer> ids, normals, depth;
            int w, h;
        };
        std::vector<Readback> reads;
        id<MTLBlitCommandEncoder> blit = [commands blitCommandEncoder];
        for (const Pick &pick : _pickQueue) {
            Readback r{pick, nil, nil, nil, pick.x1 - pick.x0 + 1,
                       pick.y1 - pick.y0 + 1};
            const NSUInteger n = NSUInteger(r.w * r.h);
            r.ids = [_device newBufferWithLength:n * 4 options:MTLResourceStorageModeShared];
            r.normals = [_device newBufferWithLength:n * 8 options:MTLResourceStorageModeShared];
            r.depth = [_device newBufferWithLength:n * 4 options:MTLResourceStorageModeShared];
            const MTLOrigin origin = MTLOriginMake(NSUInteger(pick.x0), NSUInteger(pick.y0), 0);
            const MTLSize size = MTLSizeMake(NSUInteger(r.w), NSUInteger(r.h), 1);
            [blit copyFromTexture:_idTarget sourceSlice:0 sourceLevel:0
                     sourceOrigin:origin sourceSize:size toBuffer:r.ids
                destinationOffset:0 destinationBytesPerRow:NSUInteger(r.w) * 4
              destinationBytesPerImage:n * 4];
            [blit copyFromTexture:_normalTarget sourceSlice:0 sourceLevel:0
                     sourceOrigin:origin sourceSize:size toBuffer:r.normals
                destinationOffset:0 destinationBytesPerRow:NSUInteger(r.w) * 8
              destinationBytesPerImage:n * 8];
            [blit copyFromTexture:_idDepth sourceSlice:0 sourceLevel:0
                     sourceOrigin:origin sourceSize:size toBuffer:r.depth
                destinationOffset:0 destinationBytesPerRow:NSUInteger(r.w) * 4
              destinationBytesPerImage:n * 4];
            reads.push_back(r);
        }
        id<MTLBuffer> colorCopy;
        if (_keepCpuColor) {
            const NSUInteger bytes = NSUInteger(_width) * _height * 4;
            colorCopy = [_device newBufferWithLength:bytes options:MTLResourceStorageModeShared];
            [blit copyFromTexture:_color sourceSlice:0 sourceLevel:0
                     sourceOrigin:MTLOriginMake(0, 0, 0)
                       sourceSize:MTLSizeMake(_width, _height, 1)
                         toBuffer:colorCopy destinationOffset:0
           destinationBytesPerRow:NSUInteger(_width) * 4
         destinationBytesPerImage:bytes];
        }
        [blit endEncoding];
        [commands commit];
        [commands waitUntilCompleted];
        if (commands.status == MTLCommandBufferStatusError) {
            return Fail(std::string("the frame failed: ") +
                        (commands.error ? commands.error.localizedDescription.UTF8String
                                        : "unknown error"));
        }
        ++_frameIndex;
        _prevViewProj = _viewProj;
        _hasPrev = true;
        EndFrame();
        _rendered = true;
        if (colorCopy) {
            const auto *bytes = static_cast<const uint8_t *>(colorCopy.contents);
            _cpuColor.assign(bytes, bytes + colorCopy.length);
            _cpuWidth = _width;
            _cpuHeight = _height;
        }
        for (const Readback &r : reads) {
            ServePick(r.pick, r.w, r.h,
                      static_cast<const uint32_t *>(r.ids.contents),
                      static_cast<const uint16_t *>(r.normals.contents),
                      static_cast<const float *>(r.depth.contents));
        }
        _pickQueue.clear();
        return OVRIG_OK;
    }

    static float Half(uint16_t h)
    {
        __fp16 v;
        std::memcpy(&v, &h, 2);
        return float(v);
    }

    // A small rectangle (a tap) answers the prim nearest its middle; a
    // larger one every prim seen in it, nearest first.
    void ServePick(const Pick &pick, int w, int h, const uint32_t *ids,
                   const uint16_t *normals, const float *depth)
    {
        PickResult result;
        struct Seen {
            uint32_t id;
            int index;
            float rank;
        };
        std::map<uint32_t, Seen> seen;
        const bool tap = w <= 8 && h <= 8;
        const float cx = (w - 1) * 0.5f, cy = (h - 1) * 0.5f;
        for (int y = 0; y < h; ++y) {
            for (int x = 0; x < w; ++x) {
                const int i = y * w + x;
                const uint32_t id = ids[i];
                if (id == 0 || id >= _pickPaths.size()) {
                    continue;
                }
                const float rank =
                    tap ? (x - cx) * (x - cx) + (y - cy) * (y - cy)
                        : -depth[i]; // reversed depth: larger is nearer
                auto it = seen.find(id);
                if (it == seen.end() || rank < it->second.rank) {
                    seen[id] = Seen{id, i, rank};
                }
            }
        }
        std::vector<Seen> order;
        for (const auto &entry : seen) {
            order.push_back(entry.second);
        }
        std::sort(order.begin(), order.end(),
                  [](const Seen &a, const Seen &b) { return a.rank < b.rank; });
        if (tap && order.size() > 1) {
            order.resize(1);
        }
        const M4 inv = Inverse(_viewProj);
        for (const Seen &s : order) {
            const int x = pick.x0 + s.index % w;
            const int y = pick.y0 + s.index / w;
            const double ndc[3] = {(x + 0.5) / _width * 2.0 - 1.0,
                                   1.0 - (y + 0.5) / _height * 2.0,
                                   double(depth[s.index])};
            double world[3];
            double wsum = ndc[0] * inv.m[3] + ndc[1] * inv.m[7] +
                          ndc[2] * inv.m[11] + inv.m[15];
            for (int j = 0; j < 3; ++j) {
                world[j] = (ndc[0] * inv.m[j] + ndc[1] * inv.m[4 + j] +
                            ndc[2] * inv.m[8 + j] + inv.m[12 + j]) /
                           (std::fabs(wsum) > 1e-300 ? wsum : 1.0);
            }
            ovrig_pick_hit_t hit{};
            hit.instance_id = uint32_t(result.hits.size());
            for (int c = 0; c < 3; ++c) {
                hit.world_position[c] = world[c];
                hit.world_normal[c] = Half(normals[s.index * 4 + c]);
            }
            result.paths.push_back(_pickPaths[s.id]);
            result.hits.push_back(hit);
        }
        _pickResults[pick.ticket] = std::move(result);
    }

    id<MTLDevice> _device;
    id<MTLCommandQueue> _queue;
    id<MTLLibrary> _library;
    id<MTLRenderPipelineState> _opaque, _translucent, _sky, _ids, _shadow, _final;
    id<MTLComputePipelineState> _trace;
    id<MTLDepthStencilState> _depthWrite, _depthRead, _depthNone, _depthShadow;
    id<MTLTexture> _msaaColor, _msaaDepth, _hdr, _accum, _idTarget, _normalTarget,
        _idDepth, _color, _shadowMap, _blackDome, _noIds;
    id<MTLBuffer> _geomTable, _materials, _groupOf;
    id<MTLAccelerationStructure> _tlas;
    NSArray<id<MTLAccelerationStructure>> *_tlasBlases;
    std::vector<id<MTLTexture>> _textures;
    std::unordered_map<std::string, id<MTLTexture>> _textureCache;
    uint32_t _width = 1;
    uint32_t _height = 1;
    float _exposure = kExposure;
    ovrig_render_mode_t _mode = OVRIG_RENDER_MODE_INTERACTIVE;
    ovrig_camera_t _camera{};
    bool _hasCamera = false;
    simd_float3 _eye = simd_make_float3(0, 0, 10);
    simd_float3 _forward = simd_make_float3(0, 0, -1);
    bool _ortho = false;
    M4 _viewProj;
    Store _main, _ghosts, _heat;
    std::unordered_map<std::string, M4> _overridePaths;
    std::map<std::string, std::vector<float>> _primvars;
    std::unordered_map<const Store *, uint32_t> _materialBase;
    std::vector<Draw> _draws;
    std::vector<std::string> _pickPaths;
    simd_float3 _boundsLo, _boundsHi;
    bool _drawStale = true;
    OvrigDenoiser _denoiser;
    // A denoiser being built on _denoiserQueue, for the newest size asked.
    struct PendingDenoiser {
        std::mutex lock;
        uint64_t wanted = 0;
        OvrigDenoiser denoiser;
    };
    std::shared_ptr<PendingDenoiser> _pending =
        std::make_shared<PendingDenoiser>();
    dispatch_queue_t _denoiserQueue =
        dispatch_queue_create("ovrig.metal.denoiser", DISPATCH_QUEUE_SERIAL);
    id<MTLTexture> _rtColor, _rtDepth, _rtMotion, _rtNormal, _rtDiffuse,
        _rtSpecular, _rtRoughness, _rtReactive, _denoised;
    bool _resetHistory = true;
    bool _hasPrev = false;
    M4 _prevViewProj, _view, _proj;
    simd_float2 _jitter = simd_make_float2(0, 0);
    bool _materialsStale = true;
    bool _groupsStale = true;
    bool _tlasStale = true;
    bool _anySelected = false;
    std::unordered_map<std::string, uint32_t> _selection;
    std::map<uint32_t, std::vector<std::string>> _members;
    std::array<SelectionStyle, 256> _styles{};
    std::deque<Pick> _pickQueue;
    std::map<uint32_t, PickResult> _pickResults;
    std::vector<std::string> _servedPaths;
    std::map<uint64_t, Mapping> _mappings;
    uint64_t _nextMapping = 1;
    bool _presenting = false;
    bool _keepCpuColor = true;
    bool _rendered = false;
    std::vector<uint8_t> _cpuColor;
    uint32_t _cpuWidth = 0;
    uint32_t _cpuHeight = 0;
    uint32_t _frameIndex = 0;
    uint32_t _samples = 0;
};

} // namespace

bool
MetalAvailable()
{
    @autoreleasepool {
        return MTLCreateSystemDefaultDevice() != nil;
    }
}

std::unique_ptr<Backend>
CreateMetal(const ovrig_render_desc_t &desc)
{
    @autoreleasepool {
        if (desc.native_window) {
            SetLastError("metal backend: create the renderer offscreen and "
                         "attach a window with ovrig_presenter_create");
            return nullptr;
        }
        auto backend = std::make_unique<MetalBackend>();
        if (backend->Open(desc) != OVRIG_OK) {
            return nullptr;
        }
        return backend;
    }
}

} // namespace ovrig::render
