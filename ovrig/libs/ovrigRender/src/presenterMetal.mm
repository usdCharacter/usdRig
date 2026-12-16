// The Metal presenter (macOS): shows the Metal backend's frames in an AppKit
// view through a CAMetalLayer, as the D3D12 and Vulkan presenters show
// theirs. The backend's colour never leaves the GPU: it renders on the
// presenter's own command queue, so a present is ordered after the frame it
// shows with no fence of its own. One pass draws the window:
// out = layer.rgb + (1 - layer.a) * base, base being the frame darkened by
// the dim inside its rectangle and black outside, in 8-bit sRGB values as
// the CPU composite blends them.
#include "presenter.h"

#include "../backends/metal/metalTypes.h"

#import <AppKit/AppKit.h>
#import <Metal/Metal.h>
#import <QuartzCore/CAMetalLayer.h>

#include <algorithm>
#include <cstring>
#include <string>

#if !__has_feature(objc_arc)
#error "presenterMetal.mm is built with ARC (-fobjc-arc)"
#endif

namespace ovrig::render {
namespace {

using metal::PresentUniforms;

const char *kPresentSource = R"MSL(
#include <metal_stdlib>
using namespace metal;

struct PresentUniforms {
    int4 scene;
    float4 params;
    int4 glass; // xy its top-left in the window, zw its size
};

struct Out {
    float4 position [[position]];
};

vertex Out vs_window(uint vid [[vertex_id]])
{
    const float2 p = float2((vid << 1) & 2, vid & 2) * 2.0f - 1.0f;
    Out out;
    out.position = float4(p, 0.0f, 1.0f);
    return out;
}

constant int kTaps = 64;
constant float kSigma = 6.0f;
constant float kChroma = 0.045f;

// The scene frosted: a 64-tap Gaussian disc about `at` (scene pixels).
float3 frost(texture2d<float> scene, sampler s, float2 at, float2 texel)
{
    float3 sum = float3(0.0f);
    float total = 0.0f;
    for (int i = 0; i < kTaps; ++i) {
        const float r = 2.4f * kSigma * sqrt((float(i) + 0.5f) / float(kTaps));
        const float a = float(i) * 2.39996323f;
        const float w = exp(-r * r / (2.0f * kSigma * kSigma));
        sum += w * scene.sample(s, (at + r * float2(cos(a), sin(a))) * texel, level(0.0f)).rgb;
        total += w;
    }
    return sum / total;
}

// out = layer.rgb + (1 - layer.a) * base. Under glass the scene is read
// through the lens: shifted, frosted and mixed with the sharp scene, its
// red and blue read a little apart, as the D3D12 and Vulkan presenters do.
fragment float4 fs_window(Out in [[stage_in]],
                          constant PresentUniforms &p [[buffer(0)]],
                          texture2d<float> scene [[texture(0)]],
                          texture2d<float> layer [[texture(1)]],
                          texture2d<float> glass [[texture(2)]])
{
    constexpr sampler linear(filter::linear, address::clamp_to_edge);
    const int2 at = int2(in.position.xy);
    float3 base = float3(0.0f);
    const int2 q = at - p.scene.xy;
    if (p.params.y != 0.0f && all(q >= 0) && all(q < p.scene.zw)) {
        base = scene.read(uint2(q)).rgb;
        const int2 g = at - p.glass.xy;
        if (all(g >= 0) && all(g < p.glass.zw)) {
            const float4 m = glass.read(uint2(g));
            if (m.a > 0.0f) {
                const float2 texel = 1.0f / float2(p.scene.zw);
                const float2 shift = (round(m.rg * 255.0f) - 128.0f) * 0.25f;
                const float2 from = float2(q) + 0.5f;
                float3 lensed = frost(scene, linear, from + shift, texel);
                if (m.b < 0.999f) {
                    const float3 sharp = float3(
                        scene.sample(linear, (from + shift * (1.0f + kChroma)) * texel, level(0.0f)).r,
                        scene.sample(linear, (from + shift) * texel, level(0.0f)).g,
                        scene.sample(linear, (from + shift * (1.0f - kChroma)) * texel, level(0.0f)).b);
                    lensed = mix(sharp, lensed, m.b);
                }
                base = mix(base, lensed, m.a);
            }
        }
        base *= 1.0f - p.params.x;
    }
    float4 l = float4(0.0f);
    if (p.params.z != 0.0f && at.x < int(layer.get_width()) &&
        at.y < int(layer.get_height())) {
        l = layer.read(uint2(at));
    }
    return float4(l.rgb + (1.0f - l.a) * base, 1.0f);
}
)MSL";

class MetalPresenter final : public Presenter {
public:
    MetalPresenter(Backend &backend) : _backend(backend)
    {
    }

    // The view keeps the layer: a presenter made for it later (a new
    // stage's renderer) draws through the same one.
    ~MetalPresenter() override
    {
        _backend.AttachDeviceColor(nullptr, true);
    }

    bool Open(const ovrig_present_desc_t &desc)
    {
        _device = (__bridge id<MTLDevice>)_backend.MetalDevice();
        _queue = (__bridge id<MTLCommandQueue>)_backend.MetalCommandQueue();
        if (!_device || !_queue) {
            SetLastError("metal presenter: the renderer is not the Metal "
                         "backend");
            return false;
        }
        if (desc.window.kind != OVRIG_WINDOW_APPKIT || desc.window.window == 0) {
            SetLastError("metal presenter: needs an AppKit view "
                         "(OVRIG_WINDOW_APPKIT)");
            return false;
        }
        _view = (__bridge NSView *)reinterpret_cast<void *>(
            uintptr_t(desc.window.window));
        if (![_view isKindOfClass:[NSView class]]) {
            SetLastError("metal presenter: the window handle is not an NSView");
            return false;
        }
        NSError *error = nil;
        id<MTLLibrary> library =
            [_device newLibraryWithSource:@(kPresentSource) options:nil error:&error];
        if (!library) {
            SetLastError(std::string("metal presenter: the shader did not "
                                     "compile: ") +
                         error.localizedDescription.UTF8String);
            return false;
        }
        MTLRenderPipelineDescriptor *pipeline = [MTLRenderPipelineDescriptor new];
        pipeline.vertexFunction = [library newFunctionWithName:@"vs_window"];
        pipeline.fragmentFunction = [library newFunctionWithName:@"fs_window"];
        pipeline.colorAttachments[0].pixelFormat = MTLPixelFormatBGRA8Unorm;
        _pipeline = [_device newRenderPipelineStateWithDescriptor:pipeline
                                                            error:&error];
        if (!_pipeline) {
            SetLastError(std::string("metal presenter: ") +
                         error.localizedDescription.UTF8String);
            return false;
        }
        MTLTextureDescriptor *one = [MTLTextureDescriptor
            texture2DDescriptorWithPixelFormat:MTLPixelFormatRGBA8Unorm
                                         width:1
                                        height:1
                                     mipmapped:NO];
        _empty = [_device newTextureWithDescriptor:one];
        const uint32_t clear = 0;
        [_empty replaceRegion:MTLRegionMake2D(0, 0, 1, 1)
                  mipmapLevel:0
                    withBytes:&clear
                  bytesPerRow:4];

        // The view draws through a CAMetalLayer of ours; AppKit wants that
        // done on the main thread.
        __block CAMetalLayer *layer = nil;
        NSView *view = _view;
        id<MTLDevice> device = _device;
        const bool vsync = desc.vsync;
        auto attach = ^{
          if ([view.layer isKindOfClass:[CAMetalLayer class]]) {
              layer = (CAMetalLayer *)view.layer;
          } else {
              layer = [CAMetalLayer layer];
              view.layer = layer;
              view.wantsLayer = YES;
          }
          layer.device = device;
          layer.pixelFormat = MTLPixelFormatBGRA8Unorm;
          // The frame's values are already sRGB: show them as they are.
          CGColorSpaceRef srgb = CGColorSpaceCreateWithName(kCGColorSpaceSRGB);
          layer.colorspace = srgb;
          CGColorSpaceRelease(srgb);
          layer.framebufferOnly = NO;
          layer.displaySyncEnabled = vsync;
          layer.maximumDrawableCount = 3;
          layer.opaque = YES;
          if (view.window) {
              layer.contentsScale = view.window.backingScaleFactor;
          }
        };
        if ([NSThread isMainThread]) {
            attach();
        } else {
            dispatch_sync(dispatch_get_main_queue(), attach);
        }
        _layer = layer;
        Resize(desc.width, desc.height);
        // From here on the backend keeps its colour for us; a token stands
        // for the stream the other presenters pass.
        _backend.AttachDeviceColor(this, desc.keep_cpu_color);
        return true;
    }

    ovrig_present_api_t Api() const override
    {
        return OVRIG_PRESENT_METAL;
    }

    ovrig_status_t Resize(uint32_t width, uint32_t height) override
    {
        _width = std::max<uint32_t>(width, 1);
        _height = std::max<uint32_t>(height, 1);
        _layer.drawableSize = CGSizeMake(_width, _height);
        return OVRIG_OK;
    }

    ovrig_status_t Present(const ovrig_present_params_t &params) override
    {
        @autoreleasepool {
            if (layerDirty) {
                UploadLayer();
            }
            if (glassDirty) {
                UploadGlass();
            }
            Backend::DeviceColor color;
            const bool scene = _backend.AcquireDeviceColor(&color) == OVRIG_OK;
            id<MTLTexture> sceneTexture =
                scene ? (__bridge id<MTLTexture>)color.array : _empty;
            id<CAMetalDrawable> drawable = [_layer nextDrawable];
            if (!drawable) {
                SetLastError("metal presenter: the layer gave no drawable");
                return OVRIG_ERROR;
            }
            id<MTLCommandBuffer> commands = [_queue commandBuffer];
            MTLRenderPassDescriptor *pass =
                [MTLRenderPassDescriptor renderPassDescriptor];
            pass.colorAttachments[0].texture = drawable.texture;
            pass.colorAttachments[0].loadAction = MTLLoadActionDontCare;
            pass.colorAttachments[0].storeAction = MTLStoreActionStore;
            id<MTLRenderCommandEncoder> encoder =
                [commands renderCommandEncoderWithDescriptor:pass];
            PresentUniforms u{};
            u.scene = simd_make_int4(params.scene_x, params.scene_y,
                                     scene ? int32_t(color.width) : 0,
                                     scene ? int32_t(color.height) : 0);
            u.params = simd_make_float4(std::clamp(params.dim, 0.0f, 1.0f),
                                        scene ? 1.0f : 0.0f,
                                        _layerTexture ? 1.0f : 0.0f, 0.0f);
            u.glass = _glassTexture
                          ? simd_make_int4(glassX, glassY, int32_t(glassWidth),
                                           int32_t(glassHeight))
                          : simd_make_int4(0, 0, 0, 0);
            [encoder setRenderPipelineState:_pipeline];
            [encoder setFragmentBytes:&u length:sizeof(u) atIndex:0];
            [encoder setFragmentTexture:sceneTexture atIndex:0];
            [encoder setFragmentTexture:_layerTexture ? _layerTexture : _empty
                                atIndex:1];
            [encoder setFragmentTexture:_glassTexture ? _glassTexture : _empty
                                atIndex:2];
            [encoder drawPrimitives:MTLPrimitiveTypeTriangle
                        vertexStart:0
                        vertexCount:3];
            [encoder endEncoding];
            id<MTLBuffer> copy;
            const uint32_t w = uint32_t(drawable.texture.width);
            const uint32_t h = uint32_t(drawable.texture.height);
            if (params.read_back) {
                const NSUInteger bytes = NSUInteger(w) * h * 4;
                copy = [_device newBufferWithLength:bytes
                                            options:MTLResourceStorageModeShared];
                id<MTLBlitCommandEncoder> blit = [commands blitCommandEncoder];
                [blit copyFromTexture:drawable.texture
                                 sourceSlice:0
                                 sourceLevel:0
                                sourceOrigin:MTLOriginMake(0, 0, 0)
                                  sourceSize:MTLSizeMake(w, h, 1)
                                    toBuffer:copy
                           destinationOffset:0
                      destinationBytesPerRow:NSUInteger(w) * 4
                    destinationBytesPerImage:bytes];
                [blit endEncoding];
            }
            [commands presentDrawable:drawable];
            [commands commit];
            if (copy) {
                [commands waitUntilCompleted];
                // BGRA to RGBA.
                const auto *src = static_cast<const uint8_t *>(copy.contents);
                readBack.resize(copy.length);
                for (size_t i = 0; i + 3 < copy.length; i += 4) {
                    readBack[i] = src[i + 2];
                    readBack[i + 1] = src[i + 1];
                    readBack[i + 2] = src[i];
                    readBack[i + 3] = src[i + 3];
                }
                readBackWidth = w;
                readBackHeight = h;
            }
            _backend.ReleaseDeviceColor(this);
            return OVRIG_OK;
        }
    }

private:
    void UploadLayer()
    {
        layerDirty = false;
        if (layer.empty() || layerWidth == 0 || layerHeight == 0) {
            _layerTexture = nil;
            return;
        }
        if (!_layerTexture || _layerTexture.width != layerWidth ||
            _layerTexture.height != layerHeight) {
            MTLTextureDescriptor *desc = [MTLTextureDescriptor
                texture2DDescriptorWithPixelFormat:MTLPixelFormatRGBA8Unorm
                                             width:layerWidth
                                            height:layerHeight
                                         mipmapped:NO];
            desc.usage = MTLTextureUsageShaderRead;
            desc.storageMode = MTLStorageModeShared;
            _layerTexture = [_device newTextureWithDescriptor:desc];
        }
        // The last present read the texture: wait for it before writing.
        id<MTLCommandBuffer> fence = [_queue commandBuffer];
        [fence commit];
        [fence waitUntilCompleted];
        [_layerTexture replaceRegion:MTLRegionMake2D(0, 0, layerWidth, layerHeight)
                         mipmapLevel:0
                           withBytes:layer.data()
                         bytesPerRow:NSUInteger(layerWidth) * 4];
    }

    // The glass map, as UploadLayer does the layer.
    void UploadGlass()
    {
        glassDirty = false;
        if (glass.empty() || glassWidth == 0 || glassHeight == 0) {
            _glassTexture = nil;
            return;
        }
        if (!_glassTexture || _glassTexture.width != glassWidth ||
            _glassTexture.height != glassHeight) {
            MTLTextureDescriptor *desc = [MTLTextureDescriptor
                texture2DDescriptorWithPixelFormat:MTLPixelFormatRGBA8Unorm
                                             width:glassWidth
                                            height:glassHeight
                                         mipmapped:NO];
            desc.usage = MTLTextureUsageShaderRead;
            desc.storageMode = MTLStorageModeShared;
            _glassTexture = [_device newTextureWithDescriptor:desc];
        }
        id<MTLCommandBuffer> fence = [_queue commandBuffer];
        [fence commit];
        [fence waitUntilCompleted];
        [_glassTexture replaceRegion:MTLRegionMake2D(0, 0, glassWidth, glassHeight)
                         mipmapLevel:0
                           withBytes:glass.data()
                         bytesPerRow:NSUInteger(glassWidth) * 4];
    }

    Backend &_backend;
    id<MTLDevice> _device;
    id<MTLCommandQueue> _queue;
    id<MTLRenderPipelineState> _pipeline;
    id<MTLTexture> _layerTexture;
    id<MTLTexture> _glassTexture;
    id<MTLTexture> _empty;
    NSView *_view;
    CAMetalLayer *_layer;
    uint32_t _width = 1;
    uint32_t _height = 1;
};

} // namespace

std::unique_ptr<Presenter>
CreateMetalPresenter(Backend &backend, const ovrig_present_desc_t &desc)
{
    @autoreleasepool {
        auto presenter = std::make_unique<MetalPresenter>(backend);
        if (!presenter->Open(desc)) {
            return nullptr;
        }
        return presenter;
    }
}

} // namespace ovrig::render
