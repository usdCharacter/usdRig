// The D3D12 presenter (Windows). The scene image is a committed texture in a
// shared heap that CUDA imports as an array; one shared fence orders CUDA's
// copy before the draw: CUDA signals an odd value after copying, the queue
// waits for it, draws and signals the next value, which the CPU waits on
// before it reuses the command allocator or the scene image.
#include "presenter.h"

#if defined(_WIN32)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>

#include <d3d12.h>
#include <d3dcompiler.h>
#include <dxgi1_6.h>
#include <wrl/client.h>

#include <algorithm>
#include <cstring>
#include <vector>
#endif

namespace ovrig::render {

#if defined(_WIN32)
namespace {

using Microsoft::WRL::ComPtr;

constexpr DXGI_FORMAT kFormat = DXGI_FORMAT_R8G8B8A8_UNORM;
constexpr UINT kBufferCount = 2;

// Fullscreen triangle; the pixel shader reads the scene and the layer with
// Load, so the window shows them 1:1 with no filtering. Under glass (the
// glass map, ovrig_presenter_set_glass) the scene is read through the lens
// instead: shifted, frosted by a 64-tap Gaussian disc and mixed with the
// sharp scene, its red and blue read a little apart.
constexpr const char kShader[] = R"(
Texture2D<float4> scene : register(t0);
Texture2D<float4> layer : register(t1);
Texture2D<float4> glass : register(t2);
SamplerState linearClamp : register(s0);
cbuffer Params : register(b0) {
    int2 sceneOrigin;
    uint2 sceneSize;
    int2 glassOrigin;
    uint2 glassSize;
    float dim;
};
static const int kTaps = 64;
static const float kSigma = 6.0;
static const float kChroma = 0.045;
float3 Frost(float2 at, float2 texel) {
    float3 sum = 0;
    float total = 0;
    [unroll] for (int i = 0; i < kTaps; ++i) {
        float r = 2.4 * kSigma * sqrt((i + 0.5) / kTaps);
        float a = i * 2.39996323;
        float w = exp(-r * r / (2 * kSigma * kSigma));
        float2 o = r * float2(cos(a), sin(a));
        sum += w * scene.SampleLevel(linearClamp, (at + o) * texel, 0).rgb;
        total += w;
    }
    return sum / total;
}
float3 Read(float2 at, float2 texel) {
    return scene.SampleLevel(linearClamp, at * texel, 0).rgb;
}
float4 vs(uint id : SV_VertexID) : SV_Position {
    float2 uv = float2((id << 1) & 2, id & 2);
    return float4(uv * float2(2, -2) + float2(-1, 1), 0, 1);
}
float4 ps(float4 position : SV_Position) : SV_Target {
    int2 p = int2(position.xy);
    int2 s = p - sceneOrigin;
    float3 base = 0;
    if (all(s >= 0) && all(s < int2(sceneSize))) {
        base = scene.Load(int3(s, 0)).rgb;
        int2 g = p - glassOrigin;
        if (all(g >= 0) && all(g < int2(glassSize))) {
            float4 m = glass.Load(int3(g, 0));
            if (m.a > 0) {
                float2 texel = 1.0 / float2(sceneSize);
                float2 shift = (round(m.rg * 255) - 128) * 0.25;
                float2 at = float2(s) + 0.5;
                float3 lensed = Frost(at + shift, texel);
                if (m.b < 0.999) {
                    float3 sharp = float3(
                        Read(at + shift * (1 + kChroma), texel).r,
                        Read(at + shift, texel).g,
                        Read(at + shift * (1 - kChroma), texel).b);
                    lensed = lerp(sharp, lensed, m.b);
                }
                base = lerp(base, lensed, m.a);
            }
        }
        base *= 1 - dim;
    }
    float4 over = layer.Load(int3(p, 0));
    return float4(over.rgb + (1 - over.a) * base, 1);
}
)";

// Laid out as the shader's Params.
struct Constants {
    int32_t originX;
    int32_t originY;
    uint32_t sceneWidth;
    uint32_t sceneHeight;
    int32_t glassX;
    int32_t glassY;
    uint32_t glassWidth;
    uint32_t glassHeight;
    float dim;
};

D3D12_RESOURCE_BARRIER
Transition(ID3D12Resource *resource, D3D12_RESOURCE_STATES from,
           D3D12_RESOURCE_STATES to)
{
    D3D12_RESOURCE_BARRIER barrier{};
    barrier.Type = D3D12_RESOURCE_BARRIER_TYPE_TRANSITION;
    barrier.Transition.pResource = resource;
    barrier.Transition.Subresource = D3D12_RESOURCE_BARRIER_ALL_SUBRESOURCES;
    barrier.Transition.StateBefore = from;
    barrier.Transition.StateAfter = to;
    return barrier;
}

D3D12_RESOURCE_DESC
TextureDesc(uint32_t width, uint32_t height)
{
    D3D12_RESOURCE_DESC desc{};
    desc.Dimension = D3D12_RESOURCE_DIMENSION_TEXTURE2D;
    desc.Width = width;
    desc.Height = height;
    desc.DepthOrArraySize = 1;
    desc.MipLevels = 1;
    desc.Format = kFormat;
    desc.SampleDesc.Count = 1;
    desc.Layout = D3D12_TEXTURE_LAYOUT_UNKNOWN;
    return desc;
}

D3D12_RESOURCE_DESC
BufferDesc(uint64_t bytes)
{
    D3D12_RESOURCE_DESC desc{};
    desc.Dimension = D3D12_RESOURCE_DIMENSION_BUFFER;
    desc.Width = bytes;
    desc.Height = 1;
    desc.DepthOrArraySize = 1;
    desc.MipLevels = 1;
    desc.SampleDesc.Count = 1;
    desc.Layout = D3D12_TEXTURE_LAYOUT_ROW_MAJOR;
    return desc;
}

D3D12_HEAP_PROPERTIES
Heap(D3D12_HEAP_TYPE type)
{
    D3D12_HEAP_PROPERTIES heap{};
    heap.Type = type;
    return heap;
}

uint32_t
AlignedPitch(uint32_t width)
{
    const uint32_t align = D3D12_TEXTURE_DATA_PITCH_ALIGNMENT;
    return (width * 4 + align - 1) / align * align;
}

class D3D12Presenter final : public Presenter {
public:
    explicit D3D12Presenter(Backend &backend) : _backend(backend)
    {
    }

    ~D3D12Presenter() override
    {
        WaitIdle();
        if (_attached) {
            _backend.AttachDeviceColor(nullptr, true);
        }
        _bridge.reset();
        if (_fenceEvent) {
            CloseHandle(_fenceEvent);
        }
    }

    ovrig_status_t Open(const ovrig_present_desc_t &desc)
    {
        _hwnd =
            reinterpret_cast<HWND>(static_cast<uintptr_t>(desc.window.window));
        _vsync = desc.vsync;
        std::string error;
        _bridge = CudaBridge::Open(&error);
        if (!_bridge) {
            return Fail("D3D12 presenter: " + error);
        }
        ovrig_status_t status = OpenDevice();
        if (status == OVRIG_OK) {
            status = OpenPipeline();
        }
        if (status == OVRIG_OK) {
            status = OpenSwapChain(desc.width, desc.height);
        }
        if (status == OVRIG_OK) {
            status = OpenFence();
        }
        if (status != OVRIG_OK) {
            return status;
        }
        status =
            _backend.AttachDeviceColor(_bridge->stream(), desc.keep_cpu_color);
        _attached = status == OVRIG_OK;
        return status;
    }

    ovrig_present_api_t Api() const override
    {
        return OVRIG_PRESENT_D3D12;
    }

    ovrig_status_t Resize(uint32_t width, uint32_t height) override
    {
        if (width == _width && height == _height) {
            return OVRIG_OK;
        }
        WaitIdle();
        for (auto &buffer : _buffers) {
            buffer.Reset();
        }
        if (FAILED(_swapChain->ResizeBuffers(kBufferCount, width, height,
                                             kFormat, _swapFlags))) {
            return Fail("D3D12 presenter: ResizeBuffers failed");
        }
        _width = width;
        _height = height;
        return MakeTargets();
    }

    ovrig_status_t Present(const ovrig_present_params_t &params) override
    {
        WaitIdle();
        ovrig_status_t status = TakeColor();
        if (status != OVRIG_OK) {
            return status;
        }
        if (FAILED(_allocator->Reset()) ||
            FAILED(_list->Reset(_allocator.Get(), _pipeline.Get()))) {
            return Fail("D3D12 presenter: could not reset the command list");
        }
        status = UploadLayer();
        if (status == OVRIG_OK) {
            status = UploadGlass();
        }
        if (status != OVRIG_OK) {
            _list->Close();
            return status;
        }
        Record(params);
        if (FAILED(_list->Close())) {
            return Fail("D3D12 presenter: could not record the frame");
        }
        ID3D12CommandList *lists[] = {_list.Get()};
        _queue->ExecuteCommandLists(1, lists);
        const UINT flags = !_vsync && _tearing ? DXGI_PRESENT_ALLOW_TEARING : 0;
        const HRESULT presented = _swapChain->Present(_vsync ? 1 : 0, flags);
        _drawn = ++_fenceValue;
        _queue->Signal(_fence.Get(), _drawn);
        if (FAILED(presented)) {
            return Fail("D3D12 presenter: Present failed");
        }
        if (params.read_back) {
            WaitIdle();
            CopyReadBack();
        }
        return OVRIG_OK;
    }

private:
    ovrig_status_t Fail(std::string message)
    {
        SetLastError(std::move(message));
        return OVRIG_ERROR;
    }

    ovrig_status_t OpenDevice()
    {
        if (FAILED(CreateDXGIFactory2(0, IID_PPV_ARGS(&_factory)))) {
            return Fail("D3D12 presenter: no DXGI factory");
        }
        // The adapter CUDA device 0 (ovrtx's) runs on.
        char luid[8] = {};
        unsigned nodeMask = 0;
        {
            CudaDriver::Current current(_bridge->driver());
            if (_bridge->driver().deviceGetLuid(
                    luid, &nodeMask, _bridge->driver().device()) != 0) {
                return Fail("D3D12 presenter: CUDA device 0 has no LUID");
            }
        }
        ComPtr<IDXGIAdapter1> adapter;
        for (UINT i = 0;
             _factory->EnumAdapters1(i, &adapter) != DXGI_ERROR_NOT_FOUND;
             ++i) {
            DXGI_ADAPTER_DESC1 desc{};
            adapter->GetDesc1(&desc);
            if (std::memcmp(&desc.AdapterLuid, luid, sizeof(luid)) == 0) {
                break;
            }
            adapter.Reset();
        }
        if (!adapter) {
            return Fail("D3D12 presenter: no DXGI adapter matches CUDA "
                        "device 0");
        }
        if (FAILED(D3D12CreateDevice(adapter.Get(), D3D_FEATURE_LEVEL_12_0,
                                     IID_PPV_ARGS(&_device)))) {
            return Fail("D3D12 presenter: D3D12CreateDevice failed");
        }
        D3D12_COMMAND_QUEUE_DESC queue{};
        queue.Type = D3D12_COMMAND_LIST_TYPE_DIRECT;
        if (FAILED(
                _device->CreateCommandQueue(&queue, IID_PPV_ARGS(&_queue))) ||
            FAILED(_device->CreateCommandAllocator(
                D3D12_COMMAND_LIST_TYPE_DIRECT, IID_PPV_ARGS(&_allocator))) ||
            FAILED(_device->CreateCommandList(0, D3D12_COMMAND_LIST_TYPE_DIRECT,
                                              _allocator.Get(), nullptr,
                                              IID_PPV_ARGS(&_list))) ||
            FAILED(_list->Close())) {
            return Fail("D3D12 presenter: could not create the queue");
        }
        D3D12_DESCRIPTOR_HEAP_DESC rtv{};
        rtv.Type = D3D12_DESCRIPTOR_HEAP_TYPE_RTV;
        rtv.NumDescriptors = kBufferCount;
        D3D12_DESCRIPTOR_HEAP_DESC srv{};
        srv.Type = D3D12_DESCRIPTOR_HEAP_TYPE_CBV_SRV_UAV;
        srv.NumDescriptors = 3;
        srv.Flags = D3D12_DESCRIPTOR_HEAP_FLAG_SHADER_VISIBLE;
        if (FAILED(
                _device->CreateDescriptorHeap(&rtv, IID_PPV_ARGS(&_rtvHeap))) ||
            FAILED(
                _device->CreateDescriptorHeap(&srv, IID_PPV_ARGS(&_srvHeap)))) {
            return Fail("D3D12 presenter: could not create descriptor heaps");
        }
        _rtvStride = _device->GetDescriptorHandleIncrementSize(
            D3D12_DESCRIPTOR_HEAP_TYPE_RTV);
        _srvStride = _device->GetDescriptorHandleIncrementSize(
            D3D12_DESCRIPTOR_HEAP_TYPE_CBV_SRV_UAV);
        WriteSrv(0, nullptr);
        WriteSrv(1, nullptr);
        WriteSrv(2, nullptr);
        return OVRIG_OK;
    }

    ovrig_status_t OpenPipeline()
    {
        D3D12_DESCRIPTOR_RANGE range{};
        range.RangeType = D3D12_DESCRIPTOR_RANGE_TYPE_SRV;
        range.NumDescriptors = 3;
        D3D12_ROOT_PARAMETER parameters[2] = {};
        parameters[0].ParameterType = D3D12_ROOT_PARAMETER_TYPE_32BIT_CONSTANTS;
        parameters[0].Constants.Num32BitValues = sizeof(Constants) / 4;
        parameters[0].ShaderVisibility = D3D12_SHADER_VISIBILITY_PIXEL;
        parameters[1].ParameterType =
            D3D12_ROOT_PARAMETER_TYPE_DESCRIPTOR_TABLE;
        parameters[1].DescriptorTable.NumDescriptorRanges = 1;
        parameters[1].DescriptorTable.pDescriptorRanges = &range;
        parameters[1].ShaderVisibility = D3D12_SHADER_VISIBILITY_PIXEL;
        // Bilinear reads of the scene for the glass.
        D3D12_STATIC_SAMPLER_DESC sampler{};
        sampler.Filter = D3D12_FILTER_MIN_MAG_MIP_LINEAR;
        sampler.AddressU = sampler.AddressV = sampler.AddressW =
            D3D12_TEXTURE_ADDRESS_MODE_CLAMP;
        sampler.MaxLOD = D3D12_FLOAT32_MAX;
        sampler.ShaderRegister = 0;
        sampler.ShaderVisibility = D3D12_SHADER_VISIBILITY_PIXEL;
        D3D12_ROOT_SIGNATURE_DESC root{};
        root.NumParameters = 2;
        root.pParameters = parameters;
        root.NumStaticSamplers = 1;
        root.pStaticSamplers = &sampler;
        ComPtr<ID3DBlob> blob;
        ComPtr<ID3DBlob> errors;
        if (FAILED(D3D12SerializeRootSignature(
                &root, D3D_ROOT_SIGNATURE_VERSION_1, &blob, &errors)) ||
            FAILED(_device->CreateRootSignature(0, blob->GetBufferPointer(),
                                                blob->GetBufferSize(),
                                                IID_PPV_ARGS(&_root)))) {
            return Fail("D3D12 presenter: could not build the root signature");
        }
        ComPtr<ID3DBlob> vs;
        ComPtr<ID3DBlob> ps;
        std::string compileError;
        const auto compile = [&](const char *entry, const char *target,
                                 ComPtr<ID3DBlob> *out) {
            errors.Reset();
            if (SUCCEEDED(D3DCompile(kShader, sizeof(kShader) - 1, "present",
                                     nullptr, nullptr, entry, target,
                                     D3DCOMPILE_OPTIMIZATION_LEVEL3, 0,
                                     out->ReleaseAndGetAddressOf(),
                                     errors.ReleaseAndGetAddressOf()))) {
                return true;
            }
            compileError = "D3D12 presenter: shader: ";
            if (errors) {
                compileError.append(
                    static_cast<const char *>(errors->GetBufferPointer()),
                    errors->GetBufferSize());
            }
            return false;
        };
        if (!compile("vs", "vs_5_0", &vs) || !compile("ps", "ps_5_0", &ps)) {
            return Fail(compileError);
        }
        D3D12_GRAPHICS_PIPELINE_STATE_DESC pso{};
        pso.pRootSignature = _root.Get();
        pso.VS = {vs->GetBufferPointer(), vs->GetBufferSize()};
        pso.PS = {ps->GetBufferPointer(), ps->GetBufferSize()};
        pso.BlendState.RenderTarget[0].RenderTargetWriteMask =
            D3D12_COLOR_WRITE_ENABLE_ALL;
        pso.SampleMask = UINT_MAX;
        pso.RasterizerState.FillMode = D3D12_FILL_MODE_SOLID;
        pso.RasterizerState.CullMode = D3D12_CULL_MODE_NONE;
        pso.RasterizerState.DepthClipEnable = TRUE;
        pso.PrimitiveTopologyType = D3D12_PRIMITIVE_TOPOLOGY_TYPE_TRIANGLE;
        pso.NumRenderTargets = 1;
        pso.RTVFormats[0] = kFormat;
        pso.SampleDesc.Count = 1;
        if (FAILED(_device->CreateGraphicsPipelineState(
                &pso, IID_PPV_ARGS(&_pipeline)))) {
            return Fail("D3D12 presenter: could not build the pipeline");
        }
        return OVRIG_OK;
    }

    ovrig_status_t OpenSwapChain(uint32_t width, uint32_t height)
    {
        ComPtr<IDXGIFactory5> factory5;
        BOOL tearing = FALSE;
        if (SUCCEEDED(_factory.As(&factory5)) &&
            SUCCEEDED(factory5->CheckFeatureSupport(
                DXGI_FEATURE_PRESENT_ALLOW_TEARING, &tearing,
                sizeof(tearing)))) {
            _tearing = tearing == TRUE;
        }
        _swapFlags = _tearing ? DXGI_SWAP_CHAIN_FLAG_ALLOW_TEARING : 0;
        DXGI_SWAP_CHAIN_DESC1 desc{};
        desc.Width = width;
        desc.Height = height;
        desc.Format = kFormat;
        desc.SampleDesc.Count = 1;
        desc.BufferUsage = DXGI_USAGE_RENDER_TARGET_OUTPUT;
        desc.BufferCount = kBufferCount;
        desc.SwapEffect = DXGI_SWAP_EFFECT_FLIP_DISCARD;
        desc.AlphaMode = DXGI_ALPHA_MODE_IGNORE;
        desc.Flags = _swapFlags;
        ComPtr<IDXGISwapChain1> swapChain;
        if (FAILED(_factory->CreateSwapChainForHwnd(
                _queue.Get(), _hwnd, &desc, nullptr, nullptr, &swapChain)) ||
            FAILED(swapChain.As(&_swapChain))) {
            return Fail("D3D12 presenter: could not create a swap chain on "
                        "the window");
        }
        _factory->MakeWindowAssociation(_hwnd, DXGI_MWA_NO_ALT_ENTER);
        _width = width;
        _height = height;
        return MakeTargets();
    }

    ovrig_status_t MakeTargets()
    {
        D3D12_CPU_DESCRIPTOR_HANDLE rtv =
            _rtvHeap->GetCPUDescriptorHandleForHeapStart();
        for (UINT i = 0; i < kBufferCount; ++i) {
            if (FAILED(_swapChain->GetBuffer(i, IID_PPV_ARGS(&_buffers[i])))) {
                return Fail("D3D12 presenter: no swap-chain buffer");
            }
            _device->CreateRenderTargetView(_buffers[i].Get(), nullptr, rtv);
            rtv.ptr += _rtvStride;
        }
        return OVRIG_OK;
    }

    ovrig_status_t OpenFence()
    {
        if (FAILED(_device->CreateFence(0, D3D12_FENCE_FLAG_SHARED,
                                        IID_PPV_ARGS(&_fence)))) {
            return Fail("D3D12 presenter: could not create a shared fence");
        }
        _fenceEvent = CreateEventA(nullptr, FALSE, FALSE, nullptr);
        HANDLE shared = nullptr;
        if (!_fenceEvent ||
            FAILED(_device->CreateSharedHandle(
                _fence.Get(), nullptr, GENERIC_ALL, nullptr, &shared))) {
            return Fail("D3D12 presenter: could not share the fence");
        }
        cu::ExternalSemaphoreHandleDesc desc{};
        desc.type = cu::kExternalSemaphoreD3D12Fence;
        desc.handle.win32.handle = shared;
        std::string error;
        const bool imported = _bridge->ImportTimeline(desc, &error);
        CloseHandle(shared);
        if (!imported) {
            return Fail("D3D12 presenter: " + error);
        }
        return OVRIG_OK;
    }

    // Copies the newest frame into the scene image on the CUDA stream and
    // makes the queue wait for it.
    ovrig_status_t TakeColor()
    {
        Backend::DeviceColor color;
        const ovrig_status_t acquired = _backend.AcquireDeviceColor(&color);
        if (acquired == OVRIG_PENDING) {
            return OVRIG_OK;
        }
        if (acquired != OVRIG_OK) {
            return acquired;
        }
        if (color.width != _sceneWidth || color.height != _sceneHeight) {
            const ovrig_status_t made = MakeScene(color.width, color.height);
            if (made != OVRIG_OK) {
                _backend.ReleaseDeviceColor(_bridge->stream());
                return made;
            }
        }
        const uint64_t copied = ++_fenceValue;
        std::string error;
        const bool ok = _bridge->Copy(color, 0, copied, &error);
        _backend.ReleaseDeviceColor(_bridge->stream());
        if (!ok) {
            return Fail("D3D12 presenter: " + error);
        }
        _queue->Wait(_fence.Get(), copied);
        return OVRIG_OK;
    }

    ovrig_status_t MakeScene(uint32_t width, uint32_t height)
    {
        _bridge->ReleaseImage();
        _scene.Reset();
        _sceneWidth = _sceneHeight = 0;
        const D3D12_RESOURCE_DESC desc = TextureDesc(width, height);
        const D3D12_HEAP_PROPERTIES heap = Heap(D3D12_HEAP_TYPE_DEFAULT);
        if (FAILED(_device->CreateCommittedResource(
                &heap, D3D12_HEAP_FLAG_SHARED, &desc,
                D3D12_RESOURCE_STATE_COMMON, nullptr, IID_PPV_ARGS(&_scene)))) {
            return Fail("D3D12 presenter: could not create the shared scene "
                        "image");
        }
        HANDLE shared = nullptr;
        if (FAILED(_device->CreateSharedHandle(
                _scene.Get(), nullptr, GENERIC_ALL, nullptr, &shared))) {
            return Fail("D3D12 presenter: could not share the scene image");
        }
        const D3D12_RESOURCE_ALLOCATION_INFO info =
            _device->GetResourceAllocationInfo(0, 1, &desc);
        cu::ExternalMemoryHandleDesc memory{};
        memory.type = cu::kExternalMemoryD3D12Resource;
        memory.handle.win32.handle = shared;
        memory.size = info.SizeInBytes;
        memory.flags = cu::kExternalMemoryDedicated;
        std::string error;
        const bool imported =
            _bridge->ImportImage(memory, width, height, &error);
        CloseHandle(shared);
        if (!imported) {
            _scene.Reset();
            return Fail("D3D12 presenter: " + error);
        }
        _sceneWidth = width;
        _sceneHeight = height;
        WriteSrv(0, _scene.Get());
        return OVRIG_OK;
    }

    // An image the CPU hands over: a texture, the upload buffer it is
    // copied from, its size and its descriptor slot.
    struct Uploaded {
        ComPtr<ID3D12Resource> texture;
        ComPtr<ID3D12Resource> upload;
        uint32_t width = 0;
        uint32_t height = 0;
    };

    ovrig_status_t UploadLayer()
    {
        if (!layerDirty) {
            return OVRIG_OK;
        }
        layerDirty = false;
        return Upload(&_layer, 1, layer, layerWidth, layerHeight, "layer");
    }

    ovrig_status_t UploadGlass()
    {
        if (!glassDirty) {
            return OVRIG_OK;
        }
        glassDirty = false;
        _glassX = glassX;
        _glassY = glassY;
        return Upload(&_glass, 2, glass, glassWidth, glassHeight, "glass");
    }

    // Records the copy of `pixels` (`width` by `height`, 8-bit RGBA) into
    // `image`, made anew when its size changed; none when either is zero.
    ovrig_status_t Upload(Uploaded *image, UINT slot,
                          const std::vector<uint8_t> &pixels, uint32_t width,
                          uint32_t height, const char *what)
    {
        if (width == 0 || height == 0 ||
            pixels.size() < size_t(width) * height * 4) {
            image->texture.Reset();
            image->upload.Reset();
            image->width = image->height = 0;
            WriteSrv(slot, nullptr);
            return OVRIG_OK;
        }
        const uint32_t pitch = AlignedPitch(width);
        if (width != image->width || height != image->height) {
            image->texture.Reset();
            image->upload.Reset();
            const D3D12_RESOURCE_DESC desc = TextureDesc(width, height);
            const D3D12_HEAP_PROPERTIES heap = Heap(D3D12_HEAP_TYPE_DEFAULT);
            const D3D12_RESOURCE_DESC buffer =
                BufferDesc(uint64_t(pitch) * height);
            const D3D12_HEAP_PROPERTIES upload = Heap(D3D12_HEAP_TYPE_UPLOAD);
            if (FAILED(_device->CreateCommittedResource(
                    &heap, D3D12_HEAP_FLAG_NONE, &desc,
                    D3D12_RESOURCE_STATE_COPY_DEST, nullptr,
                    IID_PPV_ARGS(&image->texture))) ||
                FAILED(_device->CreateCommittedResource(
                    &upload, D3D12_HEAP_FLAG_NONE, &buffer,
                    D3D12_RESOURCE_STATE_GENERIC_READ, nullptr,
                    IID_PPV_ARGS(&image->upload)))) {
                image->texture.Reset();
                image->upload.Reset();
                image->width = image->height = 0;
                WriteSrv(slot, nullptr);
                return Fail(
                    std::string("D3D12 presenter: could not create the ") +
                    what);
            }
            image->width = width;
            image->height = height;
            WriteSrv(slot, image->texture.Get());
        } else {
            const D3D12_RESOURCE_BARRIER toCopy =
                Transition(image->texture.Get(),
                           D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE,
                           D3D12_RESOURCE_STATE_COPY_DEST);
            _list->ResourceBarrier(1, &toCopy);
        }
        uint8_t *mapped = nullptr;
        const D3D12_RANGE none{0, 0};
        if (FAILED(image->upload->Map(0, &none,
                                      reinterpret_cast<void **>(&mapped)))) {
            return Fail(std::string("D3D12 presenter: could not map the ") +
                        what + " upload");
        }
        for (uint32_t y = 0; y < height; ++y) {
            std::memcpy(mapped + size_t(y) * pitch,
                        pixels.data() + size_t(y) * width * 4,
                        size_t(width) * 4);
        }
        image->upload->Unmap(0, nullptr);
        D3D12_TEXTURE_COPY_LOCATION to{};
        to.pResource = image->texture.Get();
        to.Type = D3D12_TEXTURE_COPY_TYPE_SUBRESOURCE_INDEX;
        D3D12_TEXTURE_COPY_LOCATION from{};
        from.pResource = image->upload.Get();
        from.Type = D3D12_TEXTURE_COPY_TYPE_PLACED_FOOTPRINT;
        from.PlacedFootprint.Footprint = {kFormat, width, height, 1, pitch};
        _list->CopyTextureRegion(&to, 0, 0, 0, &from, nullptr);
        const D3D12_RESOURCE_BARRIER toRead =
            Transition(image->texture.Get(), D3D12_RESOURCE_STATE_COPY_DEST,
                       D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE);
        _list->ResourceBarrier(1, &toRead);
        return OVRIG_OK;
    }

    void Record(const ovrig_present_params_t &params)
    {
        const UINT index = _swapChain->GetCurrentBackBufferIndex();
        ID3D12Resource *target = _buffers[index].Get();
        std::vector<D3D12_RESOURCE_BARRIER> before = {
            Transition(target, D3D12_RESOURCE_STATE_PRESENT,
                       D3D12_RESOURCE_STATE_RENDER_TARGET)};
        if (_scene) {
            before.push_back(
                Transition(_scene.Get(), D3D12_RESOURCE_STATE_COMMON,
                           D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE));
        }
        _list->ResourceBarrier(UINT(before.size()), before.data());

        D3D12_CPU_DESCRIPTOR_HANDLE rtv =
            _rtvHeap->GetCPUDescriptorHandleForHeapStart();
        rtv.ptr += size_t(index) * _rtvStride;
        _list->OMSetRenderTargets(1, &rtv, FALSE, nullptr);
        const D3D12_VIEWPORT viewport{0, 0, float(_width), float(_height),
                                      0, 1};
        const D3D12_RECT scissor{0, 0, LONG(_width), LONG(_height)};
        _list->RSSetViewports(1, &viewport);
        _list->RSSetScissorRects(1, &scissor);
        _list->SetGraphicsRootSignature(_root.Get());
        ID3D12DescriptorHeap *heaps[] = {_srvHeap.Get()};
        _list->SetDescriptorHeaps(1, heaps);
        Constants constants{
            params.scene_x, params.scene_y, _sceneWidth,
            _sceneHeight,   _glassX,        _glassY,
            _glass.width,   _glass.height,  std::clamp(params.dim, 0.0f, 1.0f)};
        _list->SetGraphicsRoot32BitConstants(0, sizeof(Constants) / 4,
                                             &constants, 0);
        _list->SetGraphicsRootDescriptorTable(
            1, _srvHeap->GetGPUDescriptorHandleForHeapStart());
        _list->IASetPrimitiveTopology(D3D_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
        _list->DrawInstanced(3, 1, 0, 0);

        std::vector<D3D12_RESOURCE_BARRIER> after;
        if (_scene) {
            after.push_back(Transition(
                _scene.Get(), D3D12_RESOURCE_STATE_PIXEL_SHADER_RESOURCE,
                D3D12_RESOURCE_STATE_COMMON));
        }
        if (params.read_back && EnsureReadBack()) {
            after.push_back(Transition(target,
                                       D3D12_RESOURCE_STATE_RENDER_TARGET,
                                       D3D12_RESOURCE_STATE_COPY_SOURCE));
            _list->ResourceBarrier(UINT(after.size()), after.data());
            after.clear();
            D3D12_TEXTURE_COPY_LOCATION to{};
            to.pResource = _readBack.Get();
            to.Type = D3D12_TEXTURE_COPY_TYPE_PLACED_FOOTPRINT;
            to.PlacedFootprint.Footprint = {kFormat, _width, _height, 1,
                                            AlignedPitch(_width)};
            D3D12_TEXTURE_COPY_LOCATION from{};
            from.pResource = target;
            from.Type = D3D12_TEXTURE_COPY_TYPE_SUBRESOURCE_INDEX;
            _list->CopyTextureRegion(&to, 0, 0, 0, &from, nullptr);
            after.push_back(Transition(target, D3D12_RESOURCE_STATE_COPY_SOURCE,
                                       D3D12_RESOURCE_STATE_PRESENT));
        } else {
            after.push_back(Transition(target,
                                       D3D12_RESOURCE_STATE_RENDER_TARGET,
                                       D3D12_RESOURCE_STATE_PRESENT));
        }
        _list->ResourceBarrier(UINT(after.size()), after.data());
        _readBackPending = params.read_back && _readBack;
    }

    bool EnsureReadBack()
    {
        const uint64_t bytes = uint64_t(AlignedPitch(_width)) * _height;
        if (_readBack && _readBackBytes >= bytes) {
            return true;
        }
        _readBack.Reset();
        const D3D12_RESOURCE_DESC desc = BufferDesc(bytes);
        const D3D12_HEAP_PROPERTIES heap = Heap(D3D12_HEAP_TYPE_READBACK);
        if (FAILED(_device->CreateCommittedResource(
                &heap, D3D12_HEAP_FLAG_NONE, &desc,
                D3D12_RESOURCE_STATE_COPY_DEST, nullptr,
                IID_PPV_ARGS(&_readBack)))) {
            return false;
        }
        _readBackBytes = bytes;
        return true;
    }

    void CopyReadBack()
    {
        if (!_readBackPending) {
            return;
        }
        _readBackPending = false;
        const uint32_t pitch = AlignedPitch(_width);
        const D3D12_RANGE range{0, size_t(pitch) * _height};
        uint8_t *mapped = nullptr;
        if (FAILED(_readBack->Map(0, &range,
                                  reinterpret_cast<void **>(&mapped)))) {
            return;
        }
        readBack.resize(size_t(_width) * _height * 4);
        for (uint32_t y = 0; y < _height; ++y) {
            std::memcpy(readBack.data() + size_t(y) * _width * 4,
                        mapped + size_t(y) * pitch, size_t(_width) * 4);
        }
        const D3D12_RANGE none{0, 0};
        _readBack->Unmap(0, &none);
        readBackWidth = _width;
        readBackHeight = _height;
    }

    void WriteSrv(UINT slot, ID3D12Resource *resource)
    {
        D3D12_SHADER_RESOURCE_VIEW_DESC desc{};
        desc.Format = kFormat;
        desc.ViewDimension = D3D12_SRV_DIMENSION_TEXTURE2D;
        desc.Shader4ComponentMapping = D3D12_DEFAULT_SHADER_4_COMPONENT_MAPPING;
        desc.Texture2D.MipLevels = 1;
        D3D12_CPU_DESCRIPTOR_HANDLE handle =
            _srvHeap->GetCPUDescriptorHandleForHeapStart();
        handle.ptr += size_t(slot) * _srvStride;
        _device->CreateShaderResourceView(resource, &desc, handle);
    }

    // Waits until the queue has finished everything submitted so far.
    void WaitIdle()
    {
        if (!_fence || _fence->GetCompletedValue() >= _drawn) {
            return;
        }
        _fence->SetEventOnCompletion(_drawn, _fenceEvent);
        WaitForSingleObject(_fenceEvent, INFINITE);
    }

    Backend &_backend;
    bool _attached = false;
    std::unique_ptr<CudaBridge> _bridge;
    HWND _hwnd = nullptr;
    bool _vsync = true;
    bool _tearing = false;
    UINT _swapFlags = 0;
    uint32_t _width = 0;
    uint32_t _height = 0;
    ComPtr<IDXGIFactory4> _factory;
    ComPtr<ID3D12Device> _device;
    ComPtr<ID3D12CommandQueue> _queue;
    ComPtr<ID3D12CommandAllocator> _allocator;
    ComPtr<ID3D12GraphicsCommandList> _list;
    ComPtr<ID3D12DescriptorHeap> _rtvHeap;
    ComPtr<ID3D12DescriptorHeap> _srvHeap;
    UINT _rtvStride = 0;
    UINT _srvStride = 0;
    ComPtr<ID3D12RootSignature> _root;
    ComPtr<ID3D12PipelineState> _pipeline;
    ComPtr<IDXGISwapChain3> _swapChain;
    ComPtr<ID3D12Resource> _buffers[kBufferCount];
    ComPtr<ID3D12Fence> _fence;
    HANDLE _fenceEvent = nullptr;
    uint64_t _fenceValue = 0;
    uint64_t _drawn = 0;
    ComPtr<ID3D12Resource> _scene;
    uint32_t _sceneWidth = 0;
    uint32_t _sceneHeight = 0;
    Uploaded _layer;
    Uploaded _glass;
    int32_t _glassX = 0;
    int32_t _glassY = 0;
    ComPtr<ID3D12Resource> _readBack;
    uint64_t _readBackBytes = 0;
    bool _readBackPending = false;
};

} // namespace
#endif

std::unique_ptr<Presenter>
CreateD3D12Presenter(Backend &backend, const ovrig_present_desc_t &desc)
{
#if defined(_WIN32)
    if (desc.window.kind != OVRIG_WINDOW_WIN32 || desc.window.window == 0) {
        SetLastError("D3D12 presenter: needs a Win32 window");
        return nullptr;
    }
    auto presenter = std::make_unique<D3D12Presenter>(backend);
    if (presenter->Open(desc) != OVRIG_OK) {
        return nullptr;
    }
    return presenter;
#else
    (void)backend;
    (void)desc;
    SetLastError("D3D12 presenter: Windows only");
    return nullptr;
#endif
}

} // namespace ovrig::render
