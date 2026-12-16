// The CUDA driver API, loaded at run time from nvcuda.dll or libcuda.so.1 so
// ovrigRender needs no CUDA toolkit. Private to ovrigRender.
//
// The types below restate the driver's public ABI (cuda.h, the _v1/_v2
// layouts these entry points take) for 64-bit targets; the static_asserts in
// cudaDriver.cpp pin their sizes.
#ifndef OVRIG_RENDER_CUDA_DRIVER_H
#define OVRIG_RENDER_CUDA_DRIVER_H

#include <cstddef>
#include <string>

namespace ovrig::render {

namespace cu {
using Result = int; // CUresult; 0 is CUDA_SUCCESS
using Device = int;
using Context = void *;
using Stream = void *;
using Array = void *;
using MipmappedArray = void *;
using ExternalMemory = void *;
using ExternalSemaphore = void *;
using DevicePtr = unsigned long long;

constexpr unsigned kStreamNonBlocking = 0x1;
constexpr int kMemoryTypeDevice = 0x02;
constexpr int kMemoryTypeArray = 0x03;
constexpr int kFormatUnsignedInt8 = 0x01;
constexpr int kExternalMemoryOpaqueFd = 1;
constexpr int kExternalMemoryOpaqueWin32 = 2;
constexpr int kExternalMemoryD3D12Resource = 5;
constexpr unsigned kExternalMemoryDedicated = 0x1;
constexpr int kExternalSemaphoreD3D12Fence = 4;
constexpr int kExternalSemaphoreTimelineFd = 9;
constexpr int kExternalSemaphoreTimelineWin32 = 10;

struct Memcpy2D {
    size_t srcXInBytes;
    size_t srcY;
    int srcMemoryType;
    const void *srcHost;
    DevicePtr srcDevice;
    Array srcArray;
    size_t srcPitch;
    size_t dstXInBytes;
    size_t dstY;
    int dstMemoryType;
    void *dstHost;
    DevicePtr dstDevice;
    Array dstArray;
    size_t dstPitch;
    size_t WidthInBytes;
    size_t Height;
};

struct Array3DDescriptor {
    size_t Width;
    size_t Height;
    size_t Depth;
    int Format;
    unsigned NumChannels;
    unsigned Flags;
};

struct ExternalMemoryHandleDesc {
    int type;
    union {
        int fd;
        struct {
            void *handle;
            const void *name;
        } win32;
        const void *nvSciBufObject;
    } handle;
    unsigned long long size;
    unsigned flags;
    unsigned reserved[16];
};

struct ExternalMemoryMipmappedArrayDesc {
    unsigned long long offset;
    Array3DDescriptor arrayDesc;
    unsigned numLevels;
    unsigned reserved[16];
};

struct ExternalSemaphoreHandleDesc {
    int type;
    union {
        int fd;
        struct {
            void *handle;
            const void *name;
        } win32;
        const void *nvSciSyncObj;
    } handle;
    unsigned flags;
    unsigned reserved[16];
};

struct ExternalSemaphoreSignalParams {
    struct {
        struct {
            unsigned long long value;
        } fence;
        union {
            void *fence;
            unsigned long long reserved;
        } nvSciSync;
        struct {
            unsigned long long key;
        } keyedMutex;
        unsigned reserved[12];
    } params;
    unsigned flags;
    unsigned reserved[16];
};

struct ExternalSemaphoreWaitParams {
    struct {
        struct {
            unsigned long long value;
        } fence;
        union {
            void *fence;
            unsigned long long reserved;
        } nvSciSync;
        struct {
            unsigned long long key;
            unsigned timeoutMs;
        } keyedMutex;
        unsigned reserved[10];
    } params;
    unsigned flags;
    unsigned reserved[16];
};
} // namespace cu

// Device 0's primary context, which is the context ovrtx renders in. Calls
// through the entry points below need it current: hold a Current.
class CudaDriver {
public:
    // The process's driver, or null with `error` set when it cannot load.
    static CudaDriver *Get(std::string *error);

    class Current {
    public:
        explicit Current(CudaDriver &driver);
        ~Current();
        Current(const Current &) = delete;
        Current &operator=(const Current &) = delete;
        bool ok() const
        {
            return _ok;
        }

    private:
        CudaDriver &_driver;
        bool _ok = false;
    };

    // Each runs one call with the context current.
    bool Alloc(size_t bytes, cu::DevicePtr *out);
    bool Free(cu::DevicePtr ptr);
    bool CopyIn(cu::DevicePtr dst, const void *src, size_t bytes);

    cu::Device device() const
    {
        return _device;
    }

    cu::Result (*streamCreate)(cu::Stream *, unsigned) = nullptr;
    cu::Result (*streamDestroy)(cu::Stream) = nullptr;
    cu::Result (*streamSynchronize)(cu::Stream) = nullptr;
    cu::Result (*memcpy2DAsync)(const cu::Memcpy2D *, cu::Stream) = nullptr;
    cu::Result (*importExternalMemory)(
        cu::ExternalMemory *, const cu::ExternalMemoryHandleDesc *) = nullptr;
    cu::Result (*externalMemoryGetMappedMipmappedArray)(
        cu::MipmappedArray *, cu::ExternalMemory,
        const cu::ExternalMemoryMipmappedArrayDesc *) = nullptr;
    cu::Result (*mipmappedArrayGetLevel)(cu::Array *, cu::MipmappedArray,
                                         unsigned) = nullptr;
    cu::Result (*mipmappedArrayDestroy)(cu::MipmappedArray) = nullptr;
    cu::Result (*array3DGetDescriptor)(cu::Array3DDescriptor *,
                                       cu::Array) = nullptr;
    cu::Result (*destroyExternalMemory)(cu::ExternalMemory) = nullptr;
    cu::Result (*importExternalSemaphore)(
        cu::ExternalSemaphore *,
        const cu::ExternalSemaphoreHandleDesc *) = nullptr;
    cu::Result (*signalExternalSemaphoresAsync)(
        const cu::ExternalSemaphore *,
        const cu::ExternalSemaphoreSignalParams *, unsigned,
        cu::Stream) = nullptr;
    cu::Result (*waitExternalSemaphoresAsync)(
        const cu::ExternalSemaphore *, const cu::ExternalSemaphoreWaitParams *,
        unsigned, cu::Stream) = nullptr;
    cu::Result (*destroyExternalSemaphore)(cu::ExternalSemaphore) = nullptr;
    // 8 bytes; only filled on Windows.
    cu::Result (*deviceGetLuid)(char *, unsigned *, cu::Device) = nullptr;
    // 16 bytes.
    cu::Result (*deviceGetUuid)(char *, cu::Device) = nullptr;
    cu::Result (*getErrorString)(cu::Result, const char **) = nullptr;

    // "cuName failed: <driver text>" for a failed call.
    std::string Error(const char *call, cu::Result result) const;

private:
    CudaDriver();

    bool _ok = false;
    std::string _error;
    cu::Device _device = 0;
    cu::Context _context = nullptr;
    cu::Result (*_init)(unsigned) = nullptr;
    cu::Result (*_deviceGet)(cu::Device *, int) = nullptr;
    cu::Result (*_retain)(cu::Context *, cu::Device) = nullptr;
    cu::Result (*_push)(cu::Context) = nullptr;
    cu::Result (*_pop)(cu::Context *) = nullptr;
    cu::Result (*_memAlloc)(cu::DevicePtr *, size_t) = nullptr;
    cu::Result (*_memFree)(cu::DevicePtr) = nullptr;
    cu::Result (*_memcpyHtoD)(cu::DevicePtr, const void *, size_t) = nullptr;
};

} // namespace ovrig::render

#endif // OVRIG_RENDER_CUDA_DRIVER_H
