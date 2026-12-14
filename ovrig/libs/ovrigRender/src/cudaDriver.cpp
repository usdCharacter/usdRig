#include "cudaDriver.h"

#if defined(_WIN32)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#else
#include <dlfcn.h>
#endif

#include <type_traits>

namespace ovrig::render {

static_assert(sizeof(void *) == 8, "the CUDA layouts below are 64-bit");
static_assert(sizeof(cu::Memcpy2D) == 128, "CUDA_MEMCPY2D_v2");
static_assert(sizeof(cu::Array3DDescriptor) == 40,
              "CUDA_ARRAY3D_DESCRIPTOR_v2");
static_assert(sizeof(cu::ExternalMemoryHandleDesc) == 104,
              "CUDA_EXTERNAL_MEMORY_HANDLE_DESC_v1");
static_assert(sizeof(cu::ExternalMemoryMipmappedArrayDesc) == 120,
              "CUDA_EXTERNAL_MEMORY_MIPMAPPED_ARRAY_DESC_v1");
static_assert(sizeof(cu::ExternalSemaphoreHandleDesc) == 96,
              "CUDA_EXTERNAL_SEMAPHORE_HANDLE_DESC_v1");
static_assert(sizeof(cu::ExternalSemaphoreSignalParams) == 144,
              "CUDA_EXTERNAL_SEMAPHORE_SIGNAL_PARAMS_v1");
static_assert(sizeof(cu::ExternalSemaphoreWaitParams) == 144,
              "CUDA_EXTERNAL_SEMAPHORE_WAIT_PARAMS_v1");

CudaDriver *
CudaDriver::Get(std::string *error)
{
    static CudaDriver driver;
    if (!driver._ok) {
        *error = driver._error;
        return nullptr;
    }
    return &driver;
}

CudaDriver::CudaDriver()
{
#if defined(_WIN32)
    HMODULE lib =
        LoadLibraryExA("nvcuda.dll", nullptr, LOAD_LIBRARY_SEARCH_SYSTEM32);
    auto sym = [lib](const char *name) {
        return lib ? reinterpret_cast<void *>(GetProcAddress(lib, name))
                   : nullptr;
    };
#else
    void *lib = dlopen("libcuda.so.1", RTLD_NOW | RTLD_LOCAL);
    auto sym = [lib](const char *name) {
        return lib ? dlsym(lib, name) : nullptr;
    };
#endif
    if (!lib) {
        _error = "the CUDA driver library is not installed";
        return;
    }
    bool missing = false;
    auto load = [&](auto *slot, const char *name) {
        *slot =
            reinterpret_cast<std::remove_pointer_t<decltype(slot)>>(sym(name));
        missing = missing || !*slot;
    };
    load(&_init, "cuInit");
    load(&_deviceGet, "cuDeviceGet");
    load(&_retain, "cuDevicePrimaryCtxRetain");
    load(&_push, "cuCtxPushCurrent_v2");
    load(&_pop, "cuCtxPopCurrent_v2");
    load(&_memAlloc, "cuMemAlloc_v2");
    load(&_memFree, "cuMemFree_v2");
    load(&_memcpyHtoD, "cuMemcpyHtoD_v2");
    load(&streamCreate, "cuStreamCreate");
    load(&streamDestroy, "cuStreamDestroy_v2");
    load(&streamSynchronize, "cuStreamSynchronize");
    load(&memcpy2DAsync, "cuMemcpy2DAsync_v2");
    load(&importExternalMemory, "cuImportExternalMemory");
    load(&externalMemoryGetMappedMipmappedArray,
         "cuExternalMemoryGetMappedMipmappedArray");
    load(&mipmappedArrayGetLevel, "cuMipmappedArrayGetLevel");
    load(&mipmappedArrayDestroy, "cuMipmappedArrayDestroy");
    load(&array3DGetDescriptor, "cuArray3DGetDescriptor_v2");
    load(&destroyExternalMemory, "cuDestroyExternalMemory");
    load(&importExternalSemaphore, "cuImportExternalSemaphore");
    load(&signalExternalSemaphoresAsync, "cuSignalExternalSemaphoresAsync");
    load(&waitExternalSemaphoresAsync, "cuWaitExternalSemaphoresAsync");
    load(&destroyExternalSemaphore, "cuDestroyExternalSemaphore");
    load(&deviceGetUuid, "cuDeviceGetUuid_v2");
    load(&getErrorString, "cuGetErrorString");
#if defined(_WIN32)
    load(&deviceGetLuid, "cuDeviceGetLuid");
#endif
    if (missing) {
        _error = "the CUDA driver lacks a needed entry point; update the "
                 "NVIDIA driver";
        return;
    }
    if (_init(0) != 0 || _deviceGet(&_device, 0) != 0 ||
        _retain(&_context, _device) != 0) {
        _error = "could not open CUDA device 0";
        return;
    }
    _ok = true;
}

CudaDriver::Current::Current(CudaDriver &driver) : _driver(driver)
{
    _ok = _driver._push(_driver._context) == 0;
}

CudaDriver::Current::~Current()
{
    if (_ok) {
        cu::Context popped = nullptr;
        _driver._pop(&popped);
    }
}

bool
CudaDriver::Alloc(size_t bytes, cu::DevicePtr *out)
{
    Current current(*this);
    return current.ok() && _memAlloc(out, bytes) == 0;
}

bool
CudaDriver::Free(cu::DevicePtr ptr)
{
    Current current(*this);
    return current.ok() && _memFree(ptr) == 0;
}

bool
CudaDriver::CopyIn(cu::DevicePtr dst, const void *src, size_t bytes)
{
    Current current(*this);
    return current.ok() && _memcpyHtoD(dst, src, bytes) == 0;
}

std::string
CudaDriver::Error(const char *call, cu::Result result) const
{
    const char *text = nullptr;
    if (getErrorString) {
        getErrorString(result, &text);
    }
    return std::string(call) +
           " failed: " + (text ? text : "CUDA error " + std::to_string(result));
}

} // namespace ovrig::render
