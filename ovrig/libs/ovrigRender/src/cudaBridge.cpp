#include "presenter.h"

#include <algorithm>

namespace ovrig::render {

std::unique_ptr<CudaBridge>
CudaBridge::Open(std::string *error)
{
    CudaDriver *cuda = CudaDriver::Get(error);
    if (!cuda) {
        return nullptr;
    }
    auto bridge = std::make_unique<CudaBridge>();
    bridge->_cuda = cuda;
    CudaDriver::Current current(*cuda);
    const cu::Result created =
        current.ok()
            ? cuda->streamCreate(&bridge->_stream, cu::kStreamNonBlocking)
            : 1;
    if (created != 0) {
        *error = cuda->Error("cuStreamCreate", created);
        return nullptr;
    }
    return bridge;
}

CudaBridge::~CudaBridge()
{
    if (!_cuda) {
        return;
    }
    CudaDriver::Current current(*_cuda);
    if (_stream) {
        _cuda->streamSynchronize(_stream);
    }
    ReleaseImage();
    if (_timeline) {
        _cuda->destroyExternalSemaphore(_timeline);
    }
    if (_stream) {
        _cuda->streamDestroy(_stream);
    }
}

bool
CudaBridge::ImportTimeline(const cu::ExternalSemaphoreHandleDesc &desc,
                           std::string *error)
{
    CudaDriver::Current current(*_cuda);
    const cu::Result result = _cuda->importExternalSemaphore(&_timeline, &desc);
    if (result != 0) {
        *error = _cuda->Error("cuImportExternalSemaphore", result);
        return false;
    }
    return true;
}

bool
CudaBridge::ImportImage(const cu::ExternalMemoryHandleDesc &desc,
                        uint32_t width, uint32_t height, std::string *error)
{
    CudaDriver::Current current(*_cuda);
    ReleaseImage();
    cu::Result result = _cuda->importExternalMemory(&_memory, &desc);
    if (result != 0) {
        *error = _cuda->Error("cuImportExternalMemory", result);
        return false;
    }
    cu::ExternalMemoryMipmappedArrayDesc arrayDesc{};
    arrayDesc.arrayDesc.Width = width;
    arrayDesc.arrayDesc.Height = height;
    arrayDesc.arrayDesc.Format = cu::kFormatUnsignedInt8;
    arrayDesc.arrayDesc.NumChannels = 4;
    arrayDesc.numLevels = 1;
    result = _cuda->externalMemoryGetMappedMipmappedArray(&_mipmapped, _memory,
                                                          &arrayDesc);
    if (result == 0) {
        result = _cuda->mipmappedArrayGetLevel(&_image, _mipmapped, 0);
    }
    if (result != 0) {
        *error =
            _cuda->Error("cuExternalMemoryGetMappedMipmappedArray", result);
        ReleaseImage();
        return false;
    }
    _width = width;
    _height = height;
    return true;
}

void
CudaBridge::ReleaseImage()
{
    CudaDriver::Current current(*_cuda);
    if (_mipmapped) {
        _cuda->mipmappedArrayDestroy(_mipmapped);
    }
    if (_memory) {
        _cuda->destroyExternalMemory(_memory);
    }
    _mipmapped = nullptr;
    _memory = nullptr;
    _image = nullptr;
    _width = _height = 0;
}

bool
CudaBridge::Copy(const Backend::DeviceColor &color, uint64_t waitValue,
                 uint64_t signalValue, std::string *error)
{
    CudaDriver::Current current(*_cuda);
    if (!_image || !_timeline) {
        *error = "the presenter has no shared image";
        return false;
    }
    cu::Array3DDescriptor source{};
    cu::Result result = _cuda->array3DGetDescriptor(
        &source, static_cast<cu::Array>(color.array));
    if (result != 0) {
        *error = _cuda->Error("cuArray3DGetDescriptor", result);
        return false;
    }
    if (source.Format != cu::kFormatUnsignedInt8 || source.NumChannels != 4) {
        *error = "the frame's colour is not 8-bit RGBA";
        return false;
    }
    if (waitValue) {
        cu::ExternalSemaphoreWaitParams wait{};
        wait.params.fence.value = waitValue;
        result =
            _cuda->waitExternalSemaphoresAsync(&_timeline, &wait, 1, _stream);
        if (result != 0) {
            *error = _cuda->Error("cuWaitExternalSemaphoresAsync", result);
            return false;
        }
    }
    cu::Memcpy2D copy{};
    copy.srcMemoryType = cu::kMemoryTypeArray;
    copy.srcArray = static_cast<cu::Array>(color.array);
    copy.dstMemoryType = cu::kMemoryTypeArray;
    copy.dstArray = _image;
    copy.WidthInBytes = size_t(std::min<size_t>(color.width, _width)) * 4;
    copy.Height = std::min<size_t>(color.height, _height);
    result = _cuda->memcpy2DAsync(&copy, _stream);
    if (result != 0) {
        *error = _cuda->Error("cuMemcpy2DAsync", result);
        return false;
    }
    cu::ExternalSemaphoreSignalParams signal{};
    signal.params.fence.value = signalValue;
    result =
        _cuda->signalExternalSemaphoresAsync(&_timeline, &signal, 1, _stream);
    if (result != 0) {
        *error = _cuda->Error("cuSignalExternalSemaphoresAsync", result);
        return false;
    }
    return true;
}

bool
CudaBridge::Synchronize()
{
    CudaDriver::Current current(*_cuda);
    return current.ok() && _cuda->streamSynchronize(_stream) == 0;
}

} // namespace ovrig::render
