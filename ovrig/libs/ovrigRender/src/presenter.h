// ovrigRender's window presenters. Private to ovrigRender; the public surface
// is the ovrig_presenter_* part of ovrig/render.h.
#ifndef OVRIG_RENDER_PRESENTER_H
#define OVRIG_RENDER_PRESENTER_H

#include "backend.h"
#include "cudaDriver.h"

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace ovrig::render {

// The CUDA half of a presenter: a stream of its own, the window API's image
// and timeline (D3D12 fence or Vulkan timeline semaphore) imported into
// CUDA, and the copy from the backend's colour into that image.
class CudaBridge {
public:
    CudaBridge() = default;
    static std::unique_ptr<CudaBridge> Open(std::string *error);
    ~CudaBridge();
    CudaBridge(const CudaBridge &) = delete;
    CudaBridge &operator=(const CudaBridge &) = delete;

    CudaDriver &driver()
    {
        return *_cuda;
    }
    cu::Stream stream() const
    {
        return _stream;
    }

    bool ImportTimeline(const cu::ExternalSemaphoreHandleDesc &desc,
                        std::string *error);
    // Imports a 2D 8-bit RGBA image the window API allocated.
    bool ImportImage(const cu::ExternalMemoryHandleDesc &desc, uint32_t width,
                     uint32_t height, std::string *error);
    void ReleaseImage();
    // On the stream: waits for the timeline to reach `waitValue` (0: no
    // wait), copies `color` into the image's top-left, then signals
    // `signalValue`.
    bool Copy(const Backend::DeviceColor &color, uint64_t waitValue,
              uint64_t signalValue, std::string *error);
    bool Synchronize();

private:
    CudaDriver *_cuda = nullptr;
    cu::Stream _stream = nullptr;
    cu::ExternalSemaphore _timeline = nullptr;
    cu::ExternalMemory _memory = nullptr;
    cu::MipmappedArray _mipmapped = nullptr;
    cu::Array _image = nullptr;
    uint32_t _width = 0;
    uint32_t _height = 0;
};

class Presenter {
public:
    virtual ~Presenter() = default;
    virtual ovrig_present_api_t Api() const = 0;
    virtual ovrig_status_t Resize(uint32_t width, uint32_t height) = 0;
    virtual ovrig_status_t Present(const ovrig_present_params_t &params) = 0;

    // The front end's copy of the layer; a present uploads it when dirty.
    std::vector<uint8_t> layer;
    uint32_t layerWidth = 0;
    uint32_t layerHeight = 0;
    bool layerDirty = false;
    // The glass map under the layer, in window pixels; a present uploads it
    // when dirty.
    std::vector<uint8_t> glass;
    int32_t glassX = 0;
    int32_t glassY = 0;
    uint32_t glassWidth = 0;
    uint32_t glassHeight = 0;
    bool glassDirty = false;
    // What the last present with read_back showed.
    std::vector<uint8_t> readBack;
    uint32_t readBackWidth = 0;
    uint32_t readBackHeight = 0;
};

// Each returns null and sets the last error when it cannot run here. The
// presenter attaches itself to `backend` and detaches when destroyed.
std::unique_ptr<Presenter>
CreateD3D12Presenter(Backend &backend, const ovrig_present_desc_t &desc);
std::unique_ptr<Presenter>
CreateVulkanPresenter(Backend &backend, const ovrig_present_desc_t &desc);
// The Metal backend's presenter (presenterMetal.mm, macOS); elsewhere, and
// in a build without the Metal backend, it reports itself unavailable.
std::unique_ptr<Presenter>
CreateMetalPresenter(Backend &backend, const ovrig_present_desc_t &desc);

} // namespace ovrig::render

#endif // OVRIG_RENDER_PRESENTER_H
