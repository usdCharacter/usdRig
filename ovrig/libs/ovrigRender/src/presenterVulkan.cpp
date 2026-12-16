// The Vulkan presenter (Linux; also builds and runs on Windows). The scene
// image is a dedicated, exportable allocation that CUDA imports as an array,
// and a timeline semaphore CUDA signals after its copy is waited on by the
// draw. The loader is opened at run time, so only the Vulkan headers and
// glslc are needed to build it (OVRIG_WITH_VULKAN_PRESENTER).
#include "presenter.h"

#if defined(OVRIG_HAVE_VULKAN_PRESENTER)
#define VK_NO_PROTOTYPES
#include <vulkan/vulkan_core.h>

#if defined(_WIN32)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>

#include <vulkan/vulkan_win32.h>
#else
#include <dlfcn.h>
// The window-system types the surface extensions name, declared here so the
// build needs no X11, XCB or Wayland headers.
typedef struct _XDisplay Display;
typedef unsigned long Window;
typedef unsigned long VisualID;
typedef struct xcb_connection_t xcb_connection_t;
typedef uint32_t xcb_window_t;
typedef uint32_t xcb_visualid_t;
struct wl_display;
struct wl_surface;
#include <vulkan/vulkan_wayland.h>
#include <vulkan/vulkan_xcb.h>
#include <vulkan/vulkan_xlib.h>
#endif

#if !defined(_WIN32)
#include <unistd.h>
#endif

#include <algorithm>
#include <cstring>
#include <iterator>
#include <string>
#include <utility>
#include <vector>

namespace {
const uint32_t kVertexShader[] = {
#include "present.vert.spv.inc"
};
const uint32_t kFragmentShader[] = {
#include "present.frag.spv.inc"
};
} // namespace
#endif

namespace ovrig::render {

#if defined(OVRIG_HAVE_VULKAN_PRESENTER)
namespace {

#define OVRIG_VK_INSTANCE_FUNCTIONS(X)                                         \
    X(vkDestroyInstance)                                                       \
    X(vkEnumeratePhysicalDevices)                                              \
    X(vkGetPhysicalDeviceProperties2)                                          \
    X(vkGetPhysicalDeviceQueueFamilyProperties)                                \
    X(vkGetPhysicalDeviceMemoryProperties)                                     \
    X(vkCreateDevice)                                                          \
    X(vkGetDeviceProcAddr)                                                     \
    X(vkDestroySurfaceKHR)                                                     \
    X(vkGetPhysicalDeviceSurfaceSupportKHR)                                    \
    X(vkGetPhysicalDeviceSurfaceCapabilitiesKHR)                               \
    X(vkGetPhysicalDeviceSurfaceFormatsKHR)

#define OVRIG_VK_DEVICE_FUNCTIONS(X)                                           \
    X(vkDestroyDevice)                                                         \
    X(vkGetDeviceQueue)                                                        \
    X(vkDeviceWaitIdle)                                                        \
    X(vkCreateSwapchainKHR)                                                    \
    X(vkDestroySwapchainKHR)                                                   \
    X(vkGetSwapchainImagesKHR)                                                 \
    X(vkAcquireNextImageKHR)                                                   \
    X(vkQueuePresentKHR)                                                       \
    X(vkQueueSubmit)                                                           \
    X(vkCreateImageView)                                                       \
    X(vkDestroyImageView)                                                      \
    X(vkCreateImage)                                                           \
    X(vkDestroyImage)                                                          \
    X(vkGetImageMemoryRequirements)                                            \
    X(vkAllocateMemory)                                                        \
    X(vkFreeMemory)                                                            \
    X(vkBindImageMemory)                                                       \
    X(vkCreateBuffer)                                                          \
    X(vkDestroyBuffer)                                                         \
    X(vkGetBufferMemoryRequirements)                                           \
    X(vkBindBufferMemory)                                                      \
    X(vkMapMemory)                                                             \
    X(vkUnmapMemory)                                                           \
    X(vkCreateSampler)                                                         \
    X(vkDestroySampler)                                                        \
    X(vkCreateDescriptorSetLayout)                                             \
    X(vkDestroyDescriptorSetLayout)                                            \
    X(vkCreatePipelineLayout)                                                  \
    X(vkDestroyPipelineLayout)                                                 \
    X(vkCreateShaderModule)                                                    \
    X(vkDestroyShaderModule)                                                   \
    X(vkCreateGraphicsPipelines)                                               \
    X(vkDestroyPipeline)                                                       \
    X(vkCreateRenderPass)                                                      \
    X(vkDestroyRenderPass)                                                     \
    X(vkCreateFramebuffer)                                                     \
    X(vkDestroyFramebuffer)                                                    \
    X(vkCreateDescriptorPool)                                                  \
    X(vkDestroyDescriptorPool)                                                 \
    X(vkAllocateDescriptorSets)                                                \
    X(vkUpdateDescriptorSets)                                                  \
    X(vkCreateCommandPool)                                                     \
    X(vkDestroyCommandPool)                                                    \
    X(vkAllocateCommandBuffers)                                                \
    X(vkBeginCommandBuffer)                                                    \
    X(vkEndCommandBuffer)                                                      \
    X(vkResetCommandBuffer)                                                    \
    X(vkCmdPipelineBarrier)                                                    \
    X(vkCmdCopyBufferToImage)                                                  \
    X(vkCmdCopyImageToBuffer)                                                  \
    X(vkCmdBeginRenderPass)                                                    \
    X(vkCmdEndRenderPass)                                                      \
    X(vkCmdBindPipeline)                                                       \
    X(vkCmdBindDescriptorSets)                                                 \
    X(vkCmdPushConstants)                                                      \
    X(vkCmdSetViewport)                                                        \
    X(vkCmdSetScissor)                                                         \
    X(vkCmdDraw)                                                               \
    X(vkCreateSemaphore)                                                       \
    X(vkDestroySemaphore)                                                      \
    X(vkCreateFence)                                                           \
    X(vkDestroyFence)                                                          \
    X(vkWaitForFences)                                                         \
    X(vkResetFences)

constexpr VkFormat kImageFormat = VK_FORMAT_R8G8B8A8_UNORM;

// Laid out as present.frag's Params.
struct PushConstants {
    int32_t sceneOrigin[2];
    int32_t sceneSize[2];
    int32_t layerSize[2];
    int32_t glassOrigin[2];
    int32_t glassSize[2];
    float dim;
};

struct Image {
    VkImage image = VK_NULL_HANDLE;
    VkDeviceMemory memory = VK_NULL_HANDLE;
    VkImageView view = VK_NULL_HANDLE;
    VkDeviceSize size = 0;
    uint32_t width = 0;
    uint32_t height = 0;
};

struct Buffer {
    VkBuffer buffer = VK_NULL_HANDLE;
    VkDeviceMemory memory = VK_NULL_HANDLE;
    VkDeviceSize size = 0;
};

class VulkanPresenter final : public Presenter {
public:
    explicit VulkanPresenter(Backend &backend) : _backend(backend)
    {
    }

    ~VulkanPresenter() override
    {
        if (_device) {
            vkDeviceWaitIdle(_device);
        }
        if (_attached) {
            _backend.AttachDeviceColor(nullptr, true);
        }
        _bridge.reset();
        if (_device) {
            DestroySwapchain();
            if (_swapchain) {
                vkDestroySwapchainKHR(_device, _swapchain, nullptr);
            }
            DestroyImage(&_scene);
            DestroyImage(&_layer);
            DestroyBuffer(&_upload);
            DestroyImage(&_glass);
            DestroyBuffer(&_glassUpload);
            DestroyBuffer(&_readBack);
            for (VkSemaphore semaphore : {_acquired, _timeline}) {
                if (semaphore) {
                    vkDestroySemaphore(_device, semaphore, nullptr);
                }
            }
            if (_fence) {
                vkDestroyFence(_device, _fence, nullptr);
            }
            if (_pool) {
                vkDestroyCommandPool(_device, _pool, nullptr);
            }
            if (_descriptorPool) {
                vkDestroyDescriptorPool(_device, _descriptorPool, nullptr);
            }
            if (_pipeline) {
                vkDestroyPipeline(_device, _pipeline, nullptr);
            }
            if (_pipelineLayout) {
                vkDestroyPipelineLayout(_device, _pipelineLayout, nullptr);
            }
            if (_setLayout) {
                vkDestroyDescriptorSetLayout(_device, _setLayout, nullptr);
            }
            if (_renderPass) {
                vkDestroyRenderPass(_device, _renderPass, nullptr);
            }
            if (_sampler) {
                vkDestroySampler(_device, _sampler, nullptr);
            }
            vkDestroyDevice(_device, nullptr);
        }
        if (_instance) {
            if (_surface) {
                vkDestroySurfaceKHR(_instance, _surface, nullptr);
            }
            vkDestroyInstance(_instance, nullptr);
        }
#if defined(_WIN32)
        if (_library) {
            FreeLibrary(static_cast<HMODULE>(_library));
        }
#else
        if (_library) {
            dlclose(_library);
        }
#endif
    }

    ovrig_status_t Open(const ovrig_present_desc_t &desc)
    {
        _vsync = desc.vsync;
        std::string error;
        _bridge = CudaBridge::Open(&error);
        if (!_bridge) {
            return Fail(error);
        }
        ovrig_status_t status = OpenInstance(desc.window);
        if (status == OVRIG_OK) {
            status = OpenDevice();
        }
        if (status == OVRIG_OK) {
            status = OpenPipeline();
        }
        if (status == OVRIG_OK) {
            status = OpenSync();
        }
        if (status == OVRIG_OK) {
            status = MakeSwapchain(desc.width, desc.height);
        }
        if (status == OVRIG_OK) {
            // Both images start as 1x1 placeholders so every descriptor is
            // valid; the push constants keep reads inside the real sizes.
            status = MakeScene(1, 1, false);
        }
        if (status == OVRIG_OK) {
            status = MakeLayer(1, 1);
        }
        if (status == OVRIG_OK) {
            status = MakeGlass(1, 1);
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
        return OVRIG_PRESENT_VULKAN;
    }

    ovrig_status_t Resize(uint32_t width, uint32_t height) override
    {
        if (width == _width && height == _height) {
            return OVRIG_OK;
        }
        vkDeviceWaitIdle(_device);
        return MakeSwapchain(width, height);
    }

    ovrig_status_t Present(const ovrig_present_params_t &params) override
    {
        vkWaitForFences(_device, 1, &_fence, VK_TRUE, UINT64_MAX);
        uint64_t copied = 0;
        ovrig_status_t status = TakeColor(&copied);
        if (status != OVRIG_OK) {
            return status;
        }
        if (layerDirty && layerWidth && layerHeight &&
            (layerWidth != _layer.width || layerHeight != _layer.height)) {
            status = MakeLayer(layerWidth, layerHeight);
            if (status != OVRIG_OK) {
                return status;
            }
        }
        if (glassDirty && glassWidth && glassHeight &&
            (glassWidth != _glass.width || glassHeight != _glass.height)) {
            status = MakeGlass(glassWidth, glassHeight);
            if (status != OVRIG_OK) {
                return status;
            }
        }
        uint32_t index = 0;
        VkResult result = vkAcquireNextImageKHR(
            _device, _swapchain, UINT64_MAX, _acquired, VK_NULL_HANDLE, &index);
        if (result == VK_ERROR_OUT_OF_DATE_KHR) {
            vkDeviceWaitIdle(_device);
            status = MakeSwapchain(_width, _height);
            if (status != OVRIG_OK) {
                return status;
            }
            result = vkAcquireNextImageKHR(_device, _swapchain, UINT64_MAX,
                                           _acquired, VK_NULL_HANDLE, &index);
        }
        if (result != VK_SUCCESS && result != VK_SUBOPTIMAL_KHR) {
            return Fail("could not acquire a swapchain image");
        }
        vkResetFences(_device, 1, &_fence);
        vkResetCommandBuffer(_commands, 0);
        VkCommandBufferBeginInfo begin{
            VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO};
        begin.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
        vkBeginCommandBuffer(_commands, &begin);
        status = UploadLayer();
        UploadGlass();
        const bool readBack = params.read_back && EnsureReadBack();
        Record(index, params, readBack);
        vkEndCommandBuffer(_commands);

        // The draw waits for the swapchain image and, with a new frame, for
        // CUDA's copy into the scene image.
        VkSemaphore waits[2] = {_acquired, _timeline};
        const uint64_t waitValues[2] = {0, copied};
        const VkPipelineStageFlags stages[2] = {
            VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT,
            VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT};
        VkTimelineSemaphoreSubmitInfo timeline{
            VK_STRUCTURE_TYPE_TIMELINE_SEMAPHORE_SUBMIT_INFO};
        timeline.waitSemaphoreValueCount = copied ? 2 : 1;
        timeline.pWaitSemaphoreValues = waitValues;
        VkSubmitInfo submit{VK_STRUCTURE_TYPE_SUBMIT_INFO};
        submit.pNext = &timeline;
        submit.waitSemaphoreCount = copied ? 2 : 1;
        submit.pWaitSemaphores = waits;
        submit.pWaitDstStageMask = stages;
        submit.commandBufferCount = 1;
        submit.pCommandBuffers = &_commands;
        submit.signalSemaphoreCount = 1;
        submit.pSignalSemaphores = &_rendered[index];
        if (vkQueueSubmit(_queue, 1, &submit, _fence) != VK_SUCCESS) {
            return Fail("vkQueueSubmit failed");
        }
        VkPresentInfoKHR present{VK_STRUCTURE_TYPE_PRESENT_INFO_KHR};
        present.waitSemaphoreCount = 1;
        present.pWaitSemaphores = &_rendered[index];
        present.swapchainCount = 1;
        present.pSwapchains = &_swapchain;
        present.pImageIndices = &index;
        result = vkQueuePresentKHR(_queue, &present);
        if (result != VK_SUCCESS && result != VK_SUBOPTIMAL_KHR &&
            result != VK_ERROR_OUT_OF_DATE_KHR) {
            return Fail("vkQueuePresentKHR failed");
        }
        if (readBack) {
            vkWaitForFences(_device, 1, &_fence, VK_TRUE, UINT64_MAX);
            CopyReadBack();
        }
        return status;
    }

private:
    ovrig_status_t Fail(const std::string &message)
    {
        SetLastError("Vulkan presenter: " + message);
        return OVRIG_ERROR;
    }

    // ---- Loader, instance, surface ----------------------------------------

    ovrig_status_t OpenInstance(const ovrig_native_window_t &window)
    {
#if defined(_WIN32)
        HMODULE library = LoadLibraryExA("vulkan-1.dll", nullptr,
                                         LOAD_LIBRARY_SEARCH_SYSTEM32);
        _library = library;
        auto getInstanceProcAddr =
            library ? reinterpret_cast<PFN_vkGetInstanceProcAddr>(
                          GetProcAddress(library, "vkGetInstanceProcAddr"))
                    : nullptr;
#else
        _library = dlopen("libvulkan.so.1", RTLD_NOW | RTLD_LOCAL);
        auto getInstanceProcAddr =
            _library ? reinterpret_cast<PFN_vkGetInstanceProcAddr>(
                           dlsym(_library, "vkGetInstanceProcAddr"))
                     : nullptr;
#endif
        if (!getInstanceProcAddr) {
            return Fail("the Vulkan loader is not installed");
        }
        auto createInstance = reinterpret_cast<PFN_vkCreateInstance>(
            getInstanceProcAddr(nullptr, "vkCreateInstance"));
        const char *surfaceExtension = nullptr;
        switch (window.kind) {
#if defined(_WIN32)
        case OVRIG_WINDOW_WIN32:
            surfaceExtension = VK_KHR_WIN32_SURFACE_EXTENSION_NAME;
            break;
#else
        case OVRIG_WINDOW_XLIB:
            surfaceExtension = VK_KHR_XLIB_SURFACE_EXTENSION_NAME;
            break;
        case OVRIG_WINDOW_XCB:
            surfaceExtension = VK_KHR_XCB_SURFACE_EXTENSION_NAME;
            break;
        case OVRIG_WINDOW_WAYLAND:
            surfaceExtension = VK_KHR_WAYLAND_SURFACE_EXTENSION_NAME;
            break;
#endif
        default:
            return Fail("this window system is not supported here");
        }
        VkApplicationInfo app{VK_STRUCTURE_TYPE_APPLICATION_INFO};
        app.pApplicationName = "ovRig";
        app.apiVersion = VK_API_VERSION_1_2;
        const char *extensions[] = {VK_KHR_SURFACE_EXTENSION_NAME,
                                    surfaceExtension};
        VkInstanceCreateInfo info{VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO};
        info.pApplicationInfo = &app;
        info.enabledExtensionCount = 2;
        info.ppEnabledExtensionNames = extensions;
        if (!createInstance ||
            createInstance(&info, nullptr, &_instance) != VK_SUCCESS) {
            return Fail("could not create a Vulkan 1.2 instance with " +
                        std::string(surfaceExtension));
        }
        bool missing = false;
#define OVRIG_VK_LOAD(name)                                                    \
    name =                                                                     \
        reinterpret_cast<PFN_##name>(getInstanceProcAddr(_instance, #name));   \
    missing = missing || !name;
        OVRIG_VK_INSTANCE_FUNCTIONS(OVRIG_VK_LOAD)
#undef OVRIG_VK_LOAD
        if (missing) {
            return Fail("the Vulkan loader lacks an instance entry point");
        }
        VkResult surfaced = VK_ERROR_INITIALIZATION_FAILED;
#if defined(_WIN32)
        auto createWin32 = reinterpret_cast<PFN_vkCreateWin32SurfaceKHR>(
            getInstanceProcAddr(_instance, "vkCreateWin32SurfaceKHR"));
        VkWin32SurfaceCreateInfoKHR surface{
            VK_STRUCTURE_TYPE_WIN32_SURFACE_CREATE_INFO_KHR};
        surface.hinstance = window.display
                                ? static_cast<HINSTANCE>(window.display)
                                : GetModuleHandleA(nullptr);
        surface.hwnd =
            reinterpret_cast<HWND>(static_cast<uintptr_t>(window.window));
        if (createWin32) {
            surfaced = createWin32(_instance, &surface, nullptr, &_surface);
        }
#else
        if (window.kind == OVRIG_WINDOW_XLIB) {
            auto create = reinterpret_cast<PFN_vkCreateXlibSurfaceKHR>(
                getInstanceProcAddr(_instance, "vkCreateXlibSurfaceKHR"));
            VkXlibSurfaceCreateInfoKHR surface{
                VK_STRUCTURE_TYPE_XLIB_SURFACE_CREATE_INFO_KHR};
            surface.dpy = static_cast<Display *>(window.display);
            surface.window = static_cast<Window>(window.window);
            if (create) {
                surfaced = create(_instance, &surface, nullptr, &_surface);
            }
        } else if (window.kind == OVRIG_WINDOW_XCB) {
            auto create = reinterpret_cast<PFN_vkCreateXcbSurfaceKHR>(
                getInstanceProcAddr(_instance, "vkCreateXcbSurfaceKHR"));
            VkXcbSurfaceCreateInfoKHR surface{
                VK_STRUCTURE_TYPE_XCB_SURFACE_CREATE_INFO_KHR};
            surface.connection =
                static_cast<xcb_connection_t *>(window.display);
            surface.window = static_cast<xcb_window_t>(window.window);
            if (create) {
                surfaced = create(_instance, &surface, nullptr, &_surface);
            }
        } else {
            auto create = reinterpret_cast<PFN_vkCreateWaylandSurfaceKHR>(
                getInstanceProcAddr(_instance, "vkCreateWaylandSurfaceKHR"));
            VkWaylandSurfaceCreateInfoKHR surface{
                VK_STRUCTURE_TYPE_WAYLAND_SURFACE_CREATE_INFO_KHR};
            surface.display = static_cast<wl_display *>(window.display);
            surface.surface = reinterpret_cast<wl_surface *>(
                static_cast<uintptr_t>(window.window));
            if (create) {
                surfaced = create(_instance, &surface, nullptr, &_surface);
            }
        }
#endif
        if (surfaced != VK_SUCCESS) {
            return Fail("could not create a surface on the window");
        }
        return OVRIG_OK;
    }

    // ---- Device -------------------------------------------------------------

    ovrig_status_t OpenDevice()
    {
        // The physical device CUDA device 0 (ovrtx's) is.
        char uuid[VK_UUID_SIZE] = {};
        {
            CudaDriver::Current current(_bridge->driver());
            if (_bridge->driver().deviceGetUuid(
                    uuid, _bridge->driver().device()) != 0) {
                return Fail("CUDA device 0 has no UUID");
            }
        }
        uint32_t count = 0;
        vkEnumeratePhysicalDevices(_instance, &count, nullptr);
        std::vector<VkPhysicalDevice> devices(count);
        vkEnumeratePhysicalDevices(_instance, &count, devices.data());
        for (VkPhysicalDevice device : devices) {
            VkPhysicalDeviceIDProperties id{
                VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_ID_PROPERTIES};
            VkPhysicalDeviceProperties2 properties{
                VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_PROPERTIES_2};
            properties.pNext = &id;
            vkGetPhysicalDeviceProperties2(device, &properties);
            if (std::memcmp(id.deviceUUID, uuid, VK_UUID_SIZE) == 0) {
                _physical = device;
                break;
            }
        }
        if (!_physical) {
            return Fail("no Vulkan device matches CUDA device 0");
        }
        uint32_t families = 0;
        vkGetPhysicalDeviceQueueFamilyProperties(_physical, &families, nullptr);
        std::vector<VkQueueFamilyProperties> family(families);
        vkGetPhysicalDeviceQueueFamilyProperties(_physical, &families,
                                                 family.data());
        _family = UINT32_MAX;
        for (uint32_t i = 0; i < families; ++i) {
            VkBool32 presents = VK_FALSE;
            vkGetPhysicalDeviceSurfaceSupportKHR(_physical, i, _surface,
                                                 &presents);
            if ((family[i].queueFlags & VK_QUEUE_GRAPHICS_BIT) && presents) {
                _family = i;
                break;
            }
        }
        if (_family == UINT32_MAX) {
            return Fail("no queue both draws and presents to the window");
        }
        const float priority = 1.0f;
        VkDeviceQueueCreateInfo queue{
            VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO};
        queue.queueFamilyIndex = _family;
        queue.queueCount = 1;
        queue.pQueuePriorities = &priority;
        const char *extensions[] = {
            VK_KHR_SWAPCHAIN_EXTENSION_NAME,
#if defined(_WIN32)
            VK_KHR_EXTERNAL_MEMORY_WIN32_EXTENSION_NAME,
            VK_KHR_EXTERNAL_SEMAPHORE_WIN32_EXTENSION_NAME,
#else
            VK_KHR_EXTERNAL_MEMORY_FD_EXTENSION_NAME,
            VK_KHR_EXTERNAL_SEMAPHORE_FD_EXTENSION_NAME,
#endif
        };
        VkPhysicalDeviceVulkan12Features features12{
            VK_STRUCTURE_TYPE_PHYSICAL_DEVICE_VULKAN_1_2_FEATURES};
        features12.timelineSemaphore = VK_TRUE;
        VkDeviceCreateInfo info{VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO};
        info.pNext = &features12;
        info.queueCreateInfoCount = 1;
        info.pQueueCreateInfos = &queue;
        info.enabledExtensionCount = uint32_t(std::size(extensions));
        info.ppEnabledExtensionNames = extensions;
        if (vkCreateDevice(_physical, &info, nullptr, &_device) != VK_SUCCESS) {
            return Fail("could not create a device with external memory, "
                        "external semaphores and timeline semaphores");
        }
        bool missing = false;
#define OVRIG_VK_LOAD(name)                                                    \
    name = reinterpret_cast<PFN_##name>(vkGetDeviceProcAddr(_device, #name));  \
    missing = missing || !name;
        OVRIG_VK_DEVICE_FUNCTIONS(OVRIG_VK_LOAD)
#if defined(_WIN32)
        OVRIG_VK_LOAD(vkGetMemoryWin32HandleKHR)
        OVRIG_VK_LOAD(vkGetSemaphoreWin32HandleKHR)
#else
        OVRIG_VK_LOAD(vkGetMemoryFdKHR)
        OVRIG_VK_LOAD(vkGetSemaphoreFdKHR)
#endif
#undef OVRIG_VK_LOAD
        if (missing) {
            return Fail("the device lacks an entry point");
        }
        vkGetDeviceQueue(_device, _family, 0, &_queue);
        vkGetPhysicalDeviceMemoryProperties(_physical, &_memoryProperties);
        return OVRIG_OK;
    }

    uint32_t MemoryType(uint32_t bits, VkMemoryPropertyFlags flags) const
    {
        for (uint32_t i = 0; i < _memoryProperties.memoryTypeCount; ++i) {
            if ((bits & (1u << i)) &&
                (_memoryProperties.memoryTypes[i].propertyFlags & flags) ==
                    flags) {
                return i;
            }
        }
        return UINT32_MAX;
    }

    // ---- Pipeline -----------------------------------------------------------

    ovrig_status_t OpenPipeline()
    {
        VkSamplerCreateInfo sampler{VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO};
        // Linear for the glass's reads of the scene; texelFetch, which
        // reads everything else, ignores the filter.
        sampler.magFilter = sampler.minFilter = VK_FILTER_LINEAR;
        sampler.addressModeU = sampler.addressModeV = sampler.addressModeW =
            VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
        VkDescriptorSetLayoutBinding bindings[3] = {};
        for (uint32_t i = 0; i < 3; ++i) {
            bindings[i].binding = i;
            bindings[i].descriptorType =
                VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
            bindings[i].descriptorCount = 1;
            bindings[i].stageFlags = VK_SHADER_STAGE_FRAGMENT_BIT;
        }
        VkDescriptorSetLayoutCreateInfo setLayout{
            VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO};
        setLayout.bindingCount = 3;
        setLayout.pBindings = bindings;
        VkPushConstantRange push{VK_SHADER_STAGE_FRAGMENT_BIT, 0,
                                 sizeof(PushConstants)};
        if (vkCreateSampler(_device, &sampler, nullptr, &_sampler) !=
                VK_SUCCESS ||
            vkCreateDescriptorSetLayout(_device, &setLayout, nullptr,
                                        &_setLayout) != VK_SUCCESS) {
            return Fail("could not create the sampler or set layout");
        }
        VkPipelineLayoutCreateInfo layout{
            VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO};
        layout.setLayoutCount = 1;
        layout.pSetLayouts = &_setLayout;
        layout.pushConstantRangeCount = 1;
        layout.pPushConstantRanges = &push;
        if (vkCreatePipelineLayout(_device, &layout, nullptr,
                                   &_pipelineLayout) != VK_SUCCESS) {
            return Fail("could not create the pipeline layout");
        }
        VkDescriptorPoolSize poolSize{VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER,
                                      3};
        VkDescriptorPoolCreateInfo pool{
            VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO};
        pool.maxSets = 1;
        pool.poolSizeCount = 1;
        pool.pPoolSizes = &poolSize;
        VkDescriptorSetAllocateInfo set{
            VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO};
        set.descriptorSetCount = 1;
        set.pSetLayouts = &_setLayout;
        if (vkCreateDescriptorPool(_device, &pool, nullptr, &_descriptorPool) !=
            VK_SUCCESS) {
            return Fail("could not create the descriptor pool");
        }
        set.descriptorPool = _descriptorPool;
        if (vkAllocateDescriptorSets(_device, &set, &_set) != VK_SUCCESS) {
            return Fail("could not allocate the descriptor set");
        }
        return OVRIG_OK;
    }

    // The render pass and pipeline depend on the swapchain's format.
    ovrig_status_t MakePipeline(VkFormat format)
    {
        if (_pipeline && format == _swapFormat) {
            return OVRIG_OK;
        }
        if (_pipeline) {
            vkDestroyPipeline(_device, _pipeline, nullptr);
            vkDestroyRenderPass(_device, _renderPass, nullptr);
            _pipeline = VK_NULL_HANDLE;
            _renderPass = VK_NULL_HANDLE;
        }
        VkAttachmentDescription attachment{};
        attachment.format = format;
        attachment.samples = VK_SAMPLE_COUNT_1_BIT;
        attachment.loadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
        attachment.storeOp = VK_ATTACHMENT_STORE_OP_STORE;
        attachment.stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
        attachment.stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
        attachment.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
        attachment.finalLayout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
        VkAttachmentReference reference{
            0, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL};
        VkSubpassDescription subpass{};
        subpass.pipelineBindPoint = VK_PIPELINE_BIND_POINT_GRAPHICS;
        subpass.colorAttachmentCount = 1;
        subpass.pColorAttachments = &reference;
        VkSubpassDependency dependency{};
        dependency.srcSubpass = VK_SUBPASS_EXTERNAL;
        dependency.srcStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
        dependency.dstStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
        dependency.dstAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT;
        VkRenderPassCreateInfo pass{VK_STRUCTURE_TYPE_RENDER_PASS_CREATE_INFO};
        pass.attachmentCount = 1;
        pass.pAttachments = &attachment;
        pass.subpassCount = 1;
        pass.pSubpasses = &subpass;
        pass.dependencyCount = 1;
        pass.pDependencies = &dependency;
        if (vkCreateRenderPass(_device, &pass, nullptr, &_renderPass) !=
            VK_SUCCESS) {
            return Fail("could not create the render pass");
        }

        VkShaderModule modules[2] = {};
        const std::pair<const uint32_t *, size_t> code[2] = {
            {kVertexShader, sizeof(kVertexShader)},
            {kFragmentShader, sizeof(kFragmentShader)}};
        for (int i = 0; i < 2; ++i) {
            VkShaderModuleCreateInfo module{
                VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO};
            module.codeSize = code[i].second;
            module.pCode = code[i].first;
            vkCreateShaderModule(_device, &module, nullptr, &modules[i]);
        }
        VkPipelineShaderStageCreateInfo stages[2] = {};
        for (int i = 0; i < 2; ++i) {
            stages[i].sType =
                VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
            stages[i].stage = i == 0 ? VK_SHADER_STAGE_VERTEX_BIT
                                     : VK_SHADER_STAGE_FRAGMENT_BIT;
            stages[i].module = modules[i];
            stages[i].pName = "main";
        }
        VkPipelineVertexInputStateCreateInfo vertexInput{
            VK_STRUCTURE_TYPE_PIPELINE_VERTEX_INPUT_STATE_CREATE_INFO};
        VkPipelineInputAssemblyStateCreateInfo assembly{
            VK_STRUCTURE_TYPE_PIPELINE_INPUT_ASSEMBLY_STATE_CREATE_INFO};
        assembly.topology = VK_PRIMITIVE_TOPOLOGY_TRIANGLE_LIST;
        VkPipelineViewportStateCreateInfo viewport{
            VK_STRUCTURE_TYPE_PIPELINE_VIEWPORT_STATE_CREATE_INFO};
        viewport.viewportCount = 1;
        viewport.scissorCount = 1;
        VkPipelineRasterizationStateCreateInfo raster{
            VK_STRUCTURE_TYPE_PIPELINE_RASTERIZATION_STATE_CREATE_INFO};
        raster.polygonMode = VK_POLYGON_MODE_FILL;
        raster.cullMode = VK_CULL_MODE_NONE;
        raster.lineWidth = 1.0f;
        VkPipelineMultisampleStateCreateInfo multisample{
            VK_STRUCTURE_TYPE_PIPELINE_MULTISAMPLE_STATE_CREATE_INFO};
        multisample.rasterizationSamples = VK_SAMPLE_COUNT_1_BIT;
        VkPipelineColorBlendAttachmentState blendAttachment{};
        blendAttachment.colorWriteMask =
            VK_COLOR_COMPONENT_R_BIT | VK_COLOR_COMPONENT_G_BIT |
            VK_COLOR_COMPONENT_B_BIT | VK_COLOR_COMPONENT_A_BIT;
        VkPipelineColorBlendStateCreateInfo blend{
            VK_STRUCTURE_TYPE_PIPELINE_COLOR_BLEND_STATE_CREATE_INFO};
        blend.attachmentCount = 1;
        blend.pAttachments = &blendAttachment;
        const VkDynamicState dynamic[] = {VK_DYNAMIC_STATE_VIEWPORT,
                                          VK_DYNAMIC_STATE_SCISSOR};
        VkPipelineDynamicStateCreateInfo dynamicState{
            VK_STRUCTURE_TYPE_PIPELINE_DYNAMIC_STATE_CREATE_INFO};
        dynamicState.dynamicStateCount = 2;
        dynamicState.pDynamicStates = dynamic;
        VkGraphicsPipelineCreateInfo info{
            VK_STRUCTURE_TYPE_GRAPHICS_PIPELINE_CREATE_INFO};
        info.stageCount = 2;
        info.pStages = stages;
        info.pVertexInputState = &vertexInput;
        info.pInputAssemblyState = &assembly;
        info.pViewportState = &viewport;
        info.pRasterizationState = &raster;
        info.pMultisampleState = &multisample;
        info.pColorBlendState = &blend;
        info.pDynamicState = &dynamicState;
        info.layout = _pipelineLayout;
        info.renderPass = _renderPass;
        const VkResult made = vkCreateGraphicsPipelines(
            _device, VK_NULL_HANDLE, 1, &info, nullptr, &_pipeline);
        for (VkShaderModule module : modules) {
            if (module) {
                vkDestroyShaderModule(_device, module, nullptr);
            }
        }
        if (made != VK_SUCCESS) {
            return Fail("could not create the pipeline");
        }
        _swapFormat = format;
        return OVRIG_OK;
    }

    ovrig_status_t OpenSync()
    {
        VkCommandPoolCreateInfo pool{
            VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO};
        pool.flags = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT;
        pool.queueFamilyIndex = _family;
        VkCommandBufferAllocateInfo buffer{
            VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO};
        buffer.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
        buffer.commandBufferCount = 1;
        VkFenceCreateInfo fence{VK_STRUCTURE_TYPE_FENCE_CREATE_INFO};
        fence.flags = VK_FENCE_CREATE_SIGNALED_BIT;
        VkSemaphoreCreateInfo binary{VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO};
        if (vkCreateCommandPool(_device, &pool, nullptr, &_pool) !=
                VK_SUCCESS ||
            vkCreateFence(_device, &fence, nullptr, &_fence) != VK_SUCCESS ||
            vkCreateSemaphore(_device, &binary, nullptr, &_acquired) !=
                VK_SUCCESS) {
            return Fail("could not create the command pool or fences");
        }
        buffer.commandPool = _pool;
        if (vkAllocateCommandBuffers(_device, &buffer, &_commands) !=
            VK_SUCCESS) {
            return Fail("could not allocate a command buffer");
        }

        // The timeline CUDA signals after each copy.
        VkExportSemaphoreCreateInfo exportInfo{
            VK_STRUCTURE_TYPE_EXPORT_SEMAPHORE_CREATE_INFO};
#if defined(_WIN32)
        exportInfo.handleTypes =
            VK_EXTERNAL_SEMAPHORE_HANDLE_TYPE_OPAQUE_WIN32_BIT;
#else
        exportInfo.handleTypes =
            VK_EXTERNAL_SEMAPHORE_HANDLE_TYPE_OPAQUE_FD_BIT;
#endif
        VkSemaphoreTypeCreateInfo type{
            VK_STRUCTURE_TYPE_SEMAPHORE_TYPE_CREATE_INFO};
        type.pNext = &exportInfo;
        type.semaphoreType = VK_SEMAPHORE_TYPE_TIMELINE;
        VkSemaphoreCreateInfo timeline{VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO};
        timeline.pNext = &type;
        if (vkCreateSemaphore(_device, &timeline, nullptr, &_timeline) !=
            VK_SUCCESS) {
            return Fail("could not create an exportable timeline semaphore");
        }
        cu::ExternalSemaphoreHandleDesc desc{};
#if defined(_WIN32)
        VkSemaphoreGetWin32HandleInfoKHR get{
            VK_STRUCTURE_TYPE_SEMAPHORE_GET_WIN32_HANDLE_INFO_KHR};
        get.semaphore = _timeline;
        get.handleType = VK_EXTERNAL_SEMAPHORE_HANDLE_TYPE_OPAQUE_WIN32_BIT;
        HANDLE handle = nullptr;
        if (vkGetSemaphoreWin32HandleKHR(_device, &get, &handle) !=
            VK_SUCCESS) {
            return Fail("could not export the timeline semaphore");
        }
        desc.type = cu::kExternalSemaphoreTimelineWin32;
        desc.handle.win32.handle = handle;
#else
        VkSemaphoreGetFdInfoKHR get{
            VK_STRUCTURE_TYPE_SEMAPHORE_GET_FD_INFO_KHR};
        get.semaphore = _timeline;
        get.handleType = VK_EXTERNAL_SEMAPHORE_HANDLE_TYPE_OPAQUE_FD_BIT;
        int fd = -1;
        if (vkGetSemaphoreFdKHR(_device, &get, &fd) != VK_SUCCESS) {
            return Fail("could not export the timeline semaphore");
        }
        desc.type = cu::kExternalSemaphoreTimelineFd;
        desc.handle.fd = fd;
#endif
        std::string error;
        const bool imported = _bridge->ImportTimeline(desc, &error);
#if defined(_WIN32)
        CloseHandle(handle);
#endif
        // On success CUDA owns an exported fd; on failure it is ours.
        if (!imported) {
#if !defined(_WIN32)
            close(fd);
#endif
            return Fail(error);
        }
        return OVRIG_OK;
    }

    // ---- Swapchain ----------------------------------------------------------

    void DestroySwapchain()
    {
        for (VkFramebuffer framebuffer : _framebuffers) {
            vkDestroyFramebuffer(_device, framebuffer, nullptr);
        }
        for (VkImageView view : _views) {
            vkDestroyImageView(_device, view, nullptr);
        }
        for (VkSemaphore semaphore : _rendered) {
            vkDestroySemaphore(_device, semaphore, nullptr);
        }
        _framebuffers.clear();
        _views.clear();
        _rendered.clear();
        _swapImages.clear();
    }

    ovrig_status_t MakeSwapchain(uint32_t width, uint32_t height)
    {
        VkSurfaceCapabilitiesKHR caps{};
        vkGetPhysicalDeviceSurfaceCapabilitiesKHR(_physical, _surface, &caps);
        uint32_t count = 0;
        vkGetPhysicalDeviceSurfaceFormatsKHR(_physical, _surface, &count,
                                             nullptr);
        std::vector<VkSurfaceFormatKHR> formats(count);
        vkGetPhysicalDeviceSurfaceFormatsKHR(_physical, _surface, &count,
                                             formats.data());
        // UNORM, as D3D12 and the CPU path: the frame's bytes go out as they
        // are.
        VkSurfaceFormatKHR format{VK_FORMAT_UNDEFINED,
                                  VK_COLOR_SPACE_SRGB_NONLINEAR_KHR};
        for (const VkSurfaceFormatKHR &candidate : formats) {
            if (candidate.format == VK_FORMAT_B8G8R8A8_UNORM ||
                candidate.format == VK_FORMAT_R8G8B8A8_UNORM) {
                format = candidate;
                break;
            }
        }
        if (format.format == VK_FORMAT_UNDEFINED) {
            return Fail("the surface offers no 8-bit UNORM format");
        }
        if (MakePipeline(format.format) != OVRIG_OK) {
            return OVRIG_ERROR;
        }
        VkExtent2D extent{width, height};
        if (caps.currentExtent.width != UINT32_MAX) {
            extent = caps.currentExtent;
        }
        extent.width = std::clamp(extent.width, caps.minImageExtent.width,
                                  caps.maxImageExtent.width);
        extent.height = std::clamp(extent.height, caps.minImageExtent.height,
                                   caps.maxImageExtent.height);
        VkSwapchainCreateInfoKHR info{
            VK_STRUCTURE_TYPE_SWAPCHAIN_CREATE_INFO_KHR};
        info.surface = _surface;
        info.minImageCount = std::max(2u, caps.minImageCount);
        if (caps.maxImageCount) {
            info.minImageCount =
                std::min(info.minImageCount, caps.maxImageCount);
        }
        info.imageFormat = format.format;
        info.imageColorSpace = format.colorSpace;
        info.imageExtent = extent;
        info.imageArrayLayers = 1;
        info.imageUsage = VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT;
        _canReadBack =
            caps.supportedUsageFlags & VK_IMAGE_USAGE_TRANSFER_SRC_BIT;
        if (_canReadBack) {
            info.imageUsage |= VK_IMAGE_USAGE_TRANSFER_SRC_BIT;
        }
        info.imageSharingMode = VK_SHARING_MODE_EXCLUSIVE;
        info.preTransform = caps.currentTransform;
        info.compositeAlpha = VK_COMPOSITE_ALPHA_OPAQUE_BIT_KHR;
        // FIFO is always there; IMMEDIATE is asked for without vsync and
        // the driver falls back when it lacks it.
        info.presentMode =
            _vsync ? VK_PRESENT_MODE_FIFO_KHR : VK_PRESENT_MODE_IMMEDIATE_KHR;
        info.clipped = VK_TRUE;
        info.oldSwapchain = _swapchain;
        VkSwapchainKHR swapchain = VK_NULL_HANDLE;
        VkResult made =
            vkCreateSwapchainKHR(_device, &info, nullptr, &swapchain);
        if (made != VK_SUCCESS && !_vsync) {
            info.presentMode = VK_PRESENT_MODE_FIFO_KHR;
            made = vkCreateSwapchainKHR(_device, &info, nullptr, &swapchain);
        }
        DestroySwapchain();
        if (_swapchain) {
            vkDestroySwapchainKHR(_device, _swapchain, nullptr);
        }
        _swapchain = swapchain;
        if (made != VK_SUCCESS) {
            return Fail("could not create a swapchain");
        }
        _width = extent.width;
        _height = extent.height;
        vkGetSwapchainImagesKHR(_device, _swapchain, &count, nullptr);
        _swapImages.resize(count);
        vkGetSwapchainImagesKHR(_device, _swapchain, &count,
                                _swapImages.data());
        for (VkImage image : _swapImages) {
            VkImageViewCreateInfo view{
                VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO};
            view.image = image;
            view.viewType = VK_IMAGE_VIEW_TYPE_2D;
            view.format = format.format;
            view.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
            VkImageView made = VK_NULL_HANDLE;
            vkCreateImageView(_device, &view, nullptr, &made);
            _views.push_back(made);
            VkFramebufferCreateInfo framebuffer{
                VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO};
            framebuffer.renderPass = _renderPass;
            framebuffer.attachmentCount = 1;
            framebuffer.pAttachments = &made;
            framebuffer.width = _width;
            framebuffer.height = _height;
            framebuffer.layers = 1;
            VkFramebuffer fb = VK_NULL_HANDLE;
            vkCreateFramebuffer(_device, &framebuffer, nullptr, &fb);
            _framebuffers.push_back(fb);
            VkSemaphoreCreateInfo binary{
                VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO};
            VkSemaphore rendered = VK_NULL_HANDLE;
            vkCreateSemaphore(_device, &binary, nullptr, &rendered);
            _rendered.push_back(rendered);
        }
        return OVRIG_OK;
    }

    // ---- Images and buffers -------------------------------------------------

    void DestroyImage(Image *image)
    {
        if (image->view) {
            vkDestroyImageView(_device, image->view, nullptr);
        }
        if (image->image) {
            vkDestroyImage(_device, image->image, nullptr);
        }
        if (image->memory) {
            vkFreeMemory(_device, image->memory, nullptr);
        }
        *image = Image{};
    }

    void DestroyBuffer(Buffer *buffer)
    {
        if (buffer->buffer) {
            vkDestroyBuffer(_device, buffer->buffer, nullptr);
        }
        if (buffer->memory) {
            vkFreeMemory(_device, buffer->memory, nullptr);
        }
        *buffer = Buffer{};
    }

    // An image the shader samples; `exported` makes it a dedicated
    // allocation CUDA can import.
    ovrig_status_t CreateImage(uint32_t width, uint32_t height, bool exported,
                               VkImageUsageFlags usage, Image *out)
    {
#if defined(_WIN32)
        const auto handleType = VK_EXTERNAL_MEMORY_HANDLE_TYPE_OPAQUE_WIN32_BIT;
#else
        const auto handleType = VK_EXTERNAL_MEMORY_HANDLE_TYPE_OPAQUE_FD_BIT;
#endif
        VkExternalMemoryImageCreateInfo external{
            VK_STRUCTURE_TYPE_EXTERNAL_MEMORY_IMAGE_CREATE_INFO};
        external.handleTypes = handleType;
        VkImageCreateInfo info{VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO};
        info.pNext = exported ? &external : nullptr;
        info.imageType = VK_IMAGE_TYPE_2D;
        info.format = kImageFormat;
        info.extent = {width, height, 1};
        info.mipLevels = 1;
        info.arrayLayers = 1;
        info.samples = VK_SAMPLE_COUNT_1_BIT;
        info.tiling = VK_IMAGE_TILING_OPTIMAL;
        info.usage = usage;
        info.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
        info.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
        if (vkCreateImage(_device, &info, nullptr, &out->image) != VK_SUCCESS) {
            return Fail("could not create an image");
        }
        VkMemoryRequirements needs{};
        vkGetImageMemoryRequirements(_device, out->image, &needs);
        VkMemoryDedicatedAllocateInfo dedicated{
            VK_STRUCTURE_TYPE_MEMORY_DEDICATED_ALLOCATE_INFO};
        dedicated.image = out->image;
        VkExportMemoryAllocateInfo exportInfo{
            VK_STRUCTURE_TYPE_EXPORT_MEMORY_ALLOCATE_INFO};
        exportInfo.pNext = &dedicated;
        exportInfo.handleTypes = handleType;
        VkMemoryAllocateInfo allocate{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
        allocate.pNext = exported ? &exportInfo : nullptr;
        allocate.allocationSize = needs.size;
        allocate.memoryTypeIndex = MemoryType(
            needs.memoryTypeBits, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
        if (allocate.memoryTypeIndex == UINT32_MAX ||
            vkAllocateMemory(_device, &allocate, nullptr, &out->memory) !=
                VK_SUCCESS ||
            vkBindImageMemory(_device, out->image, out->memory, 0) !=
                VK_SUCCESS) {
            DestroyImage(out);
            return Fail("could not allocate image memory");
        }
        VkImageViewCreateInfo view{VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO};
        view.image = out->image;
        view.viewType = VK_IMAGE_VIEW_TYPE_2D;
        view.format = kImageFormat;
        view.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
        vkCreateImageView(_device, &view, nullptr, &out->view);
        out->size = needs.size;
        out->width = width;
        out->height = height;
        return OVRIG_OK;
    }

    ovrig_status_t CreateBuffer(VkDeviceSize size, VkBufferUsageFlags usage,
                                Buffer *out)
    {
        VkBufferCreateInfo info{VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO};
        info.size = size;
        info.usage = usage;
        info.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
        if (vkCreateBuffer(_device, &info, nullptr, &out->buffer) !=
            VK_SUCCESS) {
            return Fail("could not create a buffer");
        }
        VkMemoryRequirements needs{};
        vkGetBufferMemoryRequirements(_device, out->buffer, &needs);
        VkMemoryAllocateInfo allocate{VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO};
        allocate.allocationSize = needs.size;
        allocate.memoryTypeIndex = MemoryType(
            needs.memoryTypeBits, VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT |
                                      VK_MEMORY_PROPERTY_HOST_COHERENT_BIT);
        if (allocate.memoryTypeIndex == UINT32_MAX ||
            vkAllocateMemory(_device, &allocate, nullptr, &out->memory) !=
                VK_SUCCESS ||
            vkBindBufferMemory(_device, out->buffer, out->memory, 0) !=
                VK_SUCCESS) {
            DestroyBuffer(out);
            return Fail("could not allocate buffer memory");
        }
        out->size = size;
        return OVRIG_OK;
    }

    // Runs a one-off command buffer and waits for it.
    template <class Record> void Immediately(Record record)
    {
        vkWaitForFences(_device, 1, &_fence, VK_TRUE, UINT64_MAX);
        vkResetFences(_device, 1, &_fence);
        vkResetCommandBuffer(_commands, 0);
        VkCommandBufferBeginInfo begin{
            VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO};
        begin.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
        vkBeginCommandBuffer(_commands, &begin);
        record();
        vkEndCommandBuffer(_commands);
        VkSubmitInfo submit{VK_STRUCTURE_TYPE_SUBMIT_INFO};
        submit.commandBufferCount = 1;
        submit.pCommandBuffers = &_commands;
        vkQueueSubmit(_queue, 1, &submit, _fence);
        vkWaitForFences(_device, 1, &_fence, VK_TRUE, UINT64_MAX);
    }

    void Barrier(VkImage image, VkImageLayout from, VkImageLayout to,
                 VkAccessFlags srcAccess, VkAccessFlags dstAccess,
                 VkPipelineStageFlags srcStage, VkPipelineStageFlags dstStage,
                 uint32_t srcFamily = VK_QUEUE_FAMILY_IGNORED,
                 uint32_t dstFamily = VK_QUEUE_FAMILY_IGNORED)
    {
        VkImageMemoryBarrier barrier{VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER};
        barrier.srcAccessMask = srcAccess;
        barrier.dstAccessMask = dstAccess;
        barrier.oldLayout = from;
        barrier.newLayout = to;
        barrier.srcQueueFamilyIndex = srcFamily;
        barrier.dstQueueFamilyIndex = dstFamily;
        barrier.image = image;
        barrier.subresourceRange = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 1, 0, 1};
        vkCmdPipelineBarrier(_commands, srcStage, dstStage, 0, 0, nullptr, 0,
                             nullptr, 1, &barrier);
    }

    // The scene image lives in GENERAL: CUDA writes it outside Vulkan, so a
    // transition from UNDEFINED after a copy would discard the copy.
    ovrig_status_t MakeScene(uint32_t width, uint32_t height, bool import)
    {
        vkDeviceWaitIdle(_device);
        _bridge->ReleaseImage();
        DestroyImage(&_scene);
        ovrig_status_t status = CreateImage(
            width, height, true, VK_IMAGE_USAGE_SAMPLED_BIT, &_scene);
        if (status != OVRIG_OK) {
            return status;
        }
        Immediately([&] {
            Barrier(_scene.image, VK_IMAGE_LAYOUT_UNDEFINED,
                    VK_IMAGE_LAYOUT_GENERAL, 0, VK_ACCESS_SHADER_READ_BIT,
                    VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT,
                    VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT);
        });
        WriteDescriptor(0, _scene.view, VK_IMAGE_LAYOUT_GENERAL);
        if (!import) {
            return OVRIG_OK;
        }
        cu::ExternalMemoryHandleDesc desc{};
#if defined(_WIN32)
        VkMemoryGetWin32HandleInfoKHR get{
            VK_STRUCTURE_TYPE_MEMORY_GET_WIN32_HANDLE_INFO_KHR};
        get.memory = _scene.memory;
        get.handleType = VK_EXTERNAL_MEMORY_HANDLE_TYPE_OPAQUE_WIN32_BIT;
        HANDLE handle = nullptr;
        if (vkGetMemoryWin32HandleKHR(_device, &get, &handle) != VK_SUCCESS) {
            return Fail("could not export the scene image");
        }
        desc.type = cu::kExternalMemoryOpaqueWin32;
        desc.handle.win32.handle = handle;
#else
        VkMemoryGetFdInfoKHR get{VK_STRUCTURE_TYPE_MEMORY_GET_FD_INFO_KHR};
        get.memory = _scene.memory;
        get.handleType = VK_EXTERNAL_MEMORY_HANDLE_TYPE_OPAQUE_FD_BIT;
        int fd = -1;
        if (vkGetMemoryFdKHR(_device, &get, &fd) != VK_SUCCESS) {
            return Fail("could not export the scene image");
        }
        desc.type = cu::kExternalMemoryOpaqueFd;
        desc.handle.fd = fd;
#endif
        desc.size = _scene.size;
        desc.flags = cu::kExternalMemoryDedicated;
        std::string error;
        const bool imported = _bridge->ImportImage(desc, width, height, &error);
#if defined(_WIN32)
        CloseHandle(handle);
#else
        if (!imported) {
            close(fd);
        }
#endif
        if (!imported) {
            return Fail(error);
        }
        _sceneWidth = width;
        _sceneHeight = height;
        return OVRIG_OK;
    }

    ovrig_status_t MakeLayer(uint32_t width, uint32_t height)
    {
        return MakeUploaded(width, height, 1, &_layer, &_upload);
    }

    ovrig_status_t MakeGlass(uint32_t width, uint32_t height)
    {
        return MakeUploaded(width, height, 2, &_glass, &_glassUpload);
    }

    // An image the CPU uploads through `upload`, bound at `binding`;
    // transparent until the first upload.
    ovrig_status_t MakeUploaded(uint32_t width, uint32_t height,
                                uint32_t binding, Image *image, Buffer *upload)
    {
        vkDeviceWaitIdle(_device);
        DestroyImage(image);
        DestroyBuffer(upload);
        ovrig_status_t status = CreateImage(width, height, false,
                                            VK_IMAGE_USAGE_SAMPLED_BIT |
                                                VK_IMAGE_USAGE_TRANSFER_DST_BIT,
                                            image);
        if (status == OVRIG_OK) {
            status = CreateBuffer(VkDeviceSize(width) * height * 4,
                                  VK_BUFFER_USAGE_TRANSFER_SRC_BIT, upload);
        }
        if (status != OVRIG_OK) {
            return status;
        }
        void *mapped = nullptr;
        vkMapMemory(_device, upload->memory, 0, upload->size, 0, &mapped);
        std::memset(mapped, 0, size_t(upload->size));
        vkUnmapMemory(_device, upload->memory);
        Immediately([&] {
            Barrier(image->image, VK_IMAGE_LAYOUT_UNDEFINED,
                    VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 0,
                    VK_ACCESS_TRANSFER_WRITE_BIT,
                    VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT,
                    VK_PIPELINE_STAGE_TRANSFER_BIT);
            CopyUpload(*image, *upload);
            Barrier(image->image, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
                    VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
                    VK_ACCESS_TRANSFER_WRITE_BIT, VK_ACCESS_SHADER_READ_BIT,
                    VK_PIPELINE_STAGE_TRANSFER_BIT,
                    VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT);
        });
        WriteDescriptor(binding, image->view,
                        VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL);
        return OVRIG_OK;
    }

    void CopyUpload(const Image &image, const Buffer &upload)
    {
        VkBufferImageCopy region{};
        region.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
        region.imageExtent = {image.width, image.height, 1};
        vkCmdCopyBufferToImage(_commands, upload.buffer, image.image,
                               VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1,
                               &region);
    }

    // Records the copy of `pixels` into `image` through `upload`.
    void RecordUpload(const Image &image, const Buffer &upload,
                      const std::vector<uint8_t> &pixels)
    {
        void *mapped = nullptr;
        vkMapMemory(_device, upload.memory, 0, upload.size, 0, &mapped);
        std::memcpy(mapped, pixels.data(),
                    std::min<size_t>(pixels.size(), size_t(upload.size)));
        vkUnmapMemory(_device, upload.memory);
        Barrier(image.image, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
                VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, VK_ACCESS_SHADER_READ_BIT,
                VK_ACCESS_TRANSFER_WRITE_BIT,
                VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT,
                VK_PIPELINE_STAGE_TRANSFER_BIT);
        CopyUpload(image, upload);
        Barrier(image.image, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
                VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
                VK_ACCESS_TRANSFER_WRITE_BIT, VK_ACCESS_SHADER_READ_BIT,
                VK_PIPELINE_STAGE_TRANSFER_BIT,
                VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT);
    }

    void WriteDescriptor(uint32_t binding, VkImageView view,
                         VkImageLayout layout)
    {
        VkDescriptorImageInfo image{_sampler, view, layout};
        VkWriteDescriptorSet write{VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET};
        write.dstSet = _set;
        write.dstBinding = binding;
        write.descriptorCount = 1;
        write.descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
        write.pImageInfo = &image;
        vkUpdateDescriptorSets(_device, 1, &write, 0, nullptr);
    }

    // ---- Per present --------------------------------------------------------

    ovrig_status_t TakeColor(uint64_t *copied)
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
            const ovrig_status_t made =
                MakeScene(color.width, color.height, true);
            if (made != OVRIG_OK) {
                _backend.ReleaseDeviceColor(_bridge->stream());
                return made;
            }
        }
        *copied = ++_timelineValue;
        std::string error;
        const bool ok = _bridge->Copy(color, 0, *copied, &error);
        _backend.ReleaseDeviceColor(_bridge->stream());
        if (!ok) {
            *copied = 0;
            return Fail(error);
        }
        return OVRIG_OK;
    }

    ovrig_status_t UploadLayer()
    {
        if (!layerDirty) {
            return OVRIG_OK;
        }
        layerDirty = false;
        const uint32_t width = layerWidth;
        const uint32_t height = layerHeight;
        if (width == 0 || height == 0) {
            _layerShown = {0, 0};
            return OVRIG_OK;
        }
        RecordUpload(_layer, _upload, layer);
        _layerShown = {width, height};
        return OVRIG_OK;
    }

    void UploadGlass()
    {
        if (!glassDirty) {
            return;
        }
        glassDirty = false;
        if (glassWidth == 0 || glassHeight == 0 || glassWidth != _glass.width ||
            glassHeight != _glass.height) {
            _glassShown = {0, 0};
            return;
        }
        RecordUpload(_glass, _glassUpload, glass);
        _glassShown = {glassWidth, glassHeight};
        _glassAt = {glassX, glassY};
    }

    void Record(uint32_t index, const ovrig_present_params_t &params,
                bool readBack)
    {
        // CUDA wrote the scene outside Vulkan: take it from the external
        // queue family, and hand it back after the draw.
        if (_sceneWidth) {
            Barrier(_scene.image, VK_IMAGE_LAYOUT_GENERAL,
                    VK_IMAGE_LAYOUT_GENERAL, 0, VK_ACCESS_SHADER_READ_BIT,
                    VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT,
                    VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT,
                    VK_QUEUE_FAMILY_EXTERNAL, _family);
        }
        VkRenderPassBeginInfo pass{VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO};
        pass.renderPass = _renderPass;
        pass.framebuffer = _framebuffers[index];
        pass.renderArea = {{0, 0}, {_width, _height}};
        vkCmdBeginRenderPass(_commands, &pass, VK_SUBPASS_CONTENTS_INLINE);
        vkCmdBindPipeline(_commands, VK_PIPELINE_BIND_POINT_GRAPHICS,
                          _pipeline);
        vkCmdBindDescriptorSets(_commands, VK_PIPELINE_BIND_POINT_GRAPHICS,
                                _pipelineLayout, 0, 1, &_set, 0, nullptr);
        const VkViewport viewport{0, 0, float(_width), float(_height), 0, 1};
        const VkRect2D scissor{{0, 0}, {_width, _height}};
        vkCmdSetViewport(_commands, 0, 1, &viewport);
        vkCmdSetScissor(_commands, 0, 1, &scissor);
        PushConstants push{};
        push.sceneOrigin[0] = params.scene_x;
        push.sceneOrigin[1] = params.scene_y;
        push.sceneSize[0] = int32_t(_sceneWidth);
        push.sceneSize[1] = int32_t(_sceneHeight);
        push.layerSize[0] = int32_t(_layerShown.first);
        push.layerSize[1] = int32_t(_layerShown.second);
        push.glassOrigin[0] = _glassAt.first;
        push.glassOrigin[1] = _glassAt.second;
        push.glassSize[0] = int32_t(_glassShown.first);
        push.glassSize[1] = int32_t(_glassShown.second);
        push.dim = std::clamp(params.dim, 0.0f, 1.0f);
        vkCmdPushConstants(_commands, _pipelineLayout,
                           VK_SHADER_STAGE_FRAGMENT_BIT, 0, sizeof(push),
                           &push);
        vkCmdDraw(_commands, 3, 1, 0, 0);
        vkCmdEndRenderPass(_commands);
        if (_sceneWidth) {
            Barrier(_scene.image, VK_IMAGE_LAYOUT_GENERAL,
                    VK_IMAGE_LAYOUT_GENERAL, VK_ACCESS_SHADER_READ_BIT, 0,
                    VK_PIPELINE_STAGE_FRAGMENT_SHADER_BIT,
                    VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT, _family,
                    VK_QUEUE_FAMILY_EXTERNAL);
        }
        VkImage target = _swapImages[index];
        if (readBack) {
            Barrier(target, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
                    VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
                    VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT,
                    VK_ACCESS_TRANSFER_READ_BIT,
                    VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT,
                    VK_PIPELINE_STAGE_TRANSFER_BIT);
            VkBufferImageCopy region{};
            region.imageSubresource = {VK_IMAGE_ASPECT_COLOR_BIT, 0, 0, 1};
            region.imageExtent = {_width, _height, 1};
            vkCmdCopyImageToBuffer(_commands, target,
                                   VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
                                   _readBack.buffer, 1, &region);
            Barrier(target, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL,
                    VK_IMAGE_LAYOUT_PRESENT_SRC_KHR,
                    VK_ACCESS_TRANSFER_READ_BIT, 0,
                    VK_PIPELINE_STAGE_TRANSFER_BIT,
                    VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT);
            _readBackWidth = _width;
            _readBackHeight = _height;
        } else {
            Barrier(target, VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL,
                    VK_IMAGE_LAYOUT_PRESENT_SRC_KHR,
                    VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT, 0,
                    VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT,
                    VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT);
        }
    }

    bool EnsureReadBack()
    {
        if (!_canReadBack) {
            return false;
        }
        const VkDeviceSize bytes = VkDeviceSize(_width) * _height * 4;
        if (_readBack.buffer && _readBack.size >= bytes) {
            return true;
        }
        DestroyBuffer(&_readBack);
        return CreateBuffer(bytes, VK_BUFFER_USAGE_TRANSFER_DST_BIT,
                            &_readBack) == OVRIG_OK;
    }

    void CopyReadBack()
    {
        const size_t bytes = size_t(_readBackWidth) * _readBackHeight * 4;
        void *mapped = nullptr;
        if (vkMapMemory(_device, _readBack.memory, 0, bytes, 0, &mapped) !=
            VK_SUCCESS) {
            return;
        }
        readBack.resize(bytes);
        std::memcpy(readBack.data(), mapped, bytes);
        vkUnmapMemory(_device, _readBack.memory);
        if (_swapFormat == VK_FORMAT_B8G8R8A8_UNORM) {
            for (size_t i = 0; i < bytes; i += 4) {
                std::swap(readBack[i], readBack[i + 2]);
            }
        }
        readBackWidth = _readBackWidth;
        readBackHeight = _readBackHeight;
    }

    Backend &_backend;
    bool _attached = false;
    bool _vsync = true;
    std::unique_ptr<CudaBridge> _bridge;
    void *_library = nullptr;
    VkInstance _instance = VK_NULL_HANDLE;
    VkSurfaceKHR _surface = VK_NULL_HANDLE;
    VkPhysicalDevice _physical = VK_NULL_HANDLE;
    VkPhysicalDeviceMemoryProperties _memoryProperties{};
    uint32_t _family = 0;
    VkDevice _device = VK_NULL_HANDLE;
    VkQueue _queue = VK_NULL_HANDLE;
    VkSampler _sampler = VK_NULL_HANDLE;
    VkDescriptorSetLayout _setLayout = VK_NULL_HANDLE;
    VkPipelineLayout _pipelineLayout = VK_NULL_HANDLE;
    VkDescriptorPool _descriptorPool = VK_NULL_HANDLE;
    VkDescriptorSet _set = VK_NULL_HANDLE;
    VkRenderPass _renderPass = VK_NULL_HANDLE;
    VkPipeline _pipeline = VK_NULL_HANDLE;
    VkFormat _swapFormat = VK_FORMAT_UNDEFINED;
    VkSwapchainKHR _swapchain = VK_NULL_HANDLE;
    std::vector<VkImage> _swapImages;
    std::vector<VkImageView> _views;
    std::vector<VkFramebuffer> _framebuffers;
    std::vector<VkSemaphore> _rendered;
    bool _canReadBack = false;
    uint32_t _width = 0;
    uint32_t _height = 0;
    VkCommandPool _pool = VK_NULL_HANDLE;
    VkCommandBuffer _commands = VK_NULL_HANDLE;
    VkFence _fence = VK_NULL_HANDLE;
    VkSemaphore _acquired = VK_NULL_HANDLE;
    VkSemaphore _timeline = VK_NULL_HANDLE;
    uint64_t _timelineValue = 0;
    Image _scene;
    uint32_t _sceneWidth = 0;
    uint32_t _sceneHeight = 0;
    Image _layer;
    Buffer _upload;
    std::pair<uint32_t, uint32_t> _layerShown{0, 0};
    Image _glass;
    Buffer _glassUpload;
    std::pair<uint32_t, uint32_t> _glassShown{0, 0};
    std::pair<int32_t, int32_t> _glassAt{0, 0};
    Buffer _readBack;
    uint32_t _readBackWidth = 0;
    uint32_t _readBackHeight = 0;

#define OVRIG_VK_MEMBER(name) PFN_##name name = nullptr;
    OVRIG_VK_INSTANCE_FUNCTIONS(OVRIG_VK_MEMBER)
    OVRIG_VK_DEVICE_FUNCTIONS(OVRIG_VK_MEMBER)
#if defined(_WIN32)
    OVRIG_VK_MEMBER(vkGetMemoryWin32HandleKHR)
    OVRIG_VK_MEMBER(vkGetSemaphoreWin32HandleKHR)
#else
    OVRIG_VK_MEMBER(vkGetMemoryFdKHR)
    OVRIG_VK_MEMBER(vkGetSemaphoreFdKHR)
#endif
#undef OVRIG_VK_MEMBER
};

} // namespace
#endif

std::unique_ptr<Presenter>
CreateVulkanPresenter(Backend &backend, const ovrig_present_desc_t &desc)
{
#if defined(OVRIG_HAVE_VULKAN_PRESENTER)
    auto presenter = std::make_unique<VulkanPresenter>(backend);
    if (presenter->Open(desc) != OVRIG_OK) {
        return nullptr;
    }
    return presenter;
#else
    (void)backend;
    (void)desc;
    SetLastError("Vulkan presenter: not built (OVRIG_WITH_VULKAN_PRESENTER)");
    return nullptr;
#endif
}

} // namespace ovrig::render
