#include "rigExec/internal/gpuCloth.h"

#include "rigExec/internal/gpuDeformTranslation.h"
#include "rigExecBinary/clothPlayback.h"

#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>

namespace rigExec {

namespace {

// Constant-initialized: no guard stands between a reader and it.
std::atomic<RigExecGpuSolveRunner> _runner{nullptr};

} // namespace

void
RigExecSetGpuSolveRunner(RigExecGpuSolveRunner runner)
{
    _runner.store(runner, std::memory_order_release);
}

RigExecGpuSolveRunner
RigExecGetGpuSolveRunner()
{
    return _runner.load(std::memory_order_acquire);
}

bool
RigExecGpuClothEnabled()
{
    if (!RigExecGetGpuSolveRunner())
        return false;
    const char *value = std::getenv("RIGEXEC_GPU_CLOTH");
    if (!value || !*value)
        return true;
    return std::strcmp(value, "0") != 0 && std::strcmp(value, "off") != 0 &&
           std::strcmp(value, "false") != 0 && std::strcmp(value, "OFF") != 0;
}

size_t
RigExecGpuClothMinPoints()
{
    const char *value = std::getenv("RIGEXEC_GPU_CLOTH_MIN_POINTS");
    if (!value || !*value)
        return 2048;
    char *end = nullptr;
    const unsigned long long parsed = std::strtoull(value, &end, 10);
    return end && *end == 0 ? size_t(parsed) : size_t(2048);
}

bool
RigExecGpuClothSolveWindow(const void *context, const void *subject,
                           const RigExecWindowPacket *const *ticks,
                           size_t tickCount, float *xyz, size_t pointCount)
{
    const RigExecGpuSolveRunner runner = RigExecGetGpuSolveRunner();
    const auto *key = static_cast<const RigExecGpuDeviceKey *>(context);
    const auto *prepared = static_cast<const RigExecClothPrepared *>(subject);
    if (!runner || !key || !prepared || !xyz ||
        pointCount != prepared->compiledRig.pointCount ||
        prepared->mesh.model.CpuOnly())
        return false;
    std::vector<RigExecClothTick> window;
    if (!RigExecClothTicksFromPackets(*prepared, ticks, tickCount, &window,
                                      nullptr) ||
        window.size() < 2 ||
        !RigExecClothWindowUsable(prepared->mesh, prepared->colliders,
                                  window.data(), window.size(), nullptr))
        return false;
    std::vector<float> out(3 * pointCount);
    std::vector<RigExecGpuSolveJob> jobs(1);
    RigExecGpuSolveJob &job = jobs[0];
    job.key = key->Use();
    // The op's prepared rig lives as long as its program, which the key's
    // revision belongs to: its address names the upload.
    job.compiledRigSerial = uint64_t(reinterpret_cast<uintptr_t>(prepared));
    job.mesh = &prepared->mesh;
    job.colliders = &prepared->colliders;
    job.settings = prepared->compiledRig.settings;
    job.frameSeconds = prepared->compiledRig.frameSeconds;
    job.ticks = window.data();
    job.tickCount = window.size();
    job.out = out.data();
    if (!runner(&jobs) || !job.ok)
        return false;
    for (const float value : out)
        if (!std::isfinite(value))
            return false;
    std::memcpy(xyz, out.data(), out.size() * sizeof(float));
    return true;
}

} // namespace rigExec
