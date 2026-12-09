// The Metal backend (macOS): ovRig's own renderer, because ovrtx has no macOS
// build and no open-source library offers the same contract on Metal. See
// ovrig/docs/architecture.md, "Metal backend".
//
// Milestone 5 implements it with metal-cpp: a scene store that mirrors the
// ovstage contract (per-attribute shared MTLBuffers written at increasing
// generations), a rasterized interactive mode, a progressive path-traced mode
// on Metal ray-tracing acceleration structures refit per generation, picking
// from a primitive-id target and selection outlines from selection groups.
#include "backend.h"

#include <memory>

namespace ovrig::render {

bool MetalAvailable()
{
    return false;
}

std::unique_ptr<Backend> CreateMetal(const ovrig_render_desc_t &)
{
#if defined(__APPLE__)
    SetLastError("metal backend: not implemented yet (milestone 5)");
#else
    SetLastError("metal backend: macOS only");
#endif
    return nullptr;
}

}  // namespace ovrig::render
