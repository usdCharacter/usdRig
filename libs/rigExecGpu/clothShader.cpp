#include "rigExecGpu/clothShader.h"

#include "cloth.glsl.h"

namespace rigExec {

const char *
RigExecGpuClothKernelSource()
{
    return kRigExecGpuClothText;
}

} // namespace rigExec
