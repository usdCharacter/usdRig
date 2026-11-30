#include "rigExecGpu/gpuDeformShader.h"

#include "gpuDeformBody.glsl.h"

#include <string>

namespace rigExec {

const char *
RigExecGpuDeformKernelBody()
{
    return kRigExecGpuDeformBodyText;
}

const char *
RigExecGpuDeformStormKernel()
{
    static const std::string kernel =
        std::string(R"GLSL(bool rxPrevious = false;
#define RX_PRECISE
#define RX_OP(i) HdGet_rxOps(i)
#define RX_SF(i) HdGet_rxStaticF(i)
#define RX_SI(i) HdGet_rxStaticI(i)
#define RX_FR(i) (rxPrevious ? HdGet_rxPrevFrame(i) : HdGet_rxFrame(i))
#define RX_OP_COUNT HdGet_rxOpCount()
)GLSL") +
        kRigExecGpuDeformBodyText +
        R"GLSL(
void compute(int index)
{
    vec3 base = HdGet_rxBase(index);
    vec3 p = rxDeform(index, base);
    HdSet_points(index, p);
    rxPrevious = true;
    vec3 q = rxDeform(index, base);
    HdSet_velocities(index, (p - q) * HdGet_rxVelocityScale());
}
)GLSL";
    return kernel.c_str();
}

} // namespace rigExec
