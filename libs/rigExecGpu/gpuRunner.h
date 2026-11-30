#ifndef RIGEXEC_GPU_GPU_RUNNER_H
#define RIGEXEC_GPU_GPU_RUNNER_H

#include "rigExecMath/gpuClothJob.h"
#include "rigExecMath/gpuDeformProgram.h"

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace rigExec {

bool RigExecGpuDeviceAvailable(std::string *description);

size_t RigExecGpuClothSolveCount();

bool RigExecGpuRunDeform(std::vector<RigExecGpuDeformJob> *jobs);

bool RigExecGpuRunCloth(std::vector<RigExecGpuClothJob> *jobs);

void RigExecGpuReleaseKey(uint64_t key);

void RigExecGpuRegisterDeformRunner();

void RigExecGpuRegisterClothRunner();

} // namespace rigExec

#endif
