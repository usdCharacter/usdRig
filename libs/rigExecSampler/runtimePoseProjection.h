#ifndef RIGEXEC_SAMPLER_RUNTIME_POSE_PROJECTION_H
#define RIGEXEC_SAMPLER_RUNTIME_POSE_PROJECTION_H

#include "rigExec/api/frameReader.h"
#include "rigExecRuntime/runtime.h"

namespace rigExec {
/// The runtime's actual published values as a frame reader; null, with
/// \p error, when a publication cannot be read (an unknown property type, a
/// path published twice). This adapter performs no evaluation, stage read,
/// or transform arithmetic. The caller supplies the sampled time and
/// Execute's success state.
RigExecSharedFrame
RigExecProjectRuntimeFrame(const RigExecRuntimeReader &reader, UsdTimeCode time,
                           bool valid, std::string *error = nullptr);
} // namespace rigExec
#endif
