// Private pose implementation contracts.

#ifndef RIGEXEC_RUNTIME_POSE_INTERNAL_H
#define RIGEXEC_RUNTIME_POSE_INTERNAL_H

#include "store.h"
#include "rigExecMath/autoClavicleKernel.h"
#include "rigExecMath/harmonicsKernel.h"
#include "rigExecMath/ikFkMatchKernel.h"
#include "rigExecMath/jointGroupKernel.h"
#include "rigExecMath/realMath.h"
#include "rigExecMath/skeleton2dKernel.h"
#include "rigExecMath/spaceMatchKernel.h"
#include "rigExecMath/poseArithmeticKernel.h"
#include "rigExecRuntime/rbfSolver.h"
#include <array>
#include <cmath>
#include <string>
#include <unordered_map>
#include <vector>

namespace rigExec {

struct RrPoseSolverState;

struct RrPoseScratch;

/// The rest frames the pose scratch holds per slot: the constants until a
/// prologue recomposes the ladder, then what it composed.
const std::vector<RrPointFrame> &RrPoseRestFrames(const RrProgram *program);

namespace runtimePoseDetail {

RrMat4r _RrIdentity();

// std::acos(-RigExecReal(1)) rather than M_PI, as the kernels do.
inline const RigExecReal _RrPi = std::acos(-RigExecReal(1));

RrMat4r _RrComposeAvars(RigExecReal tx, RigExecReal ty, RigExecReal tz,
                        RigExecReal sx, RigExecReal sy, RigExecReal sz,
                        RigExecReal rx, RigExecReal ry, RigExecReal rz,
                        RigExecReal rspin, const std::string &order);

bool _RrLive(const RrProgram *program, const RigExecWireInput &read);

bool _RrLiveSolver(const RrProgram *program, size_t solver, int field);

RrPoseScratch *_RrScratch(RrProgram *program);

RrPointFrame _RrBlendFrames(const RrPointFrame &a, const RrPointFrame &b,
                            const std::array<RrVec3r, 4> &restPoints,
                            RigExecReal weight, bool logScale,
                            const std::array<RrVec3r, 4> *outRestPoints);

// RigExecTransformFrame: every landmark carried by \p space, nothing else.
RrPointFrame _RrTransformFrame(const RrPointFrame &frame, const RrMat4r &space);

// A control's channels as the compose reads them, for the match kernels.
RigExecIkFkMatchChannels _RrMatchChannelsOf(const RrProgram &program,
                                            const RrPoseScratch &scratch,
                                            size_t slot);

} // namespace runtimePoseDetail

// One solver's rest copies the op hosts fall back on where no rest slot or
// live rest stands: the wire solver is the compiled rig half.
struct RrPoseSolverState {
    std::vector<std::array<RrVec3r, 4>> jointRests;
    std::array<std::array<RrVec3r, 4>, 3> ikRests;
    std::vector<std::array<RrVec3r, 4>> splineJointRests;
};

struct RrPoseScratch {
    // The composed ladder and its move-comparison lasts, mirroring the
    // baked program's restM/restPts/restFrames/selfD/parentDinv/rotOrder/
    // posedAuthored(M)/restRoundTrip/defaultRoundTrip tables.
    std::vector<RrMat4r> restM, selfD, parentDinv, posedAuthoredM;
    std::vector<RrMat4r> posedD, parentSpaceM;
    std::vector<char> parentSpaceAuthored;
    std::vector<RrMat4r> restRoundTrip, defaultRoundTrip;
    std::vector<std::array<RrVec3r, 4>> restPts;
    std::vector<RrPointFrame> restFrames;
    std::vector<uint32_t> rotOrder;
    std::vector<char> posedAuthored;
    std::vector<char> noScaleAvars;
    /// avars:rotationSign per slot, packed as RigExecRotationSignMask does.
    std::vector<unsigned char> rotationSign;
    std::vector<RrMat4r> lastRestM, lastSelfD, lastParentDinv;
    std::vector<RrMat4r> lastPosedAuthoredM;
    std::vector<RrMat4r> lastPosedD, lastParentSpaceM;
    std::vector<char> lastParentSpaceAuthored;
    std::vector<unsigned char> lastRotationSign;
    std::vector<char> lastPosedAuthored;
    std::vector<uint32_t> lastRotOrder;
    // A drag stood last run, so this run writes the constant avars back.
    bool avarsDisturbed = false;
    // Solver live rests and per-run elements.
    std::vector<RrPoseSolverState> solvers;
    // A constraint commit's exit flags, written by its constraint step on
    // every run and read by the commit's FrameMatrix steps. Set to 1 at
    // Open and never reset at the head of a run.
    std::vector<char> recordAfter, recordEveryTarget;
    // Constraint envelope scratch, one step's own storage.
    std::vector<std::vector<float>> weightScratch;
    std::vector<std::string> weightError;
    // Geometry-domain constraint deltas (the Matrix revision reads them).
    std::vector<RrMat4r> deltaValues;
    std::vector<char> deltaPresent;
};

} // namespace rigExec

#endif
