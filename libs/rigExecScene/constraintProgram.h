#ifndef RIGEXEC_GRAPH_CONSTRAINT_PROGRAM_H
#define RIGEXEC_GRAPH_CONSTRAINT_PROGRAM_H
#include "rigExec/api/gfSolvers.h"
#include "rigExec/api/gfSingleChainIk.h"
namespace rigExec {
/// IkFkMatch revises several controls from frames and channels the pose walk
/// reads itself (ikFkMatchKernel.h); it has no single-frame kernel here.
/// Harmonics reads its own history window (harmonicsKernel.h), which only
/// the pose walk holds; it has no single-frame kernel either.
enum class RigExecConstraintKind {
    Position,
    Rotation,
    Scale,
    Parent,
    Aim,
    SingleChainIk,
    IkFkMatch,
    Harmonics
};
/// Detached constraint parameters. Carry pointers in parameter structs must
/// remain null; the current graph input owns the explicitly named carry.
struct RigExecConstraintRecord {
    RigExecConstraintKind kind = RigExecConstraintKind::Position;
    RigExecPositionConstraintParams position;
    RigExecRotationConstraintParams rotation;
    RigExecScaleConstraintParams scale;
    RigExecParentConstraintParams parent;
    RigExecAimConstraintParams aim;
    RigExecSingleChainIkParams singleChain;
};
struct RigExecConstraintInputs {
    RigExecPointFrame incoming;
    std::vector<RigExecConstraintSource> sources;
    std::optional<GfMatrix4d> carry;
    GfVec3d aimTarget{0, 0, 0};
    std::vector<RigExecPointFrame> chain;
    RigExecPointFrame effector;
    std::optional<RigExecPointFrame> worldUp;
    std::vector<RigExecPointFrame> poleObjects;
};
struct RigExecConstraintResult {
    RigExecPointFrame frame;
    std::vector<RigExecPointFrame> chain;
};
/// Dispatches existing production kernels without stage/schema/query handles.
/// Domain binding/defaulting precedes this call; kernel guards are preserved.
bool RigExecConstraintFrameUsable(const RigExecPointFrame &);
bool RigExecRunConstraint(const RigExecConstraintRecord &,
                          const RigExecConstraintInputs &,
                          RigExecConstraintResult *,
                          std::string *error = nullptr);
} // namespace rigExec
#endif
