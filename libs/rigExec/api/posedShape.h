// Sculpting a blend shape on the posed mesh.
//
// An artist moves points of the deformed mesh; the shape stores offsets from
// before the movers that deform it. RigExecPosedShape carries one to the other
// by asking the evaluator: it nudges the sample's offsets along x, y and z,
// evaluates, and keeps how each deformed point answered. The answer holds the
// shape's weight, the envelope, surfaceFrame and every later mover, whichever
// they are, so no mover's math is repeated here.
//
//   Session  once per rig: a private stage over the same layers, with its own
//            evaluator. Compiles the rig, which is all of its cost, or
//            takes a copy of one that is compiled (rigCopy.h).
//   Open     per sample, on a session: finds the sample and its mesh.
//   Measure  at stroke begin: evaluates one pose four times.
//   Solve    per dab: a 3x3 product per point, no evaluation.
//   Refine   at stroke end: evaluates the edited shape, corrects it and
//            reports how far the deformed mesh is from the sculpt.
//   Update   once the edit is authored: one evaluation, for the next stroke.
//
// Several samples of one mesh sculpt as one: each gets the same offsets, and
// together they put the mesh where it was drawn. An offset d on samples that
// the pose uses w1, w2, ... of moves the mesh by what w1 d + w2 d + ... does,
// so one that is off gets d too and it shows in the poses it fires in. All of
// it costs the evaluations one sample costs.
//
// The source stage is never authored: trial offsets live on the private
// stage's session layer, and only while a call runs. Edits of the source stage
// reach the private one by themselves, through the layers the two share.
//
// Threads: a session and the shapes on it take one call at a time, from any
// thread. A call reads the layers it shares with the source stage, so no other
// thread may edit those, or the source stage's mutes and load rules, while one
// runs. Reading and evaluating the source stage meanwhile is fine. An edit of
// the source stage sends notices to the session, on the editing thread: it
// counts as a call. Only Solve and GetPosedPoints may run beside others.
#ifndef RIGEXEC_POSED_SHAPE_H
#define RIGEXEC_POSED_SHAPE_H

#include "pxr/base/gf/vec3f.h"
#include "pxr/base/vt/value.h"
#include "pxr/pxr.h"
#include "pxr/usd/sdf/path.h"
#include "pxr/usd/usd/stage.h"
#include "pxr/usd/usd/timeCode.h"

#include <cstddef>
#include <memory>
#include <string>
#include <utility>
#include <vector>

PXR_NAMESPACE_USING_DIRECTIVE

namespace rigExec {

class RigExecRigCopy;
class RigExecRoomRefill;

/// Offsets on some points of a mesh, parallel arrays without repeats.
struct RigExecPointOffsets {
    std::vector<int> indices;
    std::vector<GfVec3f> offsets;
};

/// The pose a sculpt happens in.
struct RigExecSculptPose {
    UsdTimeCode time = UsdTimeCode::Default();
    /// Unauthored attribute values standing on the rig: a control being
    /// dragged, a shape weight held on while sculpting. The weight of a shape
    /// that is sculpted is held at its value whatever revises it, as that of a
    /// combination is (RigExecRigEvaluator::GetHoldOverrides).
    std::vector<std::pair<SdfPath, VtValue>> overrides;
};

struct RigExecPosedMeasureOptions {
    /// Points to measure, or every point when empty.
    std::vector<int> points;
    /// Refuse when less than this share of an offset reaches the mesh: the
    /// shape would need offsets that many times larger than the sculpt. A
    /// point that answers less than this share of the median one in some
    /// direction has its offsets held back there.
    float minimumEffect = 0.05f;
    /// A point is singular when its weakest direction answers less than this
    /// share of its strongest.
    float singularRatio = 1e-3f;
};

struct RigExecPosedMeasure {
    bool ok = false;
    /// Why the pose cannot be sculpted; empty when ok.
    std::string reason;
    /// The share of an offset that reaches the mesh, at the median of the
    /// points that answer at all: a weight may mask the others.
    float effect = 0.0f;
    /// How much of each sample's offsets its shape adds in this pose, in the
    /// order of GetSamples: at weight 0.75 between samples at 0.5 and 1, half
    /// of each; 0 for a shape that is off. The mover's own weights and later
    /// movers are not in it.
    std::vector<float> shares;
    size_t pointCount = 0;
    /// Measured points no offset can move as asked, in point order.
    std::vector<int> singular;
    /// Measured points whose offsets are held back, in point order: following
    /// the sculpt all the way would take offsets out of all proportion.
    std::vector<int> limited;
    /// Memory the measurement holds until the next one.
    size_t bytes = 0;
    /// How long it took.
    double seconds = 0.0;
};

struct RigExecPosedRefineOptions {
    int maxIterations = 4;
    /// Stop when no edited point is farther than this from the sculpt.
    float tolerance = 1e-4f;
};

struct RigExecPosedResidual {
    bool ok = false;
    std::string reason;
    /// The offsets to add to every sample, from the closest iteration.
    RigExecPointOffsets offsets;
    /// Edited points that could not follow, in point order: the singular ones,
    /// and those held back that stay short of the sculpt.
    std::vector<int> unreached;
    /// Distance from the sculpt over the edited points that are neither
    /// singular nor held back.
    float maxError = 0.0f;
    float rmsError = 0.0f;
    /// maxError of the offsets Solve gives, before any correction.
    float firstMaxError = 0.0f;
    /// The farthest any other point moved. Not zero when a later mover
    /// spreads an offset to its neighbors.
    float spill = 0.0f;
    int evaluations = 0;
    /// Edited points left out as singular or unmeasured.
    size_t skipped = 0;
};

/// A rig held open to sculpt any sample of any shape of it.
class RigExecSculptSession {
    struct _Impl;
    /// Only Open makes one.
    struct _Key {
        explicit _Key(int)
        {
        }
    };

public:
    /// Opens \p rig, compiles it and evaluates it once. Null, with \p reason,
    /// when it does not compile. Slow on a large rig: call it ahead of time,
    /// on another thread, under the rules above.
    static std::shared_ptr<RigExecSculptSession>
    Open(const UsdStagePtr &stage, const SdfPath &rig, std::string *reason);
    /// The same without the compile, from a copy of the rig that an evaluator
    /// of \p stage with edit room holds compiled (rigCopy.h). Null, with
    /// \p reason, when \p copy no longer stands: copy again.
    ///
    /// Either may be stopped (stageReading.h). It has then let go of both
    /// stages by the time the exception leaves it, and what it had made is
    /// destroyed on another thread.
    static std::shared_ptr<RigExecSculptSession>
    Open(const UsdStagePtr &stage, const SdfPath &rig,
         const std::shared_ptr<RigExecRigCopy> &copy, std::string *reason);
    RigExecSculptSession(_Key, std::unique_ptr<_Impl> impl);
    ~RigExecSculptSession();

    /// Takes in what was edited since the last call. The shapes do so on their
    /// own; this is to have it done ahead of time, as an edit that adds or
    /// removes prims compiles the rig again. False, with \p reason, when the
    /// rig does not evaluate.
    bool Prepare(std::string *reason = nullptr);

    UsdStagePtr GetStage() const;
    const SdfPath &GetRigPath() const;
    /// How many times the rig was compiled into a program.
    size_t GetBuildCount() const;
    /// Why the last edit of the rig's shapes was compiled and not taken up as
    /// the program stands (RigExecRigEvaluator::GetSpliceRefusal).
    const std::string &GetSpliceRefusal() const;

    /// Makes the edit room of the session's program anew while no one edits
    /// (roomRefill.h). It reads the stage's layers, so it is stopped before
    /// anything writes to them; what the session itself writes stops it.
    RigExecRoomRefill &GetRoomRefill() const;

    /// Lets go of the source stage and closes the private one, for an owner
    /// that closes a stage under a lock. It counts as a call, and is the last:
    /// the session and the shapes on it can then only be destroyed, on any
    /// thread, while others write the same layers. Destroying a session
    /// without it is a call like the others, and a long one on a large rig.
    ///
    /// It waits for a room refill to let go of the stage. To have that over
    /// before the lock is taken, call GetRoomRefill().Cancel() and wait until
    /// IsRunning() is false or IsReady() true: none of them needs the lock,
    /// but the layers stand still until ReleaseStage returns.
    void ReleaseStage();

private:
    friend class RigExecPosedShape;
    std::unique_ptr<_Impl> _impl;
};

class RigExecPosedShape {
    struct _Impl;
    /// Only Open makes one.
    struct _Key {
        explicit _Key(int)
        {
        }
    };

public:
    /// Opens \p sample, a RigExecBlendSample of a shape on a mover under the
    /// session's rig. Null, with \p reason, when it cannot be edited. Several
    /// may stand on one session, each with its own measurement.
    static std::unique_ptr<RigExecPosedShape>
    Open(const std::shared_ptr<RigExecSculptSession> &session,
         const SdfPath &sample, std::string *reason);
    /// Opens samples that move one mesh, on whichever movers, to be sculpted
    /// together. The first is the lead: what the measurement's refusals name.
    /// One that cannot be edited, moves another mesh or repeats is left out,
    /// with the reason in \p refused. Null when none is left. Samples that
    /// share their offsets are written once.
    static std::unique_ptr<RigExecPosedShape>
    Open(const std::shared_ptr<RigExecSculptSession> &session,
         const SdfPathVector &samples, std::string *reason,
         std::vector<std::pair<SdfPath, std::string>> *refused = nullptr);
    /// The same on a session of its own, which compiles the rig.
    static std::unique_ptr<RigExecPosedShape> Open(const UsdStagePtr &stage,
                                                   const SdfPath &rig,
                                                   const SdfPath &sample,
                                                   std::string *reason);
    RigExecPosedShape(_Key, std::unique_ptr<_Impl> impl);
    ~RigExecPosedShape();

    /// The samples that are open, the lead first.
    const SdfPathVector &GetSamples() const;

    /// Measures the sample's effect at \p pose, in place of the last pose.
    /// Finds the sample's shape and mesh again, as edits may have moved them.
    /// Several samples move together here, so the effect is of all of them.
    RigExecPosedMeasure Measure(const RigExecSculptPose &pose,
                                const RigExecPosedMeasureOptions &options = {});

    /// Evaluates the measured pose again once an edit to the shape is authored
    /// on the source stage. Keeps the measurement, so the next stroke in the
    /// same pose needs no Measure. False when nothing is measured, the rig no
    /// longer evaluates to the same points, or another edit changed how they
    /// answer an offset: then Measure again.
    bool Update();

    /// The deformed mesh at the measured pose, as the rig publishes it.
    const std::vector<GfVec3f> &GetPosedPoints() const;

    /// The offset that moves deformed point \p point by \p delta. False for a
    /// singular or unmeasured point. Safe from several threads at once.
    bool Solve(int point, const GfVec3f &delta, GfVec3f *offset) const;

    /// Solve over many points; singular and unmeasured ones are left out.
    RigExecPointOffsets Solve(const RigExecPointOffsets &posedDeltas) const;

    /// The deformed mesh at the measured pose with every offset of the samples
    /// multiplied by \p factor: how it would look, with nothing authored. One
    /// evaluation, or none after PrepareScaled where that found the points to
    /// move in a line. False, with \p reason, when nothing is measured or the
    /// rig does not evaluate.
    bool EvaluateScaled(float factor, std::vector<GfVec3f> *points,
                        std::string *reason = nullptr);

    /// Evaluates the offsets at none and twice their length. If every point
    /// stands halfway between the two as it is now, to 1e-5 of the mesh's
    /// size, EvaluateScaled places it on that line for a factor from 0 to 2,
    /// and evaluates only beyond. A rig that bends the way of a point, such as
    /// one with a delta mush, is evaluated for each. Lasts until the source
    /// stage is edited or the pose is measured or updated. False when nothing
    /// is measured or the rig does not evaluate.
    bool PrepareScaled();
    /// Whether PrepareScaled has nothing more to do, also after it failed.
    bool IsScaledPrepared() const;

    /// Solves \p posedDeltas, evaluates the sample with the result added and
    /// corrects it. The offsets are for each of the samples alike. Nothing is
    /// authored on the source stage. Refused when an
    /// edit since the measurement changed the pose: then Measure again.
    RigExecPosedResidual Refine(const RigExecPointOffsets &posedDeltas,
                                const RigExecPosedRefineOptions &options = {});

private:
    std::unique_ptr<_Impl> _impl;
};

} // namespace rigExec

#endif // RIGEXEC_POSED_SHAPE_H
