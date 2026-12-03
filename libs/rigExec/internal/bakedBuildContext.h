// The compiled rig's shapes as Build restates them, the scratch every
// per-domain bake function shares, and the per-domain builders. Only the
// build half includes this header, so the run half does not parse it and
// an edit here rebuilds the build files alone.
#ifndef RIGEXEC_BAKED_BUILD_CONTEXT_H
#define RIGEXEC_BAKED_BUILD_CONTEXT_H

#include "rigExec/internal/bakedProgramImpl.h"

PXR_NAMESPACE_USING_DIRECTIVE

namespace rigExec {

// The compiled rig, in terms the program can name.
// RigExecRigEvaluator's compiled structures are private nested types, so only
// bakedProgram.cpp can read them. It restates the parts each domain's bake
// needs as the plain records below and hands those over; the per-domain bake
// functions then depend on the SHAPE of the compiled rig rather than on the
// evaluator, which is what keeps the friendship to one file.

/// One frame constraint of the compiled walk.
struct RigExecBakedConstraintSpec {
    SdfPath moverPath;
    TfToken schemaType;
    SdfPathVector targets;
    /// Per target, whether a read phase asked for its frame as of this
    /// constraint (the evaluator's _nativePhaseCheckpoints membership). A
    /// SingleChainIK names its whole chain here, and the dynamic walk
    /// records every one of them.
    std::vector<char> snapshotTargets;
    /// SingleChainIK: the inferred joint chain, first joint through end, and
    /// the two bindings it resolves beside its sources.
    SdfPathVector ikChain;
    /// Parallel to ikChain: 1 where a pose step BELOW this constraint wrote
    /// that joint, so the chain measures from what that step left.
    std::vector<char> ikRestLive;
    SdfPath effector, effectorXform;
    SdfPathVector poleObjects, poleObjectXforms;
    /// _IkUsesAnimatedTs over the chain, answered where the evaluator's
    /// private state is visible. "autoDetect" resolves against it; the other
    /// two modes ignore it.
    bool ikUsesAnimatedTs = false;
    /// One source path per binding, in the compiled order, and beside it the
    /// plain Xformable the binding reads off the stage when the walk holds
    /// no frame for it (the compiled _FrameSourceBinding::xformPath). Empty
    /// for a RigExec provider, whose frame the walk always has.
    SdfPathVector sources;
    SdfPathVector sourceXforms;
    /// Non-empty when rigExec:moves named <prim>.points: the constraint
    /// writes the GEOMETRY domain and revises no transform.
    SdfPath pointsTarget;
    /// Empty when the aim constraint named no world-up object.
    SdfPath worldUpObject;
    SdfPath worldUpXform;
    /// rigExec:space on a rotation constraint; empty when none is named.
    SdfPath space;
    /// rigExec:blendShear and rigExec:worldUpRotationOnly, compiled.
    bool blendShear = false;
    bool worldUpRotationOnly = false;
    /// rigExec:weightBlend == "radial" (transform-domain matrix mover).
    bool radialBlend = false;
    /// rigExec:weightObject, empty when the constraint binds none.
    SdfPath weightObject;
};

/// One geometry revision of a compiled chain.
struct RigExecBakedRevisionSpec {
    SdfPath moverPath;
    SdfPath target;
    RigExecRevisionOp op = RigExecRevisionOp::Skin;
    RigExecRevisionBinding binding;
    bool transformFinalPhase = false;
    /// rigExec:pointFrame == "posed": the points this cluster moves
    /// were already carried into the rig's posed frame by a skin. See
    /// RigExecClusterInPointFrame.
    bool transformPosedPoints = false;
    bool skinTopologyFixed = false;
    /// Whether a read phase asked for the target's points as of this
    /// revision (the evaluator's _nativePhaseCheckpoints membership).
    bool snapshotAfter = false;
};

/// One geometry chain and the derived targets maintained from its result.
struct RigExecBakedChainSpec {
    SdfPath target;
    std::vector<RigExecBakedRevisionSpec> revisions;
    std::vector<RigExecBakedRevisionSpec> derived;
};

/// One entry of the interleaved solver/constraint walk.
struct RigExecBakedWalkEntry {
    bool solverBatch = false;
    /// Solver batches only: the batch's dependency level, and its solvers in
    /// batch order with the (joint, element) outputs each one publishes.
    size_t level = 0;
    SdfPathVector batchSolvers;
    std::vector<std::vector<std::pair<SdfPath, int>>> solverJoints;
    /// Parallel to solverJoints: whether a read phase asked for that joint's
    /// frame as of that solver (the evaluator's _nativePhaseCheckpoints
    /// membership).
    std::vector<std::vector<char>> solverSnapshotJoints;
    /// Per solver, the joints whose REST is LIVE: a pose step below this
    /// solver in the rig's hierarchical stack already wrote them, so the
    /// solver measures from the frame that step left rather than from the
    /// authored rest. Empty on every rig with no pose step below a
    /// solver that writes one of its joints, which is every shipped rig.
    std::vector<SdfPathVector> solverLiveRestJoints;
    /// Constraints only.
    RigExecBakedConstraintSpec constraint;
};

/// The Build-time scratch every per-domain bake function shares.
///
/// Members shared by every per-domain bake function -- refuse, fold,
/// readToken, targets, bind, slotOf -- so that every domain records the
/// same invalidation facts for the same read.
/// Dropping one of them is how a captured constant stops being invalidated,
/// which is silent until an edit produces a wrong answer.
struct RigExecBakedBuildContext {
    RigExecBakedProgramImpl *program = nullptr;
    UsdStageRefPtr stage;
    /// Where a captured value is read, and where input classification probes
    /// so that a selection cannot depend on the caller's time code.
    UsdTimeCode capture = UsdTimeCode::Default();
    UsdTimeCode probe = UsdTimeCode::Default();
    /// Every property a chain writes; an input resolving through one cannot
    /// be captured.
    std::set<SdfPath> chainTargets;
    /// Each RigExecRibbon's resolved driver-points attribute, restated from
    /// the evaluator's own compiled map (which only Build's file can name).
    std::map<SdfPath, SdfPath> ribbonDriverPoints;
    /// The aggregate solvers no batch runs, in dependency order: a guide-only
    /// RigExecBlendPointFrames may read another one's aggregate, and the
    /// order is what makes the reader run second.
    std::vector<SdfPath> guideOnlySolvers;
    /// Every aggregate solver of the compiled rig, baked or not: a blend input that
    /// names one must already be baked, or the bake is refused.
    std::set<SdfPath> aggregateSolvers;
    std::vector<std::string> *reasons = nullptr;
    bool ok = true;

    /// Records one reason the compiled rig cannot be expressed, and refuses it.
    void Refuse(const std::string &what, const SdfPath &where);
    /// Records \p name as read for its VALUE: an edit rebuilds the program
    /// and an interactive override on it cannot be placed.
    void Fold(const UsdPrim &prim, const TfToken &name);
    /// Records \p name as read for its SHAPE -- whether it is authored at
    /// all. An edit rebuilds; an override, which authors nothing, places.
    void FoldShape(const UsdPrim &prim, const TfToken &name);
    TfToken ReadToken(const UsdPrim &prim, const TfToken &name,
                      const TfToken &fallback);
    /// Fold plus the relationship's targets.
    SdfPathVector Targets(const UsdPrim &prim, const TfToken &name);
    /// The provider slot of \p path, or -1.
    ///
    /// EITHER kind: the table is the ordered union of the exec-seeded
    /// providers and the plain Xformables a constraint targets, and both
    /// kinds are LIVE -- the prologue seeds an xform-derived slot from the
    /// stage and a constraint revises it like any other target. So a
    /// `SlotOf(x) < 0` refusal reads "is no provider slot at all", NOT "is
    /// not a pose provider". A caller that means "publishes
    /// computeRestFrame" or "is composed from avars" must test
    /// slotKind[slot] == FirstFramePose itself, as the solver rest binding does.
    int SlotOf(const SdfPath &path) const;
    /// The RESOLVING half of Bind: reads the stage and decides what the
    /// channel is, recording nothing.
    ///
    /// Every call is a read of the composed stage and of `chainTargets`, so
    /// calls for distinct channels are independent and may run concurrently
    /// -- which is the point: a rig's providers carry about twenty channels
    /// each and resolving them is most of what Build costs. The compile-time
    /// structure digest already reads this stage from its own thread, so
    /// concurrent readers are not a new assumption here.
    ///
    /// The caller must commit every result afterwards: through CommitBind,
    /// ON ONE THREAD and in program order, or through RigExecBakedRecordBind
    /// into a RigExecBakedCommitShard per contiguous chunk of that order,
    /// merged by RigExecBakedMergeCommitShards. Skipping that leaves the
    /// input unregistered -- no override index, nothing in the invalidation
    /// index -- which is a silently wrong program rather than a failure.
    template <class T>
    RigExecBakedInput<T> ResolveBind(const UsdPrim &prim, const TfToken &name,
                                     T fallback, SdfPathVector *walk,
                                     bool sourceValue = false) const;

    /// The RECORDING half: the counters, the invalidation index and the
    /// override index.
    ///
    /// Order-bearing, and that is why it is separate rather than locked.
    /// It hands out `overrideIndex` from a running counter, so the order
    /// these are committed in IS the numbering a program carries. Call it in
    /// the same order the bindings appear in the program and a parallel
    /// resolve produces a bake identical to a serial one, byte for byte;
    /// call it in completion order and the program still works while no two
    /// builds of one rig agree. Large loops commit via shards
    /// (RigExecBakedRecordBind).
    template <class T>
    void CommitBind(const UsdPrim &prim, const TfToken &name,
                    RigExecBakedInput<T> *input, const SdfPathVector &walk);

    /// Binds \p name as a per-frame input, registering it for overrides and
    /// for invalidation. Resolve and commit together, for the call sites
    /// that have no reason to separate them.
    template <class T>
    RigExecBakedInput<T> Bind(const UsdPrim &prim, const TfToken &name,
                              T fallback, bool sourceValue = false);
};

inline void
RigExecBakedBuildContext::FoldShape(const UsdPrim &prim, const TfToken &name)
{
    if (prim) {
        const SdfPath path = prim.GetPath().AppendProperty(name);
        program->rebuild.insert(path);
        program->shapeFolded.insert(path);
        program->named.insert(path);
        program->prims.insert(prim.GetPath());
    }
}

template <class T>
RigExecBakedInput<T>
RigExecBakedBuildContext::Bind(const UsdPrim &prim, const TfToken &name,
                               T fallback, bool sourceValue)
{
    SdfPathVector walk;
    RigExecBakedInput<T> input =
        ResolveBind(prim, name, fallback, &walk, sourceValue);
    CommitBind(prim, name, &input, walk);
    return input;
}

/// Whether \p name is an animation channel a bake reads per frame rather
/// than folding: an `avars:` property (the schema's namespace for what an
/// animator authors) other than the transform channels, which a value edit
/// patches in place (RigExecProgramAvarPatch), and the channels that choose
/// how a frame composes, which are structure.
inline bool
RigExecBakedIsLiveChannel(const TfToken &name)
{
    if (!TfStringStartsWith(name, SchemaNamePrefix::avars)) {
        return false;
    }
    const auto &T = *_bakedImplTokens;
    const TfToken *const notLive[] = {&T.avarsTx,
                                      &T.avarsTy,
                                      &T.avarsTz,
                                      &T.avarsSx,
                                      &T.avarsSy,
                                      &T.avarsSz,
                                      &T.avarsRx,
                                      &T.avarsRy,
                                      &T.avarsRz,
                                      &T.avarsRspin,
                                      &T.avarsUnitScaleFactor,
                                      &T.avarsRotationOrder,
                                      &T.avarsRotationSign,
                                      &T.avarsDefaultSpace};
    for (const TfToken *channel : notLive) {
        if (name == *channel) {
            return false;
        }
    }
    return true;
}

template <class T>
RigExecBakedInput<T>
RigExecBakedBuildContext::ResolveBind(const UsdPrim &prim, const TfToken &name,
                                      T fallback, SdfPathVector *walk,
                                      bool sourceValue) const
{
    RigExecBakedInput<T> input = RigExecBakedBindInput(
        prim, name, fallback, capture, chainTargets, walk);
    // An input that reads an animation channel -- on its head or on any hop
    // of its connection walk -- is read per frame from the start, the way a
    // keyed one is, instead of being folded. Switches, spaces and dials are
    // edited interactively, a folded value moves only by rebaking the
    // program, and every consumer already handles an input that is varying
    // at bind (a keyed channel is one). Decided here, before anything reads
    // `varying` or copies the constant, so no consumer precomputes from a
    // value that can move.
    if (!input.varying && input.head) {
        bool live = RigExecBakedIsLiveChannel(input.head.GetName());
        for (size_t i = 0; walk && !live && i < walk->size(); ++i) {
            const SdfPath &hop = (*walk)[i];
            live = hop.IsPropertyPath() &&
                   RigExecBakedIsLiveChannel(hop.GetNameToken());
        }
        if (live) {
            input.varying = true;
            input.query = UsdAttributeQuery();
            input.resolvedAttr = input.head;
            return input;
        }
    }
    // Only opted-in direct numeric arguments sample ordinary source edits.
    if constexpr (std::is_same_v<T, double> || std::is_same_v<T, GfVec3d>) {
        if (sourceValue && !input.varying && input.head &&
            input.head.GetTypeName().GetType() ==
                (std::is_same_v<T, double> ? SdfValueTypeNames->Double
                                           : SdfValueTypeNames->Double3)
                    .GetType() &&
            walk && walk->size() == 1 &&
            walk->front() == input.head.GetPath() &&
            !input.head.ValueMightBeTimeVarying() &&
            input.head.GetNumTimeSamples() == 0 && !input.head.HasSpline()) {
            input.sourceBacked = true;
            input.sourceFallback = fallback;
            input.query = UsdAttributeQuery(input.head);
        }
    }
    // A selection that moves with the time code is read the long way,
    // through this generation's resolved inputs, rather than through a
    // query pinned to the wrong attribute.
    if (input.varying && input.query.IsValid()) {
        bool viaChain = false, varying = false;
        UsdAttribute atProbe;
        RigExecBakedClassifyInput<T>(prim.GetAttribute(name), probe,
                                     chainTargets, &viaChain, &varying,
                                     &atProbe);
        if (atProbe.GetPath() != input.query.GetAttribute().GetPath()) {
            input.query = UsdAttributeQuery();
            input.resolvedAttr = prim.GetAttribute(name);
        }
    }
    // Splines read via resolved inputs: a pinned query misses spline edits.
    if (input.varying && input.query.IsValid() &&
        input.query.GetAttribute().HasSpline()) {
        input.query = UsdAttributeQuery();
        input.resolvedAttr = prim.GetAttribute(name);
    }
    return input;
}

template <class T>
void
RigExecBakedBuildContext::CommitBind(const UsdPrim &prim, const TfToken &name,
                                     RigExecBakedInput<T> *input,
                                     const SdfPathVector &walk)
{
    RigExecBakedProgramSink sink{program};
    RigExecBakedRecordBind(&sink, prim, name, input, walk);
}

// The per-domain halves of Build and Run.
// Build calls the two builders in program order and Run calls the two
// executors in program order; each pair lives in one file so that a domain's
// bake and its frame path are read side by side.

/// Bakes the interleaved solver/constraint walk into \p ctx's program.
void RigExecBakedBuildWalk(RigExecBakedBuildContext *ctx,
                           const std::vector<RigExecBakedWalkEntry> &walk);

/// Bakes the geometry chains and their derived targets into \p ctx's program.
void
RigExecBakedBuildGeometry(RigExecBakedBuildContext *ctx,
                          const std::vector<RigExecBakedChainSpec> &chains);

/// Binds source and namespace parent anchors to typed provider compose outputs.
bool RigExecBakedBindSpaceSwitchVersions(RigExecBakedProgramImpl *program,
                                         std::string *error = nullptr);

/// Appends the pose half of the program in program order: the compose
/// subtrees, then one Solve and one commit per walk entry, then the
/// rest->pose matrices and the phased-read finals.
void RigExecBakedBuildPoseSteps(RigExecBakedProgramImpl *program);

/// Appends the geometry half: per chain its OpChainTail, then its derived
/// targets' op nodes.
void RigExecBakedBuildGeometrySteps(RigExecBakedProgramImpl *program);
/// The op nodes' steps (bakedOpNodes.cpp), after the geometry steps: what
/// RigExecBakedProgramTesting::SetOpInjector hands, compiled for the
/// schedule, with a run of it. False with the reason when they cannot run.
bool RigExecBakedBuildOpSteps(RigExecBakedProgramImpl *program,
                              std::string *error);

} // namespace rigExec

#endif // RIGEXEC_BAKED_BUILD_CONTEXT_H
