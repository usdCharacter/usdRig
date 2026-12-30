// The baked program: construction, accessors and the frame it runs. See
// bakedProgram.h for what it is. Build captures what a frame needs of the
// evaluator once; the pose and geometry halves read the program.
#include "rigExec/internal/weightField.h"
#include "rigExec/api/bakedProgram.h"
#include "rigExec/internal/inputReplay.h"

#include "rigExec/internal/bakedProgramImpl.h"
#include "rigExec/internal/bakedProgramShared.h"
#include "rigExec/internal/bakedBuildAttempt.h"
#include "rigExec/internal/projectorCaptureNotice.h"
#include "rigExec/api/sceneDispatch.h"
#include "rigExec/internal/oracleDispatch.h"
#include "rigExec/internal/bakedSchedule.h"
#include "rigExec/internal/bakedOpGraph.h"
#include "rigExec/internal/crossDomainInputs.h"
#include "rigExec/internal/frameExtraction.h"
#include "rigExec/internal/frozenContextInternal.h"
#include "rigExec/internal/moverGraph.h"
#include "rigExec/api/moverRegistry.h"
#include "rigExec/api/poseFrameReader.h"
#include "rigExec/internal/movers/pathOperation.h"
#include "rigExec/internal/parallel.h"
#include "rigExec/internal/pathText.h"
#include "rigExec/api/rigEvaluator.h"
#include "rigExec/internal/rigEvaluatorInternal.h"
#include "rigExec/api/types.h"

#include "rigExec/api/gfMath.h"
#include "rigExecSchema/schemaTokens.h"

#include "pxr/base/gf/math.h"
#include "pxr/base/tf/getenv.h"
#include "pxr/base/tf/staticTokens.h"
#include "pxr/base/tf/stringUtils.h"
#include "pxr/base/work/dispatcher.h"
#include "pxr/base/work/loops.h"
#include "pxr/base/gf/rotation.h"
#include "pxr/usd/sdf/schema.h"
#include "pxr/usd/sdf/types.h"
#include "pxr/usd/usd/attribute.h"
#include "pxr/usd/usd/attributeQuery.h"
#include "pxr/usd/usd/prim.h"
#include "pxr/usd/usd/relationship.h"
#include "pxr/usd/usd/stage.h"
#include "pxr/usd/usdGeom/metrics.h"
#include "pxr/usd/usdGeom/xformCache.h"
#include "pxr/usd/usdGeom/xformable.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstring>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <numeric>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace rigExec {

using namespace bakedProgramDetail;

// The bake.

RigExecBakedProgram::RigExecBakedProgram(
    _FactoryTag, std::unique_ptr<RigExecBakedProgramImpl> impl)
    : RigExecBakedProgram(std::move(impl))
{
}

RigExecBakedProgram::RigExecBakedProgram(
    std::unique_ptr<RigExecBakedProgramImpl> impl)
    : _impl(std::move(impl)),
      _compiled(std::make_shared<RigExecCompiledProgram>(
          RigExecCompiledProgram::_VersionTag(0), _impl))
{
}

RigExecBakedProgram::~RigExecBakedProgram() = default;

uint64_t
RigExecBakedProgram::GetInstance() const
{
    return _impl->instance;
}

size_t
RigExecBakedProgram::GetProviderCount() const
{
    return _impl->paths.size();
}
std::vector<RigExecBakedProgram::WindowedOpInfo>
RigExecBakedProgram::GetWindowedOps() const
{
    std::vector<WindowedOpInfo> out;
    out.reserve(_impl->windowedOps.size());
    for (const auto &op : _impl->windowedOps) {
        WindowedOpInfo info;
        info.path = op.path;
        info.frames = op.frames;
        info.inner = op.inner;
        info.feedsWindow = op.feedsWindow;
        out.push_back(std::move(info));
    }
    return out;
}
size_t
RigExecBakedProgram::GetWindowedOpCount() const
{
    return _impl->windowedOps.size();
}
void
RigExecBakedProgram::SetWindowRings(const std::vector<RigExecWindowRing> &rings)
{
    ++_impl->runSerial;
    RigExecBakedPlaceWindowRings(_impl.get(), rings);
}
std::vector<RigExecWindowPacketPtr>
RigExecBakedProgram::GetWindowCaptures() const
{
    return _impl->windowCaptures;
}
size_t
RigExecBakedProgram::GetBoundInputCount() const
{
    return _impl->boundInputs;
}
size_t
RigExecBakedProgram::GetVaryingInputCount() const
{
    return _impl->varyingInputs;
}

void
RigExecBakedProgram::ReleaseStageReferences()
{
    _impl->runState = RigExecBakedRunState::Retired;
    _impl->stage.Reset();
}

void
RigExecBakedProgram::ReleaseSceneDescriptors()
{
    _impl->sceneDescriptors.reset();
}

namespace {

bool
_SameFrame(const RigExecPointFrame &a, const RigExecPointFrame &b)
{
    return a.flags == b.flags && a.points == b.points;
}

template <class Equal>
size_t
_CompareDomain(const RigExecFrameReader &reference,
               const RigExecFrameReader &other, RigExecFrameDomain domain,
               const char *what, Equal equal, std::vector<std::string> *lines)
{
    size_t mismatches = 0;
    const size_t count = reference.GetCount(domain);
    for (size_t i = 0; i < count; ++i) {
        const SdfPath &path = reference.GetPath(domain, i);
        size_t j = 0;
        if (!other.FindIndex(domain, path, &j)) {
            lines->push_back(std::string("baked parity: no ") + what + " for " +
                             path.GetString());
            ++mismatches;
        } else if (!equal(i, j)) {
            lines->push_back(std::string("baked parity: ") + what +
                             " differs at " + path.GetString());
            ++mismatches;
        }
    }
    const size_t otherCount = other.GetCount(domain);
    for (size_t j = 0; j < otherCount; ++j) {
        const SdfPath &path = other.GetPath(domain, j);
        if (!reference.Has(domain, path)) {
            lines->push_back(std::string("baked parity: unexpected ") + what +
                             " at " + path.GetString());
            ++mismatches;
        }
    }
    return mismatches;
}

} // namespace

// Exact equality, not a tolerance: the program exists to produce the same
// numbers, so "close" is a failure with extra steps.
size_t
RigExecCompareFrames(const RigExecFrameReader &reference,
                     const RigExecFrameReader &other,
                     std::vector<std::string> *lines)
{
    using D = RigExecFrameDomain;
    bool sameDiagnostics =
        reference.GetDiagnosticCount() == other.GetDiagnosticCount();
    for (size_t i = 0; sameDiagnostics && i < reference.GetDiagnosticCount();
         ++i) {
        sameDiagnostics = reference.GetDiagnostic(i) == other.GetDiagnostic(i);
    }
    size_t mismatches = 0;
    const auto frames = [&](D domain, const char *what) {
        mismatches += _CompareDomain(
            reference, other, domain, what,
            [&](size_t i, size_t j) {
                return _SameFrame(reference.GetPointFrame(domain, i),
                                  other.GetPointFrame(domain, j));
            },
            lines);
    };
    // A set-aside output's matrix holds a NaN: equal bits are equal.
    const auto matrices = [&](D domain, const char *what) {
        mismatches += _CompareDomain(
            reference, other, domain, what,
            [&](size_t i, size_t j) {
                const GfMatrix4d a = reference.GetMatrix(domain, i);
                const GfMatrix4d b = other.GetMatrix(domain, j);
                return a == b ||
                       std::memcmp(a.data(), b.data(), sizeof(a)) == 0;
            },
            lines);
    };
    frames(D::JointFrameBase, "base joint frame");
    frames(D::JointFrameFinal, "final joint frame");
    matrices(D::JointMatrix, "joint matrix");
    frames(D::ControlFrame, "control frame");
    matrices(D::ProviderTransform, "provider transform");
    matrices(D::ProviderBaseTransform, "provider base transform");
    mismatches += _CompareDomain(
        reference, other, D::MovedProperty, "moved property",
        [&](size_t i, size_t j) {
            return reference.GetMovedValue(i) == other.GetMovedValue(j);
        },
        lines);
    mismatches += _CompareDomain(
        reference, other, D::SolverFrames, "solver frames",
        [&](size_t i, size_t j) {
            const size_t n = reference.GetSolverFrameCount(i);
            if (n != other.GetSolverFrameCount(j))
                return false;
            for (size_t k = 0; k < n; ++k)
                if (!_SameFrame(reference.GetSolverFrame(i, k),
                                other.GetSolverFrame(j, k)))
                    return false;
            return true;
        },
        lines);
    // A field is equal iff it weights the same property with the same
    // floats, bit for bit.
    mismatches += _CompareDomain(
        reference, other, D::WeightField, "weight field",
        [&](size_t i, size_t j) {
            return reference.GetWeightFieldTarget(i) ==
                       other.GetWeightFieldTarget(j) &&
                   reference.GetWeightFieldWeights(i) ==
                       other.GetWeightFieldWeights(j);
        },
        lines);
    matrices(D::WeightFrame, "weight frame");
    // Reference results, counters, validity and time are left out: the
    // reference results exist only under cpuReference, which turns the baked
    // path off, and the parity generation publishes the dynamic pose's own.
    if (!sameDiagnostics) {
        lines->push_back("baked parity: diagnostics differ (" +
                         std::to_string(reference.GetDiagnosticCount()) +
                         " vs " + std::to_string(other.GetDiagnosticCount()) +
                         " line(s))");
        ++mismatches;
    }
    return mismatches;
}

void
RigExecComparePoses(const RigExecRigPose &reference,
                    const RigExecRigPose &baked, RigExecRigPose *out)
{
    // `out` may be the reference pose: collect before appending.
    std::vector<std::string> lines;
    const size_t mismatches =
        RigExecCompareFrames(RigExecPoseFrameReader(reference),
                             RigExecPoseFrameReader(baked), &lines);
    out->comparisonMismatches += mismatches;
    for (std::string &line : lines)
        out->diagnostics.push_back(std::move(line));
}

// Interactive overrides.

void
RigExecBakedProgram::BumpProgramStamp()
{
    ++_impl->programStamp;
}

namespace {

// One frame.
// The prologue is here rather than in bakedPose.cpp because it is the one
// part of a frame that calls the evaluator's own private routines; everything
// it produces reaches the two halves through the program.

// The per-source constraint tables Run reads, interned once at load:
// interning takes the token registry's lock.
const std::array<TfToken, 4> kConstraintArrayNames = {
    TfToken(SchemaAttrText::inputsSourceWeights),
    TfToken(SchemaAttrText::inputsTranslationOffsets),
    TfToken(SchemaAttrText::inputsRotationOffsets),
    TfToken(SchemaAttrText::inputsPoleVectorWeights)};

} // namespace

const std::array<TfToken, 4> &
RigExecBakedProgramImpl::ConstraintArrays::Names()
{
    return kConstraintArrayNames;
}

bool
RigExecBakedProgram::Run(UsdTimeCode hostTime, RigExecRigPose *pose)
{
    const UsdTimeCode time = RigExecTimeCodeOf(RigExecTicksOf(hostTime));
    if (_impl->runState == RigExecBakedRunState::Retired) {
        if (pose) {
            pose->diagnostics.push_back("program released: run refused");
        }
        return false;
    }
    RigExecBakedProgramImpl &B = *_impl;
    if (B.inputReplayCapture) {
        RigExecInputReplayObserver::UnsupportedAction(
            "RigExecBakedProgram::Run");
    }
    _lastBail = RigExecBakedBail::None;
    RigExecRigEvaluator &E = *B.evaluator;
    if (E.cpuReference) {
        std::string error;
        if (!RigExecOracleAvailable(&error)) {
            pose->valid = false;
            pose->diagnostics.push_back(std::move(error));
            _lastBail = RigExecBakedBail::Step;
            return false;
        }
    }
    B.recordOpTimings = E.GetOpTimingEnabled();
    if (E.cpuReference) {
        if (!B.oraclePublications)
            B.oraclePublications.emplace();
    } else {
        B.oraclePublications.reset();
        B.oracleWeightInputs.clear();
    }
    RIGEXEC_PROFILE_SCOPE_CAT(*B.profiler, "Baked", "baked");
    RigExecBakedClearRunStamps(&B);
    // Consumed by this run whatever becomes of it.
    const bool fullRunRequested = _fullRunRequested;
    _fullRunRequested = false;

    // Two clock reads per phase, and only when asked: the profiler's scopes
    // take three mutexes apiece and cost more than the prologue they would
    // be measuring, which is why the phase a frame spends its time in was
    // never readable without the tracer distorting it. See
    // RigExecBakedStepTimingRequested, read at Build.
    const bool measuring = B.scheduleStepTiming;
    const auto now = [] {
        return std::chrono::duration<double, std::micro>(
                   std::chrono::steady_clock::now().time_since_epoch())
            .count();
    };
    const double frameBegan = measuring ? now() : 0;
    double phaseMark = frameBegan;
    // This frame's three phases, held here and folded into the program's
    // sums at the one exit that counts a frame: the divisor is incremented
    // there too, and a generation a step hands back or the publication
    // declines must not put a prologue and a region into a numerator whose
    // denominator stood still.
    double prologueUs = 0, regionUs = 0;

    std::string stageInputError;
    const auto stageFrames = [&B, &E, time, inputError = &stageInputError]() {
        B.requiredStageFramesAdmission = RigExecRequiredStageFramesAdmission();
        if (B.xformSlots.empty() && B.nativeSources.empty() &&
            B.deltaBasePaths.empty()) {
            return true;
        }
        UsdGeomXformCache cache(time);
        RigExecBakedStageInputEdit inputs(B);
        bool written = true;
        size_t captured = B.xformSlots.size();
        for (size_t k = 0; k < B.xformSlots.size(); ++k) {
            const size_t slot = size_t(B.xformSlots[k]);
            GfMatrix4d matrix(1.0);
            if (!E._FrameFromXformRelativeToAsset(
                    B.assetRoot, &cache, B.paths[slot], nullptr, &matrix)) {
                B.requiredStageFramesAdmission.admitted = false;
                B.requiredStageFramesAdmission.firstBadTarget = int32_t(k);
                captured = k;
                break;
            }
            written = inputs.XformSeed(k, matrix) && written;
        }
        const bool admitted = B.requiredStageFramesAdmission.admitted;
        for (size_t k = 0; admitted && k < B.deltaBasePaths.size(); ++k) {
            GfMatrix4d matrix(1.0);
            const bool ok = E._FrameFromXformRelativeToAsset(
                B.assetRoot, &cache, B.deltaBasePaths[k], nullptr, &matrix);
            written = inputs.DeltaBase(k, matrix, ok) && written;
        }
        for (size_t k = 0; admitted && k < B.nativeSources.size(); ++k) {
            GfMatrix4d matrix(1.0);
            const bool ok = E._FrameFromXformRelativeToAsset(
                B.assetRoot, &cache, B.nativeSources[k].path, nullptr, &matrix);
            written = inputs.NativeSource(k, matrix, ok) && written;
        }
        if (!inputs.Commit() || !written) {
            *inputError = "the stage frames could not be written as inputs";
            return false;
        }
        for (size_t k = 0; k < captured; ++k) {
            const size_t slot = size_t(B.xformSlots[k]);
            RrMat4r matrix;
            if (!RigExecBakedXformSeed(B, k, &B.base[slot], &matrix)) {
                *inputError = "the stage frames could not be read as inputs";
                return false;
            }
            B.fin[slot] = B.base[slot];
        }
        return admitted;
    };

    // Capture authored arrays only. Their owning Constraint validates and
    // expands neutral defaults after graph readiness has selected the body.
    // A channel is read again only when something that can move its raw
    // read moved (ConstraintArrays::variance); every other one keeps what
    // it holds, which is what the read would answer now. Past value edits
    // alone (GetValueEditsSince) that is a channel one of them names: a raw
    // read reaches its own attribute only.
    const auto constraintArrays = [&B, &E, time, fullRunRequested]() {
        using Arrays = RigExecBakedProgramImpl::ConstraintArrays;
        const uint64_t serial = E.GetStageEditSerial();
        // The value edits since `since`, which the rows mostly share.
        std::vector<SdfPath> edited;
        uint64_t since = serial;
        bool valuesOnly = true;
        for (Arrays &arrays : B.constraintArrays) {
            if (arrays.sampled && arrays.serial != since) {
                since = arrays.serial;
                valuesOnly = E.GetValueEditsSince(since, &edited);
            }
            const bool all = fullRunRequested || !arrays.sampled ||
                             arrays.stamp != B.programStamp || !valuesOnly;
            const bool timeMoved = !arrays.sampled || time != arrays.time;
            const bool defaultMoved =
                timeMoved && (time.IsDefault() || arrays.time.IsDefault());
            for (size_t channel = 0; channel < 4; ++channel) {
                uint8_t &variance = arrays.variance[channel];
                if (all || (!edited.empty() &&
                            std::binary_search(
                                edited.begin(), edited.end(),
                                arrays.attributes[channel].GetPath()))) {
                    // An edit can author time samples where there were none.
                    variance = Arrays::kVarianceUnknown;
                } else if (!timeMoved) {
                    continue;
                } else if (!defaultMoved) {
                    if (variance == Arrays::kVarianceUnknown) {
                        variance = arrays.Varies(channel) ? Arrays::kVaries
                                                          : Arrays::kFixed;
                    }
                    if (variance == Arrays::kFixed) {
                        continue;
                    }
                }
                VtValue value;
                const UsdAttribute &attribute = arrays.attributes[channel];
                if (attribute) {
                    attribute.Get(&value, time);
                }
                arrays.raw[channel] = std::move(value);
                ++B.constraintArrayReads;
            }
            arrays.sampled = true;
            arrays.time = time;
            arrays.stamp = B.programStamp;
            arrays.serial = serial;
        }
    };

    // Serial, always run, and the only part of a frame that may take a lock,
    // read the stage through anything but a pinned query, or touch the pose
    // as it goes. Everything the region needs from outside itself is settled
    // here.
    {
        RIGEXEC_PROFILE_SCOPE_CAT(*B.profiler, "BakedPrologue", "baked");
        // The standing overrides' paths, which gate the path leaves' reads.
        RigExecBakedPrepareOverridePaths(&B);
        // A math mover's inputs are all authored on itself, so its chain owes
        // exec nothing and resolves first: the head tier runs the chains
        // before anything else reads a result.
        B.propertyResults.clear();
        // The geometry-domain constraint deltas are NOT emptied here. They
        // are slots: what a skipped constraint step left is what it would
        // have measured again, and clearing them would make a cone that
        // skips one deform as though no constraint had ever measured a
        // delta. Keeping them across runs the way a slot is kept avoids that.
        B.resolvedInputs->Clear();

        // Upstream values: what moved since the last run marks the leaves
        // it reaches, and the weight field's paths take their values.
        RigExecBakedPlaceUpstream(&B);
        // Interactive overrides are applied before the property chains, as
        // the source boundary requires: a drag on a chain's target is its
        // base, and the chain publishes its own result in the drag's place.
        if (!B.interactiveOverrides->empty()) {
            E._ApplyInteractiveOverridesToResolved(B.resolvedInputs);
        }
        // Every bound input's value at this time, read here, on this
        // thread: nothing after this point reads a binding any other way.
        // A forced run trusts no leaf it holds. The bindings whose walks
        // reach a chain result are read once the chains are published.
        RigExecBakedSampleLeaves(&B, time, fullRunRequested,
                                 RigExecBakedLeafPass::BeforeHead);
        if (B.hasPropertyChains || !B.weightFields.empty() ||
            !B.headLeaves.empty()) {
            RIGEXEC_PROFILE_SCOPE_CAT(*B.profiler, "PropertyChains",
                                      "property");
            // The property revisions, from leaves sampled now. The bake's
            // forced run executes every op, so what it exports is computed
            // at its time; every other run re-runs only what moved, and the
            // publication refills the results and the overlay either way.
            for (auto &object : B.weightObjects) {
                RigExecBakedSamplePathLeaves(&B, &object.fieldLeaves, time,
                                             fullRunRequested);
            }
            RigExecBakedSampleHeadLeaves(&B, time, fullRunRequested);
        }
        RigExecBakedSampleLeaves(&B, time, fullRunRequested,
                                 RigExecBakedLeafPass::ChainRouted);
        if (!_SampleIntervening(&B, time, fullRunRequested)) {
            pose->diagnostics.push_back(
                "the intervening spaces could not be written as inputs");
            _lastBail = RigExecBakedBail::Step;
            return false;
        }
        RigExecBakedSampleSpaces(&B, time, fullRunRequested);

        RigExecBakedRunSolverSources(&B, time);
        if (stageFrames()) {
            constraintArrays();
            RigExecBakedRunGeometryPrologue(&B, time, pose, fullRunRequested);
            // A Range role or group gate rests on a value this run sampled
            // otherwise (an override, an upstream input, a point count): no
            // step runs on it, the pose is untouched, and the owner rebuilds.
            std::string pointCountError;
            if (!RigExecBakedRolesStand(B, &pointCountError)) {
                if (!pointCountError.empty()) {
                    pose->diagnostics.push_back(std::move(pointCountError));
                }
                // The prologue's samples were consumed by no step and the
                // run commits none of its bookkeeping, so a program run
                // again (a held replay) re-reads everything, as after a
                // refused stage-frames run.
                if (B.programStamp == B.lastProgramStamp) {
                    ++B.programStamp;
                }
                _lastBail = RigExecBakedBail::RoleFlip;
                return false;
            }
        } else if (!stageInputError.empty()) {
            pose->diagnostics.push_back(std::move(stageInputError));
            _lastBail = RigExecBakedBail::Step;
            return false;
        }
    }
    if (measuring) {
        const double mark = now();
        prologueUs = mark - phaseMark;
        phaseMark = mark;
    }

    // A run executes the CLOSURE of what the sources say moved, not the whole
    // program. Under RIGEXEC_BAKED_VERIFY_CONES it does both: the cone
    // run's whole answer is shadowed, the state the prologue left is put
    // back, every step runs, and the two are compared. A difference is
    // reported rather than fatal, so a test can assert on the count.
    const bool verifying = RigExecBakedVerifyConesRequested();
    RigExecBakedRunShadow before, after;
    if (verifying) {
        before.Capture(B);
    }
    bool bailed = false;
    {
        RIGEXEC_PROFILE_SCOPE_CAT(*B.profiler, "BakedRegion", "baked");
        // The prologue read what the steps need of the stage.
        bailed = !RigExecRunOffStage(
            [&] { return RigExecBakedRunSteps(&B, time, fullRunRequested); });
    }
    if (measuring) {
        const double mark = now();
        regionUs = mark - phaseMark;
        phaseMark = mark;
    }
    if (verifying) {
        after.Capture(B);
        // What the generation DID, taken before the second pass overwrites
        // it. A verification pass runs everything by construction, so
        // leaving its numbers in place would make every observer -- the run
        // report, GetClustersRunLastGeneration, and so the tests that prove
        // a cone skips anything -- describe the instrument instead of the
        // frame.
        const RigExecBakedRunStatistics coneRun(B);
        const size_t coneClusters = coneRun.closedClusters;
        before.Restore(&B);
        // The second pass is the verifier, not the frame: it is kept out of
        // the per-step accumulators for the same reason the phase marks
        // below skip over it, so that a verified frame's table still says
        // what one frame costs.
        B.measurementSuspended = true;
        const bool bailedFull = !RigExecBakedRunSteps(&B, time, true);
        B.measurementSuspended = false;
        coneRun.Restore(&B);
        std::vector<std::string> differences;
        // A generation both passes stopped publishes nothing: the steps each
        // reached before the stop are no result to compare.
        size_t mismatches =
            bailed && bailedFull ? 0 : after.Compare(B, &differences);
        // Verification must leave the frame's values and memo history intact.
        after.Restore(&B);
        coneRun.Restore(&B);
        if (bailedFull != bailed) {
            ++mismatches;
            differences.push_back(
                "baked cone mismatch: the cone run and the whole program "
                "disagree about giving the generation back");
        }
        bailed = bailedFull;
        pose->comparisonMismatches += mismatches;
        for (std::string &difference : differences) {
            pose->diagnostics.push_back(std::move(difference));
        }
        if (mismatches > 0) {
            // The same wording a real parity disagreement uses, on the same
            // stream, so one regular expression catches both.
            TF_WARN("rigExec: baked parity mismatch: %zu difference(s) "
                    "between the cone run (%zu of %zu cluster(s)) and the "
                    "whole program",
                    mismatches, coneClusters, B.clustering.clusters.size());
        }
        if (measuring) {
            // Charged to no phase at all. The block above ran the whole
            // program a second time and compared two copies of the state;
            // adding that to the epilogue would make the epilogue of a
            // verified frame read several times the epilogue a caller gets.
            phaseMark = now();
        }
    }

    RIGEXEC_PROFILE_SCOPE_CAT(*B.profiler, "BakedEpilogue", "baked");
    {
        RIGEXEC_PROFILE_SCOPE_CAT(*B.profiler, "BakedReplayTimings", "baked");
        RigExecBakedReplayStepTimings(B);
    }
    if (B.scheduleCalibrate) {
        RigExecBakedScheduleCalibrate(&B);
    }
    if (B.scheduleReport) {
        // What the schedule DID, as against what Build predicted it would:
        // the structural half was printed once, at Build, and this is the
        // only half that needs a frame to have happened.
        const std::string report = RigExecBakedScheduleRunReport(B);
        std::fwrite(report.data(), 1, report.size(), stderr);
    }
    if (!B.requiredStageFramesAdmission.admitted) {
        RigExecBakedPublishStageFramesRefusal(&B, pose);
        _lastBail = RigExecBakedBail::StageFrames;
        return false;
    }
    if (bailed) {
        _lastBail = RigExecBakedBail::Step;
        RigExecBakedAppendFailedOpLines(B, &pose->diagnostics);
        pose->valid = false;
        return false;
    }
    if (!RigExecBakedPublishPose(&B, pose)) {
        _lastBail = RigExecBakedBail::Publish;
        pose->valid = false;
        return false;
    }
    {
        RIGEXEC_PROFILE_SCOPE_CAT(*B.profiler, "BakedPublishGeometry", "baked");
        if (!RigExecBakedResolveGpuChains(&B, time, &pose->diagnostics)) {
            _lastBail = RigExecBakedBail::Step;
            pose->valid = false;
            return false;
        }
        RigExecBakedPublishGeometry(&B, pose);
        RigExecBakedPublishOpOutputs(B, pose);
        RigExecBakedAppendCycleDiagnostics(B, pose);
    }
    const bool scalarReferenceValid =
        RigExecBakedRunScalarReference(&B, time, pose);

    pose->executedOpCount = B.opExecution.executed;
    pose->valid = scalarReferenceValid;
    if (measuring) {
        // Counted here, at the one exit that published a pose: a frame that
        // bailed before publish did not run the epilogue this is measuring,
        // and its prologue and region are dropped with it so that every
        // term of the table is divided by the frames that produced it. A
        // cold run the per-step sums left out goes to sums of its own.
        const double epilogueUs = now() - phaseMark;
        if (B.coldRunExcluded) {
            B.coldPrologueUs += prologueUs;
            B.coldRegionUs += regionUs;
            B.coldEpilogueUs += epilogueUs;
            ++B.coldFrames;
        } else {
            B.timedPrologueUs += prologueUs;
            B.timedRegionUs += regionUs;
            B.timedEpilogueUs += epilogueUs;
            ++B.timedFrames;
        }
        RigExecBakedStepTimingReport(&B);
    }
    return true;
}

bool
RigExecBakedProgram::SampleStageFrameSeeds(UsdTimeCode time,
                                           RigExecStageFrameSeeds *seeds,
                                           std::string *error) const
{
    if (!seeds) {
        if (error) {
            *error = "no seeds to sample into";
        }
        return false;
    }
    const RigExecBakedProgramImpl &B = *_impl;
    const RigExecRigEvaluator &E = *B.evaluator;
    // Transport exactly live's successfully sampled prefix and typed refusal.
    // Failed and later target buffers retain their captured values; no stage
    // handles cross the source boundary.
    UsdGeomXformCache cache(time);
    RigExecStageFrameSeeds sampled;
    sampled.xformBase.reserve(B.xformSlots.size());
    for (size_t k = 0; k < B.xformSlots.size(); ++k) {
        RrPointFrame frame;
        RrMat4r matrix;
        if (!RigExecBakedXformSeed(B, k, &frame, &matrix)) {
            if (error)
                *error = "xform slot " + std::to_string(k) +
                         " is no input of the op nodes";
            return false;
        }
        sampled.xformBase.push_back(RigExecToGf(matrix));
    }
    for (size_t k = 0; k < B.xformSlots.size(); ++k) {
        const size_t slot = size_t(B.xformSlots[k]);
        GfMatrix4d matrix(1.0);
        if (!E._FrameFromXformRelativeToAsset(
                B.assetRoot, &cache, B.paths[slot], nullptr, &matrix)) {
            if (sampled.requiredStageFramesAdmission.admitted) {
                sampled.requiredStageFramesAdmission.admitted = false;
                sampled.requiredStageFramesAdmission.firstBadTarget =
                    int32_t(k);
            }
            break;
        }
        sampled.xformBase[k] = matrix;
    }
    sampled.deltaOk.reserve(B.deltaBasePaths.size());
    sampled.deltaBase.reserve(B.deltaBasePaths.size());
    for (size_t k = 0; k < B.deltaBasePaths.size(); ++k) {
        GfMatrix4d matrix(1.0);
        if (sampled.requiredStageFramesAdmission.admitted) {
            sampled.deltaOk.push_back(E._FrameFromXformRelativeToAsset(
                B.assetRoot, &cache, B.deltaBasePaths[k], nullptr, &matrix));
            sampled.deltaBase.push_back(matrix);
        } else {
            bool ok = false;
            RrMat4r real;
            if (!RigExecBakedDeltaBase(B, k, &real, &ok)) {
                if (error)
                    *error = "delta base " + std::to_string(k) +
                             " is no input of the op nodes";
                return false;
            }
            sampled.deltaOk.push_back(ok);
            sampled.deltaBase.push_back(RigExecToGf(real));
        }
    }
    sampled.nativeOk.reserve(B.nativeSources.size());
    sampled.nativeBase.reserve(B.nativeSources.size());
    for (size_t k = 0; k < B.nativeSources.size(); ++k) {
        GfMatrix4d matrix(1.0);
        bool ok = false;
        if (sampled.requiredStageFramesAdmission.admitted)
            ok = E._FrameFromXformRelativeToAsset(
                B.assetRoot, &cache, B.nativeSources[k].path, nullptr, &matrix);
        else {
            RrPointFrame real;
            if (!RigExecBakedNativeFrame(B, k, &real, &ok)) {
                if (error)
                    *error = "native source " + std::to_string(k) +
                             " is no input of the op nodes";
                return false;
            }
            RrMat4r m(1);
            RigExecPointsToMatrix(RigExecIdentityLandmarksT<RrVec3r>(),
                                  real.points, &m);
            matrix = RigExecToGf(m);
        }
        sampled.nativeOk.push_back(ok);
        sampled.nativeBase.push_back(ok ? matrix : GfMatrix4d(1.0));
    }
    sampled.intervening.reserve(B.interveningSlots.size());
    for (size_t k = 0; k < B.interveningSlots.size(); ++k) {
        const size_t slot = size_t(B.interveningSlots[k]);
        GfMatrix4d matrix(1.0);
        RigExecTransformRelativeToAnchor(
            &cache, B.stage->GetPrimAtPath(B.paths[slot].GetParentPath()),
            B.stage->GetPrimAtPath(B.interveningAnchors[k]), &matrix);
        sampled.intervening.push_back(matrix);
    }
    *seeds = sampled;
    return true;
}

size_t
RigExecBakedProgram::GetClusterCount() const
{
    return _impl->clustering.clusters.size();
}

size_t
RigExecBakedProgram::GetClustersRunLastGeneration() const
{
    return _impl->lastClosedClusters;
}

const RigExecBakedProgramImpl &
RigExecBakedProgram::GetStepGraph() const
{
    return *_impl;
}

const RigExecBakedProgramImpl &
RigExecBakedProgramAccess::StepGraph(const RigExecBakedProgram &program)
{
    return program.GetStepGraph();
}

const RigExecCompiledProgram &
RigExecBakedProgram::GetCompiledProgram() const noexcept
{
    return *_compiled;
}

std::shared_ptr<const RigExecCompiledProgram>
RigExecBakedProgram::ShareCompiledProgram() const noexcept
{
    return _compiled;
}

const std::set<SdfPath> &
RigExecBakedProgram::GetExportPinnedPaths() const
{
    return _impl->exportPinnedPaths;
}

UsdTimeCode
RigExecBakedProbeTime(const UsdStageRefPtr &stage)
{
    return _ProbeTime(stage);
}

void
RigExecBakedProgramTesting::SetOpObservers(const RigExecBakedProgram &program,
                                           std::function<void(uint32_t)> before,
                                           std::function<void(uint32_t)> after)
{
    program._impl->opBeforeBody = std::move(before);
    program._impl->opAfterBody = std::move(after);
}

bool
RigExecBakedProgramTesting::CapturePointReads(
    const RigExecBakedProgram &program)
{
    RigExecBakedProgramImpl &B = *program._impl;
    B.pointCaptures.assign(size_t(B.pointBindingCount),
                           RigExecBakedPointCapture());
    B.capturePointReads = !B.scheduleParallel;
    return B.capturePointReads;
}

std::vector<SdfPath>
RigExecBakedProgramTesting::SolverCheckpointsWithoutAnOutput(
    const std::map<SdfPath, std::set<SdfPath>> &snapshots,
    const std::map<SdfPath, std::set<SdfPath>> &solverDependencies,
    const std::map<SdfPath, std::vector<std::pair<SdfPath, int>>> &solverJoints,
    const std::set<SdfPath> &batched)
{
    return _SolverCheckpointsWithoutAnOutput(snapshots, solverDependencies,
                                             solverJoints, batched);
}

} // namespace rigExec
