// .rigexec baking.
#include "rigExecBake/bake.h"
#include "rigExecBake/computedCapture.h"
#include "rigExecBake/opGraph.h"
#include "rigExecBake/pathTable.h"
#include "rigExecBake/revisionReads.h"
#include "rigExecBake/serialize.h"
#include "rigExecBake/staticCapture.h"
#include "rigExec/internal/bakedProgramImpl.h"
#include "rigExec/api/moverRegistry.h"
#include "rigExec/api/poseFrameReader.h"
#include "rigExec/api/rigEvaluator.h"
#include "rigExec/api/ticks.h"
#include "rigExecBinary/format.h"
#include "rigExecBinary/manifest.h"
#include "rigExecBinary/generated/presentation_generated.h"

#include "pxr/base/vt/array.h"
#include "pxr/usd/sdf/path.h"
#include "pxr/usd/usd/attribute.h"
#include "pxr/usd/usd/stage.h"
#include "pxr/usd/usd/timeCode.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <set>
#include <utility>

PXR_NAMESPACE_USING_DIRECTIVE

namespace rigExec {
namespace {

// %.17g round-trips a double, the same canonical form rigExecPose --pose-out
// writes.
std::string
_FormatDouble(double value, char *buffer, size_t size)
{
    std::snprintf(buffer, size, "%.17g", value);
    return std::string(buffer);
}

// Adds to \p paths the input each control of \p bytes names, when \p bytes
// is a REXP buffer that verifies; adds nothing otherwise, and
// _VerifyPresentation reports that buffer after the capture.
void
_PresentationInputPaths(const std::vector<uint8_t> &bytes,
                        std::set<SdfPath> *paths)
{
    if (bytes.empty() || bytes.size() >= FLATBUFFERS_MAX_BUFFER_SIZE) {
        return;
    }
    flatbuffers::Verifier verifier(bytes.data(), bytes.size());
    if (!fb::VerifyPresentationBuffer(verifier)) {
        return;
    }
    const fb::Presentation *presentation = fb::GetPresentation(bytes.data());
    if (!presentation->controls()) {
        return;
    }
    for (const fb::PresentationControl *control : *presentation->controls()) {
        // A name that is no path is no listed input either, which
        // _VerifyPresentation reports.
        const std::string input = control->input()->str();
        if (SdfPath::IsValidPathString(input)) {
            paths->insert(SdfPath(input));
        }
    }
}

// A REXP buffer that verifies, every control naming one of \p listed
// (ascending). The bytes are embedded unchanged; nothing here reads more of
// them than the controls' inputs.
bool
_VerifyPresentation(const std::vector<uint8_t> &bytes,
                    const std::vector<std::string> &listed, std::string *error)
{
    if (bytes.size() >= FLATBUFFERS_MAX_BUFFER_SIZE) {
        *error = "the presentation is past the FlatBuffers size limit";
        return false;
    }
    flatbuffers::Verifier verifier(bytes.data(), bytes.size());
    if (!fb::VerifyPresentationBuffer(verifier)) {
        *error = "the presentation is not a valid REXP buffer";
        return false;
    }
    const fb::Presentation *presentation = fb::GetPresentation(bytes.data());
    if (!presentation->controls()) {
        return true;
    }
    for (const fb::PresentationControl *control : *presentation->controls()) {
        // Both fields are required, so the verifier saw them present.
        const std::string input = control->input()->str();
        if (!std::binary_search(listed.begin(), listed.end(), input)) {
            *error = "presentation control " + control->name()->str() +
                     " names " + input + ", which is not a listed input";
            return false;
        }
    }
    return true;
}

} // namespace

bool
RigExecBakeToBinary(RigExecRigEvaluator &evaluator, const RigExecBakeOpts &opts,
                    RigExecBakeResult *result, std::string *error)
{
    auto Fail = [&](const std::string &what) {
        if (error) {
            *error = what;
        }
        return false;
    };
    if (!result) {
        return Fail("no result to bake into");
    }
    if (std::isinf(opts.time)) {
        return Fail("the bake time must be finite");
    }
    // The file's program is the export build: a Range skin or a group gate
    // rests only on reads the file holds as constants (private slots), never
    // on one it must leave listed -- an admitted upstream input or an input
    // the presentation names. Compile builds the program at its tail, so the
    // role mode and the upstream suspension stand before it and that one
    // build is the export build. The guards restore the evaluator on every
    // return, and its next Evaluate rebuilds in Live mode.
    const std::vector<SdfPath> upstream = evaluator.GetUpstreamInputPaths();
    std::set<SdfPath> keep(upstream.begin(), upstream.end());
    _PresentationInputPaths(opts.presentation, &keep);
    RigExecScopedBakedRoleMode roles(evaluator, RigExecBakedRoleMode::Export,
                                     std::move(keep));
    RigExecScopedUpstreamSuspension suspension(evaluator);
    std::vector<std::string> compileErrors;
    if (!evaluator.Compile(&compileErrors)) {
        std::string joined = "compile failed";
        for (const std::string &message : compileErrors) {
            joined += "\n  " + message;
        }
        return Fail(joined);
    }
    // A bake is of the program: a compiled rig it cannot express fails HERE,
    // naming the feature, rather than baking dynamic numbers into a file
    // whose reader promises program semantics.
    std::vector<std::string> reasons;
    if (!evaluator.IsBakeable(&reasons)) {
        std::string joined = "compiled rig is not bakeable";
        for (const std::string &reason : reasons) {
            joined += "\n  " + reason;
        }
        return Fail(joined);
    }
    // A bake is of the authored compiled rig: a held drag would print its value
    // into the defaults.
    if (evaluator.HasInteractiveOverrides()) {
        return Fail("cannot bake with interactive overrides standing");
    }
    const RigExecBakedProgram *standing = evaluator.GetBakedProgram();
    if (!standing) {
        return Fail("no baked program standing to capture from");
    }
    const double bakeTime =
        std::isnan(opts.time)
            ? RigExecBakedProbeTime(
                  rigExec::RigExecBakedProgramAccess::StepGraph(*standing)
                      .stage)
                  .GetValue()
            : opts.time;
    char number[32];
    const RigExecTicksResult bakeTicks = RigExecTicksFromTimeCode(bakeTime);
    if (bakeTicks.conversion != RigExecTicksConversion::Exact) {
        return Fail("bake time " +
                    _FormatDouble(bakeTime, number, sizeof(number)) +
                    " is not a whole tick (705600 per time code)");
    }
    std::string why;
    const size_t bakedBefore = evaluator.GetBakedGenerationCount();
    // The one run reads every step's inputs, so the static data it leaves
    // behind is complete whatever the closure would have skipped.
    standing->RequestFullRun();
    const RigExecRigPose pose = evaluator.Evaluate(UsdTimeCode(bakeTime));
    if (evaluator.GetBakedProgram() != standing) {
        return Fail("the program rebuilt during the bake run at time " +
                    _FormatDouble(bakeTime, number, sizeof(number)));
    }
    if (!RigExecPoseFrameReader(pose).IsValid()) {
        return Fail("invalid generation at time " +
                    _FormatDouble(bakeTime, number, sizeof(number)));
    }
    // The IsBakeable gate above is necessary but not sufficient: an
    // within the compiled rig refusal the reasons do not name -- an override the program
    // cannot place, or a Run that handed the generation back -- still
    // answers dynamically. The generation count is what catches those, the
    // same accounting rigExecPose --require-baked performs.
    if (evaluator.GetBakedGenerationCount() - bakedBefore != 1) {
        return Fail("the bake run did not come from the baked program");
    }
    const RigExecBakedProgramImpl &program =
        rigExec::RigExecBakedProgramAccess::StepGraph(*standing);

    // The input list, from the standing program: the slots every read
    // takes, with their values at the bake time as the defaults, every read
    // in its table field, and the facts the weight field needs. Facts of an
    // animated attribute hold their value at the bake time, which
    // RigExecBakeStaticReport names. Paths and tokens intern in the order
    // this visits them, then the tables', so two bakes write the same ids.
    RigExecBakePathTable paths;
    RigExecBakeComputedCapture inputs(evaluator, bakeTime, &paths, &why);
    if (!inputs.Valid()) {
        return Fail(why);
    }
    const auto &listed = inputs.GetListedInputNames();
    std::vector<std::string> upstreamNames;
    upstreamNames.reserve(upstream.size());
    for (const SdfPath &path : upstream) {
        const std::string name = path.GetString();
        if (!std::binary_search(listed.begin(), listed.end(), name)) {
            return Fail("upstream input " + name +
                        " is admitted but has no input slot");
        }
        upstreamNames.push_back(name);
    }
    std::sort(upstreamNames.begin(), upstreamNames.end());
    if (!opts.presentation.empty() &&
        !_VerifyPresentation(opts.presentation, inputs.GetListedInputNames(),
                             &why)) {
        return Fail(why);
    }

    // The file of the program and its run: the tables, the static data the
    // run left, the plugin movers, then the root's fields. The path reads
    // are every key the assembly's enumeration lists, so an input set on
    // the file that takes another branch reads the stage's data there. It
    // is written only if it validates, and kept only if it opens again.
    std::vector<RigExecBakeRevisionRead> enumerated;
    RigExecBakeEnumerateProgramReads(program, bakeTime, &enumerated);
    fb::RigExecWireFile file;
    RigExecBakePools pools;
    if (!RigExecBakeFillFile(program, inputs.GetInputs(), &paths, &pools, &file,
                             &why) ||
        !RigExecBakeCaptureStatics(program, bakeTime, inputs.GetInputs(),
                                   enumerated, &paths, &pools, &file, &why)) {
        return Fail("cannot build the .rigexec file: " + why);
    }
    file.formatVersion = RigExecFormatVersion;
    file.manifest = RigExecManifestBuild(RigExecManifestCurrent());
    if (!RigExecBakeOpGraph(program, &file, &why))
        return Fail("cannot build the .rigexec file: " + why);
    file.rig = paths.Path(evaluator.GetRigPath());
    file.bakeTime = bakeTicks.ticks;
    file.compileDiagnostics = compileErrors;
    file.presentation = opts.presentation;
    paths.MoveInto(&file);
    pools.MoveInto(&file);
    std::vector<uint8_t> bytes;
    if (!RigExecFormatWrite(file, &bytes, &why,
                            opts.raw ? RigExecFormatPacking::Raw
                                     : RigExecFormatPacking::Transport)) {
        return Fail("cannot write the .rigexec file: " + why);
    }
    if (!opts.raw) {
        std::unique_ptr<fb::RigExecWireFile> reopened;
        if (!RigExecFormatOpen(bytes.data(), bytes.size(), &reopened, &why)) {
            return Fail("the written .rigexec file does not open: " + why);
        }
    }
    std::set<std::pair<SdfPath, bool>> keys;
    for (const RigExecBakeRevisionRead &read : enumerated) {
        keys.emplace(read.path, read.rest);
    }
    result->bytes = std::move(bytes);
    result->upstreamInputs = std::move(upstreamNames);
    result->pathReadsWritten = file.geometry->pathReads.size();
    result->pathReadsEnumerated = keys.size();
    return true;
}

} // namespace rigExec
