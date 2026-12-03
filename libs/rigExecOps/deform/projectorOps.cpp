#include "rigExecOps/deform/projectorOps.h"

#include "rigExecOps/authoring.h"
#include "rigExecOps/fieldIo.h"
#include "rigExecOps/internalOps.h"
#include "rigExecOps/opIo.h"
#include "rigExecMath/normalsLayoutKernel.h"
#include "rigExecMath/realConvert.h"
#include "rigExecMath/real.h"
#include "rigExecMath/surfaceProjectorKernel.h"
#include "rigExecSchema/schemaNames.h"

#include <cstdint>
#include <iterator>
#include <string>
#include <vector>

namespace rigExecOps {

RIGEXEC_DEFINE_OP_HANDLE(SurfaceProjector)
RIGEXEC_DEFINE_OP_HANDLE(ShaderDials)

RIGEXEC_DEFINE_PORT_HANDLE(SurfaceProjectorBasePoints)
RIGEXEC_DEFINE_PORT_HANDLE(SurfaceProjectorPoints)
RIGEXEC_DEFINE_PORT_HANDLE(SurfaceProjectorCounts)
RIGEXEC_DEFINE_PORT_HANDLE(SurfaceProjectorIndices)
RIGEXEC_DEFINE_PORT_HANDLE(SurfaceProjectorSourceBase)
RIGEXEC_DEFINE_PORT_HANDLE(SurfaceProjectorSourceFinal)
RIGEXEC_DEFINE_PORT_HANDLE(SurfaceProjectorSourceSpaceBase)
RIGEXEC_DEFINE_PORT_HANDLE(SurfaceProjectorSourceSpaceFinal)
RIGEXEC_DEFINE_PORT_HANDLE(SurfaceProjectorSpaceFinal)
RIGEXEC_DEFINE_PORT_HANDLE(SurfaceProjectorWorldToMesh)
RIGEXEC_DEFINE_PORT_HANDLE(SurfaceProjectorOut)
RIGEXEC_DEFINE_PORT_HANDLE(SurfaceProjectorRayOrigin)
RIGEXEC_DEFINE_PORT_HANDLE(SurfaceProjectorRayDirection)
RIGEXEC_DEFINE_PORT_HANDLE(SurfaceProjectorRayUp)
RIGEXEC_DEFINE_PORT_HANDLE(SurfaceProjectorShaderOffset)
RIGEXEC_DEFINE_PORT_HANDLE(SurfaceProjectorReproject)
RIGEXEC_DEFINE_PORT_HANDLE(SurfaceProjectorResolved)

RIGEXEC_DEFINE_PORT_HANDLE(ShaderDialsDials)
RIGEXEC_DEFINE_PORT_HANDLE(ShaderDialsOut)

namespace {

using rigExec::RigExecOpIo;
using rigExecStd::Mat4d;
using rigExecStd::Mat4r;
using rigExecStd::RigExecArray;
using rigExecStd::Vec3f;
using rigExecStd::Vec3r;
using namespace opIo;
using namespace fieldIo;

// Both of a pair, or neither.
bool
Pair(const Mat4r *a, const Mat4r *b, Mat4r *first, Mat4r *second)
{
    if (!a || !b)
        return false;
    *first = *a;
    *second = *b;
    return true;
}

enum SurfaceProjectorField : uint32_t {
    kRayOrigin,
    kRayDirection,
    kRayUp,
    kShaderOffset,
    kReproject,
    kSourceSpaceNamed,
    kSpaceNamed,
};

/// Instance \p k's ray settings.
SurfaceProjectorPayload
PayloadAt(const rigExec::RigExecOpBatch &batch, size_t k)
{
    SurfaceProjectorPayload p;
    p.rayOrigin = ValueAt<Vec3r>(batch, kRayOrigin, k);
    p.rayDirection = ValueAt<Vec3r>(batch, kRayDirection, k);
    p.rayUp = ValueAt<Vec3r>(batch, kRayUp, k);
    p.shaderOffset = ValueAt<Mat4d>(batch, kShaderOffset, k);
    p.reproject = FlagAt(batch, kReproject, k);
    p.sourceSpaceNamed = FlagAt(batch, kSourceSpaceNamed, k);
    p.spaceNamed = FlagAt(batch, kSpaceNamed, k);
    return p;
}

/// Op state: the surface arrays as the solve reads them, its notes, and
/// the triangulation and normals it keeps between runs.
struct ProjectorState {
    std::vector<Vec3f> basePoints, points;
    std::vector<int> counts, indices;
    std::vector<rigExec::RigExecSurfaceProjectorNote> notes;
    rigExec::RigExecSurfaceKernelCache<Vec3f, Vec3r> cache;
};

template <class T>
const std::vector<T> &
Hold(const RigExecArray<T> &from, std::vector<T> *to)
{
    to->assign(from.begin(), from.end());
    return *to;
}

bool
ProjectorOne(const RigExecOpIo &io, const SurfaceProjectorPayload &p,
             ProjectorState &s, std::string *error)
{
    const Mat4r *sourceBase = In<Mat4r>(io, SurfaceProjectorSourceBase());
    const Mat4r *sourceFinal = In<Mat4r>(io, SurfaceProjectorSourceFinal());
    const Mat4r *spaceBase = In<Mat4r>(io, SurfaceProjectorSourceSpaceBase());
    const Mat4r *spaceFinal = In<Mat4r>(io, SurfaceProjectorSourceSpaceFinal());
    rigExec::RigExecSurfaceProjectorInputs<Mat4r, Vec3r> in;
    in.rayOrigin = InOr(io, SurfaceProjectorRayOrigin(), p.rayOrigin);
    in.rayDirection = InOr(io, SurfaceProjectorRayDirection(), p.rayDirection);
    in.rayUp = InOr(io, SurfaceProjectorRayUp(), p.rayUp);
    const Mat4d offset =
        InOr(io, SurfaceProjectorShaderOffset(), p.shaderOffset);
    in.shaderOffset = rigExec::RigExecConvertMat4<Mat4r>(offset);
    const uint8_t *reproject = In<uint8_t>(io, SurfaceProjectorReproject());
    in.reproject = reproject ? *reproject != 0 : p.reproject;
    const uint32_t resolved = InOr(io, SurfaceProjectorResolved(), uint32_t(7));
    in.sourceBase.SetIdentity();
    in.sourceFinal.SetIdentity();
    in.sourceSpaceBase.SetIdentity();
    in.sourceSpaceFinal.SetIdentity();
    in.hasSource = (resolved & 1) != 0 && Pair(sourceBase, sourceFinal,
                                               &in.sourceBase, &in.sourceFinal);
    in.sourceSpaceNamed = p.sourceSpaceNamed;
    in.hasSourceSpace =
        p.sourceSpaceNamed && (resolved & 2) != 0 &&
        Pair(spaceBase, spaceFinal, &in.sourceSpaceBase, &in.sourceSpaceFinal);
    in.spaceNamed = p.spaceNamed;
    const Mat4r *space = In<Mat4r>(io, SurfaceProjectorSpaceFinal());
    in.hasSpace = p.spaceNamed && (resolved & 4) != 0 && space;
    in.spaceFinal = space ? *space : Mat4r(1.0);
    in.worldToMesh = InOr(io, SurfaceProjectorWorldToMesh(), Mat4r(1.0));

    const auto normals = [](const std::vector<Vec3f> &points,
                            const std::vector<int> &counts,
                            const std::vector<int> &indices) {
        return rigExec::RigExecComputeMeshVertexNormalsKernel(points, counts,
                                                              indices);
    };
    std::vector<rigExec::RigExecSurfaceProjectorNote> &notes = s.notes;
    notes.clear();
    Mat4r solved(1.0);
    Mat4d &out = Out<Mat4d>(io, SurfaceProjectorOut());
    if (rigExec::RigExecSolveSurfaceProjectorNotesT(
            in,
            Hold(*In<Points>(io, SurfaceProjectorBasePoints()), &s.basePoints),
            Hold(*In<Points>(io, SurfaceProjectorPoints()), &s.points),
            Hold(*In<RigExecArray<int>>(io, SurfaceProjectorCounts()),
                 &s.counts),
            Hold(*In<RigExecArray<int>>(io, SurfaceProjectorIndices()),
                 &s.indices),
            normals, &solved, &notes, &s.cache)) {
        out = rigExec::RigExecConvertMat4<Mat4d>(solved);
        return true;
    }
    if (rigExec::RigExecSurfaceProjectorMissed(notes)) {
        out = offset;
        return true;
    }
    std::string why;
    for (const rigExec::RigExecSurfaceProjectorNote &note : notes) {
        const std::string text =
            rigExec::RigExecSurfaceProjectorNoteText(note, std::string());
        why += (why.empty() ? "" : "; ") + text.substr(text.find(": ") + 2);
    }
    return Fail(error, "SurfaceProjector", why);
}

bool
CheckProjector(const rigExec::RigExecOpCheck &check, std::string *error)
{
    if (Fed(check, SurfaceProjectorSourceBase()) !=
            Fed(check, SurfaceProjectorSourceFinal()) ||
        Fed(check, SurfaceProjectorSourceSpaceBase()) !=
            Fed(check, SurfaceProjectorSourceSpaceFinal()))
        return Fail(error, "SurfaceProjector",
                    "a source or source space needs its base and final");
    if (CheckElements(check, SurfaceProjectorBasePoints()) == 0 ||
        CheckElements(check, SurfaceProjectorPoints()) == 0)
        return Fail(error, "SurfaceProjector",
                    "surface has no usable points or topology");
    return true;
}

bool
RunSurfaceProjector(const rigExec::RigExecOpBatch &batch, size_t *failed,
                    std::string *error)
{
    return EachInstance(batch, failed, [&](size_t k) {
        return ProjectorOne(rigExec::RigExecBatchInstance(batch, k),
                            PayloadAt(batch, k),
                            *static_cast<ProjectorState *>(
                                rigExec::RigExecBatchState(batch, k)),
                            error);
    });
}

bool
RunShaderDials(const rigExec::RigExecOpBatch &batch, size_t *failed,
               std::string *)
{
    return EachInstance(batch, failed, [&](size_t k) {
        const RigExecOpIo io = rigExec::RigExecBatchInstance(batch, k);
        Out<Mat4d>(io, ShaderDialsOut()) =
            rigExec::RigExecPackShaderDialsT<Mat4d>(
                ToVector(*In<RigExecArray<double>>(io, ShaderDialsDials())));
        return true;
    });
}

void
ProjectorValues(const void *payload, rigExec::RigExecFieldValues &out)
{
    const auto &p = *static_cast<const SurfaceProjectorPayload *>(payload);
    out.Set(kRayOrigin, p.rayOrigin);
    out.Set(kRayDirection, p.rayDirection);
    out.Set(kRayUp, p.rayUp);
    out.Set(kShaderOffset, p.shaderOffset);
    SetFlag(out, kReproject, p.reproject);
    SetFlag(out, kSourceSpaceNamed, p.sourceSpaceNamed);
    SetFlag(out, kSpaceNamed, p.spaceNamed);
}

const rigExec::RigExecFieldDesc kProjectorFields[] = {
    Value("rayOrigin", rigExecStd::Vec3rType()),
    Value("rayDirection", rigExecStd::Vec3rType()),
    Value("rayUp", rigExecStd::Vec3rType()),
    Value("shaderOffset", rigExecStd::Mat4dType()),
    Flag("reproject"),
    Flag("sourceSpaceNamed"),
    Flag("spaceNamed"),
};

rigExec::RigExecOpDesc
ProjectorDesc(const char *name, const rigExec::RigExecPortDesc *ports,
              size_t portCount, rigExec::RigExecOpBatchFn runBatch)
{
    rigExec::RigExecOpDesc d;
    d.nameSpace = "rig";
    d.name = name;
    d.ports = ports;
    d.portCount = portCount;
    d.runBatch = runBatch;
    d.capabilities = rigExec::kRigExecOpBakeable;
    return d;
}

} // namespace

namespace {

using rigExec::kRigExecPortInput;
using rigExec::kRigExecPortOptional;
using rigExec::kRigExecPortOutput;
constexpr uint32_t kOptional = kRigExecPortInput | kRigExecPortOptional;

const rigExec::RigExecPortDesc kProjectorPorts[] = {
    {&SurfaceProjectorBasePoints(), &rigExecStd::Vec3fArray(),
     kRigExecPortInput, "basePoints"},
    {&SurfaceProjectorPoints(), &rigExecStd::Vec3fArray(), kRigExecPortInput,
     "points"},
    {&SurfaceProjectorCounts(), &rigExecStd::IntArray(), kRigExecPortInput,
     "faceVertexCounts"},
    {&SurfaceProjectorIndices(), &rigExecStd::IntArray(), kRigExecPortInput,
     "faceVertexIndices"},
    {&SurfaceProjectorSourceBase(), &rigExecStd::Mat4rType(), kOptional,
     "sourceBase"},
    {&SurfaceProjectorSourceFinal(), &rigExecStd::Mat4rType(), kOptional,
     "sourceFinal"},
    {&SurfaceProjectorSourceSpaceBase(), &rigExecStd::Mat4rType(), kOptional,
     "sourceSpaceBase"},
    {&SurfaceProjectorSourceSpaceFinal(), &rigExecStd::Mat4rType(), kOptional,
     "sourceSpaceFinal"},
    {&SurfaceProjectorSpaceFinal(), &rigExecStd::Mat4rType(), kOptional,
     "spaceFinal"},
    {&SurfaceProjectorWorldToMesh(), &rigExecStd::Mat4rType(), kOptional,
     "worldToMesh"},
    {&SurfaceProjectorOut(), &rigExecStd::Mat4dType(), kRigExecPortOutput,
     "out"},
    {&SurfaceProjectorRayOrigin(), &rigExecStd::Vec3rType(), kOptional,
     "rayOrigin"},
    {&SurfaceProjectorRayDirection(), &rigExecStd::Vec3rType(), kOptional,
     "rayDirection"},
    {&SurfaceProjectorRayUp(), &rigExecStd::Vec3rType(), kOptional, "rayUp"},
    {&SurfaceProjectorShaderOffset(), &rigExecStd::Mat4dType(), kOptional,
     "shaderOffset"},
    {&SurfaceProjectorReproject(), &rigExecStd::BoolType(), kOptional,
     "reproject"},
    {&SurfaceProjectorResolved(), &rigExecStd::UIntType(), kOptional,
     "resolved"},
};

const rigExec::RigExecPortDesc kDialPorts[] = {
    {&ShaderDialsDials(), &rigExecStd::DoubleArray(), kRigExecPortInput,
     "dials"},
    {&ShaderDialsOut(), &rigExecStd::Mat4dType(), kRigExecPortOutput, "out"},
};

constexpr rigExec::RigExecSchemaInfo kProjectorSchema =
    authoring::HandAuthored(rigExec::SchemaTypeName::RigExecSurfaceProjector);

const rigExec::RigExecOpDesc kProjectorDesc = [] {
    rigExec::RigExecOpDesc d =
        ProjectorDesc("SurfaceProjector", kProjectorPorts,
                      std::size(kProjectorPorts), &RunSurfaceProjector);
    d.payloadFields = kProjectorFields;
    d.payloadFieldCount = std::size(kProjectorFields);
    d.payloadVersion = 1;
    d.payloadValues = &ProjectorValues;
    d.validate = &CheckProjector;
    d.state = StateOf<ProjectorState>();
    d.schema = &kProjectorSchema;
    return d;
}();

const rigExec::RigExecOpDesc kDialDesc = internalOps::WithSchema(
    ProjectorDesc("ShaderDials", kDialPorts, std::size(kDialPorts),
                  &RunShaderDials),
    internalOps::kShaderDials);

} // namespace

void
RegisterProjectorOps(rigExec::RigExecOpRegistrar &registrar)
{
    registrar.Add(SurfaceProjector(), kProjectorDesc);
    registrar.Add(ShaderDials(), kDialDesc);
}

} // namespace rigExecOps
