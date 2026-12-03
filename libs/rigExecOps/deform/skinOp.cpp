#include "rigExecOps/deform/skinOp.h"

#include "rigExecMath/real.h"
#include "rigExecMath/skinAcceptance.h"
#include "rigExecMath/skinKernel.h"
#include "rigExecOps/deform/weightPacket.h"
#include "rigExecOps/authoring.h"
#include "rigExecOps/fieldIo.h"
#include "rigExecOps/internalOps.h"
#include "rigExecOps/opIo.h"
#include "rigExecMath/dualQuatMath.h"
#include "rigExecSchema/schemaNames.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <iterator>
#include <string>
#include <unordered_map>
#include <vector>

namespace rigExecOps {

RIGEXEC_DEFINE_OP_HANDLE(Skin)

RIGEXEC_DEFINE_PORT_HANDLE(SkinPoints)
RIGEXEC_DEFINE_PORT_HANDLE(SkinTransforms)
RIGEXEC_DEFINE_PORT_HANDLE(SkinIndices)
RIGEXEC_DEFINE_PORT_HANDLE(SkinWeights)
RIGEXEC_DEFINE_PORT_HANDLE(SkinEnvelope)
RIGEXEC_DEFINE_PORT_HANDLE(SkinOut)
RIGEXEC_DEFINE_PORT_HANDLE(SkinJoints)
RIGEXEC_DEFINE_PORT_HANDLE(SkinJointsReal)
RIGEXEC_DEFINE_PORT_HANDLE(SkinJointsDual)
RIGEXEC_DEFINE_PORT_HANDLE(SkinJointsStretch)
RIGEXEC_DEFINE_PORT_HANDLE(SkinJointsRigid)
RIGEXEC_DEFINE_PORT_HANDLE(SkinEnabled)
RIGEXEC_DEFINE_PORT_HANDLE(SkinDefaultWeight)
RIGEXEC_DEFINE_PORT_HANDLE(SkinPacket)
RIGEXEC_DEFINE_PORT_HANDLE(SkinWritten)
RIGEXEC_DEFINE_PORT_HANDLE(SkinMethodIn)
RIGEXEC_DEFINE_PORT_HANDLE(SkinElementSize)
RIGEXEC_DEFINE_PORT_HANDLE(SkinGroups)

RIGEXEC_DEFINE_OP_HANDLE(SkinJoint)

RIGEXEC_DEFINE_PORT_HANDLE(SkinJointInfluence)
RIGEXEC_DEFINE_PORT_HANDLE(SkinJointMatrix)
RIGEXEC_DEFINE_PORT_HANDLE(SkinJointReal)
RIGEXEC_DEFINE_PORT_HANDLE(SkinJointDual)
RIGEXEC_DEFINE_PORT_HANDLE(SkinJointStretch)
RIGEXEC_DEFINE_PORT_HANDLE(SkinJointRigid)

namespace {

using namespace opIo;
using namespace fieldIo;
using rigExecStd::Mat4r;
using rigExecStd::Vec3f;
using rigExecStd::Vec3r;
using Transforms = rigExecStd::RigExecArray<Mat4r>;
using Indices = rigExecStd::RigExecArray<int32_t>;
using Layout = rigExec::RigExecSkinLayoutOf<Mat4r>;

bool
UsableMatrix(const Mat4r &m)
{
    for (int r = 0; r < 4; ++r)
        for (int c = 0; c < 4; ++c)
            if (!std::isfinite(m[r][c]))
                return false;
    return m[0][3] == 0 && m[1][3] == 0 && m[2][3] == 0 && m[3][3] == 1;
}

bool
Usable(const Transforms &transforms)
{
    for (const Mat4r &m : transforms)
        if (!UsableMatrix(m))
            return false;
    return true;
}

enum SkinField : uint32_t { kMethod, kElementSize, kWhole };

using Palette =
    decltype(rigExec::RigExecSkinDualQuatPaletteKernel<Vec3f, Vec3r>(
        static_cast<const Mat4r *>(nullptr), size_t(0)));

/// SkinGroups: G, the G + 1 point bounds, the G + 1 list offsets, then the
/// lists. Without it one group holds every point and every joint in order.
struct GroupTable {
    const int32_t *data = nullptr;
    size_t groups = 0;
    size_t joints = 0;

    size_t Bound(size_t g) const
    {
        return data ? size_t(data[1 + g]) : (g ? SIZE_MAX : 0);
    }
    size_t Count(size_t g) const
    {
        return data ? size_t(data[2 + groups + g + 1] - data[2 + groups + g])
                    : joints;
    }
    /// The position in Joints of entry \p j of group \p g's list.
    size_t Joint(size_t g, size_t j) const
    {
        return data ? size_t(data[3 + 2 * groups + data[2 + groups + g] + j])
                    : j;
    }
};

/// Whether \p groups is a well-formed SkinGroups table naming positions
/// below \p joints (SIZE_MAX: unknown yet).
bool
GroupsFit(const Indices &groups, size_t joints, std::string *error)
{
    const auto bad = [&] {
        return Fail(error, "Skin",
                    "the vertex groups' joint lists are not "
                    "well formed");
    };
    if (groups.Size() < 1 || groups[0] < 1)
        return bad();
    const size_t g = size_t(groups[0]);
    if (groups.Size() < 3 + 2 * g)
        return bad();
    for (size_t k = 0; k < g; ++k)
        if (groups[1 + k] < 0 || groups[1 + k] > groups[2 + k] ||
            groups[2 + g + k] < 0 || groups[2 + g + k] > groups[3 + g + k])
            return bad();
    if (groups[2 + g] != 0 ||
        size_t(groups[2 + 2 * g]) != groups.Size() - (3 + 2 * g))
        return bad();
    for (size_t k = 3 + 2 * g; k < groups.Size(); ++k)
        if (groups[k] < 0 ||
            (joints != SIZE_MAX && size_t(groups[k]) >= joints))
            return Fail(error, "Skin", "an index is outside the influences");
    return true;
}

/// Whether every index names an entry of its point's group list.
bool
GroupIndicesFit(const Indices &indices, const Indices &groups, int elementSize,
                std::string *error)
{
    const size_t g = size_t(groups[0]);
    const size_t e = size_t(elementSize);
    for (size_t k = 0; k < g; ++k) {
        const size_t count = size_t(groups[3 + g + k] - groups[2 + g + k]);
        const size_t end = std::min(size_t(groups[2 + k]) * e, indices.Size());
        for (size_t i = size_t(groups[1 + k]) * e; i < end; ++i)
            if (indices[i] < 0 || size_t(indices[i]) >= count)
                return Fail(error, "Skin",
                            "an index is outside the influences");
    }
    return true;
}

/// What every range of a node reads this frame: with Transforms, the
/// narrowed rows of a linear blend or a dual-quaternion blend's palette;
/// whether it passes the points through, and the weight at every point
/// when a default weight or a packet gives them.
struct SkinState {
    std::vector<float> rows;
    const float *rowsData = nullptr;
    Palette palette;
    /// The indices and weights validate could not see, checked each frame.
    bool checkEachFrame = true;
    bool weightsEachFrame = true;
    /// The influence count constant indices were last checked against.
    size_t indicesCheckedFor = SIZE_MAX;
    /// RigExecDualQuatWeightsSafe of constant weights, once known: with
    /// Transforms one entry, with Joints one per group, 0 not known yet.
    std::vector<uint8_t> weightsSafe;
    bool pass = false;
    std::vector<float> dense;
    /// This frame's method and element size: the payload's, or the ports'.
    SkinMethod method = SkinMethod::ClassicLinear;
    int elementSize = 1;
    /// Joints feed the influences, and their palette when fed.
    bool joints = false;
    bool jointPalette = false;
};

/// One part's dual-quaternion influence lists, gathered while the part's
/// indices and weights hold: every distinct gathered list once, and the
/// list of each point. Points that share a list share its blend, the same
/// pure function of the palette and the list, so each point moves bitwise
/// as its own blend would move it. The raw indices and weights it was
/// gathered from are kept and compared every frame, so a result never
/// depends on what the table holds.
struct DualQuatTable {
    std::vector<int32_t> rawIndices;
    std::vector<float> rawWeights;
    size_t elementSize = 0;
    size_t transformCount = 0;
    size_t pointCount = 0;
    /// Whether the lists below were gathered from the raw values above.
    bool gathered = false;
    /// List u is entries [listStart[u], listStart[u + 1]).
    std::vector<uint32_t> listStart;
    std::vector<int> listIndices;
    std::vector<rigExec::RigExecReal> listWeights;
    std::vector<uint32_t> pointList;
    /// This frame's blend of each list.
    Palette blends;
};

/// One range's own tables of its group's influences.
struct SkinScratch {
    std::vector<Mat4r> matrices;
    std::vector<float> rows;
    Palette palette;
    /// By part within the range: one, or one per vertex group it crosses.
    std::vector<DualQuatTable> dualQuat;
};

/// Whether \p table was cut from \p layout's indices and weights; when
/// not, keeps them so the next frame's equal values gather the table.
bool
DualQuatTableHolds(DualQuatTable &table, const Layout &layout)
{
    const size_t n = layout.pointCount * layout.elementSize;
    const bool same = table.elementSize == layout.elementSize &&
                      table.transformCount == layout.transformCount &&
                      table.pointCount == layout.pointCount &&
                      table.rawIndices.size() == n &&
                      std::equal(layout.indices, layout.indices + n,
                                 table.rawIndices.begin()) &&
                      std::memcmp(layout.weights, table.rawWeights.data(),
                                  n * sizeof(float)) == 0;
    if (same)
        return true;
    table.gathered = false;
    table.elementSize = layout.elementSize;
    table.transformCount = layout.transformCount;
    table.pointCount = layout.pointCount;
    table.rawIndices.assign(layout.indices, layout.indices + n);
    table.rawWeights.assign(layout.weights, layout.weights + n);
    return false;
}

/// Gathers every point's influence list as the per-point kernel does and
/// keeps each distinct list once.
void
GatherDualQuatTable(DualQuatTable &table, const Layout &layout)
{
    using rigExec::RigExecReal;
    table.listStart.assign(1, 0);
    table.listIndices.clear();
    table.listWeights.clear();
    table.pointList.resize(layout.pointCount);
    std::vector<int> indices;
    std::vector<RigExecReal> weights;
    indices.reserve(layout.elementSize + 1);
    weights.reserve(layout.elementSize + 1);
    std::unordered_map<std::string, uint32_t> lists;
    std::string key;
    for (size_t i = 0; i < layout.pointCount; ++i) {
        rigExec::RigExecGatherDualQuatInfluencesKernel(layout, i, &indices,
                                                       &weights);
        key.assign(reinterpret_cast<const char *>(indices.data()),
                   indices.size() * sizeof(int));
        key.append(reinterpret_cast<const char *>(weights.data()),
                   weights.size() * sizeof(RigExecReal));
        const auto found =
            lists.emplace(key, uint32_t(table.listStart.size() - 1));
        if (found.second) {
            table.listIndices.insert(table.listIndices.end(), indices.begin(),
                                     indices.end());
            table.listWeights.insert(table.listWeights.end(), weights.begin(),
                                     weights.end());
            table.listStart.push_back(uint32_t(table.listIndices.size()));
        }
        table.pointList[i] = found.first->second;
    }
    table.gathered = true;
}

/// RigExecApplyDualQuatSkinKernel over \p table: each distinct list
/// blended once, then every point through its list's blend.
bool
ApplyDualQuatTable(DualQuatTable &table, const Vec3f *in, Vec3f *out,
                   const Palette &palette)
{
    using rigExec::RigExecReal;
    const size_t lists = table.listStart.size() - 1;
    table.blends.resize(lists);
    for (size_t u = 0; u < lists; ++u) {
        const uint32_t start = table.listStart[u];
        if (!rigExec::RigExecBlendScaledDualQuatsKernel<Vec3f, Vec3r>(
                palette.data(), palette.size(),
                table.listIndices.data() + start,
                table.listWeights.data() + start,
                table.listStart[u + 1] - start, &table.blends[u]))
            return false;
    }
    for (size_t i = 0; i < table.pointCount; ++i) {
        const Vec3r moved = rigExec::RigExecScaledDualQuatTransformPointKernel(
            table.blends[table.pointList[i]],
            Vec3r(RigExecReal(in[i][0]), RigExecReal(in[i][1]),
                  RigExecReal(in[i][2])));
        out[i] = Vec3f(float(moved[0]), float(moved[1]), float(moved[2]));
    }
    return true;
}

GroupTable
GroupsOf(const rigExec::RigExecOpIo &io)
{
    GroupTable table;
    table.joints = InList<Mat4r>(io, SkinJoints()).Size();
    if (const Indices *groups = In<Indices>(io, SkinGroups())) {
        table.data = groups->Data();
        table.groups = size_t(groups->Data()[0]);
    } else {
        table.groups = 1;
    }
    return table;
}

Layout
LayoutOf(const rigExec::RigExecOpBatch &batch, size_t k, int elementSize)
{
    const rigExec::RigExecOpIo io = rigExec::RigExecBatchInstance(batch, k);
    const Indices &indices = *In<Indices>(io, SkinIndices());
    Layout layout;
    if (const Transforms *transforms = In<Transforms>(io, SkinTransforms())) {
        layout.transforms = transforms->Data();
        layout.transformCount = transforms->Size();
    }
    layout.indices = indices.Data();
    layout.weights = In<Envelope>(io, SkinWeights())->Data();
    layout.indexCount = indices.Size();
    layout.elementSize = elementSize < 1 ? 0 : size_t(elementSize);
    layout.pointCount = In<Points>(io, SkinPoints())->Size();
    return layout;
}

/// Whether every index names one of \p transforms influences and every
/// weight is finite and non-negative.
bool
IndicesFit(const Indices &indices, size_t transforms, std::string *error)
{
    for (size_t i = 0; i < indices.Size(); ++i)
        if (indices[i] < 0 || size_t(indices[i]) >= transforms)
            return Fail(error, "Skin", "an index is outside the influences");
    return true;
}

bool
WeightsFit(const Envelope &weights, std::string *error)
{
    for (size_t i = 0; i < weights.Size(); ++i)
        if (!std::isfinite(weights[i]) || weights[i] < 0.0f)
            return Fail(error, "Skin",
                        "weights must be finite and non-negative");
    return true;
}

bool
Validate(const rigExec::RigExecOpCheck &check, std::string *error)
{
    const int elementSize = rigExec::RigExecPayloadColumnOf<int32_t>(
        check.batch, kElementSize)[check.k];
    if (elementSize < 1)
        return Fail(error, "Skin", "elementSize must be at least 1");
    const size_t points = CheckElements(check, SkinPoints());
    const bool joints = !Fed(check, SkinTransforms());
    const size_t transforms =
        joints ? SIZE_MAX : CheckElements(check, SkinTransforms());
    const size_t indices = CheckElements(check, SkinIndices());
    const size_t weights = CheckElements(check, SkinWeights());
    // A whole skin's layout is looked up per frame: what validate sees is
    // one frame's.
    const bool whole = FlagAt(check.batch, kWhole, check.k);
    if (transforms == 0)
        return Fail(error, "Skin", "needs an influence");
    if (!joints && Fed(check, SkinGroups()))
        return Fail(error, "Skin", "vertex groups need joints");
    if ((!whole && !SameCount(indices, weights)) ||
        (points < rigExec::kRigExecPortUnfed &&
         !Fed(check, SkinElementSize()) &&
         !SameCount(indices, points * size_t(elementSize))))
        return Fail(error, "Skin",
                    "indices and weights need elementSize per point");
    if (!EnvelopeFits(check, SkinPoints(), SkinEnvelope(), "Skin", error))
        return false;
    if (int(Fed(check, SkinEnvelope())) + int(Fed(check, SkinDefaultWeight())) +
            int(Fed(check, SkinPacket())) >
        1)
        return Fail(error, "Skin",
                    "one of an envelope, a default weight and a weight packet");
    const Indices *indexValues = CheckValue<Indices>(check, SkinIndices());
    const Envelope *weightValues = CheckValue<Envelope>(check, SkinWeights());
    const Indices *groups = CheckValue<Indices>(check, SkinGroups());
    if (groups && !GroupsFit(*groups, SIZE_MAX, error))
        return false;
    const bool known =
        indexValues && !whole &&
        (joints ? groups != nullptr : transforms < rigExec::kRigExecPortUnfed);
    if (SkinState *state = CheckState<SkinState>(check)) {
        state->checkEachFrame = whole || !indexValues;
        state->weightsEachFrame = whole || !weightValues;
        state->indicesCheckedFor = SIZE_MAX;
        state->weightsSafe.clear();
    }
    if (weightValues && !whole && !WeightsFit(*weightValues, error))
        return false;
    if (!known)
        return true;
    return joints ? GroupIndicesFit(*indexValues, *groups, elementSize, error)
                  : IndicesFit(*indexValues, transforms, error);
}

/// The weight at every point a default weight other than 1 or a packet
/// gives, into \p state.dense; false when either is unusable or the
/// weights reach a group the revision does not write.
bool
DenseWeights(const rigExec::RigExecOpIo &io, size_t count, SkinState *state,
             std::string *error)
{
    const float *weight = In<float>(io, SkinDefaultWeight());
    const weightPacket::PointWeights *packet =
        In<weightPacket::PointWeights>(io, SkinPacket());
    if (weight && *weight != 1.0f) {
        if (!std::isfinite(*weight) || *weight < 0.0f || *weight > 1.0f)
            return Fail(error, "Skin",
                        "a default weight is not finite or outside [0, 1]");
        state->dense.assign(count, *weight);
    }
    if (const auto *written = In<Indices>(io, SkinWritten())) {
        const rigExec::eval::EnvelopePacketView view =
            packet ? weightPacket::PacketView(*packet)
                   : rigExec::eval::EnvelopePacketView();
        bool holds = rigExec::eval::EnvelopeIsSparseWalk(view);
        size_t at = 0;
        for (size_t e = 0; holds && e < view.indexCount; ++e) {
            const int32_t index = view.indices[e];
            while (at + 1 < written->Size() && (*written)[at + 1] <= index)
                at += 2;
            holds = at + 1 < written->Size() && (*written)[at] <= index;
        }
        if (!holds)
            return Fail(error, "Skin",
                        "the weights reach a vertex group the revision does "
                        "not write");
    }
    if (packet &&
        !rigExec::eval::EnvelopeIsFullStrength(
            weightPacket::PacketView(*packet)) &&
        !weightPacket::ResolvePacket(*packet, count, &state->dense))
        return Fail(error, "Skin",
                    "the weight packet does not resolve over the points");
    return true;
}

/// Whether every point's dual-quaternion blend of \p layout against
/// \p palette holds: \p weightsSafe's and the palette's certificate, else
/// each blend.
bool
DualQuatAccepts(const Layout &layout, const Palette &palette, bool weightsSafe)
{
    return (weightsSafe && rigExec::RigExecDualQuatPaletteSafe(
                               palette.data(), palette.size())) ||
           rigExec::RigExecDualQuatBlendsAccept(
               layout, [&](const int *indices,
                           const rigExec::RigExecReal *weights, size_t count) {
                   Palette::value_type blend;
                   return rigExec::RigExecBlendScaledDualQuatsKernel<Vec3f,
                                                                     Vec3r>(
                       palette.data(), palette.size(), indices, weights, count,
                       &blend);
               });
}

/// RigExecDualQuatWeightsSafe of \p layout, kept in \p state's entry
/// \p slot when the weights are constant.
bool
WeightsSafe(const Layout &layout, SkinState &state, size_t slot)
{
    if (state.weightsEachFrame || slot >= state.weightsSafe.size())
        return rigExec::RigExecDualQuatWeightsSafe(layout);
    uint8_t &known = state.weightsSafe[slot];
    if (!known)
        known = rigExec::RigExecDualQuatWeightsSafe(layout) ? 1 : 2;
    return known == 1;
}

bool
Prepare(const rigExec::RigExecOpBatch &batch, size_t k, size_t count,
        std::string *error)
{
    SkinState &state =
        *static_cast<SkinState *>(rigExec::RigExecBatchState(batch, k));
    const rigExec::RigExecOpIo io = rigExec::RigExecBatchInstance(batch, k);
    const uint8_t *enabled = In<uint8_t>(io, SkinEnabled());
    state.pass = enabled && !*enabled;
    state.dense.clear();
    if (state.pass)
        return true;
    const int32_t *method = In<int32_t>(io, SkinMethodIn());
    if (method && *method != 0 && *method != 1)
        return Fail(error, "Skin", "the skinning method is not one it knows");
    state.method = method
                       ? SkinMethod(*method)
                       : SkinMethod(rigExec::RigExecPayloadColumnOf<uint32_t>(
                             batch, kMethod)[k]);
    const int32_t *elementSize = In<int32_t>(io, SkinElementSize());
    state.elementSize =
        elementSize
            ? *elementSize
            : rigExec::RigExecPayloadColumnOf<int32_t>(batch, kElementSize)[k];
    if (state.elementSize < 1)
        return Fail(error, "Skin", "elementSize must be at least 1");
    const Transforms *transforms = In<Transforms>(io, SkinTransforms());
    state.joints = !transforms;
    const size_t influences = transforms
                                  ? transforms->Size()
                                  : InList<Mat4r>(io, SkinJoints()).Size();
    if (influences == 0)
        return Fail(error, "Skin", "needs an influence");
    if (transforms && !Usable(*transforms))
        return Fail(error, "Skin", "transforms must be finite and affine");
    if (!EnvelopeFits(*In<Points>(io, SkinPoints()),
                      In<Envelope>(io, SkinEnvelope()), "Skin", error))
        return false;
    const Indices &indices = *In<Indices>(io, SkinIndices());
    const Envelope &weights = *In<Envelope>(io, SkinWeights());
    const Indices *groups = In<Indices>(io, SkinGroups());
    if (state.checkEachFrame || state.indicesCheckedFor != influences) {
        if (groups ? !GroupsFit(*groups, influences, error) ||
                         !GroupIndicesFit(indices, *groups, state.elementSize,
                                          error)
                   : !IndicesFit(indices, influences, error))
            return false;
        if (!state.checkEachFrame)
            state.indicesCheckedFor = influences;
    }
    if ((state.checkEachFrame || elementSize) &&
        indices.Size() != count * size_t(state.elementSize))
        return Fail(error, "Skin",
                    "indices and weights need elementSize per point");
    if (state.weightsEachFrame) {
        if (weights.Size() != indices.Size())
            return Fail(error, "Skin",
                        "indices and weights need elementSize per point");
        if (!WeightsFit(weights, error))
            return false;
    }
    if (!DenseWeights(io, count, &state, error))
        return false;
    const bool dualQuat = state.method != SkinMethod::ClassicLinear;
    const size_t slots = state.joints ? GroupsOf(io).groups : 1;
    if (!state.weightsEachFrame && state.weightsSafe.size() != slots)
        state.weightsSafe.assign(slots, 0);
    if (state.joints) {
        const size_t real =
            InList<rigExecStd::Quatr>(io, SkinJointsReal()).Size();
        const size_t fed[] = {
            real, InList<rigExecStd::Quatr>(io, SkinJointsDual()).Size(),
            InList<rigExecStd::Mat3r>(io, SkinJointsStretch()).Size(),
            InList<uint8_t>(io, SkinJointsRigid()).Size()};
        for (const size_t n : fed)
            if (n != real || (n && n != influences))
                return Fail(error, "Skin",
                            "the palette does not match the joints");
        state.jointPalette = dualQuat && real != 0;
        return true;
    }
    const Layout layout = LayoutOf(batch, k, state.elementSize);
    rigExec::RigExecFoldSkinMatricesKernel<Vec3f, Vec3r>(
        dualQuat, layout.transforms, layout.transformCount, batch.useSimd,
        &state.rows, &state.palette);
    state.rowsData = state.rows.data();
    if (dualQuat)
        state.pass = !DualQuatAccepts(layout, state.palette,
                                      WeightsSafe(layout, state, 0));
    return true;
}

/// \p part's points through the kernels against \p rows or \p palette,
/// then the envelope at \p envelope; a dual quaternion blend \p part does
/// not accept copies its points through. False when a blend fails.
bool
SkinPart(const SkinState &state, bool useSimd, const Vec3f *in, Vec3f *out,
         const Layout &part, const float *rows, const Palette &palette,
         bool accepts, const float *envelope, DualQuatTable &table,
         std::string *error)
{
    if (state.method == SkinMethod::ClassicLinear) {
        if (useSimd)
            rigExec::RigExecApplyLinearBlendSkinSimdKernel<Vec3f, Vec3r>(
                in, out, part, rows);
        else
            rigExec::RigExecApplyLinearBlendSkinKernel<Vec3f, Vec3r>(in, out,
                                                                     part);
    } else if (!accepts) {
        std::copy(in, in + part.pointCount, out);
        return true;
    } else if (DualQuatTableHolds(table, part)) {
        if (!table.gathered)
            GatherDualQuatTable(table, part);
        if (!ApplyDualQuatTable(table, in, out, palette))
            return Fail(error, "Skin", "dual quaternion blend is degenerate");
    } else if (!rigExec::RigExecApplyDualQuatSkinKernel<Vec3f, Vec3r>(
                   in, out, part, palette.data(), palette.size())) {
        return Fail(error, "Skin", "dual quaternion blend is degenerate");
    }
    BlendEnvelopeAt(in, envelope, out, part.pointCount);
    return true;
}

/// Points [begin, end) through the kernels over the layout's part for
/// them, then the envelope; with Joints, group by group over the joints
/// each group lists alone.
bool
SkinRange(const rigExec::RigExecOpBatch &batch, size_t k,
          const rigExec::RigExecOpRange &range, std::string *error)
{
    const rigExec::RigExecOpIo io = rigExec::RigExecBatchInstance(batch, k);
    SkinState &state =
        *static_cast<SkinState *>(rigExec::RigExecBatchState(batch, k));
    const Vec3f *in = RangeIn<Vec3f>(io, range, SkinPoints());
    Vec3f *out = RangeOut<Vec3f>(io, range, SkinOut());
    const size_t begin = range.begin, end = range.end;
    if (state.pass) {
        std::copy(in, in + (end - begin), out);
        return true;
    }
    const float *envelope = state.dense.empty()
                                ? RangeIn<float>(io, range, SkinEnvelope())
                                : state.dense.data() + begin;
    const Layout layout = LayoutOf(batch, k, state.elementSize);
    const auto partOf = [&](size_t from, size_t to) {
        Layout part = layout;
        part.indices += from * part.elementSize;
        part.weights += from * part.elementSize;
        part.indexCount = (to - from) * part.elementSize;
        part.pointCount = to - from;
        return part;
    };
    SkinScratch &scratch = *static_cast<SkinScratch *>(range.scratch);
    if (!state.joints) {
        scratch.dualQuat.resize(1);
        return SkinPart(state, io.useSimd, in, out, partOf(begin, end),
                        state.rowsData, state.palette, true, envelope,
                        scratch.dualQuat[0], error);
    }
    const GroupTable groups = GroupsOf(io);
    const InList<Mat4r> joints(io, SkinJoints());
    const bool dualQuat = state.method != SkinMethod::ClassicLinear;
    size_t g = 0;
    while (g + 1 < groups.groups && groups.Bound(g + 1) <= begin)
        ++g;
    for (size_t from = begin, part = 0; from < end; ++g, ++part) {
        if (g >= groups.groups)
            return Fail(error, "Skin",
                        "the vertex groups do not cover the points");
        const size_t to = std::min(end, groups.Bound(g + 1));
        const size_t count = groups.Count(g);
        scratch.matrices.resize(count);
        for (size_t j = 0; j < count; ++j) {
            scratch.matrices[j] = joints[groups.Joint(g, j)];
            if (!UsableMatrix(scratch.matrices[j]))
                return Fail(error, "Skin",
                            "transforms must be finite and affine");
        }
        Layout layoutPart = partOf(from, to);
        layoutPart.transforms = scratch.matrices.data();
        layoutPart.transformCount = count;
        bool accepts = true;
        if (dualQuat) {
            scratch.palette.resize(count + 1);
            for (size_t j = 0; j < count; ++j) {
                auto &entry = scratch.palette[j];
                if (state.jointPalette) {
                    const size_t at = groups.Joint(g, j);
                    entry.rigid.real =
                        InList<rigExecStd::Quatr>(io, SkinJointsReal())[at];
                    entry.rigid.dual =
                        InList<rigExecStd::Quatr>(io, SkinJointsDual())[at];
                    entry.stretch =
                        InList<rigExecStd::Mat3r>(io, SkinJointsStretch())[at];
                    entry.isRigid =
                        InList<uint8_t>(io, SkinJointsRigid())[at] != 0;
                } else {
                    entry = rigExec::RigExecScaledDualQuatFromMatrixKernel<
                        Vec3f, Vec3r>(scratch.matrices[j]);
                }
            }
            scratch.palette[count] = Palette::value_type();
            const bool whole =
                from == groups.Bound(g) && to == groups.Bound(g + 1);
            const bool safe =
                whole ? WeightsSafe(layoutPart, state, g)
                      : rigExec::RigExecDualQuatWeightsSafe(layoutPart);
            accepts = DualQuatAccepts(layoutPart, scratch.palette, safe);
        } else if (io.useSimd) {
            scratch.rows.resize(count * rigExec::kRigExecSkinRowStride);
            for (size_t j = 0; j < count; ++j)
                rigExec::RigExecNarrowSkinRowsKernel(
                    scratch.matrices[j],
                    &scratch.rows[j * rigExec::kRigExecSkinRowStride]);
        }
        if (scratch.dualQuat.size() <= part)
            scratch.dualQuat.resize(part + 1);
        if (!SkinPart(state, io.useSimd, in + (from - begin),
                      out + (from - begin), layoutPart, scratch.rows.data(),
                      scratch.palette, accepts,
                      envelope ? envelope + (from - begin) : nullptr,
                      scratch.dualQuat[part], error))
            return false;
        from = to;
    }
    return true;
}

void
Values(const void *payload, rigExec::RigExecFieldValues &out)
{
    const SkinPayload &p = *static_cast<const SkinPayload *>(payload);
    SetEnum(out, kMethod, p.method);
    out.Set(kElementSize, int32_t(p.elementSize));
    SetFlag(out, kWhole, p.whole);
}

rigExec::RigExecRangePlan
Plan(const rigExec::RigExecOpBatch &batch, size_t k)
{
    return FlagAt(batch, kWhole, k) ? rigExec::RigExecRangePlan::Whole
                                    : rigExec::RigExecRangePlan::Ranges;
}

namespace names = rigExec::SchemaAttrText;
namespace values = rigExec::SchemaValueText;
namespace types = rigExec::SchemaTypeName;
using authoring::Authored;

const uint32_t kClassicLinear = uint32_t(SkinMethod::ClassicLinear);
const int32_t kOneInfluence = 1;
const rigExecStd::RigExecArray<int32_t> kNoInts;
const rigExecStd::RigExecArray<float> kNoFloats;
const char *const kMethods[] = {values::classicLinear, values::dualQuaternion};

const rigExec::RigExecPropertyInfo kInfluences = authoring::Relationship(
    names::rigExecInfluences,
    R"(Ordered GfMatrix4d providers (computeMatrix), one per influence.
rigExec:jointIndices index this list. Named influences, not joints:
rigExec:joints is a solver's output claim, and this mover only reads.)");
const rigExec::RigExecPropertyInfo kJointIndices = authoring::Property(
    names::rigExecJointIndices, &kNoInts,
    R"(Per-point influence indices into rigExec:influences, rigExec:elementSize
entries per point in point order (UsdSkel's primvars:skel:jointIndices
layout).)");
const rigExec::RigExecPropertyInfo kJointWeights = authoring::Property(
    names::rigExecJointWeights, &kNoFloats,
    R"(Per-point influence weights parallel to rigExec:jointIndices. Finite and
non-negative; not renormalized.)");
const rigExec::RigExecPropertyInfo kElementSizeProperty = authoring::Uniform(
    names::rigExecElementSize, &kOneInfluence, R"(Influences per point.)");
const rigExec::RigExecPropertyInfo kSkinningMethod =
    authoring::Tokens(names::rigExecSkinningMethod, &kClassicLinear, kMethods);

const rigExec::RigExecSchemaPlugInfo kSkinPlugInfo[] = {
    {authoring::kNodeGraphIcon, "icons/skin_mover.png"}};
const rigExec::RigExecSchemaInfo kSkinSchema{
    types::RigExecSkinMover,
    R"(Multi-influence skinning of an exact native point3f[] points property in
ONE pass: every influence's matrix is gathered per point and blended by
that point's authored weights, then the result is mixed with the common
MoverAPI envelope.

RigExecMatrixMover applies one influence per mover, sequentially, each
from the PRECEDING revision. That is exact for a point with a single
influence and diverges from a skinCluster everywhere weights blend, so a
skinned character needs this mover: the same jointIndices / jointWeights
layout UsdSkel uses, with the influence list in rigExec:influences
standing in for UsdSkel's joint order.

classicLinear: p' = p + sum_i w_i (T_i p - p) = (1 - sum_i w_i) p +
sum_i w_i T_i p. With weights that sum to one this is exactly linear
blend skinning; a shortfall keeps the rest point in proportion, so a
partially weighted point stays put rather than collapsing toward the
origin. dualQuaternion blends the influences' rigid motions as dual
quaternions (shortest arc, one normalisation, so a twisted joint keeps
its volume instead of candy-wrapping) and their scale and shear linearly
in each joint's pre-rotation frame, so squash-and-stretch survives; the
same weight shortfall enters that blend as an identity influence, so a
partially weighted point is likewise held toward rest.)",
    authoring::kTyped,
    rigExec::RigExecSchemaMode::Generated,
    "SkinMover",
    kSkinPlugInfo,
    1};

const rigExec::RigExecFieldDesc kFields[] = {
    Authored(Enum("method", SkinMethod::DualQuaternion), kSkinningMethod),
    Authored(Value("elementSize", rigExecStd::IntType()), kElementSizeProperty),
    Flag("whole"),
};

} // namespace

namespace {

using rigExec::kRigExecPortArray;
using rigExec::kRigExecPortInput;
using rigExec::kRigExecPortOptional;
using rigExec::kRigExecPortOutput;
using rigExec::kRigExecPortPointwise;

const rigExec::RigExecPortDesc kPorts[] = {
    {&SkinPoints(), &rigExecStd::Vec3fArray(),
     kRigExecPortInput | kRigExecPortPointwise, "points"},
    Authored({&SkinTransforms(), &rigExecStd::Mat4rArray(),
              kRigExecPortInput | kRigExecPortOptional, "transforms"},
             kInfluences),
    Authored(
        {&SkinIndices(), &rigExecStd::IntArray(), kRigExecPortInput, "indices"},
        kJointIndices),
    Authored({&SkinWeights(), &rigExecStd::FloatArray(), kRigExecPortInput,
              "weights"},
             kJointWeights),
    {&SkinEnvelope(), &rigExecStd::FloatArray(),
     kRigExecPortInput | kRigExecPortOptional | kRigExecPortPointwise,
     "envelope"},
    {&SkinOut(), &rigExecStd::Vec3fArray(),
     kRigExecPortOutput | kRigExecPortPointwise, "out",
     rigExec::RigExecOutputBound::Input, &SkinPoints()},
    {&SkinJoints(), &rigExecStd::Mat4rType(),
     kRigExecPortInput | kRigExecPortOptional | kRigExecPortArray, "joints"},
    {&SkinJointsReal(), &rigExecStd::QuatrType(),
     kRigExecPortInput | kRigExecPortOptional | kRigExecPortArray,
     "jointsReal"},
    {&SkinJointsDual(), &rigExecStd::QuatrType(),
     kRigExecPortInput | kRigExecPortOptional | kRigExecPortArray,
     "jointsDual"},
    {&SkinJointsStretch(), &rigExecStd::Mat3rType(),
     kRigExecPortInput | kRigExecPortOptional | kRigExecPortArray,
     "jointsStretch"},
    {&SkinJointsRigid(), &rigExecStd::BoolType(),
     kRigExecPortInput | kRigExecPortOptional | kRigExecPortArray,
     "jointsRigid"},
    {&SkinEnabled(), &rigExecStd::BoolType(),
     kRigExecPortInput | kRigExecPortOptional, "enabled"},
    {&SkinDefaultWeight(), &rigExecStd::FloatType(),
     kRigExecPortInput | kRigExecPortOptional, "defaultWeight"},
    {&SkinPacket(), &rigExecRig::PointWeightsType(),
     kRigExecPortInput | kRigExecPortOptional, "packet"},
    {&SkinWritten(), &rigExecStd::IntArray(),
     kRigExecPortInput | kRigExecPortOptional, "written"},
    {&SkinMethodIn(), &rigExecStd::IntType(),
     kRigExecPortInput | kRigExecPortOptional, "method"},
    {&SkinElementSize(), &rigExecStd::IntType(),
     kRigExecPortInput | kRigExecPortOptional, "elementSize"},
    {&SkinGroups(), &rigExecStd::IntArray(),
     kRigExecPortInput | kRigExecPortOptional, "groups"},
};

const rigExec::RigExecOpDesc kDesc = [] {
    rigExec::RigExecOpDesc d;
    d.nameSpace = "rig";
    d.name = "Skin";
    d.schema = &kSkinSchema;
    d.ports = kPorts;
    d.portCount = std::size(kPorts);
    d.validate = &Validate;
    d.range.prepare = &Prepare;
    d.range.run = &SkinRange;
    d.range.plan = &Plan;
    d.state = StateOf<SkinState>();
    d.range.scratch = StateOf<SkinScratch>();
    d.capabilities = rigExec::kRigExecOpBakeable | rigExec::kRigExecOpRanged;
    d.payloadFields = kFields;
    d.payloadFieldCount = std::size(kFields);
    d.payloadVersion = 1;
    d.payloadValues = &Values;
    return d;
}();

} // namespace

namespace {

enum SkinJointField : uint32_t { kJointMethod };

bool
JointOne(const rigExec::RigExecOpBatch &batch, size_t k)
{
    const rigExec::RigExecOpIo io = rigExec::RigExecBatchInstance(batch, k);
    const Mat4r &influence = *In<Mat4r>(io, SkinJointInfluence());
    Out<Mat4r>(io, SkinJointMatrix()) = influence;
    if (SkinMethod(rigExec::RigExecPayloadColumnOf<uint32_t>(
            batch, kJointMethod)[k]) == SkinMethod::ClassicLinear)
        return true;
    const Palette::value_type entry =
        rigExec::RigExecScaledDualQuatFromMatrixKernel<Vec3f, Vec3r>(influence);
    Out<rigExecStd::Quatr>(io, SkinJointReal()) = entry.rigid.real;
    Out<rigExecStd::Quatr>(io, SkinJointDual()) = entry.rigid.dual;
    Out<rigExecStd::Mat3r>(io, SkinJointStretch()) = entry.stretch;
    Out<uint8_t>(io, SkinJointRigid()) = entry.isRigid ? 1 : 0;
    return true;
}

bool
RunJoints(const rigExec::RigExecOpBatch &batch, size_t *failed, std::string *)
{
    return EachInstance(batch, failed,
                        [&](size_t k) { return JointOne(batch, k); });
}

void
JointValues(const void *payload, rigExec::RigExecFieldValues &out)
{
    const SkinJointPayload &p = *static_cast<const SkinJointPayload *>(payload);
    SetEnum(out, kJointMethod, p.method);
}

const rigExec::RigExecFieldDesc kJointFields[] = {
    Enum("method", SkinMethod::DualQuaternion),
};

const rigExec::RigExecPortDesc kJointPorts[] = {
    {&SkinJointInfluence(), &rigExecStd::Mat4rType(), kRigExecPortInput,
     "influence"},
    {&SkinJointMatrix(), &rigExecStd::Mat4rType(), kRigExecPortOutput,
     "matrix"},
    {&SkinJointReal(), &rigExecStd::QuatrType(), kRigExecPortOutput, "real"},
    {&SkinJointDual(), &rigExecStd::QuatrType(), kRigExecPortOutput, "dual"},
    {&SkinJointStretch(), &rigExecStd::Mat3rType(), kRigExecPortOutput,
     "stretch"},
    {&SkinJointRigid(), &rigExecStd::BoolType(), kRigExecPortOutput, "rigid"},
};

const rigExec::RigExecOpDesc kJointDesc = [] {
    rigExec::RigExecOpDesc d;
    d.nameSpace = "rig";
    d.name = "SkinJoint";
    d.schema = &internalOps::kSkinJoint;
    d.ports = kJointPorts;
    d.portCount = std::size(kJointPorts);
    d.runBatch = &RunJoints;
    d.capabilities = rigExec::kRigExecOpBakeable;
    d.payloadFields = kJointFields;
    d.payloadFieldCount = std::size(kJointFields);
    d.payloadVersion = 1;
    d.payloadValues = &JointValues;
    return d;
}();

} // namespace

void
RegisterSkinOps(rigExec::RigExecOpRegistrar &registrar)
{
    registrar.Add(Skin(), kDesc);
    registrar.Add(SkinJoint(), kJointDesc);
}

} // namespace rigExecOps
