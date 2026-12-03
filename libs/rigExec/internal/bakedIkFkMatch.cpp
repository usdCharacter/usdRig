#include "rigExecSchema/schemaNames.h"
#include "rigExec/internal/bakedProgramImpl.h"
#include "rigExec/internal/frameExtraction.h"
#include "rigExec/api/rigEvaluator.h"
#include "rigExecMath/ikFkMatchKernel.h"
#include "rigExecOps/constraint/matchOps.h"
#include "rigExecScene/poseProgram.h"

#include "pxr/base/gf/matrix4d.h"
#include "pxr/base/tf/staticTokens.h"
#include "pxr/base/vt/types.h"

#include <algorithm>
#include <cmath>

namespace rigExec {

namespace {

TF_DEFINE_PRIVATE_TOKENS(
    _tokens,
    ((outputsIkValues, SchemaAttrText::outputsIkValues))
    ((outputsFkValues, SchemaAttrText::outputsFkValues))
);

} // namespace

void
RigExecBakedMatchChannelsOf(const RigExecBakedProgramImpl &B, int slot,
                            RigExecIkFkMatchChannels *out)
{
    RigExecIkFkMatchChannels &channels = *out;
    channels = RigExecIkFkMatchChannels();
    const RigExecReal *a = &B.avars[size_t(slot) * 11];
    const bool noScale = B.noScaleAvars[size_t(slot)] != 0;
    const unsigned sign = size_t(slot) < B.rotationSign.size()
                              ? B.rotationSign[size_t(slot)]
                              : 0u;
    for (int k = 0; k < 3; ++k) {
        channels.t[k] = a[k];
        channels.s[k] = noScale ? RigExecReal(1.0) : a[3 + k];
        channels.r[k] = a[6 + k];
        channels.sign[k] = RigExecRotationSignFromMask(sign, k);
    }
    channels.spin = a[9];
    channels.units = a[10];
    const TfToken &order = B.rotOrder[size_t(slot)];
    if (order.size() == 3) {
        std::copy(order.GetText(), order.GetText() + 3, channels.order);
    }
}

void
RigExecBakedPublishIkFkMatchValues(const RigExecBakedProgramImpl &B,
                                   RigExecRigPose *pose)
{
    if (!B.opProgram || !B.opState || !B.opState->run)
        return;
    const TfToken &ikValues = _tokens->outputsIkValues;
    const TfToken &fkValues = _tokens->outputsFkValues;
    const RigExecRunState &run = *B.opState->run;
    using Reals = rigExecStd::RigExecArray<RigExecReal>;
    for (const eval::OpMatchOutput &match : B.opProgram->matchOutputs.ikFk) {
        if (match.object >= B.walkSteps.size())
            continue;
        const auto &c = B.constraints[size_t(B.walkSteps[match.object].index)];
        const auto *status =
            eval::MatchOutputValue<uint32_t>(run, match.status);
        const auto *ik = eval::MatchOutputValue<Reals>(run, match.values[0]);
        const auto *fk = eval::MatchOutputValue<Reals>(run, match.values[1]);
        if (!c.ikFkMatch || !status || !ik || !fk ||
            !(*status & rigExecOps::kIkFkMatchMatched))
            continue;
        pose->movedProperties[c.path.AppendProperty(ikValues)] =
            VtValue(VtDoubleArray(ik->begin(), ik->end()));
        pose->movedProperties[c.path.AppendProperty(fkValues)] =
            VtValue(VtDoubleArray(fk->begin(), fk->end()));
    }
}

namespace {

std::vector<int>
PresentedSlots(const RigExecBakedProgramImpl::Constraint &c,
               const std::vector<char> &served)
{
    std::vector<int> slots;
    const auto add = [&](int slot) {
        if (slot >= 0 && size_t(slot) < served.size() && served[size_t(slot)])
            slots.push_back(slot);
    };
    for (size_t k = 5; k < 10; ++k)
        add(c.sources[k]);
    for (const auto &[slot, rides] : c.matchRiders)
        add(slot);
    return slots;
}

int
FindRoot(std::vector<int> *parent, int m)
{
    while ((*parent)[size_t(m)] != m)
        m = (*parent)[size_t(m)] = (*parent)[size_t((*parent)[size_t(m)])];
    return m;
}

} // namespace

void
RigExecBakedPlanIkFkMatchPresentations(RigExecBakedProgramImpl *program)
{
    RigExecBakedProgramImpl &B = *program;
    B.presentations.clear();
    std::vector<char> served(B.paths.size(), 0);
    for (const int slot : B.controlSlots)
        if (slot >= 0 && size_t(slot) < served.size())
            served[size_t(slot)] = 1;
    std::vector<int> walkOf(B.constraints.size(), -1);
    for (size_t w = 0; w < B.walkSteps.size(); ++w)
        if (!B.walkSteps[w].solverBatch && B.walkSteps[w].index >= 0 &&
            size_t(B.walkSteps[w].index) < walkOf.size())
            walkOf[size_t(B.walkSteps[w].index)] = int(w);
    std::vector<int> matches;
    std::vector<std::vector<int>> slotsOf;
    for (size_t ci = 0; ci < B.constraints.size(); ++ci) {
        const auto &c = B.constraints[ci];
        if (!c.ikFkMatch || c.sources.size() != 10 || walkOf[ci] < 0)
            continue;
        std::vector<int> slots = PresentedSlots(c, served);
        if (slots.empty())
            continue;
        matches.push_back(int(ci));
        slotsOf.push_back(std::move(slots));
    }
    std::vector<int> parent(matches.size());
    for (size_t m = 0; m < matches.size(); ++m)
        parent[m] = int(m);
    std::vector<int> owner(B.paths.size(), -1);
    for (size_t m = 0; m < matches.size(); ++m)
        for (const int slot : slotsOf[m]) {
            if (owner[size_t(slot)] >= 0) {
                const int a = FindRoot(&parent, owner[size_t(slot)]);
                const int b = FindRoot(&parent, int(m));
                parent[size_t(std::max(a, b))] = std::min(a, b);
            }
            owner[size_t(slot)] = int(m);
        }
    std::vector<int> group(matches.size(), -1);
    for (size_t m = 0; m < matches.size(); ++m) {
        const int root = FindRoot(&parent, int(m));
        if (group[size_t(root)] < 0) {
            group[size_t(root)] = int(B.presentations.size());
            B.presentations.emplace_back();
        }
        auto &presentation = B.presentations[size_t(group[size_t(root)])];
        presentation.walks.push_back(walkOf[size_t(matches[m])]);
        for (const int slot : slotsOf[m])
            if (std::find(presentation.slots.begin(), presentation.slots.end(),
                          slot) == presentation.slots.end())
                presentation.slots.push_back(slot);
    }
}

bool
RigExecBakedAddIkFkMatchPresentOp(const RigExecBakedProgramImpl &B,
                                  RigExecRigDescBuilder *builder,
                                  eval::OpStepLayout *layout, size_t o,
                                  std::string *error)
{
    using namespace rigExecOps;
    const auto fail = [error](const std::string &why) {
        if (error)
            *error = "op nodes: " + why;
        return false;
    };
    const RigExecBakedOpOrigin &origin = B.opNodeOrigins[o];
    if (origin.object < 0 || size_t(origin.object) >= B.presentations.size())
        return fail("node " + std::to_string(o) + " presents no IK/FK match");
    const auto &presentation = B.presentations[size_t(origin.object)];
    const size_t member = size_t(origin.part);
    if (member >= presentation.walks.size() ||
        member >= presentation.nodes.size() ||
        presentation.nodes[member] != int(o))
        return fail("node " + std::to_string(o) +
                    " is no member of its presentation");
    const int w = presentation.walks[member];
    const auto &c = B.constraints[size_t(B.walkSteps[size_t(w)].index)];
    RigExecNodeId match = RigExecNodeId(kRigExecInvalidIndex);
    for (size_t n = 0; n < o; ++n) {
        const RigExecBakedOpOrigin &candidate = B.opNodeOrigins[n];
        if (candidate.family == RigExecBakedOpFamily::Constraint &&
            candidate.object == w && candidate.part == -1)
            match = RigExecNodeId(n);
    }
    if (match == RigExecNodeId(kRigExecInvalidIndex))
        return fail(c.pathText + ": presents a match no node solves");
    const auto indexOf = [&](int slot) {
        const auto at = std::find(presentation.slots.begin(),
                                  presentation.slots.end(), slot);
        return at == presentation.slots.end()
                   ? int32_t(-1)
                   : int32_t(at - presentation.slots.begin());
    };
    IkFkMatchPresentPayload payload;
    for (size_t k = 5; k < 10; ++k)
        payload.controls.push_back(indexOf(c.sources[k]));
    for (const auto &[slot, rides] : c.matchRiders)
        if (const int32_t index = indexOf(slot); index >= 0) {
            payload.riders.push_back(index);
            payload.riders.push_back(int32_t(rides));
        }
    const RigExecNodeId node = builder->AddOp(IkFkMatchPresent(), &payload);
    if (node != o)
        return fail("the IK/FK match presentation of node " +
                    std::to_string(o) + " was added as node " +
                    std::to_string(node));
    builder->Connect(match, IkFkMatchShown(), node, IkFkMatchPresentShown());
    builder->Connect(match, IkFkMatchShownMask(), node,
                     IkFkMatchPresentShownMask());
    if (member == 0) {
        builder->BindInput(node, IkFkMatchPresentEntering());
        const uint32_t list = uint32_t(layout->lookups.size());
        layout->hostInputs.push_back({node, IkFkMatchPresentEntering().Index(),
                                      eval::OpHostSource::Lookup, list});
        layout->lookups.push_back({uint8_t(eval::OpLookupSource::List),
                                   list + 1, int32_t(presentation.slots.size()),
                                   0});
        for (const int slot : presentation.slots)
            layout->lookups.push_back(
                {uint8_t(eval::OpLookupSource::PoseVersion),
                 B.finLast[size_t(slot)], 0, 0});
    } else {
        builder->Connect(RigExecNodeId(presentation.nodes[member - 1]),
                         IkFkMatchPresentPresented(), node,
                         IkFkMatchPresentEntering());
    }
    if (member + 1 == presentation.walks.size()) {
        builder->BindOutput(node, IkFkMatchPresentPresented());
        eval::OpControlFrames frames;
        frames.node = node;
        frames.port = IkFkMatchPresentPresented().Index();
        frames.slots.assign(presentation.slots.begin(),
                            presentation.slots.end());
        layout->controlFrames.push_back(std::move(frames));
    }
    return true;
}

} // namespace rigExec
