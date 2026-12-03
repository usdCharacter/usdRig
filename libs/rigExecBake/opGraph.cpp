#include "rigExecBake/opGraph.h"

#include "rigExec/api/opFields.h"
#include "rigExec/internal/bakedProgramImpl.h"
#include "rigExec/internal/compile/rigDescData.h"
#include "rigExecBake/staticCapture.h"

#include <algorithm>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace rigExec {

namespace {

std::unique_ptr<fb::RigExecWireManifestEntry>
Entry(const char *nameSpace, const char *name, uint32_t version)
{
    auto entry = std::make_unique<fb::RigExecWireManifestEntry>();
    entry->nameSpace = nameSpace;
    entry->name = name;
    entry->version = version;
    return entry;
}

bool
Fail(std::string *error, const std::string &why)
{
    if (error)
        *error = "op nodes: " + why;
    return false;
}

bool
EncodePayload(const RigExecRegistry &registry, const RigExecDescNode &node,
              std::vector<uint8_t> *bytes)
{
    const RigExecOpDesc &desc = *registry.OpAt(node.op).desc;
    if (desc.payloadFieldCount) {
        RigExecEncodePayloadFields(desc, node.fields, *bytes);
        return true;
    }
    if (node.hasPayload && desc.payload.encode) {
        desc.payload.encode(node.payload.Data(), *bytes);
        return true;
    }
    return !node.hasPayload && !desc.payload.size;
}

uint32_t
OutputPortOf(const eval::OpStepLayout &layout, uint32_t producer, uint32_t v)
{
    const RigExecNodeDesc &from = layout.nodes[producer];
    uint32_t port = 0;
    for (uint32_t o = 0; o < from.values.size(); ++o)
        if ((from.op->ports[o].flags & kRigExecPortOutput) &&
            from.values[o] == v)
            port = o;
    return port;
}

} // namespace

bool
RigExecBakeOpGraph(const RigExecBakedProgramImpl &program,
                   fb::RigExecWireFile *file, std::string *error)
{
    if (!program.opProgram)
        return true;
    const RigExecBakedOpProgram &op = *program.opProgram;
    const eval::OpStepLayout &layout = op.layout;
    const RigExecRegistry &registry = RigExecRegistry::Get();
    auto graph = std::make_unique<fb::RigExecWireOpGraph>();
    std::vector<const RigExecOpDesc *> ops;
    std::vector<uint32_t> types;
    std::vector<std::vector<uint32_t>> hostOf(layout.nodes.size()),
        constantOf(layout.nodes.size());
    for (uint32_t i = 0; i < layout.hostInputs.size(); ++i)
        if (layout.hostInputs[i].node < layout.nodes.size())
            hostOf[layout.hostInputs[i].node].push_back(i);
    for (uint32_t i = 0; i < layout.constants.size(); ++i)
        if (layout.constants[i].node < layout.nodes.size())
            constantOf[layout.constants[i].node].push_back(i);
    if (!op.desc || op.desc->Data().nodes.size() != layout.nodes.size())
        return Fail(error, "the op program has no description of its nodes");
    for (size_t n = 0; n < layout.nodes.size(); ++n) {
        const RigExecNodeDesc &d = layout.nodes[n];
        auto node = std::make_unique<fb::RigExecWireOpNode>();
        if (!EncodePayload(registry, op.desc->Data().nodes[n], &node->payload))
            return Fail(error, "node " + std::to_string(n) + " (" + d.op->name +
                                   ") cannot save its settings");
        auto at = std::find(ops.begin(), ops.end(), d.op);
        if (at == ops.end()) {
            ops.push_back(d.op);
            file->manifest->coreOps.push_back(
                Entry(d.op->nameSpace, d.op->name, d.op->version));
            at = ops.end() - 1;
        }
        node->op = uint32_t(at - ops.begin());
        for (uint32_t p = 0; p < d.values.size(); ++p) {
            if (!(d.op->ports[p].flags & kRigExecPortInput))
                continue;
            if (!d.lists[p].empty()) {
                for (const uint32_t v : d.lists[p]) {
                    const uint32_t producer = layout.producerOf[v];
                    if (producer == kRigExecInvalidIndex)
                        return Fail(error,
                                    "a value of input " +
                                        std::string(d.op->ports[p].name) +
                                        " of node " + std::to_string(n) +
                                        " is fed by no node");
                    auto input = std::make_unique<fb::RigExecWireOpNodeInput>();
                    input->port = p;
                    input->node = int32_t(producer);
                    input->output = OutputPortOf(layout, producer, v);
                    node->inputs.push_back(std::move(input));
                }
                continue;
            }
            auto input = std::make_unique<fb::RigExecWireOpNodeInput>();
            input->port = p;
            const uint32_t v = d.values[p];
            const uint32_t producer = v == kRigExecInvalidIndex
                                          ? kRigExecInvalidIndex
                                          : layout.producerOf[v];
            if (producer != kRigExecInvalidIndex) {
                input->node = int32_t(producer);
                input->output = OutputPortOf(layout, producer, v);
                node->inputs.push_back(std::move(input));
                continue;
            }
            bool fed = false;
            for (const uint32_t i : hostOf[n])
                if (const eval::OpHostInput &host = layout.hostInputs[i];
                    host.port == p) {
                    input->host = int8_t(host.source);
                    input->object = host.object;
                    fed = true;
                }
            for (const uint32_t i : constantOf[n])
                if (const eval::OpConstant &constant = layout.constants[i];
                    constant.port == p) {
                    input->host = 3;
                    input->constant = constant.bytes;
                    fed = true;
                }
            if (fed)
                node->inputs.push_back(std::move(input));
            else if (v != kRigExecInvalidIndex)
                return Fail(error, "input " + std::string(d.op->ports[p].name) +
                                       " of node " + std::to_string(n) +
                                       " is fed by nothing the file holds");
        }
        graph->nodes.push_back(std::move(node));
    }
    const auto typeIndex = [&](uint32_t type) {
        auto at = std::find(types.begin(), types.end(), type);
        if (at == types.end()) {
            types.push_back(type);
            const RigExecTypeDesc &desc = *registry.TypeAt(type).desc;
            file->manifest->coreTypes.push_back(
                Entry(desc.nameSpace, desc.name, desc.major));
            at = types.end() - 1;
        }
        return uint32_t(at - types.begin());
    };
    for (const auto &[name, output] : op.outputs) {
        RigExecValueRef ref;
        if (!RigExecResolveOutput(*layout.program, output, &ref))
            return Fail(error, "output " + name + " does not resolve");
        auto out = std::make_unique<fb::RigExecWireOpGraphOutput>();
        out->name = name;
        out->node = layout.producerOf[ref.value];
        const RigExecNodeDesc &d = layout.nodes[out->node];
        for (uint32_t o = 0; o < d.values.size(); ++o)
            if ((d.op->ports[o].flags & kRigExecPortOutput) &&
                d.values[o] == ref.value)
                out->port = o;
        out->type = typeIndex(ref.type->Index());
        graph->outputs.push_back(std::move(out));
    }
    for (const eval::OpLookup &lookup : layout.lookups) {
        auto out = std::make_unique<fb::RigExecWireOpLookup>();
        out->source = lookup.source;
        out->object = lookup.object;
        out->part = lookup.part;
        out->read = lookup.read;
        graph->lookups.push_back(std::move(out));
    }
    const std::vector<std::pair<SdfPath, SdfPath>> transforms =
        RigExecBakeTransformPrims(program);
    for (uint32_t w = 0; w < layout.writtenInputs.size(); ++w) {
        const eval::OpWrittenInput &written = layout.writtenInputs[w];
        auto out = std::make_unique<fb::RigExecWireOpWrittenInput>();
        out->kind = written.kind;
        out->object = written.object;
        out->read = written.read;
        std::pair<SdfPath, SdfPath> entry;
        if (written.kind == uint8_t(eval::OpWrittenKind::DeltaBase))
            entry.first = program.deltaBasePaths[written.object];
        else if (written.kind == uint8_t(eval::OpWrittenKind::NativeSource))
            entry.first = program.nativeSources[written.object].path;
        else if (written.kind == uint8_t(eval::OpWrittenKind::XformSeed))
            entry.first =
                program.paths[size_t(program.xformSlots[written.object])];
        else {
            const int k = written.object < program.interveningOf.size()
                              ? program.interveningOf[written.object]
                              : -1;
            if (k < 0)
                return Fail(error, "written input " + std::to_string(w) +
                                       " names no intervening slot");
            entry = {program.paths[written.object].GetParentPath(),
                     program.interveningAnchors[size_t(k)]};
        }
        const auto found =
            std::find(transforms.begin(), transforms.end(), entry);
        if (found == transforms.end())
            return Fail(error, "written input " + std::to_string(w) +
                                   " has no transform input");
        out->transform = int32_t(found - transforms.begin());
        if (eval::OpWrittenKindFree(written.kind)) {
            RigExecValueRef ref;
            if (w >= layout.writtenIds.size() ||
                !RigExecResolveInput(*layout.program,
                                     RigExecInputId{layout.writtenIds[w]},
                                     &ref) ||
                !ref.type)
                return Fail(error, "written input " + std::to_string(w) +
                                       " does not resolve");
            out->type = typeIndex(ref.type->Index());
        }
        graph->writtenInputs.push_back(std::move(out));
    }
    for (const eval::OpHostOutput &output : layout.hostOutputs) {
        auto out = std::make_unique<fb::RigExecWireOpHostOutput>();
        out->node = output.node;
        out->port = output.port;
        out->target = output.target;
        out->object = output.object;
        graph->hostOutputs.push_back(std::move(out));
    }
    for (const eval::OpControlFrames &frames : layout.controlFrames) {
        auto out = std::make_unique<fb::RigExecWireOpControlFrames>();
        out->node = frames.node;
        out->port = frames.port;
        out->slots = frames.slots;
        graph->controlFrames.push_back(std::move(out));
    }
    for (size_t c = 0; c < layout.chains.size(); ++c) {
        const eval::OpChainLayout &chain = layout.chains[c];
        auto out = std::make_unique<fb::RigExecWireOpChain>();
        out->pointChain = chain.pointChain;
        out->bounds = chain.bounds;
        out->members = layout.chainDescs[c].members;
        out->writes = chain.writes;
        graph->chains.push_back(std::move(out));
    }
    file->opGraph = std::move(graph);
    return true;
}

} // namespace rigExec
