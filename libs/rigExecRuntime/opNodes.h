#ifndef RIGEXEC_RUNTIME_OP_NODES_H
#define RIGEXEC_RUNTIME_OP_NODES_H

/// File.op_graph in the runtime: Open resolves its ops and types against
/// the op registry, decodes its payloads and compiles it for the common
/// graph's schedule; its OpNode, OpChainHead and OpChainRange steps run it
/// (rigExecEvalCore/opSteps.h).

#include "rigExec/api/evaluator.h"
#include "rigExec/api/registry.h"
#include "rigExecEvalCore/opSteps.h"
#include "rigExecMath/realMath.h"
#include "rigExecRuntime/values.h"

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace rigExec {

struct RrProgram;

/// A published output: its name, the program output and its type.
struct RrOpNodeOutput {
    std::string name;
    RigExecOutputId id;
    uint32_t type = kRigExecInvalidIndex;
};

struct RrOpNodes {
    eval::OpStepLayout layout;
    std::unique_ptr<eval::OpStepState> state;
    std::vector<RrOpNodeOutput> outputs;
    /// Per node: the property chain and part (1 to its revision count) it
    /// runs, or kRigExecInvalidIndex for a node of no property chain.
    std::vector<uint32_t> propertyChain, propertyPart;
    /// Per node: the weight object whose packet it stores, or
    /// kRigExecInvalidIndex.
    std::vector<uint32_t> weightObject;
    /// Per lookup: the points a ChainVersion lookup gathers, owned by the
    /// one step that resolves it.
    std::vector<std::vector<RrVec3f>> chainVersionGather;
    /// Per node: the commit whose PoseCommit it runs, or
    /// kRigExecInvalidIndex.
    std::vector<uint32_t> commit;
    /// Per node: the constraint commit whose mover it solves or whose delta
    /// it measures, or kRigExecInvalidIndex.
    std::vector<uint32_t> constraint;
    /// Per node: the solver it runs for, or kRigExecInvalidIndex.
    std::vector<uint32_t> solver;
    /// Per solver: the frames its op output leads with that are no joint of
    /// its aggregate (an FK chain's start frame).
    std::vector<uint8_t> solverLeading;
    eval::OpMatchOutputs matchOutputs;
    eval::OpFrameProducers producers;
    std::vector<uint32_t> deltaBaseInputs, nativeInputs, xformInputs,
        interveningInputs;
    std::vector<int32_t> deltaTransforms, nativeTransforms, xformTransforms,
        interveningTransforms;
    std::vector<std::vector<uint32_t>> interveningReads;
    std::vector<char> interveningChanged;
};

/// Builds \p program's op nodes from its file, when it holds any. False
/// with the reason for an op or type the registry does not know, a port
/// past its op's, a payload that does not decode, a constant or connection
/// of another type, a program the op core refuses, or range chains that
/// are not the file's.
bool RrOpenOpNodes(RrProgram *program, std::string *error);

bool RrRunOpStep(RrProgram *program, size_t step, std::string *error);
bool RrServedFrame(const RrProgram &program,
                   const std::vector<eval::OpFrameProducer> &producers,
                   size_t at, RrPointFrame *frame);
bool RrServedMatrix(const RrProgram &program,
                    const std::vector<eval::OpFrameProducer> &producers,
                    size_t at, RrMat4r *matrix);
bool RrServedSolverFrames(const RrProgram &program, size_t solver,
                          std::vector<RrPointFrame> *frames);
bool RrNativeFrame(const RrProgram &program, size_t k, RrPointFrame *frame,
                   bool *ok);
bool RrXformSeed(const RrProgram &program, size_t k, RrPointFrame *frame,
                 RrMat4r *matrix);
bool RrDeltaBase(const RrProgram &program, size_t k, RrMat4r *matrix, bool *ok);
RrMat4r RrIntervening(const RrProgram &program, size_t slot);
bool RrWriteStageInputs(RrProgram *program, std::string *error);
bool RrStageInputKey(const RrProgram &program, size_t step, std::string *key);
bool RrStageInputSeeds(const RrProgram &program, size_t step);
void RrClearStageInputSeeds(RrProgram *program);
bool RrRunOpBatch(RrProgram *program, const size_t *steps, size_t count);
uint64_t RrOpValueVersion(const RrProgram *program, uint32_t domain,
                          uint32_t slot);

} // namespace rigExec

#endif
