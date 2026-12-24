#ifndef RIGEXEC_API_RUN_STATE_H
#define RIGEXEC_API_RUN_STATE_H

/// A run state is one independent set of values for a compiled program:
/// the inputs a host sets, the values its ops compute and keep from frame
/// to frame, and the outputs of its last evaluation. What compile fixed,
/// such as op settings, stays in the program and is shared by every run
/// state of it. Use one to evaluate a program beside an evaluator without
/// touching it: a what-if pose, a copy that continues from where an
/// evaluator is (RigExecEvaluator::CreateRunState), or a worker that
/// evaluates the same program on another thread.

#include "rigExec/api/evaluator.h"
#include "rigExec/api/view.h"

#include <memory>
#include <string>
#include <thread>
#include <vector>

namespace rigExec {

struct RigExecRunStateData;

/// One range chain of a program compiled with
/// RigExecCompileOptions::hostOrder: ranged nodes over one set of elements
/// that a host runs as one head and then, segment by segment, over groups
/// of elements it cuts itself (RigExecRunState::RunChainRange).
struct RigExecChainDesc {
    /// The member nodes, in the order a range runs through them.
    std::vector<RigExecNodeId> members;
    /// Per member: the member its segment starts at. A segment runs a
    /// group through its members as one step; a member that runs whole is
    /// a segment of its own, run as one group over every element.
    std::vector<uint32_t> segments;
    std::vector<char> whole;
    /// Per member: 1 when the chain keeps its pointwise outputs as one
    /// buffer per group, which GetValue does not return, because only
    /// later members of the chain read them.
    std::vector<char> grouped;
    /// Per member: the earlier members feeding it, and whether through a
    /// neighbourhood input, whose group reads the elements
    /// RigExecRunState::ChainReads names.
    struct Feed {
        uint32_t member = 0;
        bool neighbourhood = false;
    };
    std::vector<std::vector<Feed>> feeds;
};

/// What node \p node of a program reads and writes, by port of its op:
/// the value number (RigExecValueRef::value) a port reads or writes,
/// kRigExecInvalidIndex for an unfed optional input or an input that takes
/// many values, whose values `lists` holds; the node writing an input's
/// value, kRigExecInvalidIndex for one the host writes; and the host's
/// input index for one it writes, else kRigExecInvalidIndex.
struct RigExecNodeDesc {
    const RigExecOpDesc *op = nullptr;
    std::vector<uint32_t> values;
    std::vector<uint32_t> producers;
    std::vector<uint32_t> inputs;
    std::vector<std::vector<uint32_t>> lists;
};

size_t RigExecProgramNodeCount(const RigExecProgram &program);
/// How many batches \p program has, and the nodes of batch \p batch in the
/// order its op runs them. A program compiled without
/// RigExecCompileOptions::hostBatches has one node per batch.
size_t RigExecProgramBatchCount(const RigExecProgram &program);
bool RigExecProgramBatchAt(const RigExecProgram &program, size_t batch,
                           std::vector<RigExecNodeId> *nodes);
bool RigExecProgramNodeAt(const RigExecProgram &program, size_t node,
                          RigExecNodeDesc *desc);

/// How many range chains \p program has, and chain \p chain.
size_t RigExecProgramChainCount(const RigExecProgram &program);
bool RigExecProgramChainAt(const RigExecProgram &program, size_t chain,
                           RigExecChainDesc *desc);

/// Use a run state from one thread at a time: the thread that created it,
/// or, after ReleaseOwner, the next thread that uses it. Run states of one
/// program may evaluate on different threads at once.
class RigExecRunState {
    struct _CreateKey {
        explicit _CreateKey(int)
        {
        }
    };

public:
    RigExecRunState(_CreateKey, std::unique_ptr<RigExecRunStateData> data);
    ~RigExecRunState();
    RigExecRunState(const RigExecRunState &) = delete;
    RigExecRunState &operator=(const RigExecRunState &) = delete;

    /// A run state of \p program with every input at its default value.
    /// Null with \p error as for RigExecEvaluator::Create.
    static std::unique_ptr<RigExecRunState>
    Create(std::shared_ptr<const RigExecProgram> program,
           const RigExecEvaluatorOptions &options = {},
           std::string *error = nullptr);

    /// Opens an edit of this run state's inputs (see inputWriter.h).
    RigExecInputWriter BeginInputEdit();
    /// As RigExecEvaluator::Evaluate, for this run state's values. Ops
    /// that keep history read the history this run state was given when
    /// it was made; evaluating adds none.
    bool Evaluate(std::string *error = nullptr);
    /// As RigExecEvaluator::GetOutput, ViewOutput and ViewFrame.
    const void *GetOutput(RigExecOutputId output,
                          std::string *error = nullptr) const;
    RigExecValueView ViewOutput(RigExecOutputId output,
                                std::string *error = nullptr) const;
    RigExecFrameView ViewFrame(std::string *error = nullptr) const;
    RigExecFrameView ViewOutputs(const RigExecOutputId *outputs, size_t count,
                                 std::string *error = nullptr) const;
    /// A new run state that continues from this one: the same committed
    /// inputs, op state, outputs and history. Call it while no edit of
    /// this run state's inputs is open. It only reads: after ReleaseOwner,
    /// while no thread uses this run state otherwise, several threads may
    /// clone it at once, and none becomes its owner.
    std::unique_ptr<RigExecRunState> Clone() const;
    /// Running a program compiled with RigExecCompileOptions::hostOrder in
    /// a schedule of the host's: every node that does not run in ranges by
    /// RunNode, and every range chain by RunChainHead and then
    /// RunChainRange per segment and group, each after what it reads.
    /// Steps that do not feed each other may run at once on different
    /// threads; so may groups of one segment. A step that fails returns
    /// false with the reason, and the host stops its evaluation.
    ///
    /// Reads input \p input straight from \p value, without copying it,
    /// instead of from the value BeginInputEdit set; null goes back to
    /// that. The host keeps \p value unchanged while a step reads it.
    bool PointInput(RigExecInputId input, const void *value);
    /// Runs node \p node with \p payload, of its op's payload type, in place
    /// of the payload it was compiled with, and checks its inputs again
    /// before it next runs. This run state alone copies it; Clone does not
    /// carry it over. False for a node whose payload cannot be copied or has
    /// declared fields.
    bool SetPayload(RigExecNodeId node, const void *payload);
    /// SetPayload for one declared payload field of one value, by name:
    /// \p value is of the field's type.
    bool SetPayloadField(RigExecNodeId node, const char *field,
                         const void *value);
    /// Has node \p node check its inputs again before it next runs: for a
    /// host that pointed one the program calls fixed at another value.
    bool RevalidateNode(RigExecNodeId node);
    void AcquireInputs();
    /// Reads input \p input, which only range chains' members read through
    /// pointwise inputs, from the groups of elements \p groups lists, without
    /// copying them: a chain whose head is given the same bounds reads
    /// group g where it runs group g. Null goes back to the value
    /// BeginInputEdit set. The host keeps the groups unchanged while a step
    /// reads them.
    bool PointInputGroups(RigExecInputId input, const RigExecOpGroups *groups,
                          std::string *error = nullptr);
    /// As PointInputGroups, for an input range chains' members read through
    /// neighbourhood inputs: \p groups holds one table per group, and the
    /// range of group g reads \p groups[g], whose points the host sets for
    /// the groups that range reads (ChainReads) before it runs it.
    bool PointInputHaloGroups(RigExecInputId input,
                              const RigExecOpGroups *groups,
                              std::string *error = nullptr);
    bool RunNode(RigExecNodeId node, std::string *error = nullptr);
    /// Runs the nodes of batch \p batch (RigExecProgramBatchAt) whose
    /// entry in \p active is not zero, every one when \p active is null,
    /// as one call of its op: one step in place of a RunNode per node. It
    /// runs no node that runs in ranges. A node that fails names itself in
    /// \p failed. Nodes of one batch never run in steps that overlap.
    bool RunBatch(size_t batch, const char *active = nullptr,
                  std::string *error = nullptr,
                  RigExecNodeId *failed = nullptr);
    /// Hands windowed node \p node, which runs next, the host's window:
    /// its earlier frames, where to keep this frame's capture, and whether
    /// it only captures or defers its solve (rigExecGraph/windowHistory.h).
    /// The host keeps what \p lent points at alive while the node runs.
    /// False with the reason when \p node keeps no window.
    bool LendWindow(RigExecNodeId node, const RigExecWindowRun &lent,
                    std::string *error = nullptr);
    /// Prepares every member of chain \p chain for a frame cut into
    /// \p groups groups of elements, group g holding [bounds[g],
    /// bounds[g + 1]). A member that fails names its node in \p failed.
    bool RunChainHead(size_t chain, const int *bounds, uint32_t groups,
                      std::string *error = nullptr,
                      RigExecNodeId *failed = nullptr);
    /// Runs group \p group of the segment starting at member \p segment of
    /// chain \p chain; a member that runs whole runs as group 0, over
    /// every element. A member that fails names its node in \p failed.
    bool RunChainRange(size_t chain, uint32_t segment, uint32_t group,
                       std::string *error = nullptr,
                       RigExecNodeId *failed = nullptr);
    /// The elements, [*lo, *hi), of its neighbourhood input that member
    /// \p member reads for group \p group; known after RunChainHead.
    void ChainReads(size_t chain, uint32_t member, uint32_t group, size_t *lo,
                    size_t *hi) const;
    /// How many elements chain \p chain's members hold this frame, known
    /// after RunChainHead.
    size_t ChainElements(size_t chain) const;
    /// The value \p ref names (RigExecResolveNodeOutput) as the step that
    /// wrote it last left it; null when the program has no such value or
    /// keeps it in its chain's groups.
    const void *GetValue(const RigExecValueRef &ref) const;
    /// The elements of group \p group of the value \p ref names, written
    /// by a member of a range chain, and their count in \p count; null
    /// with a count of 0 when the program has no such value or group.
    /// Valid until the next step writes that value.
    const void *GetGroupValue(const RigExecValueRef &ref, uint32_t group,
                              size_t *count) const;
    /// The scratch range \p group of ranged node \p node keeps
    /// (RigExecOpRangeHandling::scratch), as its last run left it; null
    /// when it keeps none. Valid until that range runs again.
    const void *GetRangeScratch(RigExecNodeId node, uint32_t group) const;

    /// Lets another thread take the run state over: the next call, from
    /// any thread, makes that thread its owner.
    void ReleaseOwner();
    const RigExecProgram &GetProgram() const;
    void PublishHostFrame(bool ok, const std::string &failure = {});
    void TrimPublished();
    size_t PublishedArenaCount() const;
    size_t FrameBlockCount() const;

private:
    friend class RigExecEvaluator;
    /// Debug builds check calls come from the owner thread.
    void _AssertOwner() const;
    /// Debug builds check no other thread owns the run state; claims none.
    void _AssertUnownedOrOwner() const;

    std::unique_ptr<RigExecRunStateData> _data;
    mutable std::thread::id _owner = std::this_thread::get_id();
};

} // namespace rigExec

#endif
