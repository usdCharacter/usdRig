#ifndef RIGEXEC_INTERNAL_BAKED_SPLICE_CHAINS_H
#define RIGEXEC_INTERNAL_BAKED_SPLICE_CHAINS_H

/// Property chains a compiled program gains or loses in place: the chain of
/// float math movers that makes a shape's weight out of other shapes', a
/// combination. Build keeps spare chains for them
/// (RigExecBakedPropertyChain::spare). One an edit makes takes the spare of
/// as many revisions, and one that goes leaves a spare behind, so no step is
/// made or renumbered. What reads the chain's result is bound with the
/// shapes (bakedSplice.h). Anything else is a full compile's.

#include "rigExec/internal/bakedProgramImpl.h"

#include <set>
#include <tuple>
#include <string>
#include <utility>
#include <vector>

namespace rigExec {

/// A chain to make: the float property it writes and its movers, each with
/// its schema type, in the order they run.
struct RigExecBakedChainSplice {
    pxr::SdfPath target;
    std::vector<std::pair<pxr::SdfPath, pxr::TfToken>> revisions;
};

/// Whether \p program could take \p chains beside the ones it has but for
/// \p gone, which go first: it keeps room, and room of each one's size.
bool RigExecBakedChainsFit(const RigExecBakedProgramImpl &program,
                           const std::vector<pxr::SdfPath> &gone,
                           const std::vector<RigExecBakedChainSplice> &chains);

/// Takes the chains writing \p gone away and makes \p made, which fit.
/// False, with \p why, when an edit asks for more: \p program may hold
/// part of it by then and must be rebuilt.
bool RigExecBakedSpliceChains(RigExecBakedProgramImpl *program,
                              const std::vector<pxr::SdfPath> &gone,
                              const std::vector<RigExecBakedChainSplice> &made,
                              std::string *why);

/// Once the chains and the shapes are in: whether whatever reads one of
/// \p targets, a chain's now or one's before, reads it as a compile would
/// bind it. False for a reader no splice binds again.
bool RigExecBakedChainReadersSettled(RigExecBakedProgramImpl *program,
                                     const std::set<pxr::SdfPath> &targets,
                                     std::string *why);

/// One step the source watch wakes for a head leaf or an override slot.
struct RigExecBakedWatchedSource {
    bool slot = false;
    uint32_t at = 0;
    uint32_t op = 0;
    bool operator<(const RigExecBakedWatchedSource &o) const
    {
        return std::tie(slot, at, op) < std::tie(o.slot, o.at, o.op);
    }
};

/// Has the source watch wake each step of \p gained for its source and none
/// of \p lost, and the next run build those steps' source keys again.
void
RigExecBakedEditSourceWatch(RigExecBakedProgramImpl *program,
                            const std::set<RigExecBakedWatchedSource> &gained,
                            const std::set<RigExecBakedWatchedSource> &lost);

/// The steps writing property results and pose weights, slot by slot: one
/// pass over the program, at the first question, for all an edit asks.
class RigExecBakedWriters {
public:
    explicit RigExecBakedWriters(const RigExecBakedProgramImpl &program)
        : _program(program)
    {
    }

    /// The step writing \p slot of \p domain, one of the two, or
    /// kRigExecInvalidIndex.
    uint32_t Of(RigExecBakedSlotDomain domain, uint32_t slot) const;

private:
    const RigExecBakedProgramImpl &_program;
    mutable bool _listed = false;
    mutable std::vector<uint32_t> _results, _poseWeights;
};

// bakedProperties.cpp, where Build binds the same.

/// Binds spare chain \p chain to \p target and its \p revisions as Build
/// binds a chain. False, with \p why, for one only Build makes; the chain
/// is bound all the same and is to be unbound.
bool RigExecBakedBindSplicedChain(
    RigExecBakedProgramImpl *program, size_t chain, const pxr::SdfPath &target,
    const std::vector<std::pair<pxr::SdfPath, pxr::TfToken>> &revisions,
    std::string *why);
/// Adds to \p paths what a chain has the program hold of its \p mover.
void RigExecBakedAddPropertyMoverPaths(const pxr::SdfPath &mover,
                                       RigExecBakedChannelPaths *paths);
/// Makes chain \p chain room again.
void RigExecBakedUnbindSplicedChain(RigExecBakedProgramImpl *program,
                                    size_t chain);
/// What the step of revision \p part of chain \p chain reads beside the
/// chain's own versions: other chains' final versions, head leaves,
/// override slots and pose weights.
void RigExecBakedSplicedStepReads(const RigExecBakedProgramImpl &program,
                                  size_t chain, size_t part,
                                  std::set<uint32_t> *versions,
                                  std::set<uint32_t> *leaves,
                                  std::set<uint32_t> *slots,
                                  std::set<uint32_t> *poseWeights);
/// Binds key \p k of \p leaves, new to the program, to the chains: the
/// version it reads and its reader walk, when a chain writes what it reads.
/// False, with \p why, for a read only Build binds.
bool RigExecBakedBindSplicedPathLeaf(RigExecBakedProgramImpl *program,
                                     RigExecBakedPathLeaves *leaves, size_t k,
                                     std::string *why);
/// What the head of an op chain, \p step, reads of the property versions
/// for its members' path leaves as they stand, as Build declares it: the
/// reader walks, and the reads with Build's repeats.
void RigExecBakedSplicedHeadReads(const RigExecBakedProgramImpl &program,
                                  const RigExecBakedStep &step,
                                  std::vector<int> *walks,
                                  std::vector<RigExecBakedSlotRange> *reads);
/// Unfiles the head leaves of \p idle nothing reads any more.
void RigExecBakedUnfileIdleHeads(RigExecBakedProgramImpl *program,
                                 const std::set<uint32_t> &idle);

} // namespace rigExec

#endif
