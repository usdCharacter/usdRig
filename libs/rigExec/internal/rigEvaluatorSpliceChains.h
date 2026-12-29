#ifndef RIGEXEC_INTERNAL_RIG_EVALUATOR_SPLICE_CHAINS_H
#define RIGEXEC_INTERNAL_RIG_EVALUATOR_SPLICE_CHAINS_H

/// What a settle works out of the property chains an edit reaches, before it
/// writes any of it (rigEvaluatorSpliceChains.cpp).

#include "rigExec/internal/bakedSpliceChains.h"
#include "rigExec/internal/rigEvaluatorInternal.h"

#include <map>
#include <set>
#include <string>
#include <vector>

namespace rigExec {

struct RigExecRigEvaluator::_ChainSplice {
    bool any = false;
    /// The targets of the chains that go, and the chains that come: one
    /// changed is both.
    std::vector<SdfPath> gone;
    std::vector<RigExecBakedChainSplice> made;
    /// Every target named in either, and the shapes they are weights of.
    std::set<SdfPath> targets, shapes;
    /// The movers of the chains that go and of the chains that come.
    std::set<SdfPath> out, in;
    /// _propertyChains and _movers once the edit is in.
    std::map<SdfPath, std::vector<_PropertyRevision>> chains;
    std::vector<RigExecMoverRecord> movers;
    /// The digest's Movers segment then, its blocks and where the blend
    /// shape movers' hashes are in it; and the stretches of the segment as it
    /// stands that stay, each where it starts and how long it is.
    std::string text;
    /// What of it is new, a line to a mover.
    std::string written;
    std::vector<std::pair<size_t, size_t>> kept;
    std::vector<_MoverBlock> blocks;
    std::vector<size_t> blendAt;
    /// What the movers that come wrote, and read.
    std::map<SdfPath, _CertainFootprint> certain;
    std::vector<_DigestFootprint> wrote;
    std::map<SdfPath, std::string> connected;
};

} // namespace rigExec

#endif
