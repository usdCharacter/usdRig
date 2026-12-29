#ifndef RIGEXEC_INTERNAL_BAKED_KEY_TABLE_H
#define RIGEXEC_INTERNAL_BAKED_KEY_TABLE_H

#include "rigExec/api/frameReader.h"
#include "rigExec/api/rigDesc.h"

#include "pxr/usd/sdf/path.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

PXR_NAMESPACE_USING_DIRECTIVE

namespace rigExec {

struct RigExecBakedProgramImpl;
class RigExecServedFrames;

struct RigExecBakedPublishedKey {
    SdfPath path;
    uint32_t output = kRigExecInvalidIndex;
    uint32_t element = kRigExecInvalidIndex;
    uint32_t input = kRigExecInvalidIndex;

    bool HostValue() const
    {
        return output == kRigExecInvalidIndex;
    }
};

struct RigExecBakedHostRead {
    uint32_t version = 0;
    bool base = false;
};

struct RigExecBakedHostMatrix {
    RigExecFrameDomain domain = RigExecFrameDomain::WeightFrame;
    uint32_t slot = 0;
};

struct RigExecBakedKeyTable {
    std::array<std::vector<RigExecBakedPublishedKey>, RigExecFrameDomainCount>
        domains;
    std::array<char, RigExecFrameDomainCount> served{};
    std::array<std::vector<uint32_t>, RigExecFrameDomainCount> at;
    std::vector<RigExecOutputId> servedOutputs;
    std::vector<RigExecBakedHostRead> hostReads;
    std::vector<uint32_t> hostSolvers;
    std::vector<RigExecBakedHostMatrix> hostMatrices;
    std::array<uint32_t, RigExecFrameDomainCount> heldStart{};
    uint32_t heldCount = 0;
    uint32_t heldMatrixCount = 0;

    const std::vector<RigExecBakedPublishedKey> &
    Keys(RigExecFrameDomain domain) const
    {
        return domains[size_t(domain)];
    }
    const RigExecBakedPublishedKey *Find(RigExecFrameDomain domain,
                                         const SdfPath &path) const;
};

std::shared_ptr<const RigExecBakedKeyTable>
RigExecBakedBuildKeyTable(const RigExecBakedProgramImpl &program);

/// \p standing after an edit that changed no more of \p program than which
/// properties it moves: a pose's weight or a property chain.
std::shared_ptr<const RigExecBakedKeyTable>
RigExecBakedMoveKeys(const RigExecBakedProgramImpl &program,
                     const RigExecBakedKeyTable &standing);

struct RigExecServedAccess {
    static bool Serve(const RigExecBakedProgramImpl &program,
                      RigExecServedFrames *served, std::string *error);
};

} // namespace rigExec

#endif
