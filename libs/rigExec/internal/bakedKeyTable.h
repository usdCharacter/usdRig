#ifndef RIGEXEC_INTERNAL_BAKED_KEY_TABLE_H
#define RIGEXEC_INTERNAL_BAKED_KEY_TABLE_H

#include "rigExec/api/frameReader.h"
#include "rigExec/api/rigDesc.h"

#include "pxr/usd/sdf/path.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

PXR_NAMESPACE_USING_DIRECTIVE

namespace rigExec {

struct RigExecBakedProgramImpl;

struct RigExecBakedPublishedKey {
    SdfPath path;
    uint32_t output = kRigExecInvalidIndex;
    uint32_t element = kRigExecInvalidIndex;

    bool HostValue() const
    {
        return output == kRigExecInvalidIndex;
    }
};

struct RigExecBakedKeyTable {
    std::array<std::vector<RigExecBakedPublishedKey>, RigExecFrameDomainCount>
        domains;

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

} // namespace rigExec

#endif
