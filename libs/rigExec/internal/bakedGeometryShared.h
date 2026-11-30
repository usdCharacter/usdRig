#ifndef RIGEXEC_BAKED_GEOMETRY_SHARED_H
#define RIGEXEC_BAKED_GEOMETRY_SHARED_H

#include "rigExecSchema/schemaNames.h"

#include "pxr/base/tf/staticTokens.h"
#include "pxr/base/vt/types.h"

PXR_NAMESPACE_USING_DIRECTIVE

// clang-format off
#define RIGEXEC_BAKED_GEOMETRY_TOKENS \
    ((moverFailed, "moverFailed")) \
    ((defaultWeight, rigExec::SchemaAttrText::inputsDefaultWeight)) \
    ((classicLinear, "classicLinear")) \
    ((dualQuaternion, "dualQuaternion")) \
    ((jointIndices, rigExec::SchemaAttrText::rigExecJointIndices)) \
    ((elementSize, rigExec::SchemaAttrText::rigExecElementSize)) \
    ((denseRepresentation, rigExec::SchemaValueText::dense)) \
    ((sparseRepresentation, rigExec::SchemaValueText::sparse)) \
    ((staticWeight, rigExec::SchemaTypeName::RigExecStaticWeight)) \
    ((weightDefault, rigExec::SchemaAttrText::rigExecDefaultWeight)) \
    ((targetSpace, "target")) \
    ((surfaceFrame, "surfaceFrame")) \
    ((operationCycle, "operation cycle")) \
    ((legacyLattice, "legacy")) \
    ((rigExecJointWeights, rigExec::SchemaAttrText::rigExecJointWeights)) \
    ((rigExecSkinningMethod, rigExec::SchemaAttrText::rigExecSkinningMethod)) \
    ((inputsWeight, rigExec::SchemaAttrText::inputsWeight)) \
    ((rigExecActivation, rigExec::SchemaAttrText::rigExecActivation)) \
    ((offsets, rigExec::BlendShapeText::offsets)) \
    ((pointIndices, rigExec::BlendShapeText::pointIndices)) \
    ((blendShapeType, rigExec::BlendShapeText::typeName)) \
    ((rigExecWeightTarget, rigExec::SchemaAttrText::rigExecWeightTarget)) \
    ((radial, "radial"))
// clang-format on

TF_DECLARE_PUBLIC_TOKENS(RigExecBakedGeometryTokens, RIGEXEC_BAKED_GEOMETRY_TOKENS);

namespace rigExec {

bool SamePoints(const VtVec3fArray &a, const VtVec3fArray &b);

} // namespace rigExec

#endif
