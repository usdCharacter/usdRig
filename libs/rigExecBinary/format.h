// The .rigexec file format: one FlatBuffer, schema libs/rigExecBinary/
// rigexec.fbs, file identifier "REXB". The generated object API types live in
// namespace rigExec::fb with the RigExecWire prefix (RigExecWireFile,
// RigExecWireSolver, ...) and are aliased into namespace rigExec under the same
// names; the schema's math and POD structs map onto the value types of
// rigExecBinary/wireTypes.h through the Pack/UnPack pairs declared here. Open
// is the decoder and Write the encoder: there is no hand-written schema codec.
// An optional versioned lossless transport wraps the same validated FlatBuffer;
// raw files remain accepted.
#ifndef RIGEXEC_BINARY_FORMAT_H
#define RIGEXEC_BINARY_FORMAT_H

#include "rigExecBinary/wireTypes.h"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace rigExec {
namespace fb {
struct Vec3d;
struct Vec3f;
struct Vec2f;
struct Vec3i;
struct Matrix4d;
struct Landmarks;
struct Frame;
struct IntPair;
struct UIntPair;
struct Bool3;
struct F64;
struct F32;
struct ReadPhase;
struct PropertyInputCandidate;
struct AncestorRead;
struct ConstraintSource;
struct TwoBoneIkParams;
struct SplineIkParams;
} // namespace fb
} // namespace rigExec

// The native-type conversions the generated code calls by name: Pack<Name>
// and UnPack<Name> per struct, plus an unsuffixed Pack for the structs a
// table holds as an optional field (Value, PathValue). Each copies the
// stored bits unchanged.
namespace flatbuffers {
inline rigExec::fb::Vec3d PackVec3d(const rigExec::RigExecWireVec3d &value);
inline rigExec::RigExecWireVec3d UnPackVec3d(const rigExec::fb::Vec3d &value);
inline rigExec::fb::Vec3f PackVec3f(const rigExec::RigExecWireVec3f &value);
inline rigExec::RigExecWireVec3f UnPackVec3f(const rigExec::fb::Vec3f &value);
inline rigExec::fb::Vec2f PackVec2f(const rigExec::RigExecWireVec2f &value);
inline rigExec::RigExecWireVec2f UnPackVec2f(const rigExec::fb::Vec2f &value);
inline rigExec::fb::Vec3i PackVec3i(const rigExec::RigExecWireVec3i &value);
inline rigExec::RigExecWireVec3i UnPackVec3i(const rigExec::fb::Vec3i &value);
inline rigExec::fb::Matrix4d
PackMatrix4d(const rigExec::RigExecWireMatrix4d &value);
inline rigExec::RigExecWireMatrix4d
UnPackMatrix4d(const rigExec::fb::Matrix4d &value);
inline rigExec::fb::Landmarks
PackLandmarks(const rigExec::RigExecWireLandmarks &value);
inline rigExec::RigExecWireLandmarks
UnPackLandmarks(const rigExec::fb::Landmarks &value);
inline rigExec::fb::Frame PackFrame(const rigExec::RigExecWireFrame &value);
inline rigExec::RigExecWireFrame UnPackFrame(const rigExec::fb::Frame &value);
inline rigExec::fb::IntPair
PackIntPair(const rigExec::RigExecWireIntPair &value);
inline rigExec::RigExecWireIntPair
UnPackIntPair(const rigExec::fb::IntPair &value);
inline rigExec::fb::UIntPair
PackUIntPair(const rigExec::RigExecWireUIntPair &value);
inline rigExec::RigExecWireUIntPair
UnPackUIntPair(const rigExec::fb::UIntPair &value);
inline rigExec::fb::Bool3 PackBool3(const rigExec::RigExecWireBool3 &value);
inline rigExec::RigExecWireBool3 UnPackBool3(const rigExec::fb::Bool3 &value);
inline rigExec::fb::F64 PackF64(const double &value);
inline double UnPackF64(const rigExec::fb::F64 &value);
inline rigExec::fb::F32 PackF32(const float &value);
inline float UnPackF32(const rigExec::fb::F32 &value);
inline rigExec::fb::PropertyInputCandidate PackPropertyInputCandidate(
    const rigExec::RigExecWirePropertyInputCandidate &value);
inline rigExec::RigExecWirePropertyInputCandidate
UnPackPropertyInputCandidate(const rigExec::fb::PropertyInputCandidate &value);
inline rigExec::fb::ReadPhase
PackReadPhase(const rigExec::RigExecWireReadPhase &value);
inline rigExec::RigExecWireReadPhase
UnPackReadPhase(const rigExec::fb::ReadPhase &value);
inline rigExec::fb::AncestorRead
PackAncestorRead(const rigExec::RigExecWireAncestorRead &value);
inline rigExec::RigExecWireAncestorRead
UnPackAncestorRead(const rigExec::fb::AncestorRead &value);
inline rigExec::fb::ConstraintSource
PackConstraintSource(const rigExec::RigExecWireConstraintSource &value);
inline rigExec::RigExecWireConstraintSource
UnPackConstraintSource(const rigExec::fb::ConstraintSource &value);
inline rigExec::fb::TwoBoneIkParams
PackTwoBoneIkParams(const rigExec::RigExecWireTwoBoneIkParams &value);
inline rigExec::RigExecWireTwoBoneIkParams
UnPackTwoBoneIkParams(const rigExec::fb::TwoBoneIkParams &value);
inline rigExec::fb::SplineIkParams
PackSplineIkParams(const rigExec::RigExecWireSplineIkParams &value);
inline rigExec::RigExecWireSplineIkParams
UnPackSplineIkParams(const rigExec::fb::SplineIkParams &value);

inline rigExec::fb::F64 Pack(const double &value);
inline rigExec::fb::F32 Pack(const float &value);
inline rigExec::fb::Vec2f Pack(const rigExec::RigExecWireVec2f &value);
inline rigExec::fb::Vec3d Pack(const rigExec::RigExecWireVec3d &value);
inline rigExec::fb::Vec3f Pack(const rigExec::RigExecWireVec3f &value);
inline rigExec::fb::Vec3i Pack(const rigExec::RigExecWireVec3i &value);
inline rigExec::fb::Matrix4d Pack(const rigExec::RigExecWireMatrix4d &value);
} // namespace flatbuffers

#include "rigExecBinary/generated/rigexec_generated.h"

namespace flatbuffers {

inline rigExec::fb::Vec3d
PackVec3d(const rigExec::RigExecWireVec3d &value)
{
    return rigExec::fb::Vec3d(value[0], value[1], value[2]);
}

inline rigExec::RigExecWireVec3d
UnPackVec3d(const rigExec::fb::Vec3d &value)
{
    return {{value.x(), value.y(), value.z()}};
}

inline rigExec::fb::Vec3f
PackVec3f(const rigExec::RigExecWireVec3f &value)
{
    return rigExec::fb::Vec3f(value[0], value[1], value[2]);
}

inline rigExec::RigExecWireVec3f
UnPackVec3f(const rigExec::fb::Vec3f &value)
{
    return {{value.x(), value.y(), value.z()}};
}

inline rigExec::fb::Vec2f
PackVec2f(const rigExec::RigExecWireVec2f &value)
{
    return rigExec::fb::Vec2f(value[0], value[1]);
}

inline rigExec::RigExecWireVec2f
UnPackVec2f(const rigExec::fb::Vec2f &value)
{
    return {{value.x(), value.y()}};
}

inline rigExec::fb::Vec3i
PackVec3i(const rigExec::RigExecWireVec3i &value)
{
    return rigExec::fb::Vec3i(value[0], value[1], value[2]);
}

inline rigExec::RigExecWireVec3i
UnPackVec3i(const rigExec::fb::Vec3i &value)
{
    return {{value.x(), value.y(), value.z()}};
}

inline rigExec::fb::Matrix4d
PackMatrix4d(const rigExec::RigExecWireMatrix4d &value)
{
    return rigExec::fb::Matrix4d(
        ::flatbuffers::span<const double, 16>(value.data(), 16));
}

inline rigExec::RigExecWireMatrix4d
UnPackMatrix4d(const rigExec::fb::Matrix4d &value)
{
    rigExec::RigExecWireMatrix4d out;
    for (::flatbuffers::uoffset_t i = 0; i < 16; ++i) {
        out[i] = value.m()->Get(i);
    }
    return out;
}

inline rigExec::fb::Landmarks
PackLandmarks(const rigExec::RigExecWireLandmarks &value)
{
    const rigExec::fb::Vec3d points[4] = {
        PackVec3d(value[0]), PackVec3d(value[1]), PackVec3d(value[2]),
        PackVec3d(value[3])};
    return rigExec::fb::Landmarks(
        ::flatbuffers::span<const rigExec::fb::Vec3d, 4>(points, 4));
}

inline rigExec::RigExecWireLandmarks
UnPackLandmarks(const rigExec::fb::Landmarks &value)
{
    rigExec::RigExecWireLandmarks out;
    for (::flatbuffers::uoffset_t i = 0; i < 4; ++i) {
        out[i] = UnPackVec3d(*value.p()->Get(i));
    }
    return out;
}

inline rigExec::fb::Frame
PackFrame(const rigExec::RigExecWireFrame &value)
{
    const rigExec::fb::Vec3d points[4] = {
        PackVec3d(value.points[0]), PackVec3d(value.points[1]),
        PackVec3d(value.points[2]), PackVec3d(value.points[3])};
    return rigExec::fb::Frame(
        ::flatbuffers::span<const rigExec::fb::Vec3d, 4>(points, 4),
        value.flags);
}

inline rigExec::RigExecWireFrame
UnPackFrame(const rigExec::fb::Frame &value)
{
    rigExec::RigExecWireFrame out;
    for (::flatbuffers::uoffset_t i = 0; i < 4; ++i) {
        out.points[i] = UnPackVec3d(*value.p()->Get(i));
    }
    out.flags = value.flags();
    return out;
}

inline rigExec::fb::IntPair
PackIntPair(const rigExec::RigExecWireIntPair &value)
{
    return rigExec::fb::IntPair(value.first, value.second);
}

inline rigExec::RigExecWireIntPair
UnPackIntPair(const rigExec::fb::IntPair &value)
{
    return {value.first(), value.second()};
}

inline rigExec::fb::UIntPair
PackUIntPair(const rigExec::RigExecWireUIntPair &value)
{
    return rigExec::fb::UIntPair(value.first, value.second);
}

inline rigExec::RigExecWireUIntPair
UnPackUIntPair(const rigExec::fb::UIntPair &value)
{
    return {value.first(), value.second()};
}

inline rigExec::fb::Bool3
PackBool3(const rigExec::RigExecWireBool3 &value)
{
    return rigExec::fb::Bool3(value[0], value[1], value[2]);
}

inline rigExec::RigExecWireBool3
UnPackBool3(const rigExec::fb::Bool3 &value)
{
    return {{value.x(), value.y(), value.z()}};
}

inline rigExec::fb::F64
PackF64(const double &value)
{
    return rigExec::fb::F64(value);
}

inline double
UnPackF64(const rigExec::fb::F64 &value)
{
    return value.v();
}

inline rigExec::fb::F32
PackF32(const float &value)
{
    return rigExec::fb::F32(value);
}

inline float
UnPackF32(const rigExec::fb::F32 &value)
{
    return value.v();
}

inline rigExec::fb::F64
Pack(const double &value)
{
    return PackF64(value);
}
inline rigExec::fb::F32
Pack(const float &value)
{
    return PackF32(value);
}
inline rigExec::fb::Vec2f
Pack(const rigExec::RigExecWireVec2f &value)
{
    return PackVec2f(value);
}

inline rigExec::fb::PropertyInputCandidate
PackPropertyInputCandidate(
    const rigExec::RigExecWirePropertyInputCandidate &value)
{
    return rigExec::fb::PropertyInputCandidate(
        value.slot, rigExec::fb::PropertyCandidateKind(value.kind),
        value.version, value.raw, value.poseWeight, value.crossDomain);
}

inline rigExec::RigExecWirePropertyInputCandidate
UnPackPropertyInputCandidate(const rigExec::fb::PropertyInputCandidate &value)
{
    return {value.slot(), uint8_t(value.kind()), value.version(),
            value.raw(),  value.poseWeight(),    value.crossDomain()};
}

inline rigExec::fb::ReadPhase
PackReadPhase(const rigExec::RigExecWireReadPhase &value)
{
    return rigExec::fb::ReadPhase(value.kind, value.prim);
}

inline rigExec::RigExecWireReadPhase
UnPackReadPhase(const rigExec::fb::ReadPhase &value)
{
    rigExec::RigExecWireReadPhase out;
    out.kind = value.kind();
    out.prim = value.prim();
    return out;
}

inline rigExec::fb::AncestorRead
PackAncestorRead(const rigExec::RigExecWireAncestorRead &value)
{
    return rigExec::fb::AncestorRead(value.slot, value.fin, value.base);
}

inline rigExec::RigExecWireAncestorRead
UnPackAncestorRead(const rigExec::fb::AncestorRead &value)
{
    rigExec::RigExecWireAncestorRead out;
    out.slot = value.slot();
    out.fin = value.fin();
    out.base = value.base();
    return out;
}

inline rigExec::fb::ConstraintSource
PackConstraintSource(const rigExec::RigExecWireConstraintSource &value)
{
    return rigExec::fb::ConstraintSource(
        PackFrame(value.frame), value.normalizedWeight,
        PackVec3d(value.translationOffset),
        PackVec3d(value.rotationOffsetDegrees));
}

inline rigExec::RigExecWireConstraintSource
UnPackConstraintSource(const rigExec::fb::ConstraintSource &value)
{
    rigExec::RigExecWireConstraintSource out;
    out.frame = UnPackFrame(value.frame());
    out.normalizedWeight = value.normalizedWeight();
    out.translationOffset = UnPackVec3d(value.translationOffset());
    out.rotationOffsetDegrees = UnPackVec3d(value.rotationOffsetDegrees());
    return out;
}

inline rigExec::fb::TwoBoneIkParams
PackTwoBoneIkParams(const rigExec::RigExecWireTwoBoneIkParams &value)
{
    return rigExec::fb::TwoBoneIkParams(value.upperLength, value.lowerLength,
                                        value.stretch, value.softness,
                                        value.preferredBendRadians);
}

inline rigExec::RigExecWireTwoBoneIkParams
UnPackTwoBoneIkParams(const rigExec::fb::TwoBoneIkParams &value)
{
    rigExec::RigExecWireTwoBoneIkParams out;
    out.upperLength = value.upperLength();
    out.lowerLength = value.lowerLength();
    out.stretch = value.stretch();
    out.softness = value.softness();
    out.preferredBendRadians = value.preferredBendRadians();
    return out;
}

inline rigExec::fb::SplineIkParams
PackSplineIkParams(const rigExec::RigExecWireSplineIkParams &value)
{
    return rigExec::fb::SplineIkParams(
        value.preserveVolume, value.midFollowWeight, value.roll, value.twist,
        value.minLengthRatio, value.aimRootTangent);
}

inline rigExec::RigExecWireSplineIkParams
UnPackSplineIkParams(const rigExec::fb::SplineIkParams &value)
{
    rigExec::RigExecWireSplineIkParams out;
    out.preserveVolume = value.preserveVolume();
    out.midFollowWeight = value.midFollowWeight();
    out.roll = value.roll();
    out.twist = value.twist();
    out.minLengthRatio = value.minLengthRatio();
    out.aimRootTangent = value.aimRootTangent();
    return out;
}

inline rigExec::fb::Vec3d
Pack(const rigExec::RigExecWireVec3d &value)
{
    return PackVec3d(value);
}

inline rigExec::fb::Vec3f
Pack(const rigExec::RigExecWireVec3f &value)
{
    return PackVec3f(value);
}

inline rigExec::fb::Vec3i
Pack(const rigExec::RigExecWireVec3i &value)
{
    return PackVec3i(value);
}

inline rigExec::fb::Matrix4d
Pack(const rigExec::RigExecWireMatrix4d &value)
{
    return PackMatrix4d(value);
}

} // namespace flatbuffers

namespace rigExec {

// The generated object types under the RigExecWire names the runtime, the
// bake and the tests use.
using RigExecWireFile = fb::RigExecWireFile;
using RigExecWireValue = fb::RigExecWireValue;
using RigExecWireIntArray = fb::RigExecWireIntArray;
using RigExecWireFloatArray = fb::RigExecWireFloatArray;
using RigExecWireDoubleArray = fb::RigExecWireDoubleArray;
using RigExecWireVec2fArray = fb::RigExecWireVec2fArray;
using RigExecWireVec3fArray = fb::RigExecWireVec3fArray;
using RigExecWireIntList = fb::RigExecWireIntList;
using RigExecWireUintList = fb::RigExecWireUintList;
using RigExecWireFloatList = fb::RigExecWireFloatList;
using RigExecWireDoubleList = fb::RigExecWireDoubleList;
using RigExecWireAncestorReadList = fb::RigExecWireAncestorReadList;
using RigExecWireInput = fb::RigExecWireInput;
using RigExecWireSlotMeta = fb::RigExecWireSlotMeta;
using RigExecWireConstants = fb::RigExecWireConstants;
using RigExecWireStep = fb::RigExecWireStep;
using RigExecWireCluster = fb::RigExecWireCluster;
using RigExecWireClustering = fb::RigExecWireClustering;
using RigExecWireClusterSet = fb::RigExecWireClusterSet;
using RigExecWireCones = fb::RigExecWireCones;
using RigExecWireLadder = fb::RigExecWireLadder;
using RigExecWireRbf = fb::RigExecWireRbf;
using RigExecWirePoseInterpolator = fb::RigExecWirePoseInterpolator;
using RigExecWireSplineIkRest = fb::RigExecWireSplineIkRest;
using RigExecWireSolver = fb::RigExecWireSolver;
using RigExecWireConstraint = fb::RigExecWireConstraint;
using RigExecWireWalkStep = fb::RigExecWireWalkStep;
using RigExecWireCommit = fb::RigExecWireCommit;
using RigExecWireConstraintArrays = fb::RigExecWireConstraintArrays;
using RigExecWireNativeSource = fb::RigExecWireNativeSource;
using RigExecWireComposeGroup = fb::RigExecWireComposeGroup;
using RigExecWireFrameVersion = fb::RigExecWireFrameVersion;
using RigExecWireSpaceSwitch = fb::RigExecWireSpaceSwitch;
using RigExecWireAvarBinding = fb::RigExecWireAvarBinding;
using RigExecWireDomainPose = fb::RigExecWireDomainPose;
using RigExecWireProviderFrameInput = fb::RigExecWireProviderFrameInput;
using RigExecWireProviderRefreshCarry = fb::RigExecWireProviderRefreshCarry;
using RigExecWireProviderRefresh = fb::RigExecWireProviderRefresh;
using RigExecWireBlendSampleBinding = fb::RigExecWireBlendSampleBinding;
using RigExecWireBlendSampleBindingList = fb::RigExecWireBlendSampleBindingList;
using RigExecWireRevisionBinding = fb::RigExecWireRevisionBinding;
using RigExecWireBlendSample = fb::RigExecWireBlendSample;
using RigExecWireBlendChannel = fb::RigExecWireBlendChannel;
using RigExecWireChunk = fb::RigExecWireChunk;
using RigExecWireSkinTopology = fb::RigExecWireSkinTopology;
using RigExecWirePathValue = fb::RigExecWirePathValue;
using RigExecWirePathRead = fb::RigExecWirePathRead;
using RigExecWireRevision = fb::RigExecWireRevision;
using RigExecWireDerived = fb::RigExecWireDerived;
using RigExecWireChain = fb::RigExecWireChain;
using RigExecWireWeightObject = fb::RigExecWireWeightObject;
using RigExecWireWeightField = fb::RigExecWireWeightField;
using RigExecWireDomainGeometry = fb::RigExecWireDomainGeometry;
using RigExecWirePropertyRevision = fb::RigExecWirePropertyRevision;
using RigExecWirePropertyChain = fb::RigExecWirePropertyChain;
using RigExecWirePhasedConsumer = fb::RigExecWirePhasedConsumer;
using RigExecWirePointsBinding = fb::RigExecWirePointsBinding;

// The schema's index structs, read through accessors (domain(), name()).
using RigExecWireSlotRange = fb::SlotRange;
using RigExecWirePathNode = fb::PathNode;
using RigExecWireInputSlot = fb::InputSlot;
using RigExecWireFrameRecord = fb::FrameRecord;
using RigExecWirePointVersion = fb::PointVersion;

// The schema's enums, whose enumerators keep their names.
using RigExecWireStepKind = fb::StepKind;
using RigExecWireSlotDomain = fb::SlotDomain;
using RigExecWireSlotKind = fb::SlotKind;
using RigExecWireInputTag = fb::InputTag;
using RigExecWireArraySource = fb::ArraySource;
using RigExecWireReadMode = fb::ReadMode;
using RigExecWireExternalDeclaredInput = fb::RigExecWireExternalDeclaredInput;
using RigExecWireInputReadFlags = fb::InputReadFlags;
using RigExecWireInputSlotFlags = fb::InputSlotFlags;
using RigExecWirePathKind = fb::PathKind;
using RigExecWirePathTag = fb::PathTag;
using RigExecWirePropertyValueType = fb::PropertyValueType;
using RigExecWirePropertyOp = fb::PropertyOp;

/// Bits of RigExecWireConstraint::flags (fb::ConstraintFlags).
inline constexpr uint8_t RigExecWireConstraintBlendShear =
    uint8_t(fb::ConstraintFlags::BlendShear);
inline constexpr uint8_t RigExecWireConstraintWorldUpRotationOnly =
    uint8_t(fb::ConstraintFlags::WorldUpRotationOnly);
inline constexpr uint8_t RigExecWireConstraintRadialBlend =
    uint8_t(fb::ConstraintFlags::RadialBlend);
inline constexpr uint8_t RigExecWireConstraintPreserveJointOrientation =
    uint8_t(fb::ConstraintFlags::PreserveJointOrientation);

/// The format version every writer writes; every change to rigexec.fbs or to
/// what its records mean bumps it.
///
/// Format 21 adds the extended Delta Mush, lattice and surface settings
/// (RigExecFormatExtendedSettingNames): mover attributes the revision reads
/// through its path reads and leaf sites, and frame providers held as its
/// influences. A format-20 file holds none of them, so its Delta Mush,
/// lattice and surface revisions play the legacy deformers. Format 21 also
/// adds affine frame expressions to the provider program.
///
/// Format 22 adds the IK/FK match constraint's fields to Constraint
/// (ik_fk_match and the match_* fields). A format-21 file holds no match.
///
/// Format 23 adds the property movers' quantize and path operations: a path
/// revision names its curve's points slot and carries its uniform settings
/// (PropertyRevision.path_*).
///
/// Format 24 adds RigLogic's radial-basis solves to PoseInterpolator (method
/// and its extra driver slots) and three pose-solver kernels to RbfKernel, and
/// two more solves to the same table: an ML mover's network (network, mask,
/// float value inputs, any number of them) and animated maps (maps,
/// primvar_slots, primvar_sources).
///
/// Format 25 adds windowed operations (File.windowed_ops, whose solve reads the
/// inputs it captured over earlier ticks) and the harmonics constraint's fields
/// to Constraint (harmonics and the harmonics_* fields, window).
///
/// Format 26 changes the cloth mover's external revision
/// (rigExecBinary/clothPlayback.h): its compiled rig is RCL3, which adds
/// rigExec:maxWindowFrames and the material model (constraint profiles,
/// resolved bindings, painted maps, UVs), and its declared inputs add
/// rigExec:maxWindowFrames after rigExec:windowFrames, then the model's
/// reads after the colliders. A format-25 file's cloth compiled rig is RCL1 and
/// plays as exported: its inputs at their format-25 slots, no reach-back
/// window and no material model. The tables are unchanged.
///
/// Format 27 admits volume falloff sample arrays through the existing typed
/// path-read rows.
///
/// Format 28 admits Smooth and DeltaMush as Range ops: a group step for part k
/// also reads the groups of its entering version holding a point group k's
/// results read (its halo: a smooth's edge neighbours, a delta mush's smoothing
/// region), declared as their RevisionOut slots. Format 29 lets sparse
/// target-space blends carry channel keys on chunks and read those weights at
/// each chunk. Format 30 admits Range DQ skins and independent Range status
/// summaries.
///
/// Format 31 adds 2D skeletons, joint groups, unclamped animated maps and
/// scalar primvar chains: Solver.skeleton2d (a RigExecSkeleton2d over nested
/// RigExecJoint bones with RigExecBone2dAPI: the per-bone setup in solve order,
/// child-joint tips, space-switch parent spaces, target candidates, control
/// bones and factors, and its channel and switch selector inputs; its start
/// frame is the row's start and its outside parent spaces are the row's
/// controls), Solver.joint_groups with joint_group_members,
/// joint_group_selectors and joint_group_parents (the RigExecJointGroupAPI
/// groups of a RigExecFkChain or RigExecSkeleton2d and one active-member read
/// each), AnimatedMaps.map_unclamped (one byte per map, 1 where
/// rigExec:clampOutput is false; absent when every map clamps) and
/// File.scalar_primvar_chains (the property chains published as constant
/// primvars).
///
/// Format 32 adds RevisionBinding.normals_per_corner and normals_left_handed: a
/// RecomputeNormals target's faceVarying layout and leftHanded orientation.
///
/// Format 33 adds File.manifest: the stable id of every revision op, property
/// op, provider op and value type ordinal (rigExecBinary/manifest.h). Open
/// maps a file's ordinals to this build's through it.
///
/// Format 34 adds ConstraintFlags.PreserveJointOrientation: a SingleChainIK
/// constraint's rigExec:orientationMode "preserve".
///
/// Format 35 adds File.op_graph and Manifest.core_ops and core_types, which
/// name the ops and types its nodes use.
///
/// Format 36 runs op_graph's nodes as steps of the common graph (OpNode,
/// OpChainHead and OpChainRange, on the OpValue and OpGroupValue domains),
/// feeds node inputs from a point chain's vertex groups or a joint's final
/// matrix, and gives each range chain its point chain and group bounds
/// (OpGraph.chains). It retires format 35's one OpGraph step.
///
/// Format 37 runs each property revision as an op node (OpNode steps):
/// node inputs read the rig through OpGraph.lookups, and node values are
/// stored in property versions through OpGraph.host_outputs. It retires the
/// PropertyRevision step.
///
/// Format 38 places each volume weight by a VolumePlacement op node
/// (OpNode steps): its frame input reads a pose version through an
/// OpGraph.lookups source 1 entry, and its placement is stored through
/// OpGraph.host_outputs targets 1 and 2. It retires the VolumePlacements
/// step.
///
/// Format 39 builds each weight object's packet by a StaticWeights,
/// DynamicWeights, CombineWeights or VolumeWeights op node (OpNode steps):
/// its inputs read the weight object through OpGraph.lookups source 2, a
/// volume's frame through source 1, and its packet is stored through
/// OpGraph.host_outputs target 3. It retires the WeightPacket step.
///
/// Format 40 weighs each weight field by op nodes (OpNode steps), one per
/// weight object of the field: StaticWeightField, DynamicWeightField,
/// CombineWeightFields or a Sphere, Plane or Curve weight. Their inputs read
/// the field's weight objects through OpGraph.lookups source 4, a current
/// revision's entering points through source 3, and the field's weights are
/// stored through OpGraph.host_outputs target 5. It retires the WeightField
/// step.
///
/// Format 41 runs each provider's final and base matrix as a ProviderMatrix
/// op node and each frame record's matrix as a FrameMatrix op node (OpNode
/// steps). Their inputs read a slot's rest frame through OpGraph.lookups
/// source 20, a pose commit's record gates through source 21 and pose
/// versions through source 1; the matrices are stored through
/// OpGraph.host_outputs targets 20 to 23. It retires the ProviderMatrix and
/// FrameMatrix steps.
///
/// Format 42 runs a Range matrix at full strength as op nodes: a
/// MoverTransform OpNode and a MatrixDeform range chain storing the
/// revision's groups through OpGraph.host_outputs target 4. OpChain gains
/// its members and the groups each writes, which RigExecFormatGroupWriters
/// reads. Such a revision has no InfluenceFold, RevisionStatic or
/// RevisionChunk step.
///
/// Format 43 writes each pose commit back by a PoseCommit op node (OpNode
/// steps). Its inputs read the commit's candidates through OpGraph.lookups
/// source 31 and its version lists through source 30; the frames are stored
/// in the versions the commit writes, and a solver commit's presence in its
/// commit table, through OpGraph.host_outputs targets 30 to 34. It retires
/// the SolverCommit, CommitDelta, PropagateChunk and CommitApply steps, and
/// Commit.split and staging_base with them.
///
/// Format 44 runs every Range matrix as op nodes: MatrixDeform reads its
/// weight object's packet from the packet's node (OpGraph lookup source 10
/// read 2 its weightBlend each frame where that is not pinned) and stores
/// whether its revision is enabled through OpGraph.host_outputs target 6.
///
/// Format 45 runs each connected provider refresh as a ProviderRefresh op
/// node and each provider program operation other than Attribute as a
/// ProviderArithmetic or AffineFrame op node (OpNode steps). A refresh reads
/// its re-evaluated frames through OpGraph.lookups source 22, blocking
/// parents through source 23 and prior commits through source 21 read 3,
/// and stores its frames through OpGraph.host_outputs targets 24 to 27. A
/// provider operation reads its typed inputs through source 24 and stores
/// its value through targets 28, 29, 50 and 51. It retires the
/// ProviderRefresh step and SpaceExpression steps of any operation but
/// Attribute.
///
/// Format 46 runs every Range smooth as a Smooth op node over its compiled
/// topology, and an op revision reads the output of the op revision before
/// it in its point chain node to node where the two share a range chain.
///
/// Format 47 solves Position, Rotation, Scale, Parent and Aim constraints
/// and the MatrixMover as op nodes with the identity of their Constraint
/// step, and a geometry target's delta as a ConstraintDelta node. They read
/// their inputs through OpGraph.lookups sources 32 to 37 and 39 and store
/// their frame, delta and whether it was measured through
/// OpGraph.host_outputs targets 35 to 37. A Constraint step remains for
/// IK/FK match, harmonics, single-chain IK and a constraint with no target.
///
/// Format 48 runs every Range delta mush as a DeltaMush op node, its
/// per-frame inputs read through RevisionLeaf lookups (OpRevisionRead 3-13)
/// and its frame provider selected as a matrix mover's reference.
///
/// Format 49 answers every provider value that is not a provider operation
/// result (Attribute operations and the external, sampled, routed and pose
/// frame bridges) by a ProviderSelect op node. It reads its candidates
/// through OpGraph.lookups source 25 and publishes the answer through
/// OpGraph.host_outputs targets 52 to 54. It retires the SpaceExpression
/// step: StepKind 24 is reserved and refused.
///
/// Format 50 runs every Range lattice as a Lattice op node over the divisions
/// read at Build, its rest points the chain's base and its cages read through
/// RevisionLeaf lookups (OpRevisionRead 13-15).
///
/// Format 51 solves harmonics, single-chain IK and IK/FK match constraints
/// as Harmonics, SingleChainIk and IkFkMatch op nodes with the identity of
/// their Constraint step. They read their inputs through OpGraph.lookups
/// sources 38, 70 and 71 and store what they made of their frames through
/// OpGraph.host_outputs target 70, a single-chain IK's solved chain through
/// 71 and an IK/FK match's values and presented controls through 72 to 74.
/// A Constraint step remains only for a constraint with no target.
///
/// Format 52 runs a provider slot's avar bindings, a space checkpoint and a
/// pose interpolator as AvarInputs, SpaceCheckpoint and PoseInterpolator op
/// nodes. They read their inputs through OpGraph.lookups sources 40 to 42
/// and store the slot's avars, the switch frame and the weights through
/// OpGraph.host_outputs targets 40 to 42. It retires the AvarInputs,
/// SpaceCheckpoint and PoseInterpolator steps: StepKinds 26, 27 and 9 are
/// reserved and refused.
///
/// Format 53 retires the Constraint step: StepKind 3 is reserved and
/// refused. A constraint with no target solves nothing and has no step.
///
/// Format 54 runs every sparse Range blend shape as a BlendShape op node over
/// the sparse layouts and activations read at Build, each channel's weight
/// read through a RevisionLeaf lookup (OpRevisionRead 16) listed per channel;
/// a range step reruns only for the groups its chunk keys give a moved
/// channel.
///
/// Format 55 runs every solver kind as op nodes keeping the Solve identity:
/// they read their inputs through OpGraph.lookups source 60, store their
/// frames through OpGraph.host_outputs target 60 and a 2D skeleton's planar
/// flag through 61. It retires the Solve step: StepKind 1 is reserved and
/// refused. The Solver rest copies and parameters only that step read are
/// deprecated.
///
/// Format 56 composes rests as RestCompose op nodes reading RestInputs
/// lookups (OpGraph.lookups source 43) and storing host_outputs target 43:
/// StepKind 20 is reserved and refused. PoseInterpolator rows carry their
/// solve kind; their RBF, method, network and maps tables are deprecated.
///
/// Format 57 runs every Matrix, Smooth, DeltaMush and Lattice revision as
/// op chain members: a chain holding one is a range chain even when it is
/// cut into one vertex group (Revision.range_role), and lookup source 11 is
/// the identity a matrix transform falls back to.
///
/// Format 68 runs the remaining step 10 families as op nodes. Ladders
/// compose as LadderCompose op nodes reading LadderInputs lookups
/// (OpGraph.lookups source 44) and storing host_outputs target 44:
/// StepKind 21 is reserved and refused. A pose interpolator's node also
/// stores its status through target 45.
inline constexpr uint32_t RigExecFormatVersion = 68;

/// Fields every Solver row carries before its kind-specific inputs, in
/// registration order: the bake numbers them (serialize.cpp), the runtime
/// reads them by RrSolverField (store.h), and computedCapture places them.
inline constexpr size_t RigExecWireSolverFixedFieldCount = 19;

/// The oldest format version Open reads.
inline constexpr uint32_t RigExecFormatOldestReadable = 68;

/// Whether Open reads format version \p version.
inline constexpr bool
RigExecFormatReads(uint32_t version)
{
    return version >= RigExecFormatOldestReadable &&
           version <= RigExecFormatVersion;
}

/// The mover attributes format 21 adds to revision op \p op (DeltaMush,
/// Lattice or SurfaceProject), in the order the assembly reads them, with
/// their count in \p count; null with 0 for every other op.
const char *const *RigExecFormatExtendedSettingNames(uint8_t op, size_t *count);

/// The frame providers a revision of op \p op with extended settings may
/// hold as influences: a Delta Mush at most one (rigExec:frame), a lattice
/// or a surface none or two (rigExec:frames: cage or surface, then
/// target). True for every other op.
bool RigExecFormatExtendedInfluencesValid(uint8_t op, size_t influences);

/// A Range revision (formats 19 and 20): unchunked with two or more chunks,
/// which are its chain's group partition. Keys are empty except on a Range
/// Skin (format 20), or a sparse BlendShape's channel key (format 29).
inline bool
RigExecFormatIsRangeRevision(const fb::RigExecWireRevision &r)
{
    return !r.chunked && (r.rangeRole || r.chunks.size() >= 2);
}

/// Whether \p r runs as op chain members: a Range Matrix, Smooth, DeltaMush,
/// Lattice, Wire or plugin (External) revision, which folds no transform of
/// its own, or a whole member (Revision.whole_role).
inline bool
RigExecFormatRunsAsOps(const fb::RigExecWireRevision &r)
{
    return RigExecFormatIsRangeRevision(r) &&
           (r.op == uint8_t(fb::RevisionOp::Matrix) ||
            r.op == uint8_t(fb::RevisionOp::Smooth) ||
            r.op == uint8_t(fb::RevisionOp::DeltaMush) ||
            r.op == uint8_t(fb::RevisionOp::Lattice) ||
            r.op == uint8_t(fb::RevisionOp::Wire) ||
            r.op == uint8_t(fb::RevisionOp::External) ||
            (r.wholeRole &&
             (r.op == uint8_t(fb::RevisionOp::SurfaceProject) ||
              r.op == uint8_t(fb::RevisionOp::BlendShape) ||
              r.op == uint8_t(fb::RevisionOp::Skin) ||
              r.op == uint8_t(fb::RevisionOp::Ribbon) ||
              r.op == uint8_t(fb::RevisionOp::VolumeCorrect) ||
              r.op == uint8_t(fb::RevisionOp::Wrinkle) ||
              r.op == uint8_t(fb::RevisionOp::EmitGuidePoints))));
}

/// A Range blend shape: a BlendShape op node whose chunks carry, in key,
/// the channels that reach each vertex group (format 68).
inline bool
RigExecFormatIsChunkBlend(const fb::RigExecWireRevision &r)
{
    return RigExecFormatIsRangeRevision(r) &&
           r.op == uint8_t(fb::RevisionOp::BlendShape);
}

/// The ops a Range revision may have in format 20: Matrix, Wire, Lattice,
/// BlendShape and Skin (a private classicLinear or, since format 30, DQ method);
/// from format 28 also Smooth and DeltaMush; a SurfaceProject or Ribbon op
/// member.
inline bool
RigExecFormatIsRangeOp(uint8_t op)
{
    return op == uint8_t(fb::RevisionOp::Matrix) ||
           op == uint8_t(fb::RevisionOp::Wire) ||
           op == uint8_t(fb::RevisionOp::Lattice) ||
           op == uint8_t(fb::RevisionOp::BlendShape) ||
           op == uint8_t(fb::RevisionOp::Skin) ||
           op == uint8_t(fb::RevisionOp::Smooth) ||
           op == uint8_t(fb::RevisionOp::DeltaMush) ||
           op == uint8_t(fb::RevisionOp::SurfaceProject) ||
           op == uint8_t(fb::RevisionOp::Ribbon);
}

/// Whether \p r's chunks carry influence keys: a chunked skin (Legacy, or
/// Whole in a chain with groups) or a Range Skin.
inline bool
RigExecFormatIsKeyedRevision(const fb::RigExecWireRevision &r)
{
    return r.chunked || (RigExecFormatIsRangeRevision(r) &&
                         r.op == uint8_t(fb::RevisionOp::Skin) && !r.wholeRole);
}

/// A chain's group count in format 20: the chunk count of its first Range
/// revision (all Range revisions share the bounds), or 0 when it has none
/// (every revision Legacy). A revision of a chain with groups that is not
/// Range is Whole: its fuse writes RevisionOut[chunk_base + chunks.size(),
/// + groups).
size_t RigExecFormatChainGroups(const fb::RigExecWireFile &file, size_t chain);

/// Format 20 group writers of chain \p chain, from its revisions and the
/// file's RevisionChunk steps: (*written)[r][g] whether revision r writes
/// group g (Range: a step for part g; Whole: always; Legacy: never), and
/// (*enteringWriter)[r][g] the chain index of the last earlier revision that
/// writes g, or -1 (the base). Empty when the chain has no groups. The
/// validator and runtime Open share it.
void RigExecFormatGroupWriters(const fb::RigExecWireFile &file, size_t chain,
                               std::vector<std::vector<char>> *written,
                               std::vector<std::vector<int>> *enteringWriter);

/// Whether \p tag is one of the array tags (IntArray and after).
inline constexpr bool
RigExecFormatIsArrayTag(fb::InputTag tag)
{
    return uint8_t(tag) >= uint8_t(fb::InputTag::IntArray) &&
           uint8_t(tag) <= uint8_t(fb::InputTag::BoolArray);
}

/// The file identifier, bytes 4-7 of every .rigexec file.
inline constexpr char RigExecFormatIdentifier[] = "REXB";

/// Every rule a file must satisfy that the file alone can decide: path tree
/// and pools, value and slot typing (array values' pools and stored
/// layouts among them), every read's walk (no scalar read walks an array
/// slot, an array read walks slots of its own tag), constant and override
/// number, table shapes and indices, step and cone ranges, skin topologies
/// and the layout, chains with groups (their partitions, group steps'
/// reads and writes, and the private constants their Range skins, Range
/// lattices and gates rest on), chain base, painted and oracle slots, path
/// reads, property chains, external movers, the extended deformer settings
/// of its format version (none in format 20; each op's frame provider
/// count in 21) and the nested presentation (bounded like Open's buffer,
/// then verified with its REXP identifier). Any readable format version
/// validates. False with a reason naming the table, index and field.
bool RigExecFormatValidate(const fb::RigExecWireFile &file, std::string *error);

/// Decodes \p bytes: refuses a buffer shorter than 8 bytes, the old REXB
/// container (with a rebake message), a wrong file identifier or format
/// version, a buffer whose tables, vectors and strings, counted once per
/// reference, add up past its size (shared or overlapping objects, which
/// Write never produces), and any buffer the FlatBuffers verifier rejects
/// (it reads from a 16-byte-aligned copy, so the caller's alignment never
/// matters); then unpacks and validates, so the memory it takes grows
/// linearly with \p size. Null, with the reason, on failure, including an
/// allocation failure.
bool RigExecFormatOpen(const uint8_t *bytes, size_t size,
                       std::unique_ptr<fb::RigExecWireFile> *file,
                       std::string *error);

/// The property chain and part (1 to its revision count) op step \p step
/// of \p file runs: revision part, and for part 1 also the chain's base.
/// False for any other step.
bool RigExecFormatPropertyPart(const RigExecWireFile &file,
                               const RigExecWireStep &step, size_t *chain,
                               size_t *part);

/// Validates \p file, refuses any format version but RigExecFormatVersion,
/// then packs it with the file identifier. The bytes are a pure function of
/// \p file.
bool RigExecFormatWrite(const fb::RigExecWireFile &file,
                        std::vector<uint8_t> *bytes, std::string *error);

/// The text of path id \p id: "/A/B" for a prim, "/A/B.attr" for a
/// property, the token itself for a token; "" for 0 or an id out of range.
std::string RigExecFormatPathText(const fb::RigExecWireFile &file, uint32_t id);

/// Step \p step's label, as the baked program spells it
/// (RigExecBakedStepKindName and StepLabel): the kind, a space, then the
/// path of the object the step works on. Built from the tables, which it
/// range-checks, so it is safe on a file the validator has not accepted: a
/// step past the steps is its number, and an object past its table is the
/// kind and the object's number.
std::string RigExecFormatStepLabel(const fb::RigExecWireFile &file,
                                   size_t step);

/// The evaluator's shape rule for a skin layout (RigExecBuildSkinTopology):
/// \p indexCount indices and \p weightCount weights are rows of an
/// \p elementSize of at least 1, over at least one influence.
inline bool
RigExecFormatSkinShapeValidates(size_t indexCount, size_t weightCount,
                                int32_t elementSize, uint64_t influenceCount)
{
    return elementSize >= 1 && indexCount == weightCount &&
           indexCount % size_t(elementSize) == 0 && influenceCount >= 1;
}

/// The evaluator's entry rule: \p index names one of \p influenceCount
/// influences, and \p weight is finite and not negative (-0 passes).
inline bool
RigExecFormatSkinEntryValidates(int32_t index, float weight,
                                uint64_t influenceCount)
{
    return index >= 0 && uint64_t(index) < influenceCount &&
           std::isfinite(weight) && !(weight < 0.0f);
}

/// Whether the evaluator validates the dense skin layout \p indices x
/// \p weights at \p elementSize over \p influenceCount influences: the
/// shape rule, then the entry rule on every entry. Exactly
/// RigExecBuildSkinTopology's `validated`; the validator holds a stored
/// layout's flag to it, and playback computes it for a layout it builds.
inline bool
RigExecFormatSkinLayoutValidates(const int32_t *indices, size_t indexCount,
                                 const float *weights, size_t weightCount,
                                 int32_t elementSize, uint64_t influenceCount)
{
    if (!RigExecFormatSkinShapeValidates(indexCount, weightCount, elementSize,
                                         influenceCount)) {
        return false;
    }
    for (size_t k = 0; k < indexCount; ++k) {
        if (!RigExecFormatSkinEntryValidates(indices[k], weights[k],
                                             influenceCount)) {
            return false;
        }
    }
    return true;
}

/// The sparse form of a dense skin layout: \p indices and \p weights hold
/// \p pointCount rows of \p elementSize entries each. Each row keeps its
/// entries, in order, up to its trailing run of (index 0, weight +0.0f)
/// entries, which the expansion's padding restores, so the form is
/// lossless; the counts and indices go into the narrowest vectors that
/// hold them. False with the reason, and \p out untouched, for an element
/// size outside [0, 65535], more points than a file can hold, or a layout
/// that is not \p pointCount rows of \p elementSize.
bool RigExecFormatSparseTopology(const std::vector<int32_t> &indices,
                                 const std::vector<float> &weights,
                                 int32_t elementSize, uint64_t pointCount,
                                 uint64_t influenceCount, bool validated,
                                 fb::RigExecWireSkinTopology *out,
                                 std::string *error);

/// The canonical form of a skin layout the evaluators resolved: the sparse form
/// (RigExecFormatSparseTopology) when \p indices and \p weights are rows of an
/// element size in [0, 65535] (none at element size 0), else the raw form,
/// which holds the arrays unchanged, with \p validated as given. False with the
/// reason, and \p out untouched, when the sparse form refuses,
/// or when \p pointCount is not what the evaluators give a raw layout: its rows
/// when it is rows of an element size of at least 1, else
/// 0. RigExecFormatValidate holds validated to the evaluator's layout
/// rules in either form.
bool RigExecFormatTopology(const std::vector<int32_t> &indices,
                           const std::vector<float> &weights,
                           int32_t elementSize, uint64_t pointCount,
                           uint64_t influenceCount, bool validated,
                           fb::RigExecWireSkinTopology *out,
                           std::string *error);

/// The arrays a layout the validator accepts stands for: a raw layout's own; a
/// sparse layout's dense rows, each point's kept entries in order, then
/// (0, +0.0f) up to element_size. Either way, the arrays the layout was
/// written from, bit for bit.
void RigExecFormatExpandTopology(const fb::RigExecWireSkinTopology &topology,
                                 std::vector<int32_t> *indices,
                                 std::vector<float> *weights);

} // namespace rigExec

#endif // RIGEXEC_BINARY_FORMAT_H
