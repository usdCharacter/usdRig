#ifndef RIGEXEC_GRAPH_SCENE_DESCRIPTORS_H
#define RIGEXEC_GRAPH_SCENE_DESCRIPTORS_H
#include "sceneAccess.h"
#include "rigExecGraph/opGraph.h"
#include <map>
#include <set>

namespace rigExec {
/// Read phases named by scene translation; built once at load, never per read.
inline const TfToken RigExecSceneBasePhase("base");
inline const TfToken RigExecScenePrecedingPhase("preceding");
inline const TfToken RigExecSceneFinalPhase("final");
enum class RigExecSceneDomain {
    Data,
    Provider,
    Solver,
    PropertyMover,
    GeometryMover,
    Weight,
    Constraint,
    SpaceSwitch,
    PoseInterpolator,
    UnknownRigExec,
    AutoClavicle
};
enum class RigExecSceneInputState {
    Raw,
    Connected,
    Computed,
    Empty,
    Unavailable,
    Cycle
};
struct RigExecSceneInput {
    VtValue raw, resolved;
    bool rawBlocked = false, resolvedBlocked = false;
    RigExecSceneInputState state = RigExecSceneInputState::Unavailable;
    SdfPath source;
    SdfPathVector hops;
};
struct RigExecSceneAttributeDescriptor {
    RigExecSceneAttribute fact;
    TfToken readPhase = RigExecSceneBasePhase;
    std::vector<RigExecSceneInput> inputs;
};
struct RigExecSceneRelationshipDescriptor {
    RigExecSceneRelationship fact;
    TfToken readPhase = RigExecSceneBasePhase;
    /// Original forwarded order and cardinality, including nonexistent targets.
    SdfPathVector forwardedTargets;
    std::vector<char> targetExists;
};
struct RigExecSceneNodeDescriptor {
    RigExecScenePrim fact;
    RigExecSceneDomain domain = RigExecSceneDomain::Data;
    bool transformProvider = false;
    bool pointBased = false;
    SdfPathVector attributes, relationships;
    /// Reverse-sibling post-order within the selected rig, -1 outside it.
    int stackOrdinal = -1;
};
struct RigExecSceneJointBindingDescriptor {
    SdfPath solver, joint;
    size_t element = 0;
};
/// Detached compiler input; source access ends when capture returns.
struct RigExecSceneDescriptors {
    SdfPath rigRoot;
    SdfPathVector compilerTargets;
    std::vector<UsdTimeCode> identities;
    std::map<SdfPath, RigExecSceneNodeDescriptor> nodes;
    std::map<SdfPath, RigExecSceneAttributeDescriptor> attributes;
    std::map<SdfPath, RigExecSceneRelationshipDescriptor> relationships;
    std::vector<RigExecSceneJointBindingDescriptor> jointBindings;
    double timeCodesPerSecond = 24, framesPerSecond = 24;
    TfToken interpolation;
    TfToken upAxis;
    /// Primvar property names translation publishes to ("primvars:" and an
    /// authored or prim name). No captured property carries them, so capture
    /// interns them on the owner thread and translation builds no token.
    std::map<std::string, TfToken> primvarNames;
    /// Prims holding a file path: what one resolves to moves with the disk
    /// and no notice says so, so a recapture always reads them again.
    std::set<SdfPath> filePrims;
    /// Whether RigExecRecaptureSceneDescriptors may keep rows of this
    /// capture. False for a source other than a USD stage, and for a stage
    /// with value clips, whose layers change without a notice.
    bool recapturable = false;
    /// How many mover handlers were registered: they decide node domains.
    size_t moverHandlers = 0;
};
/// What may have changed on the stage since a capture. Holds what notices
/// named and nothing else; `all` when that cannot be told.
struct RigExecSceneEdits {
    bool all = false;
    /// Prims whose own facts may differ, by an edit of the prim or of one of
    /// its properties.
    std::set<SdfPath> prims;
    /// Prims recomposed, appeared or gone, with everything below them.
    std::set<SdfPath> subtrees;
    bool IsEmpty() const
    {
        return !all && prims.empty() && subtrees.empty();
    }
};
/// What a recapture did.
struct RigExecSceneRecapture {
    /// The whole stage was read, as RigExecCaptureSceneDescriptors reads it.
    bool full = true;
    /// Otherwise, the prims read again, and those of them (or of the ones
    /// gone) whose structure differs: type, activity, property names,
    /// attribute types, connections, read phases, relationship targets.
    size_t prims = 0;
    std::set<SdfPath> restructured;
};
/// The interned primvar property name for "primvars:" + \p name, or null when
/// capture did not see it.
inline const TfToken *
RigExecFindScenePrimvarName(const RigExecSceneDescriptors &scene,
                            const std::string &name)
{
    const auto found = scene.primvarNames.find(name);
    return found == scene.primvarNames.end() ? nullptr : &found->second;
}
bool RigExecCaptureSceneDescriptors(const RigExecSceneAccess &scene,
                                    const SdfPath &rigRoot,
                                    const std::vector<UsdTimeCode> &identities,
                                    RigExecSceneDescriptors *result,
                                    std::string *error = nullptr);
/// The part of a capture that holds \p prims, and of \p nodes and all that
/// stands above either the prim without its properties, for a translation known
/// to read nothing else: a captured prim lists only the children captured with
/// it.
bool RigExecCaptureScenePrims(const RigExecSceneAccess &scene,
                              const SdfPath &rigRoot,
                              const std::vector<UsdTimeCode> &identities,
                              const std::set<SdfPath> &prims,
                              const std::set<SdfPath> &nodes,
                              RigExecSceneDescriptors *result,
                              std::string *error = nullptr);
/// Brings \p scene, a capture of the same stage taken before \p edits, up to
/// date: the prims the edits name are read again and every row derived from
/// several prims is derived again, so the result equals a new capture.
/// Reads the whole stage when \p scene is not \p rigRoot at
/// \p identities, is not recapturable, or does not agree with the stage about
/// what stands beside the edits.
/// False, leaving \p scene empty, with a new capture's error.
bool RigExecRecaptureSceneDescriptors(
    const RigExecSceneAccess &source, const SdfPath &rigRoot,
    const std::vector<UsdTimeCode> &identities, const RigExecSceneEdits &edits,
    RigExecSceneDescriptors *scene, RigExecSceneRecapture *done = nullptr,
    std::string *error = nullptr);
/// Whether two captures hold the same rows, value for value. Names the first
/// difference in \p why.
bool RigExecSceneDescriptorsEqual(const RigExecSceneDescriptors &a,
                                  const RigExecSceneDescriptors &b,
                                  std::string *why = nullptr);
} // namespace rigExec
#endif
