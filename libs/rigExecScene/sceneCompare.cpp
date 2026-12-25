#include "sceneDescriptors.h"
#include <algorithm>

namespace rigExec {
bool
RigExecSceneDescriptorsEqual(const RigExecSceneDescriptors &a,
                             const RigExecSceneDescriptors &b, std::string *why)
{
    const auto differ = [&](const std::string &what) {
        if (why)
            *why = what;
        return false;
    };
    if (a.rigRoot != b.rigRoot || a.compilerTargets != b.compilerTargets ||
        a.identities != b.identities ||
        a.timeCodesPerSecond != b.timeCodesPerSecond ||
        a.framesPerSecond != b.framesPerSecond ||
        a.interpolation != b.interpolation || a.upAxis != b.upAxis ||
        a.moverHandlers != b.moverHandlers || a.recapturable != b.recapturable)
        return differ("stage facts");
    if (a.primvarNames != b.primvarNames)
        return differ("primvar names");
    if (a.filePrims != b.filePrims)
        return differ("file prims");
    // The paths first: the rows then compare pair by pair.
    const auto samePaths = [&](const auto &x, const auto &y) {
        return x.size() == y.size() &&
               std::equal(x.begin(), x.end(), y.begin(),
                          [&](const auto &p, const auto &q) {
                              return p.first == q.first ||
                                     differ("path " + p.first.GetString());
                          });
    };
    if (!samePaths(a.nodes, b.nodes) ||
        !samePaths(a.attributes, b.attributes) ||
        !samePaths(a.relationships, b.relationships))
        return why && !why->empty() ? false : differ("row count");
    for (auto x = a.nodes.begin(), y = b.nodes.begin(); x != a.nodes.end();
         ++x, ++y) {
        const auto &p = x->second, &q = y->second;
        if (p.fact.path != q.fact.path || p.fact.type != q.fact.type ||
            p.fact.appliedSchemas != q.fact.appliedSchemas ||
            p.fact.metadata != q.fact.metadata ||
            p.fact.active != q.fact.active ||
            p.fact.children != q.fact.children || p.domain != q.domain ||
            p.transformProvider != q.transformProvider ||
            p.pointBased != q.pointBased || p.attributes != q.attributes ||
            p.relationships != q.relationships ||
            p.stackOrdinal != q.stackOrdinal)
            return differ("prim " + x->first.GetString());
    }
    for (auto x = a.attributes.begin(), y = b.attributes.begin();
         x != a.attributes.end(); ++x, ++y) {
        const auto &p = x->second.fact, &q = y->second.fact;
        const auto &m = x->second.inputs, &n = y->second.inputs;
        bool same =
            p.path == q.path && p.type == q.type && p.metadata == q.metadata &&
            p.connections == q.connections && p.hasValue == q.hasValue &&
            p.hasAuthoredValue == q.hasAuthoredValue &&
            p.hasAuthoredReadableValue == q.hasAuthoredReadableValue &&
            p.hasAuthoredConnections == q.hasAuthoredConnections &&
            p.mightBeTimeVarying == q.mightBeTimeVarying &&
            p.hasAuthoredDefault == q.hasAuthoredDefault &&
            p.defaultBlocked == q.defaultBlocked &&
            p.sampleTimes == q.sampleTimes && p.variability == q.variability &&
            p.spline == q.spline &&
            x->second.readPhase == y->second.readPhase && m.size() == n.size();
        for (size_t i = 0; same && i < m.size(); ++i)
            same = m[i].raw == n[i].raw && m[i].resolved == n[i].resolved &&
                   m[i].rawBlocked == n[i].rawBlocked &&
                   m[i].resolvedBlocked == n[i].resolvedBlocked &&
                   m[i].state == n[i].state && m[i].source == n[i].source &&
                   m[i].hops == n[i].hops;
        if (!same)
            return differ("attribute " + x->first.GetString());
    }
    for (auto x = a.relationships.begin(), y = b.relationships.begin();
         x != a.relationships.end(); ++x, ++y) {
        const auto &p = x->second, &q = y->second;
        if (p.fact.path != q.fact.path || p.fact.metadata != q.fact.metadata ||
            p.fact.targets != q.fact.targets || p.readPhase != q.readPhase ||
            p.forwardedTargets != q.forwardedTargets ||
            p.targetExists != q.targetExists)
            return differ("relationship " + x->first.GetString());
    }
    if (a.jointBindings.size() != b.jointBindings.size() ||
        !std::equal(a.jointBindings.begin(), a.jointBindings.end(),
                    b.jointBindings.begin(), [](const auto &p, const auto &q) {
                        return p.solver == q.solver && p.joint == q.joint &&
                               p.element == q.element;
                    }))
        return differ("joint bindings");
    return true;
}
} // namespace rigExec
