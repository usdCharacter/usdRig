#include "opinionStack.h"

#include "pxr/base/tf/pathUtils.h"
#include "pxr/base/vt/dictionary.h"
#include "pxr/usd/pcp/layerStack.h"
#include "pxr/usd/pcp/node.h"
#include "pxr/usd/pcp/primIndex.h"
#include "pxr/usd/sdf/attributeSpec.h"
#include "pxr/usd/sdf/primSpec.h"
#include "pxr/usd/sdf/propertySpec.h"
#include "pxr/usd/sdf/schema.h"
#include "pxr/usd/sdf/types.h"
#include "pxr/usd/usd/attribute.h"
#include "pxr/usd/usd/primDefinition.h"
#include "pxr/usd/usd/stage.h"

#include <algorithm>
#include <map>
#include <set>

namespace ovrig {

namespace {

// One prim spec of the stack and the node that contributes it.
struct Site {
    PcpNodeRef node;
    SdfLayerHandle layer;
    SdfPath path;
    bool session = false;
    bool root = false; // the stage's root layer
};

std::string
Name(const SdfLayerHandle &layer, const UsdStagePtr &stage)
{
    if (layer == stage->GetSessionLayer()) {
        return "session";
    }
    std::string name = TfGetBaseName(layer->GetIdentifier());
    if (name.empty() || layer->IsAnonymous()) {
        name = layer->GetDisplayName();
    }
    return name.empty() ? layer->GetIdentifier() : name;
}

StackArc
ArcOf(const PcpNodeRef &node)
{
    switch (node.GetArcType()) {
    case PcpArcTypeReference:
        return StackArc::Reference;
    case PcpArcTypePayload:
        return StackArc::Payload;
    case PcpArcTypeInherit:
        return StackArc::Inherit;
    case PcpArcTypeSpecialize:
        return StackArc::Specialize;
    case PcpArcTypeVariant:
        return StackArc::Variant;
    case PcpArcTypeRelocate:
        return StackArc::Relocate;
    default:
        return StackArc::Local;
    }
}

const char *
Word(StackArc arc)
{
    switch (arc) {
    case StackArc::Reference:
        return "reference";
    case StackArc::Payload:
        return "payload";
    case StackArc::Inherit:
        return "inherit";
    case StackArc::Specialize:
        return "specialize";
    case StackArc::Variant:
        return "variant";
    case StackArc::Relocate:
        return "relocate";
    case StackArc::Fallback:
        return "schema fallback";
    default:
        return "local opinion";
    }
}

std::string
A(StackArc arc)
{
    const std::string word = Word(arc);
    return (word[0] == 'i' ? "An " : "A ") + word;
}

// The prim specs in strength order, each with its node: the nodes in
// strong-to-weak order, and in a node its layer stack's layers.
std::vector<Site>
Sites(const UsdPrim &prim)
{
    const UsdStagePtr stage = prim.GetStage();
    const SdfLayerHandleVector local = stage->GetLayerStack(true);
    const SdfLayerHandleVector files = stage->GetLayerStack(false);
    std::vector<Site> walked;
    for (const PcpNodeRef &node : prim.GetPrimIndex().GetNodeRange()) {
        if (!node.CanContributeSpecs() || !node.GetLayerStack()) {
            continue;
        }
        for (const SdfLayerRefPtr &layer : node.GetLayerStack()->GetLayers()) {
            if (layer->HasSpec(node.GetPath())) {
                Site site;
                site.node = node;
                site.layer = layer;
                site.path = node.GetPath();
                walked.push_back(site);
            }
        }
    }
    // The prim stack is the order Usd answers with; a spec the walk did
    // not reach still shows, as a local one.
    std::vector<Site> sites;
    std::vector<bool> used(walked.size(), false);
    for (const SdfPrimSpecHandle &spec : prim.GetPrimStack()) {
        Site site;
        site.layer = spec->GetLayer();
        site.path = spec->GetPath();
        for (size_t i = 0; i < walked.size(); ++i) {
            if (!used[i] && walked[i].layer == site.layer &&
                walked[i].path == site.path) {
                used[i] = true;
                site.node = walked[i].node;
                break;
            }
        }
        const bool isLocal = !site.node || !site.node.GetParentNode();
        site.session =
            isLocal &&
            std::find(local.begin(), local.end(), site.layer) != local.end() &&
            std::find(files.begin(), files.end(), site.layer) == files.end();
        site.root = site.layer == stage->GetRootLayer();
        sites.push_back(site);
    }
    return sites;
}

// The child of `ancestor` on the way down to `node`; `node` itself when
// `ancestor` is its parent.
PcpNodeRef
Branch(PcpNodeRef node, const PcpNodeRef &ancestor)
{
    while (node && node.GetParentNode() != ancestor) {
        node = node.GetParentNode();
    }
    return node;
}

bool
Under(PcpNodeRef node, const PcpNodeRef &ancestor)
{
    for (; node; node = node.GetParentNode()) {
        if (node == ancestor) {
            return true;
        }
    }
    return false;
}

// Why `loser` loses to `winner`, which is stronger.
std::string
Why(const Site &loser, const Site &winner, const UsdStagePtr &stage)
{
    const std::string name = Name(winner.layer, stage);
    if (!loser.node || !winner.node) {
        return "Weaker than " + name;
    }
    if (loser.node == winner.node) {
        if (winner.session) {
            return "The session layer is stronger";
        }
        if (!loser.node.GetParentNode()) {
            return "Weaker sublayer than " + name;
        }
        return "Weaker layer than " + name + " in the same " +
               Word(ArcOf(loser.node));
    }
    if (Under(loser.node, winner.node)) {
        const StackArc arc = ArcOf(Branch(loser.node, winner.node));
        return A(arc) + " is weaker than " +
               (winner.node.GetParentNode()
                    ? std::string("the ") + Word(ArcOf(winner.node)) +
                          " that brings it"
                    : std::string("local")) +
               " (" + name + ")";
    }
    PcpNodeRef common = winner.node.GetParentNode();
    while (common && !Under(loser.node, common)) {
        common = common.GetParentNode();
    }
    if (!common) {
        return "Weaker than " + name;
    }
    const PcpNodeRef mine = Branch(loser.node, common);
    const PcpNodeRef theirs = Branch(winner.node, common);
    const StackArc arc = ArcOf(mine);
    const StackArc other = ArcOf(theirs);
    if (arc != other) {
        return A(arc) + " is weaker than " +
               (other == StackArc::Inherit ? "an " : "a ") + Word(other) +
               " (" + name + ")";
    }
    if (mine.IsDueToAncestor() && !theirs.IsDueToAncestor()) {
        return A(arc) + " on an ancestor is weaker than one on the prim (" +
               name + ")";
    }
    return "Listed after the " + std::string(Word(arc)) + " that brings " +
           name;
}

// Where the arc that brings a site in is authored.
void
Introduction(const Site &site, const UsdStagePtr &stage, StackOpinion *out)
{
    if (!site.node) {
        return;
    }
    out->arc = ArcOf(site.node);
    const PcpNodeRef parent = site.node.GetParentNode();
    if (!parent) {
        return;
    }
    out->introducedAt = site.node.GetIntroPath();
    static const std::map<StackArc, TfToken> fields{
        {StackArc::Reference, SdfFieldKeys->References},
        {StackArc::Payload, SdfFieldKeys->Payload},
        {StackArc::Inherit, SdfFieldKeys->InheritPaths},
        {StackArc::Specialize, SdfFieldKeys->Specializes},
        {StackArc::Variant, SdfFieldKeys->VariantSetNames}};
    const auto field = fields.find(out->arc);
    if (!parent.GetLayerStack()) {
        return;
    }
    for (const SdfLayerRefPtr &layer : parent.GetLayerStack()->GetLayers()) {
        if (field == fields.end() ||
            layer->HasField(out->introducedAt, field->second)) {
            out->introducedIn = Name(layer, stage);
            return;
        }
    }
    out->introducedIn =
        Name(parent.GetLayerStack()->GetIdentifier().rootLayer, stage);
}

// Marks the winners of one key's opinions and says why the others lose.
// `first` is the key's first opinion in `out`, and `sites` each one's site.
void
Resolve(std::vector<StackOpinion> *out, size_t first,
        const std::vector<const Site *> &sites, const UsdStagePtr &stage)
{
    const Site *winner = nullptr; // the opinion that ends the walk
    std::string winnerName;
    bool blocked = false;
    for (size_t i = first; i < out->size(); ++i) {
        StackOpinion &opinion = (*out)[i];
        const Site *site = sites[i - first];
        if (winner) {
            opinion.winning = false;
            if (blocked) {
                opinion.reason = "Blocked by the value block in " + winnerName;
            } else if ((*out)[first].additive || opinion.additive) {
                opinion.reason =
                    "Replaced by the explicit list in " + winnerName;
            } else {
                opinion.reason = Why(*site, *winner, stage);
            }
            continue;
        }
        opinion.winning = true;
        if (!opinion.additive) {
            winner = site;
            winnerName = Name(site->layer, stage);
            blocked = opinion.blocks;
        }
    }
}

} // namespace

std::vector<StackOpinion>
ReadOpinionStacks(const UsdPrim &prim, const DescribeValue &describe)
{
    std::vector<StackOpinion> out;
    const UsdStagePtr stage = prim.GetStage();
    const std::vector<Site> sites = Sites(prim);

    auto begin = [&](const Site &site, int kind, const std::string &key,
                     const SdfPath &spec) {
        StackOpinion opinion;
        opinion.kind = kind;
        opinion.key = key;
        opinion.layer = site.layer;
        opinion.spec = spec;
        opinion.session = site.session;
        opinion.rootLayer = site.root;
        Introduction(site, stage, &opinion);
        return opinion;
    };

    // Metadata: every field a prim spec of the stack authors.
    std::set<TfToken> fields;
    for (const Site &site : sites) {
        for (const TfToken &field : site.layer->ListFields(site.path)) {
            const std::vector<TfToken> &children = SdfChildrenKeys->allTokens;
            if (std::find(children.begin(), children.end(), field) ==
                children.end()) {
                fields.insert(field);
            }
        }
        fields.insert(SdfFieldKeys->Specifier);
    }
    std::vector<TfToken> ordered(fields.begin(), fields.end());
    std::sort(ordered.begin(), ordered.end(),
              [](const TfToken &a, const TfToken &b) {
                  return a.GetString() < b.GetString();
              });
    for (const TfToken &field : ordered) {
        const size_t first = out.size();
        std::vector<const Site *> from;
        std::vector<size_t> overs;
        for (const Site &site : sites) {
            const VtValue value = site.layer->GetField(site.path, field);
            if (value.IsEmpty()) {
                continue;
            }
            StackOpinion opinion = begin(site, 0, field.GetString(), site.path);
            opinion.value = describe(value, &opinion.additive);
            opinion.additive = opinion.additive ||
                               value.IsHolding<VtDictionary>() ||
                               value.IsHolding<SdfVariantSelectionMap>();
            // An over says nothing about what the prim is.
            if (value.IsHolding<SdfSpecifier>() &&
                value.UncheckedGet<SdfSpecifier>() == SdfSpecifierOver) {
                overs.push_back(out.size());
                opinion.additive = true;
            }
            out.push_back(std::move(opinion));
            from.push_back(&site);
        }
        Resolve(&out, first, from, stage);
        for (const size_t index : overs) {
            out[index].additive = false;
            out[index].winning = false;
            out[index].reason = "An over only adds to a definition";
        }
    }

    // Properties, by name.
    std::map<std::string, SdfSpecType> properties;
    for (const Site &site : sites) {
        const SdfPrimSpecHandle spec = site.layer->GetPrimAtPath(site.path);
        if (!spec) {
            continue;
        }
        for (const SdfPropertySpecHandle &property : spec->GetProperties()) {
            properties.emplace(property->GetName(), property->GetSpecType());
        }
    }
    for (const auto &[name, type] : properties) {
        const TfToken token(name);
        // An attribute's value: a default, time samples or a spline.
        size_t first = out.size();
        std::vector<const Site *> from;
        for (const Site &site : sites) {
            const SdfPath spec = site.path.AppendProperty(token);
            if (site.layer->GetSpecType(spec) != SdfSpecTypeAttribute) {
                continue;
            }
            const VtValue value =
                site.layer->GetField(spec, SdfFieldKeys->Default);
            const size_t samples = site.layer->GetNumTimeSamplesForPath(spec);
            const bool spline =
                site.layer->HasField(spec, SdfFieldKeys->Spline);
            if (value.IsEmpty() && !samples && !spline) {
                continue;
            }
            StackOpinion opinion = begin(site, 1, name, spec);
            bool additive = false;
            opinion.value =
                value.IsEmpty() ? std::string() : describe(value, &additive);
            opinion.samples = uint32_t(samples);
            opinion.spline = spline;
            // Samples and a spline are read before the default beside them.
            opinion.blocks =
                !samples && !spline && value.IsHolding<SdfValueBlock>();
            out.push_back(std::move(opinion));
            from.push_back(&site);
        }
        if (out.size() > first) {
            Resolve(&out, first, from, stage);
            VtValue fallback;
            if (prim.GetPrimDefinition().GetAttributeFallbackValue(token,
                                                                   &fallback)) {
                StackOpinion opinion;
                opinion.kind = 1;
                opinion.key = name;
                opinion.arc = StackArc::Fallback;
                bool additive = false;
                opinion.value = describe(fallback, &additive);
                opinion.winning = out[first].blocks;
                if (!opinion.winning) {
                    opinion.reason = "An authored value is stronger";
                }
                out.push_back(std::move(opinion));
            }
        }
        // Its connections, or a relationship's targets: list edits.
        const bool relationship = type == SdfSpecTypeRelationship;
        const TfToken &list = relationship ? SdfFieldKeys->TargetPaths
                                           : SdfFieldKeys->ConnectionPaths;
        first = out.size();
        from.clear();
        for (const Site &site : sites) {
            const SdfPath spec = site.path.AppendProperty(token);
            const VtValue value = site.layer->GetField(spec, list);
            if (value.IsEmpty()) {
                continue;
            }
            StackOpinion opinion =
                begin(site, relationship ? 3 : 2, name, spec);
            opinion.value = describe(value, &opinion.additive);
            out.push_back(std::move(opinion));
            from.push_back(&site);
        }
        Resolve(&out, first, from, stage);
    }
    return out;
}

} // namespace ovrig
