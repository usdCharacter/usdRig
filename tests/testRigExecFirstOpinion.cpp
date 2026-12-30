// The first opinion a layer gives an attribute the rig already has, and the
// last one going: a value, taken as a value. An evaluator that lives through
// them holds the program and the poses of one compiled after each, and a
// snapshot kept through them poses as it does. On a control's channel, on a
// dial of the rig's own that a shape's weight is connected to, on one a
// chain's mover reads, and on one nothing reads; as a default and as a spline's first knot; over a default,
// over time samples and over a spline in the weaker layer; each undone and
// done again. What changes the rig still compiles: a connection given in the
// stronger layer, and an input that appears.
#include "rigExecSpliceSnapshot.h"

#include "rigExec/internal/evaluatorTesting.h"
#include "rigExecAuthoring/rigBuilder.h"

#include "pxr/base/ts/knot.h"
#include "pxr/base/ts/spline.h"
#include "pxr/usd/sdf/attributeSpec.h"
#include "pxr/usd/sdf/changeBlock.h"
#include "pxr/usd/sdf/layer.h"
#include "pxr/usd/sdf/layerOffset.h"
#include "pxr/usd/sdf/primSpec.h"
#include "pxr/usd/sdf/reference.h"

#include <cstring>

using namespace rigExec;
using namespace rigExecTest;

PXR_NAMESPACE_USING_DIRECTIVE

namespace {

const TfToken kDial("avars:dial"), kPin("avars:pin"), kIdle("avars:idle");

TsSpline
Curve(const UsdAttribute &avar, const std::vector<std::pair<double, float>> &at)
{
    const TfType type = avar.GetTypeName().GetType();
    TsSpline spline(type);
    for (const auto &[time, value] : at) {
        TsKnot knot(type);
        knot.SetTime(time);
        if (type == TfType::Find<double>())
            knot.SetValue(double(40.0f * value));
        else
            knot.SetValue(value);
        knot.SetNextInterpolation(TsInterpLinear);
        spline.SetKnot(knot);
    }
    return spline;
}

VtValue
Value(const UsdAttribute &avar, float value)
{
    return avar.GetTypeName().GetType() == TfType::Find<double>()
               ? VtValue(double(40.0f * value))
               : VtValue(value);
}

/// What the weaker layer holds for the avar before the stronger one speaks.
/// Brought: nothing given here, the file brought what it holds.
enum class Under { Default, Samples, Spline, Brought };

const char *
Name(Under under)
{
    return under == Under::Default   ? "a default"
           : under == Under::Samples ? "time samples"
           : under == Under::Spline  ? "a spline"
                                     : "what the file brought";
}

struct Counts {
    size_t steps = 0, compiled = 0, suspect = 0;
};

/// The stronger layer's first opinion on \p avar and its last one going,
/// over what \p under names in the weaker.
void
Opinions(Scene &s, Living &living, Snapshot &snapshot, UsdAttribute avar,
         Under under, const std::string &what, bool read, bool dial,
         Counts *counts)
{
    const SdfLayerHandle weak = s.stage->GetRootLayer();
    const SdfLayerHandle strong = s.stage->GetSessionLayer();
    const std::string at = what + ", over " + Name(under) + ": ";
    // \p value: nothing but a default changes, over a default, of an avar
    // the program reads each frame, so the digest is not even to be asked.
    // One nothing reads is left to it: no one knows what holds a query.
    const auto step = [&](const std::string &name, bool value) {
        const size_t builds = living.Evaluator().GetBakedProgramBuildCount();
        const bool suspect =
            RigExecEvaluatorTesting::StructureDirty(living.Evaluator());
        if (std::getenv("RIGEXEC_TEST_TRACE"))
            std::printf("step %s%s: disposition %d%s\n", at.c_str(),
                        name.c_str(), int(living.Disposition()),
                        suspect ? " (left to the digest)" : "");
        living.Step(at + name);
        snapshot.Check(at + name);
        ++counts->steps;
        const bool built =
            living.Evaluator().GetBakedProgramBuildCount() != builds;
        counts->compiled += built;
        counts->suspect += suspect;
        if (value && read && under == Under::Default && (built || suspect)) {
            ++failures;
            std::printf("FAIL %s%s: %s\n", at.c_str(), name.c_str(),
                        built ? "compiled" : "left to the structure digest");
        }
        // A dial is read each frame whatever it holds, so nothing a layer
        // says of its value compiles: not over samples or a curve, which
        // baked and imported animation leave, and not a sample of its own.
        if (dial && built) {
            ++failures;
            std::printf("FAIL %s%s: compiled\n", at.c_str(), name.c_str());
        }
        // And over what the file brought, read through a query, nothing a
        // layer says of the value asks the digest either; nor does a dial
        // that is read, whatever it is given over: a mover's leaf asks
        // again whether it varies when its value is edited.
        if (read && (dial || under == Under::Brought) && suspect) {
            ++failures;
            std::printf("FAIL %s%s: left to the structure digest\n", at.c_str(),
                        name.c_str());
        }
    };
    // What the weaker layer holds.
    s.stage->SetEditTarget(weak);
    const bool had = bool(weak->GetAttributeAtPath(avar.GetPath()));
    VtValue held;
    if (had)
        held = weak->GetAttributeAtPath(avar.GetPath())->GetDefaultValue();
    if (under == Under::Samples) {
        for (const double time : {1.0, 5.0, 9.0})
            avar.Set(Value(avar, float(0.08 * time)), UsdTimeCode(time));
    } else if (under == Under::Spline) {
        avar.ClearDefault();
        avar.SetSpline(Curve(avar, {{1.0, 0.2f}, {8.0, 0.7f}}));
    }
    s.stage->SetEditTarget(strong);
    step("the weaker layer's", false);
    const auto gone = [&] {
        if (const SdfPrimSpecHandle prim =
                strong->GetPrimAtPath(avar.GetPrimPath()))
            if (const SdfPropertySpecHandle spec =
                    strong->GetPropertyAtPath(avar.GetPath()))
                prim->RemoveProperty(spec);
    };
    std::vector<SdfLayerRefPtr> history{s.Copy()};
    std::vector<std::pair<const char *, std::function<void()>>> edits = {
        {"a first value", [&] { avar.Set(Value(avar, 0.3f)); }},
        {"a value over it", [&] { avar.Set(Value(avar, 0.55f)); }},
        {"the value gone", gone},
        {"a first knot", [&] { avar.SetSpline(Curve(avar, {{2.0, 0.4f}})); }},
        {"a second knot",
         [&] { avar.SetSpline(Curve(avar, {{2.0, 0.4f}, {7.0, 0.8f}})); }},
        {"the curve gone", gone},
        {"a first sample",
         [&] { avar.Set(Value(avar, 0.35f), UsdTimeCode(3.0)); }},
        {"a second sample",
         [&] { avar.Set(Value(avar, 0.6f), UsdTimeCode(6.0)); }},
        {"the samples gone", gone},
        {"a value blocked", [&] { avar.Block(); }},
        {"the block gone", gone}};
    // RIGEXEC_TEST_SHORT: the first four only, for a character whose every
    // step takes a minute.
    if (std::getenv("RIGEXEC_TEST_SHORT"))
        edits.resize(4);
    // The first three, and the undo and redo that stay among them, write
    // nothing but a default.
    for (size_t i = 0; i < edits.size(); ++i) {
        edits[i].second();
        step(edits[i].first, i < 3);
        history.push_back(s.Copy());
    }
    for (size_t i = history.size() - 1; i-- > 0;) {
        s.Restore(history[i]);
        step(std::string(edits[i].first) + ", undone", i < 3);
    }
    for (size_t i = 1; i < history.size(); ++i) {
        s.Restore(history[i]);
        step(std::string(edits[i - 1].first) + ", done again", i < 4);
    }
    // The weaker layer as it was.
    s.stage->SetEditTarget(weak);
    if (const SdfAttributeSpecHandle spec =
            weak->GetAttributeAtPath(avar.GetPath())) {
        spec->ClearField(TfToken("spline"));
        spec->ClearField(TfToken("timeSamples"));
        if (!had)
            weak->GetPrimAtPath(avar.GetPrimPath())->RemoveProperty(spec);
        else if (!held.IsEmpty())
            spec->SetDefaultValue(held);
    }
    s.stage->SetEditTarget(strong);
    step("the weaker layer's as before", false);
}

struct Rig {
    Scene s{Large()};
    UsdAttribute dial, pin, idle, channel, reach;

    /// \p solved: with a solver between the joints, so that the digest
    /// writes what the elbow's pose asks for: its channels, not its dials.
    explicit Rig(bool solved = true)
    {
        const UsdPrim elbow = s.stage->GetPrimAtPath(kShapeElbow);
        dial = elbow.CreateAttribute(kDial, SdfValueTypeNames->Float);
        dial.Set(0.5f);
        RigExecDriveShape(s.stage, s.Shapes()[0].path, dial.GetPath());
        // As a limb's pin is read: by a mover of a chain, which nothing of
        // the joint's pose asks for.
        pin = elbow.CreateAttribute(kPin, SdfValueTypeNames->Float);
        pin.Set(0.75f);
        RigExecRigBuilder builder = RigExecRigBuilder::Create(s.stage, s.rig);
        if (solved)
            builder.AddTwistDistribution("Twist", kShapeElbow, kWrist, 1);
        RigExecFloatMathMoverHandle scaled =
            builder
                .NewMoverChain("PinWeight",
                               s.Shapes()[1].path.AppendProperty(kWeight))
                .AddFloatMathMover("Pin", TfToken("multiply"), 1.0f);
        CHECK(scaled.GetPrim()
                  .GetAttribute(TfToken("inputs:value"))
                  .SetConnections({pin.GetPath()}));
        idle = elbow.CreateAttribute(kIdle, SdfValueTypeNames->Float);
        idle.Set(0.25f);
        channel = s.stage->GetAttributeAtPath(
            kWrist.AppendProperty(TfToken("avars:rz")));
        // A channel something is connected to: a mover of a chain.
        reach = s.stage->GetAttributeAtPath(
            kWrist.AppendProperty(TfToken("avars:tx")));
        CHECK(reach);
        CHECK(builder
                  .NewMoverChain("ReachWeight",
                                 s.Shapes()[2].path.AppendProperty(kWeight))
                  .AddFloatMathMover("Reach", TfToken("multiply"), 0.02f)
                  .GetPrim()
                  .GetAttribute(TfToken("inputs:value"))
                  .SetConnections({reach.GetPath()}));
        CHECK(dial && pin && idle && channel);
        CHECK(dial.IsCustom() && pin.IsCustom() && idle.IsCustom());
    }
};

void
TestOpinions(Under under)
{
    Rig rig;
    Living living(&rig.s);
    Snapshot snapshot(&living);
    for (const auto &[what, avar, read] :
         std::vector<std::tuple<const char *, UsdAttribute, bool>>{
             {"a control's channel", rig.channel, true},
             {"a channel a mover is connected to", rig.reach, true},
             {"a dial a weight reads", rig.dial, true},
             {"a dial a chain's mover reads", rig.pin, true},
             {"a dial nothing reads", rig.idle, false}}) {
        // A free channel with time samples is another test's (KeyEdits).
        if (under != Under::Default && avar == rig.channel)
            continue;
        // A key on a control's channel leaves another program that poses
        // the same; a dial's leaves the one a compile makes.
        const bool own = avar == rig.channel || avar == rig.reach;
        living.samePrograms = !own;
        Counts counts;
        // The connected channel is held to a dial's rule: no step builds
        // a program, whatever the channel is given over.
        Opinions(rig.s, living, snapshot, avar, under, what, read,
                 avar != rig.channel, &counts);
        std::printf("%s, over %s: %zu of %zu steps compiled, %zu left to the "
                    "digest\n",
                    what, Name(under), counts.compiled, counts.steps,
                    counts.suspect);
    }
    std::printf("the snapshot: kept %zu, patched %zu, frozen %zu; warmed "
                "frames served %zu\n",
                snapshot.kept, snapshot.renewed, snapshot.frozen,
                snapshot.served);
}

/// What a first opinion may not hide: the rig is another one. With the
/// elbow's pose asked for by a solver, and by none.
void
TestStructure(bool solved)
{
    Rig rig(solved);
    Living living(&rig.s);
    Snapshot snapshot(&living);
    rig.s.stage->SetEditTarget(rig.s.stage->GetSessionLayer());
    const auto suspect = [&] {
        return RigExecEvaluatorTesting::StructureDirty(living.Evaluator());
    };
    // The stronger layer's first opinion on the dial is a connection.
    size_t builds = living.Evaluator().GetBakedProgramBuildCount();
    rig.dial.AddConnection(rig.idle.GetPath());
    CHECK(suspect());
    living.Step("a connection in the stronger layer");
    snapshot.Check("a connection in the stronger layer");
    CHECK(living.Evaluator().GetBakedProgramBuildCount() != builds);
    builds = living.Evaluator().GetBakedProgramBuildCount();
    rig.s.stage->GetSessionLayer()
        ->GetPrimAtPath(kShapeElbow)
        ->RemoveProperty(rig.s.stage->GetSessionLayer()->GetPropertyAtPath(
            rig.dial.GetPath()));
    CHECK(suspect());
    living.Step("the connection gone");
    snapshot.Check("the connection gone");
    CHECK(living.Evaluator().GetBakedProgramBuildCount() != builds);
    // The same on a prim no pose asks for: a shape's weight, which the
    // program reads each frame. The spec that goes names no field. The
    // digest is asked; the program may take the weight's source in place.
    const UsdAttribute weight = rig.s.Weight(rig.s.Shapes()[2].path);
    weight.AddConnection(rig.idle.GetPath());
    CHECK(suspect());
    living.Step("a weight connected in the stronger layer");
    snapshot.Check("a weight connected in the stronger layer");
    rig.s.stage->GetSessionLayer()
        ->GetPrimAtPath(weight.GetPrimPath())
        ->RemoveProperty(rig.s.stage->GetSessionLayer()->GetPropertyAtPath(
            weight.GetPath()));
    CHECK(suspect());
    living.Step("the weight's connection gone");
    snapshot.Check("the weight's connection gone");
    // And on a control's own channel, whose values the program patches in
    // place: a wire into it and the wire undone are no values.
    rig.channel.AddConnection(rig.idle.GetPath());
    CHECK(suspect());
    // No snapshot is asked while the wire stands: a job declines a rig
    // with a connected channel, and the frames are live's.
    living.Step("a channel connected in the stronger layer");
    rig.s.stage->GetSessionLayer()
        ->GetPrimAtPath(rig.channel.GetPrimPath())
        ->RemoveProperty(rig.s.stage->GetSessionLayer()->GetPropertyAtPath(
            rig.channel.GetPath()));
    CHECK(suspect());
    living.Step("the channel's connection gone");
    snapshot.Check("the channel's connection gone");
    // An attribute that was not there, of the kind the rig reads as an
    // input of the joint: the digest has to be asked.
    const UsdAttribute input =
        rig.s.stage->GetPrimAtPath(kShapeElbow)
            .CreateAttribute(TfToken("avars:added"), SdfValueTypeNames->Float,
                             /*custom=*/false);
    input.Set(0.1f);
    CHECK(suspect());
    living.Step("an input that appears");
    snapshot.Check("an input that appears");
    // And the stronger layer retyping the dial.
    SdfAttributeSpec::New(
        rig.s.stage->GetSessionLayer()->GetPrimAtPath(kShapeElbow),
        kIdle.GetString(), SdfValueTypeNames->Double, SdfVariabilityVarying,
        /*custom=*/true);
    CHECK(suspect());
    living.Step("a dial retyped in the stronger layer");
}

/// A layer of time samples for \p avars, as baked or imported animation
/// holds them, at 1, 5 and 9 of its own time.
SdfLayerRefPtr
Animation(const std::vector<UsdAttribute> &avars)
{
    const SdfLayerRefPtr layer = SdfLayer::CreateAnonymous("animation.usda");
    for (const UsdAttribute &avar : avars) {
        const SdfPrimSpecHandle prim =
            SdfCreatePrimInLayer(layer, avar.GetPrimPath());
        CHECK(prim);
        CHECK(SdfAttributeSpec::New(prim, avar.GetName().GetString(),
                                    avar.GetTypeName(), SdfVariabilityVarying,
                                    avar.IsCustom()));
        for (const double time : {1.0, 5.0, 9.0})
            layer->SetTimeSample(avar.GetPath(), time,
                                 Value(avar, float(0.08 * time)));
    }
    return layer;
}

/// How the animation reaches the stage.
enum class Arc { Sublayer, Reference };

/// A root layer that holds nothing of its own over \p animation over
/// \p character, both two frames later than their own time: as sublayers,
/// or as the sublayers of an asset its </Char> references. \p kept: what
/// has to outlive the stage.
SdfLayerRefPtr
Shot(Arc arc, const SdfLayerRefPtr &animation, const SdfLayerHandle &character,
     std::vector<SdfLayerRefPtr> *kept)
{
    const SdfLayerRefPtr root = SdfLayer::CreateAnonymous("shot.usda");
    const std::vector<std::string> layers = {animation->GetIdentifier(),
                                             character->GetIdentifier()};
    kept->push_back(animation);
    kept->push_back(root);
    if (arc == Arc::Sublayer) {
        root->SetSubLayerPaths(layers);
        root->SetSubLayerOffset(SdfLayerOffset(2.0), 0);
        return root;
    }
    const SdfLayerRefPtr asset = SdfLayer::CreateAnonymous("asset.usda");
    asset->SetSubLayerPaths(layers);
    kept->push_back(asset);
    const SdfPrimSpecHandle prim = SdfCreatePrimInLayer(root, SdfPath("/Char"));
    CHECK(prim);
    prim->GetReferenceList().Prepend(SdfReference(
        asset->GetIdentifier(), SdfPath("/Char"), SdfLayerOffset(2.0)));
    return root;
}

/// The everyday order: the animation is in the file before the rig is
/// first compiled, and then a layer gives its first opinion over it. On a
/// free control's channel, on one a chain's mover is connected to, and on
/// the dials; \p held: with held interpolation.
void
TestBrought(Arc arc, bool held)
{
    Rig rig;
    const UsdAttribute reach = rig.reach;
    std::vector<SdfLayerRefPtr> kept;
    const SdfLayerRefPtr root =
        Shot(arc, Animation({rig.channel, reach, rig.dial, rig.pin, rig.idle}),
             rig.s.stage->GetRootLayer(), &kept);
    Scene s(root->GetIdentifier(), kShapeRig, kShapeMesh,
            kShapeElbow.AppendProperty(TfToken("avars:rz")));
    CHECK(s.stage);
    if (held)
        s.stage->SetInterpolationType(UsdInterpolationTypeHeld);
    const auto here = [&](const UsdAttribute &avar) {
        const UsdAttribute found = s.stage->GetAttributeAtPath(avar.GetPath());
        CHECK(found && found.GetNumTimeSamples() == 3);
        return found;
    };
    Living living(&s);
    Snapshot snapshot(&living);
    // On a sample, and after the last; the steps' own times lie among the
    // samples, and the snapshot's 2 before the first.
    living.moreTimes = {3.0, 14.0};
    // Read each frame through a query, the program is not a compile's once
    // the query is chosen again; it poses the same.
    living.samePrograms = false;
    const std::string how =
        std::string(arc == Arc::Sublayer ? "in a sublayer" : "referenced") +
        (held ? ", held" : "");
    // \p value: no step compiles. \p quiet: none asks the digest either.
    // The channel a mover is connected to is a value like the free one:
    // the digest writes no count of a transform channel.
    for (const auto &[what, avar, value, quiet] :
         std::vector<std::tuple<const char *, UsdAttribute, bool, bool>>{
             {"a control's channel", here(rig.channel), true, true},
             {"a channel a mover is connected to", here(reach), true, true},
             {"a dial a weight reads", here(rig.dial), true, false},
             {"a dial a chain's mover reads", here(rig.pin), true, true},
             {"a dial nothing reads", here(rig.idle), true, false}}) {
        Counts counts;
        Opinions(s, living, snapshot, avar, Under::Brought, what, quiet, value,
                 &counts);
        std::printf("%s, %s: %zu of %zu steps compiled, %zu left to the "
                    "digest\n",
                    what, how.c_str(), counts.compiled, counts.steps,
                    counts.suspect);
    }
    // The stronger layer muted under an opinion, and heard again.
    const UsdAttribute channel = here(rig.channel);
    const std::string session = s.stage->GetSessionLayer()->GetIdentifier();
    channel.Set(Value(channel, 0.45f));
    living.Step("a value to mute");
    snapshot.Check("a value to mute");
    s.stage->MuteLayer(session);
    living.Step("the stronger layer muted");
    snapshot.Check("the stronger layer muted");
    s.stage->UnmuteLayer(session);
    living.Step("the stronger layer heard again");
    snapshot.Check("the stronger layer heard again");
    // Saved and opened again, the file poses as the evaluator that lived
    // through the edits does.
    {
        const SdfLayerRefPtr saved = SdfLayer::CreateAnonymous("saved.usda");
        saved->TransferContent(s.stage->GetSessionLayer());
        const SdfLayerRefPtr again = SdfLayer::CreateAnonymous("again.usda");
        again->SetSubLayerPaths(
            {saved->GetIdentifier(), root->GetIdentifier()});
        const UsdStageRefPtr opened = UsdStage::Open(again);
        CHECK(opened);
        if (held)
            opened->SetInterpolationType(UsdInterpolationTypeHeld);
        RigExecRigEvaluator other(opened, kShapeRig);
        CHECK(other.Compile(nullptr));
        living.Against("saved and opened again", other,
                       {UsdTimeCode::Default(), UsdTimeCode(2.0),
                        UsdTimeCode(3.0), UsdTimeCode(5.0), UsdTimeCode(8.0),
                        UsdTimeCode(14.0)});
    }
    // What is no value coming or going still rebuilds or asks the digest:
    // metadata, a connection, another type, another variability, a prim.
    const auto structure = [&](const char *name,
                               const std::function<void()> &edit) {
        const size_t builds = living.Evaluator().GetBakedProgramBuildCount();
        edit();
        const bool suspect =
            RigExecEvaluatorTesting::StructureDirty(living.Evaluator());
        const RigExecNoticeDisposition said = living.Disposition();
        if (std::getenv("RIGEXEC_TEST_TRACE"))
            std::printf("step %s: disposition %d%s\n", name, int(said),
                        suspect ? " (left to the digest)" : "");
        living.Step(name);
        snapshot.Check(name);
        if (!suspect && said != RigExecNoticeDisposition::Stale &&
            said != RigExecNoticeDisposition::StampBumped &&
            living.Evaluator().GetBakedProgramBuildCount() == builds) {
            ++failures;
            std::printf("FAIL %s: taken as a value\n", name);
        }
    };
    const SdfLayerHandle strong = s.stage->GetSessionLayer();
    const UsdAttribute pin = here(rig.pin), idle = here(rig.idle);
    structure("a channel's metadata",
              [&] { channel.SetDocumentation("a note"); });
    structure("a connection on the channel",
              [&] { channel.AddConnection(idle.GetPath()); });
    structure("the connection cleared", [&] { channel.ClearConnections(); });
    structure("a dial of another type", [&] {
        SdfAttributeSpec::New(SdfCreatePrimInLayer(strong, pin.GetPrimPath()),
                              pin.GetName().GetString(),
                              SdfValueTypeNames->Double, SdfVariabilityVarying,
                              /*custom=*/true);
    });
    structure("a dial of another variability", [&] {
        SdfAttributeSpec::New(SdfCreatePrimInLayer(strong, idle.GetPrimPath()),
                              idle.GetName().GetString(),
                              SdfValueTypeNames->Float, SdfVariabilityUniform,
                              /*custom=*/true);
    });
    structure("a prim under the control", [&] {
        s.stage->DefinePrim(kWrist.AppendChild(TfToken("Added")),
                            TfToken("Xform"));
    });
    if (const SdfPropertySpecHandle spec =
            strong->GetPropertyAtPath(channel.GetPath()))
        strong->GetPrimAtPath(channel.GetPrimPath())->RemoveProperty(spec);
    living.Step("the channel's value gone");
    snapshot.Check("the channel's value gone");
    // A first opinion in one change with something the program cannot
    // route, a prim made or removed: the new opinion is read, not the
    // samples under it. Apart from the rig the prim is nothing of the
    // rig's, so no program is built for it; under the rig one may be.
    // Each is then undone, in one change as well.
    const auto removeSpec = [&](const UsdAttribute &avar) {
        if (const SdfPropertySpecHandle spec =
                strong->GetPropertyAtPath(avar.GetPath()))
            strong->GetPrimAtPath(avar.GetPrimPath())->RemoveProperty(spec);
    };
    const auto makePrim = [&](const SdfPath &path) {
        const SdfPrimSpecHandle made = SdfCreatePrimInLayer(strong, path);
        made->SetSpecifier(SdfSpecifierDef);
        made->SetTypeName("Scope");
    };
    const auto removePrim = [&](const SdfPath &path) {
        const SdfPrimSpecHandle made = strong->GetPrimAtPath(path);
        const SdfPrimSpecHandle parent =
            path.IsRootPrimPath() ? strong->GetPseudoRoot()
                                  : strong->GetPrimAtPath(path.GetParentPath());
        CHECK(made && parent && parent->RemoveNameChild(made));
    };
    const auto beside = [&](const std::string &name, bool value,
                            const std::function<void()> &edit) {
        const size_t builds = living.Evaluator().GetBakedProgramBuildCount();
        {
            SdfChangeBlock block;
            edit();
        }
        if (std::getenv("RIGEXEC_TEST_TRACE"))
            std::printf("step %s: disposition %d\n", name.c_str(),
                        int(living.Disposition()));
        living.Step(name);
        snapshot.Check(name);
        if (value && living.Evaluator().GetBakedProgramBuildCount() != builds) {
            ++failures;
            std::printf("FAIL %s: compiled\n", name.c_str());
        }
    };
    // The dials above hold a spec of another type by now; this one none.
    const UsdAttribute second = here(rig.dial);
    const SdfPath under = kShapeRig.AppendChild(TfToken("Other"));
    const SdfPath apart("/Apart");
    for (const SdfPath &prim : {under, apart}) {
        const bool value = prim == apart;
        const std::string where =
            value ? " beside a prim apart" : " beside a prim under the rig";
        beside("a first value" + where, value, [&] {
            channel.Set(Value(channel, 0.3f));
            makePrim(prim);
        });
        beside("undone: a first value" + where, value, [&] {
            removeSpec(channel);
            removePrim(prim);
        });
        beside("a first key" + where, value, [&] {
            channel.SetSpline(Curve(channel, {{2.0, 0.4f}}));
            makePrim(prim);
        });
        // The prim goes in the change that brings a first key on a second
        // control, and the first control's key goes with it.
        beside("a first key on another control" + where + " removed", value,
               [&] {
                   removeSpec(channel);
                   second.SetSpline(Curve(second, {{2.0, 0.4f}}));
                   removePrim(prim);
               });
        beside("first keys on two controls" + where, value, [&] {
            channel.SetSpline(Curve(channel, {{2.0, 0.4f}}));
            second.SetSpline(Curve(second, {{3.0, 0.6f}}));
            makePrim(prim);
        });
        beside("undone: first keys on two controls" + where, value, [&] {
            removeSpec(channel);
            removeSpec(second);
            removePrim(prim);
        });
    }
    // A spec that states another type for a channel of the schema's is
    // none of that: the schema's type stands, and the values with it.
    CHECK(SdfAttributeSpec::New(
        SdfCreatePrimInLayer(strong, channel.GetPrimPath()),
        channel.GetName().GetString(), SdfValueTypeNames->Float,
        SdfVariabilityVarying, /*custom=*/false));
    CHECK(channel.GetTypeName() == SdfValueTypeNames->Double);
    living.Step("a spec of another type on the channel");
    snapshot.Check("a spec of another type on the channel");
    std::printf("the snapshot: kept %zu, patched %zu, frozen %zu; warmed "
                "frames served %zu\n",
                snapshot.kept, snapshot.renewed, snapshot.frozen,
                snapshot.served);
}

/// What RIGEXEC_VERIFY_COMPILE_SPLICE lets pass of a program that differs
/// from a compile's: the lines one promoted avar accounts for, and no
/// other line of that avar, of its step, or of the avar beside it.
void
TestPromotedAvarLines()
{
    const std::string step = "/R/W/category:26/stack:-1", other = "/R/V/x";
    const std::string tx = "/R/W.avars:tx", ty = "/R/W.avars:ty";
    const std::vector<SdfPath> promoted = {SdfPath(tx)};
    const std::vector<std::string> own = {
        "- liveInput " + tx,
        "- reach time " + step,
        "- step " + step + " varying 1010",
        "- watch 5 0." + tx + " wakes " + step,
        "+ rebuild " + tx,
        "+ step " + step + " varying 0010",
        "+ watch 5 1." + tx + " wakes " + step};
    const auto left = [&](const std::vector<std::string> &lines) {
        return RigExecBakedDifferenceBeyondPromotedAvars(
            TfStringJoin(lines, "\n") + "\n", promoted);
    };
    CHECK(left(own).empty());
    // Without a promoted avar every line stays.
    CHECK(RigExecBakedDifferenceBeyondPromotedAvars(
              TfStringJoin(own, "\n") + "\n", {}) ==
          TfStringJoin(own, "\n") + "\n");
    for (const std::string &line :
         {// Another line of the same avar, and of its step.
          "+ shapeFolded " + tx, "- rebuild " + tx, "+ liveInput " + tx,
          "+ step " + step + " after " + other, "+ reach time " + step,
          "- watch 4 0." + tx + " wakes " + step,
          "- watch 5 1." + tx + " wakes " + step,
          "+ watch 5 0." + tx + " wakes " + step,
          // The avar beside it, and another step.
          "+ rebuild " + ty, "- liveInput " + ty,
          "+ watch 5 1." + ty + " wakes " + step,
          "- watch 5 0." + ty + " wakes " + step, "- reach time " + other,
          "- step " + other + " varying 1000"}) {
        std::vector<std::string> lines = own;
        lines.push_back(line);
        // It alone is left.
        const std::string kept = left(lines);
        if (kept != line + "\n") {
            ++failures;
            std::printf("FAIL beside %s, left:\n%s", line.c_str(),
                        kept.c_str());
        }
    }
    // The step's other flags have to agree.
    std::vector<std::string> flags = own;
    flags[2] = "- step " + step + " varying 1110";
    CHECK(left(flags) == flags[2] + "\n" + own[5] + "\n");
}

/// A character of a file: each of \p avars, over the three. One named with
/// a `?` before it may be left to the digest or compile; the others are
/// values.
void
TestFile(const std::string &file, const SdfPath &rig, const SdfPath &mesh,
         const SdfPath &bent, const std::vector<std::string> &avars)
{
    // RIGEXEC_TEST_BROUGHT: the avars hold time samples before the rig is
    // first compiled, in a layer over the file, and that is all they are
    // taken over.
    const bool brought = std::getenv("RIGEXEC_TEST_BROUGHT") != nullptr;
    std::vector<SdfLayerRefPtr> kept;
    std::string opened = file;
    if (brought) {
        const UsdStageRefPtr bare = UsdStage::Open(file);
        CHECK(bare);
        std::vector<UsdAttribute> keyed;
        for (const std::string &name : avars) {
            const UsdAttribute avar = bare->GetAttributeAtPath(
                SdfPath(name.substr(name[0] == '?' ? 1 : 0)));
            CHECK(avar);
            keyed.push_back(avar);
        }
        opened =
            Shot(Arc::Sublayer, Animation(keyed), bare->GetRootLayer(), &kept)
                ->GetIdentifier();
    }
    Scene s(opened, rig, mesh, bent);
    Living living(&s);
    Snapshot snapshot(&living);
    if (brought) {
        living.moreTimes = {3.0, 14.0};
        living.samePrograms = false;
    }
    // RIGEXEC_TEST_UNDER names the ones to take, where not all three.
    const char *only = std::getenv("RIGEXEC_TEST_UNDER");
    for (const Under under :
         {Under::Default, Under::Samples, Under::Spline, Under::Brought}) {
        if (brought != (under == Under::Brought) ||
            (only && !std::strstr(only, Name(under))))
            continue;
        for (const std::string &name : avars) {
            const bool read = name[0] != '?';
            const UsdAttribute avar =
                s.stage->GetAttributeAtPath(SdfPath(name.substr(read ? 0 : 1)));
            CHECK(avar);
            if (!avar)
                continue;
            Counts counts;
            Opinions(s, living, snapshot, avar, under, avar.GetPath().GetText(),
                     read, read, &counts);
            std::printf("%s, over %s: %zu of %zu steps compiled, %zu left to "
                        "the digest\n",
                        avar.GetPath().GetText(), Name(under), counts.compiled,
                        counts.steps, counts.suspect);
        }
    }
    std::printf("the snapshot: kept %zu, patched %zu, frozen %zu; warmed "
                "frames served %zu\n",
                snapshot.kept, snapshot.renewed, snapshot.frozen,
                snapshot.served);
}

/// A character of a file, as a wire drawn in a graph and undone leaves it:
/// \p avar connected to \p source in the stronger layer, then that spec
/// removed.
void
TestWire(const std::string &file, const SdfPath &rig, const SdfPath &mesh,
         const SdfPath &bent, const SdfPath &avar, const SdfPath &source)
{
    Scene s(file, rig, mesh, bent);
    const UsdAttribute to = s.stage->GetAttributeAtPath(avar);
    const UsdAttribute from = s.stage->GetAttributeAtPath(source);
    CHECK(to && from);
    const SdfLayerHandle strong = s.stage->GetSessionLayer();
    CHECK(!strong->GetAttributeAtPath(avar));
    s.stage->SetEditTarget(strong);
    // So that the wire shows.
    from.Set(Value(from, 1.0f));
    Living living(&s);
    Snapshot snapshot(&living);
    to.AddConnection(source);
    living.Step("the wire drawn");
    snapshot.Check("the wire drawn");
    strong->GetPrimAtPath(avar.GetPrimPath())
        ->RemoveProperty(strong->GetPropertyAtPath(avar));
    std::printf("the wire undone: %s\n",
                RigExecEvaluatorTesting::StructureDirty(living.Evaluator())
                    ? "left to the digest"
                    : "taken as a value");
    living.Step("the wire undone");
    snapshot.Check("the wire undone");
}

/// A stored pose applied in one change to the property math example of
/// \p examples: the stronger layer's first value for a channel the program
/// patches, for the source a chain's mover is connected to, and for a rest
/// channel, which the program reads through a query pinned to the spec it
/// resolved. While the router could not place the source, the three
/// together were a rebuild: the pinned read is renewed only by an edit the
/// program takes whole, and a whole run renews none. Now the edit is taken,
/// and the query pinned again with it. Then the undo: all three gone at once.
void
TestPose(const std::string &examples)
{
    const SdfPath rig("/PropMathAsset/Rig");
    const SdfPath control = rig.AppendPath(SdfPath("Controls/RootCtl"));
    const SdfPath settings = rig.AppendChild(TfToken("Settings"));
    const SdfPath gain = settings.AppendProperty(TfToken("maxGain"));
    const SdfPath channel = control.AppendProperty(TfToken("avars:tx"));
    const SdfPath rest = control.AppendProperty(TfToken("rest:tx"));
    Scene s(examples + "/09_PropertyMathMovers.usda", rig,
            SdfPath("/PropMathAsset/Geom/Card"),
            control.AppendProperty(TfToken("avars:ty")));
    const SdfLayerHandle strong = s.stage->GetSessionLayer();
    s.stage->SetEditTarget(s.stage->GetRootLayer());
    CHECK(s.stage->DefinePrim(settings, TfToken("Scope"))
              .CreateAttribute(gain.GetNameToken(), SdfValueTypeNames->Float)
              .Set(1.0f));
    CHECK(s.stage
              ->GetAttributeAtPath(
                  rig.AppendPath(SdfPath("Movers/ClampGain.inputs:max")))
              .SetConnections({gain}));
    CHECK(s.stage->GetAttributeAtPath(rest).Set(0.25));
    s.stage->SetEditTarget(strong);
    Living living(&s);
    Snapshot snapshot(&living);
    const auto step = [&](const std::string &name,
                          const std::function<void()> &edit) {
        const size_t builds = living.Evaluator().GetBakedProgramBuildCount();
        {
            SdfChangeBlock block;
            edit();
        }
        const RigExecNoticeDisposition said =
            living.Evaluator().GetLastNoticeDisposition();
        const bool suspect =
            RigExecEvaluatorTesting::StructureDirty(living.Evaluator());
        living.Step(name);
        snapshot.Check(name);
        const bool built =
            living.Evaluator().GetBakedProgramBuildCount() != builds;
        std::printf(
            "%s: %s%s%s\n", name.c_str(),
            said == RigExecNoticeDisposition::Edited ? "placed" : "not placed",
            suspect ? ", left to the digest" : "", built ? ", compiled" : "");
        // The digest may be asked, and says the rig is the one it was.
        if (said != RigExecNoticeDisposition::Edited || built) {
            ++failures;
            std::printf("FAIL %s: not taken as values\n", name.c_str());
        }
    };
    step("a pose's first values", [&] {
        CHECK(s.stage->GetAttributeAtPath(channel).Set(0.5));
        CHECK(s.stage->GetAttributeAtPath(gain).Set(0.25f));
        CHECK(s.stage->GetAttributeAtPath(rest).Set(0.75));
    });
    step("the pose's values gone", [&] {
        for (const SdfPath &path : {channel, gain, rest})
            if (const SdfPrimSpecHandle prim =
                    strong->GetPrimAtPath(path.GetPrimPath()))
                prim->RemoveProperty(strong->GetPropertyAtPath(path));
    });
    std::printf("the snapshot: kept %zu, patched %zu, frozen %zu; warmed "
                "frames served %zu\n",
                snapshot.kept, snapshot.renewed, snapshot.frozen,
                snapshot.served);
}

} // namespace

/// With no argument, the character made here; else `file rig mesh bent
/// avar...`: a character of a file, an avar to pose it by and the ones to
/// give opinions; or `wire file rig mesh bent avar source`; or `pose
/// examples`, the directory of the examples.
int
main(int argc, char **argv)
{
    // A verify hook that aborts leaves the steps before it to be read.
    std::setvbuf(stdout, nullptr, _IONBF, 0);
    PlugRegistry::GetInstance().RegisterPlugins(
        TfAbsPath(RIGEXEC_SCHEMA_RESOURCE_DIR));
    if (argc == 3 && std::string(argv[1]) == "pose") {
        try {
            TestPose(argv[2]);
        } catch (const std::exception &error) {
            ++failures;
            std::printf("FAIL after %s: %s\n", Living::last.c_str(),
                        error.what());
        }
        std::printf(failures ? "%d failure(s)\n" : "OK\n", failures);
        return failures ? 1 : 0;
    }
    if (argc > 5) {
        try {
            if (std::string(argv[1]) == "wire" && argc == 8)
                TestWire(argv[2], SdfPath(argv[3]), SdfPath(argv[4]),
                         SdfPath(argv[5]), SdfPath(argv[6]), SdfPath(argv[7]));
            else
                TestFile(argv[1], SdfPath(argv[2]), SdfPath(argv[3]),
                         SdfPath(argv[4]),
                         std::vector<std::string>(argv + 5, argv + argc));
        } catch (const std::exception &error) {
            ++failures;
            std::printf("FAIL after %s: %s\n", Living::last.c_str(),
                        error.what());
        }
        std::printf(failures ? "%d failure(s)\n" : "OK\n", failures);
        return failures ? 1 : 0;
    }
    const std::vector<std::function<void()>> tests = {
        [] { TestOpinions(Under::Default); },
        [] { TestOpinions(Under::Samples); },
        [] { TestOpinions(Under::Spline); },
        [] { TestStructure(true); },
        [] { TestStructure(false); },
        [] { TestPromotedAvarLines(); },
        [] { TestBrought(Arc::Sublayer, false); },
        [] { TestBrought(Arc::Reference, false); },
        [] { TestBrought(Arc::Sublayer, true); }};
    for (const auto &test : tests) {
        try {
            test();
        } catch (const std::exception &error) {
            ++failures;
            std::printf("FAIL after %s: %s\n", Living::last.c_str(),
                        error.what());
        }
    }
    if (failures) {
        std::printf("%d failure(s)\n", failures);
        return 1;
    }
    std::printf("OK\n");
    return 0;
}
