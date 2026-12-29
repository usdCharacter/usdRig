// Several shapes sculpted and edited as one: what is drawn is what the rig
// then shows, each sample holds the same change, and an edit of many is each
// of its edits by itself, in one change of the stage.
#include "rigExec/api/posedShape.h"
#include "rigExec/api/rigEvaluator.h"
#include "rigExecAuthoring/poseAuthoring.h"
#include "rigExecAuthoring/shapeAuthoring.h"
#include "rigExecShapeStage.h"

#include "pxr/base/plug/registry.h"
#include "pxr/base/tf/notice.h"
#include "pxr/base/tf/pathUtils.h"
#include "pxr/base/tf/weakBase.h"
#include "pxr/usd/sdf/layer.h"
#include "pxr/usd/usd/editContext.h"
#include "pxr/usd/usd/notice.h"
#include "pxr/usd/usd/relationship.h"

#include <cstdio>
#include <functional>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

using namespace rigExec;
using namespace rigExecTest;

PXR_NAMESPACE_USING_DIRECTIVE

static int failures = 0;

#define CHECK(cond)                                                            \
    do {                                                                       \
        if (!(cond)) {                                                         \
            ++failures;                                                        \
            std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);        \
        }                                                                      \
    } while (0)

namespace {

const TfToken kWeight("inputs:weight");

class Rounds : public TfWeakBase {
public:
    explicit Rounds(const UsdStageRefPtr &stage)
        : _key(TfNotice::Register(TfCreateWeakPtr(this), &Rounds::_On,
                                  UsdStageWeakPtr(stage)))
    {
    }
    ~Rounds()
    {
        TfNotice::Revoke(_key);
    }
    int Take()
    {
        const int count = _count;
        _count = 0;
        return count;
    }

private:
    void _On(const UsdNotice::ObjectsChanged &, const UsdStageWeakPtr &)
    {
        ++_count;
    }
    int _count = 0;
    TfNotice::Key _key;
};

SdfPath
Full(const SdfPath &shape)
{
    return shape.AppendChild(TfToken("Full"));
}

/// A bent character with shapes A (0.75), B (0.4) and Off (0), and InBetween
/// at 0.75 with samples at 0.5 and 1.
struct Scene {
    UsdStageRefPtr stage;
    SdfPath mover, a, b, off, between, half;

    Scene()
    {
        stage = ShapeStage();
        PoseShapeStage(stage, 70.0, 50.0);
        mover = RigExecEnsureBlendShapeMover(stage, kShapeRig, kShapeMesh);
        a = Shape("A", 0.75f, 140);
        b = Shape("B", 0.4f, 141);
        off = Shape("Off", 0.0f, 142);
        between = Shape("Between", 0.75f, 143);
        half = RigExecAddInBetween(stage, between, 0.5f, "Half");
    }
    SdfPath Shape(const std::string &name, float weight, int point) const
    {
        const SdfPath path = RigExecCreateShape(stage, mover, name);
        RigExecAddShapeDeltas(stage, Full(path),
                              {{point, point + 33},
                               {GfVec3f(0, 0.3f, 0), GfVec3f(0.1f, 0, 0.2f)}});
        SetWeight(path, weight);
        return path;
    }
    void SetWeight(const SdfPath &shape, float weight) const
    {
        stage->GetAttributeAtPath(shape.AppendProperty(kWeight)).Set(weight);
    }
    std::string Text() const
    {
        std::string text;
        stage->GetRootLayer()->ExportToString(&text);
        return text;
    }
};

std::vector<GfVec3f>
Posed(const UsdStageRefPtr &stage)
{
    RigExecRigEvaluator evaluator(stage, kShapeRig);
    CHECK(evaluator.Compile());
    const RigExecRigPose pose = evaluator.Evaluate(UsdTimeCode::Default());
    const auto it = pose.movedProperties.find(kShapeMeshPoints);
    CHECK(pose.valid && it != pose.movedProperties.end());
    if (it == pose.movedProperties.end()) {
        return {};
    }
    const auto points = it->second.Get<VtVec3fArray>();
    return {points.cbegin(), points.cend()};
}

float
Farthest(const std::vector<GfVec3f> &a, const std::vector<GfVec3f> &b)
{
    float most =
        a.size() == b.size() ? 0.0f : std::numeric_limits<float>::infinity();
    for (size_t i = 0; i < std::min(a.size(), b.size()); ++i) {
        most = std::max(most, (a[i] - b[i]).GetLength());
    }
    return most;
}

RigExecPointOffsets
Dab()
{
    RigExecPointOffsets dab;
    for (int r = 2; r < 7; ++r) {
        for (int c = 12; c < 21; ++c) {
            const float fall = (1.0f - std::abs(float(r) - 4.0f) / 3.0f) *
                               (1.0f - std::abs(float(c) - 16.0f) / 5.0f);
            dab.indices.push_back(r * 33 + c);
            dab.offsets.push_back(GfVec3f(0.05f, 0.2f, -0.1f) * fall);
        }
    }
    return dab;
}

std::vector<GfVec3f>
Moved(std::vector<GfVec3f> points, const RigExecPointOffsets &moves)
{
    for (size_t k = 0; k < moves.indices.size(); ++k) {
        points[size_t(moves.indices[k])] += moves.offsets[k];
    }
    return points;
}

std::vector<GfVec3f>
Dense(const UsdStageRefPtr &stage, const SdfPath &sample)
{
    const RigExecShapeDeltas deltas = RigExecReadShapeDeltas(stage, sample);
    std::vector<GfVec3f> out(33 * 9, GfVec3f(0.0f));
    for (size_t k = 0; k < deltas.indices.size(); ++k) {
        out[size_t(deltas.indices[k])] = deltas.offsets[k];
    }
    return out;
}

/// Draws the dab with \p samples in hand, and checks the picture and what each
/// of \p stores got. Returns the offset they share.
RigExecPointOffsets
Draw(const char *name, const Scene &s, const SdfPathVector &samples,
     const std::vector<float> &shares)
{
    std::string reason;
    const auto session =
        RigExecSculptSession::Open(s.stage, kShapeRig, &reason);
    const auto edit = RigExecPosedShape::Open(session, samples, &reason);
    if (!edit) {
        ++failures;
        std::printf("FAIL %s: %s\n", name, reason.c_str());
        return {};
    }
    CHECK(edit->GetSamples() == samples);
    const std::string before = s.Text();
    const RigExecPosedMeasure measure = edit->Measure({});
    CHECK(measure.ok);
    CHECK(measure.shares.size() == shares.size());
    for (size_t k = 0; k < shares.size() && k < measure.shares.size(); ++k) {
        CHECK(std::abs(measure.shares[k] - shares[k]) < 1e-6f);
    }
    const auto wanted = Moved(edit->GetPosedPoints(), Dab());
    const RigExecPosedResidual refined = edit->Refine(Dab());
    CHECK(refined.ok && refined.unreached.empty());
    CHECK(s.Text() == before);
    std::vector<std::vector<GfVec3f>> held;
    for (const SdfPath &sample : samples) {
        held.push_back(Dense(s.stage, sample));
    }
    Rounds rounds(s.stage);
    for (const RigExecShapeEdit &done : RigExecAddShapeDeltas(
             s.stage, samples,
             {refined.offsets.indices, refined.offsets.offsets})) {
        CHECK(done.IsDone() && done.points >= refined.offsets.indices.size());
    }
    CHECK(rounds.Take() == 1);
    for (size_t k = 0; k < samples.size(); ++k) {
        CHECK(Farthest(Dense(s.stage, samples[k]),
                       Moved(held[k], refined.offsets)) < 1e-6f);
    }
    const float error = Farthest(Posed(s.stage), wanted);
    std::printf("%s: effect %.3f, error %.2g\n", name, measure.effect, error);
    CHECK(error < 1.1e-4f);
    // The next stroke needs no new measurement.
    CHECK(edit->Update());
    CHECK(Farthest(edit->GetPosedPoints(), wanted) < 1.1e-4f);
    return refined.offsets;
}

void
TestDraw()
{
    {
        const Scene s;
        Draw("two on, one off", s, {Full(s.a), Full(s.b), Full(s.off)},
             {0.75f, 0.4f, 0.0f});
        // Each now moves the mesh by the offset in its own poses.
        s.SetWeight(s.a, 0);
        s.SetWeight(s.b, 0);
        s.SetWeight(s.off, 1);
        const auto on = Posed(s.stage);
        RigExecScaleShapeDeltas(s.stage, Full(s.off), 0.0f);
        CHECK(Farthest(on, Posed(s.stage)) > 0.1f);
    }
    {
        const Scene s;
        Draw("both samples of one shape", s,
             {Full(s.between), s.half, Full(s.a)}, {0.5f, 0.5f, 0.75f});
    }
    {
        // On a mover of its own, later in the stack.
        const Scene s;
        RigExecRigBuilder builder =
            RigExecRigBuilder::Create(s.stage, kShapeRig);
        const SdfPath second = builder.NewMoverChain("More", kShapeMeshPoints)
                                   .AddBlendShapeMover("More")
                                   .GetPath();
        const SdfPath c = RigExecCreateShape(s.stage, second, "C");
        s.SetWeight(c, 0.5f);
        Draw("two movers", s, {Full(c), Full(s.a)}, {0.5f, 0.75f});
    }
    {
        // Two samples that name one UsdSkelBlendShape: it gets the offset
        // once, and it counts twice.
        const Scene s;
        const TfToken blendShape("rigExec:blendShape");
        SdfPathVector source;
        s.stage->GetPrimAtPath(Full(s.a))
            .GetRelationship(blendShape)
            .GetTargets(&source);
        s.stage->GetPrimAtPath(Full(s.b))
            .GetRelationship(blendShape)
            .SetTargets(source);
        const RigExecPointOffsets shared =
            Draw("shared offsets", s, {Full(s.a), Full(s.b)}, {0.75f, 0.4f});
        const Scene t;
        const RigExecPointOffsets own =
            Draw("their own", t, {Full(t.a), Full(t.b)}, {0.75f, 0.4f});
        CHECK(shared.indices == own.indices);
        CHECK(Farthest(shared.offsets, own.offsets) < 1e-3f);
        const auto edits =
            RigExecScaleShapeDeltas(s.stage, {Full(s.a), Full(s.b)}, 0.5f);
        CHECK(edits[0].shared.IsEmpty() && edits[1].shared == Full(s.a));
        CHECK(edits[0].points == edits[1].points);
    }
}

void
TestOpen()
{
    const Scene s;
    // Another mesh with a shape of its own.
    const SdfPath other("/Char/Geom/Other");
    const UsdPrim mesh = s.stage->DefinePrim(other, TfToken("Mesh"));
    mesh.GetAttribute(TfToken("points"))
        .Set(VtVec3fArray{GfVec3f(0), GfVec3f(1, 0, 0), GfVec3f(0, 1, 0)});
    const SdfPath away = RigExecCreateShape(
        s.stage, RigExecEnsureBlendShapeMover(s.stage, kShapeRig, other),
        "Away");
    std::string reason;
    const auto session =
        RigExecSculptSession::Open(s.stage, kShapeRig, &reason);
    std::vector<std::pair<SdfPath, std::string>> refused;
    const auto edit = RigExecPosedShape::Open(
        session, {s.a, Full(s.a), Full(away), Full(s.a), Full(s.b)}, &reason,
        &refused);
    CHECK(edit && edit->GetSamples() == SdfPathVector({Full(s.a), Full(s.b)}));
    CHECK(reason.empty() && refused.size() == 3);
    if (refused.size() == 3) {
        CHECK(refused[0].first == s.a);
        CHECK(refused[1].first == Full(away) &&
              refused[1].second.find("/Char/Geom/Other") != std::string::npos);
        CHECK(refused[2].second.find("twice") != std::string::npos);
    }
    CHECK(!RigExecPosedShape::Open(session, {s.a, s.b}, &reason));
    CHECK(reason.find(s.a.GetString() + " is not") == 0);
    CHECK(!RigExecPosedShape::Open(session, SdfPathVector(), &reason));
    CHECK(!reason.empty());

    // Too little of all of them reaches the mesh; together it may be enough.
    for (const SdfPath &shape : {s.a, s.b}) {
        s.SetWeight(shape, 0.03f);
    }
    CHECK(edit->Measure({}).ok);
    CHECK(
        !RigExecPosedShape::Open(session, Full(s.a), &reason)->Measure({}).ok);
    s.SetWeight(s.a, 0.0f);
    const RigExecPosedMeasure weak = edit->Measure({});
    CHECK(!weak.ok && weak.reason.find(s.a.GetString()) != std::string::npos);
    // Turned off is said to be so.
    RigExecSetShapesOn(s.stage, {s.a, s.b}, false);
    CHECK(edit->Measure({}).reason.find("turned off") != std::string::npos);
}

void
TestScaled()
{
    const Scene s;
    std::string reason;
    const auto session =
        RigExecSculptSession::Open(s.stage, kShapeRig, &reason);
    const SdfPathVector samples{Full(s.a), Full(s.b)};
    const auto edit = RigExecPosedShape::Open(session, samples, &reason);
    std::vector<GfVec3f> points;
    CHECK(!edit->EvaluateScaled(1.5f, &points, &reason) && !reason.empty());
    CHECK(edit->Measure({}).ok);
    const auto posed = edit->GetPosedPoints();
    const std::string before = s.Text();
    for (const float factor : {1.0f, 0.0f, 1.5f}) {
        CHECK(edit->EvaluateScaled(factor, &points, &reason));
        CHECK(s.Text() == before && edit->GetPosedPoints() == posed);
        const SdfLayerRefPtr copy = SdfLayer::CreateAnonymous();
        copy->TransferContent(s.stage->GetRootLayer());
        const UsdStageRefPtr scaled = UsdStage::Open(copy);
        RigExecScaleShapeDeltas(scaled, samples, factor);
        CHECK(points == Posed(scaled));
        CHECK((points == posed) == (factor == 1.0f));
    }
    CHECK(edit->Refine(Dab()).ok);
}

/// Scaled once more after what it takes is found ahead, which costs no
/// evaluation where every point moves in a line, and lies nowhere else.
void
TestScaledPrepared(bool mush)
{
    ShapeStageOptions options;
    options.mush = mush;
    const UsdStageRefPtr stage = ShapeStage(options);
    PoseShapeStage(stage, 70.0, 50.0);
    const SdfPath mover =
        RigExecEnsureBlendShapeMover(stage, kShapeRig, kShapeMesh);
    const SdfPath shape = RigExecCreateShape(stage, mover, "A");
    RigExecAddShapeDeltas(
        stage, Full(shape),
        {{140, 141, 173}, {GfVec3f(0, 0.9f, 0), GfVec3f(0.4f), GfVec3f(1)}});
    stage->GetAttributeAtPath(shape.AppendProperty(kWeight)).Set(0.75f);
    std::string reason;
    const auto edit = RigExecPosedShape::Open(
        RigExecSculptSession::Open(stage, kShapeRig, &reason), Full(shape),
        &reason);
    CHECK(!edit->PrepareScaled() && !edit->IsScaledPrepared());
    CHECK(edit->Measure({}).ok);
    std::vector<GfVec3f> points;
    const auto check = [&] {
        CHECK(!edit->IsScaledPrepared());
        CHECK(edit->PrepareScaled() && edit->IsScaledPrepared());
        for (const float factor : {0.0f, 0.3f, 1.0f, 1.7f, 2.0f, 5.0f}) {
            CHECK(edit->EvaluateScaled(factor, &points, &reason));
            const SdfLayerRefPtr copy = SdfLayer::CreateAnonymous();
            copy->TransferContent(stage->GetRootLayer());
            const UsdStageRefPtr scaled = UsdStage::Open(copy);
            RigExecScaleShapeDeltas(scaled, Full(shape), factor);
            // A mesh of 8 by 2 with a bend: 1e-4 is about its tolerance.
            CHECK(Farthest(points, Posed(scaled)) <= (mush ? 0.0f : 1e-4f));
        }
    };
    check();
    // An edit of the offsets is another line.
    RigExecScaleShapeDeltas(stage, Full(shape), 0.5f);
    CHECK(!edit->IsScaledPrepared() && edit->Update());
    check();
    CHECK(edit->Refine({{140}, {GfVec3f(0, 0.1f, 0)}}).ok);
}

/// Each edit of many against the same edits one at a time.
void
TestEditMany()
{
    const std::vector<int> points{140, 141, 173};
    const std::vector<float> amounts{1.0f, 0.5f, 0.25f};
    const RigExecShapeDeltas one{{5, 140}, {GfVec3f(1, 0, 0), GfVec3f(0.5f)}};
    const RigExecShapeDeltas two{{9}, {GfVec3f(0, 0, 2)}};
    std::vector<int> map(33 * 9), left;
    for (int i = 0; i < 33 * 9; ++i) {
        map[size_t(i)] = i / 33 * 33 + 32 - i % 33;
        if (i % 33 <= 16) {
            left.push_back(i);
        }
    }
    using Many = std::function<std::vector<RigExecShapeEdit>(
        const UsdStagePtr &, const SdfPathVector &)>;
    using Each =
        std::function<size_t(const UsdStagePtr &, const SdfPath &, size_t)>;
    const std::vector<std::tuple<const char *, Many, Each>> edits = {
        {"add",
         [&](auto &stage, auto &samples) {
             return RigExecAddShapeDeltas(stage, samples, one);
         },
         [&](auto &stage, auto &sample, size_t) {
             return RigExecAddShapeDeltas(stage, sample, one);
         }},
        {"add each",
         [&](auto &stage, auto &samples) {
             return RigExecAddShapeDeltas(
                 stage, samples,
                 std::vector<RigExecShapeDeltas>{one, two, one});
         },
         [&](auto &stage, auto &sample, size_t k) {
             return RigExecAddShapeDeltas(stage, sample, k == 1 ? two : one);
         }},
        {"replace",
         [&](auto &stage, auto &samples) {
             return RigExecReplaceShapeDeltas(stage, samples, {one, two, one},
                                              true);
         },
         [&](auto &stage, auto &sample, size_t k) {
             return RigExecReplaceShapeDeltas(stage, sample, k == 1 ? two : one,
                                              true);
         }},
        {"erase",
         [&](auto &stage, auto &samples) {
             return RigExecEraseShapeDeltas(stage, samples, points, amounts);
         },
         [&](auto &stage, auto &sample, size_t) {
             return RigExecEraseShapeDeltas(stage, sample, points, amounts);
         }},
        {"clear",
         [&](auto &stage, auto &samples) {
             return RigExecScaleShapeDeltas(stage, samples, 0.0f);
         },
         [&](auto &stage, auto &sample, size_t) {
             return RigExecScaleShapeDeltas(stage, sample, 0.0f);
         }},
        {"prune",
         [&](auto &stage, auto &samples) {
             return RigExecPruneShapeDeltas(stage, samples, 0.25f);
         },
         [&](auto &stage, auto &sample, size_t) {
             return RigExecPruneShapeDeltas(stage, sample, 0.25f);
         }},
        {"mirror",
         [&](auto &stage, auto &samples) {
             std::vector<RigExecShapeMirrorPair> pairs;
             for (const SdfPath &sample : samples) {
                 pairs.push_back({sample, SdfPath()});
             }
             return RigExecMirrorShapeDeltas(stage, pairs, map, 0,
                                             RigExecShapeMirror::Mirror, left);
         },
         [&](auto &stage, auto &sample, size_t) {
             return RigExecMirrorShapeDeltas(stage, sample, map, 0,
                                             RigExecShapeMirror::Mirror, left);
         }}};
    for (const bool dense : {false, true}) {
        for (const auto &[name, many, each] : edits) {
            Scene s, t;
            const SdfPath bad("/Char/Rig/Nothing");
            for (Scene *scene : {&s, &t}) {
                if (dense) {
                    // B as a whole target mesh.
                    VtVec3fArray target;
                    scene->stage->GetAttributeAtPath(kShapeMeshPoints)
                        .Get(&target);
                    target[7] += GfVec3f(0, 1, 0);
                    const SdfPath path("/Char/Geom/Target");
                    scene->stage->DefinePrim(path, TfToken("Points"))
                        .GetAttribute(TfToken("points"))
                        .Set(target);
                    const UsdPrim sample =
                        scene->stage->GetPrimAtPath(Full(scene->b));
                    sample.GetRelationship(TfToken("rigExec:blendShape"))
                        .SetTargets({});
                    sample.GetRelationship(TfToken("rigExec:targetPoints"))
                        .SetTargets({path.AppendProperty(TfToken("points"))});
                }
            }
            const SdfPathVector samples{Full(s.a), Full(s.b), Full(s.off)};
            Rounds rounds(s.stage);
            const auto done = many(s.stage, samples);
            CHECK(rounds.Take() == 1);
            CHECK(done.size() == samples.size());
            for (size_t k = 0; k < samples.size(); ++k) {
                CHECK(done[k].path == samples[k] && done[k].IsDone());
                CHECK(done[k].points == each(t.stage, samples[k], k));
            }
            if (s.Text() != t.Text()) {
                ++failures;
                std::printf("FAIL %s: not what each does\n", name);
            }
            // One that cannot is left, and the rest are done.
            Scene u;
            const SdfPathVector some{Full(u.a), bad, Full(u.off)};
            const auto partly = many(u.stage, some);
            CHECK(partly[0].IsDone() && !partly[1].IsDone() &&
                  partly[2].IsDone());
            CHECK(partly[1].reason.find(bad.GetString()) != std::string::npos);
            // None can: nothing is authored.
            const std::string text = u.Text();
            Rounds none(u.stage);
            for (const auto &edit : many(u.stage, {bad, u.a, u.mover})) {
                CHECK(!edit.IsDone());
            }
            CHECK(none.Take() == 0 && u.Text() == text);
        }
    }
    // Wrong for all of them.
    const Scene s;
    const std::string text = s.Text();
    for (const std::function<void()> &wrong : {
             std::function<void()>(
                 [&] { RigExecScaleShapeDeltas(s.stage, {Full(s.a)}, NAN); }),
             std::function<void()>([&] {
                 RigExecAddShapeDeltas(s.stage, {Full(s.a), Full(s.b)},
                                       std::vector<RigExecShapeDeltas>{one});
             }),
             std::function<void()>([&] {
                 RigExecEraseShapeDeltas(s.stage, {Full(s.a)}, {1}, {2.0f});
             }),
         }) {
        bool threw = false;
        try {
            wrong();
        } catch (const std::invalid_argument &) {
            threw = true;
        }
        CHECK(threw && s.Text() == text);
    }
}

// Both sides in hand: each gets what the other had.
void
TestMirrorPairs()
{
    const Scene s;
    std::vector<int> map(33 * 9);
    for (int i = 0; i < 33 * 9; ++i) {
        map[size_t(i)] = i / 33 * 33 + 32 - i % 33;
    }
    const auto a = Dense(s.stage, Full(s.a)), b = Dense(s.stage, Full(s.b));
    for (const auto &edit : RigExecMirrorShapeDeltas(
             s.stage, {{Full(s.a), Full(s.b)}, {Full(s.b), Full(s.a)}}, map, 0,
             RigExecShapeMirror::Flip)) {
        CHECK(edit.IsDone());
    }
    const auto a2 = Dense(s.stage, Full(s.a)), b2 = Dense(s.stage, Full(s.b));
    for (size_t i = 0; i < map.size(); ++i) {
        const auto turned = [](GfVec3f v) {
            return GfVec3f(-v[0], v[1], v[2]);
        };
        CHECK(b2[i] == turned(a[size_t(map[i])]));
        CHECK(a2[i] == turned(b[size_t(map[i])]));
    }
    // Two sources for one place: the second is refused.
    const auto edits = RigExecMirrorShapeDeltas(
        s.stage, {{Full(s.a), Full(s.off)}, {Full(s.b), Full(s.off)}}, map, 0,
        RigExecShapeMirror::Flip);
    CHECK(edits[0].IsDone() && !edits[1].IsDone());
}

// Where the edit target does not hold the offsets yet, and where a stronger
// layer hides some.
void
TestLayers()
{
    const Scene s;
    const SdfPathVector samples{Full(s.a), Full(s.b)};
    const SdfPath hidden = Full(s.b)
                               .AppendPath(SdfPath("Shape"))
                               .AppendProperty(TfToken("offsets"));
    s.stage->SetEditTarget(s.stage->GetSessionLayer());
    Rounds rounds(s.stage);
    for (const auto &edit : RigExecScaleShapeDeltas(s.stage, samples, 2.0f)) {
        CHECK(edit.IsDone());
    }
    CHECK(rounds.Take() == 1);
    CHECK(Dense(s.stage, Full(s.a))[140] == GfVec3f(0, 0.6f, 0));
    // The session layer now stands over the root layer's A; give B back.
    s.stage->GetSessionLayer()->Clear();
    const SdfAttributeSpecHandle over =
        SdfCreatePrimAttributeInLayer(s.stage->GetSessionLayer(), hidden,
                                      SdfValueTypeNames->Vector3fArray)
            ? s.stage->GetSessionLayer()->GetAttributeAtPath(hidden)
            : SdfAttributeSpecHandle();
    CHECK(over);
    over->SetDefaultValue(VtValue(VtVec3fArray(2, GfVec3f(1))));
    s.stage->SetEditTarget(s.stage->GetRootLayer());
    rounds.Take();
    const auto edits = RigExecScaleShapeDeltas(s.stage, samples, 3.0f);
    CHECK(rounds.Take() == 1);
    CHECK(edits[0].IsDone() && !edits[1].IsDone());
    CHECK(edits[1].reason.find("stronger") != std::string::npos);
    CHECK((Dense(s.stage, Full(s.a))[140] - GfVec3f(0, 0.9f, 0)).GetLength() <
          1e-6f);
    s.stage->GetSessionLayer()->Clear();
    CHECK(Dense(s.stage, Full(s.b))[141] == GfVec3f(0, 0.3f, 0));
}

void
TestRemoveAndDuplicate()
{
    const Scene s;
    const SdfPath mix = RigExecCreateShape(s.stage, s.mover, "Mix");
    RigExecCombineShapes(s.stage, mix, {s.a, s.b},
                         RigExecShapeCombine::Product);
    const std::string before = s.Text();
    Rounds rounds(s.stage);
    // Read by one that stays.
    const auto refused = RigExecRemoveShapes(s.stage, {s.a});
    CHECK(!refused[0].IsDone() && !refused[0].reason.empty());
    CHECK(rounds.Take() == 0 && s.Text() == before);

    const auto copies = RigExecDuplicateShapes(
        s.stage, {{s.a, "A2"}, {s.b, "A2"}, {s.b, "B2"}});
    CHECK(rounds.Take() == 1);
    CHECK(copies[0].IsDone() && !copies[1].IsDone() && copies[2].IsDone());
    CHECK(copies[0].made == s.mover.AppendChild(TfToken("A2")));
    CHECK(copies[1].made.IsEmpty());
    CHECK(Dense(s.stage, Full(copies[2].made)) == Dense(s.stage, Full(s.b)));

    // A shape before the combination that reads it, and samples among them.
    const auto edits = RigExecRemoveShapes(
        s.stage, {s.a, s.b, mix, s.half, Full(s.off), s.off, s.mover});
    CHECK(rounds.Take() == 1);
    for (size_t k = 0; k < edits.size(); ++k) {
        CHECK(edits[k].IsDone() == (k != 6));
    }
    std::vector<std::string> names;
    for (const auto &info : RigExecListShapes(s.stage, s.mover)) {
        names.push_back(info.path.GetName());
    }
    CHECK(names == std::vector<std::string>({"Between", "A2", "B2"}));
    CHECK(s.stage->GetPrimAtPath(Full(s.between)));
    CHECK(!Posed(s.stage).empty());
}

void
TestOnAndOff()
{
    const Scene s;
    RigExecNewPose wanted;
    wanted.driver = kShapeElbow;
    wanted.rotation = GfQuatf(std::cos(0.4f), 0, 0, std::sin(0.4f));
    wanted.controls = {{kShapeElbow.AppendProperty(TfToken("avars:rz")), 45.0}};
    wanted.name = "Bent";
    const RigExecAddedPose pose =
        RigExecAddPose(s.stage, kShapeRig, wanted, s.mover);
    const SdfPath mix = s.Shape("Mix", 0.0f, 150);
    RigExecCombineShapes(s.stage, mix, {s.a, pose.shape},
                         RigExecShapeCombine::Product);
    const auto info = [&](const SdfPath &shape) {
        for (const auto &one : RigExecListShapes(s.stage, s.mover)) {
            if (one.path == shape) {
                return one;
            }
        }
        CHECK(!"listed");
        return RigExecShapeInfo();
    };
    CHECK(info(pose.shape).interpolator == pose.interpolator);
    CHECK(info(s.a).interpolator.IsEmpty() && info(s.a).on);

    const auto all = Posed(s.stage);
    const std::string before = s.Text();
    Rounds rounds(s.stage);
    const SdfPathVector some{s.a, pose.shape, s.a, s.mover};
    const auto off = RigExecSetShapesOn(s.stage, some, false);
    CHECK(rounds.Take() == 1);
    CHECK(off[0].IsDone() && off[1].IsDone() && off[2].IsDone() &&
          !off[3].IsDone());
    CHECK(!info(s.a).on && !info(pose.shape).on && info(s.b).on);
    CHECK(info(pose.shape).weightSource ==
          pose.pose.AppendProperty(TfToken("outputs:weight")));
    // The mesh without them, and with the combination that reads them.
    const auto without = Posed(s.stage);
    CHECK(Farthest(all, without) > 0.05f);
    CHECK((all[150] - without[150]).GetLength() < 1e-5f);
    // One that is off can be edited still.
    CHECK(RigExecScaleShapeDeltas(s.stage, Full(s.a), 1.0f) == 2);
    CHECK(RigExecSetShapesOn(s.stage, {pose.shape, s.a}, true)[1].IsDone());
    CHECK(s.Text() == before && Posed(s.stage) == all);
    // Nothing to do is no change.
    rounds.Take();
    CHECK(RigExecSetShapesOn(s.stage, {s.a}, true)[0].IsDone());
    CHECK(rounds.Take() == 0);
    // All of them.
    SdfPathVector every;
    for (const auto &one : RigExecListShapes(s.stage, s.mover)) {
        every.push_back(one.path);
    }
    RigExecSetShapesOn(s.stage, every, false);
    CHECK(!Posed(s.stage).empty());
    RigExecSetShapesOn(s.stage, every, true);
    CHECK(Posed(s.stage) == all);
}

} // namespace

int
main()
{
    PlugRegistry::GetInstance().RegisterPlugins(
        TfAbsPath(RIGEXEC_SCHEMA_RESOURCE_DIR));
    TestDraw();
    TestOpen();
    TestScaled();
    TestScaledPrepared(false);
    TestScaledPrepared(true);
    TestEditMany();
    TestMirrorPairs();
    TestLayers();
    TestRemoveAndDuplicate();
    TestOnAndOff();
    if (failures) {
        std::printf("%d failure(s)\n", failures);
        return 1;
    }
    std::printf("testRigExecManyShapes: OK\n");
    return 0;
}
