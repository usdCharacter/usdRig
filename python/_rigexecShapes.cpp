// rigexec.shapes: the shapes, poses and weights of a character, edited on a
// pxr.Usd.Stage, and the evaluated questions a sculpting tool asks of them.
// Point arrays come in as anything numpy reads, a Vt array included, and go
// out as numpy arrays. Paths go out as strings.
#include "rigExec/api/posedShape.h"
#include "rigExec/api/poseQuery.h"
#include "rigExec/api/rigEvaluator.h"
#include "rigExecAuthoring/poseAuthoring.h"
#include "rigExecAuthoring/shapeAuthoring.h"
#include "rigExecAuthoring/stageEdit.h"
#include "rigExecAuthoring/weightAuthoring.h"
#include "rigExecScene/poseDriver.h"

#include "pxr/external/boost/python/extract.hpp"
#include "pxr/usd/usd/attribute.h"

#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <algorithm>
#include <array>
#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

namespace py = pybind11;
using namespace py::literals;
using namespace rigExec;

PXR_NAMESPACE_USING_DIRECTIVE

namespace {

using Floats = py::array_t<float, py::array::c_style | py::array::forcecast>;
/// Whole numbers, checked by Whole: numpy would cut 9.9 down to 9, take a mask
/// for the points 0 and 1, and wrap what does not fit.
using Ints = py::object;
using Paths = std::vector<std::string>;
/// {property path: number}.
using Values = std::map<std::string, double>;

static_assert(sizeof(GfVec3f) == 3 * sizeof(float));

UsdStageRefPtr
ToStage(const py::object &object)
{
    pxr_boost::python::extract<UsdStagePtr> stage(object.ptr());
    if (object.is_none() || !stage.check() || !stage()) {
        throw py::type_error("needs a pxr.Usd.Stage");
    }
    return UsdStageRefPtr(stage());
}

/// Runs \p call, which may take long, without the interpreter lock, and one
/// at a time over what \p busy guards.
template <class Call>
auto
Long(std::recursive_mutex &busy, Call &&call)
{
    py::gil_scoped_release release;
    const std::lock_guard<std::recursive_mutex> lock(busy);
    return call();
}

/// A path from its text, an Sdf.Path, or anything with a path.
SdfPath
ToPath(const py::handle &object)
{
    if (object.is_none()) {
        return SdfPath();
    }
    std::string text;
    if (py::isinstance<py::str>(object)) {
        text = object.cast<std::string>();
    } else if (py::hasattr(object, "pathString")) {
        text = object.attr("pathString").cast<std::string>();
    } else if (py::hasattr(object, "path")) {
        text = py::str(object.attr("path")).cast<std::string>();
    } else if (py::hasattr(object, "GetPath")) {
        text = py::str(object.attr("GetPath")()).cast<std::string>();
    } else {
        throw py::type_error("needs a prim path");
    }
    if (text.empty()) {
        return SdfPath();
    }
    std::string why;
    if (!SdfPath::IsValidPathString(text, &why)) {
        throw py::value_error("invalid USD path '" + text + "': " + why);
    }
    return SdfPath(text);
}

SdfPathVector
ToPaths(const py::iterable &objects)
{
    SdfPathVector out;
    for (const py::handle &object : objects) {
        out.push_back(ToPath(object));
    }
    return out;
}

/// Whether \p object is a list of paths where one path would do as well.
bool
IsSeveral(const py::handle &object)
{
    return py::isinstance<py::list>(object) ||
           py::isinstance<py::tuple>(object);
}

std::string
Text(const SdfPath &path)
{
    return path.GetString();
}

Paths
Texts(const SdfPathVector &paths)
{
    Paths out;
    for (const SdfPath &path : paths) {
        out.push_back(path.GetString());
    }
    return out;
}

py::array_t<int, py::array::c_style>
Whole(const Ints &object)
{
    using Cast = py::array_t<int, py::array::c_style | py::array::forcecast>;
    const py::array array = py::array::ensure(object);
    if (!array) {
        throw py::type_error("needs an array of whole numbers");
    }
    const char kind = array.dtype().kind();
    if (array.size() > 0 && kind != 'i' && kind != 'u') {
        throw py::type_error(
            "needs whole numbers, not " +
            py::str(array.dtype()).cast<std::string>() +
            (kind == 'b' ? "; np.flatnonzero makes points of a mask" : ""));
    }
    if (array.size() > 0) {
        const auto fits = [](auto from) {
            using T = typename decltype(from)::value_type;
            const T *data = from.data();
            return std::all_of(data, data + from.size(), [](T value) {
                return (value < T(0) || std::uint64_t(value) <= 0x7fffffffu) &&
                       std::int64_t(value) >= -std::int64_t(0x80000000u);
            });
        };
        using Signed = py::array_t<std::int64_t,
                                   py::array::c_style | py::array::forcecast>;
        using Unsigned = py::array_t<std::uint64_t,
                                     py::array::c_style | py::array::forcecast>;
        if (!(kind == 'u' ? fits(Unsigned(array)) : fits(Signed(array)))) {
            throw py::value_error("a number does not fit 32 bits");
        }
    }
    return Cast(array);
}

std::vector<int>
ToInts(const Ints &object)
{
    const auto array = Whole(object);
    return std::vector<int>(array.data(), array.data() + array.size());
}

/// Every point for None, which the C++ side writes as an empty list.
std::vector<int>
ToInts(const std::optional<Ints> &object)
{
    return object ? ToInts(*object) : std::vector<int>();
}

/// Whether a selection was given and holds nothing, which is not every point.
bool
IsNothing(const std::optional<Ints> &object)
{
    return object && ToInts(*object).empty();
}

std::vector<float>
ToFloats(const std::optional<Floats> &array)
{
    return array ? std::vector<float>(array->data(),
                                      array->data() + array->size())
                 : std::vector<float>();
}

/// \p Deltas is RigExecShapeDeltas or RigExecPointOffsets.
template <class Deltas>
Deltas
ToDeltas(const Ints &points, const Floats &offsets)
{
    Deltas out;
    out.indices = ToInts(points);
    const size_t count = out.indices.size();
    if (size_t(offsets.size()) != count * 3 ||
        (count > 0 && offsets.ndim() > 1 &&
         offsets.shape(offsets.ndim() - 1) != 3)) {
        throw py::value_error("needs one offset for each of " +
                              std::to_string(count) + " points");
    }
    const auto *from = reinterpret_cast<const GfVec3f *>(offsets.data());
    out.offsets.assign(from, from + count);
    return out;
}

template <class T>
py::array_t<T>
Array(const T *data, size_t count)
{
    return py::array_t<T>(py::ssize_t(count), count ? data : nullptr);
}

py::array_t<float>
Points(const std::vector<GfVec3f> &points)
{
    py::array_t<float> out({py::ssize_t(points.size()), py::ssize_t(3)});
    std::copy_n(reinterpret_cast<const float *>(points.data()),
                points.size() * 3, out.mutable_data());
    return out;
}

/// Offsets as (indices, offsets).
template <class Deltas>
py::tuple
FromDeltas(const Deltas &deltas)
{
    return py::make_tuple(Array(deltas.indices.data(), deltas.indices.size()),
                          Points(deltas.offsets));
}

/// (indices, offsets) for each of several samples.
std::vector<RigExecShapeDeltas>
ToEach(const py::iterable &deltas)
{
    std::vector<RigExecShapeDeltas> out;
    for (const py::handle &one : deltas) {
        const auto pair = one.cast<std::pair<Ints, Floats>>();
        out.push_back(ToDeltas<RigExecShapeDeltas>(pair.first, pair.second));
    }
    return out;
}

/// What an edit of several did, a dict for each.
py::list
FromEdits(const std::vector<RigExecShapeEdit> &edits)
{
    py::list out;
    for (const RigExecShapeEdit &edit : edits) {
        out.append(
            py::dict("path"_a = Text(edit.path), "done"_a = edit.IsDone(),
                     "reason"_a = edit.reason, "points"_a = edit.points,
                     "shared"_a = Text(edit.shared), "made"_a = Text(edit.made),
                     "unmatched"_a =
                         Array(edit.unmatched.data(), edit.unmatched.size())));
    }
    return out;
}

UsdTimeCode
ToTime(const std::optional<double> &time)
{
    return time ? UsdTimeCode(*time) : UsdTimeCode::Default();
}

/// Overrides, each in its attribute's own type.
RigExecSculptPose
ToPose(const UsdStageRefPtr &stage, const std::optional<double> &time,
       const Values &overrides)
{
    RigExecSculptPose pose;
    pose.time = ToTime(time);
    for (const auto &[text, number] : overrides) {
        const SdfPath path(text);
        const UsdAttribute attribute = stage->GetAttributeAtPath(path);
        if (!attribute) {
            throw py::value_error(text + " does not exist");
        }
        const VtValue value = VtValue::CastToTypeid(
            VtValue(number), attribute.GetTypeName().GetType().GetTypeid());
        if (value.IsEmpty()) {
            throw py::value_error(text + " is not a number");
        }
        pose.overrides.emplace_back(path, value);
    }
    return pose;
}

template <class Enum>
Enum
Named(const std::string &name,
      std::initializer_list<std::pair<const char *, Enum>> names)
{
    std::string known;
    for (const auto &[text, value] : names) {
        if (name == text) {
            return value;
        }
        known += (known.empty() ? "" : ", ") + std::string(text);
    }
    throw py::value_error("'" + name + "' is not one of " + known);
}

std::array<float, 4>
FromQuat(const GfQuatf &q)
{
    const GfVec3f &v = q.GetImaginary();
    return {q.GetReal(), v[0], v[1], v[2]};
}

py::dict
FromAdded(const RigExecAddedPose &added)
{
    return py::dict("pose"_a = Text(added.pose),
                    "interpolator"_a = Text(added.interpolator),
                    "shape"_a = Text(added.shape),
                    "new_interpolator"_a = added.newInterpolator,
                    "rotation_radius"_a = added.rotationRadius,
                    "translation_radius"_a = added.translationRadius,
                    "largest_change"_a = added.largestChange,
                    "most_changed"_a = Text(added.mostChanged));
}

std::vector<RigExecControlValue>
ToControls(const Values &values)
{
    std::vector<RigExecControlValue> out;
    for (const auto &[property, value] : values) {
        out.push_back({SdfPath(property), value});
    }
    return out;
}

RigExecNewPose
ToNewPose(const py::object &driver, const std::array<float, 4> &rotation,
          const std::array<float, 3> &translation, const Values &controls,
          const std::string &name, const std::string &type,
          const py::object &interpolator)
{
    RigExecNewPose pose;
    pose.driver = ToPath(driver);
    pose.rotation = GfQuatf(rotation[0], rotation[1], rotation[2], rotation[3]);
    pose.translation = GfVec3f(translation[0], translation[1], translation[2]);
    pose.controls = ToControls(controls);
    pose.name = name;
    pose.type = TfToken(type);
    pose.interpolator = ToPath(interpolator);
    return pose;
}

Values
FromValues(const std::vector<RigExecControlValue> &values)
{
    Values out;
    for (const RigExecControlValue &control : values) {
        out[Text(control.property)] = control.value;
    }
    return out;
}

py::dict
FromReading(const RigExecDriverReading &reading)
{
    return py::dict("ok"_a = reading.ok, "reason"_a = reading.reason,
                    "rotation"_a = FromQuat(reading.rotation),
                    "translation"_a =
                        std::array<float, 3>{reading.translation[0],
                                             reading.translation[1],
                                             reading.translation[2]},
                    "angle"_a = reading.angle);
}

/// An evaluator of the character for the questions below, apart from any the
/// host draws with.
class Watcher {
public:
    Watcher(const py::object &stage, const py::object &rig)
        : _stage(ToStage(stage)), _rig(ToPath(rig)), _evaluator(_stage, _rig)
    {
        std::vector<std::string> errors;
        if (!Long(_busy, [&] { return _evaluator.Compile(&errors); })) {
            throw std::runtime_error(
                "the rig does not compile" +
                (errors.empty() ? std::string() : ": " + errors[0]));
        }
    }

    RigExecRigPose Evaluate(const RigExecSculptPose &pose)
    {
        std::vector<RigExecValueOverride> overrides;
        for (const auto &[path, value] : pose.overrides) {
            RigExecValueOverride entry;
            entry.prim = path.GetPrimPath();
            entry.attribute = path.GetNameToken();
            entry.value = value;
            overrides.push_back(std::move(entry));
        }
        const RigExecRigPose result = Long(_busy, [&] {
            _evaluator.SetInteractiveOverrides(std::move(overrides));
            RigExecRigPose evaluated = _evaluator.Evaluate(pose.time);
            _evaluator.ClearInteractiveOverrides();
            return evaluated;
        });
        if (!result.valid) {
            throw std::runtime_error("the rig does not evaluate" +
                                     (result.diagnostics.empty()
                                          ? std::string()
                                          : ": " + result.diagnostics[0]));
        }
        return result;
    }

    py::array_t<float> MeshPoints(const py::object &mesh,
                                  const std::optional<double> &time,
                                  const Values &overrides)
    {
        SdfPath path = ToPath(mesh);
        if (path.IsPrimPath()) {
            path = path.AppendProperty(TfToken("points"));
        }
        const RigExecRigPose result = Evaluate(ToPose(_stage, time, overrides));
        const auto it = result.movedProperties.find(path);
        if (it == result.movedProperties.end() ||
            !it->second.IsHolding<VtVec3fArray>()) {
            throw py::value_error("the rig does not move " + Text(path));
        }
        const VtVec3fArray &points = it->second.UncheckedGet<VtVec3fArray>();
        return Points({points.cbegin(), points.cend()});
    }

    Values PreviewOff(const py::iterable &shapes,
                      const std::optional<double> &time,
                      const Values &overrides)
    {
        const RigExecSculptPose pose = ToPose(_stage, time, overrides);
        Values out;
        for (const auto &[path, value] : RigExecPreviewShapesOff(
                 _stage, _rig, Evaluate(pose), pose, ToPaths(shapes))) {
            out[Text(path)] = VtValue::Cast<double>(value).Get<double>();
        }
        return out;
    }

    py::list Firing(const py::object &mesh, const std::optional<Ints> &points,
                    const std::optional<double> &time, const Values &overrides,
                    float minimumWeight)
    {
        const RigExecSculptPose pose = ToPose(_stage, time, overrides);
        py::list out;
        if (IsNothing(points)) {
            return out;
        }
        for (const RigExecFiringShape &firing :
             RigExecListFiringShapes(_stage, _rig, ToPath(mesh), Evaluate(pose),
                                     pose, ToInts(points), minimumWeight)) {
            py::list samples;
            for (const RigExecFiringSample &sample : firing.samples) {
                samples.append(
                    py::make_tuple(Text(sample.sample), sample.share));
            }
            out.append(py::dict(
                "shape"_a = Text(firing.shape), "weight"_a = firing.weight,
                "pose"_a = Text(firing.pose),
                "combined"_a = Texts(firing.combinedShapes),
                "samples"_a = samples, "offset"_a = firing.offset));
        }
        return out;
    }

    py::dict Measure(const py::object &driver,
                     const std::optional<double> &time, const Values &overrides)
    {
        return FromReading(RigExecMeasureDriver(
            _stage, ToPath(driver), Evaluate(ToPose(_stage, time, overrides))));
    }

    SdfPath Turned(const SdfPathVector &controls, const RigExecSculptPose &pose,
                   const Values &rest)
    {
        const RigExecSculptPose rested = ToPose(_stage, std::nullopt, rest);
        return Long(_busy, [&] {
            return RigExecFindTurnedJoint(_evaluator, _stage, controls, pose,
                                          rested);
        });
    }

    std::string TurnedJoint(const py::iterable &controls,
                            const std::optional<double> &time,
                            const Values &overrides, const Values &rest)
    {
        return Text(
            Turned(ToPaths(controls), ToPose(_stage, time, overrides), rest));
    }

    /// What the pose's controls reach, authored when \p write.
    py::dict Reach(const py::object &pose, const std::optional<double> &time,
                   const Values &overrides, int maxSteps, bool write)
    {
        const SdfPath path = ToPath(pose);
        const RigExecPoseGoal goal = RigExecReadPoseGoal(_stage, path);
        if (!goal.refused.empty()) {
            throw py::value_error(Text(goal.refused[0].first) + " " +
                                  goal.refused[0].second);
        }
        std::vector<std::pair<SdfPath, double>> values;
        for (const RigExecControlValue &control : goal.values) {
            values.emplace_back(control.property, control.value);
        }
        const RigExecSculptPose at = ToPose(_stage, time, overrides);
        const RigExecPoseReach reach = Long(_busy, [&] {
            return RigExecReachPose(_evaluator, _stage, path, values, at,
                                    maxSteps);
        });
        Values reached;
        for (const auto &[property, value] : reach.values) {
            reached[Text(property)] = value;
        }
        if (write) {
            RigExecSetControls(_stage, ToControls(reached), at.time);
        }
        return py::dict("values"_a = reached, "weight"_a = reach.weight,
                        "recorded_weight"_a = reach.givenWeight,
                        "evaluations"_a = reach.evaluations);
    }

    std::vector<float> Along(const py::object &pose, int steps,
                             const std::optional<double> &time,
                             const Values &rest)
    {
        if (steps < 1) {
            throw py::value_error("needs one step or more");
        }
        const SdfPath path = ToPath(pose);
        std::vector<RigExecSculptPose> poses;
        for (int i = 0; i <= steps; ++i) {
            const RigExecPoseGoal goal = RigExecReadPoseGoal(
                _stage, path, float(i) / float(steps), ToControls(rest));
            if (!goal.refused.empty()) {
                throw py::value_error(Text(goal.refused[0].first) + " " +
                                      goal.refused[0].second);
            }
            poses.push_back(ToPose(_stage, time, FromValues(goal.values)));
        }
        return Long(_busy, [&] {
            return RigExecEvaluateAlong(
                _evaluator, _stage, poses,
                path.AppendProperty(TfToken("outputs:weight")));
        });
    }

    /// Adds a pose, and a shape where there is a mover, for where \p controls
    /// have put the rig.
    py::dict AddPoseHere(const py::iterable &controls, const py::object &mover,
                         const py::object &driver, const std::string &name,
                         const std::string &type,
                         const py::object &interpolator, bool propose,
                         const std::optional<double> &time,
                         const Values &overrides, const Values &rest)
    {
        const RigExecSculptPose pose = ToPose(_stage, time, overrides);
        const SdfPathVector properties = ToPaths(controls);
        RigExecNewPose next;
        next.driver =
            driver.is_none() ? Turned(properties, pose, rest) : ToPath(driver);
        if (next.driver.IsEmpty()) {
            throw py::value_error("no joint is turned by these controls; name "
                                  "the driver");
        }
        const RigExecDriverReading reading =
            RigExecMeasureDriver(_stage, next.driver, Evaluate(pose));
        if (!reading.ok) {
            throw py::value_error(reading.reason);
        }
        next.rotation = reading.rotation;
        next.translation = reading.translation;
        for (const SdfPath &property : properties) {
            const UsdAttribute attribute = _stage->GetAttributeAtPath(property);
            VtValue value;
            if (!attribute || !attribute.Get(&value, pose.time)) {
                throw py::value_error(Text(property) + " has no value");
            }
            for (const auto &[path, held] : pose.overrides) {
                value = path == property ? held : value;
            }
            next.controls.push_back(
                {property, VtValue::Cast<double>(value).Get<double>()});
        }
        next.name = name;
        next.type = TfToken(type);
        next.interpolator = ToPath(interpolator);
        return FromAdded(
            propose ? RigExecProposePose(_stage, _rig, next, ToPath(mover))
                    : RigExecAddPose(_stage, _rig, next, ToPath(mover)));
    }

private:
    UsdStageRefPtr _stage;
    SdfPath _rig;
    RigExecRigEvaluator _evaluator;
    std::recursive_mutex _busy;
};

/// RigExecSculptSession, and what its shapes take turns by.
struct Session {
    UsdStageRefPtr stage;
    std::shared_ptr<RigExecSculptSession> session;
    std::recursive_mutex busy;
};

/// RigExecPosedShape with the session it stands on.
struct Sculpt {
    std::shared_ptr<Session> on;
    std::unique_ptr<RigExecPosedShape> shape;
    /// The samples left out, and why.
    std::map<std::string, std::string> refused;
};

std::shared_ptr<Session>
OpenSession(const py::object &stage, const py::object &rig)
{
    auto out = std::make_shared<Session>();
    out->stage = ToStage(stage);
    const SdfPath path = ToPath(rig);
    std::string reason;
    out->session = Long(out->busy, [&] {
        return RigExecSculptSession::Open(out->stage, path, &reason);
    });
    if (!out->session) {
        throw py::value_error(reason);
    }
    return out;
}

std::unique_ptr<Sculpt>
OpenShape(const std::shared_ptr<Session> &on, const py::object &sample)
{
    auto out = std::make_unique<Sculpt>();
    out->on = on;
    const SdfPathVector paths = IsSeveral(sample)
                                    ? ToPaths(sample.cast<py::iterable>())
                                    : SdfPathVector{ToPath(sample)};
    std::string reason;
    std::vector<std::pair<SdfPath, std::string>> refused;
    out->shape = Long(on->busy, [&] {
        return RigExecPosedShape::Open(on->session, paths, &reason, &refused);
    });
    if (!out->shape) {
        throw py::value_error(reason);
    }
    for (const auto &[path, why] : refused) {
        out->refused[Text(path)] = why;
    }
    return out;
}

void
BindSculpt(py::module_ &m)
{
    py::class_<Session, std::shared_ptr<Session>>(
        m, "SculptSession",
        "A rig held open for sculpting. Opening compiles it, which is slow on\n"
        "a large one and can be done on another thread while nothing edits\n"
        "the stage; open() then finds any sample of any shape at once.")
        .def(py::init(&OpenSession), "stage"_a, "rig"_a)
        .def("open", &OpenShape, "sample"_a,
             "A PosedShape of the sample, or of a list of them that move one\n"
             "mesh, the lead first.")
        .def(
            "prepare",
            [](Session &self) {
                return Long(self.busy, [&] { return self.session->Prepare(); });
            },
            "Takes in the edits made since, ahead of the next use. False when\n"
            "the rig does not evaluate.")
        .def_property_readonly(
            "build_count",
            [](const Session &self) { return self.session->GetBuildCount(); },
            "How many times the rig was compiled.");
    py::class_<Sculpt>(
        m, "PosedShape",
        "Sculpting one sample of a shape on the posed mesh. measure() at the\n"
        "start of a stroke, solve() while it moves, refine() at its end, then\n"
        "author the offsets with add_deltas() and call update(). With several\n"
        "samples all of them are given the same offsets, and together they\n"
        "put the mesh where it was drawn.")
        .def(py::init([](const py::object &stage, const py::object &rig,
                         const py::object &sample) {
                 return OpenShape(OpenSession(stage, rig), sample);
             }),
             "stage"_a, "rig"_a, "sample"_a)
        .def_property_readonly(
            "samples",
            [](const Sculpt &self) { return Texts(self.shape->GetSamples()); },
            "The samples that are open, the lead first.")
        .def_property_readonly(
            "refused", [](const Sculpt &self) { return self.refused; },
            "{sample: why it was left out}.")
        .def(
            "measure",
            [](Sculpt &self, const std::optional<Ints> &points,
               const std::optional<double> &time, const Values &overrides,
               float minimumEffect, float singularRatio) {
                RigExecPosedMeasureOptions options;
                options.points = ToInts(points);
                options.minimumEffect = minimumEffect;
                options.singularRatio = singularRatio;
                const RigExecSculptPose pose =
                    ToPose(self.on->stage, time, overrides);
                RigExecPosedMeasure m;
                if (IsNothing(points)) {
                    m.reason = "no points to measure";
                } else {
                    m = Long(self.on->busy, [&] {
                        return self.shape->Measure(pose, options);
                    });
                }
                return py::dict(
                    "ok"_a = m.ok, "reason"_a = m.reason, "effect"_a = m.effect,
                    "shares"_a = m.shares, "point_count"_a = m.pointCount,
                    "singular"_a = Array(m.singular.data(), m.singular.size()),
                    "limited"_a = Array(m.limited.data(), m.limited.size()),
                    "bytes"_a = m.bytes, "seconds"_a = m.seconds);
            },
            "points"_a = py::none(), "time"_a = py::none(),
            "overrides"_a = Values(), "minimum_effect"_a = 0.05f,
            "singular_ratio"_a = 1e-3f,
            "Measures how each point answers an offset at a pose. singular\n"
            "points cannot be moved; limited ones have offsets held back.\n"
            "shares is how much of each sample's offsets its shape adds.")
        .def(
            "update",
            [](Sculpt &self) {
                return Long(self.on->busy,
                            [&] { return self.shape->Update(); });
            },
            "Evaluates the same pose again after an edit was authored. False\n"
            "when the rig answers otherwise now: measure() again.")
        .def_property_readonly(
            "points",
            [](const Sculpt &self) {
                return Points(self.shape->GetPosedPoints());
            },
            "The deformed mesh at the measured pose.")
        .def(
            "scaled_points",
            [](Sculpt &self, float factor) {
                std::vector<GfVec3f> points;
                std::string reason;
                if (!Long(self.on->busy, [&] {
                        return self.shape->EvaluateScaled(factor, &points,
                                                          &reason);
                    })) {
                    throw py::value_error(reason);
                }
                return Points(points);
            },
            "factor"_a,
            "The deformed mesh with the samples' offsets multiplied. Authors\n"
            "nothing.")
        .def(
            "solve",
            [](const Sculpt &self, const Ints &indices, const Floats &moves) {
                return FromDeltas(self.shape->Solve(
                    ToDeltas<RigExecPointOffsets>(indices, moves)));
            },
            "indices"_a, "moves"_a,
            "(indices, offsets) that move the deformed points by moves.")
        .def(
            "refine",
            [](Sculpt &self, const Ints &indices, const Floats &moves,
               int maxIterations, float tolerance) {
                RigExecPosedRefineOptions options;
                options.maxIterations = maxIterations;
                options.tolerance = tolerance;
                const auto deltas =
                    ToDeltas<RigExecPointOffsets>(indices, moves);
                const RigExecPosedResidual r = Long(self.on->busy, [&] {
                    return self.shape->Refine(deltas, options);
                });
                return py::dict(
                    "ok"_a = r.ok, "reason"_a = r.reason,
                    "indices"_a = Array(r.offsets.indices.data(),
                                        r.offsets.indices.size()),
                    "offsets"_a = Points(r.offsets.offsets),
                    "max_error"_a = r.maxError, "rms_error"_a = r.rmsError,
                    "first_max_error"_a = r.firstMaxError, "spill"_a = r.spill,
                    "evaluations"_a = r.evaluations, "skipped"_a = r.skipped,
                    "unreached"_a =
                        Array(r.unreached.data(), r.unreached.size()));
            },
            "indices"_a, "moves"_a, "max_iterations"_a = 4,
            "tolerance"_a = 1e-4f,
            "solve(), corrected against the evaluated rig, with its errors.");
}

/// The points a sample moves.
size_t
CountDeltas(const py::object &stage, const py::object &sample)
{
    return RigExecReadShapeDeltas(ToStage(stage), ToPath(sample))
        .indices.size();
}

void
BindShapes(py::module_ &m)
{
    m.def(
        "list_shapes",
        [](const py::object &stage, const py::object &mover) {
            py::list out;
            for (const RigExecShapeInfo &info :
                 RigExecListShapes(ToStage(stage), ToPath(mover))) {
                py::list samples;
                for (const RigExecShapeSampleInfo &sample : info.samples) {
                    samples.append(py::dict("path"_a = Text(sample.path),
                                            "activation"_a = sample.activation,
                                            "dense"_a = sample.dense,
                                            "source"_a = Text(sample.source)));
                }
                out.append(py::dict(
                    "path"_a = Text(info.path), "weight"_a = info.weight,
                    "weight_source"_a = Text(info.weightSource),
                    "interpolator"_a = Text(info.interpolator),
                    "on"_a = info.on, "combined"_a = Texts(info.combinedShapes),
                    "samples"_a = samples));
            }
            return out;
        },
        "stage"_a, "mover"_a,
        "The shapes of a blend-shape mover, as authored; those that are turned "
        "off last.");
    m.def(
        "find_mover",
        [](const py::object &stage, const py::object &rig,
           const py::object &mesh) {
            return Text(RigExecFindBlendShapeMover(ToStage(stage), ToPath(rig),
                                                   ToPath(mesh)));
        },
        "stage"_a, "rig"_a, "mesh"_a);
    m.def(
        "ensure_mover",
        [](const py::object &stage, const py::object &rig,
           const py::object &mesh, const std::string &name) {
            return Text(RigExecEnsureBlendShapeMover(
                ToStage(stage), ToPath(rig), ToPath(mesh), name));
        },
        "stage"_a, "rig"_a, "mesh"_a, "name"_a = "Shapes",
        "The mesh's blend-shape mover, made before its skinning if needed.");
    m.def(
        "create_shape",
        [](const py::object &stage, const py::object &mover,
           const std::string &name) {
            return Text(
                RigExecCreateShape(ToStage(stage), ToPath(mover), name));
        },
        "stage"_a, "mover"_a, "name"_a);
    m.def(
        "rename_shape",
        [](const py::object &stage, const py::object &shape,
           const std::string &name) {
            return Text(
                RigExecRenameShape(ToStage(stage), ToPath(shape), name));
        },
        "stage"_a, "shape"_a, "name"_a);
    m.def(
        "duplicate_shape",
        [](const py::object &stage, const py::object &shape,
           const std::string &name) {
            return Text(
                RigExecDuplicateShape(ToStage(stage), ToPath(shape), name));
        },
        "stage"_a, "shape"_a, "name"_a);
    m.def(
        "remove_shape",
        [](const py::object &stage, const py::object &shape) {
            RigExecRemoveShape(ToStage(stage), ToPath(shape));
        },
        "stage"_a, "shape"_a);
    m.def(
        "remove_shapes",
        [](const py::object &stage, const py::iterable &paths) {
            return FromEdits(
                RigExecRemoveShapes(ToStage(stage), ToPaths(paths)));
        },
        "stage"_a, "paths"_a,
        "Removes shapes and samples in one change of the stage, a combination\n"
        "with the shapes it reads if they are named. Returns a dict for each:\n"
        "path, done, and the reason when not.");
    m.def(
        "duplicate_shapes",
        [](const py::object &stage,
           const std::vector<std::pair<py::object, std::string>> &shapes) {
            std::vector<std::pair<SdfPath, std::string>> given;
            for (const auto &[shape, name] : shapes) {
                given.emplace_back(ToPath(shape), name);
            }
            return FromEdits(RigExecDuplicateShapes(ToStage(stage), given));
        },
        "stage"_a, "shapes"_a,
        "Duplicates each (shape, new name); made is the new shape.");
    m.def(
        "set_shapes_on",
        [](const py::object &stage, const py::iterable &shapes, bool on) {
            return FromEdits(
                RigExecSetShapesOn(ToStage(stage), ToPaths(shapes), on));
        },
        "stage"_a, "shapes"_a, "on"_a,
        "Turns shapes off, or on again. One that is off keeps its offsets and\n"
        "what drives it, and moves nothing. mute_shapes() only looks.");
    m.def(
        "add_in_between",
        [](const py::object &stage, const py::object &shape, float activation,
           const std::string &name) {
            return Text(RigExecAddInBetween(ToStage(stage), ToPath(shape),
                                            activation, name));
        },
        "stage"_a, "shape"_a, "activation"_a, "name"_a = "",
        "Adds a sample that holds what the shape already is there.");
    m.def(
        "remove_in_between",
        [](const py::object &stage, const py::object &sample) {
            RigExecRemoveInBetween(ToStage(stage), ToPath(sample));
        },
        "stage"_a, "sample"_a);
    m.def(
        "read_deltas",
        [](const py::object &stage, const py::object &sample) {
            return FromDeltas(
                RigExecReadShapeDeltas(ToStage(stage), ToPath(sample)));
        },
        "stage"_a, "sample"_a, "(indices, offsets) of a sample.");
    m.def(
        "add_deltas",
        [](const py::object &stage, const py::object &sample,
           const Ints &indices, const Floats &offsets) -> py::object {
            const auto deltas = ToDeltas<RigExecShapeDeltas>(indices, offsets);
            if (IsSeveral(sample)) {
                return FromEdits(RigExecAddShapeDeltas(
                    ToStage(stage), ToPaths(sample.cast<py::iterable>()),
                    deltas));
            }
            return py::int_(
                RigExecAddShapeDeltas(ToStage(stage), ToPath(sample), deltas));
        },
        "stage"_a, "sample"_a, "indices"_a, "offsets"_a,
        "Adds offsets. Returns how many points the sample then moves.\n\n"
        "This, erase_deltas, scale_deltas and prune_deltas also take a list "
        "of\n"
        "samples, which are edited alike in one change of the stage. Returns\n"
        "a dict for each then: path, done, reason, points, and shared, the\n"
        "one before it that has the same offsets.");
    m.def(
        "add_each",
        [](const py::object &stage, const py::iterable &samples,
           const py::iterable &deltas) {
            return FromEdits(RigExecAddShapeDeltas(
                ToStage(stage), ToPaths(samples), ToEach(deltas)));
        },
        "stage"_a, "samples"_a, "deltas"_a,
        "Adds to each sample its own (indices, offsets).");
    m.def(
        "replace_each",
        [](const py::object &stage, const py::iterable &samples,
           const py::iterable &deltas, bool wholeShape) {
            return FromEdits(RigExecReplaceShapeDeltas(
                ToStage(stage), ToPaths(samples), ToEach(deltas), wholeShape));
        },
        "stage"_a, "samples"_a, "deltas"_a, "whole_shape"_a = false);
    m.def(
        "replace_deltas",
        [](const py::object &stage, const py::object &sample,
           const Ints &indices, const Floats &offsets, bool wholeShape) {
            return RigExecReplaceShapeDeltas(
                ToStage(stage), ToPath(sample),
                ToDeltas<RigExecShapeDeltas>(indices, offsets), wholeShape);
        },
        "stage"_a, "sample"_a, "indices"_a, "offsets"_a,
        "whole_shape"_a = false);
    m.def(
        "erase_deltas",
        [](const py::object &stage, const py::object &sample,
           const Ints &points,
           const std::optional<Floats> &amounts) -> py::object {
            if (IsSeveral(sample)) {
                return FromEdits(RigExecEraseShapeDeltas(
                    ToStage(stage), ToPaths(sample.cast<py::iterable>()),
                    ToInts(points), ToFloats(amounts)));
            }
            return py::int_(
                RigExecEraseShapeDeltas(ToStage(stage), ToPath(sample),
                                        ToInts(points), ToFloats(amounts)));
        },
        "stage"_a, "sample"_a, "points"_a, "amounts"_a = py::none());
    m.def(
        "scale_deltas",
        [](const py::object &stage, const py::object &sample, float factor,
           const std::optional<Ints> &points) -> py::object {
            const bool nothing = IsNothing(points);
            if (IsSeveral(sample)) {
                return FromEdits(RigExecScaleShapeDeltas(
                    ToStage(stage), ToPaths(sample.cast<py::iterable>()),
                    nothing ? 1.0f : factor, ToInts(points)));
            }
            return py::int_(nothing ? CountDeltas(stage, sample)
                                    : RigExecScaleShapeDeltas(
                                          ToStage(stage), ToPath(sample),
                                          factor, ToInts(points)));
        },
        "stage"_a, "sample"_a, "factor"_a, "points"_a = py::none(),
        "Multiplies offsets; 0 clears them.");
    m.def(
        "mirror_deltas",
        [](const py::object &stage, const py::object &sample,
           const Ints &pointMap, int axis, const std::string &mode,
           const std::optional<Ints> &sources, const py::object &to) {
            std::vector<int> unmatched;
            const size_t moved = RigExecMirrorShapeDeltas(
                ToStage(stage), ToPath(sample), ToInts(pointMap), axis,
                Named<RigExecShapeMirror>(
                    mode, {{"mirror", RigExecShapeMirror::Mirror},
                           {"flip", RigExecShapeMirror::Flip}}),
                ToInts(sources), ToPath(to), &unmatched);
            return py::make_tuple(moved,
                                  Array(unmatched.data(), unmatched.size()));
        },
        "stage"_a, "sample"_a, "point_map"_a, "axis"_a, "mode"_a = "mirror",
        "sources"_a = py::none(), "to"_a = py::none(),
        "(points the result moves, points with no opposite to go to).");
    m.def(
        "mirror_each",
        [](const py::object &stage,
           const std::vector<std::pair<py::object, py::object>> &pairs,
           const Ints &pointMap, int axis, const std::string &mode,
           const std::optional<Ints> &sources) {
            std::vector<RigExecShapeMirrorPair> given;
            for (const auto &[sample, to] : pairs) {
                given.push_back({ToPath(sample), ToPath(to)});
            }
            return FromEdits(RigExecMirrorShapeDeltas(
                ToStage(stage), given, ToInts(pointMap), axis,
                Named<RigExecShapeMirror>(
                    mode, {{"mirror", RigExecShapeMirror::Mirror},
                           {"flip", RigExecShapeMirror::Flip}}),
                ToInts(sources)));
        },
        "stage"_a, "pairs"_a, "point_map"_a, "axis"_a, "mode"_a = "mirror",
        "sources"_a = py::none(),
        "mirror_deltas for each (sample, to or None), in one change.");
    m.def(
        "copy_deltas",
        [](const py::object &stage, const py::object &from,
           const py::object &to, bool add, const std::optional<Ints> &points) {
            if (IsNothing(points)) {
                return CountDeltas(stage, to);
            }
            return RigExecCopyShapeDeltas(ToStage(stage), ToPath(from),
                                          ToPath(to), add, ToInts(points));
        },
        "stage"_a, "source"_a, "to"_a, "add"_a = false,
        "points"_a = py::none());
    m.def(
        "prune_deltas",
        [](const py::object &stage, const py::object &sample,
           float tolerance) -> py::object {
            if (IsSeveral(sample)) {
                return FromEdits(RigExecPruneShapeDeltas(
                    ToStage(stage), ToPaths(sample.cast<py::iterable>()),
                    tolerance));
            }
            return py::int_(RigExecPruneShapeDeltas(ToStage(stage),
                                                    ToPath(sample), tolerance));
        },
        "stage"_a, "sample"_a, "tolerance"_a);
    m.def(
        "make_sparse",
        [](const py::object &stage, const py::object &sample, float tolerance) {
            return RigExecMakeShapeSparse(ToStage(stage), ToPath(sample),
                                          tolerance);
        },
        "stage"_a, "sample"_a, "tolerance"_a = 0.0f);
    m.def(
        "drive_shape",
        [](const py::object &stage, const py::object &shape,
           const py::object &source) {
            RigExecDriveShape(ToStage(stage), ToPath(shape), ToPath(source));
        },
        "stage"_a, "shape"_a, "source"_a,
        "Connects a shape's weight, or frees it when source is None.");
    m.def(
        "combine_shapes",
        [](const py::object &stage, const py::object &shape,
           const py::iterable &shapes, const std::string &mode) {
            RigExecCombineShapes(
                ToStage(stage), ToPath(shape), ToPaths(shapes),
                Named<RigExecShapeCombine>(
                    mode, {{"product", RigExecShapeCombine::Product},
                           {"minimum", RigExecShapeCombine::Minimum}}));
        },
        "stage"_a, "shape"_a, "shapes"_a, "mode"_a = "product",
        "Drives a shape's weight from the evaluated weights of others.");
    m.def(
        "one_edit",
        [](const py::object &stage, const py::function &edit) {
            RigExecOneEdit once(ToStage(stage));
            const pxr_boost::python::object given(once.GetStage());
            const py::object made =
                edit(py::reinterpret_borrow<py::object>(given.ptr()));
            once.Commit();
            return made;
        },
        "stage"_a, "edit"_a,
        "Calls edit with a private stage and makes what it wrote there one "
        "change of the stage, or none when it raises. Returns what edit does. "
        "Each operation here is one change already: this is for several.");
    m.def(
        "mute_shapes",
        [](const py::iterable &shapes) {
            Values out;
            for (const auto &[path, value] :
                 RigExecMuteShapes(ToPaths(shapes))) {
                out[Text(path)] = double(value.UncheckedGet<float>());
            }
            return out;
        },
        "shapes"_a,
        "Overrides that show the rig without some shapes. Their poses stay\n"
        "on, so the other shapes keep their weights. Authors nothing.");
}

void
BindPoses(py::module_ &m)
{
    m.def(
        "read_pose_goal",
        [](const py::object &stage, const py::object &pose, float amount,
           const Values &rest) {
            const RigExecPoseGoal goal = RigExecReadPoseGoal(
                ToStage(stage), ToPath(pose), amount, ToControls(rest));
            std::map<std::string, std::string> refused;
            for (const auto &[path, why] : goal.refused) {
                refused[Text(path)] = why;
            }
            return py::make_tuple(FromValues(goal.values), refused);
        },
        "stage"_a, "pose"_a, "amount"_a = 1.0f, "rest"_a = Values(),
        "({control: value} that reaches the pose, {control: why it cannot}).\n"
        "amount goes from rest, or a control's schema default, to the pose.");
    m.def(
        "go_to_pose",
        [](const py::object &stage, const py::object &pose, float amount,
           const std::optional<double> &time, const Values &rest) {
            return FromValues(RigExecGoToPose(ToStage(stage), ToPath(pose),
                                              amount, ToTime(time),
                                              ToControls(rest)));
        },
        "stage"_a, "pose"_a, "amount"_a = 1.0f, "time"_a = py::none(),
        "rest"_a = Values(),
        "Sets the controls to what the pose recorded. Returns {control:\n"
        "value}. RigWatcher.go_to_pose() checks that it is reached.");
    m.def(
        "find_interpolator",
        [](const py::object &stage, const py::object &rig,
           const py::object &driver) {
            return Text(RigExecFindPoseInterpolator(ToStage(stage), ToPath(rig),
                                                    ToPath(driver)));
        },
        "stage"_a, "rig"_a, "driver"_a);
    const auto def = [&m](const char *name, bool propose, const char *doc) {
        m.def(
            name,
            [propose](
                const py::object &stage, const py::object &rig,
                const py::object &driver, const std::array<float, 4> &rotation,
                const std::array<float, 3> &translation, const Values &controls,
                const std::string &poseName, const std::string &type,
                const py::object &interpolator, const py::object &mover) {
                const RigExecNewPose pose =
                    ToNewPose(driver, rotation, translation, controls, poseName,
                              type, interpolator);
                return FromAdded(
                    propose ? RigExecProposePose(ToStage(stage), ToPath(rig),
                                                 pose, ToPath(mover))
                            : RigExecAddPose(ToStage(stage), ToPath(rig), pose,
                                             ToPath(mover)));
            },
            "stage"_a, "rig"_a, "driver"_a, "rotation"_a,
            "translation"_a = std::array<float, 3>{0, 0, 0},
            "controls"_a = Values(), "name"_a = "", "type"_a = "",
            "interpolator"_a = py::none(), "mover"_a = py::none(), doc);
    };
    def("propose_pose", true, "What add_pose() would add. Authors nothing.");
    def("add_pose", false,
        "Adds a pose at a rotation (w, x, y, z) of a joint from its rest and,\n"
        "with a mover, an empty shape it drives. RigWatcher.add_pose_here()\n"
        "measures the rotation.");
    m.def(
        "find_joint_controls",
        [](const py::object &stage, const py::object &rig,
           const py::object &joint) {
            const RigExecJointControls found = RigExecFindJointControls(
                ToStage(stage), ToPath(rig), ToPath(joint));
            return py::make_tuple(Texts(found.properties), found.source);
        },
        "stage"_a, "rig"_a, "joint"_a,
        "(rotation channels that turn a joint, how they were found).");
    m.def(
        "find_other_side",
        [](const py::object &stage, const py::object &path) {
            return Text(RigExecFindOtherSide(ToStage(stage), ToPath(path)));
        },
        "stage"_a, "path"_a,
        "The prim whose name has the other side's word, or ''.");

    py::class_<Watcher>(
        m, "RigWatcher",
        "An evaluator that answers what the rig does at a pose. overrides are\n"
        "{property: number} standing in for authored values.")
        .def(py::init<const py::object &, const py::object &>(), "stage"_a,
             "rig"_a)
        .def("points", &Watcher::MeshPoints, "mesh"_a, "time"_a = py::none(),
             "overrides"_a = Values(), "The deformed mesh.")
        .def("firing", &Watcher::Firing, "mesh"_a, "points"_a = py::none(),
             "time"_a = py::none(), "overrides"_a = Values(),
             "minimum_weight"_a = 1e-3f,
             "The shapes that are on, heaviest first; with points, only those\n"
             "that move one of them.")
        .def("preview_off", &Watcher::PreviewOff, "shapes"_a,
             "time"_a = py::none(), "overrides"_a = Values(),
             "Overrides that show what set_shapes_on(..., False) will at this\n"
             "pose, before the rig compiles it: combinations of the shapes\n"
             "stay, where mute_shapes() takes them along.")
        .def("measure_driver", &Watcher::Measure, "driver"_a,
             "time"_a = py::none(), "overrides"_a = Values(),
             "Where a joint or control stands from its rest.")
        .def("find_turned_joint", &Watcher::TurnedJoint, "controls"_a,
             "time"_a = py::none(), "overrides"_a = Values(),
             "rest"_a = Values(), "The joint the controls turn most, or ''.")
        .def(
            "reach_pose",
            [](Watcher &self, const py::object &pose,
               const std::optional<double> &time, const Values &overrides,
               int maxSteps) {
                return self.Reach(pose, time, overrides, maxSteps, false);
            },
            "pose"_a, "time"_a = py::none(), "overrides"_a = Values(),
            "max_steps"_a = 8,
            "The weight a pose's recorded controls reach and, where it is\n"
            "not 1, the values that bring it nearest. Authors nothing.")
        .def(
            "go_to_pose",
            [](Watcher &self, const py::object &pose,
               const std::optional<double> &time, const Values &overrides,
               int maxSteps) {
                return self.Reach(pose, time, overrides, maxSteps, true);
            },
            "pose"_a, "time"_a = py::none(), "overrides"_a = Values(),
            "max_steps"_a = 8,
            "reach_pose(), with the values set on the controls.")
        .def("weight_along_pose", &Watcher::Along, "pose"_a, "steps"_a = 16,
             "time"_a = py::none(), "rest"_a = Values(),
             "The pose's weight from the rest to the pose, steps + 1 of them.")
        .def("add_pose_here", &Watcher::AddPoseHere, "controls"_a,
             "mover"_a = py::none(), "driver"_a = py::none(), "name"_a = "",
             "type"_a = "", "interpolator"_a = py::none(), "propose"_a = false,
             "time"_a = py::none(), "overrides"_a = Values(),
             "rest"_a = Values(),
             "Adds a pose, and with a mover a shape it drives, where controls\n"
             "have put the rig. propose says what it would add.");
}

py::tuple
FromSkin(const RigExecSkinWeights &skin)
{
    const size_t size = size_t(skin.elementSize);
    const std::vector<py::ssize_t> shape = {
        py::ssize_t(skin.indices.size() / size), py::ssize_t(size)};
    return py::make_tuple(py::array_t<int>(shape, skin.indices.cdata()),
                          py::array_t<float>(shape, skin.weights.cdata()));
}

void
BindWeights(py::module_ &m)
{
    m.def(
        "read_weight_tree",
        [](const py::object &stage, const py::object &mover,
           const std::optional<double> &time) {
            static const char *const kinds[] = {"static", "sphere",  "plane",
                                                "curve",  "dynamic", "combine",
                                                "other"};
            py::list out;
            for (const RigExecWeightNode &node : RigExecReadWeightTree(
                     ToStage(stage), ToPath(mover), ToTime(time))) {
                out.append(py::dict(
                    "path"_a = Text(node.path), "parent"_a = node.parent,
                    "depth"_a = node.depth, "kind"_a = kinds[int(node.kind)],
                    "flags"_a = node.flags, "mode"_a = node.mode,
                    "display"_a = node.display, "strength"_a = node.strength,
                    "invert"_a = node.invert,
                    "falloff"_a =
                        py::make_tuple(node.falloffMin, node.falloffMax),
                    "shape"_a = py::make_tuple(node.shape[0], node.shape[1],
                                               node.shape[2]),
                    "value_count"_a = node.valueCount));
            }
            return out;
        },
        "stage"_a, "mover"_a, "time"_a = py::none(),
        "The weight objects of a mover, the root first.");
    m.def(
        "apply_weight_edit",
        [](const py::object &stage, const py::object &rig,
           const py::object &mover, const std::string &op,
           const py::object &node, const std::string &text,
           const std::vector<double> &values, size_t pointCount,
           const std::array<double, 3> &center, double radius) {
            using Op = RigExecWeightOp;
            RigExecWeightEdit edit;
            edit.op = Named<Op>(op, {{"add", Op::Add},
                                     {"wrap", Op::Wrap},
                                     {"unwrap", Op::Unwrap},
                                     {"remove", Op::Remove},
                                     {"mode", Op::Mode},
                                     {"strength", Op::Strength},
                                     {"invert", Op::Invert},
                                     {"falloff", Op::Falloff},
                                     {"values", Op::Values},
                                     {"sparse_values", Op::SparseValues}});
            edit.text = text;
            edit.values = values;
            edit.pointCount = pointCount;
            edit.center = GfVec3d(center[0], center[1], center[2]);
            edit.radius = radius;
            RigExecApplyWeightEdit(ToStage(stage), ToPath(rig), ToPath(mover),
                                   ToPath(node), edit);
        },
        "stage"_a, "rig"_a, "mover"_a, "op"_a, "node"_a = py::none(),
        "text"_a = "", "values"_a = std::vector<double>(), "point_count"_a = 0,
        "center"_a = std::array<double, 3>{0, 0, 0}, "radius"_a = 1.0,
        "One edit to a mover's weight objects; see weightAuthoring.h.");
    m.def(
        "read_static_weight",
        [](const py::object &stage, const py::object &weight,
           size_t pointCount) {
            const std::vector<float> values = RigExecReadStaticWeight(
                ToStage(stage), ToPath(weight), pointCount);
            return Array(values.data(), values.size());
        },
        "stage"_a, "weight"_a, "point_count"_a);
    m.def(
        "read_skin_weights",
        [](const py::object &stage, const py::object &mover) {
            return FromSkin(
                RigExecReadSkinWeights(ToStage(stage), ToPath(mover)));
        },
        "stage"_a, "mover"_a,
        "(joint indices, joint weights), one row a point.");
    m.def(
        "write_skin_weights",
        [](const py::object &stage, const py::object &mover, const Ints &joints,
           const Floats &weights) {
            const auto indices = Whole(joints);
            if (indices.ndim() != 2 || weights.ndim() != 2 ||
                indices.shape(0) != weights.shape(0) ||
                indices.shape(1) != weights.shape(1)) {
                throw py::value_error("needs indices and weights of one shape, "
                                      "a row for each point");
            }
            RigExecSkinWeights skin;
            skin.elementSize = int(indices.shape(1));
            skin.indices.assign(indices.data(),
                                indices.data() + indices.size());
            skin.weights.assign(weights.data(),
                                weights.data() + weights.size());
            RigExecWriteSkinWeights(ToStage(stage), ToPath(mover), skin);
        },
        "stage"_a, "mover"_a, "indices"_a, "weights"_a);
    m.def(
        "apply_skin_edit",
        [](const py::object &stage, const py::object &mover, int influence,
           const Ints &points, const Floats &weights, bool normalize,
           size_t pointCount) {
            RigExecSkinEdit edit;
            edit.influence = influence;
            edit.points = ToInts(points);
            edit.weights = ToFloats(weights);
            edit.normalize = normalize;
            edit.pointCount = pointCount;
            RigExecApplySkinEdit(ToStage(stage), ToPath(mover), edit);
        },
        "stage"_a, "mover"_a, "influence"_a, "points"_a, "weights"_a,
        "normalize"_a = true, "point_count"_a = 0,
        "Gives one influence a weight on some points.");
    m.def(
        "influences_at",
        [](const py::object &stage, const py::object &mover, int point) {
            py::list out;
            for (const RigExecPointInfluence &held : RigExecFindPointInfluences(
                     ToStage(stage), ToPath(mover), point)) {
                out.append(py::make_tuple(Text(held.joint), held.weight,
                                          held.influence));
            }
            return out;
        },
        "stage"_a, "mover"_a, "point"_a,
        "[(joint, weight, influence)] at a point, heaviest first.");
}

} // namespace

void
RigExecBindShapes(py::module_ &parent)
{
    py::module_ m = parent.def_submodule(
        "shapes", "Blend shapes, poses and weights: authoring, sculpting on "
                  "the posed mesh, and what fires at a pose.");
    BindShapes(m);
    BindPoses(m);
    BindSculpt(m);
    BindWeights(m);
}
