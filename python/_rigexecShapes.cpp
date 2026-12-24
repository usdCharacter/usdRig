// rigexec.shapes: the shapes, poses and weights of a character, edited on a
// pxr.Usd.Stage, and the evaluated questions a sculpting tool asks of them.
// Point arrays come in as anything numpy reads, a Vt array included, and go
// out as numpy arrays. Paths go out as strings.
#include "rigExec/api/posedShape.h"
#include "rigExec/api/poseQuery.h"
#include "rigExec/api/rigEvaluator.h"
#include "rigExecAuthoring/poseAuthoring.h"
#include "rigExecAuthoring/shapeAuthoring.h"
#include "rigExecAuthoring/weightAuthoring.h"
#include "rigExecScene/poseDriver.h"

#include "pxr/external/boost/python/extract.hpp"
#include "pxr/usd/usd/attribute.h"

#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <algorithm>
#include <array>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace py = pybind11;
using namespace py::literals;
using namespace rigExec;

PXR_NAMESPACE_USING_DIRECTIVE

namespace {

using Floats = py::array_t<float, py::array::c_style | py::array::forcecast>;
using Ints = py::array_t<int, py::array::c_style | py::array::forcecast>;
using Paths = std::vector<std::string>;
/// {property path: number}.
using Values = std::map<std::string, double>;

static_assert(sizeof(GfVec3f) == 3 * sizeof(float));

UsdStageRefPtr
ToStage(const py::object &object)
{
    pxr_boost::python::extract<UsdStagePtr> stage(object.ptr());
    if (!stage.check()) {
        throw py::type_error("needs a pxr.Usd.Stage");
    }
    return UsdStageRefPtr(stage());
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

std::vector<int>
ToInts(const std::optional<Ints> &array)
{
    return array
               ? std::vector<int>(array->data(), array->data() + array->size())
               : std::vector<int>();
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
ToDeltas(const Ints &indices, const Floats &offsets)
{
    if (offsets.size() != indices.size() * 3) {
        throw py::value_error("needs one offset for each of " +
                              std::to_string(indices.size()) + " points");
    }
    Deltas out;
    out.indices.assign(indices.data(), indices.data() + indices.size());
    const auto *from = reinterpret_cast<const GfVec3f *>(offsets.data());
    out.offsets.assign(from, from + indices.size());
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
                    "translation_radius"_a = added.translationRadius);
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
    for (const auto &[property, value] : controls) {
        pose.controls.push_back({SdfPath(property), value});
    }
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
        if (!_evaluator.Compile(&errors)) {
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
        _evaluator.SetInteractiveOverrides(std::move(overrides));
        RigExecRigPose result = _evaluator.Evaluate(pose.time);
        _evaluator.ClearInteractiveOverrides();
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

    py::list Firing(const py::object &mesh, const std::optional<Ints> &points,
                    const std::optional<double> &time, const Values &overrides,
                    float minimumWeight)
    {
        const RigExecSculptPose pose = ToPose(_stage, time, overrides);
        py::list out;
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

    std::string TurnedJoint(const py::iterable &controls,
                            const std::optional<double> &time,
                            const Values &overrides)
    {
        return Text(RigExecFindTurnedJoint(_evaluator, _stage,
                                           ToPaths(controls),
                                           ToPose(_stage, time, overrides)));
    }

    std::vector<float> Along(const py::object &pose, int steps,
                             const std::optional<double> &time)
    {
        if (steps < 1) {
            throw py::value_error("needs one step or more");
        }
        const SdfPath path = ToPath(pose);
        std::vector<RigExecSculptPose> poses;
        for (int i = 0; i <= steps; ++i) {
            const RigExecPoseGoal goal =
                RigExecReadPoseGoal(_stage, path, float(i) / float(steps));
            if (!goal.refused.empty()) {
                throw py::value_error(Text(goal.refused[0].first) + " " +
                                      goal.refused[0].second);
            }
            poses.push_back(ToPose(_stage, time, FromValues(goal.values)));
        }
        return RigExecEvaluateAlong(
            _evaluator, _stage, poses,
            path.AppendProperty(TfToken("outputs:weight")));
    }

    /// Adds a pose, and a shape where there is a mover, for where \p controls
    /// have put the rig.
    py::dict AddPoseHere(const py::iterable &controls, const py::object &mover,
                         const py::object &driver, const std::string &name,
                         const std::string &type,
                         const py::object &interpolator, bool propose,
                         const std::optional<double> &time,
                         const Values &overrides)
    {
        const RigExecSculptPose pose = ToPose(_stage, time, overrides);
        const SdfPathVector properties = ToPaths(controls);
        RigExecNewPose next;
        next.driver =
            driver.is_none()
                ? RigExecFindTurnedJoint(_evaluator, _stage, properties, pose)
                : ToPath(driver);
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
            propose ? RigExecProposePose(_stage, _rig, next)
                    : RigExecAddPose(_stage, _rig, next, ToPath(mover)));
    }

private:
    UsdStageRefPtr _stage;
    SdfPath _rig;
    RigExecRigEvaluator _evaluator;
};

/// RigExecPosedShape with the stage its overrides are typed by.
struct Sculpt {
    UsdStageRefPtr stage;
    std::unique_ptr<RigExecPosedShape> shape;
};

void
BindSculpt(py::module_ &m)
{
    py::class_<Sculpt>(
        m, "PosedShape",
        "Sculpting one sample of a shape on the posed mesh. measure() at the\n"
        "start of a stroke, solve() while it moves, refine() at its end, then\n"
        "author the offsets with add_deltas() and call update().")
        .def(py::init([](const py::object &stage, const py::object &rig,
                         const py::object &sample) {
                 auto out = std::make_unique<Sculpt>();
                 out->stage = ToStage(stage);
                 std::string reason;
                 out->shape = RigExecPosedShape::Open(out->stage, ToPath(rig),
                                                      ToPath(sample), &reason);
                 if (!out->shape) {
                     throw py::value_error(reason);
                 }
                 return out;
             }),
             "stage"_a, "rig"_a, "sample"_a)
        .def(
            "measure",
            [](Sculpt &self, const std::optional<Ints> &points,
               const std::optional<double> &time, const Values &overrides,
               float minimumEffect, float singularRatio) {
                RigExecPosedMeasureOptions options;
                options.points = ToInts(points);
                options.minimumEffect = minimumEffect;
                options.singularRatio = singularRatio;
                const RigExecPosedMeasure m = self.shape->Measure(
                    ToPose(self.stage, time, overrides), options);
                return py::dict(
                    "ok"_a = m.ok, "reason"_a = m.reason, "effect"_a = m.effect,
                    "point_count"_a = m.pointCount,
                    "singular"_a = Array(m.singular.data(), m.singular.size()),
                    "bytes"_a = m.bytes, "seconds"_a = m.seconds);
            },
            "points"_a = py::none(), "time"_a = py::none(),
            "overrides"_a = Values(), "minimum_effect"_a = 0.05f,
            "singular_ratio"_a = 1e-3f,
            "Measures how each point answers an offset at a pose.")
        .def(
            "update", [](Sculpt &self) { return self.shape->Update(); },
            "Evaluates the same pose again after an edit was authored.")
        .def_property_readonly(
            "points",
            [](const Sculpt &self) {
                return Points(self.shape->GetPosedPoints());
            },
            "The deformed mesh at the measured pose.")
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
                const RigExecPosedResidual r = self.shape->Refine(
                    ToDeltas<RigExecPointOffsets>(indices, moves), options);
                return py::dict(
                    "ok"_a = r.ok, "reason"_a = r.reason,
                    "indices"_a = Array(r.offsets.indices.data(),
                                        r.offsets.indices.size()),
                    "offsets"_a = Points(r.offsets.offsets),
                    "max_error"_a = r.maxError, "rms_error"_a = r.rmsError,
                    "first_max_error"_a = r.firstMaxError, "spill"_a = r.spill,
                    "evaluations"_a = r.evaluations, "skipped"_a = r.skipped);
            },
            "indices"_a, "moves"_a, "max_iterations"_a = 4,
            "tolerance"_a = 1e-4f,
            "solve(), corrected against the evaluated rig, with its errors.");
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
                out.append(py::dict("path"_a = Text(info.path),
                                    "weight"_a = info.weight,
                                    "weight_source"_a = Text(info.weightSource),
                                    "combined"_a = Texts(info.combinedShapes),
                                    "samples"_a = samples));
            }
            return out;
        },
        "stage"_a, "mover"_a,
        "The shapes of a blend-shape mover, as authored.");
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
           const Ints &indices, const Floats &offsets) {
            return RigExecAddShapeDeltas(
                ToStage(stage), ToPath(sample),
                ToDeltas<RigExecShapeDeltas>(indices, offsets));
        },
        "stage"_a, "sample"_a, "indices"_a, "offsets"_a,
        "Adds offsets. Returns how many points the sample then moves.");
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
           const Ints &points, const std::optional<Floats> &amounts) {
            return RigExecEraseShapeDeltas(ToStage(stage), ToPath(sample),
                                           ToInts(points), ToFloats(amounts));
        },
        "stage"_a, "sample"_a, "points"_a, "amounts"_a = py::none());
    m.def(
        "scale_deltas",
        [](const py::object &stage, const py::object &sample, float factor,
           const std::optional<Ints> &points) {
            return RigExecScaleShapeDeltas(ToStage(stage), ToPath(sample),
                                           factor, ToInts(points));
        },
        "stage"_a, "sample"_a, "factor"_a, "points"_a = py::none());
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
        "copy_deltas",
        [](const py::object &stage, const py::object &from,
           const py::object &to, bool add, const std::optional<Ints> &points) {
            return RigExecCopyShapeDeltas(ToStage(stage), ToPath(from),
                                          ToPath(to), add, ToInts(points));
        },
        "stage"_a, "source"_a, "to"_a, "add"_a = false,
        "points"_a = py::none());
    m.def(
        "prune_deltas",
        [](const py::object &stage, const py::object &sample, float tolerance) {
            return RigExecPruneShapeDeltas(ToStage(stage), ToPath(sample),
                                           tolerance);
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
        [](const py::object &stage, const py::object &pose, float amount) {
            const RigExecPoseGoal goal =
                RigExecReadPoseGoal(ToStage(stage), ToPath(pose), amount);
            std::map<std::string, std::string> refused;
            for (const auto &[path, why] : goal.refused) {
                refused[Text(path)] = why;
            }
            return py::make_tuple(FromValues(goal.values), refused);
        },
        "stage"_a, "pose"_a, "amount"_a = 1.0f,
        "({control: value} that reaches the pose, {control: why it cannot}).");
    m.def(
        "go_to_pose",
        [](const py::object &stage, const py::object &pose, float amount,
           const std::optional<double> &time) {
            return FromValues(RigExecGoToPose(ToStage(stage), ToPath(pose),
                                              amount, ToTime(time)));
        },
        "stage"_a, "pose"_a, "amount"_a = 1.0f, "time"_a = py::none(),
        "Sets the controls that reach the pose. Returns {control: value}.");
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
                    propose
                        ? RigExecProposePose(ToStage(stage), ToPath(rig), pose)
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
        .def("measure_driver", &Watcher::Measure, "driver"_a,
             "time"_a = py::none(), "overrides"_a = Values(),
             "Where a joint or control stands from its rest.")
        .def("find_turned_joint", &Watcher::TurnedJoint, "controls"_a,
             "time"_a = py::none(), "overrides"_a = Values(),
             "The joint the controls turn most, or ''.")
        .def("weight_along_pose", &Watcher::Along, "pose"_a, "steps"_a = 16,
             "time"_a = py::none(),
             "The pose's weight from the rest to the pose, steps + 1 of them.")
        .def("add_pose_here", &Watcher::AddPoseHere, "controls"_a,
             "mover"_a = py::none(), "driver"_a = py::none(), "name"_a = "",
             "type"_a = "", "interpolator"_a = py::none(), "propose"_a = false,
             "time"_a = py::none(), "overrides"_a = Values(),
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
        [](const py::object &stage, const py::object &mover,
           const Ints &indices, const Floats &weights) {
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
