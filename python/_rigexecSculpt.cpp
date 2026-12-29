// rigexec.sculpt: the sculpt and weight brushes of rigExecMath. Arrays come
// in as anything numpy reads, a Vt array included, and go out as numpy arrays.
#include "rigExec/api/taskRanges.h"
#include "rigExecMath/strokeRecord.h"
#include "rigExecMath/weightOps.h"

#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <algorithm>
#include <array>
#include <limits>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace py = pybind11;
using namespace py::literals;
using namespace rigExec;

namespace {

using Floats = py::array_t<float, py::array::c_style | py::array::forcecast>;
using Ints = py::array_t<int, py::array::c_style | py::array::forcecast>;
using Vec = std::array<float, 3>;

static_assert(sizeof(RrVec3f) == 3 * sizeof(float));

RrVec3f
ToVec(const Vec &v)
{
    return RrVec3f(v[0], v[1], v[2]);
}
Vec
FromVec(const RrVec3f &v)
{
    return {v[0], v[1], v[2]};
}
/// \p array's points, checked to be \p count of them.
const RrVec3f *
ToPoints(const Floats &array, size_t count, const char *what)
{
    if (size_t(array.size()) != count * 3)
        throw py::value_error(std::string(what) + " needs " +
                              std::to_string(count) + " points");
    return reinterpret_cast<const RrVec3f *>(array.data());
}
const float *
ToValues(const Floats &array, size_t count, const char *what)
{
    if (size_t(array.size()) != count)
        throw py::value_error(std::string(what) + " needs " +
                              std::to_string(count) + " values");
    return array.data();
}
template <class T>
py::array_t<T>
Array(const T *data, size_t count)
{
    return py::array_t<T>(py::ssize_t(count), count ? data : nullptr);
}
template <class Range>
auto
Array(const Range &range)
{
    return Array(range.data(), range.size());
}
template <class T>
py::array_t<T>
Table(const T *data, size_t rows, size_t columns)
{
    py::array_t<T> out({py::ssize_t(rows), py::ssize_t(columns)});
    std::copy_n(data, rows * columns, out.mutable_data());
    return out;
}
py::array_t<float>
Points(const RrVec3f *points, size_t count)
{
    return Table(reinterpret_cast<const float *>(points), count, 3);
}

/// An enum as the name a script uses.
template <class Enum, size_t N>
Enum
Named(const char *const (&names)[N], const std::string &name, const char *what)
{
    std::string known;
    for (size_t i = 0; i < N; ++i) {
        if (name == names[i])
            return Enum(i);
        known += (i ? ", " : "") + std::string(names[i]);
    }
    throw py::value_error("there is no " + std::string(what) + " '" + name +
                          "'; there are " + known);
}
constexpr const char *kDistances[] = {"volume", "surface", "connected"};
constexpr const char *kProfiles[] = {"linear", "smooth", "easeIn", "easeOut",
                                     "constant"};
constexpr const char *kAxes[] = {"normal", "view", "x", "y", "z"};

RigExecPointBrushKind
PointKind(const std::string &name)
{
    for (int k = 0; k < kRigExecPointBrushKindCount; ++k)
        if (name == RigExecGetPointBrushInfo(RigExecPointBrushKind(k)).name)
            return RigExecPointBrushKind(k);
    throw py::value_error("there is no point brush '" + name + "'");
}
RigExecWeightBrushKind
WeightKind(const std::string &name)
{
    for (int k = 0; k < kRigExecWeightBrushKindCount; ++k)
        if (name == RigExecWeightBrushName(RigExecWeightBrushKind(k)))
            return RigExecWeightBrushKind(k);
    throw py::value_error("there is no weight brush '" + name + "'");
}

/// The tip's settings as attributes of either brush.
template <class Brush>
void
BindTip(py::class_<Brush> &c)
{
#define RIGEXEC_TIP(name, member)                                              \
    c.def_property(                                                            \
        name, [](const Brush &b) { return b.tip.member; },                     \
        [](Brush &b, decltype(RigExecSculptTip::member) v) {                   \
            b.tip.member = std::move(v);                                       \
        })
    RIGEXEC_TIP("radius", radius);
    RIGEXEC_TIP("strength", strength);
    RIGEXEC_TIP("curve", curve);
    RIGEXEC_TIP("hardness", hardness);
    RIGEXEC_TIP("front_faces_only", frontFacesOnly);
    RIGEXEC_TIP("pressure_to_radius", pressureToRadius);
    RIGEXEC_TIP("pressure_to_strength", pressureToStrength);
    RIGEXEC_TIP("tilt_to_stretch", tiltToStretch);
    RIGEXEC_TIP("spacing", spacing);
    RIGEXEC_TIP("dabs_per_second", dabsPerSecond);
    RIGEXEC_TIP("invert", invert);
#undef RIGEXEC_TIP
    c.def_property(
        "distance",
        [](const Brush &b) { return kDistances[int(b.tip.distance)]; },
        [](Brush &b, const std::string &name) {
            b.tip.distance =
                Named<RigExecSculptDistance>(kDistances, name, "distance");
        },
        "How far is measured: \"surface\", \"connected\" or \"volume\".");
    c.def_property(
        "profile", [](const Brush &b) { return kProfiles[int(b.tip.profile)]; },
        [](Brush &b, const std::string &name) {
            b.tip.profile =
                Named<RigExecFalloffProfile>(kProfiles, name, "profile");
        },
        "The falloff: \"smooth\", \"linear\", \"easeIn\", \"easeOut\" or\n"
        "\"constant\". curve, when it has values, replaces it.");
}
/// \p brush with keyword settings set through the attributes above; a wrong
/// name raises.
template <class Brush>
Brush
WithSettings(Brush brush, const py::kwargs &settings)
{
    py::object made = py::cast(std::move(brush));
    for (const auto &setting : settings) {
        if (!py::hasattr(made, setting.first))
            throw py::type_error("a brush has no setting '" +
                                 std::string(py::str(setting.first)) + "'");
        py::setattr(made, setting.first, setting.second);
    }
    return made.cast<Brush>();
}

/// Counts the strokes that borrow an object and so forbid changing it.
struct Lent {
    int strokes = 0;
    void Check(const char *what) const
    {
        if (strokes)
            throw py::value_error(std::string(what) +
                                  " is in use by a stroke under way");
    }
};
/// Holds an object for one stroke, and says so on it.
class Loan {
public:
    Loan() = default;
    /// \p lent belongs to what \p owner keeps.
    Loan(std::shared_ptr<void> owner, Lent *lent)
        : _owner(std::move(owner)), _lent(lent)
    {
        ++_lent->strokes;
    }
    Loan(Loan &&other) noexcept
        : _owner(std::move(other._owner)),
          _lent(std::exchange(other._lent, nullptr))
    {
    }
    Loan &operator=(Loan &&other) noexcept
    {
        std::swap(_owner, other._owner);
        std::swap(_lent, other._lent);
        return *this;
    }
    ~Loan()
    {
        if (_lent)
            --_lent->strokes;
    }

private:
    std::shared_ptr<void> _owner;
    Lent *_lent = nullptr;
};

/// A skin table a script holds.
struct SkinTable : RigExecSkinTable {
    Lent lent;
    /// The table, to change.
    RigExecSkinTable *Edit()
    {
        lent.Check("the skin table");
        return this;
    }
};

/// A surface and the threads it spreads over, which must outlive it.
struct Surface {
    Lent lent;
    std::unique_ptr<RigExecTaskSystem> tasks;
    std::unique_ptr<RigExecSculptSurface> surface;
    RigExecSculptSurface *operator->() const
    {
        return surface.get();
    }
    /// The surface, for a stroke to take or a script to change: one stroke at
    /// a time, and nothing else meanwhile.
    RigExecSculptSurface *Edit() const
    {
        lent.Check("the surface");
        return surface.get();
    }
};

std::vector<RigExecSculptSample>
ToSamples(const py::object &samples)
{
    if (py::isinstance<RigExecSculptSample>(samples))
        return {samples.cast<RigExecSculptSample>()};
    return samples.cast<std::vector<RigExecSculptSample>>();
}
py::dict
ToDict(const RigExecStrokeReport &report)
{
    return py::dict("dabs"_a = report.dabs, "reached"_a = report.reached,
                    "changed"_a = report.changed, "masked"_a = report.masked,
                    "locked"_a = report.locked,
                    "unnormalized"_a = report.unnormalized,
                    "seconds"_a = report.seconds);
}
py::dict
ToDict(const RigExecSkinReport &report)
{
    return py::dict("changed"_a = report.changed, "locked"_a = report.locked,
                    "unnormalized"_a = report.unnormalized);
}
py::dict
ToDict(const RigExecGroupReport &report)
{
    const size_t count = report.points.size();
    const auto rows = [count](const auto &values) {
        return Table(values.data(), count, count ? values.size() / count : 0);
    };
    py::list influences;
    for (const RigExecInfluenceResult &one : report.influences)
        influences.append(
            py::dict("influence"_a = one.influence, "touched"_a = one.touched,
                     "outcome"_a = RigExecInfluenceOutcomeName(one.outcome)));
    py::dict out = ToDict(static_cast<const RigExecSkinReport &>(report));
    out["influences"] = influences;
    out["points"] = Array(report.points);
    out["indices"] = rows(report.indices);
    out["weights"] = rows(report.weights);
    out["old_indices"] = rows(report.oldIndices);
    out["old_weights"] = rows(report.oldWeights);
    out["stuck"] = Array(report.stuck);
    return out;
}
py::list
ToList(const std::vector<RigExecInfluenceShare> &shares)
{
    py::list out;
    for (const RigExecInfluenceShare &share : shares)
        out.append(py::dict("influence"_a = share.influence,
                            "points"_a = share.points, "mean"_a = share.mean,
                            "most"_a = share.most));
    return out;
}
/// One influence, or several in any sequence.
std::vector<int>
ToInfluences(const py::object &influences)
{
    if (!PySequence_Check(influences.ptr()))
        return {influences.cast<int>()};
    return influences.cast<std::vector<int>>();
}
py::object
ToDict(const RigExecSculptHit &hit)
{
    if (!hit)
        return py::none();
    return py::dict(
        "face"_a = hit.face, "point"_a = hit.point, "distance"_a = hit.distance,
        "position"_a = FromVec(hit.position), "normal"_a = FromVec(hit.normal));
}
RigExecStrokeRecord
ToRecord(const std::string &text)
{
    RigExecStrokeRecord record;
    std::string error;
    if (!RigExecReadStrokeRecord(text, &record, &error))
        throw py::value_error(error);
    return record;
}

/// A point stroke with everything it borrows while it runs.
struct PointStroke {
    RigExecPointStroke stroke;
    RigExecStrokeRecord record;
    Loan surface;
    Floats base, source;
    std::vector<Floats> own;

    RigExecPointStrokeInputs Inputs(const std::shared_ptr<Surface> &over,
                                    const py::object &basePoints,
                                    const py::object &sourcePoints,
                                    const py::object &ownOffsets,
                                    const RigExecSculptMirrorMap::Ptr &mirror)
    {
        if (stroke.IsActive())
            throw py::value_error("a stroke is already under way");
        const size_t count = (*over)->PointCount();
        RigExecPointStrokeInputs inputs;
        inputs.mirror = mirror;
        if (!basePoints.is_none()) {
            base = basePoints.cast<Floats>();
            inputs.base = ToPoints(base, count, "base");
        }
        if (!sourcePoints.is_none()) {
            source = sourcePoints.cast<Floats>();
            inputs.source = ToPoints(source, count, "source");
        }
        own.clear();
        if (!ownOffsets.is_none()) {
            own = ownOffsets.cast<std::vector<Floats>>();
        }
        for (const Floats &offsets : own) {
            inputs.own.push_back(ToPoints(offsets, count, "own"));
        }
        inputs.record = &record;
        return inputs;
    }
    py::tuple Tell(const RigExecSculptChange &change) const
    {
        if (!change.mask.empty())
            return py::make_tuple(Array(change.indices), Array(change.mask));
        return py::make_tuple(
            Array(change.indices),
            Points(change.points.data(), change.points.size()));
    }
};

/// A weight stroke with everything it borrows while it runs.
struct WeightStroke {
    RigExecWeightStroke stroke;
    RigExecStrokeRecord record;
    Loan surface, targetLoan, sourceLoan;
    py::object target;
    Floats sourceField, mask;
    std::vector<int> mirrorInfluence;

    RigExecWeightStrokeInputs Inputs(const std::shared_ptr<Surface> &over,
                                     const py::object &source,
                                     const py::object &maskValues,
                                     const RigExecSculptMirrorMap::Ptr &mirror,
                                     const py::object &influences)
    {
        if (stroke.IsActive())
            throw py::value_error("a stroke is already under way");
        const size_t count = (*over)->PointCount();
        RigExecWeightStrokeInputs inputs;
        inputs.mirror = mirror;
        if (py::isinstance<SkinTable>(source)) {
            inputs.sourceSkin = source.cast<const SkinTable *>();
        } else if (!source.is_none()) {
            sourceField = source.cast<Floats>();
            inputs.sourceField = ToValues(sourceField, count, "source");
        }
        if (!maskValues.is_none()) {
            mask = maskValues.cast<Floats>();
            inputs.mask = ToValues(mask, count, "mask");
        }
        if (!influences.is_none()) {
            mirrorInfluence = influences.cast<std::vector<int>>();
            inputs.mirrorInfluence = &mirrorInfluence;
        }
        inputs.record = &record;
        return inputs;
    }
    /// Keeps what the stroke that began borrows.
    void Borrow(const std::shared_ptr<Surface> &over, const py::object &weights,
                const py::object &source)
    {
        const auto lend = [](const py::object &skin) {
            if (!py::isinstance<SkinTable>(skin))
                return Loan();
            const auto table = skin.cast<std::shared_ptr<SkinTable>>();
            return Loan(table, &table->lent);
        };
        surface = Loan(over, &over->lent);
        targetLoan = lend(weights);
        sourceLoan = lend(source);
        target = weights;
    }
    void GiveBack()
    {
        surface = Loan();
        targetLoan = Loan();
        sourceLoan = Loan();
    }
    /// The array a field stroke paints in place.
    float *Field(const py::object &weights, size_t count)
    {
        // Not converted: a copy would leave the caller's array unpainted.
        if (!py::isinstance<py::array_t<float, py::array::c_style>>(weights))
            throw py::type_error(
                "weights are painted in place: pass a float32 numpy array or "
                "a SkinTable");
        auto array = weights.cast<py::array_t<float, py::array::c_style>>();
        ToValues(array, count, "weights");
        return array.mutable_data();
    }
    py::tuple Tell(const RigExecWeightChange &change, bool old) const
    {
        const size_t count = change.indices.size();
        const auto rows = [count](const auto &span) {
            return Table(span.data(), count, count ? span.size() / count : 0);
        };
        const bool skin = py::isinstance<SkinTable>(target);
        if (skin && old)
            return py::make_tuple(
                Array(change.indices), rows(change.skinIndices),
                rows(change.weights), rows(change.oldSkinIndices),
                rows(change.oldWeights));
        if (skin)
            return py::make_tuple(Array(change.indices),
                                  rows(change.skinIndices),
                                  rows(change.weights));
        if (old)
            return py::make_tuple(Array(change.indices), Array(change.weights),
                                  Array(change.oldWeights));
        return py::make_tuple(Array(change.indices), Array(change.weights));
    }
};

RigExecMirrorSide
Side(const std::string &name)
{
    constexpr const char *names[] = {"positiveToNegative",
                                     "negativeToPositive"};
    static_assert(int(RigExecMirrorSide::PositiveToNegative) == 0 &&
                  int(RigExecMirrorSide::NegativeToPositive) == 1);
    return Named<RigExecMirrorSide>(names, name, "side");
}
void
Need(bool ok, const char *what)
{
    if (!ok)
        throw py::value_error(what);
}
constexpr const char *kBadTable =
    "the skin table is not valid, or an argument does not fit it";

void
BindMesh(py::module_ &m)
{
    py::class_<RigExecSculptTopology, std::shared_ptr<RigExecSculptTopology>>(
        m, "Topology", "A mesh's connectivity, built once and shared.")
        .def(py::init([](size_t pointCount, const Ints &counts,
                         const Ints &indices, bool leftHanded) {
                 std::string error;
                 const auto made = RigExecSculptTopology::Create(
                     pointCount, counts.data(), size_t(counts.size()),
                     indices.data(), size_t(indices.size()), &error,
                     leftHanded);
                 if (!made)
                     throw py::value_error(error);
                 // Immutable: everything bound here only reads it.
                 return std::const_pointer_cast<RigExecSculptTopology>(made);
             }),
             "point_count"_a, "face_vertex_counts"_a, "face_vertex_indices"_a,
             "left_handed"_a = false)
        .def_property_readonly("point_count",
                               &RigExecSculptTopology::PointCount)
        .def_property_readonly("face_count", &RigExecSculptTopology::FaceCount)
        .def_property_readonly("bytes", &RigExecSculptTopology::Bytes)
        .def(
            "neighbors",
            [](const RigExecSculptTopology &t, int point) {
                if (point < 0 || size_t(point) >= t.PointCount())
                    throw py::index_error("there is no such point");
                return Array(t.Neighbors(point));
            },
            "point"_a, "The points that share an edge with one.");

    py::class_<RigExecSculptMirrorMap, std::shared_ptr<RigExecSculptMirrorMap>>(
        m, "MirrorMap",
        "Which point answers which across a plane, from rest points.")
        .def(py::init([](const Floats &rest, int axis, py::object plane,
                         float tolerance) {
                 const size_t count = size_t(rest.size()) / 3;
                 const RrVec3f *const points =
                     ToPoints(rest, count, "rest_points");
                 const auto made =
                     plane.is_none()
                         ? RigExecSculptMirrorMap::BuildCentred(points, count,
                                                                axis, tolerance)
                         : RigExecSculptMirrorMap::Build(points, count, axis,
                                                         plane.cast<float>(),
                                                         tolerance);
                 Need(made != nullptr, "the axis is 0, 1 or 2");
                 return std::const_pointer_cast<RigExecSculptMirrorMap>(made);
             }),
             "rest_points"_a, "axis"_a = 0, "plane"_a = py::none(),
             "tolerance"_a = 0.0f,
             "Without plane, it goes through the origin, or the middle of the\n"
             "points when that pairs more of them. A tolerance of 0 is a\n"
             "thousandth of the points' extent.")
        .def_property_readonly(
            "partner",
            [](const RigExecSculptMirrorMap &map) {
                return Array(map.partner);
            },
            "Per point: its partner, itself on the seam, or -1.")
        .def_readonly("axis", &RigExecSculptMirrorMap::axis)
        .def_readonly("plane", &RigExecSculptMirrorMap::plane)
        .def_readonly("seam_count", &RigExecSculptMirrorMap::seamCount)
        .def_readonly("unmatched_count",
                      &RigExecSculptMirrorMap::unmatchedCount);

    m.def(
        "pair_influences",
        [](const Floats &rest, const std::vector<std::string> &names, int axis,
           float plane, float tolerance) {
            const size_t count = size_t(rest.size()) / 3;
            const RrVec3f *const positions =
                ToPoints(rest, count, "rest_positions");
            Need(names.empty() || names.size() == count,
                 "names has one entry per influence, or none");
            RigExecInfluencePairs pairs;
            Need(RigExecPairInfluences(positions,
                                       names.empty() ? nullptr : names.data(),
                                       count, &pairs, axis, plane, tolerance),
                 "the axis is 0, 1 or 2 and the plane a finite number");
            return Array(pairs.partner);
        },
        "rest_positions"_a, "names"_a = std::vector<std::string>(),
        "axis"_a = 0, "plane"_a = 0.0f, "tolerance"_a = 0.0f,
        "Which skin influence answers which across a plane: its partner,\n"
        "itself when central, or -1. Rest positions decide; names such as\n"
        "arm_l and arm_r decide between influences in one place. The\n"
        "tolerance is a share of the skeleton's extent, 0 for a thousandth.");

    py::class_<Surface, std::shared_ptr<Surface>>(
        m, "Surface",
        "The mesh being edited: its points, its mask and an index that\n"
        "follows them. Keep one for each mesh.")
        .def(py::init([](const std::shared_ptr<RigExecSculptTopology> &topology,
                         const Floats &points, size_t threads) {
                 auto made = std::make_shared<Surface>();
                 RigExecRangeRunner ranges;
                 threads = std::min<size_t>(threads, 64);
                 if (threads > 1) {
                     made->tasks = RigExecCreateThreadTaskSystem(threads);
                     ranges =
                         RigExecMakeRangeRunner(made->tasks.get(), threads);
                 }
                 made->surface = std::make_unique<RigExecSculptSurface>(
                     topology,
                     ToPoints(points, topology->PointCount(), "points"),
                     std::move(ranges));
                 return made;
             }),
             py::arg("topology").none(false), "points"_a, "threads"_a = 1)
        .def_property(
            "points",
            [](const Surface &s) {
                return Points(s->Points(), s->PointCount());
            },
            [](const Surface &s, const Floats &points) {
                s.Edit()->SetPoints(
                    ToPoints(points, s->PointCount(), "points"));
            },
            "A copy of the points; assign to replace them all.")
        .def_property(
            "mask", [](const Surface &s) { return Array(s->Mask()); },
            [](const Surface &s, const py::object &mask) {
                if (mask.is_none()) {
                    s.Edit()->SetMask(nullptr);
                    return;
                }
                const Floats values = mask.cast<Floats>();
                s.Edit()->SetMask(ToValues(values, s->PointCount(), "mask"));
            },
            "0 free to 1 protected, a value a point; None or empty for none.")
        .def_property_readonly("bytes",
                               [](const Surface &s) { return s->Bytes(); })
        .def(
            "raycast",
            [](const Surface &s, const Vec &origin, const Vec &direction,
               float maxDistance, bool cull) {
                return ToDict(s->Raycast(
                    {ToVec(origin), ToVec(direction), maxDistance, cull}));
            },
            "origin"_a, "direction"_a,
            "max_distance"_a = std::numeric_limits<float>::infinity(),
            "cull_back_faces"_a = false,
            "The first hit as a dict of face, point, distance, position and\n"
            "normal, or None.")
        .def(
            "closest_point",
            [](const Surface &s, const Vec &position, float maxDistance) {
                return ToDict(s->ClosestPoint(ToVec(position), maxDistance));
            },
            "position"_a,
            "max_distance"_a = std::numeric_limits<float>::infinity())
        .def(
            "points_in_radius",
            [](const Surface &s, const Vec &center, float radius) {
                std::vector<int> out;
                s->PointsInRadius(ToVec(center), radius, &out);
                return Array(out);
            },
            "center"_a, "radius"_a)
        .def(
            "points_along",
            [](const Surface &s, const Vec &center, float radius) {
                std::vector<int> out;
                std::vector<float> distances;
                s->PointsAlong(ToVec(center), -1, radius, &out, &distances);
                return py::make_tuple(Array(out), Array(distances));
            },
            "center"_a, "radius"_a,
            "The points within radius along the surface, and how far each is.");
}

void
BindBrushes(py::module_ &m)
{
    py::class_<RigExecPointBrush> point(
        m, "PointBrush",
        "A brush that moves points, or paints the mask. Keywords set its\n"
        "attributes: PointBrush(\"draw\", 0.3, strength=0.8).");
    BindTip(point);
    point
        .def(py::init([](const std::string &kind, float radius,
                         const py::kwargs &settings) {
                 return WithSettings(
                     RigExecMakePointBrush(PointKind(kind), radius), settings);
             }),
             "kind"_a, "radius"_a)
        .def_property_readonly("kind",
                               [](const RigExecPointBrush &b) {
                                   return RigExecGetPointBrushInfo(b.kind).name;
                               })
        .def_readwrite("iterations", &RigExecPointBrush::iterations)
        .def_readwrite("preserve_volume", &RigExecPointBrush::preserveVolume)
        .def_readwrite("plane_offset", &RigExecPointBrush::planeOffset)
        .def_property(
            "axis",
            [](const RigExecPointBrush &b) { return kAxes[int(b.axis)]; },
            [](RigExecPointBrush &b, const std::string &name) {
                b.axis = Named<RigExecSculptAxis>(kAxes, name, "axis");
            });

    py::class_<RigExecWeightBrush> weight(
        m, "WeightBrush",
        "A brush that paints weights. Keywords set its attributes.");
    BindTip(weight);
    weight
        .def(py::init([](const std::string &kind, float radius,
                         const py::kwargs &settings) {
                 RigExecWeightBrush brush;
                 brush.kind = WeightKind(kind);
                 brush.tip.radius = radius;
                 return WithSettings(std::move(brush), settings);
             }),
             "kind"_a, "radius"_a)
        .def_property_readonly("kind",
                               [](const RigExecWeightBrush &b) {
                                   return RigExecWeightBrushName(b.kind);
                               })
        .def_readwrite("value", &RigExecWeightBrush::value)
        .def_readwrite("end_value", &RigExecWeightBrush::endValue)
        .def_readwrite("accumulate", &RigExecWeightBrush::accumulate)
        .def_readwrite("iterations", &RigExecWeightBrush::iterations)
        .def_readwrite("all_influences", &RigExecWeightBrush::allInfluences);

    m.def(
        "point_brushes",
        [] {
            py::dict out;
            for (int k = 0; k < kRigExecPointBrushKindCount; ++k) {
                const RigExecPointBrushInfo &info =
                    RigExecGetPointBrushInfo(RigExecPointBrushKind(k));
                out[info.name] = py::dict("drags"_a = info.drags,
                                          "uses_amount"_a = info.usesAmount,
                                          "needs_base"_a = info.needsBase,
                                          "needs_source"_a = info.needsSource,
                                          "paints_mask"_a = info.paintsMask,
                                          "inverts"_a = info.inverts);
            }
            return out;
        },
        "Every point brush by name, and what each needs.");
    m.def("weight_brushes", [] {
        std::vector<std::string> names;
        for (int k = 0; k < kRigExecWeightBrushKindCount; ++k)
            names.push_back(RigExecWeightBrushName(RigExecWeightBrushKind(k)));
        return names;
    });

    py::class_<RigExecSculptSample>(m, "Sample", "One pointer event.")
        .def(py::init([](const Vec &position, const Vec &normal,
                         const Vec &view, float pressure, const Vec &tilt,
                         double time, float amount) {
                 RigExecSculptSample s;
                 s.position = ToVec(position);
                 s.normal = ToVec(normal);
                 s.view = ToVec(view);
                 s.pressure = pressure;
                 s.tilt = ToVec(tilt);
                 s.time = time;
                 s.amount = amount;
                 return s;
             }),
             "position"_a, "normal"_a = Vec{}, "view"_a = Vec{},
             "pressure"_a = 1.0f, "tilt"_a = Vec{}, "time"_a = 0.0,
             "amount"_a = 0.0f,
             "normal, view and tilt may stay zero. amount is what twist\n"
             "(radians) and scale (0 none, 1 double) follow.")
        .def_property_readonly(
            "position",
            [](const RigExecSculptSample &s) { return FromVec(s.position); })
        .def_readonly("time", &RigExecSculptSample::time)
        .def_readonly("pressure", &RigExecSculptSample::pressure);
}

void
BindStrokes(py::module_ &m)
{
    py::class_<PointStroke>(
        m, "PointStroke",
        "One stroke at a time: begin, dab as samples arrive, end. The\n"
        "surface's points move as it goes. Keep and reuse the object.")
        .def(py::init<>())
        .def(
            "begin",
            [](PointStroke &s, const std::shared_ptr<Surface> &surface,
               const RigExecPointBrush &brush, const py::object &base,
               const py::object &source,
               const std::shared_ptr<RigExecSculptMirrorMap> &mirror,
               const py::object &own) {
                const auto inputs =
                    s.Inputs(surface, base, source, own, mirror);
                std::string error;
                if (!s.stroke.Begin(surface->Edit(), brush, inputs, &error))
                    throw py::value_error(error);
                s.surface = Loan(surface, &surface->lent);
            },
            py::arg("surface").none(false), "brush"_a, "base"_a = py::none(),
            "source"_a = py::none(), "mirror"_a = nullptr, "own"_a = py::none(),
            "own: with a brush that needs a base, offsets it edits along with\n"
            "the surface, one array a shape; see own_deltas().")
        .def(
            "replay",
            [](PointStroke &s, const std::string &text,
               const std::shared_ptr<Surface> &surface, const py::object &base,
               const py::object &source,
               const std::shared_ptr<RigExecSculptMirrorMap> &mirror,
               const py::object &own) {
                const RigExecStrokeRecord record = ToRecord(text);
                const auto inputs =
                    s.Inputs(surface, base, source, own, mirror);
                std::string error;
                if (!RigExecReplayStroke(record, &s.stroke, surface->Edit(),
                                         inputs, &error))
                    throw py::value_error(error);
                s.surface = Loan(surface, &surface->lent);
            },
            "text"_a, py::arg("surface").none(false), "base"_a = py::none(),
            "source"_a = py::none(), "mirror"_a = nullptr, "own"_a = py::none(),
            "Begins the stroke record() wrote and plays all of it; end it.")
        .def(
            "dab",
            [](PointStroke &s, const py::object &samples) {
                const auto list = ToSamples(samples);
                return s.Tell(s.stroke.Dab(list.data(), list.size()));
            },
            "samples"_a,
            "Takes a Sample or a list of them, oldest first. Returns the\n"
            "points that changed and their positions now, or mask values.")
        .def(
            "end",
            [](PointStroke &s) {
                const RigExecSculptDeltas done = s.stroke.End();
                s.surface = Loan();
                return s.Tell({done.indices, done.deltas, done.maskDeltas});
            },
            "The points the stroke changed, ascending, and by how much.")
        .def(
            "own_deltas",
            [](PointStroke &s, size_t k) {
                const RigExecSculptDeltas done = s.stroke.OwnDeltas(k);
                return py::make_tuple(
                    Array(done.indices),
                    Points(done.deltas.data(), done.deltas.size()));
            },
            "k"_a, "What the stroke that ended did to the k th of begin's own.")
        .def("cancel",
             [](PointStroke &s) {
                 const RigExecSculptChange back = s.stroke.Cancel();
                 s.surface = Loan();
                 return s.Tell(back);
             })
        .def_property_readonly(
            "report",
            [](const PointStroke &s) { return ToDict(s.stroke.Report()); },
            "Counts of the stroke under way or the last one: dabs, points\n"
            "reached, changed and masked, and the seconds spent.")
        .def(
            "record",
            [](const PointStroke &s) {
                return RigExecWriteStrokeRecord(s.record);
            },
            "The stroke as text that replay plays again.")
        .def_property_readonly(
            "bytes", [](const PointStroke &s) { return s.stroke.Bytes(); });

    py::class_<WeightStroke>(
        m, "WeightStroke",
        "Paints a float32 numpy array, one weight a point, or influences of a\n"
        "SkinTable, in place.")
        .def(py::init<>())
        .def(
            "begin",
            [](WeightStroke &s, const std::shared_ptr<Surface> &surface,
               const py::object &weights, const RigExecWeightBrush &brush,
               const py::object &influence, const py::object &source,
               const py::object &mask,
               const std::shared_ptr<RigExecSculptMirrorMap> &mirror,
               const py::object &mirrorInfluence) {
                const auto inputs =
                    s.Inputs(surface, source, mask, mirror, mirrorInfluence);
                RigExecSculptSurface *const over = surface->Edit();
                std::string error;
                const bool ok =
                    py::isinstance<SkinTable>(weights)
                        ? s.stroke.Begin(over, weights.cast<SkinTable *>(),
                                         ToInfluences(influence), brush, inputs,
                                         &error)
                        : s.stroke.Begin(over,
                                         s.Field(weights, over->PointCount()),
                                         brush, inputs, &error);
                if (!ok)
                    throw py::value_error(error);
                s.Borrow(surface, weights, source);
            },
            py::arg("surface").none(false), "weights"_a, "brush"_a,
            "influence"_a = -1, "source"_a = py::none(), "mask"_a = py::none(),
            "mirror"_a = nullptr, "mirror_influence"_a = py::none(),
            "influence is one of a SkinTable's or a list of them, painted as\n"
            "one: see weightStroke.h.")
        .def(
            "replay",
            [](WeightStroke &s, const std::string &text,
               const std::shared_ptr<Surface> &surface,
               const py::object &weights, const py::object &source,
               const py::object &mask,
               const std::shared_ptr<RigExecSculptMirrorMap> &mirror,
               const py::object &mirrorInfluence) {
                const RigExecStrokeRecord record = ToRecord(text);
                const auto inputs =
                    s.Inputs(surface, source, mask, mirror, mirrorInfluence);
                RigExecSculptSurface *const over = surface->Edit();
                std::string error;
                const bool ok =
                    py::isinstance<SkinTable>(weights)
                        ? RigExecReplayStroke(record, &s.stroke, over,
                                              weights.cast<SkinTable *>(),
                                              inputs, &error)
                        : RigExecReplayStroke(
                              record, &s.stroke, over,
                              s.Field(weights, over->PointCount()), inputs,
                              &error);
                if (!ok)
                    throw py::value_error(error);
                s.Borrow(surface, weights, source);
            },
            "text"_a, py::arg("surface").none(false), "weights"_a,
            "source"_a = py::none(), "mask"_a = py::none(),
            "mirror"_a = nullptr, "mirror_influence"_a = py::none(),
            "Begins the stroke record() wrote and plays all of it; end it.")
        .def(
            "dab",
            [](WeightStroke &s, const py::object &samples) {
                const auto list = ToSamples(samples);
                return s.Tell(s.stroke.Dab(list.data(), list.size()), false);
            },
            "samples"_a,
            "Returns the points that changed and their weights now; for a\n"
            "skin their joint indices and joint weights, a row a point.")
        .def(
            "end",
            [](WeightStroke &s) {
                const RigExecWeightChange done = s.stroke.End();
                s.GiveBack();
                return s.Tell(done, true);
            },
            "The points the stroke changed, ascending, their weights now and\n"
            "then their weights before, each as dab returns them.")
        .def("cancel",
             [](WeightStroke &s) {
                 const RigExecWeightChange back = s.stroke.Cancel();
                 s.GiveBack();
                 return s.Tell(back, false);
             })
        .def_property_readonly(
            "report",
            [](const WeightStroke &s) { return ToDict(s.stroke.Report()); },
            "As PointStroke.report, with the rows a lock held back and the\n"
            "rows that do not sum to 1.")
        .def("record",
             [](const WeightStroke &s) {
                 return RigExecWriteStrokeRecord(s.record);
             })
        .def_property_readonly(
            "bytes", [](const WeightStroke &s) { return s.stroke.Bytes(); });
}

void
BindWeights(py::module_ &m)
{
    py::class_<RigExecInfluenceClip>(m, "InfluenceClip",
                                     "Weights copied out of a SkinTable.")
        .def_property_readonly(
            "influences",
            [](const RigExecInfluenceClip &c) { return c.influences; })
        .def_property_readonly(
            "points",
            [](const RigExecInfluenceClip &c) { return Array(c.points); },
            "The points any of them holds.")
        .def_property_readonly(
            "weights",
            [](const RigExecInfluenceClip &c) {
                return Table(c.weights.data(), c.points.size(),
                             c.influences.size());
            },
            "A row a point, a column an influence.");
    py::class_<SkinTable, std::shared_ptr<SkinTable>>(
        m, "SkinTable",
        "jointIndices and jointWeights as UsdSkel stores them. Every edit\n"
        "keeps rows at a sum of 1 and locked influences as they are.")
        .def(py::init([](const Ints &indices, const Floats &weights,
                         int elementSize, int influenceCount,
                         const std::vector<bool> &locked) {
                 SkinTable table;
                 table.influenceCount = influenceCount;
                 table.elementSize = elementSize;
                 table.indices.assign(indices.data(),
                                      indices.data() + indices.size());
                 table.weights.assign(weights.data(),
                                      weights.data() + weights.size());
                 table.locked.assign(locked.begin(), locked.end());
                 std::string error;
                 if (!table.IsValid(&error))
                     throw py::value_error(error);
                 return table;
             }),
             "indices"_a, "weights"_a, "element_size"_a, "influence_count"_a,
             "locked"_a = std::vector<bool>())
        .def_property_readonly(
            "indices",
            [](const SkinTable &t) {
                return Table(t.indices.data(), t.PointCount(),
                             size_t(std::max(t.elementSize, 0)));
            },
            "A copy, a row a point.")
        .def_property_readonly(
            "weights",
            [](const SkinTable &t) {
                return Table(t.weights.data(), t.PointCount(),
                             size_t(std::max(t.elementSize, 0)));
            },
            "A copy, a row a point.")
        .def_property(
            "locked",
            [](const SkinTable &t) {
                return std::vector<bool>(t.locked.begin(), t.locked.end());
            },
            [](SkinTable &t, const std::vector<bool> &locked) {
                Need(locked.empty() ||
                         locked.size() == size_t(t.influenceCount),
                     "locked needs a value for each influence");
                t.Edit()->locked.assign(locked.begin(), locked.end());
            })
        .def_property_readonly("element_size",
                               [](const SkinTable &t) { return t.elementSize; })
        .def_property_readonly(
            "influence_count",
            [](const SkinTable &t) { return t.influenceCount; })
        .def(
            "influence_weights",
            [](const SkinTable &t, int influence) {
                std::vector<float> out(t.PointCount());
                for (size_t p = 0; p < out.size(); ++p)
                    out[p] = t.Weight(p, influence);
                return Array(out);
            },
            "influence"_a, "One influence's weight at every point.")
        .def(
            "set_element_size",
            [](SkinTable &t, int size) {
                Need(t.Edit()->SetElementSize(size),
                     "the locked weights do not fit in that many pairs");
            },
            "size"_a)
        .def(
            "set_weights",
            [](SkinTable &t, int influence, const Ints &points,
               const Floats &weights, bool grow, bool normalize) {
                RigExecSkinReport report;
                ToValues(weights, size_t(points.size()), "weights");
                Need(RigExecSetSkinWeights(
                         t.Edit(), influence, points.data(), weights.data(),
                         size_t(points.size()), grow, normalize, &report),
                     kBadTable);
                return ToDict(report);
            },
            "influence"_a, "points"_a, "weights"_a, "grow"_a = true,
            "normalize"_a = true)
        .def(
            "flood",
            [](SkinTable &t, const RigExecSculptTopology &topology,
               int influence, const RigExecWeightBrush &brush,
               const py::object &amounts) {
                RigExecSkinReport report;
                Floats values;
                if (!amounts.is_none()) {
                    values = amounts.cast<Floats>();
                    ToValues(values, topology.PointCount(), "amounts");
                }
                Need(RigExecFloodWeights(
                         topology, t.Edit(), influence, brush,
                         amounts.is_none() ? nullptr : values.data(), &report),
                     kBadTable);
                return ToDict(report);
            },
            "topology"_a, "influence"_a, "brush"_a, "amounts"_a = py::none(),
            "Applies a brush everywhere, as much as amounts says per point.")
        .def(
            "mirror",
            [](SkinTable &t, const RigExecSculptMirrorMap &map,
               const Floats &rest, const std::string &side,
               const std::vector<int> &mirrorInfluence) {
                RigExecSkinReport report;
                Need(RigExecMirrorWeights(
                         map, ToPoints(rest, map.partner.size(), "rest_points"),
                         Side(side), mirrorInfluence, t.Edit(), &report),
                     kBadTable);
                return ToDict(report);
            },
            "map"_a, "rest_points"_a, "side"_a, "mirror_influence"_a,
            "side is \"negativeToPositive\" or \"positiveToNegative\".")
        .def(
            "prune",
            [](SkinTable &t, float threshold) {
                RigExecSkinReport report;
                Need(RigExecPruneWeights(t.Edit(), threshold, &report),
                     kBadTable);
                return ToDict(report);
            },
            "threshold"_a)
        .def("normalize",
             [](SkinTable &t) {
                 RigExecSkinReport report;
                 Need(RigExecNormalizeWeights(t.Edit(), &report), kBadTable);
                 return ToDict(report);
             })
        .def(
            "limit",
            [](SkinTable &t, int most) {
                RigExecSkinReport report;
                Need(RigExecLimitInfluences(t.Edit(), most, &report),
                     kBadTable);
                return ToDict(report);
            },
            "most"_a)
        .def(
            "hammer",
            [](SkinTable &t, const RigExecSculptTopology &topology,
               const Ints &points) {
                RigExecSkinReport report;
                Need(RigExecHammerWeights(topology, points.data(),
                                          size_t(points.size()), t.Edit(),
                                          &report),
                     kBadTable);
                return ToDict(report);
            },
            "topology"_a, "points"_a,
            "Refills the points from the ones around them.")
        // Of a group of influences.
        .def(
            "remove_influences",
            [](SkinTable &t, const RigExecSculptTopology &topology,
               const py::object &influences) {
                RigExecGroupReport report;
                Need(RigExecRemoveInfluences(topology, t.Edit(),
                                             ToInfluences(influences), &report),
                     kBadTable);
                return ToDict(report);
            },
            "topology"_a, "influences"_a,
            "Gives all their weight to the unlocked others. They stay in the\n"
            "table. This and the four below return the rows that changed, now\n"
            "and before, what became of each influence, and the points that\n"
            "were stuck; see weightOps.h.")
        .def(
            "prune_influences",
            [](SkinTable &t, const py::object &influences, float threshold) {
                RigExecGroupReport report;
                Need(RigExecPruneInfluences(t.Edit(), ToInfluences(influences),
                                            threshold, &report),
                     kBadTable);
                return ToDict(report);
            },
            "influences"_a, "threshold"_a)
        .def(
            "smooth_influences",
            [](SkinTable &t, const RigExecSculptTopology &topology,
               const py::object &influences, float strength, int iterations,
               const py::object &amounts) {
                RigExecGroupReport report;
                Floats values;
                if (!amounts.is_none()) {
                    values = amounts.cast<Floats>();
                    ToValues(values, topology.PointCount(), "amounts");
                }
                Need(RigExecSmoothInfluences(
                         topology, t.Edit(), ToInfluences(influences), strength,
                         iterations,
                         amounts.is_none() ? nullptr : values.data(), &report),
                     kBadTable);
                return ToDict(report);
            },
            "topology"_a, "influences"_a, "strength"_a = 1.0f,
            "iterations"_a = 1, "amounts"_a = py::none())
        .def(
            "mirror_influences",
            [](SkinTable &t, const RigExecSculptMirrorMap &map,
               const Floats &rest, const std::string &side,
               const std::vector<int> &mirrorInfluence,
               const py::object &influences) {
                RigExecGroupReport report;
                Need(RigExecMirrorInfluences(
                         map, ToPoints(rest, map.partner.size(), "rest_points"),
                         Side(side), mirrorInfluence, ToInfluences(influences),
                         t.Edit(), &report),
                     kBadTable);
                return ToDict(report);
            },
            "map"_a, "rest_points"_a, "side"_a, "mirror_influence"_a,
            "influences"_a,
            "side decides only for a pair that is all in the group and for an\n"
            "influence that is its own partner.")
        .def(
            "copy_influences",
            [](const SkinTable &t, const py::object &influences) {
                RigExecInfluenceClip clip;
                Need(RigExecCopyInfluences(t, ToInfluences(influences), &clip),
                     kBadTable);
                return clip;
            },
            "influences"_a)
        .def(
            "paste_influences",
            [](SkinTable &t, const RigExecInfluenceClip &clip,
               const py::object &influences) {
                RigExecGroupReport report;
                Need(RigExecPasteInfluences(clip, t.Edit(),
                                            ToInfluences(influences), &report),
                     kBadTable);
                return ToDict(report);
            },
            "clip"_a, "influences"_a)
        .def(
            "group_weights",
            [](const SkinTable &t, const py::object &influences) {
                std::vector<float> out(t.PointCount());
                Need(RigExecGroupWeights(t, ToInfluences(influences),
                                         out.data()),
                     kBadTable);
                return Array(out);
            },
            "influences"_a, "Their total weight at every point.")
        .def(
            "influences_at",
            [](const SkinTable &t, const Ints &points) {
                return ToList(RigExecInfluencesAt(t, points.data(),
                                                  size_t(points.size())));
            },
            "points"_a,
            "The influences that hold any of the points, heaviest first.")
        .def(
            "influences_beside",
            [](const SkinTable &t, const py::object &influences,
               float threshold) {
                return ToList(RigExecInfluencesBeside(
                    t, ToInfluences(influences), threshold));
            },
            "influences"_a, "threshold"_a = 0.01f,
            "The others that share a point with them, heaviest first.");

    // The same over one weight a point. Each returns a new array.
    const auto copy = [](const Floats &values) {
        return std::vector<float>(values.data(), values.data() + values.size());
    };
    m.def(
        "flood_weights",
        [copy](const RigExecSculptTopology &topology, const Floats &values,
               const RigExecWeightBrush &brush, const py::object &amounts) {
            ToValues(values, topology.PointCount(), "values");
            std::vector<float> out = copy(values);
            Floats each;
            if (!amounts.is_none()) {
                each = amounts.cast<Floats>();
                ToValues(each, topology.PointCount(), "amounts");
            }
            Need(out.empty() || RigExecFloodWeights(
                                    topology, out.data(), brush,
                                    amounts.is_none() ? nullptr : each.data()),
                 "a brush setting is not a finite number");
            return Array(out);
        },
        "topology"_a, "values"_a, "brush"_a, "amounts"_a = py::none());
    m.def(
        "mirror_weights",
        [copy](const RigExecSculptMirrorMap &map, const Floats &rest,
               const std::string &side, const Floats &values) {
            ToValues(values, map.partner.size(), "values");
            std::vector<float> out = copy(values);
            RigExecMirrorWeights(
                map, ToPoints(rest, map.partner.size(), "rest_points"),
                Side(side), out.data());
            return Array(out);
        },
        "map"_a, "rest_points"_a, "side"_a, "values"_a);
    m.def(
        "prune_weights",
        [copy](const Floats &values, float threshold) {
            std::vector<float> out = copy(values);
            Need(RigExecPruneWeights(out.data(), out.size(), threshold),
                 "the threshold is not a finite number");
            return Array(out);
        },
        "values"_a, "threshold"_a);
    m.def(
        "normalize_weights",
        [copy](const Floats &values) {
            std::vector<float> out = copy(values);
            RigExecNormalizeWeights(out.data(), out.size());
            return Array(out);
        },
        "values"_a, "Scaled so that the largest is 1.");
    m.def(
        "hammer_weights",
        [copy](const RigExecSculptTopology &topology, const Ints &points,
               const Floats &values) {
            ToValues(values, topology.PointCount(), "values");
            std::vector<float> out = copy(values);
            RigExecHammerWeights(topology, points.data(), size_t(points.size()),
                                 out.data());
            return Array(out);
        },
        "topology"_a, "points"_a, "values"_a);
}

} // namespace

void
RigExecBindSculpt(py::module_ &parent)
{
    py::module_ m = parent.def_submodule(
        "sculpt", "Brushes that sculpt points and paint weights.");
    BindMesh(m);
    BindBrushes(m);
    BindStrokes(m);
    BindWeights(m);
}
