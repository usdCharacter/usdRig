#include "rigExecMath/strokeRecord.h"

#include <locale>
#include <sstream>

namespace rigExec {

namespace {

constexpr const char *kHeader = "rigExecStroke 1";

/// The settings both ways: \p visit(name, value) for each.
template <class Tip, class Visit>
void
EachTipSetting(Tip &tip, Visit &&visit)
{
    visit("radius", tip.radius);
    visit("strength", tip.strength);
    visit("distance", tip.distance);
    visit("profile", tip.profile);
    visit("hardness", tip.hardness);
    visit("frontFacesOnly", tip.frontFacesOnly);
    visit("pressureToRadius", tip.pressureToRadius);
    visit("pressureToStrength", tip.pressureToStrength);
    visit("tiltToStretch", tip.tiltToStretch);
    visit("spacing", tip.spacing);
    visit("dabsPerSecond", tip.dabsPerSecond);
    visit("invert", tip.invert);
}
template <class Record, class Visit>
void
EachSetting(Record &record, Visit &&visit)
{
    if (record.paintsWeights) {
        auto &brush = record.weightBrush;
        EachTipSetting(brush.tip, visit);
        visit("value", brush.value);
        visit("endValue", brush.endValue);
        visit("accumulate", brush.accumulate);
        visit("iterations", brush.iterations);
        visit("allInfluences", brush.allInfluences);
        visit("influence", record.influence);
    } else {
        auto &brush = record.pointBrush;
        EachTipSetting(brush.tip, visit);
        visit("iterations", brush.iterations);
        visit("preserveVolume", brush.preserveVolume);
        visit("planeOffset", brush.planeOffset);
        visit("axis", brush.axis);
    }
}
template <class Sample, class Visit>
void
EachNumber(Sample &sample, Visit &&visit)
{
    for (auto *v :
         {&sample.position, &sample.normal, &sample.view, &sample.tilt})
        for (size_t k = 0; k < 3; ++k)
            visit((*v)[k]);
    visit(sample.pressure);
    visit(sample.time);
    visit(sample.amount);
}

struct Put {
    std::ostream &out;
    void operator()(float v) const
    {
        out.precision(9);
        out << v;
    }
    void operator()(double v) const
    {
        out.precision(17);
        out << v;
    }
    template <class T> void operator()(T v) const
    {
        out << int(v);
    }
};
struct Take {
    std::istream &in;
    /// Out of range for the enum it is read into.
    bool ok = true;
    void operator()(float &v)
    {
        double wide = 0.0;
        in >> wide;
        v = float(wide);
    }
    void operator()(double &v)
    {
        in >> v;
    }
    void operator()(int &v)
    {
        in >> v;
    }
    void operator()(bool &v)
    {
        v = Within(1) != 0;
    }
    void operator()(RigExecSculptDistance &v)
    {
        v = RigExecSculptDistance(
            Within(int(RigExecSculptDistance::Connected)));
    }
    void operator()(RigExecFalloffProfile &v)
    {
        v = RigExecFalloffProfile(Within(int(RigExecFalloffProfile::Constant)));
    }
    void operator()(RigExecSculptAxis &v)
    {
        v = RigExecSculptAxis(Within(int(RigExecSculptAxis::Z)));
    }
    int Within(int most)
    {
        int v = 0;
        in >> v;
        ok = ok && v >= 0 && v <= most;
        return ok ? v : 0;
    }
};

} // namespace

std::string
RigExecWriteStrokeRecord(const RigExecStrokeRecord &record)
{
    std::ostringstream out;
    out.imbue(std::locale::classic());
    const Put put{out};
    out << kHeader << '\n';
    if (record.paintsWeights)
        out << "weights " << RigExecWeightBrushName(record.weightBrush.kind);
    else
        out << "points "
            << RigExecGetPointBrushInfo(record.pointBrush.kind).name;
    out << '\n';
    EachSetting(record, [&](const char *name, const auto &value) {
        out << name << ' ';
        put(value);
        out << '\n';
    });
    const std::vector<float> &curve = record.paintsWeights
                                          ? record.weightBrush.tip.curve
                                          : record.pointBrush.tip.curve;
    if (!curve.empty()) {
        out << "curve " << curve.size();
        for (float v : curve) {
            out << ' ';
            put(v);
        }
        out << '\n';
    }
    if (record.paintsWeights && !record.influences.empty()) {
        out << "influences " << record.influences.size();
        for (int influence : record.influences)
            out << ' ' << influence;
        out << '\n';
    }
    for (const RigExecSculptSample &sample : record.samples) {
        out << "sample";
        EachNumber(sample, [&](const auto &value) {
            out << ' ';
            put(value);
        });
        out << '\n';
    }
    return out.str();
}

bool
RigExecReadStrokeRecord(const std::string &text, RigExecStrokeRecord *record,
                        std::string *error)
{
    size_t number = 0;
    const auto fail = [&](const std::string &why) {
        if (error)
            *error = "line " + std::to_string(number) + ": " + why;
        return false;
    };
    std::istringstream lines(text);
    std::string line, word;
    RigExecStrokeRecord read;
    const auto next = [&] {
        while (std::getline(lines, line)) {
            ++number;
            if (!line.empty() && line.back() == '\r')
                line.pop_back();
            if (!line.empty())
                return true;
        }
        return false;
    };
    if (!next() || line != kHeader)
        return fail("this is not a stroke of a version that is known");
    if (!next())
        return fail("the brush is missing");
    {
        std::istringstream in(line);
        std::string name;
        in >> word >> name;
        bool found = false;
        read.paintsWeights = word == "weights";
        if (read.paintsWeights) {
            for (int k = 0; !found && k < kRigExecWeightBrushKindCount; ++k) {
                read.weightBrush.kind = RigExecWeightBrushKind(k);
                found = name == RigExecWeightBrushName(read.weightBrush.kind);
            }
        } else if (word == "points") {
            for (int k = 0; !found && k < kRigExecPointBrushKindCount; ++k) {
                read.pointBrush.kind = RigExecPointBrushKind(k);
                found =
                    name == RigExecGetPointBrushInfo(read.pointBrush.kind).name;
            }
        }
        if (!found)
            return fail("there is no brush '" + line + "'");
    }
    while (next()) {
        std::istringstream in(line);
        in.imbue(std::locale::classic());
        in >> word;
        Take take{in};
        bool known = true;
        if (word == "sample") {
            read.samples.emplace_back();
            EachNumber(read.samples.back(), take);
        } else if (word == "curve") {
            size_t count = 0;
            in >> count;
            if (!in || count > 1u << 16)
                return fail("the curve has no size");
            std::vector<float> curve(count);
            for (float &v : curve)
                take(v);
            (read.paintsWeights ? read.weightBrush.tip.curve
                                : read.pointBrush.tip.curve) = std::move(curve);
        } else if (word == "influences" && read.paintsWeights) {
            size_t count = 0;
            in >> count;
            if (!in || count > 1u << 16)
                return fail("the influences have no count");
            read.influences.resize(count);
            for (int &influence : read.influences)
                in >> influence;
        } else {
            known = false;
            EachSetting(read, [&](const char *name, auto &value) {
                if (word == name) {
                    known = true;
                    take(value);
                }
            });
        }
        if (!known)
            return fail("there is no setting '" + word + "'");
        if (!in || !take.ok || in >> word)
            return fail("the value of '" + word + "' cannot be read");
    }
    *record = std::move(read);
    return true;
}

bool
RigExecReplayStroke(const RigExecStrokeRecord &record,
                    RigExecPointStroke *stroke, RigExecSculptSurface *surface,
                    const RigExecPointStrokeInputs &inputs, std::string *error)
{
    if (record.paintsWeights) {
        if (error)
            *error = "the stroke paints weights";
        return false;
    }
    if (!stroke->Begin(surface, record.pointBrush, inputs, error))
        return false;
    stroke->Dab(record.samples.data(), record.samples.size());
    return true;
}

bool
RigExecReplayStroke(const RigExecStrokeRecord &record,
                    RigExecWeightStroke *stroke, RigExecSculptSurface *surface,
                    float *values, const RigExecWeightStrokeInputs &inputs,
                    std::string *error)
{
    if (!record.paintsWeights) {
        if (error)
            *error = "the stroke moves points";
        return false;
    }
    if (!stroke->Begin(surface, values, record.weightBrush, inputs, error))
        return false;
    stroke->Dab(record.samples.data(), record.samples.size());
    return true;
}

bool
RigExecReplayStroke(const RigExecStrokeRecord &record,
                    RigExecWeightStroke *stroke, RigExecSculptSurface *surface,
                    RigExecSkinTable *skin,
                    const RigExecWeightStrokeInputs &inputs, std::string *error)
{
    if (!record.paintsWeights) {
        if (error)
            *error = "the stroke moves points";
        return false;
    }
    const bool began = record.influences.empty()
                           ? stroke->Begin(surface, skin, record.influence,
                                           record.weightBrush, inputs, error)
                           : stroke->Begin(surface, skin, record.influences,
                                           record.weightBrush, inputs, error);
    if (!began)
        return false;
    stroke->Dab(record.samples.data(), record.samples.size());
    return true;
}

} // namespace rigExec
