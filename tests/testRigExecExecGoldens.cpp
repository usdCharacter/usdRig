#include "execRowsGolden.h"
#include "rigExec/api/goldenPose.h"
#include "rigExec/api/rigEvaluator.h"
#include "rigExec/api/usdTicks.h"
#include "rigExec/internal/bakedExecCrossCheckRows.h"
#include "rigExec/internal/bakedProgramImpl.h"
#include "rigExecSchema/schemaNames.h"

#include "pxr/base/plug/registry.h"
#include "pxr/base/tf/fileUtils.h"
#include "pxr/base/tf/getenv.h"
#include "pxr/base/tf/pathUtils.h"
#include "pxr/usd/usd/primRange.h"
#include "pxr/usd/usd/stage.h"
#include "pxr/usd/usdGeom/bboxCache.h"
#include "pxr/usd/usdGeom/tokens.h"
#include "pxr/usd/usdGeom/xformCache.h"
#include "pxr/usd/usdGeom/xformable.h"

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

using namespace rigExec;
PXR_NAMESPACE_USING_DIRECTIVE

namespace {

std::string
ReadFile(const std::string &path)
{
    std::ifstream in(path, std::ios::binary);
    std::ostringstream text;
    text << in.rdbuf();
    return text.str();
}

double
VisitTime(const std::string &line)
{
    const size_t at = line.find("time=");
    if (at == std::string::npos)
        return 0.0;
    const uint64_t bits = std::stoull(line.substr(at + 5, 16), nullptr, 16);
    double value = 0.0;
    std::memcpy(&value, &bits, sizeof value);
    return value;
}

double
RestExtent(const UsdStageRefPtr &stage, const SdfPath &rigPath,
           const rigExecRowsGolden::Bounds &rest)
{
    GfRange3d range;
    if (!rest.empty) {
        range.UnionWith(GfVec3d(rest.lo[0], rest.lo[1], rest.lo[2]));
        range.UnionWith(GfVec3d(rest.hi[0], rest.hi[1], rest.hi[2]));
    }
    const UsdPrim asset = stage->GetPrimAtPath(rigPath.GetParentPath());
    if (!asset)
        return range.IsEmpty() ? 0.0 : range.GetSize().GetLength();
    const UsdTimeCode time = UsdTimeCode::EarliestTime();
    UsdGeomBBoxCache bounds(time,
                            {UsdGeomTokens->default_, UsdGeomTokens->render,
                             UsdGeomTokens->proxy, UsdGeomTokens->guide});
    range.UnionWith(
        bounds.ComputeUntransformedBound(asset).ComputeAlignedRange());
    UsdGeomXformCache xforms(time);
    for (const UsdPrim &prim : UsdPrimRange(asset)) {
        if (!prim.IsA<UsdGeomXformable>())
            continue;
        bool resets = false;
        range.UnionWith(xforms.ComputeRelativeTransform(prim, asset, &resets)
                            .ExtractTranslation());
    }
    return range.IsEmpty() ? 0.0 : range.GetSize().GetLength();
}

std::string
ToleranceReference(const std::string &directory, const std::string &name)
{
    const std::string authority = TfStringCatPaths(
        directory,
        TfStringCatPaths(rigExecRowsGolden::kAuthority, name + ".golden"));
    if (TfIsFile(authority))
        return authority;
    auto sets = TfListDir(directory);
    std::sort(sets.begin(), sets.end());
    for (const auto &sub : sets)
        if (TfIsFile(TfStringCatPaths(sub, name + ".golden")))
            return TfStringCatPaths(sub, name + ".golden");
    return std::string();
}

} // namespace

int
main(int argc, char **argv)
{
    if (argc < 4) {
        std::printf("usage: %s <stage> <golden directory> <name> [frame...]\n",
                    argv[0]);
        return 1;
    }
    PlugRegistry::GetInstance().RegisterPlugins(RIGEXEC_SCHEMA_RESOURCE_DIR);
    const std::string stagePath = argv[1], directory = argv[2], name = argv[3];
    const std::string reference = RigExecExecRowsReference();
    const bool record = TfGetenvBool("RIGEXEC_RECORD_EXEC_ROWS", false);
    if (record && argc < 5) {
        std::printf("FAIL: recording %s needs frames\n", name.c_str());
        return 1;
    }
    std::string golden = TfStringCatPaths(
        directory, TfStringCatPaths(reference, name + ".golden"));
    const bool exact = TfIsFile(golden);
    if (!exact && !record)
        golden = ToleranceReference(directory, name);
    if (golden.empty()) {
        std::printf("FAIL: no golden for %s under %s\n", name.c_str(),
                    directory.c_str());
        return 1;
    }
    const std::string expected = record ? std::string() : ReadFile(golden);
    std::vector<UsdTimeCode> times;
    if (record) {
        for (int i = 4; i < argc; ++i)
            times.emplace_back(std::stod(argv[i]));
    } else {
        std::istringstream lines(expected);
        for (std::string line; std::getline(lines, line);)
            if (line.compare(0, 6, "visit ") == 0)
                times.emplace_back(VisitTime(line));
    }
    const auto stage = UsdStage::Open(stagePath);
    if (!stage) {
        std::printf("FAIL: cannot open %s\n", stagePath.c_str());
        return 1;
    }
    SdfPath rigPath;
    for (const auto &prim : stage->Traverse())
        if (prim.GetTypeName() == SchemaTypeName::RigExecRoot) {
            rigPath = prim.GetPath();
            break;
        }
    RigExecRigEvaluator evaluator(stage, rigPath);
    evaluator.SetSolverGuidesEnabled(true);
    std::vector<std::string> errors;
    if (rigPath.IsEmpty() || !evaluator.Compile(&errors) ||
        !evaluator.GetBakedProgram()) {
        std::printf("FAIL: %s does not compile to a baked program\n",
                    name.c_str());
        return 1;
    }
    std::string error;
    if (!RigExecBakedProgramTesting::EnableExecRowCapture(
            *evaluator.GetBakedProgram(), &error)) {
        std::printf("FAIL: row capture: %s\n", error.c_str());
        return 1;
    }
    const auto rows = RigExecBakedProgramTesting::ExecCrossCheckRows(
        *evaluator.GetBakedProgram());
    const auto &program =
        RigExecBakedProgramAccess::StepGraph(*evaluator.GetBakedProgram());
    std::string body;
    size_t visits = 0;
    rigExecRowsGolden::Carry carry;
    rigExecRowsGolden::Bounds rest;
    for (const UsdTimeCode time : times) {
        if (!evaluator.Evaluate(time).valid) {
            std::printf("FAIL: invalid pose at %g\n", time.GetValue());
            return 1;
        }
        const std::string visit = rows->GoldenVisit(
            visits++, RigExecTicksOf(time), rows->Judged(time));
        if (visits == 1)
            rigExecRowsGolden::AddRestFrames(visit, &rest);
        std::string formatted;
        if (!rigExecRowsGolden::FormatVisit(visit, &carry, &formatted,
                                            &error)) {
            std::printf("FAIL: %s\n", error.c_str());
            return 1;
        }
        body += formatted;
    }
    const std::string actual =
        RigExecExecRowsGoldenHeader(
            TfGetBaseName(stagePath), rigPath, program.useSimd,
            RestExtent(stage, rigPath, rest), !program.windowedOps.empty()) +
        body;
    if (!visits) {
        std::printf("FAIL: %s holds no visit\n", golden.c_str());
        return 1;
    }
    if (record) {
        TfMakeDirs(TfGetPathName(golden), -1, true);
        std::ofstream out(golden, std::ios::binary);
        out << actual;
        out.close();
        if (!out) {
            std::printf("FAIL: cannot write %s\n", golden.c_str());
            return 1;
        }
        std::printf("%s: recorded %zu visit(s) to %s\n", name.c_str(), visits,
                    golden.c_str());
        return 0;
    }
    if (exact) {
        if (!RigExecCompareGolden(expected, actual, &error)) {
            std::printf("FAIL: %s\n%s\n", golden.c_str(), error.c_str());
            return 1;
        }
    } else {
        rigExecRowsGolden::Golden want, got;
        if (!rigExecRowsGolden::Parse(expected, &want, &error) ||
            !rigExecRowsGolden::Parse(actual, &got, &error)) {
            std::printf("FAIL: %s: %s\n", golden.c_str(), error.c_str());
            return 1;
        }
        const auto comparison = rigExecRowsGolden::Compare(
            want, got, rigExecRowsGolden::Mode::Tolerance);
        if (!comparison.Passed()) {
            std::printf("FAIL: tolerance comparison against %s\n",
                        golden.c_str());
            for (size_t i = 0; i < comparison.problems.size() && i < 20; ++i)
                std::printf("  %s\n", comparison.problems[i].c_str());
            return 1;
        }
    }
    std::printf("%s: %zu visit(s), %s comparison against %s\n", name.c_str(),
                visits, exact ? "exact" : "tolerance", golden.c_str());
    return 0;
}
