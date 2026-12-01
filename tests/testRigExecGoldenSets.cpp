#include "execRowsGolden.h"

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <map>
#include <set>
#include <sstream>
#include <string>
#include <vector>

namespace fs = std::filesystem;
namespace G = rigExecRowsGolden;

namespace {

std::string
ReadFile(const fs::path &path)
{
    std::ifstream in(path, std::ios::binary);
    std::ostringstream text;
    text << in.rdbuf();
    return text.str();
}

std::vector<std::string>
Sets(const fs::path &directory)
{
    std::vector<std::string> sets;
    std::error_code ec;
    for (const auto &entry : fs::directory_iterator(directory, ec))
        if (entry.is_directory())
            sets.push_back(entry.path().filename().string());
    std::sort(sets.begin(), sets.end());
    return sets;
}

std::set<std::string>
Rigs(const fs::path &set)
{
    std::set<std::string> rigs;
    std::error_code ec;
    for (const auto &entry : fs::directory_iterator(set, ec))
        if (entry.is_regular_file() && entry.path().extension() == ".golden")
            rigs.insert(entry.path().stem().string());
    return rigs;
}

bool
Load(const fs::path &path, G::Golden *golden, std::string *error)
{
    if (!G::Parse(ReadFile(path), golden, error)) {
        *error = path.string() + ": " + *error;
        return false;
    }
    return true;
}

int
Agree(const fs::path &directory)
{
    const fs::path authority = directory / G::kAuthority;
    if (!fs::is_directory(authority)) {
        std::printf("FAIL: no %s set under %s\n", G::kAuthority,
                    directory.string().c_str());
        return 1;
    }
    const auto rigs = Rigs(authority);
    size_t failures = 0, files = 0;
    std::string error;
    for (const std::string &set : Sets(directory)) {
        const fs::path setPath = directory / set;
        const auto have = Rigs(setPath);
        for (const auto &rig : rigs)
            if (!have.count(rig)) {
                std::printf("FAIL: %s has no %s\n", set.c_str(), rig.c_str());
                ++failures;
            }
        for (const auto &rig : have)
            if (!rigs.count(rig)) {
                std::printf("FAIL: %s has %s, which %s does not\n", set.c_str(),
                            rig.c_str(), G::kAuthority);
                ++failures;
            }
        std::map<std::string, G::DomainStats> worst;
        for (const auto &rig : rigs) {
            if (!have.count(rig))
                continue;
            G::Golden want, got;
            if (!Load(authority / (rig + ".golden"), &want, &error) ||
                !Load(setPath / (rig + ".golden"), &got, &error)) {
                std::printf("FAIL: %s\n", error.c_str());
                ++failures;
                continue;
            }
            ++files;
            if (got.reference != set) {
                std::printf("FAIL: %s/%s records reference %s\n", set.c_str(),
                            rig.c_str(), got.reference.c_str());
                ++failures;
            }
            const auto comparison = G::Compare(want, got, G::Mode::Tolerance);
            for (const auto &problem : comparison.problems) {
                std::printf("FAIL: %s/%s: %s\n", set.c_str(), rig.c_str(),
                            problem.c_str());
                ++failures;
            }
            for (const auto &[domain, stats] : comparison.domains)
                if (stats.maxRel >= worst[domain].maxRel)
                    worst[domain] = stats;
        }
        for (const auto &[domain, stats] : worst)
            std::printf("%s %s: max abs %.3g, max rel %.3g\n", set.c_str(),
                        domain.c_str(), stats.maxAbs, stats.maxRel);
    }
    std::printf("%zu file(s) compared against %s, %zu failure(s)\n", files,
                G::kAuthority, failures);
    return failures ? 1 : 0;
}

int
Report(const fs::path &before, const fs::path &after)
{
    std::set<std::string> sets;
    for (const auto &set : Sets(before))
        sets.insert(set);
    for (const auto &set : Sets(after))
        sets.insert(set);
    size_t flips = 0, review = 0;
    std::string error;
    for (const std::string &set : sets) {
        std::set<std::string> rigs = Rigs(before / set);
        for (const auto &rig : Rigs(after / set))
            rigs.insert(rig);
        for (const std::string &rig : rigs) {
            const fs::path a = before / set / (rig + ".golden"),
                           b = after / set / (rig + ".golden");
            if (!fs::is_regular_file(a) || !fs::is_regular_file(b)) {
                std::printf("%s/%s: %s\n", set.c_str(), rig.c_str(),
                            fs::is_regular_file(a) ? "removed" : "added");
                continue;
            }
            if (ReadFile(a) == ReadFile(b))
                continue;
            G::Golden want, got;
            if (!Load(a, &want, &error) || !Load(b, &got, &error)) {
                std::printf("%s/%s: unreadable: %s\n", set.c_str(), rig.c_str(),
                            error.c_str());
                ++flips;
                continue;
            }
            const auto comparison = G::Compare(want, got, G::Mode::Report);
            std::printf("%s/%s: %zu row(s), %zu changed digest(s)\n",
                        set.c_str(), rig.c_str(), comparison.rows,
                        comparison.changedDigests);
            for (const auto &[domain, stats] : comparison.domains) {
                std::printf("  %s: %zu row(s), max abs %.3g, max rel %.3g, "
                            "%zu value(s) above review, %zu above "
                            "tolerance, %zu branch flip(s)%s%s\n",
                            domain.c_str(), stats.rows, stats.maxAbs,
                            stats.maxRel, stats.aboveReview,
                            stats.aboveTolerance, stats.flips,
                            stats.worstRow.empty() ? "" : "; worst ",
                            stats.worstRow.c_str());
                review += stats.aboveReview;
                flips += stats.flips;
            }
            for (const auto &problem : comparison.problems)
                std::printf("  flip: %s\n", problem.c_str());
        }
    }
    std::printf("%zu value(s) above the review threshold, %zu branch "
                "flip(s)\n",
                review, flips);
    return 0;
}

const char *const kHeader = "rigexec-golden 3\n"
                            "fixture \"rig.usda\" rig \"/A/Rig\"\n"
                            "protocol exec-rows reference=%s simd=0\n"
                            "tolerance extent=%s history=%s\n";

std::string
Header(const char *reference, const char *extent, const char *history)
{
    char text[512];
    std::snprintf(text, sizeof text, kHeader, reference, extent, history);
    return text;
}

std::string
Bits(double value)
{
    uint64_t bits;
    std::memcpy(&bits, &value, sizeof bits);
    char text[17];
    std::snprintf(text, sizeof text, "%016llx",
                  static_cast<unsigned long long>(bits));
    return text;
}

std::string
FloatBits(float value)
{
    uint32_t bits;
    std::memcpy(&bits, &value, sizeof bits);
    char text[9];
    std::snprintf(text, sizeof text, "%08x", bits);
    return text;
}

std::string
FrameValue(double x)
{
    std::string text = "pointFrame frame 00000001";
    for (int i = 0; i < 12; ++i)
        text += " " + Bits(i == 0 ? x : double(i));
    return text;
}

std::string
MatrixValue(double unit, double translation)
{
    std::string text = "matrix4d";
    for (int i = 0; i < 16; ++i)
        text += " " + Bits(i == 0 ? unit : i == 12 ? translation : 0.0);
    return text;
}

std::string
WeightValue(float weight, int index)
{
    return "weightPacket \"sparse\" \"strict\" 00000000 1 float[2] " +
           FloatBits(weight) + " 3f800000 int[2] " + std::to_string(index) +
           " 7";
}

std::string
Row(const std::string &key, const std::string &value)
{
    std::string annotated;
    std::string error;
    G::Carry carry;
    G::FormatVisit("v \"" + key + "\" in=0123456789abcdef " + value + "\n",
                   &carry, &annotated, &error);
    return annotated;
}

std::string
Golden(const std::string &extent, const std::string &history,
       const std::string &rows, const char *reference = "a")
{
    return Header(reference, extent.c_str(), history.c_str()) +
           "visit \"frame\" 0 time=0000000000000000\n" + rows;
}

std::string
LargeVisit(int ordinal, double moved)
{
    std::string text = "visit \"frame\" " + std::to_string(ordinal) +
                       " time=0000000000000000\n";
    for (int i = 0; i < 300; ++i)
        text += "v \"ComposeSubtree /P" + std::to_string(i) +
                "\" in=0123456789abcdef " +
                FrameValue(i == 7 ? moved : double(i)) + "\n";
    for (int i = 0; i < 300; ++i)
        text += "v \"RestCompose /P" + std::to_string(i) +
                "\" in=0123456789abcdef " + FrameValue(double(i)) + "\n";
    return text;
}

std::string
LargeGolden(double first, double second)
{
    G::Carry carry;
    std::string a, b, error;
    G::FormatVisit(LargeVisit(0, first), &carry, &a, &error);
    G::FormatVisit(LargeVisit(1, second), &carry, &b, &error);
    return Header("a", "1", "0") + a + b;
}

size_t
Count(const std::string &text, const std::string &needle)
{
    size_t count = 0;
    for (size_t at = text.find(needle); at != std::string::npos;
         at = text.find(needle, at + 1))
        ++count;
    return count;
}

bool
Passes(const std::string &expected, const std::string &actual)
{
    G::Golden a, b;
    std::string error;
    if (!G::Parse(expected, &a, &error) || !G::Parse(actual, &b, &error)) {
        std::printf("  parse: %s\n", error.c_str());
        return false;
    }
    return G::Compare(a, b, G::Mode::Tolerance).Passed();
}

int
SelfTest()
{
    int failures = 0;
    const auto check = [&](const char *name, bool ok) {
        std::printf("%s: %s\n", name, ok ? "pass" : "FAIL");
        failures += ok ? 0 : 1;
    };
    std::string kinds, error;
    check("kinds of a point frame",
          G::ValueKinds(FrameValue(1.0), &kinds, &error) && kinds == "X1L12");
    check("kinds of a matrix",
          G::ValueKinds(MatrixValue(1.0, 2.0), &kinds, &error) &&
              kinds == "U12L3U1");
    check("kinds of a weight packet",
          G::ValueKinds(WeightValue(0.5f, 3), &kinds, &error) &&
              kinds == "W1X1W2X2");
    check("kinds of a frame array",
          G::ValueKinds("pointFrameArray frame[1] " +
                            FrameValue(1.0).substr(11) + " rest[1] vec3d[1] " +
                            Bits(1) + " " + Bits(2) + " " + Bits(3),
                        &kinds, &error) &&
              kinds == "X1L15");
    check("kinds of a nested string",
          G::ValueKinds("string \"present=1;abandoned=0;published=" +
                            FrameValue(2.0) + "\"",
                        &kinds, &error) &&
              kinds == "X3L12");
    check("unknown type refused",
          !G::ValueKinds("mystery 00000000", &kinds, &error));
    std::string decoded;
    check("kinds round trip", G::DecodeKinds("X1L12U3", &decoded) &&
                                  G::EncodeKinds(decoded) == "X1L12U3");
    check("malformed kinds refused", !G::DecodeKinds("Q2", &decoded));

    const std::string frame = Row("ComposeSubtree /A", FrameValue(10.0));
    check("identical",
          Passes(Golden("1", "0", frame), Golden("1", "0", frame)));
    check("reference name ignored",
          Passes(Golden("1", "0", frame), Golden("1", "0", frame, "b")));
    const double small = 10.0 + 2e-6, large = 10.0 + 2e-5;
    check(
        "length within tolerance",
        Passes(Golden("1", "0", frame),
               Golden("1", "0", Row("ComposeSubtree /A", FrameValue(small)))));
    check(
        "length beyond tolerance",
        !Passes(Golden("1", "0", frame),
                Golden("1", "0", Row("ComposeSubtree /A", FrameValue(large)))));
    check("extent scales lengths",
          Passes(
              Golden("100", "0", frame),
              Golden("100", "0", Row("ComposeSubtree /A", FrameValue(large)))));
    check(
        "history loosens",
        Passes(Golden("1", "1", frame),
               Golden("1", "1", Row("ComposeSubtree /A", FrameValue(10.001)))));
    check(
        "history still bounds",
        !Passes(Golden("1", "1", frame),
                Golden("1", "1", Row("ComposeSubtree /A", FrameValue(10.1)))));
    const std::string matrix = Row("ProviderMatrix /M", MatrixValue(1.0, 50.0));
    check("unit within tolerance",
          Passes(
              Golden("1", "0", matrix),
              Golden("1", "0",
                     Row("ProviderMatrix /M", MatrixValue(1.0 + 4e-6, 50.0)))));
    check("unit beyond tolerance",
          !Passes(
              Golden("1000", "0", matrix),
              Golden("1000", "0",
                     Row("ProviderMatrix /M", MatrixValue(1.0 + 4e-5, 50.0)))));
    const std::string weight = Row("WeightPacket /W", WeightValue(0.5f, 3));
    check("weight within tolerance",
          Passes(Golden("1", "0", weight),
                 Golden("1", "0",
                        Row("WeightPacket /W", WeightValue(0.5f + 5e-7f, 3)))));
    check(
        "weight beyond tolerance",
        !Passes(Golden("1", "0", weight),
                Golden("1", "0",
                       Row("WeightPacket /W", WeightValue(0.5f + 4e-6f, 3)))));
    check("index flip",
          !Passes(
              Golden("1", "0", weight),
              Golden("1", "0", Row("WeightPacket /W", WeightValue(0.5f, 4)))));
    std::string invalid = FrameValue(10.0);
    invalid.replace(invalid.find("00000001"), 8, "00000000");
    check("validity flip",
          !Passes(Golden("1", "0", frame),
                  Golden("1", "0", Row("ComposeSubtree /A", invalid))));
    check(
        "renamed row",
        !Passes(Golden("1", "0", frame),
                Golden("1", "0", Row("ComposeSubtree /B", FrameValue(10.0)))));
    check("added row",
          !Passes(Golden("1", "0", frame), Golden("1", "0", frame + frame)));
    check("missing row",
          !Passes(Golden("1", "0", frame + frame), Golden("1", "0", frame)));
    const double nan = std::nan("");
    check("NaN matches NaN",
          Passes(Golden("1", "0", Row("ComposeSubtree /A", FrameValue(nan))),
                 Golden("1", "0", Row("ComposeSubtree /A", FrameValue(nan)))));
    check("NaN is not a number",
          !Passes(Golden("1", "0", frame),
                  Golden("1", "0", Row("ComposeSubtree /A", FrameValue(nan)))));
    const std::string group = "g \"LadderCompose\" 3 0123456789abcdef\n";
    check("group digest ignored",
          Passes(Golden("1", "0", frame + group),
                 Golden("1", "0",
                        frame + "g \"LadderCompose\" 3 fedcba9876543210\n")));
    check("group count enforced",
          !Passes(Golden("1", "0", frame + group),
                  Golden("1", "0",
                         frame + "g \"LadderCompose\" 4 0123456789abcdef\n")));
    const std::string big = LargeGolden(7.0, 7.5);
    check("large visit publishes changed rows", Count(big, "\np ") == 301);
    std::string rest;
    for (int i = 0; i < 300; ++i)
        rest += "v \"RestCompose /P" + std::to_string(i) +
                "\" in=0123456789abcdef " + FrameValue(double(i)) + "\n";
    check("large visit keeps exact digests",
          Count(big, "g \"RestCompose\" 300 " + G::Hex16(G::Digest(rest))) ==
              2);
    check("large visit identical", Passes(big, LargeGolden(7.0, 7.5)));
    check("large visit within tolerance",
          Passes(big, LargeGolden(7.0, 7.5 + 2e-6)));
    check("large visit beyond tolerance",
          !Passes(big, LargeGolden(7.0, 7.5 + 1e-4)));
    check("carried rows compare",
          !Passes(LargeGolden(7.0, 7.0), LargeGolden(7.001, 7.001)));
    check("version refused",
          !Passes("rigexec-golden 2\n" + Golden("1", "0", frame).substr(17),
                  Golden("1", "0", frame)));
    return failures ? 1 : 0;
}

} // namespace

int
main(int argc, char **argv)
{
    const std::string mode = argc > 1 ? argv[1] : "";
    if (mode == "--self-test" && argc == 2)
        return SelfTest();
    if (mode == "--agree" && argc == 3)
        return Agree(argv[2]);
    if (mode == "--report" && argc == 4)
        return Report(argv[2], argv[3]);
    std::printf("usage: %s --self-test | --agree <execRows directory> | "
                "--report <before> <after>\n",
                argv[0]);
    return 2;
}
