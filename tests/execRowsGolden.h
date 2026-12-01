#ifndef RIGEXEC_TESTS_EXEC_ROWS_GOLDEN_H
#define RIGEXEC_TESTS_EXEC_ROWS_GOLDEN_H

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <string>
#include <utility>
#include <vector>

namespace rigExecRowsGolden {

constexpr int kVersion = 3;
constexpr const char *kAuthority = "linux-x86_64-gcc13";

constexpr char kLength = 'L';
constexpr char kUnit = 'U';
constexpr char kWeight = 'W';
constexpr char kScalar = 'S';
constexpr char kExact = 'X';

constexpr double kLengthTol = 1.0 / 131072.0;
constexpr double kUnitTol = 1.0 / 131072.0;
constexpr double kWeightTol = 1.0 / 1048576.0;
constexpr double kScalarTol = 1.0 / 131072.0;
constexpr double kHistoryTol = 1.0 / 256.0;
constexpr double kReviewTol = 1.0 / 16384.0;

inline bool
IsHexWord(const std::string &token)
{
    if (token.size() != 8 && token.size() != 16)
        return false;
    for (char ch : token)
        if (!((ch >= '0' && ch <= '9') || (ch >= 'a' && ch <= 'f')))
            return false;
    return true;
}

inline bool
IsDecimal(const std::string &token)
{
    size_t i = token.size() > 1 && token[0] == '-' ? 1 : 0;
    if (i == token.size())
        return false;
    for (; i < token.size(); ++i)
        if (token[i] < '0' || token[i] > '9')
            return false;
    return true;
}

inline bool
IsNumeric(const std::string &token)
{
    return IsHexWord(token) || IsDecimal(token);
}

inline std::vector<std::string>
SplitValue(const std::string &text)
{
    std::vector<std::string> tokens;
    std::string current;
    for (char ch : text) {
        if (ch == ' ' || ch == '"' || ch == ';' || ch == '=' || ch == '\n' ||
            ch == '\r' || ch == '\t') {
            if (!current.empty())
                tokens.push_back(std::move(current));
            current.clear();
        } else {
            current += ch;
        }
    }
    if (!current.empty())
        tokens.push_back(std::move(current));
    return tokens;
}

constexpr const char *kTypeNames[] = {
    "empty",        "pointFrame", "pointFrameArray",
    "weightPacket", "falloffLut", "bool",
    "int",          "uint",       "int64",
    "uint64",       "float",      "double",
    "vec2f",        "vec2d",      "vec3f",
    "vec3d",        "vec4f",      "vec4d",
    "matrix4d",     "token",      "string",
    "path",         "asset",      "range3f",
    "range3d",      "quatf",      "quatd"};

class KindWalker {
public:
    explicit KindWalker(std::vector<std::string> tokens)
        : _tokens(std::move(tokens))
    {
    }

    bool Run(std::string *kinds, std::string *error)
    {
        if (_tokens.empty() || !IsType(_tokens[0]))
            return Fail(error, "value does not start with a known type");
        if (!Value() || _at != _tokens.size())
            return Fail(error, _error.empty() ? "trailing tokens" : _error);
        *kinds = std::move(_kinds);
        return true;
    }

private:
    static void SplitType(const std::string &token, std::string *name,
                          long *count)
    {
        const size_t open = token.find('[');
        *count = -1;
        *name = token.substr(0, open);
        if (open == std::string::npos || token.back() != ']')
            return;
        const std::string digits =
            token.substr(open + 1, token.size() - open - 2);
        if (IsDecimal(digits))
            *count = std::strtol(digits.c_str(), nullptr, 10);
    }

    static bool IsType(const std::string &token)
    {
        std::string name;
        long count;
        SplitType(token, &name, &count);
        for (const char *candidate : kTypeNames)
            if (name == candidate)
                return true;
        return false;
    }

    bool Fail(std::string *error, const std::string &message)
    {
        if (error)
            *error = message;
        return false;
    }

    bool Number(char kind)
    {
        if (_at >= _tokens.size() || !IsNumeric(_tokens[_at])) {
            _error = "expected a number at token " + std::to_string(_at);
            return false;
        }
        ++_at;
        _kinds += kind;
        return true;
    }

    bool Numbers(char kind, long count)
    {
        for (long i = 0; i < count; ++i)
            if (!Number(kind))
                return false;
        return true;
    }

    bool Word(const char *expected)
    {
        if (_at >= _tokens.size() || _tokens[_at] != expected) {
            _error = std::string("expected ") + expected + " at token " +
                     std::to_string(_at);
            return false;
        }
        ++_at;
        return true;
    }

    bool Array(const char *expected, long *count)
    {
        std::string name;
        if (_at < _tokens.size())
            SplitType(_tokens[_at], &name, count);
        if (_at >= _tokens.size() || name != expected || *count < 0) {
            _error = std::string("expected ") + expected + "[n] at token " +
                     std::to_string(_at);
            return false;
        }
        ++_at;
        return true;
    }

    bool Frame()
    {
        return Word("frame") && Number(kExact) && Numbers(kLength, 12);
    }

    bool Matrix()
    {
        return Numbers(kUnit, 12) && Numbers(kLength, 3) && Number(kUnit);
    }

    bool Text()
    {
        while (_at < _tokens.size()) {
            if (IsType(_tokens[_at])) {
                if (!Value())
                    return false;
            } else if (IsNumeric(_tokens[_at])) {
                ++_at;
                _kinds += kExact;
            } else {
                ++_at;
            }
        }
        return true;
    }

    bool Elements(const std::string &name, long count)
    {
        for (long i = 0; i < count; ++i) {
            bool ok = true;
            if (name == "float" || name == "double")
                ok = Number(kScalar);
            else if (name == "int" || name == "uint" || name == "int64" ||
                     name == "uint64" || name == "bool")
                ok = Number(kExact);
            else if (name == "vec2f" || name == "vec2d")
                ok = Numbers(kLength, 2);
            else if (name == "vec3f" || name == "vec3d")
                ok = Numbers(kLength, 3);
            else if (name == "vec4f" || name == "vec4d")
                ok = Numbers(kLength, 4);
            else if (name == "matrix4d")
                ok = Matrix();
            else if (name == "frame")
                ok = Frame();
            else {
                _error = "no element grammar for " + name;
                return false;
            }
            if (!ok)
                return false;
        }
        return true;
    }

    bool Value()
    {
        std::string name;
        long count;
        SplitType(_tokens[_at], &name, &count);
        ++_at;
        if (count >= 0 && (name == "token" || name == "string" ||
                           name == "path" || name == "asset"))
            return Text();
        if (count >= 0)
            return Elements(name, count);
        if (name == "empty")
            return true;
        if (name == "pointFrame")
            return Frame();
        if (name == "pointFrameArray") {
            long frames = 0, rests = 0;
            if (!Array("frame", &frames))
                return false;
            for (long i = 0; i < frames; ++i)
                if (!Frame())
                    return false;
            if (!Array("rest", &rests))
                return false;
            for (long i = 0; i < rests; ++i) {
                long points = 0;
                if (!Array("vec3d", &points) || !Numbers(kLength, 3 * points))
                    return false;
            }
            return true;
        }
        if (name == "weightPacket") {
            long values = 0, indices = 0;
            if (_at + 1 >= _tokens.size()) {
                _error = "weightPacket without representation";
                return false;
            }
            _at += 2;
            return Number(kWeight) && Number(kExact) &&
                   Array("float", &values) && Numbers(kWeight, values) &&
                   Array("int", &indices) && Numbers(kExact, indices);
        }
        if (name == "falloffLut") {
            long samples = 0;
            return Array("float", &samples) && Numbers(kWeight, samples);
        }
        if (name == "bool" || name == "int" || name == "uint" ||
            name == "int64" || name == "uint64")
            return Number(kExact);
        if (name == "float" || name == "double")
            return Number(kScalar);
        if (name == "vec2f" || name == "vec2d")
            return Numbers(kLength, 2);
        if (name == "vec3f" || name == "vec3d")
            return Numbers(kLength, 3);
        if (name == "vec4f" || name == "vec4d")
            return Numbers(kLength, 4);
        if (name == "range3f" || name == "range3d")
            return Numbers(kLength, 6);
        if (name == "quatf" || name == "quatd")
            return Numbers(kUnit, 4);
        if (name == "matrix4d")
            return Matrix();
        if (name == "token" || name == "string" || name == "path" ||
            name == "asset")
            return Text();
        _error = "no grammar for " + name;
        return false;
    }

    std::vector<std::string> _tokens;
    size_t _at = 0;
    std::string _kinds, _error;
};

inline std::string
EncodeKinds(const std::string &kinds)
{
    std::string out;
    for (size_t i = 0; i < kinds.size();) {
        size_t end = i;
        while (end < kinds.size() && kinds[end] == kinds[i])
            ++end;
        out += kinds[i];
        out += std::to_string(end - i);
        i = end;
    }
    return out.empty() ? std::string("-") : out;
}

inline bool
DecodeKinds(const std::string &encoded, std::string *kinds)
{
    kinds->clear();
    if (encoded == "-")
        return true;
    for (size_t i = 0; i < encoded.size();) {
        const char kind = encoded[i++];
        if (kind != kLength && kind != kUnit && kind != kWeight &&
            kind != kScalar && kind != kExact)
            return false;
        size_t end = i;
        while (end < encoded.size() && encoded[end] >= '0' &&
               encoded[end] <= '9')
            ++end;
        if (end == i)
            return false;
        kinds->append(
            std::strtoul(encoded.substr(i, end - i).c_str(), nullptr, 10),
            kind);
        i = end;
    }
    return true;
}

inline bool
ValueKinds(const std::string &value, std::string *encoded, std::string *error)
{
    const auto tokens = SplitValue(value);
    std::string kinds;
    if (!KindWalker(tokens).Run(&kinds, error))
        return false;
    size_t numbers = 0;
    for (const auto &token : tokens)
        numbers += IsNumeric(token) ? 1 : 0;
    if (numbers != kinds.size()) {
        if (error)
            *error = "the grammar tagged " + std::to_string(kinds.size()) +
                     " of " + std::to_string(numbers) + " numbers";
        return false;
    }
    *encoded = EncodeKinds(kinds);
    return true;
}

inline bool
ParseQuoted(const std::string &line, size_t *at, std::string *out)
{
    if (*at >= line.size() || line[*at] != '"')
        return false;
    size_t i = *at + 1;
    for (; i < line.size() && line[i] != '"'; ++i)
        if (line[i] == '\\')
            ++i;
    if (i >= line.size())
        return false;
    *out = line.substr(*at + 1, i - *at - 1);
    *at = i + 1;
    return true;
}

inline uint64_t
Digest(const std::string &bytes)
{
    uint64_t hash = UINT64_C(14695981039346656037);
    for (unsigned char byte : bytes) {
        hash ^= byte;
        hash *= UINT64_C(1099511628211);
    }
    return hash;
}

inline std::string
Hex16(uint64_t value)
{
    char text[17];
    std::snprintf(text, sizeof text, "%016llx",
                  static_cast<unsigned long long>(value));
    return text;
}

inline bool
IsPublishedKind(const std::string &kind)
{
    return kind == "ComposeSubtree" || kind == "ProviderMatrix" ||
           kind == "Solve";
}

inline std::string
Narrow(const std::string &value)
{
    std::string out;
    const auto boundary = [&](size_t i) {
        return i >= value.size() || value[i] == ' ' || value[i] == '"' ||
               value[i] == ';' || value[i] == '=';
    };
    for (size_t i = 0; i < value.size();) {
        if ((i == 0 || boundary(i - 1)) && i + 16 <= value.size() &&
            boundary(i + 16) && IsHexWord(value.substr(i, 16))) {
            const uint64_t bits =
                std::strtoull(value.substr(i, 16).c_str(), nullptr, 16);
            double wide;
            std::memcpy(&wide, &bits, sizeof wide);
            const float narrow = static_cast<float>(wide);
            uint32_t narrowBits;
            std::memcpy(&narrowBits, &narrow, sizeof narrowBits);
            char text[9];
            std::snprintf(text, sizeof text, "%08x", narrowBits);
            out += text;
            i += 16;
        } else {
            out += value[i++];
        }
    }
    return out;
}

struct Bounds {
    double lo[3] = {0, 0, 0}, hi[3] = {0, 0, 0};
    bool empty = true;
    void Add(const double point[3])
    {
        for (int i = 0; i < 3; ++i) {
            lo[i] = empty ? point[i] : std::min(lo[i], point[i]);
            hi[i] = empty ? point[i] : std::max(hi[i], point[i]);
        }
        empty = false;
    }
};

inline double Decode(const std::string &token);

inline void
AddRestFrames(const std::string &visit, Bounds *bounds)
{
    for (size_t begin = 0; begin < visit.size();) {
        size_t end = visit.find('\n', begin);
        if (end == std::string::npos)
            end = visit.size();
        const std::string line = visit.substr(begin, end - begin);
        begin = end + 1;
        size_t at = 2;
        std::string key;
        if (line.compare(0, 2, "v ") != 0 || !ParseQuoted(line, &at, &key) ||
            key.compare(0, 12, "RestCompose ") != 0)
            continue;
        const auto tokens = SplitValue(line.substr(at));
        auto frame = std::find(tokens.begin(), tokens.end(), "frame");
        if (frame == tokens.end() || tokens.end() - frame < 14)
            continue;
        for (int point = 0; point < 4; ++point) {
            double xyz[3];
            bool ok = true;
            for (int i = 0; i < 3; ++i) {
                const std::string &token = *(frame + 2 + point * 3 + i);
                ok = ok && token.size() == 16 && IsHexWord(token);
                xyz[i] = ok ? Decode(token) : 0.0;
            }
            if (ok && std::isfinite(xyz[0]) && std::isfinite(xyz[1]) &&
                std::isfinite(xyz[2]))
                bounds->Add(xyz);
        }
    }
}

constexpr size_t kRowsPerVisit = 512;

struct Carry {
    std::map<std::string, std::pair<std::string, std::vector<std::string>>>
        blocks;
};

inline bool
FormatVisit(const std::string &visit, Carry *carry, std::string *out,
            std::string *error)
{
    out->clear();
    std::vector<std::string> lines;
    for (size_t begin = 0; begin < visit.size();) {
        size_t end = visit.find('\n', begin);
        if (end == std::string::npos)
            end = visit.size();
        lines.push_back(visit.substr(begin, end - begin));
        begin = end + 1;
    }
    struct Parsed {
        std::string line, key, prefix, value;
    };
    std::vector<Parsed> rows;
    for (const std::string &line : lines) {
        if (line.compare(0, 2, "v ") != 0) {
            if (!rows.empty()) {
                if (error)
                    *error = "line after the rows: " + line;
                return false;
            }
            *out += line + "\n";
            continue;
        }
        size_t at = 2;
        Parsed row{line, {}, {}, {}};
        if (!ParseQuoted(line, &at, &row.key) ||
            line.compare(at, 4, " in=") != 0 || at + 21 > line.size() ||
            line[at + 20] != ' ') {
            if (error)
                *error = "malformed row: " + line;
            return false;
        }
        row.prefix = line.substr(0, at + 21);
        row.value = line.substr(at + 21);
        rows.push_back(std::move(row));
    }
    const auto kindsOf = [&](const std::string &key, const std::string &value,
                             std::string *kinds) {
        if (ValueKinds(value, kinds, error))
            return true;
        if (error)
            *error = key + ": " + *error;
        return false;
    };
    if (rows.size() <= kRowsPerVisit) {
        for (const Parsed &row : rows) {
            std::string kinds;
            if (!kindsOf(row.key, row.value, &kinds))
                return false;
            *out += row.prefix + "k=" + kinds + " " + row.value + "\n";
        }
        carry->blocks.clear();
        return true;
    }
    std::vector<std::string> order;
    std::map<std::string, std::vector<const Parsed *>> byKind;
    for (const Parsed &row : rows) {
        const std::string kind = row.key.substr(0, row.key.find(' '));
        if (!byKind.count(kind))
            order.push_back(kind);
        byKind[kind].push_back(&row);
    }
    Carry next;
    for (const std::string &kind : order) {
        const auto &group = byKind[kind];
        std::string text, keys;
        for (const Parsed *row : group) {
            text += row->line + "\n";
            keys += row->key + "\n";
        }
        *out += "g \"" + kind + "\" " + std::to_string(group.size()) + " " +
                Hex16(Digest(text)) + "\n";
        if (!IsPublishedKind(kind))
            continue;
        const std::string keysDigest = Hex16(Digest(keys));
        *out += "n \"" + kind + "\" " + keysDigest + "\n";
        const auto previous = carry->blocks.find(kind);
        const bool carried = previous != carry->blocks.end() &&
                             previous->second.first == keysDigest;
        auto &entries = next.blocks[kind];
        entries.first = keysDigest;
        for (size_t i = 0; i < group.size(); ++i) {
            const std::string narrow = Narrow(group[i]->value);
            std::string kinds;
            if (!kindsOf(group[i]->key, narrow, &kinds))
                return false;
            std::string entry = "k=" + kinds + " " + narrow;
            if (!carried || previous->second.second[i] != entry)
                *out += "p \"" + kind + "\" " + std::to_string(i) + " " +
                        entry + "\n";
            entries.second.push_back(std::move(entry));
        }
    }
    *carry = std::move(next);
    return true;
}

struct Row {
    std::string key, digest, kinds, value;
};

struct Group {
    std::string kind, count, digest;
};

struct Block {
    std::string kind, keys;
    std::vector<Row> rows;
};

struct Visit {
    std::string line;
    std::vector<Row> rows;
    std::vector<Group> groups;
    std::vector<Block> blocks;
};

struct Golden {
    std::string fixture, reference, simd;
    double extent = 0.0;
    bool history = false;
    std::vector<Visit> visits;
};

inline std::string
TokenAfter(const std::string &line, const std::string &name)
{
    const size_t at = line.find(" " + name + "=");
    if (at == std::string::npos)
        return std::string();
    const size_t begin = at + name.size() + 2;
    return line.substr(begin, line.find(' ', begin) - begin);
}

inline bool
Parse(const std::string &text, Golden *golden, std::string *error)
{
    *golden = Golden();
    std::vector<std::string> lines;
    for (size_t begin = 0; begin < text.size();) {
        size_t end = text.find('\n', begin);
        if (end == std::string::npos)
            end = text.size();
        lines.push_back(text.substr(begin, end - begin));
        begin = end + 1;
    }
    const auto fail = [&](const std::string &message) {
        if (error)
            *error = message;
        return false;
    };
    if (lines.size() < 4 ||
        lines[0] != "rigexec-golden " + std::to_string(kVersion))
        return fail("not a rigexec-golden " + std::to_string(kVersion) +
                    " file");
    if (lines[1].compare(0, 8, "fixture ") != 0)
        return fail("missing fixture line");
    golden->fixture = lines[1];
    if (lines[2].compare(0, 19, "protocol exec-rows ") != 0)
        return fail("missing protocol line");
    golden->reference = TokenAfter(lines[2], "reference");
    golden->simd = TokenAfter(lines[2], "simd");
    if (lines[3].compare(0, 10, "tolerance ") != 0)
        return fail("missing tolerance line");
    const std::string extent = TokenAfter(lines[3], "extent");
    const std::string history = TokenAfter(lines[3], "history");
    char *parsed = nullptr;
    golden->extent = std::strtod(extent.c_str(), &parsed);
    if (extent.empty() || *parsed || !(golden->extent >= 0.0) ||
        (history != "0" && history != "1"))
        return fail("malformed tolerance line: " + lines[3]);
    golden->history = history == "1";
    const auto finish = [&]() {
        if (golden->visits.empty())
            return true;
        for (const Block &block : golden->visits.back().blocks)
            for (const Row &row : block.rows)
                if (row.kinds.empty())
                    return fail(golden->visits.back().line + ": " + block.kind +
                                " has no value for " + row.key);
        return true;
    };
    for (size_t i = 4; i < lines.size(); ++i) {
        const std::string &line = lines[i];
        if (line.empty())
            continue;
        if (line.compare(0, 6, "visit ") == 0) {
            if (!finish())
                return false;
            golden->visits.push_back({line, {}, {}, {}});
            continue;
        }
        if (golden->visits.empty())
            return fail("row before the first visit: " + line);
        Visit &visit = golden->visits.back();
        size_t at = 2;
        if (line.compare(0, 2, "v ") == 0) {
            Row row;
            if (!ParseQuoted(line, &at, &row.key) ||
                line.compare(at, 4, " in=") != 0)
                return fail("malformed row: " + line);
            const size_t kindsAt = line.find(" k=", at + 4);
            if (kindsAt == std::string::npos)
                return fail("row without kinds: " + line);
            row.digest = line.substr(at + 4, kindsAt - at - 4);
            const size_t valueAt = line.find(' ', kindsAt + 3);
            if (valueAt == std::string::npos)
                return fail("row without value: " + line);
            row.kinds = line.substr(kindsAt + 3, valueAt - kindsAt - 3);
            row.value = line.substr(valueAt + 1);
            visit.rows.push_back(std::move(row));
        } else if (line.compare(0, 2, "g ") == 0) {
            Group group;
            if (!ParseQuoted(line, &at, &group.kind) || at >= line.size())
                return fail("malformed group: " + line);
            const size_t space = line.find(' ', at + 1);
            if (space == std::string::npos)
                return fail("malformed group: " + line);
            group.count = line.substr(at + 1, space - at - 1);
            group.digest = line.substr(space + 1);
            visit.groups.push_back(std::move(group));
        } else if (line.compare(0, 2, "n ") == 0) {
            Block block;
            if (!ParseQuoted(line, &at, &block.kind) || at >= line.size() ||
                visit.groups.empty() || visit.groups.back().kind != block.kind)
                return fail("malformed block: " + line);
            block.keys = line.substr(at + 1);
            const size_t count =
                std::strtoul(visit.groups.back().count.c_str(), nullptr, 10);
            const Visit *previous =
                golden->visits.size() > 1
                    ? &golden->visits[golden->visits.size() - 2]
                    : nullptr;
            if (previous)
                for (const Block &earlier : previous->blocks)
                    if (earlier.kind == block.kind &&
                        earlier.keys == block.keys &&
                        earlier.rows.size() == count)
                        block.rows = earlier.rows;
            if (block.rows.empty()) {
                block.rows.resize(count);
                for (size_t r = 0; r < count; ++r)
                    block.rows[r].key = block.kind + " #" + std::to_string(r);
            }
            visit.blocks.push_back(std::move(block));
        } else if (line.compare(0, 2, "p ") == 0) {
            std::string kind;
            if (!ParseQuoted(line, &at, &kind) || visit.blocks.empty() ||
                visit.blocks.back().kind != kind || at >= line.size())
                return fail("malformed published row: " + line);
            Block &block = visit.blocks.back();
            const size_t indexEnd = line.find(' ', at + 1);
            if (indexEnd == std::string::npos ||
                line.compare(indexEnd, 3, " k=") != 0)
                return fail("malformed published row: " + line);
            const std::string index = line.substr(at + 1, indexEnd - at - 1);
            const size_t r = std::strtoul(index.c_str(), nullptr, 10);
            const size_t valueAt = line.find(' ', indexEnd + 3);
            if (!IsDecimal(index) || r >= block.rows.size() ||
                valueAt == std::string::npos)
                return fail("malformed published row: " + line);
            block.rows[r].kinds =
                line.substr(indexEnd + 3, valueAt - indexEnd - 3);
            block.rows[r].value = line.substr(valueAt + 1);
        } else {
            return fail("unknown line: " + line);
        }
    }
    if (!finish())
        return false;
    return true;
}

inline double
Decode(const std::string &token)
{
    const uint64_t bits = std::strtoull(token.c_str(), nullptr, 16);
    if (token.size() == 16) {
        double value;
        std::memcpy(&value, &bits, sizeof value);
        return value;
    }
    const uint32_t narrow = static_cast<uint32_t>(bits);
    float value;
    std::memcpy(&value, &narrow, sizeof value);
    return value;
}

enum class Mode { Tolerance, Report };

struct DomainStats {
    size_t rows = 0, values = 0, aboveReview = 0, aboveTolerance = 0, flips = 0;
    double maxAbs = 0.0, maxRel = 0.0;
    std::string worstRow;
};

struct Comparison {
    std::vector<std::string> problems;
    std::map<std::string, DomainStats> domains;
    size_t rows = 0, changedDigests = 0;
    bool Passed() const
    {
        return problems.empty();
    }
};

inline std::string
Domain(const std::string &key)
{
    return key.substr(0, key.find(' '));
}

inline double
Tolerance(char kind, bool history)
{
    if (history)
        return kHistoryTol;
    switch (kind) {
    case kLength:
        return kLengthTol;
    case kUnit:
        return kUnitTol;
    case kWeight:
        return kWeightTol;
    default:
        return kScalarTol;
    }
}

inline double
Scale(char kind, double extent, double reference)
{
    if (kind == kLength)
        return std::max(1.0, extent);
    if (kind == kScalar)
        return std::max(1.0, std::fabs(reference));
    return 1.0;
}

inline void
CompareRow(const std::string &where, const Row &expected, const Row &actual,
           const Golden &reference, Mode mode, Comparison *out)
{
    DomainStats &stats = out->domains[Domain(expected.key)];
    ++stats.rows;
    ++out->rows;
    const auto problem = [&](const std::string &message) {
        ++stats.flips;
        out->problems.push_back(where + " " + expected.key + ": " + message);
    };
    std::string kinds;
    if (expected.kinds != actual.kinds) {
        problem("kinds " + expected.kinds + " became " + actual.kinds);
        return;
    }
    if (!DecodeKinds(expected.kinds, &kinds)) {
        problem("malformed kinds " + expected.kinds);
        return;
    }
    const auto a = SplitValue(expected.value), b = SplitValue(actual.value);
    if (a.size() != b.size()) {
        problem("value has " + std::to_string(b.size()) + " tokens, not " +
                std::to_string(a.size()));
        return;
    }
    size_t number = 0;
    for (size_t i = 0; i < a.size(); ++i) {
        const bool numeric = IsNumeric(a[i]);
        if (numeric != IsNumeric(b[i])) {
            problem("token " + std::to_string(i) + " " + a[i] + " became " +
                    b[i]);
            return;
        }
        if (!numeric) {
            if (a[i] != b[i]) {
                problem("token " + std::to_string(i) + " " + a[i] + " became " +
                        b[i]);
                return;
            }
            continue;
        }
        if (number >= kinds.size()) {
            problem("more numbers than kinds");
            return;
        }
        const char kind = kinds[number++];
        ++stats.values;
        if (a[i] == b[i])
            continue;
        if (kind == kExact || !IsHexWord(a[i]) || !IsHexWord(b[i]) ||
            a[i].size() != b[i].size()) {
            problem("exact token " + std::to_string(i) + " " + a[i] +
                    " became " + b[i]);
            continue;
        }
        const double x = Decode(a[i]), y = Decode(b[i]);
        if (std::isnan(x) || std::isnan(y) || std::isinf(x) || std::isinf(y)) {
            if (!(std::isnan(x) && std::isnan(y)))
                problem("non-finite token " + std::to_string(i) + " " + a[i] +
                        " became " + b[i]);
            continue;
        }
        const double diff = std::fabs(x - y);
        const double scale = Scale(kind, reference.extent, x);
        const double rel = diff / scale;
        if (diff > stats.maxAbs)
            stats.maxAbs = diff;
        if (rel > stats.maxRel) {
            stats.maxRel = rel;
            stats.worstRow = expected.key;
        }
        if (rel > kReviewTol)
            ++stats.aboveReview;
        if (rel > Tolerance(kind, reference.history)) {
            ++stats.aboveTolerance;
            if (mode == Mode::Tolerance) {
                char text[160];
                std::snprintf(text, sizeof text,
                              "token %zu kind %c differs by %.3g (%.3g of "
                              "its scale)",
                              i, kind, diff, rel);
                out->problems.push_back(where + " " + expected.key + ": " +
                                        text);
            }
        }
    }
    if (number != kinds.size())
        problem("fewer numbers than kinds");
}

inline Comparison
Compare(const Golden &expected, const Golden &actual, Mode mode)
{
    Comparison out;
    const auto problem = [&](const std::string &message) {
        out.problems.push_back(message);
    };
    if (expected.fixture != actual.fixture)
        problem("fixture " + expected.fixture + " became " + actual.fixture);
    if (expected.simd != actual.simd)
        problem("simd " + expected.simd + " became " + actual.simd);
    if (expected.history != actual.history)
        problem("history flag changed");
    if (std::fabs(expected.extent - actual.extent) >
        1e-3 * std::max(1.0, expected.extent))
        problem("extent " + std::to_string(expected.extent) + " became " +
                std::to_string(actual.extent));
    if (expected.visits.size() != actual.visits.size()) {
        problem("visit count " + std::to_string(expected.visits.size()) +
                " became " + std::to_string(actual.visits.size()));
        return out;
    }
    for (size_t v = 0; v < expected.visits.size(); ++v) {
        const Visit &a = expected.visits[v], &b = actual.visits[v];
        const std::string where = "visit " + std::to_string(v);
        if (a.line != b.line)
            problem(where + ": " + a.line + " became " + b.line);
        std::map<std::pair<std::string, size_t>, const Row *> rows;
        std::map<std::string, size_t> seen;
        for (const Row &row : b.rows)
            rows[{row.key, seen[row.key]++}] = &row;
        seen.clear();
        for (const Row &row : a.rows) {
            const auto found = rows.find({row.key, seen[row.key]++});
            if (found == rows.end()) {
                ++out.domains[Domain(row.key)].flips;
                problem(where + " " + row.key + ": missing");
                continue;
            }
            CompareRow(where, row, *found->second, expected, mode, &out);
            rows.erase(found);
        }
        for (const auto &extra : rows) {
            ++out.domains[Domain(extra.first.first)].flips;
            problem(where + " " + extra.first.first + ": added");
        }
        std::map<std::string, const Group *> groups;
        for (const Group &group : b.groups)
            groups[group.kind] = &group;
        for (const Group &group : a.groups) {
            const auto found = groups.find(group.kind);
            if (found == groups.end()) {
                problem(where + " group " + group.kind + ": missing");
                continue;
            }
            if (found->second->count != group.count)
                problem(where + " group " + group.kind + ": " + group.count +
                        " rows became " + found->second->count);
            if (found->second->digest != group.digest)
                ++out.changedDigests;
            groups.erase(found);
        }
        for (const auto &extra : groups)
            problem(where + " group " + extra.first + ": added");
        std::map<std::string, const Block *> blocks;
        for (const Block &block : b.blocks)
            blocks[block.kind] = &block;
        for (const Block &block : a.blocks) {
            const auto found = blocks.find(block.kind);
            if (found == blocks.end()) {
                problem(where + " published " + block.kind + ": missing");
                continue;
            }
            if (found->second->keys != block.keys ||
                found->second->rows.size() != block.rows.size()) {
                ++out.domains[block.kind].flips;
                problem(where + " published " + block.kind +
                        ": rows or keys changed");
            } else {
                for (size_t r = 0; r < block.rows.size(); ++r)
                    CompareRow(where, block.rows[r], found->second->rows[r],
                               expected, mode, &out);
            }
            blocks.erase(found);
        }
        for (const auto &extra : blocks)
            problem(where + " published " + extra.first + ": added");
    }
    return out;
}

} // namespace rigExecRowsGolden

#endif
