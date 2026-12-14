#include "address.h"

#include <vector>

namespace ovrigStorage {
namespace {

bool
IsAlpha(char c)
{
    return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z');
}

bool
IsDigit(char c)
{
    return c >= '0' && c <= '9';
}

char
Lower(char c)
{
    return c >= 'A' && c <= 'Z' ? static_cast<char>(c - 'A' + 'a') : c;
}

char
Upper(char c)
{
    return c >= 'a' && c <= 'z' ? static_cast<char>(c - 'a' + 'A') : c;
}

int
HexValue(char c)
{
    if (IsDigit(c)) {
        return c - '0';
    }
    const char lower = Lower(c);
    return lower >= 'a' && lower <= 'f' ? lower - 'a' + 10 : -1;
}

// The bytes the file backend leaves bare when it spells an address.
bool
IsSafe(unsigned char c)
{
    return IsAlpha(static_cast<char>(c)) || IsDigit(static_cast<char>(c)) ||
           c == '-' || c == '_' || c == '.' || c == '~';
}

// A '%' that does not start an escape stays a literal '%', as the file
// backend reads it.
std::string
Decode(std::string_view text)
{
    std::string out;
    out.reserve(text.size());
    for (size_t i = 0; i < text.size(); ++i) {
        if (text[i] == '%' && i + 2 < text.size() &&
            HexValue(text[i + 1]) >= 0 && HexValue(text[i + 2]) >= 0) {
            out.push_back(static_cast<char>(HexValue(text[i + 1]) * 16 +
                                            HexValue(text[i + 2])));
            i += 2;
        } else {
            out.push_back(text[i]);
        }
    }
    return out;
}

// The length of the scheme `text` starts with, or 0. A scheme is two or
// more characters, so a drive letter is never one.
size_t
SchemeLength(std::string_view text)
{
    if (text.empty() || !IsAlpha(text[0])) {
        return 0;
    }
    size_t i = 1;
    while (i < text.size() &&
           (IsAlpha(text[i]) || IsDigit(text[i]) || text[i] == '+' ||
            text[i] == '.' || text[i] == '-')) {
        ++i;
    }
    if (i < 2 || i >= text.size() || text[i] != ':') {
        return 0;
    }
    return i;
}

bool
EqualsNoCase(std::string_view a, std::string_view b)
{
    if (a.size() != b.size()) {
        return false;
    }
    for (size_t i = 0; i < a.size(); ++i) {
        if (Lower(a[i]) != Lower(b[i])) {
            return false;
        }
    }
    return true;
}

bool
IsDrive(std::string_view path)
{
    return path.size() >= 2 && IsAlpha(path[0]) && path[1] == ':';
}

ovrig_status_t
Refuse(ovrig_status_t status, const char *message, std::string *error)
{
    if (error) {
        *error = message;
    }
    return status;
}

const char *const kUncMessage =
    "UNC paths are not served: the file backend takes drive paths only";

// A native path, with '/' separators already, to its file address.
ovrig_status_t
NormalizePath(std::string path, std::string_view baseDir, PathStyle style,
              bool isBase, std::string *out, std::string *error)
{
    char drive = 0;
    if (style == PathStyle::Windows) {
        if (path.rfind("//?/", 0) == 0) {
            if (EqualsNoCase(std::string_view(path).substr(4, 4), "UNC/")) {
                return Refuse(OVRIG_UNAVAILABLE, kUncMessage, error);
            }
            path.erase(0, 4);
        }
        if (path.rfind("//", 0) == 0) {
            return Refuse(OVRIG_UNAVAILABLE, kUncMessage, error);
        }
    }
    const bool rooted =
        style == PathStyle::Windows
            ? IsDrive(path) && path.size() >= 3 && path[2] == '/'
            : !path.empty() && path[0] == '/';
    if (!rooted) {
        if (isBase) {
            return Refuse(OVRIG_INVALID_ARGUMENT,
                          "the base directory is not an absolute path", error);
        }
        std::string base;
        std::string baseError;
        std::string baseText(baseDir);
        if (style == PathStyle::Windows) {
            for (char &c : baseText) {
                if (c == '\\') {
                    c = '/';
                }
            }
        }
        if (baseText.empty() || baseText.back() != '/') {
            baseText.push_back('/');
        }
        const ovrig_status_t status = NormalizePath(
            baseText, std::string_view(), style, true, &base, &baseError);
        if (status != OVRIG_OK) {
            return Refuse(status, baseError.c_str(), error);
        }
        // `base` is "X:/dir/" or "/dir/" here, decoded again below.
        base = NativePathOf(base, style);
        if (style == PathStyle::Windows && IsDrive(path)) {
            // "X:name" is relative to the base only on the base's drive.
            if (Upper(path[0]) == base[0]) {
                path = base + path.substr(2);
            } else {
                path.insert(2, "/");
            }
        } else if (!path.empty() && path[0] == '/') {
            path = (style == PathStyle::Windows ? base.substr(0, 2)
                                                : std::string()) +
                   path;
        } else {
            path = base + path;
        }
    }
    size_t begin = 0;
    if (style == PathStyle::Windows) {
        drive = Upper(path[0]);
        begin = 2;
    }

    bool directory = false;
    std::vector<std::string_view> segments;
    const std::string_view rest = std::string_view(path).substr(begin);
    size_t i = 0;
    while (i <= rest.size()) {
        size_t end = rest.find('/', i);
        if (end == std::string_view::npos) {
            end = rest.size();
        }
        const std::string_view segment = rest.substr(i, end - i);
        const bool last = end == rest.size();
        if (segment.empty()) {
            directory = last;
        } else if (segment == ".") {
            directory = last;
        } else if (segment == "..") {
            if (!segments.empty()) {
                segments.pop_back();
            }
            directory = last;
        } else {
            segments.push_back(segment);
            directory = false;
        }
        i = end + 1;
    }

    std::string result = "file:///";
    if (drive) {
        result.push_back(drive);
        result += ":/";
    }
    for (size_t s = 0; s < segments.size(); ++s) {
        if (s) {
            result.push_back('/');
        }
        result += EncodeSegment(segments[s]);
    }
    if (directory && !segments.empty()) {
        result.push_back('/');
    }
    *out = std::move(result);
    return OVRIG_OK;
}

// ---- Hugging Face Hub ----------------------------------------------------

struct HubAddress {
    std::string type; // "models", "datasets" or "spaces"
    std::string ns;
    std::string name;
    std::vector<std::string_view> path;
    std::string revision;
    bool directory = false;
};

bool
IsHubHost(std::string_view host)
{
    return host == "huggingface.co" || host == "www.huggingface.co" ||
           host == "hf.co";
}

// First path segments of the Hub's site that are pages, not model
// namespaces.
bool
IsHubPage(std::string_view segment)
{
    static constexpr std::string_view kPages[] = {
        "api",           "models",    "docs",
        "blog",          "join",      "login",
        "logout",        "settings",  "pricing",
        "enterprise",    "new",       "organizations",
        "search",        "tasks",     "learn",
        "chat",          "posts",     "papers",
        "collections",   "welcome",   "billing",
        "notifications", "front",     "static",
        "assets",        "avatars",   "terms-of-service",
        "privacy",       "brand",     "changelog",
        "storage",       "inference", "playground",
        "subscribe",     "support"};
    for (const std::string_view page : kPages) {
        if (segment == page) {
            return true;
        }
    }
    return false;
}

std::vector<std::string_view>
Segments(std::string_view path)
{
    std::vector<std::string_view> segments;
    size_t i = 0;
    while (i < path.size()) {
        size_t end = path.find('/', i);
        if (end == std::string_view::npos) {
            end = path.size();
        }
        if (end > i) {
            segments.push_back(path.substr(i, end - i));
        }
        i = end + 1;
    }
    return segments;
}

// The revision that starts at `first` and the number of segments it takes:
// one, percent-decoded (so "refs%2Fpr%2F1" is one), or the three of a
// literal "refs/pr/1" or "refs/convert/parquet", the Hub's own slashed refs.
size_t
TakeRevision(std::string_view first,
             const std::vector<std::string_view> &segments, size_t next,
             std::string *revision)
{
    *revision = Decode(first);
    if (first == "refs" && next + 1 < segments.size() &&
        (segments[next] == "pr" || segments[next] == "convert")) {
        *revision += "/";
        *revision += segments[next];
        *revision += "/";
        *revision += Decode(segments[next + 1]);
        return 2;
    }
    return 0;
}

bool
IsRevision(std::string_view revision)
{
    if (revision.empty()) {
        return false;
    }
    for (const char c : revision) {
        const unsigned char byte = static_cast<unsigned char>(c);
        if (byte <= 0x20 || byte == 0x7f || c == '&' || c == '#' || c == '?' ||
            c == '=') {
            return false;
        }
    }
    return true;
}

// The value of the `revision` key in `query`, decoded. False: another key is
// there and `strict`, or the key is given twice.
bool
RevisionOfQuery(std::string_view query, bool strict, std::string *revision)
{
    bool found = false;
    size_t i = 0;
    while (i < query.size()) {
        size_t end = query.find('&', i);
        if (end == std::string_view::npos) {
            end = query.size();
        }
        const std::string_view pair = query.substr(i, end - i);
        if (pair.rfind("revision=", 0) == 0) {
            if (found) {
                return false;
            }
            found = true;
            *revision = Decode(pair.substr(9));
        } else if (strict && !pair.empty()) {
            return false;
        }
        i = end + 1;
    }
    return true;
}

ovrig_status_t
SpellHub(const HubAddress &hub, std::string *out, std::string *error)
{
    if (!hub.revision.empty() && !IsRevision(hub.revision)) {
        return Refuse(OVRIG_INVALID_ARGUMENT,
                      "the Hugging Face revision is not a git ref", error);
    }
    std::string result = "hf://" + hub.type + "/" + hub.ns + "/" + hub.name;
    result.push_back('/');
    for (size_t i = 0; i < hub.path.size(); ++i) {
        if (i) {
            result.push_back('/');
        }
        result += hub.path[i];
    }
    if (hub.directory && !hub.path.empty()) {
        result.push_back('/');
    }
    // The connection's default revision is "main": the unpinned spelling
    // is the one form of it.
    if (!hub.revision.empty() && hub.revision != "main") {
        result += "?revision=" + hub.revision;
    }
    *out = std::move(result);
    return OVRIG_OK;
}

// hf://{models|datasets|spaces}/<ns>/<name>[@<rev>]/<path>[?revision=<rev>],
// and the Hub tools' hf://<ns>/<name>[@<rev>]/<path> for a model.
ovrig_status_t
NormalizeHub(std::string_view authority, std::string_view rest,
             std::string *out, std::string *error)
{
    rest = rest.substr(0, rest.find('#'));
    const size_t question = rest.find('?');
    const std::string_view query = question == std::string_view::npos
                                       ? std::string_view()
                                       : rest.substr(question + 1);
    const std::string_view path = rest.substr(0, question);
    std::vector<std::string_view> segments = Segments(path);

    HubAddress hub;
    for (const char c : authority) {
        hub.type.push_back(Lower(c));
    }
    size_t at = 0;
    if (hub.type == "models" || hub.type == "datasets" ||
        hub.type == "spaces") {
        if (segments.size() < 2) {
            return Refuse(OVRIG_INVALID_ARGUMENT,
                          "a Hugging Face address names a repository: "
                          "hf://datasets/<namespace>/<name>/...",
                          error);
        }
        hub.ns = std::string(segments[0]);
        at = 1;
    } else {
        if (hub.type.empty() || hub.type == "model" || hub.type == "dataset" ||
            hub.type == "space" || segments.empty() ||
            authority.find('@') != std::string_view::npos) {
            return Refuse(OVRIG_INVALID_ARGUMENT,
                          "a Hugging Face address starts hf://models/, "
                          "hf://datasets/ or hf://spaces/, then "
                          "<namespace>/<name>",
                          error);
        }
        hub.ns = std::string(authority);
        hub.type = "models";
    }
    std::string_view name = segments[at];
    size_t next = at + 1;
    std::string pinned;
    const size_t pin = name.find('@');
    if (pin != std::string_view::npos) {
        next += TakeRevision(name.substr(pin + 1), segments, next, &pinned);
        name = name.substr(0, pin);
        if (pinned.empty()) {
            return Refuse(OVRIG_INVALID_ARGUMENT,
                          "the Hugging Face revision after '@' is empty",
                          error);
        }
    }
    if (hub.ns.empty() || name.empty()) {
        return Refuse(OVRIG_INVALID_ARGUMENT,
                      "the Hugging Face repository has no name", error);
    }
    hub.name = std::string(name);
    hub.path.assign(segments.begin() + static_cast<std::ptrdiff_t>(next),
                    segments.end());
    hub.directory = path.empty() || path.back() == '/' || hub.path.empty();

    std::string queried;
    if (!RevisionOfQuery(query, true, &queried)) {
        return Refuse(OVRIG_INVALID_ARGUMENT,
                      "a Hugging Face address takes one query key, revision",
                      error);
    }
    if (question != std::string_view::npos && !query.empty() &&
        queried.empty()) {
        return Refuse(OVRIG_INVALID_ARGUMENT,
                      "the Hugging Face revision is empty", error);
    }
    if (!pinned.empty() && !queried.empty() && pinned != queried) {
        return Refuse(OVRIG_INVALID_ARGUMENT,
                      "the Hugging Face address names two revisions", error);
    }
    hub.revision = pinned.empty() ? queried : pinned;
    return SpellHub(hub, out, error);
}

// A URL of the Hub's site, `rest` being what follows the host. False: it
// names no repository (a site page, the API) and stays a plain http address.
bool
NormalizeHubUrl(std::string_view rest, std::string *out, ovrig_status_t *status,
                std::string *error)
{
    rest = rest.substr(0, rest.find('#'));
    const size_t question = rest.find('?');
    const std::string_view query = question == std::string_view::npos
                                       ? std::string_view()
                                       : rest.substr(question + 1);
    const std::string_view path = rest.substr(0, question);
    const std::vector<std::string_view> segments = Segments(path);
    if (segments.empty()) {
        return false;
    }
    HubAddress hub;
    size_t at = 0;
    if (segments[0] == "datasets" || segments[0] == "spaces") {
        hub.type = std::string(segments[0]);
        at = 1;
    } else if (IsHubPage(segments[0])) {
        return false;
    } else {
        hub.type = "models";
    }
    if (segments.size() < at + 2) {
        return false;
    }
    hub.ns = std::string(segments[at]);
    hub.name = std::string(segments[at + 1]);
    size_t next = at + 2;
    const bool trailing = !path.empty() && path.back() == '/';
    const std::string_view view =
        next < segments.size() ? segments[next] : std::string_view();
    if ((view == "tree" || view == "blob" || view == "resolve") &&
        next + 1 < segments.size()) {
        // The web view and the download link: the revision is in the path
        // and the query (?download=true) is the site's, not the object's.
        next += 2 + TakeRevision(segments[next + 1], segments, next + 2,
                                 &hub.revision);
        hub.directory = view == "tree" || trailing || next >= segments.size();
    } else {
        hub.directory = trailing || next >= segments.size();
        RevisionOfQuery(query, false, &hub.revision);
    }
    hub.path.assign(segments.begin() + static_cast<std::ptrdiff_t>(next),
                    segments.end());
    *status = SpellHub(hub, out, error);
    return true;
}

} // namespace

PathStyle
HostPathStyle()
{
#if defined(_WIN32)
    return PathStyle::Windows;
#else
    return PathStyle::Posix;
#endif
}

std::string
EncodeSegment(std::string_view segment)
{
    static const char kHex[] = "0123456789ABCDEF";
    std::string out;
    out.reserve(segment.size());
    for (const char c : segment) {
        const unsigned char byte = static_cast<unsigned char>(c);
        if (IsSafe(byte) || byte == ':') {
            out.push_back(c);
        } else {
            out.push_back('%');
            out.push_back(kHex[byte >> 4]);
            out.push_back(kHex[byte & 15]);
        }
    }
    return out;
}

ovrig_status_t
NormalizeAddress(std::string_view address, std::string_view baseDir,
                 PathStyle style, std::string *out, std::string *error)
{
    if (address.empty()) {
        return Refuse(OVRIG_INVALID_ARGUMENT, "the address is empty", error);
    }
    if (address.find('\0') != std::string_view::npos) {
        return Refuse(OVRIG_INVALID_ARGUMENT, "the address holds a NUL byte",
                      error);
    }
    const size_t schemeLength = SchemeLength(address);
    const std::string_view scheme = address.substr(0, schemeLength);
    const std::string_view afterScheme =
        schemeLength ? address.substr(schemeLength + 1) : std::string_view();
    const bool isFileUrl = EqualsNoCase(scheme, "file");
    const bool isUrl =
        schemeLength && (isFileUrl || afterScheme.rfind("//", 0) == 0);

    if (!isUrl) {
        std::string path(address);
        if (style == PathStyle::Windows) {
            for (char &c : path) {
                if (c == '\\') {
                    c = '/';
                }
            }
        }
        return NormalizePath(std::move(path), baseDir, style, false, out,
                             error);
    }

    if (isFileUrl) {
        std::string_view rest = afterScheme;
        if (rest.rfind("//", 0) == 0) {
            rest.remove_prefix(2);
            const size_t slash = rest.find('/');
            const std::string_view host = rest.substr(
                0, slash == std::string_view::npos ? rest.size() : slash);
            if (!host.empty() && !EqualsNoCase(host, "localhost")) {
                return Refuse(OVRIG_UNAVAILABLE, kUncMessage, error);
            }
            rest.remove_prefix(host.size());
        }
        // A file address names a node: a query or fragment is not part
        // of it, and the file backend drops them too.
        rest = rest.substr(0, rest.find_first_of("?#"));
        std::string path = Decode(rest);
        if (path.find('\0') != std::string::npos) {
            return Refuse(OVRIG_INVALID_ARGUMENT,
                          "the address holds a NUL byte", error);
        }
        if (style == PathStyle::Windows) {
            for (char &c : path) {
                if (c == '\\') {
                    c = '/';
                }
            }
            if (path.size() >= 3 && path[0] == '/' &&
                IsDrive(std::string_view(path).substr(1))) {
                path.erase(0, 1);
                if (path.size() == 2) {
                    path.push_back('/');
                }
            }
        }
        if (path.empty()) {
            return Refuse(OVRIG_INVALID_ARGUMENT,
                          "the file address has no path", error);
        }
        return NormalizePath(std::move(path), baseDir, style, false, out,
                             error);
    }

    std::string result;
    result.reserve(address.size() + 1);
    for (const char c : scheme) {
        result.push_back(Lower(c));
    }
    result += "://";
    std::string_view rest = afterScheme.substr(2);
    const size_t authorityEnd = rest.find_first_of("/?#");
    std::string_view authority = rest.substr(
        0, authorityEnd == std::string_view::npos ? rest.size() : authorityEnd);
    rest.remove_prefix(authority.size());
    if (result == "hf://") {
        return NormalizeHub(authority, rest, out, error);
    }
    if (result == "http://" || result == "https://") {
        if (authority.empty()) {
            return Refuse(OVRIG_INVALID_ARGUMENT, "the address has no host",
                          error);
        }
        // Userinfo keeps its case; the host does not have one.
        const size_t at = authority.rfind('@');
        const size_t hostBegin = at == std::string_view::npos ? 0 : at + 1;
        const size_t schemeEnd = result.size();
        result += authority.substr(0, hostBegin);
        for (const char c : authority.substr(hostBegin)) {
            result.push_back(Lower(c));
        }
        ovrig_status_t status = OVRIG_OK;
        if (IsHubHost(std::string_view(result).substr(schemeEnd)) &&
            NormalizeHubUrl(rest, out, &status, error)) {
            return status;
        }
    } else {
        result += authority;
    }
    if (rest.empty() || rest[0] != '/') {
        result.push_back('/');
    }
    result += rest;
    *out = std::move(result);
    return OVRIG_OK;
}

std::string_view
SchemeOf(std::string_view normalized)
{
    return normalized.substr(0, SchemeLength(normalized));
}

std::string
RootOf(std::string_view normalized, PathStyle style)
{
    const std::string_view scheme = SchemeOf(normalized);
    if (scheme == "file") {
        return std::string(
            normalized.substr(0, style == PathStyle::Windows ? 11 : 8));
    }
    if (scheme == "http" || scheme == "https") {
        const size_t hostBegin = scheme.size() + 3;
        size_t end = normalized.find_first_of("/?#", hostBegin);
        if (end == std::string_view::npos) {
            end = normalized.size();
        }
        // Credentials in an address never travel (the http backend drops
        // them), so the origin is the part after them.
        const std::string_view authority =
            normalized.substr(hostBegin, end - hostBegin);
        const size_t at = authority.rfind('@');
        std::string root(scheme);
        root += "://";
        root += authority.substr(at == std::string_view::npos ? 0 : at + 1);
        root.push_back('/');
        return root;
    }
    if (scheme == "hf") {
        // "hf://<type>/<namespace>/<name>/": the third '/' after the scheme.
        size_t end = 4;
        for (int i = 0; i < 3 && end != std::string_view::npos; ++i) {
            end = normalized.find('/', end + 1);
        }
        return end == std::string_view::npos
                   ? std::string()
                   : std::string(normalized.substr(0, end + 1));
    }
    return std::string();
}

bool
HubRepoOf(std::string_view root, std::string *type, std::string *id)
{
    if (SchemeOf(root) != "hf" || root.size() < 6 || root.back() != '/') {
        return false;
    }
    const std::string_view body = root.substr(5, root.size() - 6);
    const size_t slash = body.find('/');
    if (slash == std::string_view::npos) {
        return false;
    }
    // "datasets" names the repository type "dataset".
    *type = std::string(body.substr(0, slash - 1));
    *id = std::string(body.substr(slash + 1));
    return true;
}

std::string
NativePathOf(std::string_view normalized, PathStyle style)
{
    std::string_view path = normalized.substr(7);
    if (style == PathStyle::Windows) {
        path.remove_prefix(1);
    }
    return Decode(path);
}

std::string
NameOf(std::string_view normalized)
{
    if (SchemeOf(normalized) == "hf") {
        normalized = normalized.substr(0, normalized.find('?'));
    }
    while (!normalized.empty() && normalized.back() == '/') {
        normalized.remove_suffix(1);
    }
    const size_t slash = normalized.rfind('/');
    return Decode(slash == std::string_view::npos
                      ? normalized
                      : normalized.substr(slash + 1));
}

} // namespace ovrigStorage
