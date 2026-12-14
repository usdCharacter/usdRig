// The storage library through its C ABI only: address normalisation, then
// stat, list, fetch and put on a scratch directory. Set
// OVRIG_STORAGE_TEST_NETWORK=1 to also read one public https object and one
// public Hugging Face dataset.
#include "ovrig/storage.h"

#include <cctype>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <string>
#include <thread>
#include <vector>

namespace {

namespace fs = std::filesystem;

int gFailures = 0;

void
Check(bool ok, const char *what)
{
    if (!ok) {
        std::fprintf(stderr, "FAIL: %s\n", what);
        ++gFailures;
    }
}

ovrig_str_t
Str(const std::string &text)
{
    return ovrig_str_t{text.data(), text.size()};
}

std::string
Text(ovrig_str_t text)
{
    return text.data ? std::string(text.data, text.size) : std::string();
}

std::string
Utf8(const fs::path &path)
{
    return path.u8string();
}

// The normalised address, or "<status N>" when the call refuses.
std::string
Normalize(const std::string &address, const std::string &base = std::string())
{
    char buffer[1024];
    size_t size = 0;
    const ovrig_status_t status = ovrig_storage_normalize(
        Str(address), Str(base), buffer, sizeof buffer, &size);
    if (status != OVRIG_OK) {
        return "<status " + std::to_string(static_cast<int>(status)) + ">";
    }
    return std::string(buffer, size);
}

void
CheckNormalized(const std::string &address, const std::string &base,
                const std::string &expected)
{
    const std::string got = Normalize(address, base);
    if (got != expected) {
        std::fprintf(stderr, "FAIL: normalize '%s' gave '%s', not '%s'\n",
                     address.c_str(), got.c_str(), expected.c_str());
        ++gFailures;
    }
}

// Polls as the app does, once a millisecond instead of once a frame.
ovrig_status_t
Wait(const ovrig_storage_request_t *request)
{
    for (int i = 0; i < 60000; ++i) {
        const ovrig_status_t status = ovrig_storage_request_status(request);
        if (status != OVRIG_PENDING) {
            return status;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return OVRIG_PENDING;
}

void
WriteFile(const fs::path &path, const std::string &bytes)
{
    std::ofstream(path, std::ios::binary) << bytes;
}

std::string
ReadFile(const fs::path &path)
{
    std::ifstream in(path, std::ios::binary);
    return std::string(std::istreambuf_iterator<char>(in),
                       std::istreambuf_iterator<char>());
}

struct Stat {
    ovrig_status_t status = OVRIG_PENDING;
    ovrig_storage_detail_t detail = OVRIG_STORAGE_DETAIL_NONE;
    std::string address;
    std::string etag;
    std::string message;
    bool exists = false;
    bool isDirectory = false;
    bool writable = false;
    bool hasModified = false;
    uint64_t size = 0;
};

Stat
Finish(ovrig_storage_request_t *request)
{
    Stat result;
    result.status = Wait(request);
    result.detail = ovrig_storage_request_detail(request);
    result.message = Text(ovrig_storage_request_message(request));
    ovrig_storage_info_t info = {};
    if (ovrig_storage_request_info(request, &info) == OVRIG_OK) {
        result.address = Text(info.address);
        result.etag = Text(info.etag);
        result.exists = info.exists;
        result.isDirectory = info.is_directory;
        result.writable = info.writable;
        result.hasModified = info.has_modified;
        result.size = info.size;
    }
    ovrig_storage_request_release(request);
    return result;
}

Stat
StatOf(ovrig_storage_t *storage, const std::string &address)
{
    ovrig_storage_request_t *request = nullptr;
    if (ovrig_storage_stat(storage, Str(address), &request) != OVRIG_OK) {
        Stat failed;
        failed.status = OVRIG_ERROR;
        return failed;
    }
    return Finish(request);
}

Stat
Put(ovrig_storage_t *storage, const std::string &address,
    const fs::path &source, const std::string &ifMatch, bool noOverwrite)
{
    ovrig_storage_request_t *request = nullptr;
    const std::string local = Utf8(source);
    if (ovrig_storage_put(storage, Str(address), Str(local), Str(ifMatch),
                          noOverwrite, &request) != OVRIG_OK) {
        Stat failed;
        failed.status = OVRIG_ERROR;
        return failed;
    }
    return Finish(request);
}

void
SetEnvironment(const char *name, const std::string &value)
{
#if defined(_WIN32)
    _putenv_s(name, value.c_str());
#else
    if (value.empty()) {
        unsetenv(name);
    } else {
        setenv(name, value.c_str(), 1);
    }
#endif
}

void
TestNormalizeHub()
{
    const std::string base;
    const std::string invalid =
        "<status " + std::to_string(static_cast<int>(OVRIG_INVALID_ARGUMENT)) +
        ">";
    // The canonical form and its own spellings.
    CheckNormalized("hf://datasets/Ns/Name", base, "hf://datasets/Ns/Name/");
    CheckNormalized("HF://Datasets/Ns/Name/a/b.usd", base,
                    "hf://datasets/Ns/Name/a/b.usd");
    CheckNormalized("hf://spaces/ns/name//dir//", base,
                    "hf://spaces/ns/name/dir/");
    CheckNormalized("hf://models/ns/name/a.usd?revision=main#frag", base,
                    "hf://models/ns/name/a.usd");
    CheckNormalized("hf://datasets/ns/name/dir/?revision=v1.0", base,
                    "hf://datasets/ns/name/dir/?revision=v1.0");
    CheckNormalized("hf://datasets/ns/name?revision=refs%2Fpr%2F3", base,
                    "hf://datasets/ns/name/?revision=refs/pr/3");
    CheckNormalized("hf://datasets/ns/name?revision=refs/pr/3", base,
                    "hf://datasets/ns/name/?revision=refs/pr/3");
    // The Hub tools' spellings: '@' pins, and a model has no type.
    CheckNormalized("hf://datasets/ns/name@v1/a.usd", base,
                    "hf://datasets/ns/name/a.usd?revision=v1");
    CheckNormalized("hf://datasets/ns/name@refs/pr/3/a.usd", base,
                    "hf://datasets/ns/name/a.usd?revision=refs/pr/3");
    CheckNormalized("hf://datasets/ns/name@feature%2Fx/a.usd", base,
                    "hf://datasets/ns/name/a.usd?revision=feature/x");
    CheckNormalized("hf://Ns/Name/a.bin", base, "hf://models/Ns/Name/a.bin");
    CheckNormalized("hf://ns/name@v2", base,
                    "hf://models/ns/name/?revision=v2");
    CheckNormalized("hf://datasets/ns", base, invalid);
    CheckNormalized("hf://dataset/ns/name", base, invalid);
    CheckNormalized("hf:///ns/name", base, invalid);
    CheckNormalized("hf://datasets/ns/name/a?versionId=1", base, invalid);
    CheckNormalized("hf://datasets/ns/name/a?revision=", base, invalid);
    CheckNormalized("hf://datasets/ns/name/a?revision=a%20b", base, invalid);
    CheckNormalized("hf://datasets/ns/name@v1/a?revision=v2", base, invalid);
    CheckNormalized("hf://datasets/ns/name@/a", base, invalid);

    // The Hub's web addresses, as pasted from a browser.
    const std::string root = "hf://datasets/ns/name/";
    CheckNormalized("https://huggingface.co/datasets/ns/name", base, root);
    CheckNormalized("https://huggingface.co/datasets/ns/name/", base, root);
    CheckNormalized("HTTPS://WWW.HuggingFace.co/datasets/ns/name", base, root);
    CheckNormalized("http://hf.co/datasets/ns/name", base, root);
    CheckNormalized("https://huggingface.co/datasets/ns/name/tree/main", base,
                    root);
    CheckNormalized("https://huggingface.co/datasets/ns/name/tree/main/a/b",
                    base, root + "a/b/");
    CheckNormalized("https://huggingface.co/datasets/ns/name/tree/v1.0/a", base,
                    root + "a/?revision=v1.0");
    CheckNormalized(
        "https://huggingface.co/datasets/ns/name/blob/main/a/rig.usda#L10",
        base, root + "a/rig.usda");
    CheckNormalized("https://huggingface.co/datasets/ns/name/resolve/main/"
                    "a/rig.usda?download=true",
                    base, root + "a/rig.usda");
    CheckNormalized(
        "https://huggingface.co/datasets/ns/name/resolve/0123abc/rig.usd", base,
        root + "rig.usd?revision=0123abc");
    CheckNormalized(
        "https://huggingface.co/datasets/ns/name/tree/refs%2Fpr%2F1/a", base,
        root + "a/?revision=refs/pr/1");
    CheckNormalized(
        "https://huggingface.co/datasets/ns/name/blob/refs/pr/1/a.usd", base,
        root + "a.usd?revision=refs/pr/1");
    CheckNormalized("https://huggingface.co/datasets/ns/name/blob/refs/"
                    "convert/parquet/a.usd",
                    base, root + "a.usd?revision=refs/convert/parquet");
    CheckNormalized("https://huggingface.co/datasets/ns/name/blob/a%20b/x",
                    base, invalid);
    CheckNormalized("https://huggingface.co/Ns/Name/blob/main/config.json",
                    base, "hf://models/Ns/Name/config.json");
    CheckNormalized("https://huggingface.co/spaces/ns/name/tree/main", base,
                    "hf://spaces/ns/name/");
    // The SDK's spelling: the path follows the repository, the pin is a
    // query.
    CheckNormalized("https://huggingface.co/ns/name/config.json?revision=v2",
                    base, "hf://models/ns/name/config.json?revision=v2");
    CheckNormalized("https://huggingface.co/datasets/ns/name/my%20dir/", base,
                    root + "my%20dir/");
    // Pages of the site that name no repository stay plain https.
    CheckNormalized("https://huggingface.co/api/datasets/ns/name", base,
                    "https://huggingface.co/api/datasets/ns/name");
    CheckNormalized("https://huggingface.co/datasets", base,
                    "https://huggingface.co/datasets");
    CheckNormalized("https://huggingface.co/datasets/ns", base,
                    "https://huggingface.co/datasets/ns");
    CheckNormalized("https://huggingface.co/docs/hub/index", base,
                    "https://huggingface.co/docs/hub/index");
    CheckNormalized("https://huggingface.co/gpt2", base,
                    "https://huggingface.co/gpt2");
    CheckNormalized("https://huggingface.co", base, "https://huggingface.co/");
    CheckNormalized("https://user@huggingface.co/ns/name", base,
                    "https://user@huggingface.co/ns/name");
    CheckNormalized("https://huggingface.co:8443/ns/name", base,
                    "https://huggingface.co:8443/ns/name");
    CheckNormalized("https://nothuggingface.co/ns/name", base,
                    "https://nothuggingface.co/ns/name");
}

void
TestNormalize()
{
    TestNormalizeHub();
#if defined(_WIN32)
    const std::string base = "c:\\Base Dir";
    CheckNormalized("C:\\x\\y.usda", base, "file:///C:/x/y.usda");
    CheckNormalized("d:/x/y.usda", base, "file:///D:/x/y.usda");
    CheckNormalized("c:\\a/.\\b\\..\\c//d.usd", base, "file:///C:/a/c/d.usd");
    CheckNormalized("C:\\..\\..\\x", base, "file:///C:/x");
    CheckNormalized("C:\\my dir\\caf\xc3\xa9.usda", base,
                    "file:///C:/my%20dir/caf%C3%A9.usda");
    CheckNormalized("C:\\a\\100%.usd", base, "file:///C:/a/100%25.usd");
    CheckNormalized("C:\\a#b?c&d+e.usd", base,
                    "file:///C:/a%23b%3Fc%26d%2Be.usd");
    CheckNormalized("C:\\dir\\", base, "file:///C:/dir/");
    CheckNormalized("C:\\dir\\.", base, "file:///C:/dir/");
    CheckNormalized("C:\\dir\\sub\\..", base, "file:///C:/dir/");
    CheckNormalized("C:\\dir", base, "file:///C:/dir");
    CheckNormalized("c:\\", base, "file:///C:/");
    CheckNormalized("c:", base, "file:///C:/Base%20Dir/");
    CheckNormalized("rel\\f.usda", base, "file:///C:/Base%20Dir/rel/f.usda");
    CheckNormalized(".\\f.usda", base, "file:///C:/Base%20Dir/f.usda");
    CheckNormalized("..\\f.usda", base, "file:///C:/f.usda");
    CheckNormalized("\\rooted\\f.usda", base, "file:///C:/rooted/f.usda");
    CheckNormalized("c:f.usda", base, "file:///C:/Base%20Dir/f.usda");
    CheckNormalized("D:f.usda", base, "file:///D:/f.usda");
    CheckNormalized("\\\\?\\c:\\x\\y.usda", base, "file:///C:/x/y.usda");

    CheckNormalized("file:///c:/x/y.usda", base, "file:///C:/x/y.usda");
    CheckNormalized("FILE:/c:/x/y.usda", base, "file:///C:/x/y.usda");
    CheckNormalized("file://localhost/C:/my%20dir/a%20b.usd", base,
                    "file:///C:/my%20dir/a%20b.usd");
    CheckNormalized("file:///C:/my dir/caf\xc3\xa9.usd", base,
                    "file:///C:/my%20dir/caf%C3%A9.usd");
    CheckNormalized("file:///C:/a/../b/./c/", base, "file:///C:/b/c/");
    CheckNormalized("file:///C:/100%.usd", base, "file:///C:/100%25.usd");
    CheckNormalized("file:///C:/100%25.usd", base, "file:///C:/100%25.usd");
    CheckNormalized("file:///C:/a%5Cb.usd", base, "file:///C:/a/b.usd");
    CheckNormalized("file:///C:", base, "file:///C:/");
    CheckNormalized("file:///C:/a.usd#frag", base, "file:///C:/a.usd");

    const std::string unavailable =
        "<status " + std::to_string(static_cast<int>(OVRIG_UNAVAILABLE)) + ">";
    CheckNormalized("\\\\server\\share\\x.usda", base, unavailable);
    CheckNormalized("//server/share/x.usda", base, unavailable);
    CheckNormalized("\\\\?\\UNC\\server\\share\\x.usda", base, unavailable);
    CheckNormalized("file://server/share/x.usda", base, unavailable);
    CheckNormalized("file:////server/share/x.usda", base, unavailable);
    Check(ovrig_storage_last_error().size > 0, "a refusal leaves a message");
#else
    const std::string base = "/base dir";
    CheckNormalized("/x/y.usda", base, "file:///x/y.usda");
    CheckNormalized("/a/./b/../c//d.usd", base, "file:///a/c/d.usd");
    CheckNormalized("/my dir/caf\xc3\xa9.usda", base,
                    "file:///my%20dir/caf%C3%A9.usda");
    CheckNormalized("/dir/", base, "file:///dir/");
    CheckNormalized("/", base, "file:///");
    CheckNormalized("rel/f.usda", base, "file:///base%20dir/rel/f.usda");
    CheckNormalized("../f.usda", base, "file:///f.usda");
    CheckNormalized("file:///x/y%20z.usda", base, "file:///x/y%20z.usda");
    CheckNormalized("file://localhost/x/../y", base, "file:///y");
    CheckNormalized(
        "file://server/share/x.usda", base,
        "<status " + std::to_string(static_cast<int>(OVRIG_UNAVAILABLE)) + ">");
#endif
    const std::string invalid =
        "<status " + std::to_string(static_cast<int>(OVRIG_INVALID_ARGUMENT)) +
        ">";
    CheckNormalized("HTTPS://Raw.GitHubUserContent.com/A/B.md?x=Y#f", base,
                    "https://raw.githubusercontent.com/A/B.md?x=Y#f");
    CheckNormalized("https://Host", base, "https://host/");
    CheckNormalized("https://User:Pw@Host:8443/a b", base,
                    "https://User:Pw@host:8443/a b");
    CheckNormalized("S3://Bucket/Key.usd", base, "s3://Bucket/Key.usd");
    CheckNormalized("gs://bucket", base, "gs://bucket/");
    CheckNormalized("", base, invalid);
    CheckNormalized(std::string("a\0b", 3), base, invalid);
    CheckNormalized("https:///nohost", base, invalid);
    CheckNormalized("rel.usda", "not/absolute", invalid);

    // With no base, a relative path resolves against the working directory.
    const std::string here = Utf8(fs::current_path() / "x y.usda");
    Check(Normalize("x y.usda") == Normalize(here),
          "an empty base is the working directory");

    char small[4];
    size_t size = 0;
    Check(ovrig_storage_normalize(Str("https://host/abc"), Str(base), small,
                                  sizeof small,
                                  &size) == OVRIG_INVALID_ARGUMENT &&
              size == 16,
          "a short buffer reports the size it needs");
}

ovrig_storage_t *
Create(const fs::path &scratch, const std::string &pluginDir,
       const fs::path &authDir, ovrig_status_t expect = OVRIG_OK)
{
    const std::string cache = Utf8(scratch / "cache" / "content");
    const std::string state = Utf8(scratch / "cache" / "state");
    const std::string auth = Utf8(authDir);
    ovrig_storage_desc_t desc = {};
    desc.abi_version = OVRIG_ABI_VERSION;
    desc.plugin_dir = Str(pluginDir);
    desc.cache_dir = Str(cache);
    desc.state_dir = Str(state);
    desc.auth_dir = Str(auth);
    ovrig_storage_t *storage = nullptr;
    const ovrig_status_t status = ovrig_storage_create(&desc, &storage);
    if (status != expect) {
        std::fprintf(stderr, "FAIL: create gave %d (%s)\n",
                     static_cast<int>(status),
                     Text(ovrig_storage_last_error()).c_str());
        ++gFailures;
    }
    return storage;
}

bool
BackendAvailable(const ovrig_storage_t *storage, const char *name,
                 std::string *message = nullptr)
{
    for (uint32_t i = 0; i < ovrig_storage_backend_count(storage); ++i) {
        ovrig_storage_backend_t backend = {};
        if (ovrig_storage_backend(storage, i, &backend) == OVRIG_OK &&
            Text(backend.name) == name) {
            if (message) {
                *message = Text(backend.message);
            }
            return backend.available;
        }
    }
    return false;
}

void
TestFiles(ovrig_storage_t *storage, const fs::path &scratch)
{
    // A directory and a file name with a space and a non-ASCII letter.
    const fs::path data = scratch / fs::u8path("data dir \xc3\xa9");
    fs::create_directories(data / "Zeta");
    WriteFile(data / "b.txt", "b");
    WriteFile(data / "A.txt", "aa");
    const fs::path source = scratch / "source.usda";
    WriteFile(source, "#usda 1.0\n");
    const fs::path target =
        data / "sub new" / fs::u8path("caf\xc3\xa9 rig.usda");

    // A native path with backslashes and, on Windows, a lower-case drive.
    std::string native = Utf8(target);
#if defined(_WIN32)
    native[0] = static_cast<char>(std::tolower(native[0]));
#endif
    const std::string address = Normalize(native);
    Check(address.rfind("file:///", 0) == 0 &&
              address.find(
                  "data%20dir%20%C3%A9/sub%20new/caf%C3%A9%20rig.usda") !=
                  std::string::npos,
          "the address is percent-encoded");

    Stat missing = StatOf(storage, native);
    Check(missing.status == OVRIG_OK && !missing.exists && missing.writable,
          "stat of a missing file succeeds, absent and writable");

    const Stat put = Put(storage, native, source, "", true);
    Check(put.status == OVRIG_OK && put.exists && !put.etag.empty() &&
              put.size == 10 && put.address == address,
          "put creates the file and its parent directory");
    Check(ReadFile(target) == "#usda 1.0\n", "the bytes landed");

    // The same file by its URL.
    const Stat stat = StatOf(storage, address);
    Check(stat.status == OVRIG_OK && stat.exists && !stat.isDirectory &&
              stat.size == 10 && stat.etag == put.etag && stat.writable &&
              stat.hasModified && stat.address == address,
          "stat by URL matches the put");
    const Stat directory = StatOf(storage, Utf8(data));
    Check(directory.status == OVRIG_OK && directory.exists &&
              directory.isDirectory,
          "stat of a directory");

    // A relative path resolves against the working directory.
    const fs::path before = fs::current_path();
    fs::current_path(data);
    const Stat relative = StatOf(storage, "sub new/caf\xc3\xa9 rig.usda");
    const Stat dotted =
        StatOf(storage, "./Zeta/../sub new/./caf\xc3\xa9 rig.usda");
    fs::current_path(before);
    Check(relative.status == OVRIG_OK && relative.exists &&
              relative.address == address && dotted.address == address &&
              dotted.exists,
          "stat by relative path");

    // List: directories first, then names without regard to case.
    ovrig_storage_request_t *list = nullptr;
    Check(ovrig_storage_list(storage, Str(Utf8(data)), &list) == OVRIG_OK,
          "list is queued");
    Check(ovrig_storage_request_entry_count(list) == 0 ||
              ovrig_storage_request_status(list) != OVRIG_PENDING,
          "a pending request shows no entries");
    Check(Wait(list) == OVRIG_OK, "list succeeds");
    std::vector<std::string> names;
    for (uint32_t i = 0; i < ovrig_storage_request_entry_count(list); ++i) {
        ovrig_storage_entry_t entry = {};
        Check(ovrig_storage_request_entry(list, i, &entry) == OVRIG_OK,
              "entry");
        names.push_back(Text(entry.name) + (entry.is_directory ? "/" : ""));
        if (Text(entry.name) == "sub new") {
            Check(Text(entry.address) ==
                      Normalize(Utf8(data / "sub new")) + "/",
                  "a directory entry's address ends in a slash");
        }
        if (Text(entry.name) == "A.txt") {
            Check(entry.has_size && entry.size == 2 && entry.has_modified,
                  "a file entry has its size and time");
        }
    }
    Check(names ==
              std::vector<std::string>{"sub new/", "Zeta/", "A.txt", "b.txt"},
          "list order: directories, then names ignoring case");
    ovrig_storage_entry_t none = {};
    Check(ovrig_storage_request_entry(list, 99, &none) == OVRIG_NOT_FOUND,
          "an entry index out of range is refused");
    ovrig_storage_request_release(list);

    // Fetch: the file itself, with the etag it had.
    ovrig_storage_request_t *fetch = nullptr;
    Check(ovrig_storage_fetch(storage, Str(address), &fetch) == OVRIG_OK,
          "fetch is queued");
    Check(Wait(fetch) == OVRIG_OK, "fetch succeeds");
    const std::string localPath = Text(ovrig_storage_request_local_path(fetch));
    std::error_code code;
    Check(fs::equivalent(fs::u8path(localPath), target, code),
          "fetch of a local address returns the file itself");
    Check(ovrig_storage_request_local_path(fetch).data[localPath.size()] == 0,
          "the local path is NUL-terminated");
    ovrig_storage_info_t fetched = {};
    Check(ovrig_storage_request_info(fetch, &fetched) == OVRIG_OK &&
              Text(fetched.etag) == put.etag && fetched.writable,
          "fetch reports the etag and writability");
    Check(Text(ovrig_storage_request_address(fetch)) == address,
          "a request knows its normalised address");
    ovrig_storage_request_release(fetch);

    // Preconditions.
    WriteFile(source, "#usda 1.0\n# second\n");
    const Stat stale = Put(storage, address, source, "size:1,mtime:1", false);
    Check(stale.status == OVRIG_ERROR &&
              stale.detail == OVRIG_STORAGE_PRECONDITION_FAILED &&
              !stale.message.empty(),
          "a stale etag is a precondition failure");
    const Stat exists = Put(storage, address, source, "", true);
    Check(exists.status == OVRIG_ERROR &&
              exists.detail == OVRIG_STORAGE_ALREADY_EXISTS,
          "no_overwrite on an existing file is refused");
    Check(ReadFile(target) == "#usda 1.0\n", "refused puts change nothing");
    const Stat matched = Put(storage, address, source, put.etag, false);
    Check(matched.status == OVRIG_OK && matched.etag != put.etag &&
              matched.size == 19,
          "the current etag lets the put through");
    Check(ReadFile(target) == "#usda 1.0\n# second\n", "the new bytes landed");
    const Stat again = Put(storage, address, source, put.etag, false);
    Check(again.detail == OVRIG_STORAGE_PRECONDITION_FAILED,
          "the old etag is stale after the put");

    ovrig_storage_request_t *request = nullptr;
    const std::string local = Utf8(source);
    Check(ovrig_storage_put(storage, Str(address), Str(local), Str(put.etag),
                            true, &request) == OVRIG_INVALID_ARGUMENT &&
              !request,
          "both preconditions at once are refused");
    const Stat unreadable =
        Put(storage, address, scratch / "no such file", "", false);
    Check(unreadable.status == OVRIG_ERROR &&
              unreadable.detail == OVRIG_STORAGE_LOCAL_IO,
          "a put whose local file is missing fails as local I/O");

    const Stat fetchMissing = [&] {
        ovrig_storage_request_t *r = nullptr;
        ovrig_storage_fetch(storage, Str(Utf8(data / "nothing.usda")), &r);
        return Finish(r);
    }();
    Check(fetchMissing.status == OVRIG_NOT_FOUND &&
              fetchMissing.detail == OVRIG_STORAGE_NOT_FOUND,
          "fetch of a missing file is not found");

#if defined(_WIN32)
    Check(ovrig_storage_stat(storage, Str("\\\\server\\share\\a.usda"),
                             &request) == OVRIG_UNAVAILABLE,
          "a UNC path is refused when the request is made");
    // A drive root holds files nobody may stat; the listing still answers.
    ovrig_storage_request_t *drive = nullptr;
    const std::string root = native.substr(0, 3);
    Check(ovrig_storage_list(storage, Str(root), &drive) == OVRIG_OK &&
              Wait(drive) == OVRIG_OK &&
              ovrig_storage_request_entry_count(drive) > 0,
          "a drive root lists");
    ovrig_storage_request_release(drive);
#endif

    // Roots: the local ones come first.
    ovrig_storage_request_t *roots = nullptr;
    Check(ovrig_storage_roots(storage, &roots) == OVRIG_OK &&
              Wait(roots) == OVRIG_OK &&
              ovrig_storage_request_root_count(roots) > 0,
          "roots answers");
    ovrig_storage_root_t first = {};
    Check(ovrig_storage_request_root(roots, 0, &first) == OVRIG_OK &&
              first.local && first.writable && first.listable &&
              !first.hidden && Text(first.backend) == "file" &&
              Text(first.address).rfind("file:///", 0) == 0 &&
              first.name.size > 0,
          "the first root is a local drive");
    bool found = false;
    for (uint32_t i = 0; i < ovrig_storage_request_root_count(roots); ++i) {
        ovrig_storage_root_t root = {};
        ovrig_storage_request_root(roots, i, &root);
        found = found || address.rfind(Text(root.address), 0) == 0;
    }
    Check(found, "the scratch directory's drive is a root");
    ovrig_storage_request_release(roots);
}

void
TestCancelAndRelease(ovrig_storage_t *storage, const fs::path &scratch)
{
    const std::string data = Utf8(scratch / fs::u8path("data dir \xc3\xa9"));

    // Cancelled before the dispatcher starts it, or finished first.
    int cancelled = 0;
    for (int i = 0; i < 64; ++i) {
        ovrig_storage_request_t *request = nullptr;
        ovrig_storage_list(storage, Str(data), &request);
        ovrig_storage_request_cancel(request);
        const ovrig_status_t status = Wait(request);
        const ovrig_storage_detail_t detail =
            ovrig_storage_request_detail(request);
        Check(status == OVRIG_OK ||
                  (status == OVRIG_ERROR && detail == OVRIG_STORAGE_CANCELLED),
              "a cancelled request finishes, cancelled or done");
        cancelled += detail == OVRIG_STORAGE_CANCELLED;
        ovrig_storage_request_cancel(request); // after the end: no effect
        Check(ovrig_storage_request_status(request) == status,
              "a finished request keeps its outcome");
        ovrig_storage_request_release(request);
    }
    Check(cancelled > 0, "cancel stops a request that has not run");
    std::printf("cancel: %d of 64 stopped before they ran\n", cancelled);

    // Released while pending: nothing is read back, nothing leaks into a
    // later request.
    for (int i = 0; i < 200; ++i) {
        ovrig_storage_request_t *request = nullptr;
        switch (i % 4) {
        case 0:
            ovrig_storage_stat(storage, Str(data), &request);
            break;
        case 1:
            ovrig_storage_list(storage, Str(data), &request);
            break;
        case 2:
            ovrig_storage_fetch(storage, Str(data + "/A.txt"), &request);
            break;
        default:
            ovrig_storage_roots(storage, &request);
            break;
        }
        if (i % 8 >= 4) {
            ovrig_storage_request_cancel(request);
        }
        ovrig_storage_request_release(request);
    }

    // A released put still lands.
    const fs::path source = scratch / "source.usda";
    const fs::path late = fs::u8path(data) / "late.usda";
    ovrig_storage_request_t *put = nullptr;
    const std::string local = Utf8(source);
    ovrig_storage_put(storage, Str(Utf8(late)), Str(local), Str(""), false,
                      &put);
    ovrig_storage_request_release(put);
    bool landed = false;
    for (int i = 0; i < 5000 && !landed; ++i) {
        landed = StatOf(storage, Utf8(late)).exists;
    }
    Check(landed, "a put released while pending still lands");

    // Many requests polled together: each result is whole when published.
    std::vector<ovrig_storage_request_t *> requests(256, nullptr);
    for (ovrig_storage_request_t *&request : requests) {
        ovrig_storage_stat(storage, Str(data + "/A.txt"), &request);
    }
    size_t done = 0;
    for (int spin = 0; spin < 60000 && done < requests.size(); ++spin) {
        done = 0;
        for (ovrig_storage_request_t *request : requests) {
            done += ovrig_storage_request_status(request) != OVRIG_PENDING;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    bool whole = done == requests.size();
    for (ovrig_storage_request_t *request : requests) {
        ovrig_storage_info_t info = {};
        whole = whole &&
                ovrig_storage_request_info(request, &info) == OVRIG_OK &&
                info.exists && info.size == 2 && info.etag.size > 0;
        ovrig_storage_request_release(request);
    }
    Check(whole, "256 requests polled together all publish whole results");
}

void
TestDestroyWithPending(const fs::path &scratch, const fs::path &auth)
{
    ovrig_storage_t *storage = Create(scratch, "", auth);
    if (!storage) {
        return;
    }
    const std::string data = Utf8(scratch / fs::u8path("data dir \xc3\xa9"));
    std::vector<ovrig_storage_request_t *> requests(64, nullptr);
    for (ovrig_storage_request_t *&request : requests) {
        ovrig_storage_list(storage, Str(data), &request);
    }
    ovrig_storage_destroy(storage);
    for (ovrig_storage_request_t *request : requests) {
        const ovrig_status_t status = Wait(request);
        const ovrig_storage_detail_t detail =
            ovrig_storage_request_detail(request);
        Check(status == OVRIG_OK || (status == OVRIG_ERROR &&
                                     (detail == OVRIG_STORAGE_SHUT_DOWN ||
                                      detail == OVRIG_STORAGE_CANCELLED)),
              "a request outlives its storage and ends");
        ovrig_storage_request_cancel(request);
        ovrig_storage_request_release(request);
    }
}

void
TestMissingPlugins(const fs::path &scratch, const fs::path &auth)
{
    const fs::path empty = scratch / "no plugins";
    fs::create_directories(empty);
    ovrig_storage_t *storage = Create(scratch, Utf8(empty), auth);
    if (!storage) {
        return;
    }
    std::string message;
    Check(BackendAvailable(storage, "file"), "file needs no plugin");
    Check(!BackendAvailable(storage, "http", &message) && !message.empty(),
          "a plugin that does not load is reported with the reason");
    Check(!BackendAvailable(storage, "core") &&
              !BackendAvailable(storage, "s3"),
          "every missing plugin is reported");
    const std::string data = Utf8(scratch / fs::u8path("data dir \xc3\xa9"));
    const Stat local = StatOf(storage, data + "/A.txt");
    Check(local.status == OVRIG_OK && local.exists && local.size == 2,
          "local files work without plugins");
    const Stat remote = StatOf(storage, "https://example.invalid/a.usda");
    Check(remote.status == OVRIG_UNAVAILABLE &&
              remote.detail == OVRIG_STORAGE_NO_ROUTE,
          "an address no backend serves has no route");
    ovrig_storage_destroy(storage);
}

void
TestNetwork(ovrig_storage_t *storage, const fs::path &scratch)
{
    const std::string url = "https://raw.githubusercontent.com/"
                            "NVIDIA-Omniverse/ovstorage/v0.4.0/VERSION.md";
    const Stat stat = StatOf(storage, url);
    Check(stat.status == OVRIG_OK && stat.exists && stat.size > 0 &&
              !stat.etag.empty() && !stat.writable,
          "https stat: present, with an etag, read-only");
    std::printf("https stat: size %llu etag %s\n",
                static_cast<unsigned long long>(stat.size), stat.etag.c_str());

    ovrig_storage_request_t *fetch = nullptr;
    ovrig_storage_fetch(storage, Str(url), &fetch);
    Check(Wait(fetch) == OVRIG_OK, "https fetch succeeds");
    const std::string path = Text(ovrig_storage_request_local_path(fetch));
    const std::string cache = Utf8(scratch / "cache" / "content");
    Check(path.compare(0, cache.size(), cache) == 0,
          "a remote fetch lands in the cache directory");
    const std::string bytes = ReadFile(fs::u8path(path));
    Check(bytes.size() == stat.size && bytes.rfind("# Source snapshot", 0) == 0,
          "the cached file holds the object's bytes");
    ovrig_storage_info_t info = {};
    Check(ovrig_storage_request_info(fetch, &info) == OVRIG_OK &&
              Text(info.etag) == stat.etag && !info.writable,
          "https fetch reports the etag, read-only");
    std::printf("https fetch: %s (%zu bytes)\n", path.c_str(), bytes.size());
    ovrig_storage_request_release(fetch);

    ovrig_storage_request_t *list = nullptr;
    ovrig_storage_list(storage, Str("https://raw.githubusercontent.com/"),
                       &list);
    Check(Wait(list) == OVRIG_UNAVAILABLE &&
              ovrig_storage_request_detail(list) == OVRIG_STORAGE_UNSUPPORTED,
          "https cannot list");
    ovrig_storage_request_release(list);

    const Stat put = Put(storage, url, scratch / "source.usda", "", false);
    Check(put.status == OVRIG_UNAVAILABLE &&
              put.detail == OVRIG_STORAGE_UNSUPPORTED,
          "https cannot be written");
    const Stat missing = StatOf(storage, url + ".nope");
    Check(missing.status == OVRIG_OK && !missing.exists && !missing.writable,
          "https stat of a missing object: absent, read-only");

    // A remote fetch that is cancelled at once ends either way.
    ovrig_storage_request_t *cancelled = nullptr;
    ovrig_storage_fetch(storage, Str(url + "?again"), &cancelled);
    ovrig_storage_request_cancel(cancelled);
    Check(Wait(cancelled) != OVRIG_PENDING, "a cancelled remote fetch ends");
    ovrig_storage_request_release(cancelled);

    ovrig_storage_request_t *roots = nullptr;
    ovrig_storage_roots(storage, &roots);
    Check(Wait(roots) == OVRIG_OK, "roots answers");
    bool found = false;
    for (uint32_t i = 0; i < ovrig_storage_request_root_count(roots); ++i) {
        ovrig_storage_root_t root = {};
        ovrig_storage_request_root(roots, i, &root);
        std::printf(
            "root %s '%s' %s%s%s%s%s\n", Text(root.address).c_str(),
            Text(root.name).c_str(), Text(root.backend).c_str(),
            root.local ? " local" : "", root.writable ? " writable" : "",
            root.listable ? " listable" : "", root.hidden ? " hidden" : "");
        if (Text(root.address) == "https://raw.githubusercontent.com/") {
            found = !root.local && !root.writable && !root.listable &&
                    Text(root.backend) == "http" &&
                    Text(root.name) == "raw.githubusercontent.com";
        }
    }
    Check(found, "the host that was read is now a root");
    ovrig_storage_request_release(roots);
}

struct Listing {
    ovrig_status_t status = OVRIG_PENDING;
    ovrig_storage_detail_t detail = OVRIG_STORAGE_DETAIL_NONE;
    std::vector<std::string> names;     // directories end in '/'
    std::vector<std::string> addresses; // as the entries give them
    std::vector<uint64_t> sizes;
};

Listing
ListOf(ovrig_storage_t *storage, const std::string &address)
{
    Listing result;
    ovrig_storage_request_t *list = nullptr;
    if (ovrig_storage_list(storage, Str(address), &list) != OVRIG_OK) {
        result.status = OVRIG_ERROR;
        return result;
    }
    result.status = Wait(list);
    result.detail = ovrig_storage_request_detail(list);
    for (uint32_t i = 0; i < ovrig_storage_request_entry_count(list); ++i) {
        ovrig_storage_entry_t entry = {};
        ovrig_storage_request_entry(list, i, &entry);
        result.names.push_back(Text(entry.name) +
                               (entry.is_directory ? "/" : ""));
        result.addresses.push_back(Text(entry.address));
        result.sizes.push_back(entry.has_size ? entry.size : 0);
    }
    ovrig_storage_request_release(list);
    return result;
}

size_t
IndexOf(const std::vector<std::string> &names, const std::string &name)
{
    for (size_t i = 0; i < names.size(); ++i) {
        if (names[i] == name) {
            return i;
        }
    }
    return names.size();
}

// A small public dataset: two directories, three plain files at its root
// and one LFS-backed USD file. The pinned commit never changes.
void
TestHub(ovrig_storage_t *storage, const fs::path &scratch)
{
    const std::string web = "https://huggingface.co/datasets/lerobot/"
                            "openarm-usd";
    const std::string root = "hf://datasets/lerobot/openarm-usd/";
    const std::string commit = "c906674fed2533b0b91e91faa2c617f52506b8d4";
    const std::string usd =
        "openarm_bimanual/simready_usd/openarm_bimanual.usd";

    // The run is anonymous whatever the machine holds: no token in the
    // environment, and a Hub home that has no token file.
    const fs::path home = scratch / "hf home";
    fs::create_directories(home);
    SetEnvironment("HF_TOKEN", "");
    SetEnvironment("HF_TOKEN_PATH", "");
    SetEnvironment("HF_HOME", Utf8(home));

    const Stat repo = StatOf(storage, web);
    Check(repo.status == OVRIG_OK && repo.exists && repo.isDirectory &&
              !repo.writable && repo.address == root,
          "hub stat of a pasted repository URL: a read-only directory");

    const Listing top = ListOf(storage, web + "/tree/main");
    const size_t directory = IndexOf(top.names, "openarm_bimanual/");
    const size_t readme = IndexOf(top.names, "README.md");
    Check(top.status == OVRIG_OK && directory < readme &&
              readme < top.names.size(),
          "hub list: directories first, then files");
    if (readme < top.names.size() && directory < top.names.size()) {
        Check(top.addresses[readme] == root + "README.md" &&
                  top.addresses[directory] == root + "openarm_bimanual/" &&
                  top.sizes[readme] > 0,
              "hub entries carry canonical addresses and sizes");
    }
    std::printf("hub list: %zu entries\n", top.names.size());

    const Listing pinned = ListOf(storage, root + "?revision=" + commit);
    Check(pinned.status == OVRIG_OK &&
              pinned.names == std::vector<std::string>{"openarm_bimanual/",
                                                       "scripts/",
                                                       ".gitattributes",
                                                       "LICENSE", "README.md"},
          "hub list at a commit: the tree of that commit, in order");
    Check(pinned.addresses.size() == 5 &&
              pinned.addresses[0] ==
                  root + "openarm_bimanual/?revision=" + commit &&
              pinned.addresses[4] == root + "README.md?revision=" + commit,
          "a pinned listing pins its children");

    const Stat file =
        StatOf(storage, web + "/blob/" + commit + "/README.md#L3");
    Check(file.status == OVRIG_OK && file.exists && !file.isDirectory &&
              file.size == 3306 && !file.etag.empty() && !file.writable &&
              file.address == root + "README.md?revision=" + commit,
          "hub stat of a pasted file URL at a commit");
    const Stat missing = StatOf(storage, root + "no such file.usd");
    Check(missing.status == OVRIG_OK && !missing.exists && !missing.writable,
          "hub stat of a missing file: absent, read-only");

    ovrig_storage_request_t *fetch = nullptr;
    ovrig_storage_fetch(
        storage, Str(web + "/resolve/" + commit + "/README.md?download=true"),
        &fetch);
    Check(Wait(fetch) == OVRIG_OK, "hub fetch succeeds");
    std::string path = Text(ovrig_storage_request_local_path(fetch));
    const std::string cache = Utf8(scratch / "cache" / "content");
    ovrig_storage_info_t info = {};
    Check(path.compare(0, cache.size(), cache) == 0 &&
              ReadFile(fs::u8path(path)).size() == file.size &&
              ovrig_storage_request_info(fetch, &info) == OVRIG_OK &&
              Text(info.etag) == file.etag && !info.writable,
          "hub fetch: the bytes in the cache, the etag of the stat");
    ovrig_storage_request_release(fetch);

    // An LFS-backed file comes from the Hub's CDN behind a redirect.
    const Stat large = StatOf(storage, root + usd + "?revision=" + commit);
    ovrig_storage_fetch(storage, Str(root + usd + "?revision=" + commit),
                        &fetch);
    Check(Wait(fetch) == OVRIG_OK, "hub fetch of an LFS file succeeds");
    path = Text(ovrig_storage_request_local_path(fetch));
    const std::string bytes = ReadFile(fs::u8path(path));
    Check(large.status == OVRIG_OK && large.size == 6204068 &&
              bytes.size() == large.size && bytes.rfind("PXR-USDC", 0) == 0,
          "the cached LFS file is the USD layer");
    std::printf("hub fetch: %s (%zu bytes)\n", path.c_str(), bytes.size());
    ovrig_storage_request_release(fetch);

    const Stat put =
        Put(storage, root + "new.usda", scratch / "source.usda", "", false);
    Check(put.status == OVRIG_UNAVAILABLE &&
              put.detail == OVRIG_STORAGE_UNSUPPORTED,
          "the Hub cannot be written");

    // A token the Hub refuses, found after the repository was connected:
    // the next request reconnects with it and reports what to do. Without
    // it the repository reads again, in the same storage.
    const std::string refused = "hf_ovrigTestTokenTheHubWillRefuse0000";
    WriteFile(home / "token", refused + "\n");
    const Stat denied = StatOf(storage, root + "README.md");
    Check(denied.status == OVRIG_ERROR &&
              denied.detail == OVRIG_STORAGE_AUTH_REQUIRED &&
              denied.message.find("token file") != std::string::npos &&
              denied.message.find("HF_TOKEN") != std::string::npos &&
              denied.message.find("hf auth login") != std::string::npos &&
              denied.message.find(refused) == std::string::npos,
          "a refused token is AUTH_REQUIRED, with the remedy and no token");
    std::printf("hub refused token: %s\n", denied.message.c_str());
    fs::remove(home / "token");
    const Stat again = StatOf(storage, root + "README.md");
    Check(again.status == OVRIG_OK && again.exists && again.size == 3306,
          "the repository reads again once the token is gone");

    // A repository that does not exist looks like a private one to an
    // anonymous reader: the Hub answers both with 401.
    const std::string nowhere = "hf://datasets/ovrig-test-no-such-namespace/"
                                "no-such-repository/";
    const Stat absent = StatOf(storage, nowhere + "a.usda");
    Check(absent.status == OVRIG_ERROR &&
              absent.detail == OVRIG_STORAGE_AUTH_REQUIRED &&
              absent.message.find("HF_TOKEN") != std::string::npos &&
              absent.message.find(
                  "ovrig-test-no-such-namespace/no-such-repository") !=
                  std::string::npos,
          "an unreadable repository is AUTH_REQUIRED and says what to do");
    std::printf("hub unreadable: %s\n", absent.message.c_str());

    ovrig_storage_request_t *roots = nullptr;
    ovrig_storage_roots(storage, &roots);
    Check(Wait(roots) == OVRIG_OK, "roots answers");
    bool found = false;
    bool unreadableHidden = true;
    for (uint32_t i = 0; i < ovrig_storage_request_root_count(roots); ++i) {
        ovrig_storage_root_t entry = {};
        ovrig_storage_request_root(roots, i, &entry);
        if (Text(entry.address) == root) {
            std::printf("hub root: %s '%s' %s\n", Text(entry.address).c_str(),
                        Text(entry.name).c_str(), Text(entry.backend).c_str());
            found = !entry.local && !entry.writable && entry.listable &&
                    !entry.hidden && Text(entry.backend) == "huggingface" &&
                    Text(entry.name) == "lerobot/openarm-usd (dataset)";
        }
        if (Text(entry.address) == nowhere) {
            unreadableHidden = entry.hidden;
        }
    }
    Check(found, "the repository that was read is a listable, read-only root");
    Check(unreadableHidden, "a repository that never answered is not offered");
    ovrig_storage_request_release(roots);
}

} // namespace

int
main(int argc, char **argv)
{
    TestNormalize();

    ovrig_storage_desc_t bad = {};
    ovrig_storage_t *none = nullptr;
    bad.abi_version = OVRIG_ABI_VERSION + 1;
    Check(ovrig_storage_create(&bad, &none) == OVRIG_ABI_MISMATCH,
          "create rejects a wrong ABI version");
    Check(ovrig_storage_create(nullptr, &none) == OVRIG_INVALID_ARGUMENT,
          "create rejects a null description");

    if (!ovrig_storage_available()) {
        bad.abi_version = OVRIG_ABI_VERSION;
        Check(ovrig_storage_create(&bad, &none) == OVRIG_UNAVAILABLE && !none,
              "without the SDK create reports the library unavailable");
        std::printf("built without ovstorage: storage cases skipped\n");
        return gFailures == 0 ? 0 : 1;
    }
    bad.abi_version = OVRIG_ABI_VERSION;
    Check(ovrig_storage_create(&bad, &none) == OVRIG_INVALID_ARGUMENT,
          "create needs a cache and a state directory");

    std::error_code code;
    const fs::path scratch =
        argc > 1 ? fs::absolute(fs::u8path(argv[1]))
                 : fs::temp_directory_path() / "testOvrigStorage";
    fs::remove_all(scratch, code);
    fs::create_directories(scratch);
    // The SDK keeps credentials here; never in the user's profile.
    const fs::path auth = scratch / "auth";

    ovrig_storage_t *storage = Create(scratch, "", auth);
    if (!storage) {
        return 1;
    }
    Check(fs::is_directory(scratch / "cache" / "content") &&
              fs::is_directory(scratch / "cache" / "state"),
          "create makes the cache and state directories");
    Check(BackendAvailable(storage, "file"), "the file backend is available");
    for (uint32_t i = 0; i < ovrig_storage_backend_count(storage); ++i) {
        ovrig_storage_backend_t backend = {};
        ovrig_storage_backend(storage, i, &backend);
        std::printf("backend %-12s %s %s\n", Text(backend.name).c_str(),
                    backend.available ? "available" : "unavailable",
                    Text(backend.message).c_str());
    }
    ovrig_storage_backend_t backend = {};
    Check(ovrig_storage_backend(storage, 999, &backend) == OVRIG_NOT_FOUND,
          "a backend index out of range is refused");

    TestFiles(storage, scratch);
    TestCancelAndRelease(storage, scratch);

    // The credential directory is pinned for the process.
    ovrig_storage_t *other =
        Create(scratch, "", scratch / "other auth", OVRIG_ERROR);
    Check(!other, "a second credential directory is refused");

    const char *network = std::getenv("OVRIG_STORAGE_TEST_NETWORK");
    if (network && std::strcmp(network, "1") == 0) {
        if (BackendAvailable(storage, "http") &&
            BackendAvailable(storage, "cache")) {
            TestNetwork(storage, scratch);
        } else {
            Check(false, "the network case needs the http and cache plugins");
        }
        if (BackendAvailable(storage, "huggingface") &&
            BackendAvailable(storage, "cache")) {
            TestHub(storage, scratch);
        } else {
            Check(false, "the Hub case needs the huggingface and cache "
                         "plugins");
        }
    } else {
        std::printf("network cases skipped (OVRIG_STORAGE_TEST_NETWORK=1)\n");
    }
    ovrig_storage_destroy(storage);
    ovrig_storage_destroy(nullptr);

    TestDestroyWithPending(scratch, auth);
    TestMissingPlugins(scratch, auth);

    std::printf("testOvrigStorage: %d failure(s)\n", gFailures);
    return gFailures == 0 ? 0 : 1;
}
