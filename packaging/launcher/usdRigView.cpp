// usdRigView: native launcher for the bundled usdRig download.
//
// The bundle is a directory, not a single binary: a full OpenUSD install,
// a matching CPython, the RigExec install, and the usdview plug-ins must
// stay discoverable by USD's Plug registry at run time. This executable
// is the one file a user runs. It finds its own location, derives every
// bundled path from it (never from the working directory or a checkout),
// exports the environment bin/usdview.sh exports for a source tree, and
// replaces itself with the bundled Python running the bundled usdview.
//
// The bundle is self-contained, so the environment it computes replaces
// the ambient PYTHONPATH, PXR_PLUGINPATH_NAME, PYTHONHOME, and loader
// paths instead of appending to them: an inherited value can name another
// USD or Python install whose modules, plug-ins, or stale runtime DLLs
// break the bundled interpreter. Only PATH keeps the caller's tail (for
// child tools); on Windows PXR_USD_WINDOWS_DLL_PATH pins USD's own DLL
// search to the bundle so PATH entries cannot shadow its libraries.
//
// Modes (GUI bundle — usdRigView):
//   usdRigView [stage.usda] [usdview flags...]   launch usdview (default)
//   usdRigView --usdRig-python [python args...]  run bundled Python
//   usdRigView --usdRig-tool <name> [args...]    run bundled CLI tool
//   usdRigView --usdRig-check                    verify the bundle only
//   usdRigView --usdRig-print-env                print the computed env
//
// Modes (Headless bundle — usdRig):
//   usdRig [explain|check|try|picture ...]       run python -m rigexec
//   usdRig --usdRig-python [python args...]      run bundled Python
//   usdRig --usdRig-tool <name> [args...]        run bundled CLI tool
//   usdRig --usdRig-check                        verify the bundle only
//   usdRig --usdRig-print-env                    print the computed env
//
// With no arguments a GUI bundle writes a blank stage to the temp directory
// and opens it, matching bin/launch_usdview.bat / bin/usdview.sh. A headless
// bundle prints usage.

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <set>
#include <string>
#include <system_error>
#include <utility>
#include <vector>

#if defined(_WIN32)
#include <windows.h>
#else
#include <unistd.h>
#endif

#if defined(__APPLE__)
#include <mach-o/dyld.h>
#include <limits.h>
#endif

namespace {

namespace fs = std::filesystem;

struct Bundle {
    bool headless = false;
    std::string launcherName = "usdRigView";
    fs::path root;
    fs::path app;
    fs::path python;
    fs::path pythonDir;
    fs::path pythonHome;
    fs::path usdview;
    fs::path usdSitePackages;
    fs::path imagingLibrary;
    std::vector<std::string> problems;
};

bool
IsFile(const fs::path &path)
{
    std::error_code ec;
    return fs::is_regular_file(path, ec);
}

bool
IsDir(const fs::path &path)
{
    std::error_code ec;
    return fs::is_directory(path, ec);
}

fs::path
ExecutablePath()
{
#if defined(_WIN32)
    std::vector<wchar_t> buffer(32768);
    const DWORD length = GetModuleFileNameW(nullptr, buffer.data(),
                                            static_cast<DWORD>(buffer.size()));
    if (length == 0) {
        return fs::path();
    }
    return fs::path(std::wstring(buffer.data(), length));
#elif defined(__APPLE__)
    char raw[PATH_MAX];
    uint32_t size = sizeof(raw);
    if (_NSGetExecutablePath(raw, &size) != 0) {
        return fs::path();
    }
    std::error_code ec;
    fs::path canonical = fs::canonical(fs::path(raw), ec);
    return ec ? fs::path(raw) : canonical;
#else
    std::error_code ec;
    fs::path target = fs::read_symlink(fs::path("/proc/self/exe"), ec);
    return ec ? fs::path() : target;
#endif
}

const char *
ImagingFileName()
{
#if defined(_WIN32)
    return "rigExecImaging.dll";
#elif defined(__APPLE__)
    return "librigExecImaging.dylib";
#else
    return "librigExecImaging.so";
#endif
}

#if defined(__APPLE__)

uint32_t
ReadLE32(const uint8_t *p)
{
    return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) |
           (static_cast<uint32_t>(p[3]) << 24);
}

uint32_t
ReadBE32(const uint8_t *p)
{
    return (static_cast<uint32_t>(p[0]) << 24) |
           (static_cast<uint32_t>(p[1]) << 16) |
           (static_cast<uint32_t>(p[2]) << 8) | static_cast<uint32_t>(p[3]);
}

bool
ReadAt(std::ifstream &in, uint64_t offset, uint8_t *dst, size_t size)
{
    in.clear();
    in.seekg(static_cast<std::streamoff>(offset));
    in.read(reinterpret_cast<char *>(dst), static_cast<std::streamsize>(size));
    return static_cast<size_t>(in.gcount()) == size;
}

void
CollectSliceDeps(std::ifstream &in, uint64_t slice, bool is64,
                 std::vector<std::string> &names)
{
    uint8_t header[32];
    const size_t headerSize = is64 ? 32 : 28;
    if (!ReadAt(in, slice, header, headerSize)) {
        return;
    }
    const uint32_t ncmds = ReadLE32(header + 16);
    const uint32_t sizeofcmds = ReadLE32(header + 20);
    if (ncmds > 512 || sizeofcmds > (1u << 20)) {
        return;
    }
    std::vector<uint8_t> cmds(sizeofcmds);
    if (sizeofcmds &&
        !ReadAt(in, slice + headerSize, cmds.data(), cmds.size())) {
        return;
    }
    size_t off = 0;
    for (uint32_t i = 0; i < ncmds && off + 8 <= cmds.size(); ++i) {
        const uint32_t cmd = ReadLE32(cmds.data() + off);
        const uint32_t cmdsize = ReadLE32(cmds.data() + off + 4);
        if (cmdsize < 8 || off + cmdsize > cmds.size()) {
            break;
        }
        const bool isDylib = cmd == 0xc || cmd == 0xd || cmd == 0x8000001fu ||
                             cmd == 0x20 || cmd == 0x80000023u ||
                             cmd == 0x80000018u;
        if (isDylib && cmdsize > 12) {
            const uint32_t nameOff = ReadLE32(cmds.data() + off + 8);
            if (nameOff < cmdsize) {
                const char *begin =
                    reinterpret_cast<const char *>(cmds.data() + off + nameOff);
                const size_t maxLen = cmdsize - nameOff;
                size_t len = 0;
                while (len < maxLen && begin[len] != '\0') {
                    ++len;
                }
                names.emplace_back(begin, len);
            }
        }
        off += cmdsize;
    }
}

std::vector<std::string>
MachODepNames(const fs::path &path)
{
    std::vector<std::string> names;
    std::ifstream in(path, std::ios::binary);
    if (!in) {
        return names;
    }
    uint8_t magic[4];
    if (!ReadAt(in, 0, magic, sizeof(magic))) {
        return names;
    }
    if (magic[0] == 0xca && magic[1] == 0xfe && magic[2] == 0xba &&
        magic[3] == 0xbe) {
        uint8_t nfatRaw[4];
        if (!ReadAt(in, 4, nfatRaw, sizeof(nfatRaw))) {
            return names;
        }
        const uint32_t nfat = ReadBE32(nfatRaw);
        if (nfat > 8) {
            return names;
        }
        for (uint32_t i = 0; i < nfat; ++i) {
            uint8_t arch[20];
            if (!ReadAt(in, 8 + static_cast<uint64_t>(i) * 20, arch,
                        sizeof(arch))) {
                break;
            }
            const uint64_t slice = ReadBE32(arch + 8);
            uint8_t sliceMagic[4];
            if (!ReadAt(in, slice, sliceMagic, sizeof(sliceMagic))) {
                continue;
            }
            const bool is64 = sliceMagic[0] == 0xcf && sliceMagic[1] == 0xfa;
            const bool is32 = sliceMagic[0] == 0xce && sliceMagic[1] == 0xfa;
            if (is64 || is32) {
                CollectSliceDeps(in, slice, is64, names);
            }
        }
        return names;
    }
    const bool is64 = magic[0] == 0xcf && magic[1] == 0xfa;
    const bool is32 = magic[0] == 0xce && magic[1] == 0xfa;
    if (is64 || is32) {
        CollectSliceDeps(in, 0, is64, names);
    }
    return names;
}

bool
IsSystemDep(const std::string &name)
{
    return name.rfind("/usr/lib/", 0) == 0 || name.rfind("/System/", 0) == 0;
}

bool
IsOptionalDep(const std::string &name, const fs::path &source)
{

    if (source.parent_path().filename() != "sqldrivers" ||
        source.parent_path().parent_path().filename() != "plugins") {
        return false;
    }
    const std::string base = fs::path(name).filename().string();
    return base == "libiodbc.2.dylib" || base == "libpq.5.dylib" ||
           base == "libmimerapi.dylib";
}

void
FindAbsoluteDeps(const fs::path &app, std::vector<std::string> &problems)
{
    std::error_code ec;
    std::set<std::string> reported;
    for (const fs::directory_entry &entry :
         fs::recursive_directory_iterator(app, ec)) {
        if (ec || entry.is_symlink(ec) || !entry.is_regular_file(ec)) {
            continue;
        }
        for (const std::string &name : MachODepNames(entry.path())) {
            if (name.empty() || name.front() != '/' || IsSystemDep(name) ||
                IsOptionalDep(name, entry.path())) {
                continue;
            }
            const std::string rel =
                entry.path().lexically_relative(app).string();
            const std::string problem =
                "non-relocatable dependency " + name + " in " + rel;
            if (reported.insert(problem).second) {
                problems.push_back(problem);
            }
        }
    }
}

#endif

fs::path
FindUsdSitePackages(const fs::path &usd)
{
    const fs::path candidates[] = {
        usd / "Lib" / "site-packages",
        usd / "lib" / "python",
    };
    for (const fs::path &candidate : candidates) {
        if (IsDir(candidate)) {
            return candidate;
        }
    }
    std::error_code ec;
    const fs::path lib = usd / "lib";
    for (const fs::directory_entry &entry : fs::directory_iterator(lib, ec)) {
        if (!entry.is_directory(ec)) {
            continue;
        }
        const fs::path site = entry.path() / "site-packages";
        if (entry.path().filename().string().rfind("python", 0) == 0 &&
            IsDir(site)) {
            return site;
        }
    }
    return candidates[1];
}

fs::path
FindPython(const fs::path &app)
{
#if defined(_WIN32)
    return app / "python" / "python.exe";
#else
    const fs::path candidates[] = {
        app / "python" / "bin" / "python3",
        app / "python" / "bin" / "python",
        app / "python" / "python3",
    };
    for (const fs::path &candidate : candidates) {
        if (IsFile(candidate)) {
            return candidate;
        }
    }
    return candidates[0];
#endif
}

std::string
LowerAscii(std::string text)
{
    for (char &ch : text) {
        ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
    }
    return text;
}

Bundle
LocateBundle()
{
    Bundle bundle;
    const fs::path exe = ExecutablePath();
    if (exe.empty()) {
        bundle.problems.push_back("cannot determine the executable path");
        return bundle;
    }
    const std::string stem = exe.stem().string();
    bundle.headless = (LowerAscii(stem) == "usdrig");
    bundle.launcherName = bundle.headless ? "usdRig" : "usdRigView";
    const fs::path exeDir = exe.parent_path();
#if defined(__APPLE__)
    // <root>/usdRigView.app/Contents/MacOS/usdRigView with the payload in
    // Contents/Resources/app; a plain directory bundle (including headless
    // bundles and local test bundles) keeps the POSIX layout below.
    if (exeDir.filename() == "MacOS" &&
        exeDir.parent_path().filename() == "Contents") {
        const fs::path contents = exeDir.parent_path();
        bundle.root = contents.parent_path().parent_path();
        bundle.app = contents / "Resources" / "app";
    } else {
        bundle.root = exeDir;
        bundle.app = exeDir / "app";
    }
#else
    bundle.root = exeDir;
    bundle.app = exeDir / "app";
#endif
    const fs::path &app = bundle.app;
    bundle.python = FindPython(app);
    bundle.pythonDir = bundle.python.parent_path();
    bundle.pythonHome = app / "python";
    bundle.usdview = app / "usd" / "bin" / "usdview";
    bundle.usdSitePackages = FindUsdSitePackages(app / "usd");
    bundle.imagingLibrary = app / "rig" / "lib" / ImagingFileName();

    struct Requirement {
        fs::path path;
        const char *what;
    };
    std::vector<Requirement> required = {
        {bundle.python, "bundled Python interpreter"},
        {bundle.usdSitePackages, "USD Python packages (pxr)"},
        {bundle.imagingLibrary, "RigExec imaging library"},
        {app / "rig" / "lib" / "usd" / "rigExecSchema" / "resources" /
             "plugInfo.json",
         "RigExec schema plugInfo"},
    };
    if (bundle.headless) {
        required.push_back(
            {app / "rig" / "lib" / "python" / "rigexec" / "__init__.py",
             "rigexec Python package"});
    } else {
        const fs::path sharedMenu =
            app / "rig" / "lib" / "python" / "usdRigViewMenu.py";
        if (!IsFile(sharedMenu)) {
            bundle.problems.push_back("missing shared viewer menu: " +
                                      sharedMenu.string());
        }
        required.push_back({bundle.usdview, "bundled usdview script"});
        required.push_back({app / "rig" / "lib" / "usd" / "rigExecImaging" /
                                "resources" / "plugInfo.json",
                            "RigExec imaging plugInfo"});
        required.push_back({app / "plugins" / "touchPose" / "plugInfo.json",
                            "TouchPose plug-in"});
        required.push_back({app / "plugins" / "shapeEditor" / "plugInfo.json",
                            "Shape Editor plug-in"});
    }
    for (const Requirement &item : required) {
        if (!IsFile(item.path) && !IsDir(item.path)) {
            bundle.problems.push_back(std::string("missing ") + item.what +
                                      ": " + item.path.string());
        }
    }
#if defined(__APPLE__)
    if (IsDir(bundle.app)) {
        FindAbsoluteDeps(bundle.app, bundle.problems);
    }
#endif
    return bundle;
}

std::string
Separator()
{
#if defined(_WIN32)
    return ";";
#else
    return ":";
#endif
}

void
AppendExisting(std::vector<std::string> &entries, const fs::path &path)
{
    if (IsDir(path) || IsFile(path)) {
        entries.push_back(path.string());
    }
}

std::string
Join(const std::vector<std::string> &entries,
     const std::string &tail = std::string())
{
    std::string joined;
    for (const std::string &entry : entries) {
        if (!joined.empty()) {
            joined += Separator();
        }
        joined += entry;
    }
    if (!tail.empty()) {
        if (!joined.empty()) {
            joined += Separator();
        }
        joined += tail;
    }
    return joined;
}

std::string
ExistingEnv(const char *name)
{
#if defined(_WIN32)
    std::vector<char> buffer(32768);
    const DWORD length = GetEnvironmentVariableA(
        name, buffer.data(), static_cast<DWORD>(buffer.size()));
    if (length == 0 || length >= buffer.size()) {
        return std::string();
    }
    return std::string(buffer.data(), length);
#else
    const char *value = std::getenv(name);
    return value ? std::string(value) : std::string();
#endif
}

using Env = std::vector<std::pair<std::string, std::string>>;

Env
BuildEnv(const Bundle &bundle)
{
    const fs::path &app = bundle.app;
    const fs::path rigLib = app / "rig" / "lib";
    const fs::path rigPython = rigLib / "python";
    const fs::path usd = app / "usd";

    std::vector<std::string> pythonPath;
    AppendExisting(pythonPath, rigPython);
    AppendExisting(pythonPath, rigPython / "rigExecUsdview");
    if (IsDir(bundle.usdSitePackages)) {
        pythonPath.push_back(bundle.usdSitePackages.string());
    }
    AppendExisting(pythonPath, app / "plugins" / "touchPose");
    AppendExisting(pythonPath, app / "plugins" / "shapeEditor");

    std::vector<std::string> pluginPath;
    AppendExisting(pluginPath, rigLib / "usd" / "rigExecSchema" / "resources");
    AppendExisting(pluginPath, rigLib / "usd" / "rigExecImaging" / "resources");
    AppendExisting(pluginPath, rigLib / "usd" / "rigExecOpPlugins");
    AppendExisting(pluginPath, app / "plugins" / "touchPose");
    AppendExisting(pluginPath, app / "plugins" / "shapeEditor");
    AppendExisting(pluginPath, rigPython / "UsdNoodles");
    // The usdview plug-in container (RigExec menu, viewport tools, pickers)
    // is discovered through its plugInfo.json, not through PYTHONPATH.
    AppendExisting(pluginPath, rigPython / "rigExecUsdview");

    // The RigExec install prefix puts third-party runtime DLLs (the node
    // editor's noodles.dll) in rig/bin beside the command-line tools, so
    // that directory has to be searched as well as rig/lib.
    const fs::path rigBin = app / "rig" / "bin";

    std::vector<std::string> path;
    AppendExisting(path, bundle.pythonDir);
    AppendExisting(path, rigLib);
    AppendExisting(path, rigBin);
    AppendExisting(path, usd / "bin");
    AppendExisting(path, usd / "lib");

    std::vector<std::string> loaderPath;
    AppendExisting(loaderPath, rigLib);
    AppendExisting(loaderPath, rigBin);
    AppendExisting(loaderPath, usd / "lib");

    Env env;
    env.emplace_back("PYTHONPATH", Join(pythonPath));
    env.emplace_back("PXR_PLUGINPATH_NAME", Join(pluginPath));
    env.emplace_back("PATH", Join(path, ExistingEnv("PATH")));
#if defined(_WIN32)
    std::vector<std::string> dllPath;
    AppendExisting(dllPath, bundle.pythonDir);
    AppendExisting(dllPath, rigLib);
    AppendExisting(dllPath, rigBin);
    AppendExisting(dllPath, usd / "bin");
    AppendExisting(dllPath, usd / "lib");
    env.emplace_back("PXR_USD_WINDOWS_DLL_PATH", Join(dllPath));
#elif defined(__APPLE__)
    env.emplace_back("DYLD_LIBRARY_PATH", Join(loaderPath));
#else
    env.emplace_back("LD_LIBRARY_PATH", Join(loaderPath));
#endif
    env.emplace_back("PYTHONHOME", bundle.pythonHome.string());
    env.emplace_back("RIGEXEC_IMAGING_DLL", bundle.imagingLibrary.string());
    const fs::path touchPoseDir = app / "plugins" / "touchPose";
    if (IsDir(touchPoseDir)) {
        env.emplace_back("TOUCHPOSE_PLUGIN_DIR", touchPoseDir.string());
    }
    env.emplace_back("PYTHONNOUSERSITE", "1");
    env.emplace_back("PYTHONDONTWRITEBYTECODE", "1");
    return env;
}

void
ApplyEnv(const Env &env)
{
    for (const std::pair<std::string, std::string> &pair : env) {
#if defined(_WIN32)
        SetEnvironmentVariableA(pair.first.c_str(), pair.second.c_str());
#else
        setenv(pair.first.c_str(), pair.second.c_str(), 1);
#endif
    }
}

fs::path
WriteBlankStage()
{
    fs::path dir;
#if defined(_WIN32)
    char buffer[MAX_PATH];
    const DWORD length = GetTempPathA(MAX_PATH, buffer);
    dir = length ? fs::path(std::string(buffer, length)) : fs::path(".");
#else
    const char *tmp = std::getenv("TMPDIR");
    dir = (tmp && tmp[0]) ? fs::path(tmp) : fs::path("/tmp");
#endif
    const fs::path stage = dir / "rigexec-blank.usda";
#if defined(_WIN32)
    FILE *file = nullptr;
    fopen_s(&file, stage.string().c_str(), "w");
#else
    FILE *file = std::fopen(stage.string().c_str(), "w");
#endif
    if (file) {
        std::fputs("#usda 1.0\ndef Xform \"World\" {\n}\n", file);
        std::fclose(file);
    }
    return stage;
}

int
ReportProblems(const Bundle &bundle)
{
    const char *name = bundle.launcherName.c_str();
    for (const std::string &problem : bundle.problems) {
        std::fprintf(stderr, "%s: %s\n", name, problem.c_str());
    }
    std::fprintf(stderr,
                 "%s: this bundle cannot run as packaged; re-extract "
                 "the whole archive and keep %s beside its app "
                 "folder, and report non-relocatable dependencies to the "
                 "publisher (re-extracting cannot fix those).\n",
                 name, name);
    return 2;
}

bool
IsValidToolName(const std::string &name)
{
    if (name.empty() || name == "." || name == "..") {
        return false;
    }
    return name.find('/') == std::string::npos &&
           name.find('\\') == std::string::npos;
}

bool
IsPythonScript(const fs::path &path)
{
    std::ifstream in(path, std::ios::binary);
    if (!in) {
        return false;
    }
    std::string line;
    if (!std::getline(in, line)) {
        return false;
    }
    if (line.size() < 2 || line[0] != '#' || line[1] != '!') {
        return false;
    }
    return LowerAscii(line).find("python") != std::string::npos;
}

fs::path
ResolveTool(const Bundle &bundle, const std::string &name)
{
    const fs::path dirs[] = {
        bundle.app / "rig" / "bin",
        bundle.app / "usd" / "bin",
    };
    for (const fs::path &dir : dirs) {
        const fs::path direct = dir / name;
        if (IsFile(direct)) {
            return direct;
        }
#if defined(_WIN32)
        const fs::path withExe = dir / (name + ".exe");
        if (IsFile(withExe)) {
            return withExe;
        }
#endif
    }
    return fs::path();
}

std::vector<std::string>
ListToolsInDir(const fs::path &dir)
{
    std::vector<std::string> names;
    std::error_code ec;
    if (!IsDir(dir)) {
        return names;
    }
    for (const fs::directory_entry &entry : fs::directory_iterator(dir, ec)) {
        if (ec || !entry.is_regular_file(ec)) {
            continue;
        }
        names.push_back(entry.path().filename().string());
    }
    std::sort(names.begin(), names.end());
    return names;
}

void
PrintHeadlessUsage(const Bundle &bundle)
{
    const char *name = bundle.launcherName.c_str();
    std::printf(
        "Usage:\n"
        "  %s <explain|check|try|picture> [args...]   run python -m rigexec\n"
        "  %s --usdRig-python [python args...]        run bundled Python\n"
        "  %s --usdRig-tool <name> [tool args...]     run bundled CLI tool\n"
        "  %s --usdRig-check                          verify the bundle\n"
        "  %s --usdRig-print-env                      print bundle env\n",
        name, name, name, name, name);
}

#if defined(_WIN32)

std::wstring
Widen(const std::string &text)
{
    if (text.empty()) {
        return std::wstring();
    }
    const int size = MultiByteToWideChar(
        CP_UTF8, 0, text.data(), static_cast<int>(text.size()), nullptr, 0);
    std::vector<wchar_t> buffer(static_cast<size_t>(size));
    MultiByteToWideChar(CP_UTF8, 0, text.data(), static_cast<int>(text.size()),
                        buffer.data(), size);
    return std::wstring(buffer.data(), buffer.size());
}

void
QuoteInto(std::wstring &out, const std::wstring &arg)
{
    if (!arg.empty() && arg.find_first_of(L" \t\"") == std::wstring::npos) {
        out += arg;
        return;
    }
    out += L'"';
    size_t backslashes = 0;
    for (const wchar_t ch : arg) {
        if (ch == L'\\') {
            ++backslashes;
            continue;
        }
        if (ch == L'"') {
            out.append(backslashes * 2 + 1, L'\\');
            out += L'"';
        } else {
            out.append(backslashes, L'\\');
            out += ch;
        }
        backslashes = 0;
    }
    out.append(backslashes * 2, L'\\');
    out += L'"';
}

int
LaunchProcess(const fs::path &program,
              const std::vector<std::string> &programArgs, const Env &env,
              const std::string &launcherName)
{
    ApplyEnv(env);
    std::wstring cmdline;
    QuoteInto(cmdline, Widen(program.string()));
    for (const std::string &arg : programArgs) {
        cmdline += L' ';
        QuoteInto(cmdline, Widen(arg));
    }
    std::vector<wchar_t> mutableCmd(cmdline.begin(), cmdline.end());
    mutableCmd.push_back(L'\0');
    STARTUPINFOW startup{};
    startup.cb = sizeof(startup);
    PROCESS_INFORMATION process{};
    if (!CreateProcessW(nullptr, mutableCmd.data(), nullptr, nullptr, TRUE, 0,
                        nullptr, nullptr, &startup, &process)) {
        std::fprintf(stderr, "%s: failed to start %s (error %lu).\n",
                     launcherName.c_str(), program.string().c_str(),
                     static_cast<unsigned long>(GetLastError()));
        return 1;
    }
    WaitForSingleObject(process.hProcess, INFINITE);
    DWORD code = 1;
    GetExitCodeProcess(process.hProcess, &code);
    CloseHandle(process.hThread);
    CloseHandle(process.hProcess);
    return static_cast<int>(code);
}

#else

int
LaunchProcess(const fs::path &program,
              const std::vector<std::string> &programArgs, const Env &env,
              const std::string &launcherName)
{
    ApplyEnv(env);
    std::vector<std::string> execArgs;
    execArgs.reserve(programArgs.size() + 1);
    execArgs.push_back(program.string());
    execArgs.insert(execArgs.end(), programArgs.begin(), programArgs.end());
    std::vector<char *> raw;
    raw.reserve(execArgs.size() + 1);
    for (std::string &arg : execArgs) {
        raw.push_back(arg.data());
    }
    raw.push_back(nullptr);
    execv(raw.front(), raw.data());
    std::fprintf(stderr, "%s: failed to exec %s: %s\n", launcherName.c_str(),
                 program.string().c_str(), std::strerror(errno));
    return 1;
}

#endif

} // namespace

int
main(int argc, char **argv)
{
    std::vector<std::string> args(argv + 1, argv + argc);
    const bool checkMode = !args.empty() && args.front() == "--usdRig-check";
    const bool printEnvMode =
        !args.empty() && args.front() == "--usdRig-print-env";
    const bool pythonMode = !args.empty() && args.front() == "--usdRig-python";
    const bool toolMode = !args.empty() && args.front() == "--usdRig-tool";

    const Bundle bundle = LocateBundle();
    if (checkMode) {
        if (!bundle.problems.empty()) {
            return ReportProblems(bundle);
        }
        if (bundle.headless) {
            std::printf("%s bundle OK\n  mode: headless\n  python: %s\n",
                        bundle.launcherName.c_str(),
                        bundle.python.string().c_str());
        } else {
            std::printf("%s bundle OK\n  python: %s\n  usdview: %s\n",
                        bundle.launcherName.c_str(),
                        bundle.python.string().c_str(),
                        bundle.usdview.string().c_str());
        }
        return 0;
    }
    if (!bundle.problems.empty()) {
        return ReportProblems(bundle);
    }

    const Env env = BuildEnv(bundle);
    if (printEnvMode) {
        for (const std::pair<std::string, std::string> &pair : env) {
            std::printf("%s=%s\n", pair.first.c_str(), pair.second.c_str());
        }
        return 0;
    }

    if (pythonMode) {
        std::vector<std::string> pyArgs(args.begin() + 1, args.end());
        return LaunchProcess(bundle.python, pyArgs, env, bundle.launcherName);
    }

    if (toolMode) {
        if (args.size() < 2) {
            std::fprintf(stderr,
                         "%s: --usdRig-tool requires a tool name "
                         "(e.g. rigExecBake, rigExecPose)\n",
                         bundle.launcherName.c_str());
            const std::vector<std::string> rigTools =
                ListToolsInDir(bundle.app / "rig" / "bin");
            if (!rigTools.empty()) {
                std::fprintf(stderr, "  rig tools:");
                for (const std::string &tool : rigTools) {
                    std::fprintf(stderr, " %s", tool.c_str());
                }
                std::fprintf(stderr, "\n");
            }
            return 2;
        }
        const std::string &toolName = args[1];
        if (!IsValidToolName(toolName)) {
            std::fprintf(stderr,
                         "%s: invalid tool name (must be a bare filename): "
                         "%s\n",
                         bundle.launcherName.c_str(), toolName.c_str());
            return 2;
        }
        const fs::path toolPath = ResolveTool(bundle, toolName);
        if (toolPath.empty()) {
            std::fprintf(stderr,
                         "%s: tool not found in app/rig/bin or app/usd/bin: "
                         "%s\n",
                         bundle.launcherName.c_str(), toolName.c_str());
            const std::vector<std::string> rigTools =
                ListToolsInDir(bundle.app / "rig" / "bin");
            if (!rigTools.empty()) {
                std::fprintf(stderr, "  available rig tools:");
                for (const std::string &tool : rigTools) {
                    std::fprintf(stderr, " %s", tool.c_str());
                }
                std::fprintf(stderr, "\n");
            }
            return 2;
        }
        std::vector<std::string> tail(args.begin() + 2, args.end());
        if (IsPythonScript(toolPath)) {
            std::vector<std::string> pyArgs;
            pyArgs.reserve(tail.size() + 1);
            pyArgs.push_back(toolPath.string());
            pyArgs.insert(pyArgs.end(), tail.begin(), tail.end());
            return LaunchProcess(bundle.python, pyArgs, env,
                                 bundle.launcherName);
        }
        return LaunchProcess(toolPath, tail, env, bundle.launcherName);
    }

    if (bundle.headless) {
        if (args.empty() ||
            (args.size() == 1 && (args[0] == "--help" || args[0] == "-h"))) {
            PrintHeadlessUsage(bundle);
            return 0;
        }
        std::vector<std::string> pyArgs;
        pyArgs.reserve(args.size() + 2);
        pyArgs.push_back("-m");
        pyArgs.push_back("rigexec");
        pyArgs.insert(pyArgs.end(), args.begin(), args.end());
        return LaunchProcess(bundle.python, pyArgs, env, bundle.launcherName);
    }

    if (args.empty()) {
        args.push_back(WriteBlankStage().string());
    }
    std::vector<std::string> viewArgs;
    viewArgs.reserve(args.size() + 1);
    viewArgs.push_back(bundle.usdview.string());
    viewArgs.insert(viewArgs.end(), args.begin(), args.end());
    return LaunchProcess(bundle.python, viewArgs, env, bundle.launcherName);
}
