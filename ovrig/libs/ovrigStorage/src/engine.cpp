// The ovstorage side of ovrig/storage.h. One dispatcher thread per storage
// makes every SDK call, so the owner thread never enters the SDK (whose
// runtime queue is mutex-guarded): the owner pushes requests onto a
// lock-free intake stack, SDK callbacks on the runtime's worker threads
// fill in results, and one atomic store publishes them to the owner.
#include "engine.h"

#include "address.h"

#if defined(OVRIG_HAVE_OVSTORAGE)

extern "C" {
#include "ovstorage.h"
}

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <memory>
#include <thread>
#include <unordered_map>

#if defined(_WIN32)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#elif defined(__APPLE__)
#include <dispatch/dispatch.h>
#else
#include <semaphore.h>
#endif

namespace ovrigStorage {
namespace {

// Wakes the dispatcher. Posting is one system call and never waits.
class Wake {
public:
#if defined(_WIN32)
    Wake() : _semaphore(CreateSemaphoreW(nullptr, 0, 0x7fffffff, nullptr))
    {
    }
    ~Wake()
    {
        CloseHandle(_semaphore);
    }
    void Post()
    {
        ReleaseSemaphore(_semaphore, 1, nullptr);
    }
    void Wait()
    {
        WaitForSingleObject(_semaphore, INFINITE);
    }

private:
    HANDLE _semaphore;
#elif defined(__APPLE__)
    Wake() : _semaphore(dispatch_semaphore_create(0))
    {
    }
    ~Wake()
    {
        dispatch_release(_semaphore);
    }
    void Post()
    {
        dispatch_semaphore_signal(_semaphore);
    }
    void Wait()
    {
        dispatch_semaphore_wait(_semaphore, DISPATCH_TIME_FOREVER);
    }

private:
    dispatch_semaphore_t _semaphore;
#else
    Wake()
    {
        sem_init(&_semaphore, 0, 0);
    }
    ~Wake()
    {
        sem_destroy(&_semaphore);
    }
    void Post()
    {
        sem_post(&_semaphore);
    }
    void Wait()
    {
        while (sem_wait(&_semaphore) != 0) {
        }
    }

private:
    sem_t _semaphore;
#endif
};

// A Treiber stack that can be closed: once closed, a push fails and the
// pusher keeps the node.
class Intake {
public:
    bool Push(Node *node)
    {
        Node *head = _head.load(std::memory_order_relaxed);
        do {
            if (head == Closed()) {
                return false;
            }
            node->next.store(head, std::memory_order_relaxed);
        } while (!_head.compare_exchange_weak(
            head, node, std::memory_order_release, std::memory_order_relaxed));
        return true;
    }

    // Everything pushed so far, oldest first.
    Node *Take(bool close)
    {
        Node *node = _head.exchange(close ? Closed() : nullptr,
                                    std::memory_order_acquire);
        Node *ordered = nullptr;
        while (node && node != Closed()) {
            Node *next = node->next.load(std::memory_order_relaxed);
            node->next.store(ordered, std::memory_order_relaxed);
            ordered = node;
            node = next;
        }
        return ordered;
    }

private:
    Node *Closed()
    {
        return &_closed;
    }

    Node _closed{Node::Kind::Root};
    std::atomic<Node *> _head{nullptr};
};

// A drive, an http(s) origin or a Hugging Face repository that needs a
// connection before it routes.
struct RootState : Node {
    RootState() : Node(Kind::Root)
    {
    }
    enum class State { Adding, Removing, Ready, Failed };

    Core *core = nullptr;
    std::string root;
    // The dispatcher's.
    State state = State::Adding;
    std::vector<Request *> waiters; // each holds a reference
    // A Hugging Face repository: the connection this storage added, empty
    // when another serves the root, and the token it was added with. Only
    // the token's hash is kept.
    bool hub = false;
    std::string connectionId;
    bool tried = false;
    bool hasToken = false;
    size_t tokenHash = 0;
    bool parked = false;
    std::chrono::steady_clock::time_point attempted;
    std::string authHint;
    // Set by a callback once any request on the repository got through: a
    // mistyped or unreadable repository is not offered as a place to browse.
    std::atomic<bool> answered{false};
    // The add or remove callback's, handed over by the push that follows.
    bool ok = false;
    bool awaitingAuth = false;
    std::string addedId;
    ovrig_status_t status = OVRIG_ERROR;
    ovrig_storage_detail_t detail = OVRIG_STORAGE_OTHER;
    std::string message;
};

} // namespace

struct Core {
    std::atomic<uint32_t> refs{1};
    Intake intake;
    // Requests whose last reference went while the dispatcher was shutting
    // down; it frees them once it has stopped walking its live list.
    Intake graveyard;
    Wake wake;
    std::atomic<bool> shutdown{false};
    std::atomic<uint32_t> inFlight{0};
    std::thread thread;

    OvStorage_Registry *registry = nullptr;
    OvStorage_StackConfig *config = nullptr;
    OvStorage_LayerHandle *handle = nullptr;
    std::vector<OvStorage_Plugin *> plugins;
    bool haveRouter = false;
    bool haveHttp = false;
    bool haveHub = false;
    std::vector<BackendResult> backends;

    // The dispatcher's.
    std::unordered_map<std::string, std::unique_ptr<RootState>> roots;
    Request *liveHead = nullptr;
};

namespace {

void
CoreDrop(Core *core)
{
    if (core->refs.fetch_sub(1) == 1) {
        delete core;
    }
}

struct Failure {
    ovrig_status_t status;
    ovrig_storage_detail_t detail;
};

Failure
FailureOf(OvStorage_Status status, const OvStorage_Error *error)
{
    const char *name = error ? ovstorage_error_code_name(error) : nullptr;
    if (name && std::strcmp(name, "AuthRequired") == 0) {
        return {OVRIG_ERROR, OVRIG_STORAGE_AUTH_REQUIRED};
    }
    switch (status) {
    case OvStorage_Status_NotFound:
        return {OVRIG_NOT_FOUND, OVRIG_STORAGE_NOT_FOUND};
    case OvStorage_Status_AlreadyExists:
        return {OVRIG_ERROR, OVRIG_STORAGE_ALREADY_EXISTS};
    case OvStorage_Status_PermissionDenied:
        return {OVRIG_ERROR, OVRIG_STORAGE_PERMISSION_DENIED};
    case OvStorage_Status_PreconditionFailed:
    case OvStorage_Status_ObjectModified:
        return {OVRIG_ERROR, OVRIG_STORAGE_PRECONDITION_FAILED};
    case OvStorage_Status_Unsupported:
        return {OVRIG_UNAVAILABLE, OVRIG_STORAGE_UNSUPPORTED};
    case OvStorage_Status_InvalidArgument:
        return {OVRIG_INVALID_ARGUMENT, OVRIG_STORAGE_INVALID_ADDRESS};
    case OvStorage_Status_NoRoute:
        return {OVRIG_UNAVAILABLE, OVRIG_STORAGE_NO_ROUTE};
    case OvStorage_Status_Transient:
    case OvStorage_Status_ResourceExhausted:
        return {OVRIG_ERROR, OVRIG_STORAGE_TRANSIENT};
    case OvStorage_Status_Cancelled:
        return {OVRIG_ERROR, OVRIG_STORAGE_CANCELLED};
    default:
        return {OVRIG_ERROR, OVRIG_STORAGE_OTHER};
    }
}

std::string
MessageOf(OvStorage_Status status, const OvStorage_Error *error)
{
    const char *message = error ? ovstorage_error_message(error) : nullptr;
    if (message && *message) {
        return message;
    }
    const char *name = error ? ovstorage_error_code_name(error) : nullptr;
    if (name && *name) {
        return name;
    }
    return "ovstorage status " + std::to_string(static_cast<int>(status));
}

std::string
TakeError(OvStorage_Status status, OvStorage_Error *error)
{
    std::string message = MessageOf(status, error);
    ovstorage_error_clear(error);
    return message;
}

// ---- Request lifetime ------------------------------------------------

// Frees a request nobody references. `onDispatcher`: the live list may be
// touched.
void
Dispose(Request *request, bool onDispatcher)
{
    Core *core = request->core;
    if (onDispatcher && request->live) {
        if (request->livePrev) {
            request->livePrev->liveNext = request->liveNext;
        } else {
            core->liveHead = request->liveNext;
        }
        if (request->liveNext) {
            request->liveNext->livePrev = request->livePrev;
        }
    }
    ovstorage_local_delegate_destroy(request->delegate.exchange(nullptr));
    ovstorage_cancel_token_destroy(request->token);
    delete request;
    CoreDrop(core);
}

// Drops one reference from a thread other than the dispatcher. The last
// one sends the request to the dispatcher to be freed, so the owner thread
// never runs the SDK's destructors.
void
Drop(Request *request)
{
    if (request->refs.fetch_sub(1) != 1) {
        return;
    }
    Core *core = request->core;
    request->dead = true;
    request->queued.store(true);
    if (core->intake.Push(request)) {
        core->wake.Post();
    } else if (!core->graveyard.Push(request)) {
        Dispose(request, false);
    }
}

void
DropOnDispatcher(Request *request)
{
    if (request->refs.fetch_sub(1) == 1) {
        Dispose(request, true);
    }
}

// Asks the dispatcher to look at the request. False: the storage has shut
// down and the request is in no queue.
bool
Poke(Request *request)
{
    if (request->queued.exchange(true)) {
        return true;
    }
    request->refs.fetch_add(1);
    Core *core = request->core;
    if (core->intake.Push(request)) {
        core->wake.Post();
        return true;
    }
    request->queued.store(false);
    request->refs.fetch_sub(1); // the caller still holds its own
    return false;
}

// Ends the request's turn for good and hands its results to the owner.
void
Publish(Request *request)
{
    request->stage.store(kStageDone);
    request->published.store(1, std::memory_order_release);
}

void
Fail(Request *request, ovrig_status_t status, ovrig_storage_detail_t detail,
     std::string message)
{
    request->status = status;
    request->detail = detail;
    request->message = std::move(message);
    Publish(request);
}

void
FailWith(Request *request, OvStorage_Status status,
         const OvStorage_Error *error)
{
    const Failure failure = FailureOf(status, error);
    std::string message = MessageOf(status, error);
    if (!request->authHint.empty() &&
        (failure.detail == OVRIG_STORAGE_AUTH_REQUIRED ||
         failure.detail == OVRIG_STORAGE_PERMISSION_DENIED)) {
        message = request->authHint + ". The Hub said: " + message;
    }
    Fail(request, failure.status, failure.detail, std::move(message));
}

const char *const kShutDown = "the storage was destroyed";

// A callback hands its turn to the dispatcher for the next step.
void
ContinueWith(Request *request, Next next)
{
    request->next = next;
    request->stage.store(kStageContinue);
    if (!Poke(request)) {
        int expected = kStageContinue;
        if (request->stage.compare_exchange_strong(expected, kStageInFlight)) {
            Fail(request, OVRIG_ERROR, OVRIG_STORAGE_SHUT_DOWN, kShutDown);
        }
    }
}

void
NoteAnswered(Request *request)
{
    if (request->rootAnswered) {
        request->rootAnswered->store(true, std::memory_order_relaxed);
    }
}

// Every SDK callback ends here: its reference and its place in the count
// the shutdown waits on.
void
EndCallback(Request *request)
{
    request->core->inFlight.fetch_sub(1);
    Drop(request);
}

// ---- Results ---------------------------------------------------------

// True when the backend said whether the object is writable.
bool
FillInfo(InfoResult *out, const OvStorage_Info *info,
         const std::string &address)
{
    out->address = info && info->address ? info->address : address;
    out->exists = true;
    if (!info) {
        return false;
    }
    out->isDirectory = info->kind != OvStorage_ObjectKind_File;
    out->hasSize = info->has_size;
    out->size = info->size;
    out->hasModified = info->has_mtime_unix_nanos;
    out->modified = info->mtime_unix_nanos;
    out->etag = info->etag ? info->etag : "";
    if (info->has_effective_permissions) {
        out->writable = info->effective_permissions.write;
        return true;
    }
    return false;
}

// What a root is called when its connection has no display name: the
// drive ("C:"), the host, or the repository and its type.
std::string
RootName(const std::string &root)
{
    std::string name;
    std::string type;
    if (HubRepoOf(root, &type, &name)) {
        return name + " (" + type + ")";
    }
    if (SchemeOf(root) == "file") {
        name = NativePathOf(root, HostPathStyle());
    } else {
        const size_t host = root.find("://");
        name = host == std::string::npos ? root : root.substr(host + 3);
    }
    if (name.size() > 1 && name.back() == '/') {
        name.pop_back();
    }
    return name;
}

char
LowerAscii(char c)
{
    return c >= 'A' && c <= 'Z' ? static_cast<char>(c - 'A' + 'a') : c;
}

// Directories first, then by name: ASCII letters without regard to case,
// other bytes as they are.
bool
EntryLess(const EntryResult &a, const EntryResult &b)
{
    if (a.isDirectory != b.isDirectory) {
        return a.isDirectory;
    }
    const size_t n = std::min(a.name.size(), b.name.size());
    for (size_t i = 0; i < n; ++i) {
        const unsigned char ca =
            static_cast<unsigned char>(LowerAscii(a.name[i]));
        const unsigned char cb =
            static_cast<unsigned char>(LowerAscii(b.name[i]));
        if (ca != cb) {
            return ca < cb;
        }
    }
    if (a.name.size() != b.name.size()) {
        return a.name.size() < b.name.size();
    }
    return a.name < b.name;
}

#if defined(_WIN32)
std::wstring
Wide(const std::string &utf8)
{
    const int size = MultiByteToWideChar(
        CP_UTF8, 0, utf8.data(), static_cast<int>(utf8.size()), nullptr, 0);
    std::wstring wide(static_cast<size_t>(size), L'\0');
    MultiByteToWideChar(CP_UTF8, 0, utf8.data(), static_cast<int>(utf8.size()),
                        wide.data(), size);
    return wide;
}

std::string
Narrow(const wchar_t *wide)
{
    const int size =
        WideCharToMultiByte(CP_UTF8, 0, wide, -1, nullptr, 0, nullptr, nullptr);
    std::string utf8(static_cast<size_t>(size > 0 ? size - 1 : 0), '\0');
    WideCharToMultiByte(CP_UTF8, 0, wide, -1, utf8.data(), size, nullptr,
                        nullptr);
    return utf8;
}
#endif

// The file backend fails a whole listing when one entry cannot be read
// (a drive root's locked system files). This reads the directory natively
// and leaves such entries out.
bool
ListNatively(Request *request)
{
    std::string directory = request->address;
    if (directory.back() != '/') {
        directory.push_back('/');
    }
    const std::string native = NativePathOf(directory, HostPathStyle());
    std::vector<EntryResult> entries;
#if defined(_WIN32)
    WIN32_FIND_DATAW found;
    const HANDLE find = FindFirstFileW(Wide(native + "*").c_str(), &found);
    if (find == INVALID_HANDLE_VALUE) {
        return false;
    }
    do {
        if (std::wcscmp(found.cFileName, L".") == 0 ||
            std::wcscmp(found.cFileName, L"..") == 0) {
            continue;
        }
        EntryResult entry;
        entry.name = Narrow(found.cFileName);
        entry.isDirectory =
            (found.dwFileAttributes & FILE_ATTRIBUTE_DIRECTORY) != 0;
        entry.address = directory + EncodeSegment(entry.name) +
                        (entry.isDirectory ? "/" : "");
        if (!entry.isDirectory) {
            entry.hasSize = true;
            entry.size = (static_cast<uint64_t>(found.nFileSizeHigh) << 32) |
                         found.nFileSizeLow;
        }
        // FILETIME counts 100 ns from 1601; the Unix epoch is this far in.
        const uint64_t ticks =
            (static_cast<uint64_t>(found.ftLastWriteTime.dwHighDateTime)
             << 32) |
            found.ftLastWriteTime.dwLowDateTime;
        const uint64_t epoch = 116444736000000000ull;
        if (ticks >= epoch) {
            entry.hasModified = true;
            entry.modified = (ticks - epoch) * 100;
        }
        entries.push_back(std::move(entry));
    } while (FindNextFileW(find, &found));
    FindClose(find);
#else
    std::error_code error;
    std::filesystem::directory_iterator it(
        std::filesystem::u8path(native),
        std::filesystem::directory_options::skip_permission_denied, error);
    if (error) {
        return false;
    }
    for (const std::filesystem::directory_iterator end; it != end;
         it.increment(error)) {
        if (error) {
            break;
        }
        EntryResult entry;
        entry.name = it->path().filename().u8string();
        std::error_code ignored;
        entry.isDirectory = it->is_directory(ignored);
        entry.address = directory + EncodeSegment(entry.name) +
                        (entry.isDirectory ? "/" : "");
        if (!entry.isDirectory) {
            const uintmax_t size = it->file_size(ignored);
            entry.hasSize = !ignored;
            entry.size = entry.hasSize ? size : 0;
        }
        entries.push_back(std::move(entry));
    }
#endif
    request->entries = std::move(entries);
    return true;
}

bool
ReadWhole(const std::string &path, std::vector<uint8_t> *out)
{
#if defined(_WIN32)
    FILE *file = nullptr;
    if (_wfopen_s(&file, Wide(path).c_str(), L"rb") != 0) {
        file = nullptr;
    }
#else
    FILE *file = std::fopen(path.c_str(), "rb");
#endif
    if (!file) {
        return false;
    }
    bool ok = true;
    uint8_t buffer[1 << 16];
    for (;;) {
        const size_t count = std::fread(buffer, 1, sizeof buffer, file);
        out->insert(out->end(), buffer, buffer + count);
        if (count < sizeof buffer) {
            ok = std::ferror(file) == 0;
            break;
        }
    }
    std::fclose(file);
    return ok;
}

// ---- SDK callbacks (runtime worker threads) ----------------------------

void
OnRootInfo(OvStorage_Status status, OvStorage_RootInfo *root,
           const OvStorage_Error *, void *user)
{
    Request *request = static_cast<Request *>(user);
    // The operation itself succeeded; without an answer here the object is
    // reported read-only.
    request->info.writable = status == OvStorage_Status_Ok && root &&
                             root->capabilities.supports_write;
    ovstorage_root_info_destroy(root);
    Publish(request);
    EndCallback(request);
}

void
FinishInfo(Request *request, bool writableKnown)
{
    request->hasInfo = true;
    if (writableKnown) {
        Publish(request);
    } else {
        ContinueWith(request, Next::RootInfo);
    }
}

void
OnStat(OvStorage_Status status, OvStorage_Info *info,
       const OvStorage_Error *error, void *user)
{
    Request *request = static_cast<Request *>(user);
    if (status == OvStorage_Status_Ok) {
        NoteAnswered(request);
        FinishInfo(request, FillInfo(&request->info, info, request->address));
    } else if (status == OvStorage_Status_NotFound) {
        request->info.address = request->address;
        FinishInfo(request, false);
    } else {
        FailWith(request, status, error);
    }
    ovstorage_info_destroy(info);
    EndCallback(request);
}

void
OnList(OvStorage_Status status, OvStorage_List *list,
       const OvStorage_Error *error, void *user)
{
    Request *request = static_cast<Request *>(user);
    bool more = false;
    if (status == OvStorage_Status_Ok && list) {
        NoteAnswered(request);
        for (size_t i = 0; i < list->len; ++i) {
            const OvStorage_Info &item = list->items[i];
            EntryResult entry;
            entry.address = item.address ? item.address : "";
            entry.name = NameOf(entry.address);
            entry.isDirectory = item.kind != OvStorage_ObjectKind_File;
            if (SchemeOf(entry.address) == "hf") {
                // The Hub names a directory without the slash and spells a
                // pinned child's revision its own way.
                const size_t end =
                    std::min(entry.address.find('?'), entry.address.size());
                if (entry.isDirectory && end && entry.address[end - 1] != '/') {
                    entry.address.insert(end, 1, '/');
                }
                std::string normalized;
                if (NormalizeAddress(entry.address, std::string_view(),
                                     HostPathStyle(), &normalized,
                                     nullptr) == OVRIG_OK) {
                    entry.address = std::move(normalized);
                }
            }
            entry.hasSize = item.has_size && !entry.isDirectory;
            entry.size = entry.hasSize ? item.size : 0;
            entry.hasModified = item.has_mtime_unix_nanos;
            entry.modified = item.mtime_unix_nanos;
            request->entries.push_back(std::move(entry));
        }
        if (list->next_page_token && *list->next_page_token) {
            request->pageToken = list->next_page_token;
            more = true;
        }
    }
    ovstorage_list_destroy(list);
    if (more) {
        ContinueWith(request, Next::ListPage);
    } else if (status == OvStorage_Status_Ok ||
               (status == OvStorage_Status_PermissionDenied &&
                SchemeOf(request->address) == "file" &&
                ListNatively(request))) {
        std::sort(request->entries.begin(), request->entries.end(), EntryLess);
        Publish(request);
    } else {
        FailWith(request, status, error);
    }
    EndCallback(request);
}

void
OnLocal(OvStorage_Status status, OvStorage_LocalDelegate *delegate,
        const OvStorage_Error *error, void *user)
{
    Request *request = static_cast<Request *>(user);
    if (status != OvStorage_Status_Ok || !delegate) {
        ovstorage_local_delegate_destroy(delegate);
        FailWith(request, status, error);
        EndCallback(request);
        return;
    }
    NoteAnswered(request);
    const char *path = ovstorage_local_delegate_path(delegate);
    request->localPath = path ? path : "";
#if defined(_WIN32)
    std::replace(request->localPath.begin(), request->localPath.end(), '/',
                 '\\');
#endif
    const bool writableKnown =
        FillInfo(&request->info, ovstorage_local_delegate_info(delegate),
                 request->address);
    request->delegate.store(delegate);
    if (request->detached.load()) {
        ovstorage_local_delegate_destroy(request->delegate.exchange(nullptr));
    }
    FinishInfo(request, writableKnown);
    EndCallback(request);
}

void
OnWrite(OvStorage_Status status, OvStorage_Info *info,
        const OvStorage_Error *error, void *user)
{
    Request *request = static_cast<Request *>(user);
    if (status == OvStorage_Status_Ok) {
        FillInfo(&request->info, info, request->address);
        request->info.writable = true;
        request->hasInfo = true;
        Publish(request);
    } else {
        FailWith(request, status, error);
    }
    ovstorage_info_destroy(info);
    EndCallback(request);
}

void
OnRoots(OvStorage_Status status, OvStorage_RootInfoList *list,
        const OvStorage_Error *error, void *user)
{
    Request *request = static_cast<Request *>(user);
    if (status == OvStorage_Status_Ok && list) {
        for (size_t i = 0; i < list->len; ++i) {
            const OvStorage_RootInfo &item = list->items[i];
            RootResult root;
            root.address = item.root ? item.root : "";
            root.backend = item.layer_kind ? item.layer_kind : "";
            root.local = root.backend == "file";
            root.writable = item.capabilities.supports_write;
            root.listable = item.capabilities.supports_list;
            root.hidden =
                !item.visible ||
                item.visibility != OvStorage_AddressVisibility_Visible;
            root.name = item.display_name && *item.display_name
                            ? item.display_name
                            : RootName(root.address);
            if (std::find(request->unanswered.begin(),
                          request->unanswered.end(),
                          root.address) != request->unanswered.end()) {
                root.hidden = true;
            }
            request->roots.push_back(std::move(root));
        }
        std::sort(request->roots.begin(), request->roots.end(),
                  [](const RootResult &a, const RootResult &b) {
                      if (a.local != b.local) {
                          return a.local;
                      }
                      return a.address < b.address;
                  });
        Publish(request);
    } else {
        FailWith(request, status, error);
    }
    ovstorage_root_info_list_destroy(list);
    EndCallback(request);
}

void
OnRootAdded(OvStorage_Status status, OvStorage_Connection *connection,
            const OvStorage_Error *error, void *user)
{
    RootState *root = static_cast<RootState *>(user);
    Core *core = root->core;
    const char *name = error ? ovstorage_error_code_name(error) : nullptr;
    // Another connection already serving the root is what was wanted.
    root->ok = status == OvStorage_Status_Ok ||
               (name && std::strcmp(name, "RouteConflict") == 0);
    root->addedId.clear();
    root->awaitingAuth = false;
    if (!root->ok) {
        const Failure failure = FailureOf(status, error);
        root->status = failure.status;
        root->detail = failure.detail;
        root->message = MessageOf(status, error);
    } else if (status == OvStorage_Status_Ok && connection) {
        root->addedId = connection->id ? connection->id : "";
        root->awaitingAuth =
            connection->auth_state_kind ==
                OvStorage_ConnectionAuthStateKind_AwaitingAuth ||
            connection->auth_state_kind ==
                OvStorage_ConnectionAuthStateKind_AuthFailed;
    }
    ovstorage_connection_destroy(connection);
    // After a shutdown the dispatcher has already failed the waiters.
    if (core->intake.Push(root)) {
        core->wake.Post();
    }
    core->inFlight.fetch_sub(1);
    CoreDrop(core);
}

void
OnRootRemoved(OvStorage_Status, const OvStorage_Error *, void *user)
{
    RootState *root = static_cast<RootState *>(user);
    Core *core = root->core;
    if (core->intake.Push(root)) {
        core->wake.Post();
    }
    core->inFlight.fetch_sub(1);
    CoreDrop(core);
}

// A put's first step, on a thread of its own; it holds the turn like a
// callback.
void
ReadForPut(Request *request)
{
    if (request->cancelRequested.load()) {
        Fail(request, OVRIG_ERROR, OVRIG_STORAGE_CANCELLED,
             "cancelled before the write");
    } else if (!ReadWhole(request->putPath, &request->putBytes)) {
        Fail(request, OVRIG_ERROR, OVRIG_STORAGE_LOCAL_IO,
             "cannot read " + request->putPath);
    } else {
        ContinueWith(request, Next::PutWrite);
    }
    EndCallback(request);
}

// ---- The dispatcher ----------------------------------------------------

// Hands the request's operation to the SDK. The callback gets a reference
// and the turn.
void
Issue(Core *core, Request *request)
{
    request->refs.fetch_add(1);
    core->inFlight.fetch_add(1);
    if (request->op == Op::Put && request->next == Next::None) {
        // A save can be large: its file is read off the dispatcher, so
        // the requests behind it are not held up.
        std::thread(ReadForPut, request).detach();
        return;
    }
    const char *address = request->address.c_str();
    if (request->next == Next::RootInfo) {
        ovstorage_root_info_for(core->handle, address, request->token,
                                OnRootInfo, request);
        return;
    }
    switch (request->op) {
    case Op::Stat:
        ovstorage_stat(core->handle, address, nullptr, request->token, OnStat,
                       request);
        break;
    case Op::List: {
        OvStorage_ListOptions options = {};
        options.page_token = request->next == Next::ListPage
                                 ? request->pageToken.c_str()
                                 : nullptr;
        ovstorage_list(core->handle, address, &options, request->token, OnList,
                       request);
        break;
    }
    case Op::Fetch:
        ovstorage_read_local_file(core->handle, address, nullptr,
                                  request->token, OnLocal, request);
        break;
    case Op::Put: {
        OvStorage_WriteOptions options = {};
        options.no_overwrite = request->noOverwrite;
        options.has_size_hint = true;
        options.size_hint = request->putBytes.size();
        options.if_match_etag =
            request->ifMatch.empty() ? nullptr : request->ifMatch.c_str();
        ovstorage_write(core->handle, address, request->putBytes.data(),
                        request->putBytes.size(), &options, request->token,
                        OnWrite, request);
        // The SDK copied them before it returned.
        std::vector<uint8_t>().swap(request->putBytes);
        break;
    }
    case Op::Roots:
        for (const auto &entry : core->roots) {
            if (entry.second->hub &&
                !entry.second->answered.load(std::memory_order_relaxed)) {
                request->unanswered.push_back(entry.first);
            }
        }
        ovstorage_list_address_roots(core->handle, request->token, OnRoots,
                                     request);
        break;
    }
}

std::string
Environment(const char *name)
{
#if defined(_WIN32)
    const std::wstring wide = Wide(name);
    std::wstring value(GetEnvironmentVariableW(wide.c_str(), nullptr, 0),
                       L'\0');
    if (value.empty()) {
        return std::string();
    }
    value.resize(GetEnvironmentVariableW(wide.c_str(), value.data(),
                                         static_cast<DWORD>(value.size())));
    return Narrow(value.c_str());
#else
    const char *value = std::getenv(name);
    return value ? value : "";
#endif
}

std::string
Trimmed(const std::string &text)
{
    const char *const space = " \t\r\n";
    const size_t begin = text.find_first_not_of(space);
    if (begin == std::string::npos) {
        return std::string();
    }
    return text.substr(begin, text.find_last_not_of(space) - begin + 1);
}

struct HubToken {
    std::string value;  // empty: anonymous
    std::string source; // where it was found, for messages
};

// The token the Hub's own tools would use: HF_TOKEN, else the file their
// login writes (HF_TOKEN_PATH, $HF_HOME/token, ~/.cache/huggingface/token).
HubToken
ReadHubToken()
{
    HubToken token;
    token.value = Trimmed(Environment("HF_TOKEN"));
    if (!token.value.empty()) {
        token.source = "the HF_TOKEN environment variable";
        return token;
    }
    std::string path = Environment("HF_TOKEN_PATH");
    if (path.empty()) {
        const std::string hubHome = Environment("HF_HOME");
        if (!hubHome.empty()) {
            path = hubHome + "/token";
        } else {
#if defined(_WIN32)
            const std::string home = Environment("USERPROFILE");
#else
            const std::string home = Environment("HOME");
#endif
            if (home.empty()) {
                return token;
            }
            path = home + "/.cache/huggingface/token";
        }
    }
    std::vector<uint8_t> bytes;
    if (ReadWhole(path, &bytes) && bytes.size() <= 4096) {
        token.value = Trimmed(std::string(bytes.begin(), bytes.end()));
        std::fill(bytes.begin(), bytes.end(), uint8_t(0));
    }
    if (!token.value.empty()) {
#if defined(_WIN32)
        std::replace(path.begin(), path.end(), '/', '\\');
#endif
        token.source = "the token file " + path;
    }
    return token;
}

void
SetConfig(OvStorage_ConnectionRequest *request, const char *key,
          const std::string &text)
{
    OvStorage_ConfigValue *value =
        ovstorage_config_value_create_string(text.c_str());
    if (!ovstorage_connection_request_add_config(request, key, value)) {
        ovstorage_config_value_destroy(value);
    }
}

const char *const kHubLogin =
    "set HF_TOKEN or run the Hub login (hf auth login), then retry";

// One connection serves one repository, read-only. The token is only ever
// handed to the SDK: no message holds it.
OvStorage_ConnectionRequest *
HubConnection(RootState *root)
{
    std::string type;
    std::string id;
    HubRepoOf(root->root, &type, &id);
    OvStorage_ConnectionRequest *request =
        ovstorage_connection_request_create("huggingface");
    SetConfig(request, "repo_id", id);
    SetConfig(request, "repo_type", type);
    ovstorage_connection_request_set_display_name(request,
                                                  RootName(root->root).c_str());

    HubToken token = ReadHubToken();
    root->tried = true;
    root->hasToken = !token.value.empty();
    root->tokenHash = std::hash<std::string>()(token.value);
    root->attempted = std::chrono::steady_clock::now();
    if (root->hasToken) {
        OvStorage_SecretValue *secret = ovstorage_secret_value_create_bytes(
            reinterpret_cast<const uint8_t *>(token.value.data()),
            token.value.size());
        if (!ovstorage_connection_request_add_credential(request, "token",
                                                         secret)) {
            ovstorage_secret_value_destroy(secret);
        }
        std::fill(token.value.begin(), token.value.end(), '\0');
        root->authHint = "Hugging Face did not accept the token from " +
                         token.source + " for " + id + ": " + kHubLogin;
    } else {
        root->authHint = id +
                         " needs a Hugging Face token (it is private or "
                         "gated, or does not exist) and none was found: " +
                         kHubLogin;
    }
    return request;
}

void
AddRoot(Core *core, RootState *root)
{
    const bool file = SchemeOf(root->root) == "file";
    const char *kind = root->hub ? "huggingface" : file ? "file" : "http";
    OvStorage_ConnectionRequest *request = nullptr;
    if (root->hub) {
        request = HubConnection(root);
    } else {
        request = ovstorage_connection_request_create(kind);
        SetConfig(request, file ? "root" : "root_url", root->root);
        ovstorage_connection_request_set_display_name(
            request, RootName(root->root).c_str());
    }
    root->state = RootState::State::Adding;
    core->refs.fetch_add(1);
    core->inFlight.fetch_add(1);
    ovstorage_add_connection(core->handle, kind, &request, nullptr, OnRootAdded,
                             root);
    ovstorage_connection_request_destroy(request);
}

// A changed or newly found token cannot be put on a live connection (the
// plugin refuses anonymous to tokened), so the connection is replaced.
void
Reconnect(Core *core, RootState *root)
{
    if (root->connectionId.empty()) {
        AddRoot(core, root);
        return;
    }
    root->state = RootState::State::Removing;
    core->refs.fetch_add(1);
    core->inFlight.fetch_add(1);
    ovstorage_remove_connection(core->handle, "huggingface",
                                root->connectionId.c_str(), nullptr,
                                OnRootRemoved, root);
    root->connectionId.clear();
}

// How long a token the Hub refused is taken as still refused.
constexpr std::chrono::seconds kHubRetry(5);

void
Start(Core *core, Request *request)
{
    request->live = true;
    request->liveNext = core->liveHead;
    if (core->liveHead) {
        core->liveHead->livePrev = request;
    }
    core->liveHead = request;

    request->token = ovstorage_cancel_token_create();
    if (request->cancelRequested.load()) {
        ovstorage_cancel_token_cancel(request->token);
        request->cancelSent = true;
    }

    if (request->op == Op::Roots) {
        Issue(core, request);
        return;
    }
    if (!core->haveRouter && SchemeOf(request->address) != "file") {
        // The file backend alone would call the address malformed.
        Fail(request, OVRIG_UNAVAILABLE, OVRIG_STORAGE_NO_ROUTE,
             "no backend serves " + request->address +
                 ": the routing plugin did not load");
        return;
    }
    const std::string_view scheme = SchemeOf(request->root);
    const bool hub = scheme == "hf";
    if (scheme != "file" && (hub ? !core->haveHub : !core->haveHttp)) {
        Issue(core, request);
        return;
    }
    std::unique_ptr<RootState> &slot = core->roots[request->root];
    if (!slot) {
        slot = std::make_unique<RootState>();
        slot->core = core;
        slot->root = request->root;
        slot->hub = hub;
        slot->state = RootState::State::Failed;
    }
    RootState *root = slot.get();
    bool tokenChanged = false;
    if (hub && root->tried &&
        (root->state == RootState::State::Ready ||
         root->state == RootState::State::Failed)) {
        HubToken token = ReadHubToken();
        tokenChanged = root->hasToken != !token.value.empty() ||
                       root->tokenHash != std::hash<std::string>()(token.value);
        std::fill(token.value.begin(), token.value.end(), '\0');
    }
    switch (root->state) {
    case RootState::State::Ready:
        if (!tokenChanged || root->connectionId.empty()) {
            request->authHint = root->authHint;
            request->rootAnswered = hub ? &root->answered : nullptr;
            Issue(core, request);
            break;
        }
        Reconnect(core, root);
        request->refs.fetch_add(1);
        root->waiters.push_back(request);
        break;
    case RootState::State::Failed:
        if (root->parked && !tokenChanged &&
            std::chrono::steady_clock::now() - root->attempted < kHubRetry) {
            Fail(request, root->status, root->detail, root->message);
            break;
        }
        // A drive may have been plugged in since, or a token written:
        // every request tries again.
        Reconnect(core, root);
        [[fallthrough]];
    case RootState::State::Adding:
    case RootState::State::Removing:
        request->refs.fetch_add(1);
        root->waiters.push_back(request);
        break;
    }
}

void
ProcessRoot(Core *core, RootState *root, bool closed)
{
    if (closed) {
        return;
    }
    if (root->state == RootState::State::Removing) {
        AddRoot(core, root);
        return;
    }
    if (root->hub) {
        root->connectionId = root->addedId;
        root->parked = root->ok && root->awaitingAuth;
        if (root->parked) {
            // The Hub answered the token with 401; the connection routes
            // nothing until it is replaced.
            root->ok = false;
            root->status = OVRIG_ERROR;
            root->detail = OVRIG_STORAGE_AUTH_REQUIRED;
            root->message = root->authHint;
        }
    }
    root->state = root->ok ? RootState::State::Ready : RootState::State::Failed;
    std::vector<Request *> waiters;
    waiters.swap(root->waiters);
    for (Request *request : waiters) {
        if (root->ok) {
            request->authHint = root->authHint;
            request->rootAnswered = root->hub ? &root->answered : nullptr;
            Issue(core, request);
        } else {
            Fail(request, root->status, root->detail, root->message);
        }
        DropOnDispatcher(request);
    }
}

void
ProcessRequest(Core *core, Request *request, bool closed)
{
    if (request->dead) {
        Dispose(request, true);
        return;
    }
    // Cleared before any state is read: a poke that finds it set knows the
    // states it stored first are still to be read.
    request->queued.store(false);
    int expected = kStageNew;
    if (closed) {
        if (request->stage.compare_exchange_strong(expected, kStageInFlight)) {
            Fail(request, OVRIG_ERROR, OVRIG_STORAGE_SHUT_DOWN, kShutDown);
        } else if (expected = kStageContinue;
                   request->stage.compare_exchange_strong(expected,
                                                          kStageInFlight)) {
            Fail(request, OVRIG_ERROR, OVRIG_STORAGE_SHUT_DOWN, kShutDown);
        }
        DropOnDispatcher(request);
        return;
    }
    if (request->token && !request->cancelSent &&
        request->cancelRequested.load()) {
        ovstorage_cancel_token_cancel(request->token);
        request->cancelSent = true;
    }
    if (request->stage.compare_exchange_strong(expected, kStageInFlight)) {
        Start(core, request);
    } else if (expected = kStageContinue;
               request->stage.compare_exchange_strong(expected,
                                                      kStageInFlight)) {
        Issue(core, request);
    }
    DropOnDispatcher(request);
}

void
Process(Core *core, Node *list, bool closed)
{
    while (list) {
        Node *next = list->next.load(std::memory_order_relaxed);
        if (list->kind == Node::Kind::Request) {
            ProcessRequest(core, static_cast<Request *>(list), closed);
        } else {
            ProcessRoot(core, static_cast<RootState *>(list), closed);
        }
        list = next;
    }
}

void
Run(Core *core)
{
    for (;;) {
        core->wake.Wait();
        const bool stop = core->shutdown.load();
        Process(core, core->intake.Take(stop), stop);
        if (stop) {
            break;
        }
    }
    // Nothing reaches the intake any more. Fail what waits on a root,
    // cancel what is in flight and give back every lease.
    for (auto &entry : core->roots) {
        for (Request *request : entry.second->waiters) {
            Fail(request, OVRIG_ERROR, OVRIG_STORAGE_SHUT_DOWN, kShutDown);
            DropOnDispatcher(request);
        }
        entry.second->waiters.clear();
    }
    for (Request *request = core->liveHead; request;
         request = request->liveNext) {
        request->detached.store(true);
        ovstorage_cancel_token_cancel(request->token);
        ovstorage_local_delegate_destroy(request->delegate.exchange(nullptr));
    }
    // Cancelled operations answer promptly; a backend that does not is
    // left to finish on its own, which the SDK allows.
    for (int i = 0; i < 5000 && core->inFlight.load() != 0; ++i) {
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    Node *dead = core->graveyard.Take(true);
    while (dead) {
        Node *next = dead->next.load(std::memory_order_relaxed);
        Dispose(static_cast<Request *>(dead), false);
        dead = next;
    }
}

// ---- Building the stack --------------------------------------------------

std::string
TomlString(const std::string &text)
{
    std::string out = "\"";
    for (const char c : text) {
        if (c == '"' || c == '\\') {
            out.push_back('\\');
            out.push_back(c);
        } else if (static_cast<unsigned char>(c) < 0x20) {
            char escape[8];
            std::snprintf(escape, sizeof escape, "\\u%04X",
                          static_cast<unsigned>(c));
            out += escape;
        } else {
            out.push_back(c);
        }
    }
    out.push_back('"');
    return out;
}

std::string
PluginFile(const std::string &directory, const char *name)
{
#if defined(_WIN32)
    return directory + "/ovstorage_plugin_" + name + ".dll";
#elif defined(__APPLE__)
    return directory + "/libovstorage_plugin_" + name + ".dylib";
#else
    return directory + "/libovstorage_plugin_" + name + ".so";
#endif
}

// An absolute directory with '/' separators, created when missing.
bool
PrepareDirectory(const std::string &path, std::string *out, std::string *error)
{
    std::error_code code;
    const std::filesystem::path absolute =
        std::filesystem::absolute(std::filesystem::u8path(path), code);
    if (!code) {
        std::filesystem::create_directories(absolute, code);
    }
    if (code) {
        *error = "cannot create " + path + ": " + code.message();
        return false;
    }
    *out = absolute.generic_u8string();
    return true;
}

// The file roots to connect up front: every drive that answers, or "/".
std::vector<std::string>
LocalRoots()
{
    std::vector<std::string> roots;
#if defined(_WIN32)
    const DWORD mask = GetLogicalDrives();
    DWORD oldMode = 0;
    // An empty card reader must not raise a dialog.
    SetThreadErrorMode(SEM_FAILCRITICALERRORS, &oldMode);
    for (int i = 0; i < 26; ++i) {
        if (!(mask & (1u << i))) {
            continue;
        }
        const wchar_t path[] = {static_cast<wchar_t>(L'A' + i), L':', L'\\', 0};
        const UINT type = GetDriveTypeW(path);
        if (type == DRIVE_UNKNOWN || type == DRIVE_NO_ROOT_DIR ||
            GetFileAttributesW(path) == INVALID_FILE_ATTRIBUTES) {
            continue;
        }
        roots.push_back(std::string("file:///") + static_cast<char>('A' + i) +
                        ":/");
    }
    SetThreadErrorMode(oldMode, nullptr);
#else
    roots.push_back("file:///");
#endif
    return roots;
}

struct PluginSpec {
    const char *name;      // the plugin's file name stem and its backend name
    const char *layer;     // the backend layer it adds to the router, or null
    const char *anonymous; // the scheme of its anonymous fallback, or null
};

const PluginSpec kPlugins[] = {
    {"core", nullptr, nullptr},
    {"http", "http", nullptr},
    {"cache", nullptr, nullptr},
    {"s3", "s3", "s3"},
    {"azure", "azure", "azure"},
    {"gcs", "gcs", "gs"},
    {"huggingface", "huggingface", nullptr},
    {"nucleus", "nucleus", nullptr},
    {"opendal", "opendal", nullptr},
};

void
Teardown(Core *core)
{
    ovstorage_layer_handle_destroy(core->handle);
    ovstorage_stack_config_destroy(core->config);
    ovstorage_registry_destroy(core->registry);
    for (OvStorage_Plugin *plugin : core->plugins) {
        ovstorage_plugin_destroy(plugin);
    }
    core->handle = nullptr;
    core->config = nullptr;
    core->registry = nullptr;
    core->plugins.clear();
}

} // namespace

bool
Available()
{
    return true;
}

ovrig_status_t
CreateCore(const Options &options, Core **out, std::string *error)
{
    std::string cacheDir;
    std::string stateDir;
    if (!PrepareDirectory(options.cacheDir, &cacheDir, error) ||
        !PrepareDirectory(options.stateDir, &stateDir, error)) {
        return OVRIG_ERROR;
    }
    OvStorage_Error sdkError = {};
    if (!options.authDir.empty()) {
        std::string authDir;
        if (!PrepareDirectory(options.authDir, &authDir, error)) {
            return OVRIG_ERROR;
        }
#if defined(_WIN32)
        std::replace(authDir.begin(), authDir.end(), '/', '\\');
#endif
        OvStorage_InitAuthSubstrateOptions auth = {};
        auth.auth_dir = authDir.c_str();
        const OvStorage_Status status =
            ovstorage_init_auth_substrate(&auth, &sdkError);
        if (status != OvStorage_Status_Ok) {
            *error = "cannot use the credential directory " + authDir + ": " +
                     TakeError(status, &sdkError);
            return OVRIG_ERROR;
        }
    }

    auto core = std::make_unique<Core>();
    core->registry = ovstorage_registry_create();
    core->backends.push_back({"file", "", true});
    const std::string pluginDir = options.pluginDir.empty()
                                      ? std::string(OVRIG_OVSTORAGE_PLUGIN_DIR)
                                      : options.pluginDir;
    std::vector<const PluginSpec *> loaded;
    for (const PluginSpec &spec : kPlugins) {
        OvStorage_Plugin *plugin = nullptr;
        const std::string file = PluginFile(pluginDir, spec.name);
        OvStorage_Status status =
            ovstorage_load_plugin(file.c_str(), false, &plugin, &sdkError);
        if (status == OvStorage_Status_Ok) {
            status = ovstorage_registry_add_plugin(core->registry, plugin,
                                                   &sdkError);
        }
        if (status == OvStorage_Status_Ok) {
            core->plugins.push_back(plugin);
            core->backends.push_back({spec.name, "", true});
            loaded.push_back(&spec);
        } else {
            ovstorage_plugin_destroy(plugin);
            core->backends.push_back(
                {spec.name, file + ": " + TakeError(status, &sdkError), false});
        }
    }
    const auto has = [&](const char *name) {
        return std::any_of(loaded.begin(), loaded.end(),
                           [&](const PluginSpec *spec) {
                               return std::strcmp(spec->name, name) == 0;
                           });
    };
    core->haveRouter = has("core");
    core->haveHttp = has("http");
    core->haveHub = has("huggingface");
    const bool haveCache = has("cache");

    // byte_cache -> redirect_follower -> router -> backends, less whatever
    // did not load; without the router the file backend is the whole stack.
    std::string toml = "[ovstorage]\nroot = ";
    if (!core->haveRouter) {
        toml += "\"file\"\n\n";
    } else {
        const char *below = core->haveHttp ? "redirect_follower" : "router";
        toml += haveCache ? "\"byte_cache\"\n\n"
                          : std::string("\"") + below + "\"\n\n";
        if (haveCache) {
            toml += "[ovstorage.layers.byte_cache]\ninner = \"" +
                    std::string(below) +
                    "\"\ncache_root = " + TomlString(cacheDir) +
                    "\nstate_root = " + TomlString(stateDir) + "\n\n";
        }
        if (core->haveHttp) {
            toml += "[ovstorage.layers.redirect_follower]\n"
                    "inner = \"router\"\n\n";
        }
        toml += "[ovstorage.layers.router]\nchildren = [\"file\"";
        for (const PluginSpec *spec : loaded) {
            if (spec->layer) {
                toml += std::string(", \"") + spec->layer + "\"";
            }
        }
        toml += "]\n\n";
        for (const PluginSpec *spec : loaded) {
            if (!spec->layer) {
                continue;
            }
            toml += std::string("[ovstorage.layers.") + spec->layer + "]\n";
            if (spec->anonymous && options.anonymousCloud) {
                toml += std::string("anonymous_fallback = [\"") +
                        spec->anonymous + "\"]\n";
            }
            toml += "\n";
        }
    }
    toml += "[ovstorage.layers.file]\n\n";
    for (const std::string &root : LocalRoots()) {
        toml += "[[ovstorage.connections]]\nbackend_kind = \"file\"\n"
                "config = { root = " +
                TomlString(root) + " }\n\n";
        auto state = std::make_unique<RootState>();
        state->core = core.get();
        state->root = root;
        state->state = RootState::State::Ready;
        core->roots[root] = std::move(state);
    }
    toml += options.connectionsToml;
    toml += "\n";

    OvStorage_Status status = ovstorage_stack_config_from_toml_str(
        toml.c_str(), &core->config, &sdkError);
    if (status == OvStorage_Status_Ok) {
        status = ovstorage_stack_build_from_config(
            core->config, core->registry, nullptr, &core->handle, &sdkError);
    }
    if (status != OvStorage_Status_Ok) {
        const Failure failure = FailureOf(status, &sdkError);
        *error =
            "cannot build the storage stack: " + TakeError(status, &sdkError);
        Teardown(core.get());
        return failure.status == OVRIG_INVALID_ARGUMENT ? OVRIG_INVALID_ARGUMENT
                                                        : OVRIG_ERROR;
    }
    Core *raw = core.release();
    raw->thread = std::thread(Run, raw);
    *out = raw;
    return OVRIG_OK;
}

void
DestroyCore(Core *core)
{
    core->shutdown.store(true);
    core->wake.Post();
    core->thread.join();
    Teardown(core);
    CoreDrop(core);
}

const std::vector<BackendResult> &
Backends(const Core *core)
{
    return core->backends;
}

void
Submit(Core *core, Request *request)
{
    request->core = core;
    core->refs.fetch_add(1);
    Poke(request);
}

void
Cancel(Request *request)
{
    if (request->published.load(std::memory_order_acquire)) {
        return;
    }
    request->cancelRequested.store(true);
    Poke(request);
}

void
Release(Request *request)
{
    Drop(request);
}

} // namespace ovrigStorage

#else // !OVRIG_HAVE_OVSTORAGE

namespace ovrigStorage {

struct Core {
    std::vector<BackendResult> backends;
};

bool
Available()
{
    return false;
}

ovrig_status_t
CreateCore(const Options &, Core **, std::string *error)
{
    *error = "built without the ovstorage SDK (OVRIG_WITH_OVSTORAGE)";
    return OVRIG_UNAVAILABLE;
}

void
DestroyCore(Core *)
{
}

const std::vector<BackendResult> &
Backends(const Core *core)
{
    return core->backends;
}

void
Submit(Core *, Request *)
{
}

void
Cancel(Request *)
{
}

void
Release(Request *)
{
}

} // namespace ovrigStorage

#endif
