// ovrig/storage.h. The calls here run on the owner thread: they check
// arguments, normalise addresses, push requests at the dispatcher
// (engine.cpp) and read results the dispatcher's side has published.
#include "ovrig/storage.h"

#include "address.h"
#include "engine.h"

#include <cstring>
#include <filesystem>
#include <memory>
#include <string>
#include <utility>

using namespace ovrigStorage;

struct ovrig_storage {
    Core *core = nullptr;
};

namespace {

thread_local std::string tLastError;

ovrig_status_t
Fail(ovrig_status_t status, std::string message)
{
    tLastError = std::move(message);
    return status;
}

std::string
Text(ovrig_str_t text)
{
    return text.data ? std::string(text.data, text.size) : std::string();
}

ovrig_str_t
View(const std::string &text)
{
    return ovrig_str_t{text.data(), text.size()};
}

ovrig_status_t
Normalize(ovrig_str_t address, ovrig_str_t baseDir, std::string *out)
{
    std::string base = Text(baseDir);
    if (base.empty()) {
        std::error_code code;
        base = std::filesystem::current_path(code).u8string();
    }
    std::string error;
    const ovrig_status_t status =
        NormalizeAddress(std::string_view(address.data ? address.data : "",
                                          address.data ? address.size : 0),
                         base, HostPathStyle(), out, &error);
    return status == OVRIG_OK ? status : Fail(status, std::move(error));
}

bool
Published(const ovrig_storage_request_t *request)
{
    return request && request->published.load(std::memory_order_acquire) != 0;
}

ovrig_status_t
Begin(ovrig_storage_t *storage, Op op, const ovrig_str_t *address,
      ovrig_storage_request_t **out, const char *call,
      std::unique_ptr<ovrig_storage_request> *request)
{
    if (!storage || !out) {
        return Fail(OVRIG_INVALID_ARGUMENT,
                    std::string(call) + ": null argument");
    }
    *out = nullptr;
    *request = std::make_unique<ovrig_storage_request>();
    (*request)->op = op;
    if (address) {
        const ovrig_status_t status =
            Normalize(*address, ovrig_str_t{nullptr, 0}, &(*request)->address);
        if (status != OVRIG_OK) {
            return status;
        }
        (*request)->root = RootOf((*request)->address, HostPathStyle());
    }
    return OVRIG_OK;
}

ovrig_status_t
Queue(ovrig_storage_t *storage, std::unique_ptr<ovrig_storage_request> request,
      ovrig_storage_request_t **out)
{
    *out = request.release();
    Submit(storage->core, *out);
    return OVRIG_OK;
}

ovrig_status_t
Simple(ovrig_storage_t *storage, Op op, const ovrig_str_t *address,
       ovrig_storage_request_t **out, const char *call)
{
    std::unique_ptr<ovrig_storage_request> request;
    const ovrig_status_t status =
        Begin(storage, op, address, out, call, &request);
    return status == OVRIG_OK ? Queue(storage, std::move(request), out)
                              : status;
}

} // namespace

extern "C" {

bool
ovrig_storage_available(void)
{
    return Available();
}

ovrig_str_t
ovrig_storage_last_error(void)
{
    return View(tLastError);
}

ovrig_status_t
ovrig_storage_normalize(ovrig_str_t address, ovrig_str_t base_dir, char *out,
                        size_t capacity, size_t *out_size)
{
    if (!out_size || (!out && capacity)) {
        return Fail(OVRIG_INVALID_ARGUMENT,
                    "ovrig_storage_normalize: null argument");
    }
    *out_size = 0;
    std::string normalized;
    const ovrig_status_t status = Normalize(address, base_dir, &normalized);
    if (status != OVRIG_OK) {
        return status;
    }
    *out_size = normalized.size();
    if (normalized.size() > capacity) {
        return Fail(OVRIG_INVALID_ARGUMENT,
                    "ovrig_storage_normalize: the buffer is too small");
    }
    std::memcpy(out, normalized.data(), normalized.size());
    return OVRIG_OK;
}

ovrig_status_t
ovrig_storage_create(const ovrig_storage_desc_t *desc,
                     ovrig_storage_t **out_storage)
{
    if (!desc || !out_storage) {
        return Fail(OVRIG_INVALID_ARGUMENT,
                    "ovrig_storage_create: null argument");
    }
    *out_storage = nullptr;
    if (desc->abi_version != OVRIG_ABI_VERSION) {
        return Fail(OVRIG_ABI_MISMATCH,
                    "ovrig_storage_create: ABI version mismatch");
    }
    if (!Available()) {
        return Fail(OVRIG_UNAVAILABLE,
                    "ovrig_storage_create: built without the ovstorage SDK "
                    "(OVRIG_WITH_OVSTORAGE)");
    }
    Options options;
    options.pluginDir = Text(desc->plugin_dir);
    options.cacheDir = Text(desc->cache_dir);
    options.stateDir = Text(desc->state_dir);
    options.authDir = Text(desc->auth_dir);
    options.connectionsToml = Text(desc->connections_toml);
    options.anonymousCloud = desc->anonymous_cloud;
    if (options.cacheDir.empty() || options.stateDir.empty()) {
        return Fail(OVRIG_INVALID_ARGUMENT,
                    "ovrig_storage_create: cache_dir and state_dir are "
                    "required");
    }
    auto storage = std::make_unique<ovrig_storage>();
    std::string error;
    const ovrig_status_t status = CreateCore(options, &storage->core, &error);
    if (status != OVRIG_OK) {
        return Fail(status, "ovrig_storage_create: " + error);
    }
    *out_storage = storage.release();
    return OVRIG_OK;
}

void
ovrig_storage_destroy(ovrig_storage_t *storage)
{
    if (!storage) {
        return;
    }
    DestroyCore(storage->core);
    delete storage;
}

uint32_t
ovrig_storage_backend_count(const ovrig_storage_t *storage)
{
    return storage ? static_cast<uint32_t>(Backends(storage->core).size()) : 0;
}

ovrig_status_t
ovrig_storage_backend(const ovrig_storage_t *storage, uint32_t index,
                      ovrig_storage_backend_t *out)
{
    if (!storage || !out) {
        return Fail(OVRIG_INVALID_ARGUMENT,
                    "ovrig_storage_backend: null argument");
    }
    const std::vector<BackendResult> &backends = Backends(storage->core);
    if (index >= backends.size()) {
        return Fail(OVRIG_NOT_FOUND, "ovrig_storage_backend: no such backend");
    }
    out->name = View(backends[index].name);
    out->message = View(backends[index].message);
    out->available = backends[index].available;
    return OVRIG_OK;
}

ovrig_status_t
ovrig_storage_stat(ovrig_storage_t *storage, ovrig_str_t address,
                   ovrig_storage_request_t **out)
{
    return Simple(storage, Op::Stat, &address, out, "ovrig_storage_stat");
}

ovrig_status_t
ovrig_storage_list(ovrig_storage_t *storage, ovrig_str_t address,
                   ovrig_storage_request_t **out)
{
    return Simple(storage, Op::List, &address, out, "ovrig_storage_list");
}

ovrig_status_t
ovrig_storage_fetch(ovrig_storage_t *storage, ovrig_str_t address,
                    ovrig_storage_request_t **out)
{
    return Simple(storage, Op::Fetch, &address, out, "ovrig_storage_fetch");
}

ovrig_status_t
ovrig_storage_put(ovrig_storage_t *storage, ovrig_str_t address,
                  ovrig_str_t local_path, ovrig_str_t if_match_etag,
                  bool no_overwrite, ovrig_storage_request_t **out)
{
    std::unique_ptr<ovrig_storage_request> request;
    const ovrig_status_t status =
        Begin(storage, Op::Put, &address, out, "ovrig_storage_put", &request);
    if (status != OVRIG_OK) {
        return status;
    }
    request->putPath = Text(local_path);
    request->ifMatch = Text(if_match_etag);
    request->noOverwrite = no_overwrite;
    if (request->putPath.empty() ||
        request->putPath.find('\0') != std::string::npos ||
        request->ifMatch.find('\0') != std::string::npos) {
        return Fail(OVRIG_INVALID_ARGUMENT,
                    "ovrig_storage_put: bad local path or etag");
    }
    if (no_overwrite && !request->ifMatch.empty()) {
        return Fail(OVRIG_INVALID_ARGUMENT,
                    "ovrig_storage_put: no_overwrite and if_match_etag are "
                    "one precondition or the other");
    }
    return Queue(storage, std::move(request), out);
}

ovrig_status_t
ovrig_storage_roots(ovrig_storage_t *storage, ovrig_storage_request_t **out)
{
    return Simple(storage, Op::Roots, nullptr, out, "ovrig_storage_roots");
}

ovrig_status_t
ovrig_storage_request_status(const ovrig_storage_request_t *request)
{
    if (!request) {
        return OVRIG_INVALID_ARGUMENT;
    }
    return Published(request) ? request->status : OVRIG_PENDING;
}

ovrig_storage_detail_t
ovrig_storage_request_detail(const ovrig_storage_request_t *request)
{
    return Published(request) ? request->detail : OVRIG_STORAGE_DETAIL_NONE;
}

ovrig_str_t
ovrig_storage_request_message(const ovrig_storage_request_t *request)
{
    return Published(request) ? View(request->message)
                              : ovrig_str_t{nullptr, 0};
}

ovrig_str_t
ovrig_storage_request_address(const ovrig_storage_request_t *request)
{
    return request ? View(request->address) : ovrig_str_t{nullptr, 0};
}

ovrig_status_t
ovrig_storage_request_info(const ovrig_storage_request_t *request,
                           ovrig_storage_info_t *out_info)
{
    if (!request || !out_info) {
        return Fail(OVRIG_INVALID_ARGUMENT,
                    "ovrig_storage_request_info: null argument");
    }
    if (!Published(request)) {
        return OVRIG_PENDING;
    }
    if (request->status != OVRIG_OK || !request->hasInfo) {
        return Fail(OVRIG_NOT_FOUND,
                    "ovrig_storage_request_info: the request has none");
    }
    const InfoResult &info = request->info;
    out_info->address = View(info.address);
    out_info->exists = info.exists;
    out_info->is_directory = info.isDirectory;
    out_info->has_size = info.hasSize;
    out_info->size = info.size;
    out_info->has_modified = info.hasModified;
    out_info->modified_unix_nanos = info.modified;
    out_info->etag = View(info.etag);
    out_info->writable = info.writable;
    return OVRIG_OK;
}

ovrig_str_t
ovrig_storage_request_local_path(const ovrig_storage_request_t *request)
{
    return Published(request) && request->status == OVRIG_OK
               ? View(request->localPath)
               : ovrig_str_t{nullptr, 0};
}

uint32_t
ovrig_storage_request_entry_count(const ovrig_storage_request_t *request)
{
    return Published(request) && request->status == OVRIG_OK
               ? static_cast<uint32_t>(request->entries.size())
               : 0;
}

ovrig_status_t
ovrig_storage_request_entry(const ovrig_storage_request_t *request,
                            uint32_t index, ovrig_storage_entry_t *out_entry)
{
    if (!request || !out_entry) {
        return Fail(OVRIG_INVALID_ARGUMENT,
                    "ovrig_storage_request_entry: null argument");
    }
    if (!Published(request)) {
        return OVRIG_PENDING;
    }
    if (index >= ovrig_storage_request_entry_count(request)) {
        return Fail(OVRIG_NOT_FOUND,
                    "ovrig_storage_request_entry: no such entry");
    }
    const EntryResult &entry = request->entries[index];
    out_entry->name = View(entry.name);
    out_entry->address = View(entry.address);
    out_entry->is_directory = entry.isDirectory;
    out_entry->has_size = entry.hasSize;
    out_entry->size = entry.size;
    out_entry->has_modified = entry.hasModified;
    out_entry->modified_unix_nanos = entry.modified;
    return OVRIG_OK;
}

uint32_t
ovrig_storage_request_root_count(const ovrig_storage_request_t *request)
{
    return Published(request) && request->status == OVRIG_OK
               ? static_cast<uint32_t>(request->roots.size())
               : 0;
}

ovrig_status_t
ovrig_storage_request_root(const ovrig_storage_request_t *request,
                           uint32_t index, ovrig_storage_root_t *out_root)
{
    if (!request || !out_root) {
        return Fail(OVRIG_INVALID_ARGUMENT,
                    "ovrig_storage_request_root: null argument");
    }
    if (!Published(request)) {
        return OVRIG_PENDING;
    }
    if (index >= ovrig_storage_request_root_count(request)) {
        return Fail(OVRIG_NOT_FOUND,
                    "ovrig_storage_request_root: no such root");
    }
    const RootResult &root = request->roots[index];
    out_root->name = View(root.name);
    out_root->address = View(root.address);
    out_root->backend = View(root.backend);
    out_root->local = root.local;
    out_root->writable = root.writable;
    out_root->listable = root.listable;
    out_root->hidden = root.hidden;
    return OVRIG_OK;
}

void
ovrig_storage_request_cancel(ovrig_storage_request_t *request)
{
    if (request) {
        Cancel(request);
    }
}

void
ovrig_storage_request_release(ovrig_storage_request_t *request)
{
    if (request) {
        Release(request);
    }
}

} // extern "C"
