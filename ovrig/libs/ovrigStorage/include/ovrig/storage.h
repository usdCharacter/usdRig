/* ovrig/storage.h -- open, save and browse, independent of where files live.
 *
 * ovrigStorage answers the File menu: stat, list, fetch (a local path a
 * stage can be opened from), put (upload a local file) and the roots a file
 * browser starts from. Addresses are native paths or URLs; local files,
 * http(s) and the object stores whose plugins load are served through the
 * ovstorage SDK. It never sees an OpenUSD type.
 *
 * Every operation is a request that completes in the background. The thread
 * that created the storage (its owner: every call that takes a storage or a
 * request comes from it) polls ovrig_storage_request_status once a frame and
 * reads the result after it stops answering OVRIG_PENDING. Those calls never
 * wait, lock a mutex or enter the SDK: they hand work to a dispatcher thread
 * through atomics and read what it published. Create and destroy block.
 *
 * Hugging Face. A repository of the Hub (a model, a dataset or a space) is a
 * read-only remote root, hf://datasets/<namespace>/<name>/, connected the
 * first time an address in it is used. The token is the one the Hub's own
 * tools use: the HF_TOKEN environment variable, else the file their login
 * writes (HF_TOKEN_PATH, else $HF_HOME/token, else
 * ~/.cache/huggingface/token), else none, which reads public repositories.
 * It is looked up again on every request, so a login made while the app
 * runs takes effect on the next one. A repository that wants a token, or
 * refuses the one found, fails the request with OVRIG_ERROR and
 * OVRIG_STORAGE_AUTH_REQUIRED and a message that says what to do; to an
 * anonymous reader the Hub does not tell a private repository from one that
 * does not exist. No message holds the token. stat, list and fetch work,
 * LFS files included; put reports OVRIG_STORAGE_UNSUPPORTED. A fetched file
 * is named by its content hash, without the object's name or extension.
 *
 * Without OVRIG_WITH_OVSTORAGE, create returns OVRIG_UNAVAILABLE and
 * ovrig_storage_normalize still works.
 */
#ifndef OVRIG_STORAGE_H
#define OVRIG_STORAGE_H

#include "ovrig/abi.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct ovrig_storage ovrig_storage_t;
typedef struct ovrig_storage_request ovrig_storage_request_t;

/* Why a request failed, finer than ovrig_status_t. */
typedef enum ovrig_storage_detail {
    OVRIG_STORAGE_DETAIL_NONE = 0,
    OVRIG_STORAGE_NOT_FOUND = 1,
    OVRIG_STORAGE_ALREADY_EXISTS = 2,      /* put with no_overwrite */
    OVRIG_STORAGE_PRECONDITION_FAILED = 3, /* put with a stale if_match_etag */
    OVRIG_STORAGE_PERMISSION_DENIED = 4,
    OVRIG_STORAGE_UNSUPPORTED = 5, /* the backend has no such operation */
    OVRIG_STORAGE_NO_ROUTE = 6,    /* no backend serves the address */
    OVRIG_STORAGE_CANCELLED = 7,
    OVRIG_STORAGE_INVALID_ADDRESS = 8,
    OVRIG_STORAGE_TRANSIENT = 9,      /* worth another try */
    OVRIG_STORAGE_AUTH_REQUIRED = 10, /* the backend wants credentials; the
                                       * message says which */
    OVRIG_STORAGE_LOCAL_IO = 11,      /* put could not read its local file */
    OVRIG_STORAGE_SHUT_DOWN = 12,     /* the storage was destroyed first */
    OVRIG_STORAGE_OTHER = 255
} ovrig_storage_detail_t;

typedef struct ovrig_storage_desc {
    uint32_t abi_version; /* OVRIG_ABI_VERSION */
    /* Directory of the ovstorage provider plugins; empty: the SDK the
     * library was built against. */
    ovrig_str_t plugin_dir;
    /* Where remote objects are materialised, and the cache's bookkeeping.
     * Both are required and created when missing. */
    ovrig_str_t cache_dir;
    ovrig_str_t state_dir;
    /* The SDK's credential directory, pinned for the process by the first
     * create; empty: the SDK's default ($OVSTORAGE_AUTH_DIR, else the
     * per-user data directory). A later create that names another directory
     * fails. */
    ovrig_str_t auth_dir;
    /* Optional [[ovstorage.connections]] tables in the SDK's TOML schema,
     * for remote roots that need configuration or credentials. Appended to
     * the stack configuration as written. */
    ovrig_str_t connections_toml;
    /* Lets s3://, gs:// and azure:// addresses no connection serves be read
     * anonymously (the SDK's anonymous_fallback grant). */
    bool anonymous_cloud;
} ovrig_storage_desc_t;

/* One backend the storage tried to set up. */
typedef struct ovrig_storage_backend {
    ovrig_str_t name;    /* "file", "http", "s3", ... */
    ovrig_str_t message; /* why it is unavailable; empty when available */
    bool available;
} ovrig_storage_backend_t;

/* What a backend reports about one object. Strings stay valid until the
 * request is released. */
typedef struct ovrig_storage_info {
    ovrig_str_t address; /* normalised */
    bool exists;
    bool is_directory;
    bool has_size;
    uint64_t size;
    bool has_modified;
    uint64_t modified_unix_nanos;
    ovrig_str_t etag; /* empty when the backend reports none */
    /* The backend's own answer where it gives one, else whether the root
     * that serves the address accepts writes. The file backend reads the
     * read-only attribute, not the access control list. */
    bool writable;
} ovrig_storage_info_t;

typedef struct ovrig_storage_entry {
    ovrig_str_t name;    /* last path segment, decoded */
    ovrig_str_t address; /* normalised; directories end in '/' */
    bool is_directory;
    bool has_size;
    uint64_t size;
    bool has_modified;
    uint64_t modified_unix_nanos;
} ovrig_storage_entry_t;

typedef struct ovrig_storage_root {
    ovrig_str_t name;    /* "C:", a host, "<namespace>/<name> (dataset)", or
                          * the connection's display name */
    ovrig_str_t address; /* pass to ovrig_storage_list */
    ovrig_str_t backend; /* "file", "http", "s3", ... */
    bool local;
    bool writable;
    bool listable;
    bool hidden; /* addressable, but not offered as a place to browse */
} ovrig_storage_root_t;

/* False when the library was built without the ovstorage SDK. */
OVRIG_API bool ovrig_storage_available(void);
/* Message of the last failed call on this thread; valid until the next call. */
OVRIG_API ovrig_str_t ovrig_storage_last_error(void);

/* Writes the address every other call uses for `address`, as UTF-8 without a
 * terminator. A native path (C:\a\b.usda, D:/a/b.usda, a path relative to
 * `base_dir`, or to the process's working directory when that is empty)
 * becomes a file URL with an upper-case drive letter, '.', '..' and doubled
 * separators resolved, and every byte outside A-Z a-z 0-9 - _ . ~ / :
 * percent-encoded. A file URL is decoded and rewritten the same way. Any
 * other URL keeps its text with the scheme, and an http(s) host, in lower
 * case. A trailing separator is kept: it names a directory.
 * A Hugging Face address becomes
 *   hf://{models|datasets|spaces}/<namespace>/<name>/<path>[?revision=<ref>]
 * with the repository id as typed, empty path segments dropped, the
 * repository root and every directory ending in '/', and no revision for
 * the default branch, main. Read as that form: hf:// itself, also with the
 * Hub tools' "<name>@<ref>" pin and their hf://<namespace>/<name> for a
 * model; and the Hub's web addresses on huggingface.co, www.huggingface.co
 * and hf.co: the repository page (a directory), .../tree/<ref>[/<dir>] (a
 * directory), .../blob/<ref>/<file> and .../resolve/<ref>/<file> (a file),
 * with "datasets/" or "spaces/" before the repository and nothing before a
 * model. A <ref> in a path is one segment (a slash written %2F), or
 * refs/pr/<n> or refs/convert/<name> written out; any other ref with a
 * slash must be encoded or given as ?revision=. An hf:// query other than
 * revision is refused; a web address loses its fragment and its query (a
 * ?revision= after a plain path is kept as the pin). Pages of the site that
 * name no repository (/api/..., /docs/...) stay https.
 * UNC paths (\\server\share, file://server/share) are refused with
 * OVRIG_UNAVAILABLE: the file backend does not serve them.
 * *out_size is the full size; when it exceeds `capacity` nothing is written
 * and the call returns OVRIG_INVALID_ARGUMENT: call again with more. */
OVRIG_API ovrig_status_t ovrig_storage_normalize(ovrig_str_t address,
                                                 ovrig_str_t base_dir,
                                                 char *out, size_t capacity,
                                                 size_t *out_size);

/* Loads the plugins and builds the storage stack. Blocks while it does. A
 * plugin that fails to load is left out and reported by
 * ovrig_storage_backend; local files need none. */
OVRIG_API ovrig_status_t ovrig_storage_create(const ovrig_storage_desc_t *desc,
                                              ovrig_storage_t **out_storage);
/* Cancels what is still running and waits for it, five seconds at most.
 * Requests outlive the storage: one that had not finished fails with
 * OVRIG_STORAGE_SHUT_DOWN or OVRIG_STORAGE_CANCELLED, a fetched path loses
 * its lease, and each request still needs its release, which then frees it
 * on the calling thread. */
OVRIG_API void ovrig_storage_destroy(ovrig_storage_t *storage);

OVRIG_API uint32_t ovrig_storage_backend_count(const ovrig_storage_t *storage);
/* Strings stay valid until the storage is destroyed. */
OVRIG_API ovrig_status_t ovrig_storage_backend(const ovrig_storage_t *storage,
                                               uint32_t index,
                                               ovrig_storage_backend_t *out);

/* ---- Requests ----------------------------------------------------------
 * Each call below normalises `address`, queues the work and returns a
 * request at once; an address that cannot be normalised fails the call
 * instead. The first http(s) address on a host, and the first file on a
 * drive that appeared after create, connect that root anonymously on the
 * way; the first address in a Hugging Face repository connects it, with the
 * token when there is one. */

/* Result: ovrig_storage_request_info. An address that names nothing is a
 * success with exists false. */
OVRIG_API ovrig_status_t ovrig_storage_stat(ovrig_storage_t *storage,
                                            ovrig_str_t address,
                                            ovrig_storage_request_t **out);
/* The directory's direct children, directories first, then by name without
 * regard to case. Result: ovrig_storage_request_entry. Plain http(s) cannot
 * list and fails with OVRIG_STORAGE_UNSUPPORTED. */
OVRIG_API ovrig_status_t ovrig_storage_list(ovrig_storage_t *storage,
                                            ovrig_str_t address,
                                            ovrig_storage_request_t **out);
/* A local file holding the object's bytes. For a local address it is the
 * file itself, never a copy. For a remote one it is a file inside
 * `cache_dir` that the cache owns: read it, do not write or delete it. The
 * request holds the SDK's lease on it, so the path is good until the
 * request is released or the storage destroyed, and no longer.
 * Results: ovrig_storage_request_local_path and ovrig_storage_request_info
 * (the etag and writability at fetch time). */
OVRIG_API ovrig_status_t ovrig_storage_fetch(ovrig_storage_t *storage,
                                             ovrig_str_t address,
                                             ovrig_storage_request_t **out);
/* Stores the bytes of `local_path` at `address`. A non-empty
 * `if_match_etag` makes the write fail with OVRIG_STORAGE_PRECONDITION_FAILED
 * unless the destination carries that etag now; `no_overwrite` makes it
 * fail with OVRIG_STORAGE_ALREADY_EXISTS when anything is there. Passing
 * both is refused. The local file is read whole into memory, on a thread
 * of its own, before the write. The file backend writes a temporary sibling
 * and renames it over the destination, creating missing parent directories,
 * so a reader sees the old bytes or the new, never a mix.
 * Result: ovrig_storage_request_info, with the new etag. */
OVRIG_API ovrig_status_t ovrig_storage_put(ovrig_storage_t *storage,
                                           ovrig_str_t address,
                                           ovrig_str_t local_path,
                                           ovrig_str_t if_match_etag,
                                           bool no_overwrite,
                                           ovrig_storage_request_t **out);
/* Where a file browser starts: each local drive, then every remote root
 * that is connected. A Hugging Face repository is named "<namespace>/<name>
 * (dataset)" and is hidden until a request on it has succeeded.
 * Result: ovrig_storage_request_root. */
OVRIG_API ovrig_status_t ovrig_storage_roots(ovrig_storage_t *storage,
                                             ovrig_storage_request_t **out);

/* OVRIG_PENDING while the request runs, then its outcome for good: OVRIG_OK,
 * OVRIG_NOT_FOUND, OVRIG_INVALID_ARGUMENT, OVRIG_UNAVAILABLE (unsupported,
 * or no backend serves the address) or OVRIG_ERROR. One atomic read. */
OVRIG_API ovrig_status_t
ovrig_storage_request_status(const ovrig_storage_request_t *request);
/* The calls below answer OVRIG_PENDING, or an empty or zero value, until
 * the status is no longer pending. Strings stay valid until the release. */
OVRIG_API ovrig_storage_detail_t
ovrig_storage_request_detail(const ovrig_storage_request_t *request);
OVRIG_API ovrig_str_t
ovrig_storage_request_message(const ovrig_storage_request_t *request);
/* The normalised address the request was made for; valid at once. */
OVRIG_API ovrig_str_t
ovrig_storage_request_address(const ovrig_storage_request_t *request);
OVRIG_API ovrig_status_t ovrig_storage_request_info(
    const ovrig_storage_request_t *request, ovrig_storage_info_t *out_info);
/* A native path, NUL-terminated after its size. */
OVRIG_API ovrig_str_t
ovrig_storage_request_local_path(const ovrig_storage_request_t *request);
OVRIG_API uint32_t
ovrig_storage_request_entry_count(const ovrig_storage_request_t *request);
OVRIG_API ovrig_status_t
ovrig_storage_request_entry(const ovrig_storage_request_t *request,
                            uint32_t index, ovrig_storage_entry_t *out_entry);
OVRIG_API uint32_t
ovrig_storage_request_root_count(const ovrig_storage_request_t *request);
OVRIG_API ovrig_status_t
ovrig_storage_request_root(const ovrig_storage_request_t *request,
                           uint32_t index, ovrig_storage_root_t *out_root);

/* Asks a pending request to stop; it then completes with
 * OVRIG_STORAGE_CANCELLED unless it finished first. */
OVRIG_API void ovrig_storage_request_cancel(ovrig_storage_request_t *request);
/* Gives the request up, pending or not; the pointer is dead afterwards. A
 * pending request still runs to its end (a put still lands): cancel first to
 * stop it. */
OVRIG_API void ovrig_storage_request_release(ovrig_storage_request_t *request);

#ifdef __cplusplus
}
#endif

#endif /* OVRIG_STORAGE_H */
