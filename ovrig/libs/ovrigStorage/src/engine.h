// The storage stack behind ovrig/storage.h: requests, the thread that hands
// them to the ovstorage SDK, and the handoff of their results. No SDK type
// is defined here, so the library also builds without the SDK.
#ifndef OVRIG_STORAGE_ENGINE_H
#define OVRIG_STORAGE_ENGINE_H

#include "ovrig/storage.h"

#include <atomic>
#include <cstdint>
#include <string>
#include <vector>

struct OvStorage_CancelToken;
struct OvStorage_LocalDelegate;

namespace ovrigStorage {

struct Core;

struct Options {
    std::string pluginDir;
    std::string cacheDir;
    std::string stateDir;
    std::string authDir;
    std::string connectionsToml;
    bool anonymousCloud = false;
};

struct BackendResult {
    std::string name;
    std::string message;
    bool available = false;
};

struct InfoResult {
    std::string address;
    std::string etag;
    bool exists = false;
    bool isDirectory = false;
    bool hasSize = false;
    bool hasModified = false;
    bool writable = false;
    uint64_t size = 0;
    uint64_t modified = 0;
};

struct EntryResult {
    std::string name;
    std::string address;
    bool isDirectory = false;
    bool hasSize = false;
    bool hasModified = false;
    uint64_t size = 0;
    uint64_t modified = 0;
};

struct RootResult {
    std::string name;
    std::string address;
    std::string backend;
    bool local = false;
    bool writable = false;
    bool listable = false;
    bool hidden = false;
};

enum class Op { Stat, List, Fetch, Put, Roots };

// What a request does once the operation in flight has answered.
enum class Next { None, RootInfo, ListPage, PutWrite };

// A request's turn. Whoever moves it out of a state owns the request's
// result fields until it stores the next state.
enum Stage : int {
    kStageNew = 0,      // queued, not started
    kStageInFlight = 1, // the dispatcher or one SDK callback owns it
    kStageContinue = 2, // a callback asks the dispatcher for `next`
    kStageDone = 3
};

// An entry of the dispatcher's intake queue.
struct Node {
    enum class Kind { Request, Root };
    explicit Node(Kind kind_) : kind(kind_)
    {
    }
    const Kind kind;
    std::atomic<Node *> next{nullptr};
    std::atomic<bool> queued{false};
};

} // namespace ovrigStorage

// No mutex guards a request. The owner thread writes the inputs before the
// first push and afterwards touches only the atomics; result fields belong
// to whoever holds the turn (`stage`), and the owner reads them only after
// it has seen `published`, the single store that hands them over.
struct ovrig_storage_request : ovrigStorage::Node {
    ovrig_storage_request() : Node(Kind::Request)
    {
    }

    ovrigStorage::Core *core = nullptr;
    // The owner's handle, the queue while `queued`, and each SDK callback
    // still to fire hold one reference each.
    std::atomic<uint32_t> refs{1};
    std::atomic<int> stage{ovrigStorage::kStageNew};
    std::atomic<int> published{0};
    std::atomic<bool> cancelRequested{false};
    // Set by the storage's shutdown: a lease that arrives later is dropped.
    std::atomic<bool> detached{false};
    // The SDK's lease on a fetched path; taken by exactly one exchange.
    std::atomic<OvStorage_LocalDelegate *> delegate{nullptr};

    // Inputs.
    ovrigStorage::Op op = ovrigStorage::Op::Stat;
    std::string address;
    std::string root;
    std::string putPath;
    std::string ifMatch;
    bool noOverwrite = false;

    // The dispatcher's.
    OvStorage_CancelToken *token = nullptr;
    bool cancelSent = false;
    bool dead = false;
    bool live = false;
    ovrig_storage_request *livePrev = nullptr;
    ovrig_storage_request *liveNext = nullptr;

    // The turn holder's.
    ovrigStorage::Next next = ovrigStorage::Next::None;
    // What to tell the user when the root refuses for want of credentials,
    // and where to note that the root answered. Set before each issue.
    std::string authHint;
    std::atomic<bool> *rootAnswered = nullptr;
    // Roots: the repositories that have not answered a request yet.
    std::vector<std::string> unanswered;
    std::string pageToken;
    std::vector<uint8_t> putBytes;
    ovrig_status_t status = OVRIG_OK;
    ovrig_storage_detail_t detail = OVRIG_STORAGE_DETAIL_NONE;
    std::string message;
    ovrigStorage::InfoResult info;
    bool hasInfo = false;
    std::string localPath;
    std::vector<ovrigStorage::EntryResult> entries;
    std::vector<ovrigStorage::RootResult> roots;
};

namespace ovrigStorage {

using Request = ::ovrig_storage_request;

bool Available();
ovrig_status_t CreateCore(const Options &options, Core **out,
                          std::string *error);
void DestroyCore(Core *core);
const std::vector<BackendResult> &Backends(const Core *core);

// Queues `request` (inputs filled, one reference: the caller's).
void Submit(Core *core, Request *request);
void Cancel(Request *request);
void Release(Request *request);

} // namespace ovrigStorage

#endif // OVRIG_STORAGE_ENGINE_H
