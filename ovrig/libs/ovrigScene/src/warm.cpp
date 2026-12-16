#include "warm.h"

#include "rigExec/api/bakedProgram.h"
#include "rigExec/api/cancellation.h"
#include "rigExec/api/frozenContext.h"
#include "rigExec/api/poseFrameReader.h"

#include "pxr/base/tf/getenv.h"
#include "pxr/usd/usd/timeCode.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <map>
#include <set>
#include <string>
#include <thread>
#include <utility>

#ifdef _WIN32
#include <windows.h>
#endif

PXR_NAMESPACE_USING_DIRECTIVE

namespace ovrig {

namespace {

constexpr size_t kRing = 4;  // slots; a ring holds one fewer
constexpr size_t kDepth = 2; // jobs a worker holds at once
constexpr size_t kMaxWorkers = 4;
// Calls to Service an edit is given to be followed by another before the
// rigs are frozen and sampled again: that costs the owner a long frame, once.
constexpr int kQuiet = 8;
// Playback, read from how the shown frame moves between calls: a step of at
// most kStride frames keeps a direction, and kStill calls on one frame (or a
// jump) end it.
constexpr long long kStride = 4;
constexpr int kStill = 30;
const std::vector<rigExec::RigExecValueOverride> kNone;

// What a worker is handed and hands back. The side holding the pointer owns
// it; `result` and `declined` are the worker's to write.
struct Job {
    size_t rig = 0;
    long long frame = 0;
    uint64_t epoch = 0;
    std::shared_ptr<const rigExec::RigExecFrozenProgram> frozen;
    std::shared_ptr<const rigExec::RigExecFrozenAvarPatch> patch;
    rigExec::RigExecFrozenEvalContext context;
    std::shared_ptr<const rigExec::RigExecFrameInputs> inputs;
    rigExec::RigExecCancellationToken cancel;
    rigExec::RigExecSharedFrame result;
};

// One producer, one consumer.
struct Ring {
    std::array<Job *, kRing> slots{};
    std::atomic<size_t> head{0}; // the consumer's
    std::atomic<size_t> tail{0}; // the producer's

    bool Push(Job *job)
    {
        const size_t t = tail.load(std::memory_order_relaxed);
        const size_t next = (t + 1) % kRing;
        if (next == head.load(std::memory_order_acquire)) {
            return false;
        }
        slots[t] = job;
        tail.store(next, std::memory_order_release);
        return true;
    }

    Job *Pop()
    {
        const size_t h = head.load(std::memory_order_relaxed);
        if (h == tail.load(std::memory_order_acquire)) {
            return nullptr;
        }
        Job *job = slots[h];
        head.store((h + 1) % kRing, std::memory_order_release);
        return job;
    }
};

struct Worker {
    Ring in;
    Ring out;
    size_t held = 0; // the owner's count of jobs not yet collected
    std::thread thread;
};

// A worker's workspace for one rig: the frozen program's working state,
// cloned once and kept while the jobs name the same snapshot.
struct Lane {
    std::shared_ptr<const rigExec::RigExecFrozenProgram> snapshot;
    uint64_t programDigest = 0;
    std::unique_ptr<rigExec::RigExecFrozenWorkspace> workspace;
};

void
Run(Worker *worker, const std::atomic<bool> *stop)
{
#ifdef _WIN32
    SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_BELOW_NORMAL);
#endif
    const rigExec::RigExecFrozenStepRunner runner =
        rigExec::RigExecMakeProductionStepRunner();
    std::vector<Lane> lanes;
    int idle = 0;
    while (!stop->load(std::memory_order_acquire)) {
        Job *job = worker->in.Pop();
        if (!job) {
            // Nothing to wake a worker but its ring: nap, longer once it
            // has been quiet a while.
            idle = std::min(idle + 1, 200);
            std::this_thread::sleep_for(
                std::chrono::milliseconds(idle < 50 ? 1 : 8));
            continue;
        }
        idle = 0;
        if (!job->cancel.IsCanceled()) {
            if (lanes.size() <= job->rig) {
                lanes.resize(job->rig + 1);
            }
            Lane &lane = lanes[job->rig];
            if (!lane.workspace || lane.snapshot != job->frozen ||
                lane.programDigest != job->context.programDigest) {
                lane.workspace.reset();
                lane.snapshot = job->frozen;
                lane.programDigest = job->context.programDigest;
                lane.workspace =
                    rigExec::RigExecCreateFrozenWorkspace(job->frozen);
            }
            rigExec::RigExecFrozenEvalContext context = job->context;
            context.workspace = lane.workspace.get();
            job->result =
                rigExec::RigExecShareFrame(rigExec::RigExecEvaluateFrozen(
                    context, *job->inputs, runner, job->cancel));
        }
        // The owner collects before it hands this worker more than the
        // ring holds, so there is room.
        while (!worker->out.Push(job)) {
            if (stop->load(std::memory_order_acquire)) {
                delete job;
                break;
            }
            std::this_thread::yield();
        }
    }
}

size_t
WorkerCount()
{
    const std::string text = TfGetenv("OVRIG_WARM_WORKERS");
    if (!text.empty()) {
        return std::min<size_t>(size_t(std::max(0, std::atoi(text.c_str()))),
                                kMaxWorkers);
    }
    const size_t cores = std::thread::hardware_concurrency();
    return std::min<size_t>(std::max<size_t>(cores / 4, 1), kMaxWorkers);
}

size_t
CacheBytes()
{
    size_t megabytes = 1024;
    const std::string text = TfGetenv("OVRIG_WARM_CACHE_MB");
    if (!text.empty()) {
        megabytes = size_t(std::max(0, std::atoi(text.c_str())));
    }
    return megabytes * 1024 * 1024;
}

// What a rig's jobs run: its program as it stood when it was frozen, the
// avar values that have moved since, and what sampling a frame of it reuses.
struct Frozen {
    const rigExec::RigExecBakedProgram *program = nullptr;
    uint64_t compiledRig = 0;
    uint64_t serial = 0;
    bool tried = false;
    std::shared_ptr<const rigExec::RigExecFrozenProgram> snapshot;
    uint64_t avarDigest = 0;
    std::shared_ptr<const rigExec::RigExecFrozenAvarPatch> patch;
    // Bound and prepared for the stage as it stood at `serial`.
    rigExec::RigExecChainSampleBindings bindings;
    rigExec::RigExecBurstSampleCache burst;
};

} // namespace

struct Warmer::Impl {
    std::array<Worker, kMaxWorkers> workers;
    size_t workerCount = 0;
    std::atomic<bool> stop{false};
    size_t cacheBytes = 0;

    uint64_t epoch = 1;
    rigExec::RigExecCancellationSource cancel;
    std::vector<Frozen> frozen;
    // Per whole time, a frame per rig; null where there is none yet.
    std::map<long long, std::vector<rigExec::RigExecSharedFrame>> kept;
    std::set<std::pair<long long, size_t>> pending;
    // What a worker or the sampler declined: left to the owner to
    // evaluate when it is shown, until the stage changes.
    std::set<std::pair<long long, size_t>> declined;
    uint64_t warmed = 0;
    int quiet = 0;
    // The frame shown at the last call, and the way it has been moving:
    // 1 forward, -1 back, 0 standing or jumping.
    long long lastHere = 0;
    bool seen = false;
    int direction = 0;
    int still = 0;
    // Milliseconds sampling has run over its budget, paid off by calls
    // that sample nothing.
    double debt = 0.0;

    void Collect()
    {
        for (size_t w = 0; w < workerCount; ++w) {
            Worker &worker = workers[w];
            while (Job *raw = worker.out.Pop()) {
                std::unique_ptr<Job> job(raw);
                --worker.held;
                if (job->epoch != epoch) {
                    continue;
                }
                const auto key = std::make_pair(job->frame, job->rig);
                pending.erase(key);
                if (job->result && job->result->IsValid()) {
                    auto &rigs = kept[job->frame];
                    if (rigs.size() < frozen.size()) {
                        rigs.resize(frozen.size());
                    }
                    rigs[job->rig] = std::move(job->result);
                    ++warmed;
                } else {
                    declined.insert(key);
                }
            }
        }
    }

    Worker *Free()
    {
        Worker *best = nullptr;
        for (size_t w = 0; w < workerCount; ++w) {
            if (workers[w].held < kDepth &&
                (!best || workers[w].held < best->held)) {
                best = &workers[w];
            }
        }
        return best;
    }

    // The rig's snapshot as the stage now stands. A stage change that
    // leaves the program standing carries the moved avar values as a patch;
    // a new program is frozen again.
    const Frozen &Freeze(size_t rig,
                         const rigExec::RigExecRigEvaluator &evaluator)
    {
        Frozen &entry = frozen[rig];
        const rigExec::RigExecBakedProgram *program =
            evaluator.GetBakedProgram();
        const uint64_t compiledRig = evaluator.GetCompiledRigSignature();
        const uint64_t serial = evaluator.GetStageEditSerial();
        const bool standing = entry.tried && entry.program == program &&
                              entry.compiledRig == compiledRig;
        if (standing && entry.serial == serial) {
            return entry;
        }
        bool kept = false;
        if (standing && program && entry.snapshot) {
            const uint64_t digest =
                rigExec::RigExecFrozenAvarRegionDigest(*program);
            if (digest == entry.avarDigest &&
                !rigExec::RigExecFrozenSnapshotOwesLiveEdits(*entry.snapshot,
                                                             *program)) {
                kept = true;
            } else {
                std::shared_ptr<const rigExec::RigExecFrozenAvarPatch> patch;
                std::string ignored;
                if (rigExec::RigExecCaptureFrozenAvarPatch(
                        *entry.snapshot, *program, &patch, &ignored)) {
                    entry.patch = std::move(patch);
                    entry.avarDigest = digest;
                    kept = true;
                }
            }
        }
        if (!kept) {
            entry = Frozen{};
            entry.program = program;
            entry.compiledRig = compiledRig;
            if (program) {
                entry.avarDigest =
                    rigExec::RigExecFrozenAvarRegionDigest(*program);
                std::shared_ptr<const rigExec::RigExecFrozenProgram> fresh;
                if (rigExec::RigExecFreezeProgram(evaluator, &fresh)) {
                    entry.snapshot = std::move(fresh);
                }
            }
        }
        entry.tried = true;
        entry.serial = serial;
        // A stage notice can move a chain or a static read with the
        // program standing, so these are made again with every serial.
        entry.bindings = rigExec::RigExecChainSampleBindings{};
        entry.burst.Clear();
        if (entry.snapshot &&
            rigExec::RigExecBindChainSampleInputs(evaluator, &entry.bindings)) {
            rigExec::RigExecBuildBurstSampleCache(
                *program, entry.bindings, kNone,
                rigExec::RigExecFrameCacheCompiledRigSignature(evaluator),
                &entry.burst);
        }
        return entry;
    }

    // A job for one rig at one whole time, or null when it cannot be
    // sampled.
    std::unique_ptr<Job> Sample(size_t rig, long long frame,
                                const rigExec::RigExecRigEvaluator &evaluator,
                                Frozen &entry)
    {
        // Only through the prepared burst: the plain sampler binds and
        // verifies afresh for every frame, which is too long for the
        // thread that draws.
        rigExec::RigExecFrameInputs inputs;
        if (!entry.burst.usable ||
            !rigExec::RigExecSampleFrameInputsWithBurstCache(
                evaluator, UsdTimeCode(double(frame)), kNone, &entry.burst,
                &inputs) ||
            inputs.HasChainResolvedInputs()) {
            return nullptr;
        }
        auto job = std::make_unique<Job>();
        job->rig = rig;
        job->frame = frame;
        job->epoch = epoch;
        job->frozen = entry.snapshot;
        job->patch = entry.patch;
        rigExec::RigExecFrozenEvalContext &context = job->context;
        context.compiledRigSignature = entry.compiledRig;
        context.generation = epoch;
        context.slotCount = entry.program->GetProviderCount();
        context.programDigest =
            context.compiledRigSignature ^
            (uint64_t(entry.program->GetBoundInputCount()) * 1099511628211ull) ^
            (uint64_t(entry.program->GetVaryingInputCount()) * 16777619ull);
        context.varyingInputCount = inputs.values.size();
        if (evaluator.GetPublishWeightFields()) {
            context.flags |= rigExec::kRigExecFrozenPublishWeightFields;
        }
        if (evaluator.GetSolverGuidesEnabled()) {
            context.flags |= rigExec::kRigExecFrozenSolverGuidesEnabled;
        }
        context.frozen = job->frozen.get();
        context.avarPatch = job->patch.get();
        job->inputs = std::make_shared<const rigExec::RigExecFrameInputs>(
            std::move(inputs));
        job->cancel = cancel.Token(cancel.Serial());
        return job;
    }

    // Follows playback: the direction the shown frame moves in.
    void Track(double time)
    {
        const long long now = std::llround(time);
        if (seen) {
            const long long moved = now - lastHere;
            if (moved == 0) {
                if (++still > kStill) {
                    direction = 0;
                }
            } else if (std::llabs(moved) <= kStride) {
                direction = moved > 0 ? 1 : -1;
                still = 0;
            } else {
                direction = 0; // a scrub or a jump
                still = 0;
            }
        }
        lastHere = now;
        seen = true;
    }

    // How far a kept frame is from `frame`: frames behind the playhead
    // count three times as far while it plays.
    long long Distance(long long kept, long long frame) const
    {
        const long long d = kept - frame;
        return direction != 0 && d * direction < 0 ? 3 * std::llabs(d)
                                                   : std::llabs(d);
    }

    // Drops the kept frames farthest from `frame` until `room` are left.
    void Trim(long long frame, size_t room)
    {
        while (kept.size() > room && !kept.empty()) {
            const long long first = kept.begin()->first;
            const long long last = std::prev(kept.end())->first;
            if (Distance(first, frame) >= Distance(last, frame)) {
                kept.erase(kept.begin());
            } else {
                kept.erase(std::prev(kept.end()));
            }
        }
    }
};

Warmer::Warmer() : _impl(std::make_unique<Impl>())
{
    _impl->workerCount = WorkerCount();
    _impl->cacheBytes = CacheBytes();
    for (size_t w = 0; w < _impl->workerCount; ++w) {
        _impl->workers[w].thread =
            std::thread(Run, &_impl->workers[w], &_impl->stop);
    }
}

Warmer::~Warmer()
{
    _impl->cancel.Cancel();
    _impl->stop.store(true, std::memory_order_release);
    for (size_t w = 0; w < _impl->workerCount; ++w) {
        Worker &worker = _impl->workers[w];
        worker.thread.join();
        while (Job *job = worker.in.Pop()) {
            delete job;
        }
        while (Job *job = worker.out.Pop()) {
            delete job;
        }
    }
}

bool
Warmer::Enabled() const
{
    return _impl->workerCount > 0 && _impl->cacheBytes > 0;
}

void
Warmer::Invalidate()
{
    Impl &impl = *_impl;
    ++impl.epoch;
    impl.cancel.Cancel();
    impl.kept.clear();
    impl.pending.clear();
    impl.declined.clear();
    impl.quiet = 0;
}

void
Warmer::Service(const std::vector<rigExec::RigExecRigEvaluator *> &rigs,
                double time, double start, double end, size_t frameBytes,
                double budgetMs, bool hold)
{
    Impl &impl = *_impl;
    impl.Collect();
    impl.Track(time);
    if (hold || !Enabled() || rigs.empty() || !(end >= start)) {
        return;
    }
    if (impl.quiet < kQuiet) {
        ++impl.quiet;
        return;
    }
    if (impl.debt > 0.0) {
        impl.debt = std::max(0.0, impl.debt - budgetMs);
        return;
    }
    if (impl.frozen.size() != rigs.size()) {
        impl.frozen.assign(rigs.size(), Frozen{});
    }
    const long long first = std::llround(std::ceil(start));
    const long long last = std::llround(std::floor(end));
    const long long here = std::min(std::max(std::llround(time), first), last);
    const size_t room =
        std::max<size_t>(impl.cacheBytes / std::max<size_t>(frameBytes, 1), 2);
    impl.Trim(here, room);
    // No farther out than the cache has room for: half each way standing,
    // and while playing three quarters ahead of the playhead, all of them
    // asked for before any behind it.
    std::vector<long long> order;
    const int dir = impl.direction;
    if (dir == 0) {
        const long long reach = std::min<long long>(
            (long long)(room / 2), std::max(last - here, here - first));
        for (long long step = 1; step <= reach; ++step) {
            order.push_back(here + step);
            order.push_back(here - step);
        }
    } else {
        const long long ahead = std::min<long long>(
            (long long)(room - room / 4), dir > 0 ? last - here : here - first);
        const long long behind = std::min<long long>(
            (long long)(room / 4), dir > 0 ? here - first : last - here);
        for (long long step = 1; step <= ahead; ++step) {
            order.push_back(here + dir * step);
        }
        for (long long step = 1; step <= behind; ++step) {
            order.push_back(here - dir * step);
        }
    }

    const auto began = std::chrono::steady_clock::now();
    const auto spent = [&] {
        return std::chrono::duration<double, std::milli>(
                   std::chrono::steady_clock::now() - began)
            .count();
    };
    {
        for (const long long frame : order) {
            if (frame < first || frame > last) {
                continue;
            }
            for (size_t rig = 0; rig < rigs.size(); ++rig) {
                const auto key = std::make_pair(frame, rig);
                if (Find(frame, rig) || impl.pending.count(key) ||
                    impl.declined.count(key)) {
                    continue;
                }
                Worker *worker = impl.Free();
                if (!worker || spent() >= budgetMs) {
                    impl.debt = std::max(0.0, spent() - budgetMs);
                    return;
                }
                const uint64_t stood = impl.frozen[rig].serial;
                const bool tried = impl.frozen[rig].tried;
                impl.Freeze(rig, *rigs[rig]);
                Frozen &entry = impl.frozen[rig];
                if (!tried || entry.serial != stood) {
                    // Freezing is a long frame by itself: sample on the
                    // next call.
                    return;
                }
                if (!entry.snapshot) {
                    impl.declined.insert(key);
                    continue;
                }
                std::unique_ptr<Job> job =
                    impl.Sample(rig, frame, *rigs[rig], entry);
                if (!job) {
                    impl.declined.insert(key);
                    continue;
                }
                if (worker->in.Push(job.get())) {
                    job.release();
                    ++worker->held;
                    impl.pending.insert(key);
                }
            }
        }
    }
}

rigExec::RigExecSharedFrame
Warmer::Find(long long frame, size_t rig) const
{
    const auto it = _impl->kept.find(frame);
    if (it == _impl->kept.end() || rig >= it->second.size()) {
        return nullptr;
    }
    return it->second[rig];
}

void
Warmer::Store(long long frame, size_t rig, size_t rigCount,
              rigExec::RigExecSharedFrame result)
{
    if (!Enabled() || rig >= rigCount) {
        return;
    }
    auto &rigs = _impl->kept[frame];
    if (rigs.size() < rigCount) {
        rigs.resize(rigCount);
    }
    rigs[rig] = std::move(result);
}

bool
Warmer::Ready(long long frame) const
{
    const auto it = _impl->kept.find(frame);
    if (it == _impl->kept.end() || it->second.empty()) {
        return false;
    }
    return std::all_of(
        it->second.begin(), it->second.end(),
        [](const rigExec::RigExecSharedFrame &f) { return bool(f); });
}

bool
Warmer::Warming(long long frame) const
{
    const auto it =
        _impl->pending.lower_bound(std::make_pair(frame, size_t(0)));
    return it != _impl->pending.end() && it->first == frame;
}

uint64_t
Warmer::Warmed() const
{
    return _impl->warmed;
}

} // namespace ovrig
