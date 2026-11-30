#include "rigExecGpuDevice/deviceRunner.h"

#include "rigExecGpuDevice/deviceKernels.h"

#include <algorithm>
#include <condition_variable>
#include <cstring>
#include <deque>
#include <functional>
#include <future>
#include <map>
#include <mutex>
#include <thread>
#include <utility>

namespace rigExec {

namespace {

constexpr int32_t kZeroWord = 0;
constexpr uint32_t kPointBytes = 3 * sizeof(float);
constexpr uint32_t kUploadUsage =
    RigExecGpuBufferStorage | RigExecGpuBufferUploadTarget;
constexpr uint32_t kDownloadUsage =
    RigExecGpuBufferStorage | RigExecGpuBufferDownloadSource;
constexpr uint32_t kStatusUsage = RigExecGpuBufferStorage |
                                  RigExecGpuBufferUploadTarget |
                                  RigExecGpuBufferDownloadSource;

struct Storage {
    RigExecGpuBuffer buffer;
    uint64_t capacity = 0;
};

struct ChainBuffers {
    uint64_t layoutSerial = 0;
    uint32_t pointCount = 0;
    Storage ops, staticF, staticI, frame, base, out, status;
    uint64_t opsBytes = 0, staticFBytes = 0, staticIBytes = 0;
    uint64_t baseVersion = ~uint64_t(0);
};

RigExecGpuBinding
Bind(const Storage &storage, uint64_t bytes)
{
    RigExecGpuBinding b;
    b.buffer = storage.buffer;
    b.bytes = bytes;
    return b;
}

} // namespace

struct RigExecGpuDeviceRunner::Impl {
    RigExecGpuDeviceFactory factory = nullptr;
    std::unique_ptr<RigExecGpuDevice> device;
    RigExecGpuCapabilities caps;
    std::string description;
    std::string lastError;
    RigExecGpuKernel deform;
    std::map<uint64_t, ChainBuffers> chains;
    RigExecGpuCommandList commands;
    std::vector<int32_t> statuses;
    std::vector<ChainBuffers *> used;

    std::mutex mutex;
    std::condition_variable wake;
    std::deque<std::function<void()>> tasks;
    bool stop = false;
    std::thread worker;

    void Loop()
    {
        for (;;) {
            std::function<void()> task;
            {
                std::unique_lock<std::mutex> lock(mutex);
                wake.wait(lock, [this] { return stop || !tasks.empty(); });
                if (stop && tasks.empty())
                    break;
                task = std::move(tasks.front());
                tasks.pop_front();
            }
            task();
        }
        chains.clear();
        device.reset();
    }

    template <class F> auto Post(F &&f) -> decltype(f())
    {
        using R = decltype(f());
        auto task =
            std::make_shared<std::packaged_task<R()>>(std::forward<F>(f));
        std::future<R> result = task->get_future();
        {
            std::lock_guard<std::mutex> lock(mutex);
            tasks.emplace_back([task] { (*task)(); });
        }
        wake.notify_one();
        return result.get();
    }

    void PostDetached(std::function<void()> f)
    {
        {
            std::lock_guard<std::mutex> lock(mutex);
            if (stop)
                return;
            tasks.emplace_back(std::move(f));
        }
        wake.notify_one();
    }

    void Shutdown()
    {
        if (!worker.joinable())
            return;
        {
            std::lock_guard<std::mutex> lock(mutex);
            stop = true;
        }
        wake.notify_one();
        worker.join();
    }

    bool Start(std::string *error)
    {
        device = factory(&description, error);
        if (!device)
            return false;
        caps = device->Capabilities();
        deform = device->RegisterKernel(RigExecGpuDeformProgramKernel(), error);
        if (!deform.IsValid()) {
            device.reset();
            return false;
        }
        return true;
    }

    bool Ensure(Storage *storage, uint64_t bytes, uint32_t usage)
    {
        const uint64_t want = std::max<uint64_t>(bytes, sizeof(int32_t));
        if (storage->buffer.IsValid() && storage->capacity >= want)
            return true;
        if (storage->buffer.IsValid())
            device->DestroyBuffer(storage->buffer);
        RigExecGpuBufferDesc desc;
        desc.bytes = want;
        desc.usage = usage;
        storage->buffer = device->CreateBuffer(desc, &lastError);
        storage->capacity = storage->buffer.IsValid() ? want : 0;
        return storage->buffer.IsValid();
    }

    void Drop(Storage *storage)
    {
        if (storage->buffer.IsValid())
            device->DestroyBuffer(storage->buffer);
        *storage = Storage();
    }

    void DropChain(ChainBuffers *b)
    {
        for (Storage *s : {&b->ops, &b->staticF, &b->staticI, &b->frame,
                           &b->base, &b->out, &b->status})
            Drop(s);
        *b = ChainBuffers();
    }

    void ReleaseOnWorker(uint64_t key)
    {
        const auto chain = chains.find(key);
        if (chain != chains.end()) {
            DropChain(&chain->second);
            chains.erase(chain);
        }
    }

    bool PrepareChain(const RigExecGpuDeformJob &job, ChainBuffers *b)
    {
        const RigExecGpuDeformLayout &L = *job.frame->layout;
        const uint64_t pointBytes = uint64_t(L.pointCount) * kPointBytes;
        if (b->layoutSerial != L.serial || b->pointCount != L.pointCount ||
            !b->ops.buffer.IsValid()) {
            b->layoutSerial = L.serial;
            b->pointCount = L.pointCount;
            b->opsBytes = L.ops.size() * sizeof(int32_t);
            b->staticFBytes = L.staticF.size() * sizeof(float);
            b->staticIBytes = L.staticI.size() * sizeof(int32_t);
            b->baseVersion = ~uint64_t(0);
            if (!Ensure(&b->ops, b->opsBytes, kUploadUsage) ||
                !Ensure(&b->staticF, b->staticFBytes, kUploadUsage) ||
                !Ensure(&b->staticI, b->staticIBytes, kUploadUsage) ||
                !Ensure(&b->base, pointBytes, kUploadUsage) ||
                !Ensure(&b->out, pointBytes, kDownloadUsage) ||
                !Ensure(&b->status, sizeof(int32_t), kStatusUsage)) {
                DropChain(b);
                return false;
            }
            if (b->opsBytes)
                commands.Upload(b->ops.buffer, 0, L.ops.data(), b->opsBytes);
            if (b->staticFBytes)
                commands.Upload(b->staticF.buffer, 0, L.staticF.data(),
                                b->staticFBytes);
            if (b->staticIBytes)
                commands.Upload(b->staticI.buffer, 0, L.staticI.data(),
                                b->staticIBytes);
        }
        const uint64_t frameBytes = job.frame->frame.size() * sizeof(float);
        if (!Ensure(&b->frame, frameBytes, kUploadUsage)) {
            DropChain(b);
            return false;
        }
        if (frameBytes)
            commands.Upload(b->frame.buffer, 0, job.frame->frame.data(),
                            frameBytes);
        if (b->baseVersion != job.baseVersion && pointBytes) {
            commands.Upload(b->base.buffer, 0, job.base, pointBytes);
            b->baseVersion = job.baseVersion;
        }
        commands.Upload(b->status.buffer, 0, &kZeroWord, sizeof(kZeroWord));
        return true;
    }

    bool RunOnWorker(std::vector<RigExecGpuDeformJob> *jobs)
    {
        commands.Clear();
        statuses.assign(jobs->size(), 0);
        used.assign(jobs->size(), nullptr);
        for (size_t j = 0; j < jobs->size(); ++j) {
            RigExecGpuDeformJob &job = (*jobs)[j];
            job.ok = false;
            const RigExecGpuDeformFrame *f = job.frame;
            if (!f || !f->layout || !job.base || !job.out)
                continue;
            ChainBuffers &b = chains[job.chain];
            if (!PrepareChain(job, &b))
                continue;
            const RigExecGpuDeformLayout &L = *f->layout;
            const uint64_t pointBytes = uint64_t(L.pointCount) * kPointBytes;
            RigExecGpuBinding bindings[kRigExecGpuDeformBindingCount];
            bindings[kRigExecGpuDeformOps] = Bind(b.ops, b.opsBytes);
            bindings[kRigExecGpuDeformStaticF] =
                Bind(b.staticF, b.staticFBytes);
            bindings[kRigExecGpuDeformStaticI] =
                Bind(b.staticI, b.staticIBytes);
            bindings[kRigExecGpuDeformFrame] =
                Bind(b.frame, f->frame.size() * sizeof(float));
            bindings[kRigExecGpuDeformBase] = Bind(b.base, pointBytes);
            bindings[kRigExecGpuDeformOut] = Bind(b.out, pointBytes);
            bindings[kRigExecGpuDeformStatus] = Bind(b.status, sizeof(int32_t));
            RigExecGpuDeformUniforms u;
            u.pointCount = int32_t(L.pointCount);
            u.opCount = int32_t(L.OpCount());
            commands.Dispatch(deform, bindings, kRigExecGpuDeformBindingCount,
                              &u, sizeof u, L.pointCount);
            if (pointBytes)
                commands.Download(b.out.buffer, 0, job.out, pointBytes);
            commands.Download(b.status.buffer, 0, &statuses[j],
                              sizeof(int32_t));
            used[j] = &b;
        }
        const RigExecGpuFence fence = device->Submit(commands, &lastError);
        commands.Clear();
        if (!fence.value || !device->Wait(fence, &lastError)) {
            for (ChainBuffers *b : used)
                if (b)
                    b->baseVersion = ~uint64_t(0);
            return false;
        }
        for (size_t j = 0; j < jobs->size(); ++j)
            if (used[j])
                (*jobs)[j].ok = statuses[j] == 0;
        return true;
    }
};

RigExecGpuDeviceRunner::RigExecGpuDeviceRunner(_Tag)
    : _impl(std::make_unique<Impl>())
{
}

RigExecGpuDeviceRunner::~RigExecGpuDeviceRunner()
{
    _impl->Shutdown();
}

std::unique_ptr<RigExecGpuDeviceRunner>
RigExecGpuDeviceRunner::Create(RigExecGpuDeviceFactory factory,
                               std::string *error)
{
    if (!factory) {
        if (error)
            *error = "no device factory";
        return nullptr;
    }
    auto runner = std::make_unique<RigExecGpuDeviceRunner>(_Tag(0));
    Impl *impl = runner->_impl.get();
    impl->factory = factory;
    impl->worker = std::thread([impl] { impl->Loop(); });
    std::string why;
    if (!impl->Post([impl, &why] { return impl->Start(&why); })) {
        if (error)
            *error = why;
        return nullptr;
    }
    return runner;
}

bool
RigExecGpuDeviceRunner::Run(std::vector<RigExecGpuDeformJob> *jobs)
{
    if (!jobs)
        return false;
    Impl *impl = _impl.get();
    return impl->Post([impl, jobs] { return impl->RunOnWorker(jobs); });
}

void
RigExecGpuDeviceRunner::Release(uint64_t key)
{
    Impl *impl = _impl.get();
    try {
        impl->PostDetached([impl, key] { impl->ReleaseOnWorker(key); });
    } catch (...) {
    }
}

const std::string &
RigExecGpuDeviceRunner::Description() const
{
    return _impl->description;
}

RigExecGpuCapabilities
RigExecGpuDeviceRunner::Capabilities() const
{
    return _impl->caps;
}

std::string
RigExecGpuDeviceRunner::LastError()
{
    Impl *impl = _impl.get();
    return impl->Post([impl] { return impl->lastError; });
}

} // namespace rigExec
