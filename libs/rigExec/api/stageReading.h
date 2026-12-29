// Who reads a stage on a worker, for whoever wants to write to it.
#ifndef RIGEXEC_API_STAGE_READING_H
#define RIGEXEC_API_STAGE_READING_H

#include <atomic>
#include <condition_variable>
#include <exception>
#include <memory>
#include <mutex>
#include <type_traits>

namespace rigExec {

/// Thrown out of a compile or an evaluation whose reading was stopped. What
/// it was making is good for nothing but to be destroyed.
struct RigExecStageReadingStopped : std::exception {
    const char *what() const noexcept override
    {
        return "the stage is wanted for an edit";
    }
};

/// The threads that read a stage beside the one that may write to it. Stop
/// asks them off it for good; none reads it any more once WaitUntilLeft
/// returns. What a thread then still does, such as to destroy what it was
/// making, no one waits for.
class RigExecStageReading {
public:
    void Stop()
    {
        _stopped = true;
    }
    bool IsStopped() const
    {
        return _stopped;
    }
    void WaitUntilLeft();

private:
    friend class RigExecStageReadingScope;
    friend class RigExecStageAwayScope;
    void _Leave();
    /// Throws once stopped.
    void _Enter();

    // A reader counts itself before it looks whether it is stopped, and the
    // one who stops them looks at the count after: one of the two sees the
    // other.
    std::atomic<bool> _stopped{false};
    std::atomic<int> _readers{0};
    std::mutex _mutex;
    std::condition_variable _left;
};

class RigExecStageReadingScope;

/// What a thread takes along to the threads that read for it.
struct RigExecStageReadingShare {
    std::shared_ptr<RigExecStageReading> reading;
    RigExecStageReadingScope *from = nullptr;
};

/// While one stands, this thread reads as one of \p reading's threads: the
/// compiles and evaluations it runs poll, and throw RigExecStageReadingStopped
/// soon after Stop.
class RigExecStageReadingScope {
public:
    explicit RigExecStageReadingScope(
        std::shared_ptr<RigExecStageReading> reading);
    /// For one range of a parallel loop, whose exception reaches the thread
    /// that runs the loop: \p share is that thread's.
    explicit RigExecStageReadingScope(const RigExecStageReadingShare &share);
    ~RigExecStageReadingScope();
    RigExecStageReadingScope(const RigExecStageReadingScope &) = delete;
    RigExecStageReadingScope &
    operator=(const RigExecStageReadingScope &) = delete;

private:
    friend RigExecStageReadingShare RigExecShareStageReading();
    friend void RigExecPollStageReading();
    friend class RigExecStageAwayScope;
    void _Leave();
    const std::shared_ptr<RigExecStageReading> _reading;
    /// The scope an exception out of this one passes through next, when that
    /// is on this thread.
    RigExecStageReadingScope *const _from;
    RigExecStageReadingScope *const _outer;
    bool _reads = false;
};

/// This thread's, or an empty one, with which a scope does nothing.
RigExecStageReadingShare RigExecShareStageReading();

/// Throws RigExecStageReadingStopped when this thread's reading is stopped,
/// off the stage from then on. Long work that reads the stage calls it every
/// few milliseconds, holding nothing that outlives the exception.
void RigExecPollStageReading();

/// Runs \p body, a task that no exception may leave, as a reader of
/// \p share. Whoever joins the task polls before using what it made.
template <class Body>
void
RigExecReadStageInTask(const RigExecStageReadingShare &share, const Body &body)
{
    try {
        const RigExecStageReadingScope scope(share.reading);
        body();
    } catch (const RigExecStageReadingStopped &) {
    }
}

/// Runs \p loop, a parallel loop whose ranges read as readers of this thread's
/// share. An exception out of a range on another thread reaches this one,
/// which goes off the stage before it destroys what the loop was filling.
template <class Loop>
void
RigExecReadStageInLoop(const Loop &loop)
{
    try {
        loop();
    } catch (const RigExecStageReadingStopped &) {
        RigExecPollStageReading();
        throw;
    }
}

/// This thread is off the stage while one stands. Return ends it, and throws
/// when the reading was stopped meanwhile. RigExecRunOffStage is how to use it.
class RigExecStageAwayScope {
public:
    RigExecStageAwayScope();
    RigExecStageAwayScope(const RigExecStageAwayScope &) = delete;
    RigExecStageAwayScope &operator=(const RigExecStageAwayScope &) = delete;
    void Return();
    bool IsStopped() const;

private:
    RigExecStageReadingScope *const _scope;
};

/// Runs \p body, long work that reads nothing of the stage on this thread or
/// for it: whoever wants to write to the stage does not wait for it. It may
/// hold prims and attributes, not ask them anything.
template <class Body>
auto
RigExecRunOffStage(const Body &body)
{
    RigExecStageAwayScope away;
    try {
        if constexpr (std::is_void_v<decltype(body())>) {
            body();
            away.Return();
        } else {
            auto result = body();
            away.Return();
            return result;
        }
    } catch (...) {
        // An edit may have expired a prim the body holds.
        if (away.IsStopped())
            throw RigExecStageReadingStopped();
        throw;
    }
}

} // namespace rigExec

#endif // RIGEXEC_API_STAGE_READING_H
