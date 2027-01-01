// A host's task system as the range runner the USD-free kernels take.
#ifndef RIGEXEC_API_TASK_RANGES_H
#define RIGEXEC_API_TASK_RANGES_H

#include "rigExec/api/taskSystem.h"
#include "rigExecMath/rangeRunner.h"

#include <algorithm>
#include <memory>
#include <numeric>
#include <vector>

namespace rigExec {

/// Spreads ranges over \p tasks, which is borrowed, in slices for \p threads
/// threads. Running one allocates nothing.
inline RigExecRangeRunner
RigExecMakeRangeRunner(RigExecTaskSystem *tasks, size_t threads)
{
    // A few slices a thread, so that a slow one holds up little.
    const size_t most = std::max<size_t>(threads, 1) * 4;
    auto ids = std::make_shared<std::vector<uint32_t>>(most);
    std::iota(ids->begin(), ids->end(), 0u);
    return [tasks, threads, ids](size_t count, size_t grain,
                                 const RigExecRangeBody &body) {
        struct Slices {
            size_t count, slices;
            const RigExecRangeBody *body;
        } slices{count,
                 std::min(ids->size(), count / std::max<size_t>(grain, 1)),
                 &body};
        if (!tasks || threads < 2 || slices.slices < 2) {
            if (count)
                body(0, count);
            return;
        }
        const uint32_t shared[2] = {0, uint32_t(slices.slices)};
        const uint32_t caller[2] = {0, 0};
        RigExecTaskSchedule schedule;
        schedule.levelCount = 1;
        schedule.sharedStart = shared;
        schedule.shared = ids->data();
        schedule.callerStart = caller;
        schedule.caller = ids->data();
        schedule.context = &slices;
        schedule.run = [](void *context, uint32_t task) {
            const Slices &s = *static_cast<const Slices *>(context);
            (*s.body)(s.count *task / s.slices,
                      s.count * (size_t(task) + 1) / s.slices);
            return true;
        };
        tasks->Run(schedule);
    };
}

} // namespace rigExec

#endif
