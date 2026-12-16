// Background warming: the frames around the playhead, evaluated ahead of
// being shown and kept until the stage changes.
//
// The owner thread freezes each rig's program (RigExecFreezeProgram), samples
// a frame's inputs through a prepared burst cache
// (RigExecSampleFrameInputsWithBurstCache) and hands the worker values only;
// a worker evaluates them (RigExecEvaluateFrozen) on a workspace of its own
// and hands the frame back. Workers never see the stage or an evaluator.
//
// No locks: each worker has a single-producer, single-consumer ring in each
// direction, and a job belongs to whichever side holds its pointer. The owner
// never waits on a worker; Service collects what has come back and tops the
// rings up. An edit bumps the epoch and cancels: what comes back from before
// it is dropped.
#ifndef OVRIG_SCENE_WARM_H
#define OVRIG_SCENE_WARM_H

#include "rigExec/api/frameReader.h"
#include "rigExec/api/rigEvaluator.h"

#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

namespace ovrig {

class Warmer {
public:
    Warmer();
    ~Warmer();
    Warmer(const Warmer &) = delete;
    Warmer &operator=(const Warmer &) = delete;

    // Whether there are workers to warm on.
    bool Enabled() const;

    // The stage changed: every kept frame and every job in flight is void.
    void Invalidate();

    // Collects finished frames and queues more around `time`, nearest
    // first and ahead before behind, inside [start, end]. While the shown
    // time moves a frame or a few at a time (playback), the frames ahead of
    // it in that direction are all asked for before any behind it. `rigs` are the
    // scene's evaluators, settled at the stage as it stands; `frameBytes`
    // is what one frame of all of them weighs. Sampling stops after
    // `budgetMs`. With `hold` it only collects.
    void Service(const std::vector<rigExec::RigExecRigEvaluator *> &rigs,
                 double time, double start, double end, size_t frameBytes,
                 double budgetMs, bool hold);

    // The frame kept for one rig at a whole time, or null.
    rigExec::RigExecSharedFrame Find(long long frame, size_t rig) const;

    // Keeps a frame the owner evaluated itself.
    void Store(long long frame, size_t rig, size_t rigCount,
               rigExec::RigExecSharedFrame result);

    // Whether every rig's frame is kept at a whole time.
    bool Ready(long long frame) const;

    // Whether a job for a whole time is queued or running.
    bool Warming(long long frame) const;

    // Frames workers have handed back and the owner kept, since open.
    uint64_t Warmed() const;

private:
    struct Impl;
    std::unique_ptr<Impl> _impl;
};

} // namespace ovrig

#endif
