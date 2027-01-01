// Makes a rig's edit room anew without anyone waiting for it.
#ifndef RIGEXEC_ROOM_REFILL_H
#define RIGEXEC_ROOM_REFILL_H

#include "rigExec/api/rigEvaluator.h"

#include <memory>

namespace rigExec {

/// An evaluator with edit room (RigExecRigEvaluator::SetEditRoom) takes new
/// poses and combinations up without a compile until the room is used. This
/// compiles the rig again on a worker, with the room whole, while no one edits
/// it, and has the evaluator run that program from then on.
///
/// The worker reads the evaluator's stage, so nothing may write to it, or to
/// a layer it is made of, until Stop returns. Evaluating and dragging may go
/// on meanwhile. The calls that do not say otherwise are made as the
/// evaluator's are: by its thread, or under the lock its owner holds for them.
///
///     while the hand is still:  if (!refill.IsRunning()) refill.Begin(time);
///                               refill.Take();
///     at a press:               refill.Cancel();
///     before an edit:           refill.Stop();
class RigExecRoomRefill {
public:
    /// \p evaluator outlives this.
    explicit RigExecRoomRefill(RigExecRigEvaluator &evaluator);
    ~RigExecRoomRefill();
    RigExecRoomRefill(const RigExecRoomRefill &) = delete;
    RigExecRoomRefill &operator=(const RigExecRoomRefill &) = delete;

    /// Starts the worker, which compiles and then evaluates at \p time once,
    /// so that the first evaluation after Take has little to do. False when
    /// one runs or is ready, the room is not low, the last compile found no
    /// program for the stage as it is, or the evaluator draws with a GPU or
    /// checks itself against the reference.
    bool Begin(UsdTimeCode time);

    /// Whether a program is being made or waits to be taken. From any thread.
    bool IsRunning() const;

    /// Whether one waits to be taken, so that no worker reads the stage. From
    /// any thread.
    bool IsReady() const;

    /// Gives up what is being made, without waiting. What is ready is kept.
    /// From any thread and without the lock: called before that is taken, it
    /// leaves Stop less to wait for.
    void Cancel();

    /// Gives it up, ready or not, and returns once no worker reads the stage.
    void Stop();

    /// Stop, for an owner about to let go of the stage: returns once nothing
    /// that was made holds it, so that the worker is not the last to and does
    /// not close it. That is as long as it takes to clear a half made program
    /// away.
    void ReleaseStage();

    /// Has the evaluator run the program that is ready. False when none is,
    /// or when the rig was edited since it was begun, which drops it.
    bool Take();

private:
    struct _Impl;
    std::unique_ptr<_Impl> _impl;
};

} // namespace rigExec

#endif // RIGEXEC_ROOM_REFILL_H
