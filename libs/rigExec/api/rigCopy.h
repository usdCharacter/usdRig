// A compiled rig copied for another stage of the same layers.
#ifndef RIGEXEC_RIG_COPY_H
#define RIGEXEC_RIG_COPY_H

#include "rigExec/api/rigEvaluator.h"

#include <memory>
#include <string>

namespace rigExec {

/// An evaluator's compiled rig without its stage, its overrides or its values:
/// what RigExecSculptSession::Open takes in place of a compile. It can be used
/// once. Any thread may hold and destroy it.
class RigExecRigCopy {
    struct _Impl;
    /// Only RigExecRigCopier makes one.
    struct _Key {
        explicit _Key(int)
        {
        }
    };

public:
    RigExecRigCopy(_Key, std::unique_ptr<_Impl> impl);
    ~RigExecRigCopy();
    RigExecRigCopy(const RigExecRigCopy &) = delete;
    RigExecRigCopy &operator=(const RigExecRigCopy &) = delete;

    /// Whether the stage it was copied from is unedited since, and nothing has
    /// taken it. From any thread.
    bool Stands() const;

    /// The evaluator a compile of \p stage would leave, not evaluated yet.
    /// \p stage is composed of the same layers as the one it was copied from,
    /// in the same way. Null, with \p reason, when the copy does not stand:
    /// then compile. For a thread that may read both stages while nothing
    /// writes to either, and it polls RigExecPollStageReading.
    std::unique_ptr<RigExecRigEvaluator> Take(const UsdStageRefPtr &stage,
                                              std::string *reason = nullptr);

private:
    friend class RigExecRigCopier;
    std::unique_ptr<_Impl> _impl;
};

/// Copies an evaluator's compiled rig, a step at a time, for whoever cannot do
/// without the evaluator for as long as the whole takes. Call Step until it no
/// longer answers Working or Resting. Between two steps the evaluator may
/// evaluate and take overrides; a step that finds the stage edited or the rig
/// compiled again starts over by itself, and one that finds it evaluated
/// copies what that wrote once more.
///
/// It does not go on copying a rig that goes on changing. The first try begins
/// at once, each other one when the rig has neither been edited nor evaluated
/// for kRest milliseconds, and after kTries tries it refuses until Reset. The
/// copies it finished count too, so whoever asks for another because the last
/// one no longer stood is bound by the same rule.
///
/// The evaluator's thread only. The steps use the work pool.
class RigExecRigCopier {
public:
    static constexpr int kRest = 300;
    static constexpr int kTries = 3;

    enum class State {
        Working, ///< more steps to come
        Resting, ///< nothing to do for now: step again in a while
        Done,    ///< `copy` is set
        Refused  ///< the rig cannot be copied as it is; `reason` says why
    };

    RigExecRigCopier();
    ~RigExecRigCopier();
    RigExecRigCopier(const RigExecRigCopier &) = delete;
    RigExecRigCopier &operator=(const RigExecRigCopier &) = delete;

    /// Goes on for about \p milliseconds, or to the end when that is 0, which
    /// neither rests nor counts as a try. Refused while upstream values stand,
    /// or the rig deforms on a GPU or checks itself against the reference; and
    /// at rest, or refused when \p milliseconds is 0, while an edit is not
    /// taken up yet or edits are held.
    State Step(const RigExecRigEvaluator &evaluator, double milliseconds,
               std::shared_ptr<RigExecRigCopy> *copy,
               std::string *reason = nullptr);

    /// Drops what the steps so far copied, and counts the tries anew: for
    /// another rig, or when the artist asks for the copy anew.
    void Reset();

private:
    struct _Impl;
    std::unique_ptr<_Impl> _impl;
};

} // namespace rigExec

#endif // RIGEXEC_RIG_COPY_H
