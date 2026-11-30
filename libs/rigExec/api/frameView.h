#ifndef RIGEXEC_API_FRAME_VIEW_H
#define RIGEXEC_API_FRAME_VIEW_H

/// What one evaluated value holds, and every bound output of one evaluation
/// held at once.

#include "rigExec/api/rigDesc.h"
#include "rigExec/api/view.h"

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace rigExec {

struct RigExecFrameBlock;

/// The value's own size, plus, for an array type (one with an element
/// type), the elements it holds; 0 for an empty view.
size_t RigExecValueBytes(const RigExecValueView &view);
/// How many elements a type with an element count holds; 1 for any other
/// value; 0 for an empty view.
size_t RigExecValueCount(const RigExecValueView &view);
/// An array's first element; null for other types and empty views.
const void *RigExecValueElements(const RigExecValueView &view);

/// Which stored value an output's view reads: the published arenas of the
/// run, the output's pool and arena there, and the evaluation that wrote
/// it. Equal identities read the same bytes, so a reader can tell an
/// unchanged output, or two holders of one value, without reading it.
struct RigExecValueIdentity {
    const void *set = nullptr;
    uint32_t pool = kRigExecInvalidIndex;
    const void *arena = nullptr;
    uint64_t generation = 0;

    bool operator==(const RigExecValueIdentity &other) const
    {
        return set == other.set && pool == other.pool && arena == other.arena &&
               generation == other.generation;
    }
    bool operator!=(const RigExecValueIdentity &other) const
    {
        return !(*this == other);
    }
};

class RigExecFrameView {
public:
    RigExecFrameView() = default;
    RigExecFrameView(const RigExecFrameView &other);
    RigExecFrameView(RigExecFrameView &&other) noexcept;
    RigExecFrameView &operator=(const RigExecFrameView &other);
    RigExecFrameView &operator=(RigExecFrameView &&other) noexcept;
    ~RigExecFrameView();

    explicit operator bool() const
    {
        return _valid;
    }
    const std::string &Error() const
    {
        return _error;
    }
    uint64_t Generation() const
    {
        return _generation;
    }
    size_t OutputCount() const;
    RigExecOutputId OutputAt(size_t position) const;
    const void *DataAt(size_t position) const;
    RigExecValueView View(RigExecOutputId output) const;
    RigExecValueIdentity Identity(RigExecOutputId output) const;
    void Reset();

private:
    friend struct RigExecViewAccess;

    size_t _Position(RigExecOutputId output) const;

    std::shared_ptr<const void> _owner;
    RigExecFrameBlock *_block = nullptr;
    std::string _error;
    uint64_t _generation = 0;
    bool _valid = false;
};

} // namespace rigExec

#endif
