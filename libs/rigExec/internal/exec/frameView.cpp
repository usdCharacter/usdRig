#include "rigExec/api/frameView.h"
#include "rigExec/internal/exec/view.h"

#include <algorithm>
#include <string>
#include <utility>

namespace rigExec {

namespace {

const RigExecTypeDesc *
DescOf(const RigExecValueView &view)
{
    return view ? RigExecRegistry::Get().TypeAt(view.Type()->Index()).desc
                : nullptr;
}

} // namespace

size_t
RigExecValueBytes(const RigExecValueView &view)
{
    const RigExecTypeDesc *d = DescOf(view);
    if (!d)
        return 0;
    if (!d->element || !d->count)
        return d->size;
    const RigExecTypeDesc &element =
        *RigExecRegistry::Get().TypeAt(d->element->Index()).desc;
    return d->size + d->count(view.Data()) * element.size;
}

size_t
RigExecValueCount(const RigExecValueView &view)
{
    const RigExecTypeDesc *d = DescOf(view);
    if (!d)
        return 0;
    return d->count ? d->count(view.Data()) : 1;
}

const void *
RigExecValueElements(const RigExecValueView &view)
{
    const RigExecTypeDesc *d = DescOf(view);
    if (!d || !d->element || !d->data)
        return nullptr;
    // data takes a mutable value but only reports where the elements are.
    return d->data(const_cast<void *>(view.Data()));
}

RigExecFrameView::RigExecFrameView(const RigExecFrameView &other)
    : _owner(other._owner), _block(other._block), _error(other._error),
      _generation(other._generation), _valid(other._valid)
{
    if (_block)
        _block->holds.fetch_add(1, std::memory_order_relaxed);
}

RigExecFrameView::RigExecFrameView(RigExecFrameView &&other) noexcept
    : _owner(std::move(other._owner)),
      _block(std::exchange(other._block, nullptr)),
      _error(std::move(other._error)),
      _generation(std::exchange(other._generation, 0)),
      _valid(std::exchange(other._valid, false))
{
}

RigExecFrameView &
RigExecFrameView::operator=(const RigExecFrameView &other)
{
    if (this != &other) {
        RigExecFrameView copy(other);
        *this = std::move(copy);
    }
    return *this;
}

RigExecFrameView &
RigExecFrameView::operator=(RigExecFrameView &&other) noexcept
{
    if (this != &other) {
        Reset();
        _owner = std::move(other._owner);
        _block = std::exchange(other._block, nullptr);
        _error = std::move(other._error);
        _generation = std::exchange(other._generation, 0);
        _valid = std::exchange(other._valid, false);
    }
    return *this;
}

RigExecFrameView::~RigExecFrameView()
{
    Reset();
}

void
RigExecFrameView::Reset()
{
    if (_block && _block->holds.fetch_sub(1, std::memory_order_acq_rel) == 1) {
        for (const RigExecFrameEntry &entry : _block->entries)
            entry.pins->fetch_sub(1, std::memory_order_release);
        _block->free.store(true, std::memory_order_release);
    }
    _block = nullptr;
    _error.clear();
    _generation = 0;
    _valid = false;
    _owner.reset();
}

size_t
RigExecFrameView::OutputCount() const
{
    return _block ? _block->entries.size() : 0;
}

size_t
RigExecFrameView::_Position(RigExecOutputId output) const
{
    if (!_block)
        return SIZE_MAX;
    const std::vector<RigExecFrameEntry> &entries = _block->entries;
    if (output.index < entries.size() &&
        entries[output.index].output == output.index)
        return output.index;
    const auto at =
        std::lower_bound(entries.begin(), entries.end(), output.index,
                         [](const RigExecFrameEntry &entry, uint32_t index) {
                             return entry.output < index;
                         });
    return at != entries.end() && at->output == output.index
               ? size_t(at - entries.begin())
               : SIZE_MAX;
}

RigExecOutputId
RigExecFrameView::OutputAt(size_t position) const
{
    return position < OutputCount()
               ? RigExecOutputId{_block->entries[position].output}
               : RigExecOutputId{kRigExecInvalidIndex};
}

const void *
RigExecFrameView::DataAt(size_t position) const
{
    return position < OutputCount() ? _block->entries[position].data : nullptr;
}

RigExecValueView
RigExecFrameView::View(RigExecOutputId output) const
{
    const size_t at = _Position(output);
    if (at == SIZE_MAX)
        return RigExecValueView();
    const RigExecFrameEntry &entry = _block->entries[at];
    return RigExecViewAccess::Lend(_owner, entry.pins, entry.data, entry.type,
                                   entry.generation);
}

RigExecValueIdentity
RigExecFrameView::Identity(RigExecOutputId output) const
{
    const size_t at = _Position(output);
    if (at == SIZE_MAX)
        return RigExecValueIdentity();
    const RigExecFrameEntry &entry = _block->entries[at];
    return RigExecValueIdentity{_owner.get(), entry.pool, entry.arena,
                                entry.generation};
}

RigExecValueView
RigExecViewAccess::Lend(std::shared_ptr<const void> owner,
                        std::atomic<uint32_t> *pins, const void *data,
                        const RigExecTypeHandle *type, uint64_t generation)
{
    RigExecValueView view;
    pins->fetch_add(1, std::memory_order_relaxed);
    view._owner = std::move(owner);
    view._pins = pins;
    view._data = data;
    view._type = type;
    view._generation = generation;
    return view;
}

RigExecFrameView
RigExecViewAccess::Outputs(const RigExecRun &run,
                           const RigExecOutputId *outputs, size_t count,
                           std::string *error)
{
    RigExecFrameView frame;
    const RigExecProgram &p = *run.program;
    for (size_t i = 0; outputs && i < count; ++i) {
        if (outputs[i].index >= p.outputSlots.size() ||
            (i && outputs[i].index <= outputs[i - 1].index)) {
            frame._error = "no output " + std::to_string(outputs[i].index) +
                           " in ascending order";
            if (error)
                *error = frame._error;
            return frame;
        }
    }
    frame._generation = run.generation;
    if (!run.failure.empty()) {
        frame._error = "no valid value: " + run.failure;
        if (error)
            *error = frame._error;
        return frame;
    }
    const RigExecRegistry &registry = RigExecRegistry::Get();
    RigExecFrameBlock &block = run.published->TakeBlock();
    block.entries.resize(outputs ? count : p.outputSlots.size());
    for (size_t i = 0; i < block.entries.size(); ++i) {
        const uint32_t output = outputs ? outputs[i].index : uint32_t(i);
        const RigExecProgramSlot &place = p.slots[p.outputSlots[output]];
        RigExecPublishedPool &pool = run.published->pools[place.arenaIndex];
        RigExecPublishedArena &arena = *pool.arenas[pool.current];
        arena.pins.fetch_add(1, std::memory_order_relaxed);
        RigExecFrameEntry &entry = block.entries[i];
        entry.pins = &arena.pins;
        entry.arena = &arena;
        entry.data = arena.storage.Data();
        entry.type = registry.TypeAt(place.type).handle;
        entry.generation = arena.generation;
        entry.pool = place.arenaIndex;
        entry.output = output;
    }
    block.holds.store(1, std::memory_order_relaxed);
    frame._block = &block;
    frame._owner = run.published;
    frame._valid = true;
    return frame;
}

RigExecFrameView
RigExecViewAccess::Frame(const RigExecRun &run, std::string *error)
{
    return Outputs(run, nullptr, 0, error);
}

} // namespace rigExec
