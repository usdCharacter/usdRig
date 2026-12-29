// Who reads a stage on a worker. See stageReading.h.
#include "rigExec/api/stageReading.h"

#include <utility>

namespace rigExec {

namespace {

thread_local RigExecStageReadingScope *_innermost = nullptr;

} // namespace

void
RigExecStageReading::_Leave()
{
    if (_readers.fetch_sub(1) == 1) {
        const std::lock_guard<std::mutex> lock(_mutex);
        _left.notify_all();
    }
}

void
RigExecStageReading::_Enter()
{
    _readers.fetch_add(1);
    if (_stopped) {
        _Leave();
        throw RigExecStageReadingStopped();
    }
}

void
RigExecStageReading::WaitUntilLeft()
{
    std::unique_lock<std::mutex> lock(_mutex);
    _left.wait(lock, [this] { return _readers == 0; });
}

RigExecStageReadingScope::RigExecStageReadingScope(
    std::shared_ptr<RigExecStageReading> reading)
    : RigExecStageReadingScope(
          RigExecStageReadingShare{std::move(reading), nullptr})
{
}

RigExecStageReadingScope::RigExecStageReadingScope(
    const RigExecStageReadingShare &share)
    : _reading(share.reading),
      _from(share.from == _innermost ? share.from : nullptr), _outer(_innermost)
{
    if (_reading) {
        _reading->_Enter();
        _reads = true;
    }
    _innermost = this;
}

RigExecStageReadingScope::~RigExecStageReadingScope()
{
    _Leave();
    _innermost = _outer;
}

void
RigExecStageReadingScope::_Leave()
{
    if (_reads) {
        _reads = false;
        _reading->_Leave();
    }
}

RigExecStageReadingShare
RigExecShareStageReading()
{
    if (!_innermost)
        return {};
    return {_innermost->_reading, _innermost};
}

void
RigExecPollStageReading()
{
    if (!_innermost || !_innermost->_reading ||
        !_innermost->_reading->IsStopped())
        return;
    // Off with every scope the exception passes through on this thread. A
    // scope of a task it does not pass through still reads.
    for (RigExecStageReadingScope *scope = _innermost; scope;
         scope = scope->_from)
        scope->_Leave();
    throw RigExecStageReadingStopped();
}

RigExecStageAwayScope::RigExecStageAwayScope()
    : _scope(_innermost && _innermost->_reads ? _innermost : nullptr)
{
    if (_scope)
        _scope->_Leave();
}

void
RigExecStageAwayScope::Return()
{
    if (_scope) {
        _scope->_reading->_Enter();
        _scope->_reads = true;
    }
}

bool
RigExecStageAwayScope::IsStopped() const
{
    return _scope && _scope->_reading->IsStopped();
}

} // namespace rigExec
