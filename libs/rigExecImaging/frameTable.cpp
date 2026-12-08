// Frames on demand: the frame table (frameTable.h).
#include "frameTable.h"

#include "snapshotStore.h"

#include <cmath>
#include <utility>
#include <vector>

namespace rigExec {

RigExecTicks
RigExecFrameTable::Key(double time)
{
    return RigExecNearestTicks(time);
}

std::shared_ptr<const RigExecImagingSnapshot>
RigExecFrameTable::Find(double time) const
{
    if (!std::isfinite(time)) {
        return nullptr;
    }
    std::shared_lock<std::shared_mutex> lock(_entriesMutex);
    const auto it = _entries.find(Key(time));
    return it == _entries.end() ? nullptr : it->second;
}

std::shared_ptr<const RigExecImagingSnapshot>
RigExecFrameTable::FindStale(double time) const
{
    if (!std::isfinite(time)) {
        return nullptr;
    }
    std::shared_lock<std::shared_mutex> lock(_entriesMutex);
    const auto it = _stale.find(Key(time));
    return it == _stale.end() ? nullptr : it->second;
}

void
RigExecFrameTable::Demand(double time)
{
    if (!std::isfinite(time)) {
        return;
    }
    std::lock_guard<std::mutex> lock(_demandMutex);
    const RigExecTicks key = Key(time);
    for (const double existing : _demand) {
        if (Key(existing) == key) {
            return;
        }
    }
    if (_demand.size() >= kMaxDemand) {
        _demand.erase(_demand.begin());
    }
    _demand.push_back(time);
    _demandCount.store(_demand.size());
}

std::vector<double>
RigExecFrameTable::TakeDemand()
{
    std::lock_guard<std::mutex> lock(_demandMutex);
    std::vector<double> out;
    out.swap(_demand);
    _demandCount.store(0);
    return out;
}

void
RigExecFrameTable::Insert(
    double time, std::shared_ptr<const RigExecImagingSnapshot> snapshot,
    double playhead)
{
    if (!std::isfinite(time) || !snapshot) {
        return;
    }
    // The replaced entries are released after the lock: a large snapshot
    // takes longer to destroy than to look up.
    std::vector<std::shared_ptr<const RigExecImagingSnapshot>> released;
    {
        std::unique_lock<std::shared_mutex> lock(_entriesMutex);
        auto &slot = _entries[Key(time)];
        released.push_back(std::move(slot));
        slot = std::move(snapshot);
        while (_entries.size() > kMaxEntries) {
            auto farthest = _entries.begin();
            double distance = -1.0;
            for (auto it = _entries.begin(); it != _entries.end(); ++it) {
                const double d =
                    std::abs(RigExecTicksToTimeCode(it->first) - playhead);
                if (d > distance) {
                    distance = d;
                    farthest = it;
                }
            }
            released.push_back(std::move(farthest->second));
            _entries.erase(farthest);
        }
    }
}

bool
RigExecFrameTable::ResetIfStale(uint64_t stamp)
{
    if (_haveStamp && stamp == _stamp) {
        return false;
    }
    const bool hadStamp = _haveStamp;
    _stamp = stamp;
    _haveStamp = true;
    const bool retired = Retire();
    return hadStamp && retired;
}

bool
RigExecFrameTable::Retire()
{
    std::vector<std::shared_ptr<const RigExecImagingSnapshot>> released;
    {
        std::unique_lock<std::shared_mutex> lock(_entriesMutex);
        if (_entries.empty()) {
            return false;
        }
        for (auto &[key, snapshot] : _entries) {
            auto &slot = _stale[key];
            released.push_back(std::move(slot));
            slot = std::move(snapshot);
        }
        _entries.clear();
        while (_stale.size() > kMaxEntries) {
            released.push_back(std::move(_stale.begin()->second));
            _stale.erase(_stale.begin());
        }
    }
    return true;
}

void
RigExecFrameTable::Clear()
{
    std::map<RigExecTicks, std::shared_ptr<const RigExecImagingSnapshot>>
        released;
    std::map<RigExecTicks, std::shared_ptr<const RigExecImagingSnapshot>> stale;
    {
        std::unique_lock<std::shared_mutex> lock(_entriesMutex);
        released.swap(_entries);
        stale.swap(_stale);
    }
    TakeDemand();
    _haveStamp = false;
}

size_t
RigExecFrameTable::EntryCountForTesting() const
{
    std::shared_lock<std::shared_mutex> lock(_entriesMutex);
    return _entries.size();
}

} // namespace rigExec
