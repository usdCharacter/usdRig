// Frames on demand: the frame table (frameTable.h).
#include "frameTable.h"

#include "snapshotStore.h"

#include <cmath>
#include <limits>
#include <utility>
#include <vector>

namespace rigExec {

namespace {

constexpr double kEmptySlot = std::numeric_limits<double>::quiet_NaN();

} // namespace

RigExecFrameTable::RigExecFrameTable()
    : _entries(std::make_unique<const Entries>())
{
    for (std::atomic<double> &slot : _demand) {
        slot.store(kEmptySlot);
    }
}

RigExecFrameTable::~RigExecFrameTable() = default;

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
    const RigExecTicks key = Key(time);
    return _entries.Read([key](const Entries &entries) {
        const auto it = entries.fresh.find(key);
        return it == entries.fresh.end() ? nullptr : it->second;
    });
}

std::shared_ptr<const RigExecImagingSnapshot>
RigExecFrameTable::FindStale(double time) const
{
    if (!std::isfinite(time)) {
        return nullptr;
    }
    const RigExecTicks key = Key(time);
    return _entries.Read([key](const Entries &entries) {
        const auto it = entries.stale.find(key);
        return it == entries.stale.end() ? nullptr : it->second;
    });
}

void
RigExecFrameTable::Demand(double time)
{
    if (!std::isfinite(time)) {
        return;
    }
    const RigExecTicks key = Key(time);
    for (const std::atomic<double> &slot : _demand) {
        const double existing = slot.load(std::memory_order_relaxed);
        if (std::isfinite(existing) && Key(existing) == key) {
            return;
        }
    }
    const size_t index = _demandNext.fetch_add(1) % kMaxDemand;
    if (!std::isfinite(_demand[index].exchange(time))) {
        _demandCount.fetch_add(1);
    }
}

std::vector<double>
RigExecFrameTable::TakeDemand()
{
    std::vector<double> out;
    const size_t start = _demandNext.load();
    for (size_t i = 0; i < kMaxDemand; ++i) {
        const double time =
            _demand[(start + i) % kMaxDemand].exchange(kEmptySlot);
        if (std::isfinite(time)) {
            out.push_back(time);
        }
    }
    if (!out.empty()) {
        _demandCount.fetch_sub(out.size());
    }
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
    auto next = std::make_unique<Entries>(_entries.Current());
    next->fresh[Key(time)] = std::move(snapshot);
    while (next->fresh.size() > kMaxEntries) {
        auto farthest = next->fresh.begin();
        double distance = -1.0;
        for (auto it = next->fresh.begin(); it != next->fresh.end(); ++it) {
            const double d =
                std::abs(RigExecTicksToTimeCode(it->first) - playhead);
            if (d > distance) {
                distance = d;
                farthest = it;
            }
        }
        next->fresh.erase(farthest);
    }
    _entries.Publish(std::move(next));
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
    if (_entries.Current().fresh.empty()) {
        return false;
    }
    auto next = std::make_unique<Entries>();
    next->stale = _entries.Current().stale;
    for (const auto &[key, snapshot] : _entries.Current().fresh) {
        next->stale[key] = snapshot;
    }
    while (next->stale.size() > kMaxEntries) {
        next->stale.erase(next->stale.begin());
    }
    _entries.Publish(std::move(next));
    return true;
}

void
RigExecFrameTable::Clear()
{
    _entries.Publish(std::make_unique<const Entries>());
    TakeDemand();
    _haveStamp = false;
}

size_t
RigExecFrameTable::EntryCountForTesting() const
{
    return _entries.Read(
        [](const Entries &entries) { return entries.fresh.size(); });
}

} // namespace rigExec
