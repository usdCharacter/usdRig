// Frames on demand (docs/specs/frames-on-demand.md): the rig's evaluated
// output at frames other than the displayed one, for any Hydra reader that
// samples a rig output at a time offset (onion skins, export, pickers).
//
// One table per imaging context. Each entry is an UNPUBLISHED combined
// snapshot of one absolute time, built on the owner (UI) thread from the
// frame cache by RigExecImagingRegistry::ServiceFrameDemand; nothing here
// evaluates. Readers on any thread (Storm's sync threads included) look a
// time up; a miss is recorded as demand and answered "not yet". The owner
// turns demand into warm requests for the background workers and, once a
// frame is cached, into an entry plus PrimsDirtied for the rig's outputs.
//
// Thread safety: Find, FindStale, Demand and HasDemand are safe on any
// thread and take no lock; every other member is owner-thread only. Entries
// are immutable once inserted; every change publishes a new version of the
// table (publishedValue.h).
#ifndef RIGEXEC_IMAGING_FRAME_TABLE_H
#define RIGEXEC_IMAGING_FRAME_TABLE_H

#include "publishedValue.h"
#include "rigExec/api/ticks.h"

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <map>
#include <memory>
#include <vector>

namespace rigExec {

struct RigExecImagingSnapshot;

class RigExecFrameTable {
public:
    /// Most entries kept; inserting past it drops the entry farthest from
    /// the playhead the owner passes.
    static constexpr size_t kMaxEntries = 128;
    /// Most outstanding demanded frames; older demand is dropped first.
    static constexpr size_t kMaxDemand = 256;

    /// The snapshot of \p time, or null. Any thread.
    std::shared_ptr<const RigExecImagingSnapshot> Find(double time) const;

    /// The entry \p time had before the last reset or Retire, or null. Only
    /// for readers that show a superseded frame until the fresh one answers
    /// (onion skin ghosts). Any thread.
    std::shared_ptr<const RigExecImagingSnapshot> FindStale(double time) const;

    /// Records that a reader asked for \p time and found nothing. Any
    /// thread. Past kMaxDemand outstanding times the oldest is overwritten.
    void Demand(double time);

    /// True while demand waits for the owner. Any thread (one atomic load).
    bool HasDemand() const
    {
        return _demandCount.load() != 0;
    }

    /// The demanded times, oldest first, and clears them. Owner thread.
    std::vector<double> TakeDemand();

    /// Adds or replaces \p time's entry. Owner thread.
    void Insert(double time,
                std::shared_ptr<const RigExecImagingSnapshot> snapshot,
                double playhead);

    /// True when \p time has an entry. Owner thread (or any thread).
    bool Contains(double time) const
    {
        return bool(Find(time));
    }

    /// Drops every entry when \p stamp differs from the current one (the
    /// rig, its inputs or the stage changed). Returns true when it did.
    /// Dropped entries stay reachable through FindStale. Demand is kept.
    /// Owner thread.
    bool ResetIfStale(uint64_t stamp);

    /// Drops every entry as ResetIfStale does, keeping the stamp. Returns
    /// true when there were entries. Owner thread.
    bool Retire();

    /// Drops every entry, stale ones included, and every demand. Owner
    /// thread.
    void Clear();

    size_t EntryCountForTesting() const;
    uint64_t Stamp() const
    {
        return _stamp;
    }

    static RigExecTicks Key(double time);

    RigExecFrameTable();
    ~RigExecFrameTable();
    RigExecFrameTable(const RigExecFrameTable &) = delete;
    RigExecFrameTable &operator=(const RigExecFrameTable &) = delete;

private:
    using Map =
        std::map<RigExecTicks, std::shared_ptr<const RigExecImagingSnapshot>>;
    struct Entries {
        Map fresh;
        Map stale;
    };

    RigExecPublished<Entries> _entries;

    static_assert(std::atomic<double>::is_always_lock_free,
                  "demand slots must be lock-free");
    std::array<std::atomic<double>, kMaxDemand> _demand;
    std::atomic<size_t> _demandNext{0};
    std::atomic<size_t> _demandCount{0};

    uint64_t _stamp = 0;
    bool _haveStamp = false;
};

using RigExecFrameTablePtr = std::shared_ptr<RigExecFrameTable>;

} // namespace rigExec

#endif // RIGEXEC_IMAGING_FRAME_TABLE_H
