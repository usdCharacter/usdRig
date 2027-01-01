// Read access to one evaluated generation, domain by domain.
#ifndef RIGEXEC_API_FRAME_READER_H
#define RIGEXEC_API_FRAME_READER_H

#include "rigExec/api/gfMath.h"
#include "rigExec/api/ticks.h"

#include "pxr/base/gf/matrix4d.h"
#include "pxr/base/gf/vec3f.h"
#include "pxr/base/tf/span.h"
#include "pxr/base/vt/array.h"
#include "pxr/base/vt/types.h"
#include "pxr/base/vt/value.h"
#include "pxr/usd/sdf/path.h"
#include "pxr/usd/usd/timeCode.h"

#include <algorithm>
#include <cstddef>
#include <iterator>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

PXR_NAMESPACE_USING_DIRECTIVE

namespace rigExec {

/// The keyed result domains of a generation.
enum class RigExecFrameDomain {
    JointFrameBase,
    JointFrameFinal,
    JointMatrix,
    ControlFrame,
    ProviderTransform,
    ProviderBaseTransform,
    SolverFrames,
    MovedProperty,
    WeightField,
    WeightFrame,
    /// CPU reference-kernel results of moved properties, present only when
    /// the scalar-reference check ran.
    ReferenceProperty,
};

inline constexpr size_t RigExecFrameDomainCount = 11;

/// One keyed domain of a generation: entries ascending by path, one per
/// path, in one contiguous block. Reads follow std::map's, so a domain
/// enumerates in the order a std::map<SdfPath, T> would. Writes keep the
/// order; appending past the last path costs no search.
template <class T> class RigExecFrameEntries {
public:
    using key_type = SdfPath;
    using mapped_type = T;
    using value_type = std::pair<SdfPath, T>;
    using size_type = size_t;
    using iterator = typename std::vector<value_type>::iterator;
    using const_iterator = typename std::vector<value_type>::const_iterator;

    size_t size() const
    {
        return _entries.size();
    }
    bool empty() const
    {
        return _entries.empty();
    }
    iterator begin()
    {
        return _entries.begin();
    }
    iterator end()
    {
        return _entries.end();
    }
    const_iterator begin() const
    {
        return _entries.begin();
    }
    const_iterator end() const
    {
        return _entries.end();
    }
    const_iterator cbegin() const
    {
        return _entries.cbegin();
    }
    const_iterator cend() const
    {
        return _entries.cend();
    }
    const value_type &operator()(size_t index) const
    {
        return _entries[index];
    }

    const_iterator find(const SdfPath &path) const
    {
        const const_iterator at = _LowerBound(path);
        return at != _entries.end() && at->first == path ? at : _entries.end();
    }
    iterator find(const SdfPath &path)
    {
        const iterator at = _LowerBound(path);
        return at != _entries.end() && at->first == path ? at : _entries.end();
    }
    size_t count(const SdfPath &path) const
    {
        return find(path) == end() ? 0 : 1;
    }
    /// Throws std::out_of_range, as std::map::at does, for a missing path.
    const T &at(const SdfPath &path) const
    {
        const const_iterator found = find(path);
        if (found == end())
            throw std::out_of_range("RigExecFrameEntries::at");
        return found->second;
    }
    T &at(const SdfPath &path)
    {
        const iterator found = find(path);
        if (found == end())
            throw std::out_of_range("RigExecFrameEntries::at");
        return found->second;
    }

    T &operator[](const SdfPath &path)
    {
        return _Place(path).first->second;
    }
    template <class V>
    std::pair<iterator, bool> emplace(const SdfPath &path, V &&value)
    {
        std::pair<iterator, bool> placed = _Place(path);
        if (placed.second)
            placed.first->second = std::forward<V>(value);
        return placed;
    }
    template <class V>
    iterator emplace_hint(const_iterator, const SdfPath &path, V &&value)
    {
        return emplace(path, std::forward<V>(value)).first;
    }
    std::pair<iterator, bool> insert(const value_type &entry)
    {
        return emplace(entry.first, entry.second);
    }
    template <class V>
    std::pair<iterator, bool> insert_or_assign(const SdfPath &path, V &&value)
    {
        std::pair<iterator, bool> placed = _Place(path);
        placed.first->second = std::forward<V>(value);
        return placed;
    }
    size_t erase(const SdfPath &path)
    {
        const iterator found = find(path);
        if (found == end())
            return 0;
        _entries.erase(found);
        return 1;
    }
    iterator erase(const_iterator at)
    {
        return _entries.erase(at);
    }
    void clear()
    {
        _entries.clear();
    }
    void reserve(size_t count)
    {
        _entries.reserve(count);
    }

    bool operator==(const RigExecFrameEntries &other) const
    {
        return _entries == other._entries;
    }
    bool operator!=(const RigExecFrameEntries &other) const
    {
        return !(*this == other);
    }

private:
    const_iterator _LowerBound(const SdfPath &path) const
    {
        return std::lower_bound(
            _entries.begin(), _entries.end(), path,
            [](const value_type &entry, const SdfPath &key) {
                return entry.first < key;
            });
    }
    iterator _LowerBound(const SdfPath &path)
    {
        return std::lower_bound(
            _entries.begin(), _entries.end(), path,
            [](const value_type &entry, const SdfPath &key) {
                return entry.first < key;
            });
    }
    /// The entry for \p path, made with a default value when absent.
    std::pair<iterator, bool> _Place(const SdfPath &path)
    {
        if (_entries.empty() || _entries.back().first < path) {
            _entries.emplace_back(path, T());
            return {std::prev(_entries.end()), true};
        }
        const iterator at = _LowerBound(path);
        if (at != _entries.end() && at->first == path)
            return {at, false};
        return {_entries.emplace(at, path, T()), true};
    }

    std::vector<value_type> _entries;
};

/// The type a moved property's value holds.
enum class RigExecMovedValueKind {
    Empty,
    Vec3fArray,
    Float,
    Double,
    Matrix,
    DoubleArray,
    Other,
};

struct RigExecFrameCounters {
    size_t referenceMismatches = 0;
    size_t referenceAgreements = 0;
    size_t comparisonMismatches = 0;
    size_t executedOpCount = 0;
};

/// One evaluated generation, read by domain.
///
/// Each domain enumerates by index in [0, GetCount) in SdfPath order, and
/// FindIndex answers one path. Paths, diagnostics and spans are borrowed for
/// the reader's lifetime; array values share the generation's storage.
/// A getter called with a domain it does not serve returns a default value.
class RigExecFrameReader {
public:
    virtual ~RigExecFrameReader() = default;

    virtual bool IsValid() const = 0;
    virtual RigExecTicks GetTicks() const = 0;
    virtual size_t GetDiagnosticCount() const = 0;
    virtual const std::string &GetDiagnostic(size_t index) const = 0;
    virtual RigExecFrameCounters GetCounters() const = 0;

    virtual size_t GetCount(RigExecFrameDomain domain) const = 0;
    virtual const SdfPath &GetPath(RigExecFrameDomain domain,
                                   size_t index) const = 0;
    virtual bool FindIndex(RigExecFrameDomain domain, const SdfPath &path,
                           size_t *index) const = 0;

    /// JointFrameBase, JointFrameFinal and ControlFrame.
    virtual RigExecPointFrame GetPointFrame(RigExecFrameDomain domain,
                                            size_t index) const = 0;
    /// JointMatrix, ProviderTransform, ProviderBaseTransform and WeightFrame.
    virtual GfMatrix4d GetMatrix(RigExecFrameDomain domain,
                                 size_t index) const = 0;
    virtual size_t GetSolverFrameCount(size_t index) const = 0;
    virtual RigExecPointFrame GetSolverFrame(size_t index,
                                             size_t frame) const = 0;
    virtual const SdfPath &GetWeightFieldTarget(size_t index) const = 0;
    virtual VtFloatArray GetWeightFieldWeights(size_t index) const = 0;

    virtual RigExecMovedValueKind GetMovedKind(size_t index) const = 0;
    virtual VtValue GetMovedValue(size_t index) const = 0;
    /// False, leaving the output alone, when the value holds another type.
    virtual bool GetMovedValue(size_t index, VtVec3fArray *value) const = 0;
    virtual bool GetMovedValue(size_t index, float *value) const = 0;
    virtual bool GetMovedValue(size_t index, double *value) const = 0;
    virtual bool GetMovedValue(size_t index, GfMatrix4d *value) const = 0;
    virtual bool GetMovedValue(size_t index, VtDoubleArray *value) const = 0;
    virtual VtValue GetReferenceValue(size_t index) const = 0;

    virtual std::shared_ptr<const RigExecFrameReader> Detached() const
    {
        return nullptr;
    }

    bool Has(RigExecFrameDomain domain, const SdfPath &path) const
    {
        size_t index = 0;
        return FindIndex(domain, path, &index);
    }

    bool FindPointFrame(RigExecFrameDomain domain, const SdfPath &path,
                        RigExecPointFrame *frame) const
    {
        size_t index = 0;
        if (!FindIndex(domain, path, &index))
            return false;
        *frame = GetPointFrame(domain, index);
        return true;
    }

    bool FindMatrix(RigExecFrameDomain domain, const SdfPath &path,
                    GfMatrix4d *matrix) const
    {
        size_t index = 0;
        if (!FindIndex(domain, path, &index))
            return false;
        *matrix = GetMatrix(domain, index);
        return true;
    }

    std::vector<RigExecPointFrame> CopySolverFrames(size_t index) const
    {
        std::vector<RigExecPointFrame> frames(GetSolverFrameCount(index));
        for (size_t k = 0; k < frames.size(); ++k)
            frames[k] = GetSolverFrame(index, k);
        return frames;
    }

    bool FindSolverFrames(const SdfPath &path,
                          std::vector<RigExecPointFrame> *frames) const
    {
        size_t index = 0;
        if (!FindIndex(RigExecFrameDomain::SolverFrames, path, &index))
            return false;
        *frames = CopySolverFrames(index);
        return true;
    }

    bool FindMovedValue(const SdfPath &path, VtValue *value) const
    {
        size_t index = 0;
        if (!FindIndex(RigExecFrameDomain::MovedProperty, path, &index))
            return false;
        *value = GetMovedValue(index);
        return true;
    }

    /// False when \p path has no moved value of type T.
    template <class T> bool FindMovedValue(const SdfPath &path, T *value) const
    {
        size_t index = 0;
        return FindIndex(RigExecFrameDomain::MovedProperty, path, &index) &&
               GetMovedValue(index, value);
    }
};

/// A generation shared between holders; immutable once shared. Values only: it
/// keeps no stage or layer, and may go on any thread, after them or before.
using RigExecSharedFrame = std::shared_ptr<const RigExecFrameReader>;

/// \p frame answered for \p time: every read but GetTime forwards to it.
class RigExecRetimedFrameReader final : public RigExecFrameReader {
public:
    /// \p frame must not be null.
    RigExecRetimedFrameReader(RigExecSharedFrame frame, RigExecTicks time)
        : _frame(std::move(frame)), _time(time)
    {
    }

    bool IsValid() const override
    {
        return _frame->IsValid();
    }
    RigExecTicks GetTicks() const override
    {
        return _time;
    }
    size_t GetDiagnosticCount() const override
    {
        return _frame->GetDiagnosticCount();
    }
    const std::string &GetDiagnostic(size_t index) const override
    {
        return _frame->GetDiagnostic(index);
    }
    RigExecFrameCounters GetCounters() const override
    {
        return _frame->GetCounters();
    }
    size_t GetCount(RigExecFrameDomain domain) const override
    {
        return _frame->GetCount(domain);
    }
    const SdfPath &GetPath(RigExecFrameDomain domain,
                           size_t index) const override
    {
        return _frame->GetPath(domain, index);
    }
    bool FindIndex(RigExecFrameDomain domain, const SdfPath &path,
                   size_t *index) const override
    {
        return _frame->FindIndex(domain, path, index);
    }
    RigExecPointFrame GetPointFrame(RigExecFrameDomain domain,
                                    size_t index) const override
    {
        return _frame->GetPointFrame(domain, index);
    }
    GfMatrix4d GetMatrix(RigExecFrameDomain domain, size_t index) const override
    {
        return _frame->GetMatrix(domain, index);
    }
    size_t GetSolverFrameCount(size_t index) const override
    {
        return _frame->GetSolverFrameCount(index);
    }
    RigExecPointFrame GetSolverFrame(size_t index, size_t frame) const override
    {
        return _frame->GetSolverFrame(index, frame);
    }
    const SdfPath &GetWeightFieldTarget(size_t index) const override
    {
        return _frame->GetWeightFieldTarget(index);
    }
    VtFloatArray GetWeightFieldWeights(size_t index) const override
    {
        return _frame->GetWeightFieldWeights(index);
    }
    RigExecMovedValueKind GetMovedKind(size_t index) const override
    {
        return _frame->GetMovedKind(index);
    }
    VtValue GetMovedValue(size_t index) const override
    {
        return _frame->GetMovedValue(index);
    }
    bool GetMovedValue(size_t index, VtVec3fArray *value) const override
    {
        return _frame->GetMovedValue(index, value);
    }
    bool GetMovedValue(size_t index, float *value) const override
    {
        return _frame->GetMovedValue(index, value);
    }
    bool GetMovedValue(size_t index, double *value) const override
    {
        return _frame->GetMovedValue(index, value);
    }
    bool GetMovedValue(size_t index, GfMatrix4d *value) const override
    {
        return _frame->GetMovedValue(index, value);
    }
    bool GetMovedValue(size_t index, VtDoubleArray *value) const override
    {
        return _frame->GetMovedValue(index, value);
    }
    VtValue GetReferenceValue(size_t index) const override
    {
        return _frame->GetReferenceValue(index);
    }
    RigExecSharedFrame Detached() const override
    {
        RigExecSharedFrame inner = _frame->Detached();
        if (!inner)
            return nullptr;
        return std::make_shared<RigExecRetimedFrameReader>(std::move(inner),
                                                           _time);
    }

private:
    RigExecSharedFrame _frame;
    RigExecTicks _time;
};

/// \p frame as read at \p time; \p frame itself when its time already is.
inline RigExecSharedFrame
RigExecFrameAtTime(RigExecSharedFrame frame, RigExecTicks time)
{
    if (!frame || frame->GetTicks() == time)
        return frame;
    return std::make_shared<RigExecRetimedFrameReader>(std::move(frame), time);
}

/// Mismatching lines appended to \p lines, in RigExecComparePoses' words,
/// for every keyed domain and the diagnostics of \p other against
/// \p reference; answers how many. Exact equality.
size_t RigExecCompareFrames(const RigExecFrameReader &reference,
                            const RigExecFrameReader &other,
                            std::vector<std::string> *lines);

} // namespace rigExec

#endif
