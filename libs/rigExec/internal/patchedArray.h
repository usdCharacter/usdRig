#ifndef RIGEXEC_INTERNAL_PATCHED_ARRAY_H
#define RIGEXEC_INTERNAL_PATCHED_ARRAY_H

#include "pxr/base/vt/array.h"

#include <algorithm>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

namespace rigExec {

/// An array some rows of which change at a time, each state of it a VtArray
/// that stands as it was handed out. A state no array shares any more is
/// brought up to date and written again, so a change costs the rows it names,
/// and the whole array only while others hold every state there is. One thread
/// changes it; any may hold and drop what it handed out, also after it is gone.
template <class T> class RigExecPatchedArray {
public:
    RigExecPatchedArray() = default;
    RigExecPatchedArray(const RigExecPatchedArray &) = delete;
    RigExecPatchedArray &operator=(const RigExecPatchedArray &) = delete;
    ~RigExecPatchedArray()
    {
        Clear();
    }

    /// The array as it stands.
    const pxr::VtArray<T> &Get() const
    {
        return _standing;
    }

    /// Starts anew from \p array.
    void Reset(const pxr::VtArray<T> &array)
    {
        if (_standing.IsIdentical(array))
            return;
        Clear();
        _standing = array;
    }

    /// Puts \p values, \p size elements a row, at \p rows of \p size elements
    /// each, all of them inside the array.
    const pxr::VtArray<T> &Patch(const std::vector<int> &rows, size_t size,
                                 const T *values)
    {
        if (rows.empty())
            return _standing;
        if (size != _size) {
            for (_State *state : _states)
                state->whole = true;
            _size = size;
        }
        _State *state = _Free();
        T *to = state->values.data();
        const T *from = _standing.cdata();
        if (state->whole)
            std::copy_n(from, _standing.size(), to);
        else
            for (const int row : state->behind)
                std::copy_n(from + size_t(row) * size, size,
                            to + size_t(row) * size);
        state->behind.clear();
        state->whole = false;
        for (size_t k = 0; k < rows.size(); ++k)
            std::copy_n(values + k * size, size, to + size_t(rows[k]) * size);
        for (_State *other : _states) {
            if (other == state || other->whole)
                continue;
            if ((other->behind.size() + rows.size()) * size >= _standing.size())
                other->whole = true;
            else
                other->behind.insert(other->behind.end(), rows.begin(),
                                     rows.end());
        }
        state->holders.fetch_add(1, std::memory_order_relaxed);
        _standing = pxr::VtArray<T>(state, to, state->values.size());
        return _standing;
    }

    /// Lets go of the array and of what is kept to write it again.
    void Clear()
    {
        _standing = pxr::VtArray<T>();
        for (_State *state : _states)
            _State::Drop(state);
        _states.clear();
    }

private:
    struct _State : pxr::Vt_ArrayForeignDataSource {
        _State() : pxr::Vt_ArrayForeignDataSource(&_State::Drop)
        {
        }
        static void Drop(pxr::Vt_ArrayForeignDataSource *source)
        {
            _State *state = static_cast<_State *>(source);
            if (state->holders.fetch_sub(1, std::memory_order_acq_rel) == 1)
                std::unique_ptr<_State>(state).reset();
        }
        std::vector<T> values;
        /// The rows that changed since it stood, or that it is all to be
        /// copied.
        std::vector<int> behind;
        bool whole = true;
        /// This object, and the arrays that share it as one.
        std::atomic<int> holders{1};
    };

    /// A state no array shares: one kept, the least behind, or a new one.
    _State *_Free()
    {
        _State *best = nullptr;
        const auto cost = [](const _State &state) {
            return state.whole ? SIZE_MAX : state.behind.size();
        };
        for (_State *state : _states)
            if (state->holders.load(std::memory_order_acquire) == 1 &&
                (!best || cost(*state) < cost(*best)))
                best = state;
        if (best)
            return best;
        if (_states.size() == kStates) {
            _State::Drop(_states.front());
            _states.erase(_states.begin());
        }
        // Its holders own it as one: the last to let go deletes it.
        auto made = std::make_unique<_State>();
        made->values.resize(_standing.size());
        _states.push_back(made.get());
        return made.release();
    }

    static constexpr size_t kStates = 4;
    pxr::VtArray<T> _standing;
    std::vector<_State *> _states;
    size_t _size = 0;
};

} // namespace rigExec

#endif
