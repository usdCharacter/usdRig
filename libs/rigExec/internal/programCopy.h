// Copies a program member by member, a slice at a time.
#ifndef RIGEXEC_PROGRAM_COPY_H
#define RIGEXEC_PROGRAM_COPY_H

#include "rigExec/internal/bakedProgramImpl.h"

#include "pxr/base/work/loops.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <iterator>
#include <map>
#include <optional>
#include <set>
#include <tuple>
#include <type_traits>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

PXR_NAMESPACE_USING_DIRECTIVE

namespace rigExec {

namespace frozenDetail {

/// A copy of many members that whoever holds their source makes a slice at a
/// time, letting go of the source in between.
///
/// What a run of the source writes may differ from slice to slice, and members
/// that name one another's versions must be of one run. So the last slice
/// (Finish) assigns every such member again, all at once, over the copy the
/// slices left, whose allocations it keeps; or Rewind and Assign do, in slices
/// between which the source does not run. Only a member added as Fixed is
/// copied once: nothing but an edit writes it, and an edit starts the copy
/// again.
class _ProgramCopy {
public:
    using Clock = std::chrono::steady_clock;

    /// Adds a member.
    template <class T> void operator()(T &to, const T &from)
    {
        _Add(to, from);
        _again.push_back({&to, &from, &_Again<T>, &_List<T>});
        if constexpr (_Compares<T>::value)
            _run.push_back({&to, &from, &_Same<T>});
    }

    /// Adds a member that only a compile or an edit writes.
    template <class T> void Fixed(T &to, const T &from)
    {
        _Add(to, from);
        if constexpr (_Compares<T>::value)
            _fixed.push_back({&to, &from, &_Same<T>});
    }

    /// Adds the members two ties name, one by one.
    template <class... T, class... U>
    void Each(std::tuple<T &...> to, std::tuple<U &...> from)
    {
        _Each(to, from, std::index_sequence_for<T...>());
    }

    /// Adds a member the clone fills itself: only its size is copied.
    template <class T>
    void Sized(std::vector<T> &to, const std::vector<T> &from)
    {
        _pieces.push_back(
            {&to, &from,
             [](void *sized, const void *source, Clock::time_point stop) {
                 return Grow(
                     static_cast<std::vector<T> *>(sized),
                     static_cast<const std::vector<T> *>(source)->size(), stop,
                     [](T *, size_t) {});
             }});
    }

    /// Grows \p to to \p size elements, each made and handed to \p fill, until
    /// \p stop: whether it has them all.
    template <class T, class Fill>
    static bool Grow(std::vector<T> *to, size_t size, Clock::time_point stop,
                     const Fill &fill)
    {
        to->reserve(size);
        for (size_t k = to->size(); k < size; ++k) {
            to->emplace_back();
            fill(&to->back(), k);
            if ((k + 1) % _kStrideOf<T> == 0 && Clock::now() >= stop)
                return k + 1 == size;
        }
        return true;
    }

    /// Runs \p copy as a member's: once, or again until it answers true.
    void Also(RigExecBakedProgramImpl &to, const RigExecBakedProgramImpl &from,
              bool (*copy)(void *to, const void *from, Clock::time_point stop))
    {
        _pieces.push_back({&to, &from, copy});
    }

    /// Copies until \p stop, on the work pool when \p parallel: true once
    /// every member has been copied.
    bool Run(Clock::time_point stop, bool parallel)
    {
        std::atomic<size_t> next{0};
        const auto work = [&](size_t, size_t) {
            // The first piece whatever the time, so that every call goes on.
            for (size_t k; (next == 0 || Clock::now() < stop) &&
                           (k = next++) < _pieces.size();)
                if (_pieces[k].copy(_pieces[k].to, _pieces[k].from, stop))
                    _pieces[k].copy = nullptr;
        };
        if (parallel)
            WorkParallelForN(_pieces.size(), work, 1);
        else
            work(0, 0);
        _pieces.erase(
            std::remove_if(_pieces.begin(), _pieces.end(),
                           [](const Piece &piece) { return !piece.copy; }),
            _pieces.end());
        return _pieces.empty();
    }

    /// Whether Run has copied every member.
    bool Done() const
    {
        return _pieces.empty();
    }

    /// Whether every member that can be compared is still the source's.
    bool Stand() const
    {
        return FixedStand() &&
               std::all_of(_run.begin(), _run.end(), [](const Fact &fact) {
                   return fact.same(fact.to, fact.from);
               });
    }

    /// Assigns every member a run writes again.
    void Finish(bool parallel)
    {
        const auto work = [&](size_t begin, size_t end) {
            for (size_t k = begin; k < end; ++k)
                _again[k].assign(_again[k].to, _again[k].from, parallel);
        };
        if (parallel)
            WorkParallelForN(_again.size(), work, 1);
        else
            work(0, _again.size());
    }

    /// Has Assign begin with the first of the members a run writes, as they
    /// are now. Only once Run has copied every member.
    void Rewind()
    {
        _left.clear();
        for (const Assigned &member : _again)
            member.list(member.to, member.from, &_left);
    }

    /// What Finish does, until \p stop: true once all are assigned. The source
    /// may not have run since Rewind.
    bool Assign(Clock::time_point stop)
    {
        std::atomic<size_t> next{0};
        WorkParallelForN(
            _left.size(),
            [&](size_t, size_t) {
                for (size_t k; (next == 0 || Clock::now() < stop) &&
                               (k = next++) < _left.size();)
                    _left[k].assign(_left[k]);
            },
            1);
        _left.erase(_left.begin(),
                    _left.begin() + std::min(next.load(), _left.size()));
        return _left.empty();
    }

    /// Whether the Fixed members that can be compared are still the source's.
    bool FixedStand() const
    {
        return std::all_of(_fixed.begin(), _fixed.end(), [](const Fact &fact) {
            return fact.same(fact.to, fact.from);
        });
    }

private:
    /// Copies its member on until \p stop; true when whole.
    struct Piece {
        void *to;
        const void *from;
        bool (*copy)(void *to, const void *from, Clock::time_point stop);
    };
    /// A member, or elements [begin, end) of a vector.
    struct Part {
        void *to;
        const void *from;
        size_t begin, end;
        void (*assign)(const Part &part);
    };
    struct Assigned {
        void *to;
        const void *from;
        void (*assign)(void *to, const void *from, bool parallel);
        void (*list)(void *to, const void *from, std::vector<Part> *parts);
    };

    struct Fact {
        const void *to;
        const void *from;
        bool (*same)(const void *to, const void *from);
    };

    /// Whether T compares, by its element where it is a container: those
    /// claim to whatever they hold.
    template <class T, class = void> struct _Compares : std::false_type {};
    template <class T>
    struct _Compares<T, std::void_t<decltype(std::declval<const T &>() ==
                                             std::declval<const T &>())>>
        : std::true_type {};
    template <class T> struct _Compares<std::vector<T>, void> : _Compares<T> {};
    template <class T>
    struct _Compares<std::optional<T>, void> : _Compares<T> {};
    template <class K, class V, class L>
    struct _Compares<std::map<K, V, L>, void> : _Compares<V> {};
    template <class K, class V, class H>
    struct _Compares<std::unordered_map<K, V, H>, void> : _Compares<V> {};
    template <class K, class V>
    struct _Compares<std::pair<K, V>, void>
        : std::conjunction<_Compares<K>, _Compares<V>> {};

    /// The elements copied between two looks at the clock: fewer of a big
    /// kind, which holds more besides.
    static constexpr size_t _kStride = 64;
    template <class T>
    static constexpr size_t _kStrideOf = sizeof(T) >= 1024  ? 1
                                         : sizeof(T) >= 256 ? 8
                                                            : _kStride;
    /// The bytes of elements, less what they point to, that one task assigns.
    static constexpr size_t _kGrain = 16384;

    using _Chain = RigExecBakedProgramImpl::GeomChain;

    template <class To, class From, size_t... I>
    void _Each(To &to, From &from, std::index_sequence<I...>)
    {
        ((*this)(std::get<I>(to), std::get<I>(from)), ...);
    }

    template <class T> void _Add(T &to, const T &from)
    {
        _pieces.push_back({&to, &from, &_Some<T>});
    }

    template <class T> static bool _Same(const void *to, const void *from)
    {
        return *static_cast<const T *>(to) == *static_cast<const T *>(from);
    }

    template <class T>
    static bool _Some(void *to, const void *from, Clock::time_point stop)
    {
        return _Copy(*static_cast<T *>(to), *static_cast<const T *>(from),
                     stop);
    }

    template <class T>
    static void _Again(void *to, const void *from, bool parallel)
    {
        _Assign(*static_cast<T *>(to), *static_cast<const T *>(from), parallel);
    }

    template <class T>
    static void _List(void *to, const void *from, std::vector<Part> *parts)
    {
        _Parts(*static_cast<T *>(to), *static_cast<const T *>(from), parts);
    }

    template <class T>
    static void _Parts(T &to, const T &from, std::vector<Part> *parts)
    {
        parts->push_back({&to, &from, 0, 0, [](const Part &part) {
                              *static_cast<T *>(part.to) =
                                  *static_cast<const T *>(part.from);
                          }});
    }

    template <class T>
    static void _Parts(std::vector<T> &to, const std::vector<T> &from,
                       std::vector<Part> *parts)
    {
        const size_t grain = std::max(size_t(1), _kGrain / sizeof(T));
        if (std::is_trivially_copyable_v<T> || to.size() != from.size() ||
            from.size() <= grain) {
            _Parts<std::vector<T>>(to, from, parts);
            return;
        }
        for (size_t k = 0; k < from.size(); k += grain)
            parts->push_back(
                {to.data(), from.data(), k, std::min(k + grain, from.size()),
                 [](const Part &part) {
                     T *const to = static_cast<T *>(part.to);
                     const T *const from = static_cast<const T *>(part.from);
                     std::copy(from + part.begin, from + part.end,
                               to + part.begin);
                 }});
    }

    static void _Parts(std::vector<_Chain> &to, const std::vector<_Chain> &from,
                       std::vector<Part> *parts)
    {
        if (to.size() != from.size()) {
            _Parts<std::vector<_Chain>>(to, from, parts);
            return;
        }
        for (size_t c = 0; c < from.size(); ++c) {
            _Parts(static_cast<RigExecBakedGeomChainFacts &>(to[c]),
                   static_cast<const RigExecBakedGeomChainFacts &>(from[c]),
                   parts);
            _Parts(to[c].revisions, from[c].revisions, parts);
            _Parts(to[c].derived, from[c].derived, parts);
        }
    }

    template <class T>
    static bool _Copy(T &to, const T &from, Clock::time_point)
    {
        to = from;
        return true;
    }

    template <class T>
    static bool _Copy(std::vector<T> &to, const std::vector<T> &from,
                      Clock::time_point stop)
    {
        if constexpr (std::is_trivially_copyable_v<T>) {
            to = from;
            return true;
        } else {
            // A run may have resized it since the last slice; Finish makes
            // the copy the source's again.
            to.reserve(from.size());
            for (size_t k = to.size(); k < from.size(); ++k) {
                to.push_back(from[k]);
                if ((k + 1) % _kStrideOf<T> == 0 && Clock::now() >= stop)
                    return k + 1 == from.size();
            }
            return true;
        }
    }

    /// A chain at a time, then its revisions and derived targets one by one: a
    /// body's chain holds most of the rig.
    static bool _Copy(std::vector<_Chain> &to, const std::vector<_Chain> &from,
                      Clock::time_point stop)
    {
        to.reserve(from.size());
        size_t c = to.size();
        if (c && (to[c - 1].revisions.size() < from[c - 1].revisions.size() ||
                  to[c - 1].derived.size() < from[c - 1].derived.size()))
            --c;
        for (; c < from.size(); ++c) {
            if (c == to.size()) {
                to.emplace_back();
                static_cast<RigExecBakedGeomChainFacts &>(to[c]) = from[c];
            }
            if (!_Copy(to[c].revisions, from[c].revisions, stop) ||
                !_Copy(to[c].derived, from[c].derived, stop))
                return false;
            if (Clock::now() >= stop)
                return c + 1 == from.size();
        }
        return true;
    }

    template <class C>
    static bool _CopyOrdered(C &to, const C &from, Clock::time_point stop)
    {
        auto at = from.begin();
        if (!to.empty()) {
            if constexpr (std::is_same_v<typename C::key_type,
                                         typename C::value_type>)
                at = from.upper_bound(*to.rbegin());
            else
                at = from.upper_bound(to.rbegin()->first);
        }
        for (size_t n = 1; at != from.end(); ++at, ++n) {
            to.emplace_hint(to.end(), *at);
            if (n % _kStrideOf<typename C::value_type> == 0 &&
                Clock::now() >= stop)
                return std::next(at) == from.end();
        }
        return true;
    }

    template <class K, class V, class L>
    static bool _Copy(std::map<K, V, L> &to, const std::map<K, V, L> &from,
                      Clock::time_point stop)
    {
        return _CopyOrdered(to, from, stop);
    }

    template <class K, class L>
    static bool _Copy(std::set<K, L> &to, const std::set<K, L> &from,
                      Clock::time_point stop)
    {
        return _CopyOrdered(to, from, stop);
    }

    /// In the source's order, so what is there says how far it came.
    template <class C>
    static bool _CopyHashed(C &to, const C &from, Clock::time_point stop)
    {
        to.reserve(from.size());
        if (to.size() >= from.size())
            return true;
        auto at = std::next(from.begin(), ptrdiff_t(to.size()));
        for (size_t n = 1; at != from.end(); ++at, ++n) {
            if (!to.insert(*at).second) {
                // Another order than the last slice's.
                to = from;
                return true;
            }
            if (n % _kStrideOf<typename C::value_type> == 0 &&
                Clock::now() >= stop)
                return std::next(at) == from.end();
        }
        return true;
    }

    template <class K, class V, class H>
    static bool _Copy(std::unordered_map<K, V, H> &to,
                      const std::unordered_map<K, V, H> &from,
                      Clock::time_point stop)
    {
        return _CopyHashed(to, from, stop);
    }

    template <class K, class H>
    static bool _Copy(std::unordered_set<K, H> &to,
                      const std::unordered_set<K, H> &from,
                      Clock::time_point stop)
    {
        return _CopyHashed(to, from, stop);
    }

    template <class T> static void _Assign(T &to, const T &from, bool)
    {
        to = from;
    }

    template <class T>
    static void _Assign(std::vector<T> &to, const std::vector<T> &from,
                        bool parallel)
    {
        const size_t grain = std::max(size_t(1), _kGrain / sizeof(T));
        if (!parallel || std::is_trivially_copyable_v<T> ||
            to.size() != from.size() || from.size() <= grain) {
            to = from;
            return;
        }
        WorkParallelForN(
            from.size(),
            [&to, &from](size_t begin, size_t end) {
                for (size_t k = begin; k < end; ++k)
                    to[k] = from[k];
            },
            grain);
    }

    static void _Assign(std::vector<_Chain> &to,
                        const std::vector<_Chain> &from, bool parallel)
    {
        if (!parallel || to.size() != from.size()) {
            to = from;
            return;
        }
        WorkParallelForN(
            from.size(),
            [&to, &from](size_t begin, size_t end) {
                for (size_t c = begin; c < end; ++c) {
                    static_cast<RigExecBakedGeomChainFacts &>(to[c]) = from[c];
                    _Assign(to[c].revisions, from[c].revisions, true);
                    _Assign(to[c].derived, from[c].derived, true);
                }
            },
            1);
    }

    std::vector<Piece> _pieces;
    std::vector<Assigned> _again;
    std::vector<Part> _left;
    std::vector<Fact> _fixed, _run;
};

/// Adds to \p list the members of \p src a clone of it keeps, for \p dst.
void _ListClone(const RigExecBakedProgramImpl &src,
                RigExecBakedProgramImpl *dst, _ProgramCopy *list);

/// What a clone holds of its own once _ListClone's copies are made: no live
/// pointer, no counts, no scratch, and no output of an op. Its first run
/// therefore runs every op, whatever the source had run.
void _ResetClone(const RigExecBakedProgramImpl &src,
                 RigExecBakedProgramImpl *dst, bool parallel);

} // namespace frozenDetail

} // namespace rigExec

#endif // RIGEXEC_PROGRAM_COPY_H
