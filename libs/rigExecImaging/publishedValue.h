#ifndef RIGEXEC_IMAGING_PUBLISHED_VALUE_H
#define RIGEXEC_IMAGING_PUBLISHED_VALUE_H

#include <atomic>
#include <memory>
#include <utility>
#include <vector>

namespace rigExec {

// An immutable value readers on any thread see without a lock. Read and
// Publish are sequentially consistent: a reader counted before it loads the
// pointer keeps every version it could have loaded alive, so a retired
// version is freed only by a Publish that finds no reader inside Read.
// Publish and Current are for one writer at a time.
template <class T> class RigExecPublished {
public:
    explicit RigExecPublished(std::unique_ptr<const T> initial)
        : _owned(std::move(initial))
    {
        _current.store(_owned.get());
    }

    RigExecPublished(const RigExecPublished &) = delete;
    RigExecPublished &operator=(const RigExecPublished &) = delete;

    template <class Reader> auto Read(Reader &&reader) const
    {
        _readers.fetch_add(1);
        const T *value = _current.load();
        auto result = reader(*value);
        _readers.fetch_sub(1);
        return result;
    }

    const T &Current() const
    {
        return *_owned;
    }

    void Publish(std::unique_ptr<const T> next)
    {
        _current.store(next.get());
        _retired.push_back(std::move(_owned));
        _owned = std::move(next);
        if (_readers.load() == 0) {
            _retired.clear();
        }
    }

private:
    std::unique_ptr<const T> _owned;
    std::atomic<const T *> _current{nullptr};
    mutable std::atomic<int> _readers{0};
    std::vector<std::unique_ptr<const T>> _retired;
};

} // namespace rigExec

#endif // RIGEXEC_IMAGING_PUBLISHED_VALUE_H
