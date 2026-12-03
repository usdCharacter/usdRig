#ifndef RIGEXEC_TESTS_FRAME_READ_H
#define RIGEXEC_TESTS_FRAME_READ_H

#include "rigExec/api/frameReader.h"
#include "rigExec/api/poseFrameReader.h"
#include "rigExec/api/rigEvaluator.h"

#include <cstddef>
#include <iterator>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace rigExecTest {

template <rigExec::RigExecFrameDomain D> struct FrameDomainValue;

template <rigExec::RigExecFrameDomain D> struct FramePointValue {
    using Type = rigExec::RigExecPointFrame;
    static Type Get(const rigExec::RigExecFrameReader &reader, size_t index)
    {
        return reader.GetPointFrame(D, index);
    }
};

template <rigExec::RigExecFrameDomain D> struct FrameMatrixValue {
    using Type = GfMatrix4d;
    static Type Get(const rigExec::RigExecFrameReader &reader, size_t index)
    {
        return reader.GetMatrix(D, index);
    }
};

template <>
struct FrameDomainValue<rigExec::RigExecFrameDomain::JointFrameBase>
    : FramePointValue<rigExec::RigExecFrameDomain::JointFrameBase> {};
template <>
struct FrameDomainValue<rigExec::RigExecFrameDomain::JointFrameFinal>
    : FramePointValue<rigExec::RigExecFrameDomain::JointFrameFinal> {};
template <>
struct FrameDomainValue<rigExec::RigExecFrameDomain::ControlFrame>
    : FramePointValue<rigExec::RigExecFrameDomain::ControlFrame> {};
template <>
struct FrameDomainValue<rigExec::RigExecFrameDomain::JointMatrix>
    : FrameMatrixValue<rigExec::RigExecFrameDomain::JointMatrix> {};
template <>
struct FrameDomainValue<rigExec::RigExecFrameDomain::ProviderTransform>
    : FrameMatrixValue<rigExec::RigExecFrameDomain::ProviderTransform> {};
template <>
struct FrameDomainValue<rigExec::RigExecFrameDomain::ProviderBaseTransform>
    : FrameMatrixValue<rigExec::RigExecFrameDomain::ProviderBaseTransform> {};
template <>
struct FrameDomainValue<rigExec::RigExecFrameDomain::WeightFrame>
    : FrameMatrixValue<rigExec::RigExecFrameDomain::WeightFrame> {};

template <> struct FrameDomainValue<rigExec::RigExecFrameDomain::SolverFrames> {
    using Type = std::vector<rigExec::RigExecPointFrame>;
    static Type Get(const rigExec::RigExecFrameReader &reader, size_t index)
    {
        return reader.CopySolverFrames(index);
    }
};

template <>
struct FrameDomainValue<rigExec::RigExecFrameDomain::MovedProperty> {
    using Type = VtValue;
    static Type Get(const rigExec::RigExecFrameReader &reader, size_t index)
    {
        return reader.GetMovedValue(index);
    }
};

template <>
struct FrameDomainValue<rigExec::RigExecFrameDomain::ReferenceProperty> {
    using Type = VtValue;
    static Type Get(const rigExec::RigExecFrameReader &reader, size_t index)
    {
        return reader.GetReferenceValue(index);
    }
};

template <> struct FrameDomainValue<rigExec::RigExecFrameDomain::WeightField> {
    using Type = rigExec::RigExecResolvedWeightField;
    static Type Get(const rigExec::RigExecFrameReader &reader, size_t index)
    {
        return Type{reader.GetWeightFieldTarget(index),
                    reader.GetWeightFieldWeights(index)};
    }
};

template <rigExec::RigExecFrameDomain D> class FrameDomain {
public:
    using key_type = SdfPath;
    using mapped_type = typename FrameDomainValue<D>::Type;
    using value_type = std::pair<SdfPath, mapped_type>;
    using size_type = size_t;

    class const_iterator {
    public:
        using iterator_category = std::forward_iterator_tag;
        using value_type = FrameDomain::value_type;
        using difference_type = std::ptrdiff_t;
        using pointer = const value_type *;
        using reference = const value_type &;

        const_iterator() = default;
        const_iterator(
            std::shared_ptr<const rigExec::RigExecFrameReader> reader,
            size_t index)
            : _reader(std::move(reader)), _index(index)
        {
            _Load();
        }
        reference operator*() const
        {
            return _entry;
        }
        pointer operator->() const
        {
            return &_entry;
        }
        const_iterator &operator++()
        {
            ++_index;
            _Load();
            return *this;
        }
        const_iterator operator++(int)
        {
            const_iterator before = *this;
            ++*this;
            return before;
        }
        bool operator==(const const_iterator &other) const
        {
            return _index == other._index;
        }
        bool operator!=(const const_iterator &other) const
        {
            return _index != other._index;
        }

    private:
        void _Load()
        {
            if (_reader && _index < _reader->GetCount(D))
                _entry = value_type(_reader->GetPath(D, _index),
                                    FrameDomainValue<D>::Get(*_reader, _index));
        }

        std::shared_ptr<const rigExec::RigExecFrameReader> _reader;
        size_t _index = 0;
        value_type _entry;
    };
    using iterator = const_iterator;

    explicit FrameDomain(
        std::shared_ptr<const rigExec::RigExecFrameReader> reader)
        : _reader(std::move(reader))
    {
    }

    size_t size() const
    {
        return _reader->GetCount(D);
    }
    bool empty() const
    {
        return size() == 0;
    }
    const_iterator begin() const
    {
        return const_iterator(_reader, 0);
    }
    const_iterator end() const
    {
        return const_iterator(nullptr, size());
    }
    const_iterator find(const SdfPath &path) const
    {
        size_t index = 0;
        return _reader->FindIndex(D, path, &index)
                   ? const_iterator(_reader, index)
                   : end();
    }
    size_t count(const SdfPath &path) const
    {
        return _reader->Has(D, path) ? 1 : 0;
    }
    mapped_type at(const SdfPath &path) const
    {
        size_t index = 0;
        if (!_reader->FindIndex(D, path, &index))
            throw std::out_of_range("rigExecTest::FrameDomain::at");
        return FrameDomainValue<D>::Get(*_reader, index);
    }

    bool operator==(const FrameDomain &other) const
    {
        if (size() != other.size())
            return false;
        for (const_iterator a = begin(), b = other.begin(); a != end();
             ++a, ++b) {
            if (!(a->first == b->first && a->second == b->second))
                return false;
        }
        return true;
    }
    bool operator!=(const FrameDomain &other) const
    {
        return !(*this == other);
    }

private:
    std::shared_ptr<const rigExec::RigExecFrameReader> _reader;
};

struct FrameRead {
    explicit FrameRead(std::shared_ptr<const rigExec::RigExecFrameReader> frame)
        : reader(frame), jointFramesBase(frame), jointFramesFinal(frame),
          jointMatricesFinal(frame), controlFrames(frame),
          providerXforms(frame), providerBaseXforms(frame), solverFrames(frame),
          movedProperties(frame), movedPropertiesCpu(frame),
          weightFields(frame), weightFrames(frame)
    {
    }

    std::shared_ptr<const rigExec::RigExecFrameReader> reader;
    FrameDomain<rigExec::RigExecFrameDomain::JointFrameBase> jointFramesBase;
    FrameDomain<rigExec::RigExecFrameDomain::JointFrameFinal> jointFramesFinal;
    FrameDomain<rigExec::RigExecFrameDomain::JointMatrix> jointMatricesFinal;
    FrameDomain<rigExec::RigExecFrameDomain::ControlFrame> controlFrames;
    FrameDomain<rigExec::RigExecFrameDomain::ProviderTransform> providerXforms;
    FrameDomain<rigExec::RigExecFrameDomain::ProviderBaseTransform>
        providerBaseXforms;
    FrameDomain<rigExec::RigExecFrameDomain::SolverFrames> solverFrames;
    FrameDomain<rigExec::RigExecFrameDomain::MovedProperty> movedProperties;
    FrameDomain<rigExec::RigExecFrameDomain::ReferenceProperty>
        movedPropertiesCpu;
    FrameDomain<rigExec::RigExecFrameDomain::WeightField> weightFields;
    FrameDomain<rigExec::RigExecFrameDomain::WeightFrame> weightFrames;
};

inline FrameRead
ReadFrame(const rigExec::RigExecFrameReader &frame)
{
    return FrameRead(std::shared_ptr<const rigExec::RigExecFrameReader>(
        std::shared_ptr<const rigExec::RigExecFrameReader>(), &frame));
}

inline FrameRead
ReadFrame(rigExec::RigExecSharedFrame frame)
{
    return FrameRead(std::move(frame));
}

struct HandPose : rigExec::RigExecFrameDomains {
    bool valid = false;
    rigExec::RigExecTicks ticks = rigExec::kRigExecDefaultTicks;
    std::vector<std::string> diagnostics;
};

inline rigExec::RigExecSharedFrame
ShareHandPose(const HandPose &hand)
{
    rigExec::RigExecRigPose pose;
    static_cast<rigExec::RigExecPoseTables &>(pose) = hand;
    pose.valid = hand.valid;
    pose.ticks = hand.ticks;
    pose.diagnostics = hand.diagnostics;
    return std::make_shared<rigExec::RigExecPoseFrameReader>(
        std::make_shared<const rigExec::RigExecRigPose>(std::move(pose)),
        std::make_shared<const rigExec::RigExecFrameDomains>(hand));
}

inline FrameRead
ReadFrame(const HandPose &hand)
{
    return FrameRead(ShareHandPose(hand));
}

inline FrameRead
ReadFrame(const rigExec::RigExecRigPose &pose)
{
    return FrameRead(std::make_shared<rigExec::RigExecPoseFrameReader>(pose));
}

inline FrameRead
ReadFrame(rigExec::RigExecRigPose &&pose)
{
    return FrameRead(std::make_shared<rigExec::RigExecPoseFrameReader>(
        std::make_shared<const rigExec::RigExecRigPose>(std::move(pose))));
}

} // namespace rigExecTest

#endif
