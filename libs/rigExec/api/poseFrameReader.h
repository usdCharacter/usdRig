// A RigExecFrameReader over the domains of a RigExecRigPose.
#ifndef RIGEXEC_API_POSE_FRAME_READER_H
#define RIGEXEC_API_POSE_FRAME_READER_H

#include "rigExec/api/frameReader.h"
#include "rigExec/api/rigEvaluator.h"
#include "rigExec/api/usdTicks.h"

#include <algorithm>
#include <memory>
#include <type_traits>
#include <utility>
#include <vector>

namespace rigExec {

inline const RigExecFrameDomains kRigExecNoFrameDomains{};

class RigExecPoseFrameReader final : public RigExecFrameReader {
private:
    // Helper templates are defined before their uses: gcc and clang need it.
    template <class F>
    decltype(auto) _Visit(RigExecFrameDomain domain, F &&visit) const
    {
        switch (domain) {
        case RigExecFrameDomain::JointFrameBase:
            return visit(_domains->jointFramesBase);
        case RigExecFrameDomain::JointFrameFinal:
            return visit(_domains->jointFramesFinal);
        case RigExecFrameDomain::JointMatrix:
            return visit(_domains->jointMatricesFinal);
        case RigExecFrameDomain::ControlFrame:
            return visit(_domains->controlFrames);
        case RigExecFrameDomain::ProviderTransform:
            return visit(_domains->providerXforms);
        case RigExecFrameDomain::ProviderBaseTransform:
            return visit(_tables.providerBaseXforms);
        case RigExecFrameDomain::SolverFrames:
            return visit(_domains->solverFrames);
        case RigExecFrameDomain::MovedProperty:
            return visit(_tables.movedProperties);
        case RigExecFrameDomain::WeightField:
            return visit(_tables.weightFields);
        case RigExecFrameDomain::WeightFrame:
            return visit(_domains->weightFrames);
        case RigExecFrameDomain::ReferenceProperty:
            break;
        }
        return visit(_tables.movedPropertiesCpu);
    }

    template <class Entries>
    const typename Entries::value_type &
    _Entry(const Entries &entries, RigExecFrameDomain, size_t index) const
    {
        return entries(index);
    }

    bool _Served(RigExecFrameDomain domain) const
    {
        return _served && _served->Serves(domain);
    }

    const VtValue &_Moved(size_t index) const
    {
        return _Entry(_tables.movedProperties,
                      RigExecFrameDomain::MovedProperty, index)
            .second;
    }

    template <class T> bool _Held(size_t index, T *value) const
    {
        const VtValue &held = _Moved(index);
        if (!held.IsHolding<T>())
            return false;
        *value = held.UncheckedGet<T>();
        return true;
    }

public:
    explicit RigExecPoseFrameReader(const RigExecRigPose &pose)
        : _tables(pose), _pose(&pose), _served(&pose.served), _time(pose.ticks)
    {
    }

    explicit RigExecPoseFrameReader(std::shared_ptr<const RigExecRigPose> pose)
        : _owned(std::move(pose)), _tables(*_owned), _pose(_owned.get()),
          _served(&_owned->served), _time(_owned->ticks)
    {
    }

    RigExecPoseFrameReader(std::shared_ptr<const RigExecRigPose> pose,
                           RigExecServedFrames served)
        : _owned(std::move(pose)), _tables(*_owned), _pose(_owned.get()),
          _ownServed(std::move(served)), _served(&_ownServed),
          _time(_owned->ticks)
    {
    }

    RigExecPoseFrameReader(std::shared_ptr<const RigExecRigPose> pose,
                           std::shared_ptr<const RigExecFrameDomains> frames)
        : _owned(std::move(pose)), _ownedFrames(std::move(frames)),
          _tables(*_owned), _domains(_ownedFrames.get()), _pose(_owned.get()),
          _time(_owned->ticks)
    {
    }

    RigExecPoseFrameReader(const RigExecFrameDomains &domains,
                           RigExecTicks ticks)
        : _tables(domains), _domains(&domains), _time(ticks)
    {
    }

    RigExecPoseFrameReader(const RigExecPoseFrameReader &) = delete;
    RigExecPoseFrameReader &operator=(const RigExecPoseFrameReader &) = delete;

    const RigExecRigPose &GetPose() const
    {
        return *_pose;
    }

    RigExecSharedFrame Detached() const override
    {
        if (!_owned || !_served || !_served->HoldsView())
            return nullptr;
        return std::make_shared<RigExecPoseFrameReader>(_owned,
                                                        _served->Held());
    }

    bool IsValid() const override
    {
        return _pose && _pose->valid;
    }
    RigExecTicks GetTicks() const override
    {
        return _time;
    }
    size_t GetDiagnosticCount() const override
    {
        return _pose ? _pose->diagnostics.size() : 0;
    }
    /// \p index below GetDiagnosticCount.
    const std::string &GetDiagnostic(size_t index) const override
    {
        return _pose->diagnostics[index];
    }
    RigExecFrameCounters GetCounters() const override
    {
        RigExecFrameCounters counters;
        if (_pose) {
            counters.referenceMismatches = _pose->referenceMismatches;
            counters.referenceAgreements = _pose->referenceAgreements;
            counters.comparisonMismatches = _pose->comparisonMismatches;
            counters.executedOpCount = _pose->executedOpCount;
        }
        return counters;
    }

    size_t GetCount(RigExecFrameDomain domain) const override
    {
        if (_Served(domain))
            return _served->Count(domain);
        return _Visit(domain,
                      [](const auto &entries) { return entries.size(); });
    }

    const SdfPath &GetPath(RigExecFrameDomain domain,
                           size_t index) const override
    {
        if (_Served(domain))
            return _served->Path(domain, index);
        return _Visit(domain, [&](const auto &map) -> const SdfPath & {
            return _Entry(map, domain, index).first;
        });
    }

    bool FindIndex(RigExecFrameDomain domain, const SdfPath &path,
                   size_t *index) const override
    {
        if (_Served(domain))
            return _served->Find(domain, path, index);
        return _Visit(domain, [&](const auto &entries) {
            const auto found = entries.find(path);
            if (found == entries.end())
                return false;
            *index = size_t(found - entries.begin());
            return true;
        });
    }

    RigExecPointFrame GetPointFrame(RigExecFrameDomain domain,
                                    size_t index) const override
    {
        if (_Served(domain))
            return _served->PointFrame(domain, index);
        switch (domain) {
        case RigExecFrameDomain::JointFrameBase:
            return _Entry(_domains->jointFramesBase, domain, index).second;
        case RigExecFrameDomain::JointFrameFinal:
            return _Entry(_domains->jointFramesFinal, domain, index).second;
        case RigExecFrameDomain::ControlFrame:
            return _Entry(_domains->controlFrames, domain, index).second;
        default:
            return RigExecPointFrame();
        }
    }

    GfMatrix4d GetMatrix(RigExecFrameDomain domain, size_t index) const override
    {
        if (_Served(domain))
            return _served->Matrix(domain, index);
        switch (domain) {
        case RigExecFrameDomain::JointMatrix:
            return _Entry(_domains->jointMatricesFinal, domain, index).second;
        case RigExecFrameDomain::ProviderTransform:
            return _Entry(_domains->providerXforms, domain, index).second;
        case RigExecFrameDomain::ProviderBaseTransform:
            return _Entry(_tables.providerBaseXforms, domain, index).second;
        case RigExecFrameDomain::WeightFrame:
            return _Entry(_domains->weightFrames, domain, index).second;
        default:
            return GfMatrix4d(1.0);
        }
    }

    size_t GetSolverFrameCount(size_t index) const override
    {
        if (_Served(RigExecFrameDomain::SolverFrames))
            return _served->SolverFrameCount(index);
        return _Entry(_domains->solverFrames, RigExecFrameDomain::SolverFrames,
                      index)
            .second.size();
    }

    RigExecPointFrame GetSolverFrame(size_t index, size_t frame) const override
    {
        if (_Served(RigExecFrameDomain::SolverFrames))
            return _served->SolverFrame(index, frame);
        return _Entry(_domains->solverFrames, RigExecFrameDomain::SolverFrames,
                      index)
            .second[frame];
    }

    const SdfPath &GetWeightFieldTarget(size_t index) const override
    {
        return _Entry(_tables.weightFields, RigExecFrameDomain::WeightField,
                      index)
            .second.target;
    }

    VtFloatArray GetWeightFieldWeights(size_t index) const override
    {
        return _Entry(_tables.weightFields, RigExecFrameDomain::WeightField,
                      index)
            .second.weights;
    }

    RigExecMovedValueKind GetMovedKind(size_t index) const override
    {
        const VtValue &value = _Moved(index);
        if (value.IsEmpty())
            return RigExecMovedValueKind::Empty;
        if (value.IsHolding<VtVec3fArray>())
            return RigExecMovedValueKind::Vec3fArray;
        if (value.IsHolding<float>())
            return RigExecMovedValueKind::Float;
        if (value.IsHolding<double>())
            return RigExecMovedValueKind::Double;
        if (value.IsHolding<GfMatrix4d>())
            return RigExecMovedValueKind::Matrix;
        if (value.IsHolding<VtDoubleArray>())
            return RigExecMovedValueKind::DoubleArray;
        return RigExecMovedValueKind::Other;
    }

    VtValue GetMovedValue(size_t index) const override
    {
        return _Moved(index);
    }
    bool GetMovedValue(size_t index, VtVec3fArray *value) const override
    {
        return _Held(index, value);
    }
    bool GetMovedValue(size_t index, float *value) const override
    {
        return _Held(index, value);
    }
    bool GetMovedValue(size_t index, double *value) const override
    {
        return _Held(index, value);
    }
    bool GetMovedValue(size_t index, GfMatrix4d *value) const override
    {
        return _Held(index, value);
    }
    bool GetMovedValue(size_t index, VtDoubleArray *value) const override
    {
        return _Held(index, value);
    }

    VtValue GetReferenceValue(size_t index) const override
    {
        return _Entry(_tables.movedPropertiesCpu,
                      RigExecFrameDomain::ReferenceProperty, index)
            .second;
    }

private:
    std::shared_ptr<const RigExecRigPose> _owned;
    std::shared_ptr<const RigExecFrameDomains> _ownedFrames;
    const RigExecPoseTables &_tables;
    const RigExecFrameDomains *_domains = &kRigExecNoFrameDomains;
    const RigExecRigPose *_pose = nullptr;
    RigExecServedFrames _ownServed;
    const RigExecServedFrames *_served = nullptr;
    RigExecTicks _time;
};

inline RigExecSharedFrame
RigExecShareFrame(RigExecRigPose pose)
{
    RigExecServedFrames served = std::move(pose.served);
    return std::make_shared<RigExecPoseFrameReader>(
        std::make_shared<const RigExecRigPose>(std::move(pose)),
        std::move(served));
}

} // namespace rigExec

#endif
