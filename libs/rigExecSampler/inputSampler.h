// rigExecSampler: feeds an evaluator's host inputs (rigExec/api/hostInputs.h)
// from the stage it plays over. A .rigexec's inputs are attributes of the
// stage it was baked from, each starting at its value at the bake time.
// Playing the binary along the stage's timeline means handing the reader, at
// every new time, the values the stage holds there. Only the inputs the file marks Animated can hold
// another value at another time. Explicit static SourceBacked rows are also
// sampled to transport Default edits; under SetStaticInputSkip only by an
// Apply that refreshes (NoteStageChanged). Reads are raw typed Gets of
// the attribute itself (the runtime performs the connection walks). A time
// equal to the last one makes no calls, so the reader's closure sees time
// move exactly when it did.
// The sampler holds attribute handles, no locks and no shared state: one
// sampler per evaluator, used on the thread that owns both and the stage.
#ifndef RIGEXEC_SAMPLER_INPUT_SAMPLER_H
#define RIGEXEC_SAMPLER_INPUT_SAMPLER_H

#include "rigExec/api/hostInputs.h"
#include "rigExecRuntime/runtime.h"

#include "pxr/base/tf/type.h"
#include "pxr/base/vt/value.h"
#include "pxr/usd/sdf/path.h"
#include "pxr/usd/usd/attribute.h"
#include "pxr/usd/usd/attributeQuery.h"
#include "pxr/usd/usd/stage.h"
#include "pxr/usd/usd/timeCode.h"

#include <cstddef>
#include <string>
#include <vector>

namespace rigExec {

/// The value type an input of \p tag holds, the way the bake typed its
/// slot: the attribute's own type, any role.
PXR_NS::TfType RigExecInputTagType(RrInputTag tag);

/// The name of \p tag's type as a stage spells it ("double", "matrix4d").
const char *RigExecInputTagName(RrInputTag tag);

/// \p value as an input value of \p tag, for SetSampledInputAt. False when
/// \p value does not hold exactly RigExecInputTagType(tag), and for a Token
/// input, which is set by its text (SetInputToken).
bool RigExecInputValueFrom(const PXR_NS::VtValue &value, RrInputTag tag,
                           RrInputValue *out);

/// A borrowed view of \p value's array elements, for SetInputArray, which
/// copies them. False unless the held array type equals \p tag. Token and
/// bool arrays require owned text/byte conversion in RigExecSampleInputAt.
bool RigExecInputArrayFrom(const PXR_NS::VtValue &value, RrInputTag tag,
                           RigExecRuntimeArray *out);

/// Sets host input \p input of \p inputs to \p attribute's typed value at
/// \p time, as Apply sets a bound input: SetHostInput with the value as the
/// stage holds it, finite or not, an array of any count; ClearHostInput when
/// the read fails, saying whether a block caused it where the input tells
/// one apart. False with the evaluator's reason when it refuses.
bool RigExecSampleInputAt(const PXR_NS::UsdAttribute &attribute, size_t input,
                          PXR_NS::UsdTimeCode time, RigExecHostInputs *inputs,
                          std::string *error);

/// As above, reading through a retained \p query, which caches its resolve:
/// rebuild it after a stage change.
bool RigExecSampleInputAt(const PXR_NS::UsdAttributeQuery &query, size_t input,
                          PXR_NS::UsdTimeCode time, RigExecHostInputs *inputs,
                          std::string *error);

struct RigExecPathRelocation {
    PXR_NS::SdfPath rigFrom, rigTo;
    PXR_NS::SdfPath rootFrom, rootTo;

    PXR_NS::SdfPath Apply(const PXR_NS::SdfPath &path) const;
};

class RigExecInputSampler {
public:
    /// Resolves every fed input of \p inputs (RigExecHostInputInfo::fed) to
    /// the attribute of \p stage at the input's path. A scalar input or a
    /// fed input the stage lacks, or whose attribute holds another value
    /// type, keeps what the evaluator holds and gets one warning
    /// (GetWarnings). Notes the inputs marked animated. The values the
    /// inputs hold count as sampled at GetHostInputsTime when they have
    /// one. False with the reason when \p stage is null.
    bool
    Bind(const PXR_NS::UsdStagePtr &stage, const RigExecHostInputs &inputs,
         std::string *error,
         const RigExecPathRelocation &relocation = RigExecPathRelocation());

    /// At \p time: a typed read of every bound input, set on \p inputs as
    /// the stage holds it (RigExecSampleInputAt), then CommitHostInputs with
    /// the time moved. An input whose read fails there (a blocked sample;
    /// UsdTimeCode::Default, a time like any other, on an attribute keyed
    /// alone) holds no value, so the binary reads it as the evaluators read
    /// the stage. No call at all when \p time is the time of the last
    /// Apply, or the inputs' own time right after Bind. False with the
    /// evaluator's reason when it refuses a value; the next Apply samples
    /// again. \p sampled, when given, says
    /// whether this call sampled (false for the no-call case). Under
    /// SetStaticInputSkip, a static input is read only when the Apply
    /// refreshes.
    bool Apply(PXR_NS::UsdTimeCode time, RigExecHostInputs *inputs,
               std::string *error, bool *sampled = nullptr);

    /// The next Apply samples whatever its time, and reads every input.
    void Invalidate()
    {
        _sampled = false;
        _staticStale = true;
    }

    /// Off by default (every Apply reads the live stage). On: the sampler
    /// also retains a UsdAttributeQuery per input, rebuilt at each refresh;
    /// a bound input that is not Animated and whose
    /// attribute cannot vary with time is read only by a sampling Apply that
    /// refreshes (the first after Bind, Invalidate or NoteStageChanged, or
    /// one whose time changes Default-ness), which also re-decides which
    /// inputs are static. Order-free with Bind.
    void SetStaticInputSkip(bool skip)
    {
        _staticStale = _staticStale || skip != _staticSkip;
        _staticSkip = skip;
    }
    /// The stage changed: the next Apply that samples reads every input and
    /// re-decides which are static. Owner thread; sets a flag only.
    void NoteStageChanged()
    {
        _staticStale = true;
    }
    /// Inputs the last sampling Apply read (a cost counter for tests).
    size_t GetLastReadCount() const
    {
        return _lastReads;
    }

    /// Whether Bind resolved host input \p index to a stage attribute.
    bool HasBinding(size_t index) const
    {
        return index < _inputStates.size() && _inputStates[index].bound;
    }
    /// Whether the last Apply successfully sampled host input \p index.
    /// Cleared at every Apply, including a same-time no-op; a failed Apply
    /// reports only the inputs it sampled before the failure.
    bool DidSampleInput(size_t index) const
    {
        return _lastApplySampled && index < _inputStates.size() &&
               _inputStates[index].sampled;
    }

    /// One line per input Bind could not resolve, naming it and why.
    const std::vector<std::string> &GetWarnings() const
    {
        return _warnings;
    }

    const std::vector<std::string> &GetMismatches() const
    {
        return _mismatches;
    }

    /// Bound inputs marked animated.
    size_t GetAnimatedCount() const
    {
        return _animatedCount;
    }

private:
    struct _Bound {
        size_t index = 0;
        PXR_NS::UsdAttribute attribute;
        PXR_NS::UsdPrim prim;
        PXR_NS::UsdPrim anchor;
        bool transform = false;
        bool anchored = false;
        PXR_NS::UsdAttributeQuery query;
        bool hasFallback = false;
        bool animated = true;
        /// Not Animated, and the attribute reads one value at every numeric
        /// time; decided at Bind and at every refresh.
        bool isStatic = false;
    };

    std::vector<_Bound> _animated;
    struct _InputState {
        bool bound = false;
        bool sampled = false;
    };
    std::vector<_InputState> _inputStates;
    size_t _animatedCount = 0;
    std::vector<std::string> _warnings;
    std::vector<std::string> _mismatches;
    PXR_NS::UsdTimeCode _last;
    bool _sampled = false;
    bool _lastApplySampled = false;
    bool _staticSkip = false, _staticStale = true;
    size_t _lastReads = 0;
};

} // namespace rigExec

#endif // RIGEXEC_SAMPLER_INPUT_SAMPLER_H
