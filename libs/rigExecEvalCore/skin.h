// The skin facts the core's packet checks share: the method code, the
// packet view, and the layout and matrix usability halves.
#ifndef RIGEXEC_EVAL_CORE_SKIN_H
#define RIGEXEC_EVAL_CORE_SKIN_H

#include <cmath>
#include <cstddef>

namespace rigExec {
namespace eval {

/// The skinning arithmetic a packet names, as the integer code both
/// adapters classify to once (the core from its method token, playback
/// from the decoded wire row).
enum SkinMethodCode : int {
    kSkinMethodUnknown = -1,
    kSkinMethodClassicLinear = 0,
    kSkinMethodDualQuaternion = 1
};

/// Where a skin's indices, weights and element size live, as the facts
/// both adapters hold: a compiled topology handle's arrays when the rig
/// fixed the layout, else the packet's own arrays. Borrowed; the view
/// never outlives the packet or program that owns the arrays.
struct SkinPacketView {
    int method = kSkinMethodUnknown;
    bool hasTopology = false;
    bool topologyValidated = false;
    size_t topologyInfluenceCount = 0;
    const int *topologyIndices = nullptr;
    const float *topologyWeights = nullptr;
    size_t topologyIndexCount = 0;
    int topologyElementSize = 0;
    const int *indices = nullptr;
    const float *weights = nullptr;
    size_t indexCount = 0;
    size_t weightCount = 0;
    int elementSize = 0;
};

/// The layout half of the whole-array validation: with a handle, the
/// shape the handle proves against this run's point and influence
/// counts; without one, the element shape, index range and weights in
/// full. The matrix half is SkinTransformsAreUsable; ANDing the two is
/// the unsplit check.
inline bool
SkinLayoutIsUsable(const SkinPacketView &packet, size_t pointCount,
                   size_t transformCount)
{
    if (packet.hasTopology) {
        const size_t elementSize = packet.topologyElementSize < 1
                                       ? 0
                                       : size_t(packet.topologyElementSize);
        return packet.topologyValidated &&
               packet.topologyInfluenceCount == transformCount &&
               packet.topologyIndexCount == pointCount * elementSize;
    }
    if (packet.weightCount != packet.indexCount) {
        return false;
    }
    const size_t elementSize =
        packet.elementSize < 1 ? 0 : size_t(packet.elementSize);
    if (elementSize < 1 || transformCount == 0) {
        return false;
    }
    if (packet.indexCount != pointCount * elementSize) {
        return false;
    }
    for (size_t i = 0; i < packet.indexCount; ++i) {
        if (packet.indices[i] < 0 ||
            size_t(packet.indices[i]) >= transformCount) {
            return false;
        }
        if (!std::isfinite(packet.weights[i]) || packet.weights[i] < 0.0f) {
            return false;
        }
    }
    return true;
}

/// The matrix half: every influence finite and affine.
template <class Math>
bool
SkinTransformsAreUsable(const typename Math::Mat4 *transforms, size_t count)
{
    if (!transforms || count == 0) {
        return false;
    }
    for (size_t t = 0; t < count; ++t) {
        const typename Math::Mat4 &m = transforms[t];
        for (int r = 0; r < 4; ++r) {
            for (int c = 0; c < 4; ++c) {
                if (!std::isfinite(m[r][c])) {
                    return false;
                }
            }
        }
        if (m[0][3] != 0 || m[1][3] != 0 || m[2][3] != 0 || m[3][3] != 1) {
            return false;
        }
    }
    return true;
}

} // namespace eval
} // namespace rigExec

#endif // RIGEXEC_EVAL_CORE_SKIN_H
