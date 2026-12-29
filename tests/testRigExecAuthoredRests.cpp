// The authored rests of many prims together: the same bits as one at a time,
// with what several share read once.
#include "rigExecScene/authoredRestSpace.h"

#include "pxr/base/gf/vec3d.h"
#include "pxr/usd/usd/attribute.h"
#include "pxr/usd/usd/primRange.h"
#include "pxr/usd/usd/stage.h"

#include <cstdio>
#include <string>
#include <vector>

PXR_NAMESPACE_USING_DIRECTIVE
using namespace rigExec;

namespace {

int failures = 0;

void
Check(bool ok, const char *what)
{
    if (!ok) {
        std::printf("FAIL: %s\n", what);
        ++failures;
    }
}

const char *const kRig = R"(#usda 1.0
def RigExecRoot "Rig"
{
    def RigExecControl "Hip"
    {
        double rest:tx = 1
        double rest:rz = 90
        def Scope "Between"
        {
            def RigExecJoint "Knee"
            {
                double rest:tx = 2
                double rest:rx = 17.3
                matrix4d rest:space = ( (1, 0, 0, 0), (0, 1, 0, 0), (0, 0, 1, 0), (0, 0, 5, 1) )
                def RigExecJoint "Foot"
                {
                    double rest:ty = 3.7
                    double rest:ry = -31
                }
                def RigExecJoint "Heel"
                {
                    double rest:tz = 0.1
                }
            }
        }
        def RigExecJoint "Flat"
        {
            matrix4d rest:space = ( (0, 0, 0, 0), (0, 0, 0, 0), (0, 0, 0, 0), (7, 0, 0, 1) )
            def RigExecJoint "Below"
            {
                double rest:tx = 4
            }
        }
    }
}
)";

// Asked in this order and the other way around: an ancestor may be known from
// a prim under it or from being asked about itself.
void
Same(const std::vector<UsdPrim> &prims, UsdTimeCode time, const char *what)
{
    const std::vector<UsdPrim> back(prims.rbegin(), prims.rend());
    for (const std::vector<UsdPrim> &asked : {prims, back}) {
        std::vector<bool> rigid;
        const std::vector<GfMatrix4d> rests =
            RigExecAuthoredGuideRestSpaces(asked, time, &rigid);
        bool same =
            rests.size() == asked.size() && rigid.size() == asked.size();
        for (size_t i = 0; same && i < asked.size(); ++i) {
            bool alone = false;
            same = rests[i] ==
                       RigExecAuthoredGuideRestSpace(asked[i], time, &alone) &&
                   rigid[i] == alone;
        }
        Check(same, what);
    }
}

std::vector<UsdPrim>
Placed(const UsdStageRefPtr &stage)
{
    std::vector<UsdPrim> prims;
    for (const UsdPrim &prim : stage->Traverse()) {
        const std::string type = prim.GetTypeName().GetString();
        if (type == "RigExecJoint" || type == "RigExecControl") {
            prims.push_back(prim);
        }
    }
    return prims;
}

void
TestHierarchy()
{
    const UsdStageRefPtr stage = UsdStage::CreateInMemory();
    Check(stage->GetRootLayer()->ImportFromString(kRig), "the rig is read");
    const std::vector<UsdPrim> prims = Placed(stage);
    Check(prims.size() == 6, "six are placed");
    Same(prims, UsdTimeCode::Default(), "together as one at a time");

    const auto prim = [&](const char *path) {
        return stage->GetPrimAtPath(SdfPath(path));
    };
    std::vector<bool> rigid;
    const std::vector<GfMatrix4d> rests = RigExecAuthoredGuideRestSpaces(
        {prim("/Rig/Hip/Between/Knee"), UsdPrim(), prim("/Rig/Hip/Flat"),
         prim("/Rig/Hip/Flat/Below")},
        UsdTimeCode::Default(), &rigid);
    // Hip turns x onto y, and lies one along x.
    Check(rigid[0] &&
              GfIsClose(rests[0].ExtractTranslation(), GfVec3d(1, 2, 5), 1e-12),
          "a joint is carried by the control above it");
    Check(!rigid[1] && rests[1] == GfMatrix4d(1.0), "no prim has no rest");
    Check(!rigid[2], "a rest without axes is not rigid");
    Check(rigid[3] &&
              GfIsClose(rests[3].ExtractTranslation(), GfVec3d(4, 0, 0), 1e-12),
          "and what is under it stands by its own");

    // Nothing is kept from one call to the next.
    prim("/Rig/Hip").GetAttribute(TfToken("rest:tx")).Set(11.0);
    const std::vector<GfMatrix4d> moved = RigExecAuthoredGuideRestSpaces(
        {prim("/Rig/Hip/Between/Knee")}, UsdTimeCode::Default(), &rigid);
    Check(GfIsClose(moved[0].ExtractTranslation(), GfVec3d(11, 2, 5), 1e-12),
          "an edit above is seen");
    Check(RigExecAuthoredGuideRestSpaces({}, UsdTimeCode::Default(), &rigid)
                  .empty() &&
              rigid.empty(),
          "none have none");
}

} // namespace

int
main(int argc, char **argv)
{
    TestHierarchy();
    for (int i = 1; i < argc; ++i) {
        const UsdStageRefPtr stage = UsdStage::Open(argv[i]);
        const std::vector<UsdPrim> prims =
            stage ? Placed(stage) : std::vector<UsdPrim>();
        Check(prims.size() > 100, "a character has its joints");
        Same(prims, UsdTimeCode::Default(), "a character's together as alone");
    }
    if (!failures) {
        std::printf("testRigExecAuthoredRests: OK\n");
    }
    return failures ? 1 : 0;
}
