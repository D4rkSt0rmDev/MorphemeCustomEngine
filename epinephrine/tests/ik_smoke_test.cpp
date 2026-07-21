// Smoke test for the ported IK solvers (not part of the build).
#include "epinephrine/math/HybridIK.h"
#include "epinephrine/math/IKCommon.h"
#include "epinephrine/math/TwoBoneIK.h"
#include "epinephrine/math/PointIK.h"

#include <cstdio>
#include <cmath>

using namespace eph;

static int failures = 0;

static void check(bool cond, const char* msg)
{
  if (!cond)
  {
    ++failures;
    std::printf("FAIL: %s\n", msg);
  }
  else
  {
    std::printf("ok:   %s\n", msg);
  }
}

// FK out to the end effector of a 3-joint chain in the global frame.
static GeomUtils::PosQuat chainEE(const GeomUtils::PosQuat* joints, uint32_t n)
{
  GeomUtils::PosQuat ee = GeomUtils::identityPosQuat();
  for (uint32_t i = 0; i < n; ++i)
  {
    GeomUtils::premultiplyPosQuat(joints[i], ee);
  }
  return ee;
}

int main()
{
  //------------------------------------------------------------------------------------
  // 1. Hybrid CCD position solve on a 3-joint chain (two 0.5m bones along +X).
  {
    GeomUtils::PosQuat joints[3];
    joints[0] = GeomUtils::identityPosQuat();
    joints[1] = GeomUtils::identityPosQuat();
    joints[2] = GeomUtils::identityPosQuat();
    joints[1].t.set(0.5f, 0.0f, 0.0f);
    joints[2].t.set(0.5f, 0.0f, 0.0f);
    uint32_t jointIndices[3] = { 0, 1, 2 };

    HybridIK::Params params(3);
    // Default: PRIMARY_POSITION constraint, maxIterations 10.

    GeomUtils::PosQuat target = GeomUtils::identityPosQuat();
    target.t.set(0.7f, 0.5f, 0.0f);

    GeomUtils::PosQuat solutionEE;
    HybridIK::solve(&params, joints, jointIndices, 3, target, solutionEE);

    GeomUtils::PosQuat ee = chainEE(joints, 3);
    float err = ee.t.distanceTo(target.t);
    std::printf("hybrid CCD: ee=(%f %f %f) err=%f  solutionEE=(%f %f %f)\n",
      ee.t.x, ee.t.y, ee.t.z, err, solutionEE.t.x, solutionEE.t.y, solutionEE.t.z);
    check(err < 1e-2f, "hybrid CCD reaches target");
    check(fabsf(ee.t.x - solutionEE.t.x) < 1e-2f && fabsf(ee.t.y - solutionEE.t.y) < 1e-2f,
      "solutionEE matches FK end effector");
  }

  //------------------------------------------------------------------------------------
  // 2. Hybrid two-bone solve: root does a two-bone solve with the middle hinge joint.
  {
    GeomUtils::PosQuat joints[3];
    joints[0] = GeomUtils::identityPosQuat();
    joints[1] = GeomUtils::identityPosQuat();
    joints[2] = GeomUtils::identityPosQuat();
    joints[1].t.set(0.5f, 0.0f, 0.0f);
    joints[2].t.set(0.5f, 0.0f, 0.0f);
    uint32_t jointIndices[3] = { 0, 1, 2 };

    HybridIK::Params params(3);
    params.perJointParams[0].doTwoBoneSolve = true;
    params.perJointParams[1].isHinge = true;
    params.perJointParams[1].hingeAxis.set(0.0f, 0.0f, 1.0f);

    GeomUtils::PosQuat target = GeomUtils::identityPosQuat();
    target.t.set(0.6f, 0.6f, 0.0f);

    GeomUtils::PosQuat solutionEE;
    HybridIK::solve(&params, joints, jointIndices, 3, target, solutionEE);

    GeomUtils::PosQuat ee = chainEE(joints, 3);
    float err = ee.t.distanceTo(target.t);
    std::printf("hybrid two-bone: ee=(%f %f %f) err=%f\n", ee.t.x, ee.t.y, ee.t.z, err);
    check(err < 1e-2f, "hybrid two-bone reaches target");
    // The hinge rotation must be around the z axis only.
    check(fabsf(joints[1].q.x) < 1e-4f && fabsf(joints[1].q.y) < 1e-4f,
      "hinge joint rotates about its hinge axis only");
  }

  //------------------------------------------------------------------------------------
  // 3. Hard joint limits: clamp the middle hinge to +/-45 degrees, target needs 90.
  {
    GeomUtils::PosQuat joints[3];
    joints[0] = GeomUtils::identityPosQuat();
    joints[1] = GeomUtils::identityPosQuat();
    joints[2] = GeomUtils::identityPosQuat();
    joints[1].t.set(0.5f, 0.0f, 0.0f);
    joints[2].t.set(0.5f, 0.0f, 0.0f);
    uint32_t jointIndices[3] = { 0, 1, 2 };

    HybridIK::Params params(3);
    HybridIK::PerJointParams& jp = params.perJointParams[1];
    jp.isLimited = true;
    jp.applyHardLimits = true;
    // Twist limit +/-45 deg in tan-quarter-angle space; zero swing limits (hinge).
    float lim = tanf((45.0f * eph::PI / 180.0f) / 4.0f);
    jp.limits.lower.set(-lim, 0.0f, 0.0f);
    jp.limits.upper.set(lim, 0.0f, 0.0f);

    GeomUtils::PosQuat target = GeomUtils::identityPosQuat();
    target.t.set(0.0f, 0.9f, 0.0f); // Would need a ~90 degree bend at joint 1

    GeomUtils::PosQuat solutionEE;
    HybridIK::solve(&params, joints, jointIndices, 3, target, solutionEE);

    check(eph::isViolated(jp, joints[1].q) == 0, "joint 1 stays within hard limits");
  }

  //------------------------------------------------------------------------------------
  // 4. Standalone two-bone solver.
  {
    GeomUtils::PosQuat joints[3];
    joints[0] = GeomUtils::identityPosQuat();
    joints[1] = GeomUtils::identityPosQuat();
    joints[2] = GeomUtils::identityPosQuat();
    joints[1].t.set(0.5f, 0.0f, 0.0f);
    joints[2].t.set(0.5f, 0.0f, 0.0f);

    TwoBoneIK::Params params;
    params.hingeAxis.set(0.0f, 0.0f, 1.0f);
    params.preventBendingBackwards = true;
    params.zeroHingeTanHalfAngle = 0.0f;

    GeomUtils::PosQuat target = GeomUtils::identityPosQuat();
    target.t.set(0.6f, 0.6f, 0.0f);

    TwoBoneIK::solve(&params, joints, target);

    GeomUtils::PosQuat ee = chainEE(joints, 3);
    float err = ee.t.distanceTo(target.t);
    std::printf("two-bone: ee=(%f %f %f) err=%f\n", ee.t.x, ee.t.y, ee.t.z, err);
    check(err < 1e-3f, "standalone two-bone reaches target");
    // preventBendingBackwards with zero angle: hinge must not bend past straight.
    check(joints[1].q.z >= -1e-4f, "two-bone hinge does not bend backwards");
  }

  //------------------------------------------------------------------------------------
  // 5. Point IK: 2-joint chain pointing the +X axis at a target.
  {
    GeomUtils::PosQuat joints[3];
    joints[0] = GeomUtils::identityPosQuat();
    joints[1] = GeomUtils::identityPosQuat();
    joints[2] = GeomUtils::identityPosQuat();
    joints[1].t.set(0.0f, 0.5f, 0.0f);
    joints[2].t.set(0.0f, 0.5f, 0.0f);
    uint32_t jointIndices[3] = { 0, 1, 2 };

    PointIK::Params params(3);
    params.pointingVector.set(1.0f, 0.0f, 0.0f);
    params.setLinearBiasCurve(3, 0.0f);

    GeomUtils::PosQuat target = GeomUtils::identityPosQuat();
    target.t.set(0.7f, 0.7f, 0.0f);

    PointIK::solve(&params, joints, jointIndices, 3, target);

    GeomUtils::PosQuat ee = chainEE(joints, 3);
    Vector3 toTarget = target.t - ee.t;
    toTarget.normalise();
    Vector3 pointer = ee.q.rotateVector(params.pointingVector);
    float aimErr = 1.0f - pointer.dot(toTarget);
    std::printf("point IK: aim error=%f\n", aimErr);
    check(aimErr < 1e-2f, "point IK aims pointing vector at target");
  }

  std::printf(failures == 0 ? "\nALL TESTS PASSED\n" : "\n%d TEST(S) FAILED\n", failures);
  return failures;
}
