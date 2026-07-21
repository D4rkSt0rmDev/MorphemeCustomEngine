// math_smoke.cpp
//
// Smoke test for the epinephrine math headers (Vector3, Quat, Matrix34,
// MathUtils). Exercises the main operations with runtime checks; exits with
// a non-zero code if any check fails.
//
// Build (from the project root):
//   g++ -std=c++14 -I epinephrine/include epinephrine/tests/math_smoke.cpp -o math_smoke

#include "epinephrine/math/MathUtils.h"
#include "epinephrine/math/Vector3.h"
#include "epinephrine/math/Quat.h"
#include "epinephrine/math/Matrix34.h"

#include <cmath>
#include <cstdio>

using namespace eph;

static int g_failures = 0;

#define CHECK(cond)                                                        \
  do {                                                                     \
    if (!(cond)) {                                                         \
      std::printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);          \
      ++g_failures;                                                        \
    }                                                                      \
  } while (0)

static bool near(float a, float b, float eps)
{
  return std::fabs(a - b) <= eps;
}

static bool nearVec(const Vector3& a, const Vector3& b, float eps)
{
  return a.compare(b, eps);
}

//----------------------------------------------------------------------------------------------------------------------
static void testMathUtils()
{
  CHECK(near(degreesToRadians(180.0f), PI, 1e-6f));
  CHECK(near(radiansToDegrees(PI), 180.0f, 1e-4f));
  CHECK(sqr(4.0f) == 16.0f);
  CHECK(cube(2.0f) == 8.0f);
  CHECK(maximum(3.0f, 7.0f) == 7.0f);
  CHECK(minimum(3.0f, 7.0f) == 3.0f);
  CHECK(clampValue(5.0f, 0.0f, 3.0f) == 3.0f);
  CHECK(clampValue(-5.0f, 0.0f, 3.0f) == 0.0f);
  CHECK(clampValue(2.0f, 0.0f, 3.0f) == 2.0f);
  CHECK(valueInRange(2.0f, 0.0f, 3.0f));
  CHECK(!valueInRange(4.0f, 0.0f, 3.0f));

  float w = -10.0f;
  wrapValue(w, 0.0f, 360.0f);
  CHECK(near(w, 350.0f, 1e-5f));
  w = 725.0f;
  wrapValue(w, 0.0f, 360.0f);
  CHECK(near(w, 5.0f, 1e-4f));

  CHECK(signum(-2.0f) == -1.0f);
  CHECK(signum(0.0f) == 0.0f);
  CHECK(signum(9.0f) == 1.0f);

  // Fast trig approximations stay within their documented error bounds.
  for (float a = -PI; a <= PI; a += 0.05f)
  {
    CHECK(near(fastSin(a), sinf(a), 1e-4f));
  }
  for (float v = -0.95f; v <= 0.95f; v += 0.05f)
  {
    CHECK(near(fastArccos(v), acosf(v), 2e-3f));
    CHECK(near(fastArcsin(v), asinf(v), 2e-3f));
  }
  float s, c;
  fastSinCos(1.234f, s, c);
  CHECK(near(s, sinf(1.234f), 3e-4f));
  CHECK(near(c, cosf(1.234f), 3e-4f));
  CHECK(near(fastAtan2(1.0f, 2.0f), atan2f(1.0f, 2.0f), 3e-4f));
  CHECK(near(fastAtan2(-1.0f, -2.0f), atan2f(-1.0f, -2.0f), 3e-4f));
}

//----------------------------------------------------------------------------------------------------------------------
static void testVector3()
{
  const Vector3 a(1.0f, 2.0f, 3.0f);
  const Vector3 b(4.0f, 5.0f, 6.0f);

  CHECK(a + b == Vector3(5.0f, 7.0f, 9.0f));
  CHECK(b - a == Vector3(3.0f, 3.0f, 3.0f));
  CHECK(-a == Vector3(-1.0f, -2.0f, -3.0f));
  CHECK(a * 2.0f == Vector3(2.0f, 4.0f, 6.0f));
  CHECK(2.0f * a == Vector3(2.0f, 4.0f, 6.0f));
  CHECK(a * b == Vector3(4.0f, 10.0f, 18.0f)); // componentwise
  CHECK(b / 2.0f == Vector3(2.0f, 2.5f, 3.0f));

  CHECK(near(a.dot(b), 32.0f, 1e-6f));
  CHECK(near(vDot(a, b), 32.0f, 1e-6f));

  const Vector3 x = Vector3XAxis();
  const Vector3 y = Vector3YAxis();
  const Vector3 z = Vector3ZAxis();
  CHECK(vCross(x, y) == z);
  CHECK(vCross(y, z) == x);
  CHECK(vCross(z, x) == y);

  CHECK(near(Vector3(3.0f, 4.0f, 0.0f).magnitude(), 5.0f, 1e-6f));
  CHECK(near(Vector3(3.0f, 4.0f, 0.0f).magnitudeSquared(), 25.0f, 1e-6f));
  CHECK(near(a.distanceTo(b), sqrtf(27.0f), 1e-5f));
  CHECK(near(a.distanceSquaredTo(b), 27.0f, 1e-5f));
  CHECK(near(vDistanceBetween(a, b), sqrtf(27.0f), 1e-5f));

  // normalise: regular and the zero-length safe path.
  Vector3 n(0.0f, 3.0f, 0.0f);
  n.normalise();
  CHECK(nearVec(n, y, 1e-6f));
  CHECK(n.isNormal());
  Vector3 zero(Vector3::InitZero);
  zero.normalise(); // must not divide by zero; falls back to +X
  CHECK(nearVec(zero, x, 1e-6f));
  CHECK(zero.isValid());

  Vector3 zero2(Vector3::InitZero);
  zero2.normaliseOrDef(y);
  CHECK(nearVec(zero2, y, 1e-6f));

  Vector3 zero3(Vector3::InitZero);
  zero3.normalise(Vector3::InitTypeOneZ);
  CHECK(nearVec(zero3, z, 1e-6f));

  CHECK(nearVec(vNormalise(Vector3(0.0f, 5.0f, 0.0f)), y, 1e-6f));

  Vector3 dep;
  CHECK(near(dep.normaliseDep(Vector3(2.0f, 0.0f, 0.0f)), 2.0f, 1e-6f));
  CHECK(nearVec(dep, x, 1e-6f));

  // makeOrthogonal produces a unit vector orthogonal to the input.
  Vector3 ortho;
  ortho.makeOrthogonal(Vector3(0.3f, -0.5f, 0.8f));
  CHECK(ortho.isNormal(1e-5f));
  CHECK(near(ortho.dot(Vector3(0.3f, -0.5f, 0.8f).getNormalised()), 0.0f, 1e-5f));

  // getComponentOrthogonalToDir.
  const Vector3 v(1.0f, 1.0f, 0.0f);
  CHECK(nearVec(v.getComponentOrthogonalToDir(x), y, 1e-6f));

  // clampMagnitude.
  Vector3 cm(10.0f, 0.0f, 0.0f);
  CHECK(cm.clampMagnitude(4.0f));
  CHECK(nearVec(cm, Vector3(4.0f, 0.0f, 0.0f), 1e-5f));
  Vector3 cm2(1.0f, 0.0f, 0.0f);
  CHECK(!cm2.clampMagnitude(4.0f));

  // lerp / vLerp / vMin / vMax.
  CHECK(nearVec(vLerp(a, b, 0.5f), Vector3(2.5f, 3.5f, 4.5f), 1e-6f));
  CHECK(vMin(a, b) == a);
  CHECK(vMax(a, b) == b);

  // slerp between orthogonal unit vectors sweeps the expected arc.
  Vector3 vs;
  vs.slerp(x, y, 0.5f);
  CHECK(nearVec(vs, Vector3(cosf(PI_OVER_FOUR), sinf(PI_OVER_FOUR), 0.0f), 1e-4f));
  vs.slerp(x, y, 0.0f);
  CHECK(nearVec(vs, x, 1e-5f));

  // Bounds of an array.
  const Vector3 pts[3] = { Vector3(1.0f, -2.0f, 3.0f), Vector3(-4.0f, 5.0f, 0.0f), Vector3(2.0f, 2.0f, -6.0f) };
  Vector3 minV, maxV;
  vBounds(3, pts, minV, maxV);
  CHECK(minV == Vector3(-4.0f, -2.0f, -6.0f));
  CHECK(maxV == Vector3(2.0f, 5.0f, 3.0f));

  // Layout expectations the other math types rely on.
  size_t v3size = sizeof(Vector3);
  size_t v3align = alignof(Vector3);
  CHECK(v3size == 16);
  CHECK(v3align == 16);
}

//----------------------------------------------------------------------------------------------------------------------
static void testQuat()
{
  const Vector3 x = Vector3XAxis();
  const Vector3 y = Vector3YAxis();
  const Vector3 z = Vector3ZAxis();

  // fromAxisAngle: +90 deg about Z maps X to Y (right-handed).
  Quat qz;
  qz.fromAxisAngle(z, PI_OVER_TWO);
  CHECK(qz.isNormal(1e-6f));
  CHECK(nearVec(qz.rotateVector(x), y, 1e-5f));

  // -90 deg about Z maps X to -Y, via the two-arg rotateVector overload too.
  Quat qzm;
  qzm.fromAxisAngle(z, -PI_OVER_TWO);
  Vector3 out;
  qzm.rotateVector(x, out);
  CHECK(nearVec(out, -y, 1e-5f));

  // identity leaves vectors alone.
  const Quat qi = QuatIdentity();
  CHECK(nearVec(qi.rotateVector(Vector3(1.0f, 2.0f, 3.0f)), Vector3(1.0f, 2.0f, 3.0f), 1e-6f));

  // Multiplication order: (q1 * q2) rotates by q2 first, then q1.
  Quat q1, q2;
  q1.fromAxisAngle(y, 0.7f);
  q2.fromAxisAngle(x, -0.4f);
  const Vector3 v(0.3f, -0.6f, 0.8f);
  const Vector3 viaCompose = (q1 * q2).rotateVector(v);
  const Vector3 viaSteps = q1.rotateVector(q2.rotateVector(v));
  CHECK(nearVec(viaCompose, viaSteps, 1e-5f));

  // conjugate / operator~ / inverseRotateVector undo the rotation.
  Quat qc = q1;
  qc.conjugate();
  CHECK(nearVec(qc.rotateVector(q1.rotateVector(v)), v, 1e-5f));
  CHECK(nearVec((~q1).rotateVector(q1.rotateVector(v)), v, 1e-5f));
  CHECK(nearVec(q1.inverseRotateVector(q1.rotateVector(v)), v, 1e-5f));

  // multiply(a, b) matches operator*.
  Quat qm;
  qm.multiply(q1, q2);
  CHECK(qm.compare(q1 * q2, 1e-6f));

  // forRotation rotates v1 onto v2 (inputs need not be normalised).
  Quat fr;
  fr.forRotation(x, y);
  CHECK(nearVec(fr.rotateVector(x), y, 1e-5f));
  fr.forRotation(Vector3(2.0f, 0.0f, 0.0f), Vector3(0.0f, 3.0f, 0.0f));
  CHECK(nearVec(fr.rotateVector(Vector3(2.0f, 0.0f, 0.0f)).getNormalised(), y, 1e-5f));
  // Antiparallel inputs take the singularity-free path.
  fr.forRotation(x, -x);
  CHECK(nearVec(fr.rotateVector(x), -x, 1e-4f));
  // Arbitrary pair.
  const Vector3 a3 = Vector3(0.3f, 0.8f, -0.5f).getNormalised();
  const Vector3 b3 = Vector3(-0.6f, 0.2f, 0.7f).getNormalised();
  fr.forRotation(a3, b3);
  CHECK(nearVec(fr.rotateVector(a3), b3, 1e-4f));

  // toAxisAngle round-trip.
  Quat qaa;
  qaa.fromAxisAngle(z.getNormalised(), 1.0f);
  Vector3 axis;
  float angle;
  qaa.toAxisAngle(axis, angle);
  CHECK(near(angle, 1.0f, 1e-5f));
  CHECK(nearVec(axis, z, 1e-5f));

  // angle / angleTo.
  CHECK(near(qaa.angle(), 1.0f, 2e-3f));
  CHECK(near(qi.angleTo(qaa), 1.0f, 2e-3f));

  // fromRotationVector / toRotationVector round-trip.
  Quat qrv;
  qrv.fromRotationVector(Vector3(0.2f, -0.3f, 0.4f));
  const Vector3 rv = qrv.toRotationVector();
  CHECK(nearVec(rv, Vector3(0.2f, -0.3f, 0.4f), 1e-5f));
  Quat qrv2;
  qrv2.fromRotationVector(rv);
  CHECK(nearVec(qrv2.rotateVector(v), qrv.rotateVector(v), 1e-5f));

  // Tan-quarter-angle rotation vector round-trip.
  const Vector3 tq = qrv.toRotationVector(true);
  Quat qtq;
  qtq.fromRotationVector(tq, true);
  CHECK(nearVec(qtq.rotateVector(v), qrv.rotateVector(v), 1e-4f));

  // Euler round-trip (order X, Y, Z).
  const Vector3 eulers(0.3f, -0.5f, 0.8f);
  Quat qe;
  qe.fromEulerXYZ(eulers);
  CHECK(nearVec(qe.toEulerXYZ(), eulers, 1e-4f));

  // exp / log round-trip.
  Quat qexp;
  qexp.exp(qrv.log());
  CHECK(nearVec(qexp.rotateVector(v), qrv.rotateVector(v), 1e-5f));

  // slerp: endpoints and midpoint between identity and a 90 deg Z rotation.
  Quat qs;
  qs.slerp(qi, qz, 0.0f);
  CHECK(nearVec(qs.rotateVector(x), x, 1e-4f));
  qs.slerp(qi, qz, 1.0f);
  CHECK(nearVec(qs.rotateVector(x), y, 1e-4f));
  qs.slerp(qi, qz, 0.5f);
  CHECK(nearVec(qs.rotateVector(x), Vector3(cosf(PI_OVER_FOUR), sinf(PI_OVER_FOUR), 0.0f), 2e-3f));
  // Member-target overload and the precomputed-dot overload agree.
  Quat qs2 = qi;
  qs2.slerp(qz, 0.5f);
  CHECK(nearVec(qs2.rotateVector(x), qs.rotateVector(x), 1e-4f));
  qs2.slerp(qi, qz, 0.5f, qi.dot(qz));
  CHECK(nearVec(qs2.rotateVector(x), qs.rotateVector(x), 1e-4f));

  // fastSlerp / quickSlerp / lerp stay on the unit sphere and near the arc.
  Quat qf;
  qf.fastSlerp(qi, qz, 0.5f, qi.dot(qz));
  CHECK(qf.isNormal(1e-4f));
  CHECK(nearVec(qf.rotateVector(x), Vector3(cosf(PI_OVER_FOUR), sinf(PI_OVER_FOUR), 0.0f), 5e-3f));
  qf.quickSlerp(qi, qz, 0.5f);
  CHECK(nearVec(qf.rotateVector(x), Vector3(cosf(PI_OVER_FOUR), sinf(PI_OVER_FOUR), 0.0f), 5e-3f));
  qf.lerp(qi, qz, 0.5f, qi.dot(qz));
  CHECK(qf.isNormal(1e-4f));

  // getXAxis / getYAxis / getZAxis are the rotated basis vectors.
  Quat qb;
  qb.fromEulerXYZ(Vector3(0.4f, 0.9f, -1.2f));
  CHECK(nearVec(qb.getXAxis(), qb.rotateVector(x), 1e-5f));
  CHECK(nearVec(qb.getYAxis(), qb.rotateVector(y), 1e-5f));
  CHECK(nearVec(qb.getZAxis(), qb.rotateVector(z), 1e-5f));

  size_t qsize = sizeof(Quat);
  CHECK(qsize == 16);
}

//----------------------------------------------------------------------------------------------------------------------
static void testMatrix34()
{
  const Vector3 x = Vector3XAxis();
  const Vector3 y = Vector3YAxis();
  const Vector3 z = Vector3ZAxis();

  // Identity factory.
  const Matrix34 mi = Matrix34Identity();
  CHECK(mi.isIdentity(0.0f));
  CHECK(mi.isValidTM(1e-5f));

  // Quaternion-built matrix rotates vectors exactly like the quaternion.
  Quat q;
  q.fromEulerXYZ(Vector3(0.3f, -0.5f, 0.8f));
  Matrix34 mq;
  mq.fromQuat(q);
  const Vector3 v(0.3f, -0.6f, 0.8f);
  CHECK(nearVec(mq.getRotatedVector(v), q.rotateVector(v), 1e-5f));
  CHECK(mq.isValidTM3x3(1e-4f));
  CHECK(near(mq.determinant(), 1.0f, 1e-4f));

  // toQuat round-trip.
  const Quat q2 = mq.toQuat();
  CHECK(q2.isNormal(1e-4f));
  CHECK(nearVec(q2.rotateVector(v), q.rotateVector(v), 1e-4f));

  // The matrix rows are the rotated basis vectors.
  CHECK(nearVec(mq.xAxis(), q.getXAxis(), 1e-5f));
  CHECK(nearVec(mq.yAxis(), q.getYAxis(), 1e-5f));
  CHECK(nearVec(mq.zAxis(), q.getZAxis(), 1e-5f));

  // Axis rotation setters. NOTE: the X and Z variants use the opposite sign
  // convention to fromQuat()/fromEulerXYZ() (a quirk kept for compatibility
  // with the reference implementation): +90 deg about Z maps X to -Y, and
  // +90 deg about X maps Y to -Z, while +90 deg about Y maps Z to +X.
  Matrix34 mz;
  mz.set3x3ToZRotation(PI_OVER_TWO);
  CHECK(nearVec(mz.getRotatedVector(x), -y, 1e-6f));
  Matrix34 mx;
  mx.set3x3ToXRotation(PI_OVER_TWO);
  CHECK(nearVec(mx.getRotatedVector(y), -z, 1e-6f));
  Matrix34 my;
  my.set3x3ToYRotation(PI_OVER_TWO);
  CHECK(nearVec(my.getRotatedVector(z), x, 1e-6f));

  // Full transform: rotation then translation.
  Matrix34 m;
  m.fromQuat(q);
  const Vector3 t(3.0f, -2.0f, 5.0f);
  m.setTranslation(t);
  const Vector3 p(1.0f, 2.0f, 3.0f);
  CHECK(nearVec(m.getTransformedVector(p), q.rotateVector(p) + t, 1e-5f));
  CHECK(nearVec(m.translation(), t, 1e-6f));

  // Vector3 member transform/rotate agree with the matrix methods.
  {
    Vector3 a = p;
    a.transform(m);
    CHECK(nearVec(a, m.getTransformedVector(p), 1e-5f));
    Vector3 b = p;
    b.rotate(m);
    CHECK(nearVec(b, m.getRotatedVector(p), 1e-5f));
  }

  // Matrix multiply order for row vectors: (m1 * m2) applies m1 first.
  Matrix34 m1, m2;
  m1.set3x3ToZRotation(0.6f);
  m1.setTranslation(Vector3(1.0f, 2.0f, 3.0f));
  m2.set3x3ToXRotation(-0.9f);
  m2.setTranslation(Vector3(-4.0f, 0.5f, 2.0f));
  const Matrix34 m12 = m1 * m2;
  CHECK(nearVec(
    m12.getTransformedVector(p),
    m2.getTransformedVector(m1.getTransformedVector(p)),
    1e-4f));

  // Rigid inverse returns the original point, and m * inv(m) == identity.
  Matrix34 mInv;
  mInv.invertFast(m);
  CHECK(nearVec(mInv.getTransformedVector(m.getTransformedVector(p)), p, 1e-4f));
  const Matrix34 shouldBeI = m * mInv;
  CHECK(shouldBeI.compare(mi, 1e-4f));
  // inverseTransformVector matches invertFast for a rigid transform.
  CHECK(nearVec(vInverseTransform(m.getTransformedVector(p), m), p, 1e-4f));
  {
    Vector3 a = m.getTransformedVector(p);
    a.inverseTransform(m);
    CHECK(nearVec(a, p, 1e-4f));
    Vector3 b = m.getRotatedVector(p);
    b.inverseRotate(m);
    CHECK(nearVec(b, p, 1e-4f));
  }

  // General inverse agrees with the rigid inverse on a rigid transform.
  Matrix34 mInv2;
  CHECK(mInv2.invert(m));
  CHECK(mInv2.compare(mInv, 1e-4f));

  // General inverse handles scaling.
  Matrix34 ms = mi;
  ms.scale3x3(2.0f);
  ms.setTranslation(t);
  Matrix34 msInv;
  CHECK(msInv.invert(ms));
  CHECK(nearVec(msInv.getTransformedVector(ms.getTransformedVector(p)), p, 1e-4f));

  // Singular matrix reports failure and leaves the matrix untouched.
  Matrix34 singular = Matrix34Zero();
  CHECK(!singular.invert());

  // Euler round-trip through the matrix form.
  const Vector3 eulers(0.3f, -0.5f, 0.8f);
  Matrix34 me = Matrix34Identity();
  me.fromEulerXYZ(eulers);
  CHECK(nearVec(me.toEulerXYZ(), eulers, 1e-4f));
  CHECK(me.isValidTM3x3(1e-4f));

  // Rotation vector conversion round-trip.
  Matrix34 mrv = Matrix34Identity();
  mrv.fromRotationVector(Vector3(0.2f, -0.3f, 0.4f));
  CHECK(nearVec(mrv.toRotationVector(), Vector3(0.2f, -0.3f, 0.4f), 1e-4f));

  // interpolate between two rigid transforms: midpoint rotation and
  // translation.
  Matrix34 ma = Matrix34Identity();
  Matrix34 mb;
  mb.fromQuat(q);
  mb.setTranslation(t);
  Matrix34 mi2;
  mi2.interpolate(ma, mb, 0.5f);
  Quat qHalf;
  qHalf.slerp(QuatIdentity(), q, 0.5f);
  CHECK(nearVec(mi2.getRotatedVector(v), qHalf.rotateVector(v), 5e-3f));
  CHECK(nearVec(mi2.translation(), t * 0.5f, 1e-5f));

  // interpolate6dof with full weights matches the target.
  Matrix34 m6;
  m6.interpolate6dof(ma, mb, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f, 1.0f);
  CHECK(nearVec(m6.translation(), mb.translation(), 1e-5f));
  CHECK(nearVec(m6.getRotatedVector(v), mb.getRotatedVector(v), 5e-3f));

  // orthonormalise repairs a slightly sheared matrix.
  Matrix34 mo;
  mo.fromQuat(q);
  mo.r[0] *= 1.01f;
  mo.r[1] *= 0.99f;
  mo.orthonormalise();
  CHECK(mo.isValidTM3x3(1e-4f));

  // Free transform helpers agree with the member functions.
  CHECK(nearVec(vTransform(p, m), m.getTransformedVector(p), 1e-6f));
  CHECK(nearVec(vRotate(p, m), m.getRotatedVector(p), 1e-6f));
  CHECK(nearVec(vInverseRotate(m.getRotatedVector(p), m), p, 1e-4f));

  // getColumn / setColumn.
  Matrix34 mc = Matrix34Identity();
  CHECK(mc.getColumn(0) == x);
  mc.setColumn(y, 0);
  CHECK(mc.getColumn(0) == y);

  size_t msize = sizeof(Matrix34);
  CHECK(msize == 64);
}

//----------------------------------------------------------------------------------------------------------------------
int main()
{
  testMathUtils();
  testVector3();
  testQuat();
  testMatrix34();

  if (g_failures == 0)
  {
    std::printf("math_smoke: all checks passed\n");
    return 0;
  }

  std::printf("math_smoke: %d check(s) failed\n", g_failures);
  return 1;
}
