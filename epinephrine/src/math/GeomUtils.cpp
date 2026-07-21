#include "epinephrine/math/GeomUtils.h"

#include "epinephrine/core/Defines.h"

namespace eph
{
namespace GeomUtils
{

//----------------------------------------------------------------------------------------------------------------------
// The algorithm forces the point into the positive quadrant (tracking the flips),
// takes the intersection of the ellipse with the line through the origin as the
// initial guess, then refines it with Newton iterations on the half-angle
// parameter t = tan(theta/2).
void closestPointOnEllipse_newton(float& x, float& y, float A, float B)
{
  EPH_ASSERT(A > 0);
  EPH_ASSERT(B > 0);

  const uint32_t maxIterations = 100; // Should always be enough

  float xswitch = floatSelect(x, 1.0f, -1.0f); // if (x < 0) then xswitch = -1, else = 1
  x = floatSelect(x, x, -x);
  float yswitch = floatSelect(y, 1.0f, -1.0f);
  y = floatSelect(y, y, -y);

  // Get some values up front
  float AoverB = A / B;
  float BoverA = B / A;
  float AAoverBB = AoverB * AoverB;
  float BBoverAA = BoverA * BoverA;

  // Clamp to independent limits (rectangle around the ellipse). Improves the
  // first guess and ensures convergence to the minimum rather than a maximum.
  float xClamped = minimum(x, A);
  float yClamped = minimum(y, B);

  float xClampedNormMag = sqrtf(xClamped * xClamped / (A * A) + yClamped * yClamped / (B * B));

  // Initial guess: intersection with the ellipse boundary of a line through the origin.
  float cx = xClamped / xClampedNormMag;
  float cy = yClamped / xClampedNormMag;

  // t = tan(theta/2) using half angle formulae.
  float cosTheta = cx / A; // Always >= 0
  float t2 = (1.0f - cosTheta) / (1.0f + cosTheta);
  float t = sqrtf(floatSelect(t2, t2, 0.0f));

  // Newton iteration loop
  uint32_t iter = 0;
  float deltat;
  do
  {
    ++iter;

    float xsubcx = x - cx;
    float ysubcy = y - cy;
    float dthetaBydt = 1.0f + cx / A;
    float d2thetaBydthetadt = -cy / B;

    // Cost function first and second derivatives
    float fdash = 2.0f * (AoverB * xsubcx * cy - BoverA * ysubcy * cx);
    float fddash = 2.0f * (BBoverAA * cx * cx + AAoverBB * cy * cy + xsubcx * cx + ysubcy * cy);

    // Modify fddash to account for the parameter change theta -> t. We would normally
    // have to modify both derivatives, but one dtheta/dt term cancels out later.
    fddash = fddash * dthetaBydt + fdash * d2thetaBydthetadt;

    deltat = fdash / fddash;
    t -= deltat;
    t = clampValue(t, 0.0f, 1.0f);

    // Update our closest point
    float tSquared = t * t;
    float t2plus1 = 1.0f + tSquared;
    cosTheta = (1.0f - tSquared) / t2plus1;
    float sinTheta = 2.0f * t / t2plus1;
    cx = A * cosTheta;
    cy = B * sinTheta;
  }
  while (fabsf(deltat) > 1e-7f && iter < maxIterations);

  // Copy result out
  x = cx * xswitch;
  y = cy * yswitch;
}

} // namespace GeomUtils
} // namespace eph
