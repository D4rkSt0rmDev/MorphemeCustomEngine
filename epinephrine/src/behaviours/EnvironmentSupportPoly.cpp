// Support polygon: inside/outside tests and convex hull construction.

#include "epinephrine/behaviours/EnvironmentSupportPoly.h"

#include <cstdlib>
#include <cmath>

#include "epinephrine/core/DebugDraw.h"
#include "epinephrine/math/GeomUtils.h"
#include "epinephrine/math/MathUtils.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
float Environment::SupportPoly::getDistanceToPoint(
  const Vector3& position,
  const Vector3& normal,
  const float radius,
  Vector3* closestPointInPolygon) const
{
  if (m_fullySupported) // always inside polygon if fully supported
  {
    if (closestPointInPolygon)
      *closestPointInPolygon = position;
    return 0.0f;
  }
  // We assume points are in a clockwise order viewed along normal
  Vector3 centre(0, 0, 0);
  for (uint32_t i = 0; i < m_numCorners; i++)
    centre += m_corners[i] / (float)m_numCorners;

  *closestPointInPolygon = position; // default for if it is inside the polygon
  float maxDistance = 0.0f;
  Vector3 toClosest(0, 0, 0);
  if (m_numCorners > 1)
  {
    for (uint32_t i = 0; i < m_numCorners; i++)
    {
      int j = (i + 1) % m_numCorners;
      Vector3 outwards = vNormalise(vCross(m_corners[j] - m_corners[i], normal));
      float distance = (position - m_corners[i]).dot(outwards);
      if (distance > 0.0f) // is potentially outside the polygon
      {
        Vector3 start = m_corners[i] + normal * (position - m_corners[i]).dot(normal);
        Vector3 end = m_corners[j] + normal * (position - m_corners[j]).dot(normal);
        Vector3 toEnd = end - start;
        float t = clampValue((position - start).dot(toEnd) / (toEnd.magnitudeSquared() + 1e-10f), 0.0f, 1.0f);
        toClosest = start + toEnd * t - position;
        distance = toClosest.normaliseGetLength();
      }
      distance -= radius;
      if (distance > maxDistance || i == 0)
      {
        maxDistance = distance;
        if (distance > 0)
          *closestPointInPolygon = position + toClosest * distance;
      }
    }
  }
  else if (m_numCorners == 1)
  {
    toClosest = m_corners[0] + normal * (position - m_corners[0]).dot(normal) - position;
    maxDistance = toClosest.normaliseGetLength() - radius;
    if (maxDistance > 0)
      *closestPointInPolygon = position + toClosest * maxDistance;
  }
  else
  {
    maxDistance = 999999.0f;
  }
  return maxDistance;
}

//----------------------------------------------------------------------------------------------------------------------
Vector3 Environment::SupportPoly::getCentre() const
{
  if (m_numCorners == 0)
    return Vector3(0, 0, 0);
  Vector3 centre(0, 0, 0);
  for (uint32_t i = 0; i < m_numCorners; i++)
    centre += m_corners[i];
  return centre / (float)m_numCorners;
}

//----------------------------------------------------------------------------------------------------------------------
void Environment::SupportPoly::debugDraw(
  const Vector3& position,
  const Vector3& normal,
  const float radius,
  const Vector3& closestPointInPolygon,
  const Vector3& colour,
  DebugInterface* pDebugDrawInst) const
{
  if (!pDebugDrawInst)
    return;

  // Draw n-sided Polygon
  for (uint32_t i = 0; i < m_numCorners; i++)
  {
    int j = (i + 1) % m_numCorners;
    float c = ((float) i) / m_numCorners;
    pDebugDrawInst->drawLine(m_corners[i], m_corners[j], Vector3(c, c, c));
  }

  Vector3 centre(0, 0, 0);
  for (uint32_t i = 0; i < m_numCorners; i++)
    centre += m_corners[i] / (float)m_numCorners;

  Vector3 oldCorner = m_corners[0] + normal * (centre - m_corners[0]).dot(normal);
  for (uint32_t i = 0; i < m_numCorners; i++)
  {
    int j = (i + 1) % m_numCorners;
    Vector3 newCorner = m_corners[j] + normal * (centre - m_corners[j]).dot(normal);
    Vector3 offset = vNormalise(vCross(newCorner - oldCorner, normal));
    pDebugDrawInst->drawLine(oldCorner + offset * radius, newCorner + offset * radius, colour);
    int k = (i + 2) % m_numCorners;
    Vector3 dir = vNormalise(newCorner - oldCorner);
    Vector3 newNewCorner = m_corners[k] + normal * (centre - m_corners[k]).dot(normal);
    Vector3 newLine = newNewCorner - newCorner;
    float cornerAngle = atan2f(-newLine.dot(offset), newLine.dot(dir));
    if (cornerAngle < 0.0f)
      cornerAngle += 2.0f * PI;
    int numCurveSegments = 8;
    Vector3 oldPos = newCorner + offset * radius;
    for (int l = 0; l < numCurveSegments; l++)
    {
      float angle = cornerAngle * (float)(l + 1) / (float)numCurveSegments;
      Vector3 newPos = newCorner + dir * sinf(angle) * radius + offset * cosf(angle) * radius;
      pDebugDrawInst->drawLine(oldPos, newPos, colour);
      oldPos = newPos;
    }
    oldCorner = newCorner;
  }

  Vector3 testPos = position + normal * (centre - position).dot(normal);
  Vector3 closestPos = closestPointInPolygon + normal * (centre - closestPointInPolygon).dot(normal);
  pDebugDrawInst->drawLine(testPos, closestPos, colour);
  pDebugDrawInst->drawPoint(testPos, radius, colour);
}

//----------------------------------------------------------------------------------------------------------------------
struct GrahamSortVertex
{
  Vector3 v;
  float   a;
};

//----------------------------------------------------------------------------------------------------------------------
static int zoGrahamSortAnglesFn(const void* a, const void* b)
{
  const GrahamSortVertex* aVert = (GrahamSortVertex*)a;
  const GrahamSortVertex* bVert = (GrahamSortVertex*)b;

  // first criteria is sorting by polar angle
  if (aVert->a < bVert->a)
  {
    return -1;
  }
  if (aVert->a > bVert->a)
  {
    return 1;
  }

  // second is distance from the lowest point (shifted to 0)
  // only happens when points have equal angles, possible when
  // building with grid-snapping
  float distSqA = aVert->v.magnitudeSquared();
  float distSqB = bVert->v.magnitudeSquared();

  if (distSqA < distSqB)
  {
    return -1;
  }
  if (distSqA > distSqB)
  {
    return 1;
  }
  return 0;
}

//----------------------------------------------------------------------------------------------------------------------
// returns:
// >0 if p2 is left of the line through p0 and p1 (ignoring y)
//  0 if p2 is on the line
// >0 if p2 is to the right
static float isPointLeftOfLine(const Vector3& p0, const Vector3& p1, const Vector3& p2, const Vector3& normal)
{
  float res = vDot(vCross(normal, p2 - p1), p0 - p1);
  return res;
}

//----------------------------------------------------------------------------------------------------------------------
static float polarAngle(const Vector3& v, const Vector3& up, const Vector3& side)
{
  if (v.magnitudeSquared() == 0.0f)
  {
    return 0.0f;
  }

  Vector3 fwd = vCross(side, up); // assume they are orthonormal
  float res = atan2f(vDot(v, side), vDot(v, fwd));
  return res;
}

//----------------------------------------------------------------------------------------------------------------------
void Environment::SupportPoly::buildConvexHull(const Vector3* points, int32_t nPoints, const Vector3& up, bool fullySupported)
{
  m_numCorners = 0;
  m_fullySupported = fullySupported;
  if (nPoints <= 2)
  {
    m_numCorners = nPoints;
    for (int32_t i = 0; i < nPoints; ++i)
      m_corners[i] = points[i];
    return;
  }

  const int maxNumCorners = sizeof(m_corners) / sizeof(m_corners[0]);
  EPH_ASSERT(nPoints <= maxNumCorners);
  GrahamSortVertex vSort[maxNumCorners];

  Vector3 side(1, 0, 0); // don't worry this is direction independent
  if (up.x > 0.5f)
  {
    side.set(0, 0, 1);
  }
  {
    side = vNormalise(GeomUtils::calculateOrthogonalPlanarVector(up, side));
  }

  // go find a point most to one side - i.e. definitely on the hull
  int32_t sideIndex = 0;
  float lowDist = vDot(points[sideIndex], side);
  for (int32_t i = 1; i < nPoints; i++)
  {
    float dist = vDot(points[i], side);
    if (dist < lowDist)
    {
      sideIndex = i;
      lowDist = vDot(points[sideIndex], side);
    }
  }

  // create an array to sort; copy across the input vertices, calculate their polar angles against the side point while
  // we do so
  vSort[0].v = points[sideIndex];
  for (int32_t i = 0, j = 1; i < nPoints; ++i)
  {
    if (sideIndex != i)
    {
      vSort[j].v = points[i] - vSort[0].v;
      vSort[j].a = polarAngle(vSort[j].v, up, side);
      ++j;
    }
  }

  // sort the vertices based on the angles; we then have an ordered fan of vertices, the base of the fan being the point
  // furthest to the side found
  qsort(&vSort[1], nPoints - 1, sizeof(GrahamSortVertex), zoGrahamSortAnglesFn);

  for (int32_t i = 1; i < nPoints; i++)
  {
    vSort[i].v += vSort[0].v;
  }

  m_corners[0] = vSort[0].v;
  m_corners[1] = vSort[1].v;

  // iterate around the fan of vertices, only accepting the next iteration if it is a "left turn" from one vertex to
  // another.
  int32_t vOutIdx = 2;
  int32_t i = 2;
  while (i < nPoints)
  {
    if (vOutIdx > 1)
    {
      if (isPointLeftOfLine(m_corners[vOutIdx - 2], m_corners[vOutIdx - 1], vSort[i].v, up) > 0.0f)
      {
        m_corners[vOutIdx] = vSort[i++].v;
        ++vOutIdx;
      }
      else
      {
        --vOutIdx;
      }
    }
    else
    {
      m_corners[vOutIdx].set(vSort[i++].v);
      ++vOutIdx;
    }
  }

  m_numCorners = vOutIdx;
}

//----------------------------------------------------------------------------------------------------------------------
float Environment::SupportPoly::getExtentsInDirection(const Vector3& direction) const
{
  if (m_numCorners <= 1)
  {
    return 0.0f;
  }

  float minD = m_corners[0].dot(direction);
  float maxD = minD;
  for (uint32_t iCorner = 1; iCorner < m_numCorners; ++iCorner)
  {
    float d = m_corners[iCorner].dot(direction);
    if (d < minD)
    {
      minD = d;
    }
    if (d > maxD)
    {
      maxD = d;
    }
  }

  return (maxD - minD);
}

} // namespace eph
