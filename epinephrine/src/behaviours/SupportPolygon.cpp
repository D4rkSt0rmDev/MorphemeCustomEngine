// SupportPolygon module implementation (ported from SupportPolygonImpl.cpp).

#include "epinephrine/behaviours/SupportPolygon.h"

#include "epinephrine/behaviours/BodyFrame.h"
#include "epinephrine/behaviours/MyNetwork.h"
#include "epinephrine/core/DebugDraw.h"

#define SCALING_SOURCE m_owner->m_owner->data.dimensionalScaling
#include "epinephrine/core/DimensionalScalingHelpers.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
void SupportPolygon::create(BodyFrame* owner, int childIndex)
{
  Module::create(owner, childIndex);
  m_owner = owner;
}

//----------------------------------------------------------------------------------------------------------------------
const Module* SupportPolygon::getOwner() const
{
  return m_owner;
}

//----------------------------------------------------------------------------------------------------------------------
static EPH_INLINE void sumSupportPoints(
  const SupportPolygon::FeedbackInputs& feedIn,
  const uint32_t start,
  const uint32_t size,
  Vector3& summedPosition,
  float& summedWeight)
{
  for (uint32_t index = start, end = start + size; index < end; ++index)
  {
    summedPosition += feedIn.supportPoints[index] * feedIn.supportPointsImportance[index];
    summedWeight += feedIn.supportPointsImportance[index];
  }
}

//----------------------------------------------------------------------------------------------------------------------
static EPH_INLINE void calculateWeightedSupportPoints(
  const SupportPolygon::FeedbackInputs& feedIn,
  const uint32_t start,
  const uint32_t size,
  const Vector3& meanSupportPoint,
  Vector3* supportPointArray,
  uint32_t& supportPointSize)
{
  for (uint32_t index = start, end = start + size; index < end; ++index)
  {
    float w = feedIn.supportPointsImportance[index];
    if (w > 0.0f)
    {
      supportPointArray[supportPointSize++] = feedIn.supportPoints[index] * w + meanSupportPoint * (1.0f - w);
    }
  }
}

//----------------------------------------------------------------------------------------------------------------------
void SupportPolygon::update(float EPH_UNUSED(timeStep), DebugInterface* pDebugDrawInst)
{
  // Outputs are recomputed every frame.
  out.polygonImportance = 0.0f;
  out.offsetFromPolygonImportance = 0.0f;

  // Some of these points may have low importance - so perhaps first find the weighted
  // mean. Then for each point interpolate between that mean point and the point depending on its
  // importance.
  float totalWeight = 0.0f;
  Vector3 avPt(Vector3::InitZero);

  const bool includeArms = in.includeArmSupportPoints;
  const bool includeLegs = in.includeLegSupportPoints;
  const bool includeSpines = in.includeSpineSupportPoints;

  const uint32_t firstLegIndex = 0;
  const uint32_t firstArmIndex = NetworkConstants::networkMaxNumLegs;
  const uint32_t firstSpineIndex = firstArmIndex + NetworkConstants::networkMaxNumArms;

  if (includeLegs)
  {
    sumSupportPoints(feedIn, firstLegIndex, m_owner->m_owner->data.numLegs, avPt, totalWeight);
  }

  if (includeArms)
  {
    sumSupportPoints(feedIn, firstArmIndex, m_owner->m_owner->data.numArms, avPt, totalWeight);
  }

  if (includeSpines)
  {
    sumSupportPoints(feedIn, firstSpineIndex, m_owner->m_owner->data.numSpines, avPt, totalWeight);
  }

  if (feedIn.fullySupported == 1.0f)
  {
    totalWeight = maximum(totalWeight, 1.0f);
  }

  if (totalWeight == 0.0f)
  {
    return; // no points passed up
  }

  avPt /= totalWeight;

  const int32_t maxNumPoints = sizeof(data.polygon.m_corners) / sizeof(data.polygon.m_corners[0]);
  Vector3 pts[maxNumPoints];
  uint32_t numPoints = 0;

  if (includeLegs)
  {
    calculateWeightedSupportPoints(feedIn, firstLegIndex, m_owner->m_owner->data.numLegs, avPt, pts, numPoints);
  }

  if (includeArms)
  {
    calculateWeightedSupportPoints(feedIn, firstArmIndex, m_owner->m_owner->data.numArms, avPt, pts, numPoints);
  }

  if (includeSpines)
  {
    calculateWeightedSupportPoints(feedIn, firstSpineIndex, m_owner->m_owner->data.numSpines, avPt, pts, numPoints);
  }

  data.polygon.buildConvexHull(&pts[0], numPoints, m_owner->m_owner->data.up, feedIn.fullySupported == 1.0f);
  out.polygon = data.polygon;
  out.polygonImportance = 1.0f;

  if (pDebugDrawInst)
  {
    for (uint32_t i = 0; i < numPoints; ++i)
    {
      float c = ((float) i) / numPoints;
      pDebugDrawInst->drawPoint(pts[i], SCALE_DIST(0.1f), Vector3(c, c, c));
    }

    for (uint32_t i = 0; i < data.polygon.m_numCorners; ++i)
    {
      uint32_t j = (i + 1) % data.polygon.m_numCorners;
      float c = ((float) i) / numPoints;
      pDebugDrawInst->drawLine(data.polygon.m_corners[i], data.polygon.m_corners[j], Vector3(c, c, c));
    }
  }
  Vector3 closestPoint;
  Vector3 pos = m_owner->m_owner->data.bodyLimbSharedState.m_dynamicState.getPosition();
  data.polygon.getDistanceToPoint(pos, m_owner->m_owner->data.up, 0.0f, &closestPoint);
  Vector3 closestPointAtPolygonLevel =
    closestPoint + m_owner->m_owner->data.up * (avPt - closestPoint).dot(m_owner->m_owner->data.up);
  out.offsetFromPolygon = pos - closestPointAtPolygonLevel;
  out.offsetFromPolygonImportance = 1.0f;
}

} // namespace eph
