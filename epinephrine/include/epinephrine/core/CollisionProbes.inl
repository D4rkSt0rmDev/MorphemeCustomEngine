// Inline accessors for SweepResult; included from the bottom of CollisionProbes.h.

namespace eph
{

EPH_INLINE Vector3 SweepResult::getContactPoint() const
{
  return m_contactPoint;
}

//----------------------------------------------------------------------------------------------------------------------
EPH_INLINE int32_t SweepResult::getType() const
{
  return m_type;
}

//----------------------------------------------------------------------------------------------------------------------
EPH_INLINE int64_t SweepResult::getShapeID() const
{
  return m_shapeID;
}

//----------------------------------------------------------------------------------------------------------------------
EPH_INLINE int32_t SweepResult::getProbeID() const
{
  return m_probeID;
}

//----------------------------------------------------------------------------------------------------------------------
EPH_INLINE Vector3 SweepResult::getTriangleNormal() const
{
  EPH_ASSERT(m_type == SR_Triangle);
  return m_vectorData[0];
}

//----------------------------------------------------------------------------------------------------------------------
EPH_INLINE Vector3 SweepResult::getVertex(uint32_t n) const
{
  EPH_ASSERT(m_type == SR_Triangle);
  EPH_ASSERT(n < 3); // a triangle only has 3 vertices: 0, 1, 2
  return m_vectorData[1+n];
}

//----------------------------------------------------------------------------------------------------------------------
EPH_INLINE Vector3 SweepResult::getNeighbourNormal(uint32_t n) const
{
  EPH_ASSERT(m_type == SR_Triangle);
  EPH_ASSERT(n < 3); // a triangle only has 3 neighbours: 0, 1, 2
  return m_vectorData[4+n];
}

//----------------------------------------------------------------------------------------------------------------------
EPH_INLINE Matrix34 SweepResult::getBoxMatrix() const
{
  EPH_ASSERT(m_type == SR_Box);
  return Matrix34(m_vectorData[0], m_vectorData[1], m_vectorData[2], m_vectorData[3]);
}

//----------------------------------------------------------------------------------------------------------------------
EPH_INLINE Vector3 SweepResult::getBoxExtents() const
{
  EPH_ASSERT(m_type == SR_Box);
  return m_vectorData[4];
}

//----------------------------------------------------------------------------------------------------------------------
EPH_INLINE Vector3 SweepResult::getSpherePosition() const
{
  EPH_ASSERT(m_type == SR_Sphere);
  return m_vectorData[0];
}

//----------------------------------------------------------------------------------------------------------------------
EPH_INLINE float SweepResult::getSphereRadius() const
{
  EPH_ASSERT(m_type == SR_Sphere);
  return m_floatData;
}

//----------------------------------------------------------------------------------------------------------------------
EPH_INLINE Vector3 SweepResult::getCapsuleStart() const
{
  EPH_ASSERT(m_type == SR_Capsule);
  return m_vectorData[0];
}

//----------------------------------------------------------------------------------------------------------------------
EPH_INLINE Vector3 SweepResult::getCapsuleEnd() const
{
  EPH_ASSERT(m_type == SR_Capsule);
  return m_vectorData[1];
}

//----------------------------------------------------------------------------------------------------------------------
EPH_INLINE float SweepResult::getCapsuleRadius() const
{
  EPH_ASSERT(m_type == SR_Capsule);
  return m_floatData;
}

//----------------------------------------------------------------------------------------------------------------------
EPH_INLINE float SweepResult::getCapsuleLength() const
{
  EPH_ASSERT(m_type == SR_Capsule);
  return m_vectorData[2].x;
}

//----------------------------------------------------------------------------------------------------------------------
EPH_INLINE Vector3 SweepResult::getPlanePosition() const
{
  EPH_ASSERT(m_type == SR_Plane || m_type == SR_ContactPlane);
  return m_vectorData[0];
}

//----------------------------------------------------------------------------------------------------------------------
EPH_INLINE Vector3 SweepResult::getPlaneNormal() const
{
  EPH_ASSERT(m_type == SR_Plane || m_type == SR_ContactPlane);
  return m_vectorData[1];
}

//----------------------------------------------------------------------------------------------------------------------
EPH_INLINE Vector3 SweepResult::getCCCorner() const
{
  return m_vectorData[0];
}

//----------------------------------------------------------------------------------------------------------------------
EPH_INLINE Vector3 SweepResult::getCCFaceNormal(uint32_t i) const
{
  EPH_ASSERT(i < 3);
  return m_vectorData[i+1];
}

//----------------------------------------------------------------------------------------------------------------------
EPH_INLINE float SweepResult::getCCEdgeLength(uint32_t i) const
{
  EPH_ASSERT(i < 3);
  return m_vectorData[4][i];
}

//----------------------------------------------------------------------------------------------------------------------
EPH_INLINE void SweepResult::setShapeID(int64_t shapeID)
{
  m_shapeID = shapeID;
}

} // namespace eph
