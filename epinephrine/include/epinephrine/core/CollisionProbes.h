#pragma once

// Collision probes: physics-engine-level sphere sweep requests plus the
// geometry-at-the-hit-point results they produce. Sweeps run either against a
// single dynamic target shape or against the static shapes of a PhysX scene,
// with a backup raycast for the initially-overlapping case.

#include <cstdint>

#include "PxPhysicsAPI.h"

#include "epinephrine/core/Defines.h"
#include "epinephrine/math/Vector3.h"
#include "epinephrine/math/Matrix34.h"

namespace eph
{

class DebugInterface;

physx::PxShape* getPxShapeFromShapeID(int64_t shapeID);

/// The sphere sweep request structure. Usable inside behaviour modules and physics engine independent.
struct SphereSweep
{
  Vector3 position;
  Vector3 motion;
  Vector3 motion2;
  float radius;
  int64_t targetShapeID;
  int probeID;

  void debugDraw(const Vector3& colour, DebugInterface* debugDraw) const;
};

/// Physics engine independent results from a sweep test, including geometry at the hit point.
/// Usable in behaviour modules.
class SweepResult
{
public:
  enum Type
  {
    SR_NoContact, // the sweep didn't collide (type = 0)
    SR_Triangle,
    SR_Box,
    SR_Sphere,
    SR_Capsule,
    SR_Plane,
    SR_ConvexCorner,
    SR_ContactPlane,
    SR_Max
  };

  /// Performs the specified sweep (on the specified scene) and stores the results as member data.
  bool applySweep(
    const SphereSweep& sweep,
    physx::PxScene* scene,
    physx::PxClientID clientID,
    uint32_t ignoreGroups,
    bool dynamic,
    float distScale,
    DebugInterface* debugDraw);

  void debugDraw(DebugInterface* debugDraw, float size = 0.5f);

  // Accessors.
  Vector3 getContactPoint() const;
  int32_t getType() const;
  int64_t getShapeID() const;
  int32_t getProbeID() const;
  Vector3 getTriangleNormal() const;
  Vector3 getVertex(uint32_t n) const;
  Vector3 getNeighbourNormal(uint32_t n) const;
  Matrix34 getBoxMatrix() const;
  Vector3 getBoxExtents() const;
  Vector3 getSpherePosition() const;
  float getSphereRadius() const;
  Vector3 getCapsuleStart() const;
  Vector3 getCapsuleEnd() const;
  float getCapsuleRadius() const;
  float getCapsuleLength() const;
  Vector3 getPlanePosition() const;
  Vector3 getPlaneNormal() const;
  Vector3 getCCCorner() const;
  Vector3 getCCFaceNormal(uint32_t i) const;
  float getCCEdgeLength(uint32_t i) const;

  // Modifiers.
  void setShapeID(int64_t shapeID);
  void setType(Type type) { m_type = type; }

  void setFromContact(
    const Vector3& position,
    const Vector3& normal,
    int64_t shapeID);

  void setFromPlane(
    const Vector3& position,
    const Vector3& normal,
    int64_t shapeID,
    int32_t probeID);

  void setFromCapsule(
    const Vector3& start,
    const Vector3& end,
    float radius,
    float halfHeight,
    int64_t shapeID,
    int32_t probeID);

private:

/*
  Results from different types of geometric object are stored in the m_vectorData array and m_floatData as follows:

    -- triangle with face normals for each edge too
      Vector3 triangleNormal;          0
      Vector3 vertex[3];               1,2,3
      Vector3 neighbourNormal[3];      4,5,6

    -- box
      Matrix34 boxMatrix;              0,1,2,3
      Vector3 boxExtents;              4

    -- sphere
      Vector3 spherePosition;          0
      float sphereRadius;              m_floatData

    -- capsule
      Vector3 capsuleStart;            0
      Vector3 capsuleEnd;              1
      float capsuleLength              2 (x)
      float capsuleRadius;             m_floatData

    -- plane
      Vector3 planePosition;           0
      Vector3 planeNormal;             1

    -- convex corner
      Vector3 ccCorner;                0
      Vector3 ccFaceNormal[3];         1,2,3
      float  ccEdgeLength[3];          4 (x,y,z)
*/
  Vector3 m_vectorData[7];
  float m_floatData;

  uint32_t pad[3]; // pad bytes

  Vector3 m_contactPoint;
  int64_t m_shapeID; // gets cast to/from pointer
  int32_t m_type;
  int32_t m_probeID;
};

} // namespace eph

#include "epinephrine/core/CollisionProbes.inl"
