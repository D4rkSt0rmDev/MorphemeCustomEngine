// Collision probes implementation (see core/CollisionProbes.h).

#include "epinephrine/core/CollisionProbes.h"

#include <cfloat>

#include "epinephrine/core/DebugDraw.h"
#include "epinephrine/core/ValueValidators.h"
#include "epinephrine/rig/PhysXConversions.h"

#define BACKUP_RAYCAST // If sweep sphere initially overlaps then perform a raycast to try and find the intersection info

namespace
{

// Debug draw colours.
const eph::Vector3 kColourWhite(1.0f, 1.0f, 1.0f);
const eph::Vector3 kColourRed(1.0f, 0.0f, 0.0f);
const eph::Vector3 kColourOrange(1.0f, 0.5f, 0.0f);
const eph::Vector3 kColourLightRed(1.0f, 0.5f, 0.5f);
const eph::Vector3 kColourLightYellow(1.0f, 1.0f, 0.5f);
const eph::Vector3 kColourDarkYellow(0.5f, 0.5f, 0.0f);

// Global pose of a shape: the actor's global pose composed with the shape's local pose.
physx::PxTransform getShapeGlobalPose(const physx::PxShape& shape)
{
  return shape.getActor()->getGlobalPose() * shape.getLocalPose();
}

// Query filter callback for probes: honours the ignore ID (word2) and the group / ignore-group
// bitmask test (word0 vs word1) held on each shape's query filter data.
class ProbeQueryFilterCallback : public physx::PxQueryFilterCallback
{
public:
  ProbeQueryFilterCallback(const physx::PxFilterData& queryFilterData, int32_t ignoreID = -1) :
    m_queryFilterData(queryFilterData),
    m_ignoreID(ignoreID) {}

private:
  physx::PxQueryHitType::Enum preFilter(
    const physx::PxFilterData& filterData,
    const physx::PxShape* shape,
    const physx::PxRigidActor* actor,
    physx::PxHitFlags& hitFlags) override
  {
    (void)filterData;
    (void)actor;
    (void)hitFlags;

    const physx::PxFilterData shapeFilterData = shape->getQueryFilterData();

    // Ignore the specified ignore ID, e.g. character probes can ignore the character's parts.
    if (m_ignoreID == (int32_t)shapeFilterData.word2)
    {
      return physx::PxQueryHitType::eNONE;
    }

    // Test groups (word0) against ignore groups (word1).
    if ((shapeFilterData.word0 & m_queryFilterData.word1) || (m_queryFilterData.word0 & shapeFilterData.word1))
    {
      return physx::PxQueryHitType::eNONE;
    }
    return physx::PxQueryHitType::eBLOCK;
  }

  physx::PxQueryHitType::Enum postFilter(const physx::PxFilterData&, const physx::PxQueryHit&) override
  {
    return physx::PxQueryHitType::eBLOCK;
  }

  physx::PxFilterData m_queryFilterData;
  int32_t m_ignoreID;
};

// Switch for the debug drawing of sweep results.
bool s_debugDrawSweepResult = true;

} // anonymous namespace

namespace eph
{

physx::PxShape* getPxShapeFromShapeID(int64_t shapeID)
{
  physx::PxShape* shape = (physx::PxShape*) (size_t) shapeID;
  const bool shapeExists = (shapeID != -1 && shapeID != 0);
  if (!shapeExists)
    return 0;
  // Also check that the shape/actor is part of the scene - if not then we should always ignore it.
  if (!shape->getActor()->getScene())
    return 0;
  return shape;
}

void SphereSweep::debugDraw(const Vector3& colour, DebugInterface* debugDraw) const
{
  if (!debugDraw)
    return;
  // Each sweep segment is drawn as a line with a sphere at each end.
  debugDraw->drawSphere(position, radius, colour);
  debugDraw->drawLine(position, position + motion, colour);
  debugDraw->drawSphere(position + motion, radius, colour);
  debugDraw->drawLine(position + motion, position + motion + motion2, colour);
  debugDraw->drawSphere(position + motion + motion2, radius, colour);
}

//----------------------------------------------------------------------------------------------------------------------
/// Performs the specified sweep (on the specified scene) and stores the results as member data.
//----------------------------------------------------------------------------------------------------------------------
bool SweepResult::applySweep(
  const SphereSweep& sweep,
  physx::PxScene* scene,
  physx::PxClientID clientID,
  uint32_t ignoreGroups,
  bool dynamic,
  float distScale,
  DebugInterface* debugDraw)
{
  m_probeID = sweep.probeID;
  // First, do the sweep test. We choose not to do a sphere check here first because they don't
  // help much in terms of giving us info and it is a high penalty to just avoid an assert.
  physx::PxVec3 motionDir[2] = { toPxVec3(sweep.motion), toPxVec3(sweep.motion2) };
  physx::PxVec3 pos[2];
  pos[0] = toPxVec3(sweep.position);
  pos[1] = pos[0] + motionDir[0];
  physx::PxReal distance[2] = { motionDir[0].normalize(), motionDir[1].normalize() };
  uint32_t contacted = false;
  physx::PxLocationHit* probeHit = NULL;
  physx::PxSweepHit sweepHit;
  physx::PxRaycastHit rayHit;
  // Defines what data is filled in from a successful probe. The distance is always computed,
  // so only the position and normal need requesting.
  physx::PxHitFlags hintFlags =
    physx::PxHitFlag::ePOSITION |
    physx::PxHitFlag::eNORMAL;
  physx::PxHitFlags queryFlags = hintFlags;
  int i = 0;
  if (dynamic)
  {
    // Do the dynamic test.
    EPH_ASSERT(sweep.targetShapeID);

    if (debugDraw)
      debugDraw->drawVector(sweep.position, sweep.motion, kColourLightRed);

    physx::PxSphereGeometry sphere;
    sphere.radius = sweep.radius;

    physx::PxShape *targetShape = (physx::PxShape*) (size_t) sweep.targetShapeID;
    if (!targetShape)
    {
      m_type = SR_NoContact;
      return false; // No hit
    }

    physx::PxGeometryType::Enum type = targetShape->getGeometryType();
    physx::PxTransform shapeTM = getShapeGlobalPose(*targetShape);
    contacted = false;

    // There's no sweep against a single shape in the scene query API, so the permutations are
    // done manually here.
    physx::PxGeometry* geometry = NULL;
    physx::PxBoxGeometry boxGeom;
    physx::PxSphereGeometry sphereGeom;
    physx::PxCapsuleGeometry capsuleGeom;
    physx::PxConvexMeshGeometry convexMeshGeom;
    physx::PxTriangleMeshGeometry triangleMeshGeom;

    if (type == physx::PxGeometryType::eBOX)
    {
      targetShape->getBoxGeometry(boxGeom);
      geometry = &boxGeom;
    }
    else if (type == physx::PxGeometryType::eSPHERE)
    {
      targetShape->getSphereGeometry(sphereGeom);
      geometry = &sphereGeom;
    }
    else if (type == physx::PxGeometryType::eCAPSULE)
    {
      targetShape->getCapsuleGeometry(capsuleGeom);
      geometry = &capsuleGeom;
    }
    else if (type == physx::PxGeometryType::eCONVEXMESH)
    {
      targetShape->getConvexMeshGeometry(convexMeshGeom);
      geometry = &convexMeshGeom;
    }
    else if (type == physx::PxGeometryType::eTRIANGLEMESH)
    {
      targetShape->getTriangleMeshGeometry(triangleMeshGeom);
      geometry = &triangleMeshGeom;
    }
    else
    {
      EPH_ASSERT_FAIL_MSG("Unsupported collision type for dynamic objects"); // Unsupported type
    }

    for (; i < 2; i++)
    {
      if (distance[i] == 0.0f)
      {
        // The physics SDK checks for initial overlap, but can't cope with zero distance. Ideally
        // we'd do an overlap test here and get a position/normal based on the minimum separation,
        // but there's no way of getting that info (yet). Also we don't want to use a tiny distance
        // with arbitrary direction, since the sweep call returns the negative sweep direction in
        // the case of initial overlap, which would be incorrect. Therefore we just skip this.
        continue;
      }
      physx::PxTransform t(pos[i], physx::PxQuat(0, 0, 0, 1));
      if (physx::PxGeometryQuery::sweep(motionDir[i], distance[i], sphere, t, *geometry, shapeTM,
        sweepHit, hintFlags))
      {
#if defined(BACKUP_RAYCAST)
        if (sweepHit.distance == 0.0f) // initially overlapped
        {
          // Initially overlapped, so do a ray cast instead.
          if (physx::PxGeometryQuery::raycast(pos[i], motionDir[i], *geometry, shapeTM,
              distance[i] + sphere.radius, hintFlags, 1, &rayHit))
          {
            probeHit = &rayHit;
            contacted = true;
            break;
          }
        }
        else
#endif
        {
          probeHit = &sweepHit;
          contacted = true;
          break;
        }
      }
    }

    if (contacted)
    {
      if (debugDraw)
        debugDraw->drawLine(fromPxVec3(pos[i] + motionDir[i]*distance[i]), fromPxVec3(shapeTM.p), kColourWhite);
      probeHit->shape = targetShape;
    }
    else
    {
      if (debugDraw)
        debugDraw->drawLine(fromPxVec3(pos[i] + motionDir[i]*distance[i]), fromPxVec3(shapeTM.p), kColourRed);
    }
  }
  else
  {
    // Do the static test.
    physx::PxSphereGeometry sphere;
    sphere.radius = sweep.radius;

    // Use default filter data here to bypass the internal filtering, and we pass the real flags
    // into the callback. The query client is carried on the filter data.
    physx::PxQueryFilterData filterData(
      physx::PxQueryFlag::eSTATIC | physx::PxQueryFlag::ePREFILTER);
    filterData.clientId = clientID;
    ProbeQueryFilterCallback probeFilterCallback(physx::PxFilterData(
      0,
      ignoreGroups,
      0,
      0));
    EPH_ASSERT(distance[0] > distScale * 0.00001f);
    for (; i < 2; i++)
    {
      if (distance[i] == 0.0f)
      {
        // See comment above for distance = 0 in the dynamic case.
        continue;
      }

      physx::PxSweepBuffer sweepBuffer;
      if (scene->sweep(
        sphere,
        physx::PxTransform(pos[i], physx::PxQuat(0, 0, 0, 1)),
        motionDir[i],
        distance[i],
        sweepBuffer,
        queryFlags,
        filterData, &probeFilterCallback, NULL))
      {
#if defined(BACKUP_RAYCAST)
        // Initial overlap so do a ray cast instead. Note that the local sweepHit is only filled
        // in the else branch, so this test always takes the raycast path on a scene sweep hit;
        // the sweep result itself is used only when the no-initial-overlap hint was set.
        if (!(sweepHit.flags & physx::PxHitFlag::eASSUME_NO_INITIAL_OVERLAP))
        {
          physx::PxRaycastBuffer raycastBuffer;
          if (scene->raycast(
            pos[i],
            motionDir[i],
            distance[i] + sphere.radius,
            raycastBuffer,
            queryFlags,
            filterData,
            &probeFilterCallback,
            NULL))
          {
            rayHit = raycastBuffer.block;
            probeHit = &rayHit;
            contacted = true;
            break;
          }
        }
        else
#endif
        {
          sweepHit = sweepBuffer.block;
          probeHit = &sweepHit;
          contacted = true;
          break;
        }
      }
    }
  }

  // Draw original sweep.
  if (debugDraw)
    sweep.debugDraw(Vector3(0.3f, 0, 0), debugDraw);

  if (!contacted || probeHit->normal.magnitudeSquared() < 0.01f)
  {
    // If no normal then we can't very well calculate correct sweep result.
    if (debugDraw)
      sweep.debugDraw(Vector3(0.3f, 0, 0), debugDraw);
    m_type = SR_NoContact;
    return false; // No hit
  }

  if (debugDraw)
  {
    SphereSweep tempSweep = sweep;
    if (i == 0)
    {
      tempSweep.motion2.setToZero();
      float time = probeHit->distance / (sweep.motion.magnitude() + 1e-10f);
      tempSweep.motion *= time;
    }
    else
    {
      float time = probeHit->distance / (sweep.motion2.magnitude() + 1e-10f);
      tempSweep.motion2 *= time;
    }
    tempSweep.debugDraw(Vector3(0, 1, 0), debugDraw);
  }

  // Store common data straight away.
  m_contactPoint = fromPxVec3(probeHit->position);
  Vector3 contactNormal = fromPxVec3(probeHit->normal);
  EPH_ASSERT(Validators::Vector3Valid(m_contactPoint));
  EPH_ASSERT(Validators::Vector3Normalised(contactNormal));
  m_shapeID = (int64_t)(size_t)probeHit->shape;

  // Now store results based on what shape was hit...
  if (probeHit->shape->getGeometryType() == physx::PxGeometryType::eCONVEXMESH)
  {
    // Note that whilst this works fine for corners that have just got 3 planes, it doesn't
    // work/make sense for the general case of a convex hull since there will be more than three
    // triangles surrounding the corner vertex. One could calculate tangents using the cross
    // products between the face normals, but that results in one "triangle" being essentially
    // bogus. In practice it works OK (though looks a bit wrong) - however it might be better to
    // bypass SR_ConvexCorner and instead just calculate SR_Triangle instead.

    // Basically, the idea with this mesh is we take the contact triangle, and the 3 vertex normals
    // and (together with the face normal) we can calculate the 3 neighbouring face normals.
    m_type = SR_ConvexCorner;
    physx::PxConvexMeshGeometry meshGeom;
    probeHit->shape->getConvexMeshGeometry(meshGeom);
    physx::PxConvexMesh* mesh = meshGeom.convexMesh;
    Matrix34 meshMat = fromPxTransform(getShapeGlobalPose(*probeHit->shape));

    // Next we have to adjust the meshMat to account for the mesh scale.
    // Convert internal mesh scaling to a matrix.
    physx::PxMat33 meshScale = meshGeom.scale.toMat33();

    // Copy transposed - PxMat33 is column-major.
    Matrix34 ephMeshScale;
    ephMeshScale.r[0].set(meshScale.column0.x, meshScale.column0.y, meshScale.column0.z);
    ephMeshScale.r[1].set(meshScale.column1.x, meshScale.column1.y, meshScale.column1.z);
    ephMeshScale.r[2].set(meshScale.column2.x, meshScale.column2.y, meshScale.column2.z);
    ephMeshScale.r[3].setToZero();

    // Combine with actor transform, then inverse transform the contact point/normal to avoid having
    // to transform each individual vertex.
    meshMat = ephMeshScale * meshMat;

    Matrix34 meshMatInv(meshMat);
    meshMatInv.invert();

    Vector3 contactPointLocal;
    meshMatInv.transformVector(m_contactPoint, contactPointLocal);

    // We need to transform the world space normal by the transpose of the inverse of the matrix
    // used to transform points (meshMatInv). However, since that was just inverted from meshMat,
    // all we need to do is transpose meshMat.
    Vector3 contactNormalLocal;
    Matrix34 meshMatTranspose(meshMat);
    meshMatTranspose.transpose3x3();
    meshMatTranspose.rotateVector(contactNormal, contactNormalLocal);
    contactNormalLocal.normalise();

    int numPolygons = (int)mesh->getNbPolygons();
    const physx::PxVec3* vertices = (const physx::PxVec3*)mesh->getVertices();
    const uint8_t* indices = (const uint8_t*)mesh->getIndexBuffer();

    if (debugDraw)
    {
      debugDraw->drawVector(
        fromPxVec3(probeHit->position),
        fromPxVec3(probeHit->normal),
        kColourDarkYellow);
      debugDraw->drawPoint(fromPxVec3(probeHit->position), 0.01f, kColourDarkYellow);
    }

    physx::PxU32 hitFaceIndex = probeHit->faceIndex;
    physx::PxHullPolygon hitPoly;
    bool success = mesh->getPolygonData(hitFaceIndex, hitPoly);
    (void) success; // for no-assert builds
    EPH_ASSERT(success);

    // First, find the closest vertex in the hit face to the contact point.
    float minDistSq = FLT_MAX;
    int closestVertexIndex = -1;
    Vector3 corner(0, 0, 0);
    for (int j = 0; j != hitPoly.mNbVerts; j++)
    {
      int index = indices[hitPoly.mIndexBase + j];
      Vector3 vertex = fromPxVec3(vertices[index]);
      float squareDist = (contactPointLocal - vertex).magnitudeSquared();
      if (squareDist < minDistSq)
      {
        minDistSq = squareDist;
        closestVertexIndex = index;
        corner = vertex;
      }
    }

    EPH_ASSERT(closestVertexIndex != -1); // Failed to find nearest vertex.
    if (closestVertexIndex == -1)
    {
      m_type = SR_NoContact;
      return false; // No hit
    }

    // Now we have the closest vertex, we loop through each polygon and find its normal and whether
    // the vertex is in it. Note that this could be simplified if the physics SDK provided a way to
    // get adjacent faces for convex meshes.
    Vector3 normals[3];
    int numNormals = 0;
    for (int k = 0; k < numPolygons; k++)
    {
      physx::PxHullPolygon polygon;
      bool polySuccess = mesh->getPolygonData(k, polygon);
      (void) polySuccess; // for no-assert builds
      EPH_ASSERT(polySuccess);
      for (int j = 0; j < polygon.mNbVerts; j++)
      {
        int index = indices[polygon.mIndexBase + j];
        if (index == closestVertexIndex)
        {
          int index2 = indices[polygon.mIndexBase + (j+1)%polygon.mNbVerts];
          Vector3 vertex1 = fromPxVec3(vertices[index]);
          Vector3 vertex2 = fromPxVec3(vertices[index2]);
          Vector3 faceNormal(polygon.mPlane[0], polygon.mPlane[1], polygon.mPlane[2]);
          // We expect the polygons to be CCW wound (this code would have to change if a different
          // winding was specified when the mesh is cooked). We could check this by comparing it to
          // a point definitely inside the convex hull - but the origin isn't guaranteed to be inside.
          if (numNormals==3)
          {
            float dot = (vertex1 - contactPointLocal).dot(contactNormalLocal);
            if (dot > -distScale*0.001f) // if we find the actual face that touches the hit point, then that takes priority
            {
              normals[0] = faceNormal;
              meshMat.rotateVector(vertex1); // necessary so that magnitude is correct with scaling
              meshMat.rotateVector(vertex2);
              m_vectorData[4][0] = (vertex2-vertex1).magnitude();
            }
          }
          else
          {
            meshMat.rotateVector(vertex1); // necessary so that magnitude is correct with scaling
            meshMat.rotateVector(vertex2);
            m_vectorData[4][numNormals] = (vertex2-vertex1).magnitude(); // edge length

            normals[numNormals++] = faceNormal;
          }
          break;
        }
      }
    }
    EPH_ASSERT(numNormals == 3); // Otherwise we haven't found enough faces that touch the closest corner

    // Swap normal order around so it is still considered convex.
    if (vCross(normals[0], normals[1]).dot(normals[2]) < 0.0f)
    {
      swapValues(normals[1], normals[2]);
      swapValues(m_vectorData[4][1], m_vectorData[4][2]);
    }
    m_vectorData[0] = meshMat.getTransformedVector(corner);

    // To transform the normals into world space use the transpose of the inverse.
    Matrix34 meshMatInvTranspose(meshMatInv);
    meshMatInvTranspose.transpose3x3();
    meshMatInvTranspose.rotateVector(contactNormal, contactNormalLocal);

    for (int j = 0; j < 3; j++)
    {
      m_vectorData[j+1] = vNormalise(meshMatInvTranspose.getRotatedVector(normals[j]));
      EPH_ASSERT(m_vectorData[j+1].isNormal(0.1f));
    }
  }
  else if (probeHit->shape->getGeometryType() == physx::PxGeometryType::eBOX)
  {
    m_type = SR_Box;
    // Retrieve the box object and convert its parameters.
    physx::PxTransform shapeTransform = getShapeGlobalPose(*probeHit->shape);
    physx::PxBoxGeometry boxGeom;
    probeHit->shape->getBoxGeometry(boxGeom);
    m_vectorData[0] = fromPxVec3(shapeTransform.q.rotate(physx::PxVec3(1, 0, 0)));
    m_vectorData[1] = fromPxVec3(shapeTransform.q.rotate(physx::PxVec3(0, 1, 0)));
    m_vectorData[2] = fromPxVec3(shapeTransform.q.rotate(physx::PxVec3(0, 0, 1)));
    m_vectorData[3] = fromPxVec3(shapeTransform.p);
    m_vectorData[4] = fromPxVec3(boxGeom.halfExtents);
  }
  else if (probeHit->shape->getGeometryType() == physx::PxGeometryType::eCAPSULE)
  {
    m_type = SR_Capsule;
    // Retrieve the capsule object and convert its parameters.
    physx::PxTransform shapeTransform = getShapeGlobalPose(*probeHit->shape);
    physx::PxVec3 up = shapeTransform.rotate(physx::PxVec3(1, 0, 0));
    physx::PxCapsuleGeometry caps;
    probeHit->shape->getCapsuleGeometry(caps);
    physx::PxVec3 p0 = shapeTransform.p - up * caps.halfHeight;
    physx::PxVec3 p1 = shapeTransform.p + up * caps.halfHeight;
    m_vectorData[0] = fromPxVec3(p0);
    m_vectorData[1] = fromPxVec3(p1);
    m_vectorData[2].x = 2.0f * caps.halfHeight; // Store capsule length
    m_floatData = caps.radius;
  }
  else if (probeHit->shape->getGeometryType() == physx::PxGeometryType::eTRIANGLEMESH)
  {
    m_type = SR_Triangle;
    physx::PxTriangleMeshGeometry trimeshGeom;
    probeHit->shape->getTriangleMeshGeometry(trimeshGeom);
    physx::PxTriangle triangle;
    physx::PxU32 vertexIndices[3];
    physx::PxTransform pose = getShapeGlobalPose(*probeHit->shape);
    physx::PxU32 adjacencyIndices[3];
    physx::PxMeshQuery::getTriangle(trimeshGeom, pose, probeHit->faceIndex, triangle, vertexIndices, adjacencyIndices);
    physx::PxVec3 triangleNormal;
    triangle.normal(triangleNormal);
    m_vectorData[0] = fromPxVec3(triangleNormal);

    if (debugDraw)
    {
      Vector3 points[] = {
        fromPxVec3(triangle.verts[0]),
        fromPxVec3(triangle.verts[1]),
        fromPxVec3(triangle.verts[2]),
        fromPxVec3(triangle.verts[0])
      };
      debugDraw->drawLine(points[0], points[1], kColourOrange);
      debugDraw->drawLine(points[1], points[2], kColourOrange);
      debugDraw->drawLine(points[2], points[3], kColourOrange);
    }

    for (int j = 0 ; j != 3 ; ++j)
    {
      m_vectorData[j+1] = fromPxVec3(triangle.verts[j]);
      physx::PxU32 adjacencyIndex = adjacencyIndices[(j+0)%3];
      if (adjacencyIndex != 0xFFFFFFFF)
      {
        physx::PxTriangle neighbourTriangle;
        physx::PxMeshQuery::getTriangle(
          trimeshGeom, pose, adjacencyIndex, neighbourTriangle);

        physx::PxVec3 neighbourNormal;
        neighbourTriangle.normal(neighbourNormal);
        m_vectorData[j+4] = fromPxVec3(neighbourNormal);
      }
      else
      {
        // If no neighbour then just treat it like a 90 degree edge.
        m_vectorData[j+4] = vNormalise(
          fromPxVec3((triangle.verts[(j+1)%3] - triangle.verts[j]).cross(triangleNormal)));
      }
    }
  }
  else if (probeHit->shape->getGeometryType() == physx::PxGeometryType::eHEIGHTFIELD)
  {
    // This is a repeat of the eTRIANGLEMESH except the physics SDK calls use the different type.
    m_type = SR_Triangle;
    physx::PxHeightFieldGeometry heightfieldGeom;
    probeHit->shape->getHeightFieldGeometry(heightfieldGeom);
    physx::PxTriangle triangle;
    physx::PxU32 vertexIndices[3];
    physx::PxTransform pose = getShapeGlobalPose(*probeHit->shape);
    physx::PxU32 adjacencyIndices[3];
    physx::PxMeshQuery::getTriangle(heightfieldGeom, pose, probeHit->faceIndex, triangle, vertexIndices, adjacencyIndices);
    physx::PxVec3 triangleNormal;
    triangle.normal(triangleNormal);
    m_vectorData[0] = fromPxVec3(triangleNormal);

    if (debugDraw)
    {
      Vector3 points[] = {
        fromPxVec3(triangle.verts[0]),
        fromPxVec3(triangle.verts[1]),
        fromPxVec3(triangle.verts[2]),
        fromPxVec3(triangle.verts[0])
      };
      debugDraw->drawLine(points[0], points[1], kColourOrange);
      debugDraw->drawLine(points[1], points[2], kColourOrange);
      debugDraw->drawLine(points[2], points[3], kColourOrange);
    }

    for (int j = 0 ; j != 3 ; ++j)
    {
      m_vectorData[j+1] = fromPxVec3(triangle.verts[j]);
      physx::PxU32 adjacencyIndex = adjacencyIndices[(j+0)%3];
      if (adjacencyIndex != 0xFFFFFFFF)
      {
        physx::PxTriangle neighbourTriangle;
        physx::PxMeshQuery::getTriangle(
          heightfieldGeom, pose, adjacencyIndex, neighbourTriangle);

        physx::PxVec3 neighbourNormal;
        neighbourTriangle.normal(neighbourNormal);
        m_vectorData[j+4] = fromPxVec3(neighbourNormal);
      }
      else
      {
        // If no neighbour then just treat it like a 90 degree edge.
        m_vectorData[j+4] = vNormalise(
          fromPxVec3((triangle.verts[(j+1)%3] - triangle.verts[j]).cross(triangleNormal)));
      }
    }
  }
  else if (probeHit->shape->getGeometryType() == physx::PxGeometryType::ePLANE)
  {
    m_type = SR_Plane;
    m_vectorData[0] = fromPxVec3(probeHit->position);
    m_vectorData[1] = fromPxVec3(getShapeGlobalPose(*probeHit->shape).rotate(physx::PxVec3(1, 0, 0)));
  }
  else if (probeHit->shape->getGeometryType() == physx::PxGeometryType::eSPHERE)
  {
    m_type = SR_Sphere;
    physx::PxTransform shapeTransform = getShapeGlobalPose(*probeHit->shape);
    physx::PxSphereGeometry sphere;
    probeHit->shape->getSphereGeometry(sphere);
    m_floatData = sphere.radius;
    m_vectorData[0] = fromPxVec3(shapeTransform.p);
  }
  else
  {
    EPH_ASSERT_FAIL();
  }

  this->debugDraw(debugDraw); // May later have this called separately
  return true;
}

void SweepResult::setFromCapsule(
  const Vector3& start,
  const Vector3& end,
  float radius,
  float halfHeight,
  int64_t shapeID,
  int32_t probeID)
{
  m_vectorData[0] = start;
  m_vectorData[1] = end;
  m_vectorData[2].x = 2.0f * halfHeight;
  m_floatData = radius;

  m_contactPoint = 0.5f * (start + end);
  m_shapeID = shapeID;
  m_probeID = probeID;
  m_type = SR_Capsule;
}

//----------------------------------------------------------------------------------------------------------------------
void SweepResult::setFromPlane(
  const Vector3& position,
  const Vector3& normal,
  int64_t shapeID,
  int32_t probeID)
{
  m_vectorData[0] = position;
  m_vectorData[1] = normal;
  // This could be far from the sweep, but I suppose that is the correct thing to do since anything
  // else is inaccurate, you could say that the probe _is_ the contact.
  m_contactPoint = position;
  m_shapeID = shapeID;
  m_probeID = probeID;
  m_type = SR_Plane;
}

//----------------------------------------------------------------------------------------------------------------------
void SweepResult::setFromContact(const Vector3& position, const Vector3& normal, int64_t shapeID)
{
  m_vectorData[0] = position;
  m_vectorData[1] = normal;
  // This could be far from the sweep, but I suppose that is the correct thing to do since anything
  // else is inaccurate, you could say that the probe _is_ the contact.
  m_contactPoint = position;
  m_shapeID = shapeID;
  m_probeID = -1;
  m_type = SR_ContactPlane;
}

//----------------------------------------------------------------------------------------------------------------------
void SweepResult::debugDraw(DebugInterface* debugDraw, float size)
{
  if (!debugDraw)
    return;
  if (s_debugDrawSweepResult)
  {
    switch (m_type)
    {
    case SR_Triangle:
    {
      // Simple (unfilled) triangle.
      Vector3 points[] = { m_vectorData[1], m_vectorData[2], m_vectorData[3], m_vectorData[1] };
      debugDraw->drawLine(points[0], points[1], kColourWhite);
      debugDraw->drawLine(points[1], points[2], kColourWhite);
      debugDraw->drawLine(points[2], points[3], kColourWhite);

      // Normal to tri plane drawn from triangle centre.
      debugDraw->drawVector(
        (m_vectorData[1] + m_vectorData[2] + m_vectorData[3]) / 3.0f,
        m_vectorData[0] * size,
        kColourLightYellow);
      // Neighbouring triangle normals.
      for (int i = 0; i < 3; i++)
      {
        Vector3 midPos = (m_vectorData[((i + 1) % 3) + 1] + m_vectorData[i + 1]) * 0.5f;
        debugDraw->drawVector(midPos, m_vectorData[i+4] * size, kColourLightYellow);
      }
      return;
    }
    case SR_Capsule:
    {
      // Capsule beginning to end, line with points at each end.
      debugDraw->drawLine(m_vectorData[0], m_vectorData[1], kColourWhite);
      debugDraw->drawPoint(m_vectorData[0], m_floatData, kColourWhite);
      debugDraw->drawPoint(m_vectorData[1], m_floatData, kColourWhite);
      return;
    }
    case SR_Plane:
    case SR_ContactPlane:
    {
      // Plane normal.
      debugDraw->drawVector(m_vectorData[0], m_vectorData[1] * size, kColourLightYellow);
      return;
    }
    case SR_Sphere:
    {
      // Point of size sphere radius, at centre of sphere.
      debugDraw->drawPoint(m_vectorData[0], m_floatData, kColourWhite);
      return;
    }
    case SR_Box:
    {
      // Draw the transform axes of the box.
      Matrix34 tm(m_vectorData[0], m_vectorData[1], m_vectorData[2], m_vectorData[3]);
      debugDraw->drawMatrix(tm, 1.0f);
      return;
    }
    default:
      return;
    }
  }
}

} // namespace eph
