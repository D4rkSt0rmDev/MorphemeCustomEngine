#pragma once

// Inline conversions between the epinephrine math types (namespace eph) and
// the PhysX 3.4 math types (namespace physx). Both libraries use right-handed
// coordinates and store quaternions as x, y, z, w, so the conversions are
// plain component copies. Header-only.

#include "foundation/PxVec3.h"
#include "foundation/PxQuat.h"
#include "foundation/PxTransform.h"

#include "epinephrine/core/Defines.h"
#include "epinephrine/math/Vector3.h"
#include "epinephrine/math/Quat.h"
#include "epinephrine/math/Matrix34.h"

namespace eph
{

//----------------------------------------------------------------------------------------------------------------------
EPH_INLINE physx::PxVec3 toPxVec3(const Vector3& v)
{
  return physx::PxVec3(v.x, v.y, v.z);
}

//----------------------------------------------------------------------------------------------------------------------
EPH_INLINE Vector3 fromPxVec3(const physx::PxVec3& v)
{
  return Vector3(v.x, v.y, v.z);
}

//----------------------------------------------------------------------------------------------------------------------
EPH_INLINE physx::PxQuat toPxQuat(const Quat& q)
{
  return physx::PxQuat(q.x, q.y, q.z, q.w);
}

//----------------------------------------------------------------------------------------------------------------------
EPH_INLINE Quat fromPxQuat(const physx::PxQuat& q)
{
  return Quat(q.x, q.y, q.z, q.w);
}

//----------------------------------------------------------------------------------------------------------------------
EPH_INLINE physx::PxTransform toPxTransform(const Matrix34& m)
{
  return physx::PxTransform(toPxVec3(m.translation()), toPxQuat(m.toQuat()));
}

//----------------------------------------------------------------------------------------------------------------------
EPH_INLINE Matrix34 fromPxTransform(const physx::PxTransform& t)
{
  return Matrix34(fromPxQuat(t.q), fromPxVec3(t.p));
}

} // namespace eph
