// LimbDef implementation: the one derived quantity computable from the
// definition alone (root-to-end transform given part transforms).

#include "epinephrine/core/LimbDef.h"

namespace eph
{
/// Hands:
///  - Orientation: x out of the back of the hands, y along the fingers
///  - Location: middle of the hand, on the palm surface
///
///  Feet:
///  - Orientation: x out the top of the feet, y along the foot
///  - Location: middle of the foot support area, on the sole surface
///
///  Head:
///  - Orientation: x facing forward, y up
///  - Location: middle of the head
///
///  Spine:
///  - Orientation: x facing forward, y up
///  - Location: middle of the spine part
///
///  Pelvis:
///  - Orientation: x facing forward, y up
///  - Location: middle of the pelvis part

//----------------------------------------------------------------------------------------------------------------------
Matrix34 LimbDef::getRootToEndTransform(const Matrix34* TMs) const
{
  // The root and end parts in world space after the offset
  Matrix34 r, e;
  r.multiply(m_rootOffset, TMs[m_rootIndex]);
  e.multiply(m_endOffset,  TMs[m_endIndex]);
  // want e in r's space
  r.invertFast();
  Matrix34 result = e * r;
  result.orthonormalise(); // Needed to prevent validation failing
  return result;
}

} // namespace eph
